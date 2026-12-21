"""Receive-only decoding of the field protocol. Never creates navigation commands."""
import json
import math
import re


def position(item):
    if not isinstance(item, dict):
        raise ValueError('point must be an object')
    lat = item.get('lat', item.get('LAT'))
    lon = item.get('lon', item.get('LON', item.get('lng')))
    if isinstance(lat, bool) or isinstance(lon, bool):
        raise ValueError('coordinates cannot be booleans')
    lat, lon = float(lat), float(lon)
    if not math.isfinite(lat) or not math.isfinite(lon) or not (-90 <= lat <= 90 and -180 <= lon <= 180):
        raise ValueError('invalid WGS84 coordinates; do not swap LAT/LON silently')
    return {'latitude': lat, 'longitude': lon}


def fod_position(item):
    point = position(item)
    if 'id' in item:
        value = item['id']
        if isinstance(value, str) and re.fullmatch(r'[0-9]+', value):
            value = int(value)
        # Qt and the platform use JSON numbers. Leave room for the two reason digits.
        if type(value) is not int or not 1 <= value <= ((1 << 53) - 1 - 99) // 100:
            raise ValueError('FOD id 必须为可精确编码的正整数')
        point['fod_id'] = value
    return point


def invalid_constant(value):
    raise ValueError('non-finite JSON number: '+value)


def fod_assignment_rejection(record, vehicle_id, inbox_queue=None):
    """The shared detector uplink cannot assign work to a recovery vehicle."""
    exchange = record.get('exchange')
    if exchange == 'FOD_CAR_TARGET_CLIENT':
        return '探测车上报平台，已留档'
    private_delivery = exchange == '' and inbox_queue and record.get('routing_key') == inbox_queue
    if exchange != 'autopilot.mission.direct' and not private_delivery:
        return '该 FOD 消息来自非任务下行通道，已留档'
    recipient = record.get('vehicle_id')
    if not recipient:
        return '平台 FOD 消息未指定接收车 vehicleId，已留档'
    if recipient != vehicle_id:
        return '平台 FOD 消息发给其他车辆，已留档'
    return None


def is_detector_100_message(document):
    if not isinstance(document, dict):
        return False
    headers = [document]
    if isinstance(document.get('data'), dict):
        headers.append(document['data'])
    detector_ids = {'100', 'FOD-100'}
    recipients = {str(h['vehicleId']).strip().upper() for h in headers if 'vehicleId' in h}
    if recipients & detector_ids:
        return True
    # On a FOD assignment, DEVICE may identify the detector that found the object.
    # A platform-forwarded target addressed to 102 still belongs to 102.
    if 'FOD-102' in recipients and (str(document.get('datatype', '')).upper() == 'FOD_TARGETS'
            or any('TARGETS' in h or str(h.get('CMD', '')).lower() in ('1007', '0x1007') for h in headers)):
        return False
    devices = {str(h['DEVICE']).strip().upper() for h in headers if 'DEVICE' in h}
    if devices:
        return bool(devices & detector_ids)
    # Some legacy packets place DEVICE on the records inside DATA.
    records = document.get('DATA')
    if isinstance(records, dict):
        records = [records]
    return bool(isinstance(records, list) and records and all(
        isinstance(item, dict) and str(item.get('DEVICE', '')).strip().upper() in detector_ids
        for item in records))


def decode_incoming(body, vehicle_id, *, ignore_detector_100=False):
    raw = body.decode('utf-8-sig')
    normalized = False
    try:
        document = json.loads(raw, parse_constant=invalid_constant)
    except json.JSONDecodeError:
        # Compatibility with the peer's actual [ {lat:...,lon:...} ], [...] body.
        # Only quote these two coordinate keys; never evaluate JavaScript/Python.
        fixed = re.sub(r'([,{]\s*)(lat|lon)\s*:', r'\1"\2":', raw.strip())
        try:
            document = json.loads(fixed, parse_constant=invalid_constant)
        except json.JSONDecodeError:
            document = json.loads('['+fixed+']', parse_constant=invalid_constant)
        groups = document if isinstance(document, list) else []
        if not groups or not all(isinstance(g, (list, dict)) for g in groups):
            raise ValueError('legacy compatibility accepts coordinate groups only')
        for group in groups:
            for p in ([group] if isinstance(group, dict) else group):
                if not isinstance(p, dict) or set(p) != {'lat', 'lon'}:
                    raise ValueError('legacy compatibility accepts lat/lon only')
        normalized = True
    if isinstance(document, str):
        document = json.loads(document, parse_constant=invalid_constant)
    if ignore_detector_100 and is_detector_100_message(document):
        return None
    if isinstance(document, dict) and 'missionid' in document:
        if 'missionId' in document and document['missionId'] != document['missionid']:
            raise ValueError('conflicting mission identifiers')
        document = dict(document, missionId=document['missionid'])
    envelope = document if isinstance(document, dict) and 'datatype' in document else None
    datatype = str(envelope['datatype']).upper() if envelope else None
    if envelope:
        if datatype not in ('FOD_TARGETS', 'ROUTE_GUIDANCE'):
            raise ValueError('unknown datatype')
        document = envelope.get('data')
        if isinstance(document, dict):
            document = dict(document)
            for key in ('vehicleId', 'missionId'):
                if key in envelope:
                    if key in document and envelope[key] != document[key]:
                        raise ValueError('envelope/data conflict: '+key)
                    document[key] = envelope[key]
        if datatype == 'FOD_TARGETS' and isinstance(document, dict) and 'groups' in document:
            document = dict(document, TARGETS_GROUPS=document['groups'])
    if isinstance(document, dict) and 'missionid' in document:
        if 'missionId' in document and document['missionId'] != document['missionid']:
            raise ValueError('conflicting mission identifiers')
        document = dict(document, missionId=document['missionid'])
    if not isinstance(document, (dict, list)):
        raise ValueError('message must be a JSON object or point groups')
    recipient = document.get('vehicleId') if isinstance(document, dict) else (envelope or {}).get('vehicleId')
    result = {'kind': 'other_json', 'vehicle_id': recipient,
              'addressed_to_this_vehicle': None if recipient is None else str(recipient) == str(vehicle_id),
              'points': [], 'document': document, 'executed': False,
              'datatype': datatype, 'legacy_normalized': normalized}
    if envelope:
        result['envelope'] = envelope
    if isinstance(document, dict) or envelope:
        result['mission_id'] = (document if isinstance(document, dict) else envelope).get('missionId')
    if isinstance(document, list) or (isinstance(document, dict) and 'TARGETS_GROUPS' in document):
        result['kind'] = 'fod_point_groups'
        groups = document if isinstance(document, list) else document['TARGETS_GROUPS']
        if not isinstance(groups, list):
            raise ValueError('groups must be an array')
        # A flat coordinate array is ONE group, not one group per coordinate.
        if groups and all(isinstance(p, dict) for p in groups):
            groups = [groups]
        result['group_count'] = len(groups)
        for group_index, group in enumerate(groups):
            group = [group] if isinstance(group, dict) else group
            if not isinstance(group, list):
                raise ValueError('point group must be an array')
            result['points'].extend(dict(fod_position(p), group=group_index) for p in group)
    elif 'TARGETS' in document:
        result['kind'] = 'fod_targets'
        if not isinstance(document['TARGETS'], list):
            raise ValueError('TARGETS must be an array')
        result['points'] = [fod_position(p) for p in document['TARGETS']]
    elif 'waypoints' in document:
        result['kind'] = 'mission'
        if not isinstance(document['waypoints'], list):
            raise ValueError('waypoints must be an array')
        read_point = fod_position if document.get('recovery') is True or document.get('type') in ('fod', 'recovery') else position
        result['points'] = [read_point(p) for p in document['waypoints']]
        result['mission_id'] = document.get('missionId')
        result['mission_type'] = document.get('type')
    elif str(document.get('type', '')).upper() == 'FOD':
        result['kind'] = 'fod_alert'
        result['points'] = [position(document)]
    elif 'lines' in document:
        result['kind'] = 'route_information'
        for line in document['lines']:
            result['points'].extend(position(p) for p in line['points'])
    elif str(document.get('CMD', '')).lower() in ('1002', '0x1002'):
        result['kind'] = 'emergency_stop_notice'
    # The 1118 field protocol also carries immediate controls without a route.
    # A release (next) resumes the retained task; it needs no new coordinates.
    if (isinstance(document, dict) and not document.get('waypoints') and
            (str(document.get('type', '')).lower() in ('next', 'controlpoints') or
             str(document.get('action', '')).lower() == 'stop')):
        result['kind'] = 'route_control'
    if datatype == 'ROUTE_GUIDANCE' and result['kind'] not in ('mission', 'route_control'):
        raise ValueError('ROUTE_GUIDANCE requires waypoints')
    if datatype == 'FOD_TARGETS' and result['kind'] not in ('fod_point_groups', 'fod_targets', 'fod_alert'):
        raise ValueError('FOD_TARGETS requires coordinate groups or TARGETS')
    return result
