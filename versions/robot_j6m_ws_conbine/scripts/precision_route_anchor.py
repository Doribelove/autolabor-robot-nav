"""Persistent map coordinates for the four physical 3.5 measurement marks."""
import json
import math
from pathlib import Path
import time


class PrecisionRouteAnchors:
    def __init__(self, path):
        self.path = Path(path)
        self.anchors = json.loads(self.path.read_text())['anchors'] if self.path.exists() else {}

    def origin(self, frame_id, map_id):
        record = self.anchors.get(frame_id+'|'+map_id)
        if record is None:
            return None
        origin = record['origin']
        if len(origin) != 3 or not all(math.isfinite(v) for v in origin):
            raise ValueError('Invalid fixed 3.5 route origin')
        return tuple(origin)

    def freeze(self, frame_id, map_id, origin, **details):
        existing = self.origin(frame_id, map_id)
        if existing is not None:
            return existing
        if len(origin) != 3 or not all(math.isfinite(v) for v in origin):
            raise ValueError('Invalid fixed 3.5 route origin')
        self.anchors[frame_id+'|'+map_id] = dict(details, frame_id=frame_id,
            map_id=map_id, origin=list(origin), fixed_at_epoch_s=details.get('fixed_at_epoch_s', time.time()))
        self.path.parent.mkdir(parents=True, exist_ok=True)
        temporary = self.path.with_suffix('.json.tmp')
        temporary.write_text(json.dumps(dict(schema='selftest.precision.fixed_route.v1',
            anchors=self.anchors), ensure_ascii=False, indent=2)+'\n')
        temporary.replace(self.path)
        return tuple(origin)
