"""Optional per-class hard/soft NMS for decoded image-space detections.

Hard NMS leaves retained scores untouched. Gaussian Soft-NMS decays scores of
overlapping selected-class boxes; subsequent thresholds use those decayed
scores. Neither operation changes coordinates or class assignments.
"""

import math
from collections import defaultdict
from collections.abc import Mapping


def _iou(a, b):
    width = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    height = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    intersection = width * height
    union = ((a[2] - a[0]) * (a[3] - a[1]) +
             (b[2] - b[0]) * (b[3] - b[1]) - intersection)
    return intersection / union if union > 0 else 0.0


def apply_class_nms(detections, class_nms_iou=None):
    """Return retained dictionaries in their original overall input order.

    ``detections`` contain ``class_id``, ``class_name``, ``confidence`` and
    ``bbox`` in pixel xyxy coordinates. ``class_nms_iou`` maps selected class
    names to thresholds, e.g. ``{'leaf': 0.4, 'stone': 0.3}``.

    Within each selected class, greedily retain the highest-scoring boxes,
    breaking score ties by original input order. Suppression uses IoU strictly
    greater than the configured threshold. Different class IDs never suppress
    each other. No score filter or class reassignment is performed. All retained
    entries are the original dictionary objects and are never modified.

    With None or an empty mapping the input entries pass through unchanged.
    """
    values = list(detections)
    if not class_nms_iou:
        return values
    if not hasattr(class_nms_iou, 'items'):
        raise ValueError('class_nms_iou must map class names to IoU thresholds')
    thresholds = {}
    for name, threshold in class_nms_iou.items():
        if not isinstance(name, str) or not name:
            raise ValueError('class_nms_iou keys must be nonempty class names')
        if isinstance(threshold, bool):
            raise ValueError('class_nms_iou values must be finite numbers in (0, 1]')
        try:
            threshold = float(threshold)
        except (TypeError, ValueError):
            raise ValueError('class_nms_iou values must be finite numbers in (0, 1]')
        if not math.isfinite(threshold) or not 0 < threshold <= 1:
            raise ValueError('class_nms_iou values must be finite numbers in (0, 1]')
        thresholds[name] = threshold
    grouped = defaultdict(list)
    for index, detection in enumerate(values):
        name = detection.get('class_name')
        if name in thresholds:
            grouped[(detection['class_id'], name)].append(index)
    suppressed = set()
    for (_, name), indices in grouped.items():
        retained = []
        for index in sorted(indices, key=lambda i: -values[i]['confidence']):
            box = values[index]['bbox']
            if any(_iou(box, values[j]['bbox']) > thresholds[name] for j in retained):
                suppressed.add(index)
            else:
                retained.append(index)
    return [detection for index, detection in enumerate(values) if index not in suppressed]


def apply_class_soft_nms(detections, class_soft_nms=None):
    """Apply Gaussian Soft-NMS to selected classes, preserving overall order.

    Example configuration: ``{'leaf': {'sigma': 0.5, 'score_floor': 0.05}}``.
    ``sigma`` is required and positive; ``score_floor`` defaults to 0.05 and
    lies in (0, 1]. Unknown configuration fields are rejected.

    Within each class ID/name group, repeatedly take the current highest score
    (ties use the original input index), then decay each remaining score by
    ``exp(-IoU**2 / sigma)``. Scores below the floor are discarded. Later class
    confidence thresholds therefore apply to the decayed score. When a score
    changes, ``soft_nms_input_confidence`` retains its original input value,
    unless that field was already present.

    Only selected-class dictionaries are copied; their coordinates and classes
    stay intact. Other classes retain the original dictionary objects and are
    never suppressed. Inputs are not mutated. None/empty configuration passes
    through all original entries.
    """
    values = list(detections)
    if class_soft_nms is None:
        return values
    if not isinstance(class_soft_nms, Mapping):
        raise ValueError('class_soft_nms must map class names to Gaussian settings')
    if not class_soft_nms:
        return values
    settings = {}
    for name, config in class_soft_nms.items():
        if not isinstance(name, str) or not name:
            raise ValueError('class_soft_nms keys must be nonempty class names')
        if not isinstance(config, Mapping):
            raise ValueError('Soft-NMS class settings must be a mapping')
        if set(config) - {'sigma', 'score_floor'} or 'sigma' not in config:
            raise ValueError('Soft-NMS settings require sigma and allow only sigma/score_floor')
        sigma, floor = config['sigma'], config.get('score_floor', 0.05)
        if isinstance(sigma, bool) or isinstance(floor, bool):
            raise ValueError('Soft-NMS sigma and score_floor must be finite numbers')
        try:
            sigma, floor = float(sigma), float(floor)
        except (TypeError, ValueError):
            raise ValueError('Soft-NMS sigma and score_floor must be finite numbers')
        if not math.isfinite(sigma) or sigma <= 0:
            raise ValueError('Soft-NMS sigma must be finite and positive')
        if not math.isfinite(floor) or not 0 < floor <= 1:
            raise ValueError('Soft-NMS score_floor must be finite and lie in (0, 1]')
        settings[name] = (sigma, floor)
    grouped = defaultdict(list)
    retained = {}
    for index, detection in enumerate(values):
        name = detection.get('class_name')
        if name in settings:
            grouped[(detection['class_id'], name)].append((index, dict(detection)))
        else:
            retained[index] = detection
    for (_, name), pending in grouped.items():
        sigma, floor = settings[name]
        while pending:
            pending.sort(key=lambda item: (-item[1]['confidence'], item[0]))
            index, best = pending.pop(0)
            if best['confidence'] < floor:
                break
            retained[index] = best
            surviving = []
            for other_index, other in pending:
                overlap = _iou(best['bbox'], other['bbox'])
                previous_score = other['confidence']
                other['confidence'] *= math.exp(-(overlap * overlap) / sigma)
                if other['confidence'] != previous_score:
                    other.setdefault('soft_nms_input_confidence', values[other_index]['confidence'])
                if other['confidence'] >= floor:
                    surviving.append((other_index, other))
            pending = surviving
    return [retained[index] for index in sorted(retained)]
