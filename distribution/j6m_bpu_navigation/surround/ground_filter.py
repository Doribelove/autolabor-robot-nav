"""Select plausible ground-contact detections using the current frame calibration."""
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np

from .ground_detections import ground_ray


class GroundDetectionFilter:
    def __init__(self, path):
        data = Path(path).read_bytes()
        config = json.loads(data)
        if config.get('schema') != 'conbine.bev.ground_filter.v1':
            raise ValueError('Invalid ground filter schema')
        self.sha256 = hashlib.sha256(data).hexdigest()
        self.enabled = bool(config.get('enabled', True))
        self.classes = config['classes']
        for rule in self.classes.values():
            values = [rule['min_ground_fraction'], rule['max_contact_width_m'],
                      rule['max_apparent_height_m']]
            if (not np.isfinite(values).all() or not 0 <= values[0] <= 1
                    or min(values[1:]) <= 0):
                raise ValueError('Invalid ground-object size rule')
            if 'max_ground_diagonal_m' in rule and not 0 < rule['max_ground_diagonal_m'] < 10:
                raise ValueError('Invalid flat-object size rule')
        self.cache = {}

    def geometry(self, meta, name):
        width, height = meta['camera_image_sizes'][name]
        k = meta['projection_intrinsics'][name]
        transform = meta['T_ground_from_upright_optical'][name]
        bounds = meta.get('observation_bounds_m', meta)
        limits = [*bounds['x_range_m'], *bounds['y_range_m']]
        key = json.dumps([width, height, k, transform, limits])
        previous = self.cache.get(name)
        if previous is not None and previous['key'] == key:
            return previous
        # Reuse the projection's calibration validation even above the horizon.
        ground_ray(k, transform, [width / 2., height / 2.])
        k, transform = np.asarray(k, float), np.asarray(transform, float)
        matrix = transform[:3, :3] @ np.linalg.inv(k)
        u = np.arange(width, dtype=np.float32)[None, :] + .5
        v = np.arange(height, dtype=np.float32)[:, None] + .5
        rz = matrix[2, 0]*u + matrix[2, 1]*v + matrix[2, 2]
        scale = -transform[2, 3] / np.minimum(rz, -1e-6)
        gx = transform[0, 3] + scale*(matrix[0, 0]*u + matrix[0, 1]*v + matrix[0, 2])
        gy = transform[1, 3] + scale*(matrix[1, 0]*u + matrix[1, 1]*v + matrix[1, 2])
        xmin, xmax, ymin, ymax = limits
        valid = (rz < -1e-6) & (gx >= xmin) & (gx < xmax) & (gy >= ymin) & (gy < ymax)
        mask = valid.astype(np.uint8)
        result = dict(key=key, valid=valid, integral=cv2.integral(mask),
                      valid_pixels=int(np.count_nonzero(valid)),
                      matrix=matrix, transform=transform, k=k, limits=limits)
        self.cache[name] = result
        return result

    def prepare(self, meta):
        """Keep all calibrated camera regions ready, independent of inference selection.

        The BEV composer already inverse-projects only points in this ground
        extent. These matching source regions also govern detection contacts
        when a camera is selected for inference. Preview pixels stay untouched.
        """
        if not self.enabled:
            return {}
        regions = {}
        for name in sorted(meta['camera_image_sizes']):
            g = self.geometry(meta, name)
            height, width = g['valid'].shape
            regions[name] = dict(image_size=[width, height], valid_pixels=g['valid_pixels'])
        return regions

    def filter(self, meta, detections):
        if not self.enabled:
            return detections, []
        kept, excluded = {}, []
        for name, rows in detections.items():
            kept[name] = []
            if not rows:
                continue
            g = self.geometry(meta, name)
            height, width = g['valid'].shape
            for index, item in enumerate(rows):
                x0, y0, x1, y1 = map(float, item['bbox'])
                reason, measures = None, {}
                if (not np.isfinite([x0, y0, x1, y1]).all()
                        or not 0 <= x0 < x1 <= width or not 0 <= y0 < y1 <= height):
                    reason = 'invalid_box'
                elif y1 >= height - 1:
                    reason = 'bottom_contact_clipped'
                pixel = [(x0+x1)/2., y1]
                anchor = item.get('anchor')
                if (anchor is not None and len(anchor) == 2 and np.isfinite(anchor).all()
                        and x0 <= anchor[0] <= x1 and y0 <= anchor[1] <= y1):
                    pixel = list(map(float, anchor))
                point = ground_ray(g['k'], g['transform'], pixel) if reason is None else None
                xmin, xmax, ymin, ymax = g['limits']
                if reason is None:
                    if point is None:
                        reason = 'ray_above_horizon'
                    elif not xmin <= point[0] < xmax or not ymin <= point[1] < ymax:
                        reason = 'outside_ground_region'
                rule = self.classes.get(item['class_name'])
                if reason is None and rule:
                    a, b = int(np.floor(x0)), int(np.floor(y0))
                    c, d = int(np.ceil(x1)), int(np.ceil(y1))
                    s = g['integral']
                    fraction = float(s[d,c]-s[b,c]-s[d,a]+s[b,a]) / ((c-a)*(d-b))
                    measures['ground_region_fraction'] = fraction
                    if fraction < rule['min_ground_fraction']:
                        reason = 'insufficient_ground_region'
                    else:
                        left = ground_ray(g['k'], g['transform'], [x0, pixel[1]])
                        right = ground_ray(g['k'], g['transform'], [x1, pixel[1]])
                        if left is None or right is None:
                            reason = 'contact_edge_above_horizon'
                        else:
                            span = float(np.linalg.norm(right-left))
                            measures['contact_width_m'] = span
                            if span > rule['max_contact_width_m']:
                                reason = 'implausible_ground_width'
                        # Height of the top ray at the estimated contact range.
                        # Flat objects also have a positive apparent height; this
                        # is a broad size plausibility check, not depth sensing.
                        ray = g['matrix'] @ [pixel[0], y0, 1.]
                        norm = float(ray[:2] @ ray[:2])
                        if norm > 1e-9:
                            scale = float((point-g['transform'][:2,3]) @ ray[:2]) / norm
                            apparent = max(0., float(g['transform'][2,3] + scale*ray[2]))
                            measures['apparent_height_m'] = apparent
                            if reason is None and apparent > rule['max_apparent_height_m']:
                                reason = 'implausible_apparent_height'
                        if reason is None and 'max_ground_diagonal_m' in rule:
                            corners = [ground_ray(g['k'], g['transform'], p)
                                       for p in ([x0,y0],[x1,y0],[x0,y1],[x1,y1])]
                            if any(p is None for p in corners):
                                reason = 'unbounded_ground_footprint'
                            else:
                                diagonal = max(float(np.linalg.norm(a-b)) for a in corners for b in corners)
                                measures['ground_diagonal_m'] = diagonal
                                if diagonal > rule['max_ground_diagonal_m']:
                                    reason = 'implausible_flat_object_size'
                if reason:
                    excluded.append(dict(camera=name, detection_index=index, reason=reason,
                                         detection=item, measures=measures))
                else:
                    kept[name].append(item)
        return kept, excluded

