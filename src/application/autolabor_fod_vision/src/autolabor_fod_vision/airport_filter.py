"""Appearance filter for the FOD-102 ZED ground band. Never creates observations."""
import hashlib
import math
from pathlib import Path

import cv2
import numpy as np

MODEL_SHA256 = "3c066cf335e42246cb4ac89e662b39feba4d505a5ff5813f80a30dcf31e51035"
# The ZED small-object profile also uses 8 and 15 cm for acquisition review.
SMALL_M = .08
LARGE_M = .15
MAX_PATCHES = 16
_GRID = np.arange(100).reshape(10, 10)
_OUTSIDE = np.ones((10, 10), dtype=bool)
_OUTSIDE[2:8, 2:8] = False
# Repeat equally within each zone so the 12-cell strips and the 16-cell
# centre can be pooled together without changing mean, minimum or maximum.
_ZONES = np.array([np.resize(a, 48) for a in (
    _GRID[3:7, 3:7], _GRID[:3, 3:7], _GRID[7:, 3:7],
    _GRID[3:7, :3], _GRID[3:7, 7:])])


def descriptors(image, boxes):
    """Extract local contrast, isolation and edges. No colour or class blacklist.

    Pool a 2.5x context into cells. Normalization lets an object be either
    light or dark. Vertical context distinguishes legs from loose objects.
    """
    grids = []
    gradients = []
    for x, y, w, h in boxes:
        ax, ay = w / 16., h / 16.
        transform = np.array(((ax, 0, x - 11.5 * ax - .5),
                              (0, ay, y - 11.5 * ay - .5)), dtype=np.float32)
        patch = cv2.warpAffine(image, transform, (40, 40),
                               flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP,
                               borderMode=cv2.BORDER_REPLICATE)
        grids.append(cv2.resize(patch, (10, 10), interpolation=cv2.INTER_AREA))
        gray = cv2.cvtColor(patch, cv2.COLOR_BGR2GRAY)
        edges = cv2.magnitude(cv2.Sobel(gray, cv2.CV_32F, 1, 0),
                              cv2.Sobel(gray, cv2.CV_32F, 0, 1))
        gradients.append(cv2.resize(edges, (10, 10), interpolation=cv2.INTER_AREA))

    grid = np.asarray(grids, dtype=np.float32)
    bg = grid[:, _OUTSIDE].mean(1)
    centre = grid[:, 3:7, 3:7].mean((1, 2))
    dif = grid - bg[:, None, None]
    inner = grid - centre[:, None, None]
    noise = np.sqrt(np.mean(dif[:, _OUTSIDE] ** 2, (1, 2)) + 9.)
    strength = np.sqrt(np.mean((centre - bg) ** 2, 1) + 9.)
    scale = (strength + noise)[:, None, None]
    dist = np.sqrt(np.mean(dif ** 2, 3)) / scale
    dcentre = np.sqrt(np.mean(inner ** 2, 3)) / scale
    grad = np.asarray(gradients)
    grad /= grad.mean((1, 2), keepdims=True) + 2.
    features = np.stack((strength / noise, np.std(centre - bg, 1) / strength,
                         np.abs(inner[:, 3:7, 3:7]).mean((1, 2, 3)) / noise), axis=1)
    maps = np.stack((dist, dcentre, grad), axis=1).reshape(len(boxes), 3, 100)
    zones = maps[:, :, _ZONES]
    ring = maps[:, :, _OUTSIDE.ravel()]
    stats = np.stack((zones.mean(3), zones.max(3), zones.min(3)), axis=3)
    outer = np.stack((ring.mean(2), ring.max(2), ring.min(2)), axis=2)
    packed = np.concatenate((stats[:, :, :1], outer[:, :, None], stats[:, :, 1:]), axis=2)
    return np.concatenate((features, packed.reshape(len(boxes), -1)), axis=1)


def is_clutter(width_m, positive_fraction):
    # Conservative vote limits picked by leave-one-recording-out validation.
    # The vote is not a calibrated probability and never replaces YOLO's score.
    if width_m > LARGE_M:
        return positive_fraction < .30
    return width_m > SMALL_M and positive_fraction < .05


class AirportFilter:
    def __init__(self, path):
        self.sha256 = hashlib.sha256(Path(path).read_bytes()).hexdigest()
        if self.sha256 != MODEL_SHA256:
            raise ValueError("Unexpected airport classifier SHA256")
        self.model = cv2.ml.RTrees_load(str(path))
        if not self.model.isTrained() or self.model.getVarCount() != 57:
            raise ValueError("Invalid airport classifier")

    def rejected(self, image, detections, fx):
        """Return this frame's rejected track IDs, retaining uncertain depth."""
        if image.shape != (720, 1280, 3) or not math.isfinite(fx) or fx <= 0:
            return []
        candidates, boxes = [], []
        for d in detections:
            if not (d.track_id > 0 and d.depth_valid and math.isfinite(d.depth_m)
                    and d.depth_m > 0):
                continue
            box = d.bbox
            width_m = box.width * d.depth_m / fx
            if width_m <= SMALL_M or not box.height:
                continue
            candidates.append((d.track_id, width_m))
            boxes.append((box.x_offset, box.y_offset, box.width, box.height))
            # Pass additional boxes through to bound latency on crowded frames.
            if len(boxes) == MAX_PATCHES:
                break
        if not boxes:
            return []
        votes = self.model.getVotes(descriptors(image, boxes), 0)
        if votes.shape != (len(boxes) + 1, 2) or votes[0].tolist() != [0, 1]:
            raise ValueError("Unexpected airport classifier votes")
        scores = votes[1:, 1] / votes[1:].sum(axis=1)
        return [tid for (tid, width), f in zip(candidates, scores) if is_clutter(width, f)]
