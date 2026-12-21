"""Independent pedestrian observations on full-field ZED thumbnails."""

import math

import cv2

from .detector import UltralyticsDetector


PERSON_MODEL_SHA256 = "0ebbc80d4a7680d14987a577cd21342b65ecfd94632bd9a8da63ae6417644ee1"
# 1280×720 -> 640×360 uses OpenCV's fast 2:1 area downsample on Jetson.
INPUT_WIDTH = 640
SAMPLE_INTERVAL_SEC = 0.25
MAX_AGE_SEC = 0.60
CONFIDENCE = 0.40


def thumbnail(image):
    """Keep the full body and both edges, unlike the FOD ground crop."""
    height, width = image.shape[:2]
    if width <= INPUT_WIDTH:
        return image
    size = (INPUT_WIDTH, max(1, round(height * INPUT_WIDTH / width)))
    return cv2.resize(image, size, interpolation=cv2.INTER_AREA)


def load_person_detector(weights):
    import torch

    if not torch.cuda.is_available():
        raise RuntimeError("缺少已验证的 CUDA 人员检测环境")
    detector = UltralyticsDetector(
        weights=weights, expected_sha256=PERSON_MODEL_SHA256, device="0",
        image_size=INPUT_WIDTH, confidence=CONFIDENCE, classes=[0], max_detections=20)
    if detector.names.get(0) != "person":
        raise RuntimeError("人员模型与类别不匹配")
    return detector


def fresh(stamp, now):
    return 0.0 < stamp and 0.0 <= now - stamp <= MAX_AGE_SEC


def unavailable(reason, stamp=0.0):
    return dict(available=False, detected=False, reason=reason,
                stamp=stamp if math.isfinite(stamp) else 0.0)


def observation(detections, height, stamp, ground_top):
    # The vehicle can steer towards the sides. Never exclude people just
    # because their feet are outside the central post-pickup verification ROI.
    scores = [d.confidence for d in detections
              if d.class_name == "person" and CONFIDENCE <= d.confidence <= 1.0
              and d.ymax >= height * ground_top]
    return dict(available=True, detected=bool(scores), stamp=stamp,
                confidence=round(max(scores, default=0.0), 3),
                reason="回收区域疑似有人，请现场核对" if scores else "")
