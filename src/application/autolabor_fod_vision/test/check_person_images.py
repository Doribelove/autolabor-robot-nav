#!/usr/bin/env python3
"""Read JPEGs or a ROS1 bag offline using the same person model and ROI as the ZED launch."""
import argparse
import json
import math
from pathlib import Path

import cv2
import numpy as np
import yaml

from autolabor_fod_vision.person_risk import (
    SAMPLE_INTERVAL_SEC, load_person_detector, observation, thumbnail,
)


def check_bag(args, classify):
    """Sample by recorded time and report source image times relative to bag start."""
    import rosbag
    from genpy import Time

    phases = 5
    step = SAMPLE_INTERVAL_SEC / phases
    frames = [[] for _ in range(phases)]
    total = math.ceil((args.end - args.begin) / step)
    with rosbag.Bag(str(args.input), "r") as bag:
        start = bag.get_start_time()
        records = bag.read_messages(
            topics=["/fod_camera/image_raw/compressed"],
            start_time=Time.from_sec(start + args.begin),
            end_time=Time.from_sec(start + args.end))
        index = 0
        for _, msg, recorded in records:
            slot = int((recorded.to_sec() - start - args.begin) / step)
            if slot < index:
                continue
            if slot >= total:
                break
            # Skip gaps rather than reusing a frame for earlier time slots.
            index = slot + 1
            image = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
            stamp = msg.header.stamp.to_sec() - start
            frames[slot % phases].append((stamp, classify(image, stamp)["detected"]))
    if not any(frames):
        raise ValueError("No compressed camera images in this interval")
    for phase, rows in enumerate(frames):
        hits = [ts for ts, detected in rows if detected]
        print(json.dumps(dict(
            phase_sec=round(step * phase, 3), samples=len(rows), hits=len(hits),
            missed_slots=len(range(phase, total, phases)) - len(rows),
            first_source_sec=round(hits[0], 3) if hits else None,
            lead_sec=round(args.event - hits[0], 3) if hits else None)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path, help="JPEG directory or ROS1 .bag")
    for key in ("begin", "end", "event"):
        parser.add_argument("--" + key, type=float, help="seconds from bag start")
    args = parser.parse_args()
    if args.input.is_dir():
        files = sorted(p for p in args.input.iterdir()
                       if p.is_file() and p.suffix.lower() in (".jpg", ".jpeg"))
        if not files:
            parser.error("No JPEG files")
    elif not (args.input.is_file() and args.input.suffix == ".bag"
              and all(v is not None and math.isfinite(v) for v in
                      (args.begin, args.end, args.event))
              and 0 <= args.begin <= args.event < args.end):
        parser.error("Supply a JPEG directory or .bag and --begin, --event, --end")
    root = Path(__file__).resolve().parents[4]
    config = yaml.safe_load((root / "config/fod_zed_ground_roi.yaml").read_text())
    detector = load_person_detector(str(root / "src/yolo/yolo11n.pt"))

    def classify(raw, stamp):
        image = thumbnail(raw)
        result = detector.predict(image)
        return observation(result.detections, len(image), stamp, config["roi_top_fraction"])

    if args.input.is_file():
        return check_bag(args, classify)
    positives = 0
    for path in files:
        raw = cv2.imread(str(path))
        if raw is None:
            raise ValueError("Unreadable image " + str(path))
        status = classify(raw, 0.)
        positives += status["detected"]
        print(json.dumps(dict(file=path.name, detected=status["detected"],
                              confidence=status["confidence"]), ensure_ascii=False))
    print("Flagged %d of %d images" % (positives, len(files)))


if __name__ == "__main__":
    main()
