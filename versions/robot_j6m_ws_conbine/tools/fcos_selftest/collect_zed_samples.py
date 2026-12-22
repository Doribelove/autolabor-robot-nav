#!/usr/bin/env python3
"""Save unannotated ZED left RGB from the existing capture owner."""
import argparse
import datetime
import hashlib
import json
from pathlib import Path
import signal
import struct
import threading
import time
import urllib.request

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]


def write_json(path, value):
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2) + '\n')
    temporary.replace(path)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--duration', type=float, default=1800)
    parser.add_argument('--interval', type=float, default=2)
    parser.add_argument('--scene-class', default='stone')
    parser.add_argument('--scene-count', type=int, default=4)
    args = parser.parse_args()
    if args.duration <= 0 or args.interval <= 0 or args.scene_count < 0:
        parser.error('Expected positive duration/interval and nonnegative scene count')
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    if (out/'manifest.json').exists():
        parser.error('Use a new output directory; previous collection is retained')
    (out/'images').mkdir(exist_ok=True)
    (out/'metadata').mkdir(exist_ok=True)
    stop = threading.Event()
    for sig in [signal.SIGINT, signal.SIGTERM]:
        signal.signal(sig, lambda *_: stop.set())
    cv2.setNumThreads(1)
    manifest = dict(schema='conbine.zed.training_collection.v1', status='collecting',
        started=datetime.datetime.now().astimezone().isoformat(), duration_s=args.duration,
        interval_s=args.interval, source='http://127.0.0.1:18885/frame',
        image_contract='Existing rectified left RGB JPEG92, exact received bytes, no boxes or BEV warp; not Bayer RAW',
        user_reported_scene_objects={args.scene_class: args.scene_count},
        scene_count_is_per_image_ground_truth=False, annotation_status='unlabeled',
        split_group=out.name, split_note='Keep this continuous scene together when splitting; no random adjacent-frame train/val mixing',
        saved=0, near_duplicate_skips=0, repeated_source_skips=0, fetch_errors=0,
        dedup='160x90 grayscale mean absolute difference <1.5; keep at least one image per30s',
        model_predictions_used_for_selection=False)
    for name in ['selftest_fcos.json', 'bev_ground_filter.json', 'four_camera_bev.json']:
        source = ROOT/'config'/name
        if source.exists():
            (out/name).write_bytes(source.read_bytes())
    manifest['model_sha256_at_start'] = json.loads((out/'selftest_fcos.json').read_text())['deployment']['model_sha256']
    write_json(out/'manifest.json', manifest)
    started = time.monotonic()
    last_saved = -1e10
    previous_small = None
    previous_source = None
    try:
        with (out/'frames.jsonl').open('x') as index:
            while not stop.is_set() and time.monotonic()-started < args.duration:
                tick = time.monotonic()
                try:
                    with urllib.request.urlopen(manifest['source'], timeout=3) as response:
                        packet = response.read(8*1024*1024)
                    magic, header_size, jpeg_size = struct.unpack('!4sII', packet[:12])
                    if magic != b'ZP01' or len(packet) != 12+header_size+jpeg_size:
                        raise ValueError('Invalid ZED preview packet')
                    source = json.loads(packet[12:12+header_size])
                    meta = source['image']
                    identity = (meta['session'], meta['sequence'])
                    jpeg = packet[12+header_size:]
                    image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
                    if image is None or image.shape[:2] != (meta['height'], meta['width']):
                        raise ValueError('Invalid source image dimensions')
                    small = cv2.resize(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY), (160, 90)).astype(np.float32)
                    difference = None if previous_small is None else float(np.abs(small-previous_small).mean())
                    if identity == previous_source:
                        manifest['repeated_source_skips'] += 1
                    elif difference is not None and difference < 1.5 and tick-last_saved < 30:
                        manifest['near_duplicate_skips'] += 1
                    else:
                        stem = f"zed_{meta['source_stamp_ns']}_{meta['sequence']}"
                        relative = 'images/'+stem+'.jpg'
                        (out/relative).write_bytes(jpeg)
                        row = dict(file_name=relative, jpeg_sha256=hashlib.sha256(jpeg).hexdigest(),
                            source=source, saved_epoch_s=time.time(), difference_from_previous_saved=difference,
                            sharpness_laplacian_variance=float(cv2.Laplacian(small, cv2.CV_32F).var()),
                            annotation_status='unlabeled', scene_group=out.name)
                        write_json(out/'metadata'/(stem+'.json'), row)
                        index.write(json.dumps(row, ensure_ascii=False)+'\n')
                        index.flush()
                        manifest['saved'] += 1
                        previous_small, last_saved = small, tick
                        print(json.dumps(dict(saved=manifest['saved'], file=relative)), flush=True)
                    previous_source = identity
                    manifest['last_success_epoch_s'] = time.time()
                    manifest['last_error'] = None
                except Exception as error:
                    manifest['fetch_errors'] += 1
                    manifest['last_error'] = repr(error)
                    print(repr(error), flush=True)
                manifest['updated'] = datetime.datetime.now().astimezone().isoformat()
                write_json(out/'manifest.json', manifest)
                stop.wait(max(0, args.interval-(time.monotonic()-tick)))
    finally:
        manifest.update(status='stopped' if stop.is_set() else 'completed',
                        ended=datetime.datetime.now().astimezone().isoformat(),
                        elapsed_s=time.monotonic()-started)
        write_json(out/'manifest.json', manifest)


if __name__ == '__main__':
    main()
