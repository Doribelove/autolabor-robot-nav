"""Parallel preview transport preserves every byte, pixel and source identity."""
from concurrent.futures import ThreadPoolExecutor
import json
import struct
import unittest

import cv2
import numpy as np
from surround.ground_protocol import encode_view_frame, decode_view_frame
from surround.detection_views import encode_vision_frame


class ParallelPreviewTests(unittest.TestCase):
    def test_four_camera_packets_and_decoded_pixels_match_serial_path(self):
        rng = np.random.default_rng(11)
        images = {n: rng.integers(0, 256, (h, w, 3), dtype=np.uint8)
                  for n, w, h in [('front', 1280, 720), ('left', 960, 540),
                                  ('right', 960, 540), ('rear', 960, 540)]}
        originals = {n: im.copy() for n, im in images.items()}
        meta = dict(protocol='conbine.ground_bev.frame.v1', fusion_session='fixture',
                    produced_epoch_s=1000, image_width=600, image_height=600,
                    configured_cameras=list(images), sources={n: dict(sequence=10) for n in images},
                    camera_image_sizes={n: list(im.shape[1::-1]) for n, im in images.items()})
        header = json.dumps(meta).encode()
        _, jpeg = cv2.imencode('.jpg', images['front'][:600, :600])
        ground = struct.pack('!4sII', b'BG01', len(header), len(jpeg))+header+jpeg.tobytes()
        packet = encode_view_frame(ground, images)
        identity = dict(source_id=dict(session='fixture', sequence=10))
        with ThreadPoolExecutor(max_workers=4) as pool:
            self.assertEqual(packet, encode_view_frame(ground, images, pool))
            serial = decode_view_frame(packet, 1001)
            parallel = decode_view_frame(packet, 1001, pool)
            self.assertEqual(serial[0], parallel[0])
            self.assertEqual(serial[2], parallel[2])
            np.testing.assert_array_equal(serial[1], parallel[1])
            for name in images:
                np.testing.assert_array_equal(serial[3][name], parallel[3][name])
                np.testing.assert_array_equal(images[name], originals[name])
            self.assertEqual(encode_vision_frame(identity, jpeg.tobytes(), jpeg.tobytes(), images),
                             encode_vision_frame(identity, jpeg.tobytes(), jpeg.tobytes(), images, pool))
            damaged = packet[:-1]+bytes([packet[-1] ^ 1])
            with self.assertRaisesRegex(ValueError, 'digest'):
                decode_view_frame(damaged, 1001, pool)


if __name__ == '__main__':
    unittest.main()
