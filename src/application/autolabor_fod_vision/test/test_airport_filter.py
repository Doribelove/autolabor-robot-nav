from pathlib import Path
from types import SimpleNamespace as Obj
import unittest

import cv2
import numpy as np

from autolabor_fod_vision.airport_filter import AirportFilter, descriptors, is_clutter


class AirportFilterTest(unittest.TestCase):
    def test_protect_small_and_uncertain_candidates(self):
        self.assertFalse(is_clutter(.08, 0.))
        self.assertTrue(is_clutter(.11, .02))
        self.assertFalse(is_clutter(.11, .05))
        self.assertFalse(is_clutter(.15, .23))
        self.assertTrue(is_clutter(.16, .23))
        self.assertFalse(is_clutter(.16, .30))

    def test_no_suppression_without_depth_and_calibration(self):
        review = AirportFilter.__new__(AirportFilter)
        image = np.zeros((720, 1280, 3), dtype=np.uint8)
        d = Obj(track_id=1, depth_valid=False, depth_m=1.,
                bbox=Obj(x_offset=10, y_offset=640, width=40, height=32))
        self.assertFalse(review.rejected(image, [d], 500.))
        d.depth_valid = True
        self.assertFalse(review.rejected(image, [d], 500.))
        d.bbox.width = 100
        self.assertFalse(review.rejected(image, [d], 0.))
        self.assertFalse(review.rejected(image, [d], float('nan')))
        self.assertFalse(review.rejected(image[:400], [d], 500.))
        d.track_id = 0
        self.assertFalse(review.rejected(image, [d], 500.))

    def test_edge_context_and_batch_order(self):
        im = np.random.default_rng(102).integers(0, 256, (720, 1280, 3), dtype=np.uint8)
        rois = [(0, 338, 10, 10), (1100, 644, 180, 76), (642, 425, 18, 16)]
        together = descriptors(im, rois)
        self.assertEqual(together.shape, (3, 57))
        self.assertTrue(np.isfinite(together).all())
        for row, roi in zip(together, rois):
            np.testing.assert_allclose(row, descriptors(im, [roi])[0], atol=1e-5)

    @unittest.skipUnless(hasattr(cv2, "ml"), "requires OpenCV ML in the detector environment")
    def test_load_real_model_and_batch(self):
        cfg = Path(__file__).resolve().parents[1] / 'config'
        review = AirportFilter(cfg / 'airport_candidates_v1.yml.gz')
        with self.assertRaises(ValueError):
            AirportFilter(cfg / 'tracker.yaml')
        image = np.zeros((720, 1280, 3), dtype=np.uint8)
        boxes = [Obj(track_id=i+1, depth_valid=True, depth_m=1.,
                     bbox=Obj(x_offset=i, y_offset=440, width=90, height=40)) for i in range(20)]
        ids = review.rejected(image, boxes, 500.)
        self.assertTrue(all(0 < i <= 16 for i in ids))


if __name__ == '__main__':
    unittest.main()
