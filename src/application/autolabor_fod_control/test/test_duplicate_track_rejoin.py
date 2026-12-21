#!/usr/bin/env python3
"""ZED association regression for FOD-102 task 262001, 2026-12-13."""
from dataclasses import replace
import unittest

from autolabor_fod_control.visual_servo import (
    APPROACH, PixelDetection, TargetMachineConfig, TargetPhaseMachine,
)


# Rounded observations from 12:45:45.7053. Both IDs appeared in this frame.
ORIGINAL = PixelDetection(0, 'Metal', .13416, 458, 425, 11, 11, 463.089, 435.146,
                          1380, True, 1.62071, 1.71727)
DUPLICATE = PixelDetection(0, 'Metal', .10107, 457, 427, 11, 8, 461.678, 434.409,
                           1382, True, 1.61813, 1.71604)


class DuplicateTrackRejoinTest(unittest.TestCase):
    def setUp(self):
        self.machine = TargetPhaseMachine(TargetMachineConfig(
            acquire_frames=1, select_nearest_by_depth=True, recovery_loss_grace_sec=1.0))

    def frame(self, stamp, *boxes):
        # The node filters already locked observations before process_frame.
        if self.machine.locked is not None:
            boxes = self.machine.target_candidates(boxes)
        decision = self.machine.process_frame(boxes, 1280, 720, 634.917, 0., stamp)
        self.assertFalse(decision.fault)
        self.assertEqual(decision.state, APPROACH)
        return decision

    def test_262001_real_overlap_empty_frame_original_then_replacement(self):
        self.frame(45.6721, replace(ORIGINAL, depth_m=1.63495, range_m=1.73232))
        self.frame(45.7053, ORIGINAL, DUPLICATE)
        self.assertEqual(self.machine.locked.track_id, 1380)
        self.frame(45.7221)
        self.assertEqual(self.machine.missing_frames, 1)
        self.frame(45.7554, replace(ORIGINAL, anchor_u=462.901, anchor_v=435.188,
                                    depth_m=1.61648, range_m=1.71293))
        self.assertEqual(self.machine.missing_frames, 0)
        replacement = PixelDetection(0, 'Metal', .12585, 457, 427, 10, 9,
                                     461.305, 434.556, 1382, True, 1.60958, 1.70744)
        self.frame(45.7886, replacement)
        self.assertEqual(self.machine.locked, replacement)
        self.assertEqual(self.machine.missing_frames, 0)
        self.assertIsNone(self.machine.loss_started_stamp)

    def test_locked_id_wins_even_when_duplicate_is_closer_and_more_confident(self):
        self.frame(1., ORIGINAL)
        self.frame(1.04, replace(DUPLICATE, confidence=.95), ORIGINAL)
        self.assertEqual(self.machine.locked, ORIGINAL)
        self.assertEqual(self.machine.missing_frames, 0)

    def test_duplicate_in_first_acquisition_frame_can_rejoin(self):
        self.frame(1., ORIGINAL, DUPLICATE)
        self.assertEqual(self.machine.locked, DUPLICATE)  # nearer at first lock
        self.frame(1.04, ORIGINAL)
        self.assertEqual(self.machine.locked, ORIGINAL)
        self.assertEqual(self.machine.missing_frames, 0)

    def test_slight_pixel_and_depth_jitter_allows_return_to_original_id(self):
        self.frame(1., ORIGINAL)
        alternate = replace(ORIGINAL, track_id=1382, x=459, anchor_u=464.1,
                            depth_m=1.65, range_m=1.75)
        self.frame(1.04, ORIGINAL, alternate)
        self.frame(1.08, alternate)
        self.assertEqual(self.machine.locked, alternate)
        self.frame(1.12, alternate, ORIGINAL)
        self.assertEqual(self.machine.locked, alternate)
        self.frame(1.16, ORIGINAL)
        self.assertEqual(self.machine.locked, ORIGINAL)
        self.assertEqual(self.machine.missing_frames, 0)

    def assert_lost_without_switch(self, *boxes):
        self.frame(1.12, *boxes)
        self.assertEqual(self.machine.locked, ORIGINAL)
        self.assertEqual(self.machine.missing_frames, 1)

    def test_adjacent_distinct_object_cannot_replace_locked_id(self):
        neighbour = replace(ORIGINAL, track_id=1382, x=472, anchor_u=477.)
        self.frame(1., ORIGINAL)
        self.frame(1.04, ORIGINAL, neighbour)
        self.assert_lost_without_switch(neighbour)

    def test_projected_overlap_at_different_depth_is_not_duplicate(self):
        far = replace(DUPLICATE, depth_m=2.10, range_m=2.22)
        self.frame(1., ORIGINAL)
        self.frame(1.04, ORIGINAL, far)
        self.assert_lost_without_switch(far)

    def test_previously_separate_id_stays_excluded_during_overlap(self):
        neighbour = replace(DUPLICATE, x=473, anchor_u=478.)
        self.frame(1., ORIGINAL)
        self.frame(1.04, ORIGINAL, neighbour)
        self.frame(1.08, ORIGINAL, DUPLICATE)
        self.assert_lost_without_switch(DUPLICATE)

    def test_two_plausible_replacements_are_ambiguous(self):
        self.frame(1., ORIGINAL)
        self.frame(1.04, ORIGINAL, DUPLICATE)
        self.assert_lost_without_switch(DUPLICATE, replace(ORIGINAL, track_id=1383))

    def test_compare_both_tracks_at_current_image_time(self):
        self.frame(1., replace(ORIGINAL, x=438, anchor_u=443.))
        self.frame(1.04, ORIGINAL, DUPLICATE)
        self.frame(1.10, DUPLICATE)
        self.assertEqual(self.machine.locked, DUPLICATE)

    def test_depth_hole_allows_near_identical_pixels_without_inventing_depth(self):
        pixel_only = replace(DUPLICATE, depth_valid=False, depth_m=0., range_m=0.)
        self.frame(1., ORIGINAL)
        self.frame(1.04, ORIGINAL, pixel_only)
        self.frame(1.08, pixel_only)
        self.assertEqual(self.machine.locked, pixel_only)
        self.assertFalse(self.machine.locked.depth_valid)

    def test_previously_overlapping_id_cannot_move_away_and_take_over(self):
        for moved in (replace(DUPLICATE, x=490., anchor_u=495.),
                      replace(DUPLICATE, depth_m=2., range_m=2.1)):
            with self.subTest(moved=moved):
                self.machine.reset()
                self.frame(1., ORIGINAL)
                self.frame(1.04, ORIGINAL, DUPLICATE)
                self.assert_lost_without_switch(moved)

    def test_separation_cancels_overlap_for_the_rest_of_this_lock(self):
        self.frame(1., ORIGINAL)
        self.frame(1.04, ORIGINAL, DUPLICATE)
        self.frame(1.08, ORIGINAL, replace(DUPLICATE, x=471., anchor_u=476.))
        self.assert_lost_without_switch(DUPLICATE)
        self.machine.reset()
        self.frame(2., ORIGINAL)
        self.frame(2.05, DUPLICATE)
        self.assertEqual(self.machine.locked, DUPLICATE)


if __name__ == '__main__':
    unittest.main()
