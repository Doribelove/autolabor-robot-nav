#!/usr/bin/env python3
"""Offline checks for full-width human observations. No ROS master is used."""

import importlib.util
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import rospy

from autolabor_fod_vision.person_risk import observation, unavailable


spec = importlib.util.spec_from_file_location(
    "fod_person_risk_node", str(Path(__file__).resolve().parents[1] / "scripts/fod_person_risk_node.py"))
module = importlib.util.module_from_spec(spec)
with patch.dict(sys.modules, {"cv_bridge": SimpleNamespace(CvBridge=None)}):
    spec.loader.exec_module(module)


def person(y, x=200, score=.88, name="person"):
    return SimpleNamespace(class_name=name, confidence=score, xmin=x, xmax=x+5, ymax=y)


class PersonRiskTest(unittest.TestCase):
    def test_both_edges_and_central_feet_are_in_scope(self):
        for x in (0, 203, 411):
            v = observation([person(115, x)], 234, 3.5, .47)
            self.assertTrue(v["detected"])
            self.assertEqual(v["stamp"], 3.5)
            self.assertTrue(v["available"])

    def test_exclude_top_background_and_unqualified_boxes(self):
        v = observation([person(95), person(226, score=.05), person(222, name="Metal")],
                        234, 3.5, .47)
        self.assertFalse(v["detected"])
        self.assertTrue(v["available"])
        self.assertFalse(unavailable("未就绪")["available"])

    def test_time_checked_at_receipt_and_after_processing(self):
        node = module.PersonRiskNode.__new__(module.PersonRiskNode)
        node.bridge = SimpleNamespace(
            imgmsg_to_cv2=lambda *args, **kw: np.zeros((234, 416, 3), np.uint8))
        node.model = SimpleNamespace(predict=lambda _: SimpleNamespace(detections=[person(120)]))
        node.ground_top = .47
        stamp = rospy.Time.from_sec
        msg = SimpleNamespace(header=SimpleNamespace(stamp=stamp(10.0)))
        for now in ([9.99], [10.7], [10.1, 10.7]):
            with patch.object(module.rospy.Time, "now", side_effect=list(map(stamp, now))):
                state = node.classify(msg)
                self.assertFalse(state["available"])
                self.assertFalse(state["detected"])
        with patch.object(module.rospy.Time, "now", return_value=stamp(10.2)):
            self.assertTrue(node.classify(msg)["detected"])

    def test_overwritten_image_never_remains_queued(self):
        with patch.object(module.rospy, "Publisher"):
            node = module.PersonRiskNode()
        node.enqueue("old")
        node.enqueue("current")
        self.assertEqual(node.pending, "current")


if __name__ == "__main__":
    unittest.main()
