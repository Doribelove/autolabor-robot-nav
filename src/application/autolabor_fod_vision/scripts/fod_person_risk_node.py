#!/usr/bin/env python3
"""Observe people in ZED recovery images independently of the FOD model."""

import json
import threading

import rospy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_msgs.msg import String

from autolabor_fod_vision.person_risk import (
    fresh, load_person_detector, observation, unavailable,
)


class PersonRiskNode:
    def __init__(self):
        self.publisher = rospy.Publisher("/fod_vision/person_risk", String, queue_size=1)
        self.condition = threading.Condition()
        self.pending = None

    def publish(self, result):
        self.publisher.publish(String(data=json.dumps(result, ensure_ascii=False, allow_nan=False)))

    def enqueue(self, image):
        with self.condition:
            self.pending = image
            self.condition.notify()

    def classify(self, msg):
        stamp = msg.header.stamp.to_sec()
        if not fresh(stamp, rospy.Time.now().to_sec()):
            return unavailable("人员检测图像时间无效", stamp)
        image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        result = self.model.predict(image)
        if not fresh(stamp, rospy.Time.now().to_sec()):
            return unavailable("人员检测结果已过期", stamp)
        return observation(result.detections, image.shape[0], stamp, self.ground_top)

    def run(self):
        try:
            self.bridge = CvBridge()
            self.ground_top = float(rospy.get_param("~roi_top_fraction", 0.47))
            if not 0 <= self.ground_top < 1:
                raise ValueError("invalid ground ROI")
            self.model = load_person_detector(rospy.get_param("~weights"))
        except Exception as exc:
            rospy.logerr("ZED person detector unavailable: %s", exc)
            while not rospy.is_shutdown():
                self.publish(unavailable("人员模型不可用，请现场确认"))
                rospy.sleep(1.0)
            return
        self.subscriber = rospy.Subscriber(
            "/fod_vision/person_input", Image, self.enqueue, queue_size=1, buff_size=2*1024*1024)
        rospy.loginfo("ZED person detector ready, GPU, full-field thumbnails, maximum 4 Hz")
        while not rospy.is_shutdown():
            with self.condition:
                self.condition.wait_for(lambda: self.pending is not None, timeout=1.0)
                msg, self.pending = self.pending, None
            if rospy.is_shutdown():
                return
            if msg is None:
                self.publish(unavailable("人员检测没有新图像"))
                continue
            try:
                status = self.classify(msg)
            except Exception as exc:
                rospy.logwarn_throttle(5.0, "Person inference unavailable: %s", exc)
                status = unavailable("人员检测推理失败", msg.header.stamp.to_sec())
            self.publish(status)


if __name__ == "__main__":
    rospy.init_node("fod_person_risk")
    PersonRiskNode().run()
