#!/usr/bin/env python3

from pathlib import Path
import os
import unittest
import xml.etree.ElementTree as ElementTree


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
WORKSPACE_ROOT = PACKAGE_ROOT.parents[2]
GUI_SOURCE = (PACKAGE_ROOT / "src" / "main_window.cpp").read_text(encoding="utf-8")
GUI_HEADER = (
    PACKAGE_ROOT / "include" / "autolabor_operator_gui" / "main_window.h"
).read_text(encoding="utf-8")
RVIZ_CONFIG = (PACKAGE_ROOT / "config" / "operator_navigation.rviz").read_text(
    encoding="utf-8"
)
ALL_IN_ONE = WORKSPACE_ROOT / "scripts" / "operator_all_in_one.sh"
ALL_IN_ONE_TEXT = ALL_IN_ONE.read_text(encoding="utf-8")


class OperatorGuiContractTest(unittest.TestCase):
    def test_remote_return_is_only_a_manual_group_command(self):
        page = GUI_SOURCE.split("QWidget* MainWindow::buildRabbitPage()", 1)[1].split(
            "QWidget* MainWindow::buildTestPage()", 1
        )[0]
        self.assertIn("new ReturnHomeRow(recovery)", page)
        self.assertIn("recovery_layout->addWidget(platform_return_home_)", page)
        self.assertEqual(GUI_SOURCE.count('requestFodGroup(QStringLiteral("return_home")'), 1)
        self.assertRegex(
            page, r'connect\(platform_return_home_->button\(\), &QPushButton::clicked, this, '
                  r'\[this\]\(\) \{\s*requestFodGroup\(QStringLiteral\("return_home"\)\);\s*\}\);'
        )
        self.assertIn('requestFodGroup(QStringLiteral("cancel"))', page)
        self.assertIn("platform_first_start_->setEnabled(can_request && !manual_return", GUI_SOURCE)

    def test_fod102_recording_profile(self):
        topics = (PACKAGE_ROOT / "config" / "fod102_recovery_topics.txt").read_text(
            encoding="utf-8"
        ).splitlines()
        self.assertEqual(len(topics), len(set(topics)))
        for topic in topics:
            self.assertRegex(topic, r"^/[A-Za-z0-9_/]+$")
        expected = {
            "/fod_camera/image_raw/compressed", "/fod_camera/camera_info",
            "/fod/detections", "/fod_vision/person_risk", "/fod_overview/markers",
            "/fod_visual_servo/status", "/fod_navigation_mode/verification/status",
            "/gps/fix", "/gps/heading", "/gps/gga_quality", "/gps/long_range/status",
            "/fod_platform/inbox", "/fod_platform/task_status", "/fod_platform/status",
            "/cmd_vel", "/m2_driver/chassis_info", "/tf", "/tf_static", "/scan",
        }
        self.assertFalse(expected.difference(topics))
        self.assertFalse({"/fod_camera/image_raw", "/fod/debug/image", "/livox/lidar"}
                         .intersection(topics))
        self.assertTrue(os.access(str(WORKSPACE_ROOT / "scripts" / "record_rosbag.sh"), os.X_OK))
        root = ElementTree.parse(str(PACKAGE_ROOT / "package.xml")).getroot()
        self.assertIn("rosbag", {item.text for item in root.findall("exec_depend")})

    def test_embedded_rviz_has_2d_navigation_goal_tool(self):
        tools = RVIZ_CONFIG[RVIZ_CONFIG.index("  Tools:") :]
        self.assertIn("- Class: rviz/SetGoal", tools)
        set_goal = tools[tools.index("- Class: rviz/SetGoal") :]
        self.assertIn("Topic: /move_base_simple/goal", set_goal.split("Value:", 1)[0])
        self.assertIn("Fixed Frame: camera_init", RVIZ_CONFIG)

    def test_heading_and_manual_wgs84_goal_are_visible(self):
        self.assertIn('node_->subscribe("/gps/heading"', GUI_SOURCE)
        self.assertIn("北 0°，顺时针", GUI_SOURCE)
        self.assertIn("发送 GPS 目标点", GUI_SOURCE)
        self.assertIn('advertise<sensor_msgs::NavSatFix>("/gps/goal_fix"', GUI_SOURCE)
        self.assertIn("sendManualGpsGoal", GUI_HEADER)

    def test_camera_yolo_and_runtime_imaging_controls_are_integrated(self):
        for topic in (
            "/fod_camera/image_raw",
            "/fod/debug/image",
            "/fod/detections",
        ):
            self.assertIn(topic, GUI_SOURCE)
        self.assertIn("hikrobot_mvs_camera::GetImagingControls", GUI_SOURCE)
        self.assertIn("hikrobot_mvs_camera::SetImagingControls", GUI_SOURCE)
        self.assertIn("启动相机控制回收", GUI_SOURCE)

    def test_visual_motion_uses_safe_mode_arbiter_only(self):
        self.assertIn(
            '"/fod_navigation_mode/set_fod_enabled"',
            GUI_SOURCE,
        )
        self.assertNotIn('advertise<geometry_msgs::Twist>', GUI_SOURCE)
        self.assertNotIn('"/fod_visual_servo/set_enabled"', GUI_SOURCE)
        self.assertNotIn('advertise<', GUI_SOURCE.split("setupRosInterfaces", 1)[0])

    def test_manifest_declares_new_ros_interfaces(self):
        root = ElementTree.parse(str(PACKAGE_ROOT / "package.xml")).getroot()
        dependencies = {element.text for element in root.findall("depend")}
        self.assertTrue(
            {"autolabor_fod_msgs", "diagnostic_msgs", "hikrobot_mvs_camera"}
            <= dependencies
        )

    def test_all_in_one_opens_gui_before_navigation_readiness(self):
        self.assertTrue(os.access(str(ALL_IN_ONE), os.X_OK))
        self.assertIn("TERMINAL_MODE=same NAV_START_RVIZ=false", ALL_IN_ONE_TEXT)
        bringup = ALL_IN_ONE_TEXT.index('"$SCRIPT_DIR/bringup.sh" "${NAVIGATION_ARGS[@]}"')
        vision = ALL_IN_ONE_TEXT.index(
            "roslaunch autolabor_fod_vision hikrobot_fod_detection.launch"
        )
        rabbitmq = ALL_IN_ONE_TEXT.index('"$SCRIPT_DIR/rabbitmq_gps_goal_bridge.py"')
        gui = ALL_IN_ONE_TEXT.index('"$SCRIPT_DIR/operator_gui.sh"')
        readiness_wait = ALL_IN_ONE_TEXT.index(
            "waiting for the complete navigation readiness gate in the background"
        )
        self.assertLess(bringup, vision)
        self.assertLess(bringup, rabbitmq)
        self.assertLess(bringup, gui)
        self.assertLess(vision, readiness_wait)
        self.assertLess(rabbitmq, readiness_wait)
        self.assertLess(gui, readiness_wait)
        before_bringup = ALL_IN_ONE_TEXT[:bringup]
        self.assertIn("if ! ensure_ros_master; then", before_bringup)
        readiness_loop = ALL_IN_ONE_TEXT[readiness_wait:]
        self.assertIn('process_is_running "$GUI_PID"', readiness_loop)

    def test_all_in_one_keeps_degraded_gui_after_navigation_failure(self):
        self.assertIn("OPERATOR_START_VISION", ALL_IN_ONE_TEXT)
        self.assertIn("OPERATOR_START_RABBITMQ", ALL_IN_ONE_TEXT)
        self.assertIn("continuing in degraded-console mode", ALL_IN_ONE_TEXT)
        self.assertIn("ensure_ros_master", ALL_IN_ONE_TEXT)
        failure_start = ALL_IN_ONE_TEXT.index(
            "WARNING: $OPERATOR_NAVIGATION_MODE bringup exited before it became ready"
        )
        failure_end = ALL_IN_ONE_TEXT.index("    break", failure_start)
        failure_branch = ALL_IN_ONE_TEXT[failure_start:failure_end]
        self.assertNotIn('exit "$bringup_status"', failure_branch)
        self.assertIn("ensure_ros_master", failure_branch)


if __name__ == "__main__":
    unittest.main()
