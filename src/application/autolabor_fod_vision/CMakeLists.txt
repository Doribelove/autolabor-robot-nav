cmake_minimum_required(VERSION 3.0.2)
project(autolabor_fod_vision)

find_package(catkin REQUIRED COMPONENTS
  autolabor_fod_msgs
  cv_bridge
  diagnostic_msgs
  geometry_msgs
  hikrobot_mvs_camera
  rospy
  sensor_msgs
  std_msgs
  std_srvs
  tf
  tf2_ros
  visualization_msgs
)

catkin_python_setup()

catkin_package(
  CATKIN_DEPENDS
  autolabor_fod_msgs
  cv_bridge
  diagnostic_msgs
  geometry_msgs
  hikrobot_mvs_camera
  rospy
  sensor_msgs
  std_msgs
  std_srvs
  tf
  tf2_ros
  visualization_msgs
)

catkin_install_python(PROGRAMS
  scripts/fod_detector_node.py
  scripts/fod_person_risk_node.py
  scripts/fod_ground_projector_node.py
  scripts/fod_image_quality_controller_node.py
  scripts/fod_media_source_node.py
  scripts/fod_sim_source_node.py
  scripts/fod_tracker_node.py
  scripts/yolo_smoke_test.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(test/test_camera_info.py)
  catkin_add_nosetests(test/test_airport_filter.py)
  catkin_add_nosetests(test/test_image_quality.py)
  catkin_add_nosetests(test/test_projection.py)
  catkin_add_nosetests(test/test_tracking.py)
  catkin_add_nosetests(test/test_preview_tracking.py)
  catkin_add_nosetests(test/test_detector_preview_contract.py)
  catkin_add_nosetests(test/test_person_risk.py)
  catkin_add_nosetests(test/test_detection_roi.py)
  catkin_add_nosetests(test/test_depth.py)
endif()
