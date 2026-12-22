cmake_minimum_required(VERSION 3.10)
project(mid360_avoidance_filter)
set(CMAKE_CXX_STANDARD 14)
find_package(catkin REQUIRED COMPONENTS roscpp sensor_msgs livox_ros_driver2)
add_executable(livox_custom_to_pointcloud
  ../../src/scripts/robot_bringup/src/livox_custom_to_pointcloud.cpp)
target_include_directories(livox_custom_to_pointcloud PRIVATE ${catkin_INCLUDE_DIRS})
target_link_libraries(livox_custom_to_pointcloud ${catkin_LIBRARIES})
set_target_properties(livox_custom_to_pointcloud PROPERTIES RUNTIME_OUTPUT_DIRECTORY
  "${CMAKE_CURRENT_SOURCE_DIR}/../../runtime/avoidance_devel/lib/robot_bringup")
