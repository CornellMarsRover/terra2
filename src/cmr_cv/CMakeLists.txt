cmake_minimum_required(VERSION 3.8)
project(cmr_cv)
set(CMAKE_MODULE_PATH "${CMAKE_MODULE_PATH}"
  "${PROJECT_SOURCE_DIR}/../../cmake")
include(CmrUtils)

# find dependencies
cmr_std_find_pkgs(
  ament_index_cpp
  behaviortree_cpp
  camera_calibration_parsers
  cmr_fabric
  geometry_msgs
  rcpputils
  rclcpp_lifecycle
  sensor_msgs
  tf2_geometry_msgs
  tf2
  tf2_ros)
find_package(OpenCV REQUIRED COMPONENTS core imgproc videoio)

# Add additional dependencies as arguments here. Make sure you update
# package.xml if you're depending on other packages.

# Pass "LAUNCH" as an argument if you need a launch directory
cmr_install(config)

# Add tests with: cmr_add_test(<test_name> SOURCES <test sources> DEPENDS <test
# dependencies>)
cmr_add_node(
  camera_node
  SOURCES
  src/camera_node.cpp
  src/camera_node_main.cpp
  src/external/camera_info_manager.cpp
  DEPENDS
  ament_index_cpp
  rcpputils
  rclcpp
  std_msgs
  cmr_msgs
  cmr_utils
  cmr_fabric
  rclcpp_lifecycle
  sensor_msgs
  camera_calibration_parsers
  OpenCV)

# Aruco node behavior tree action plugin
cmr_add_lib(
  aruco_bt_action
  SHARED
  SOURCES
  src/aruco_bt_action.cpp
  DEPENDS
  behaviortree_cpp
  geometry_msgs
  rclcpp
  tf2
  tf2_ros
  tf2_geometry_msgs)
target_compile_definitions(aruco_bt_action PRIVATE BT_PLUGIN_EXPORT)

cmr_add_node(pan_tilt_node 
  SOURCES 
  src/pan_tilt_node.cpp
  src/pan_tilt_node_main.cpp
  DEPENDS 
  rclcpp 
  std_msgs 
  cmr_msgs 
  cmr_utils
  cmr_fabric
  rclcpp_lifecycle)

# PHOBOS_APPEND
cmr_export()

ament_package()
