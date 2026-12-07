cmake_minimum_required(VERSION 3.16)
project(rc10_perception)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2 REQUIRED)
find_package(geometry_msgs REQUIRED)

# Gazebo's ROS vendor drops headers outside the ament prefixes. A link-mounted
# RGB-D sensor on the spawned robot never tracks its link, so follow_cameras
# drives the world models with a persistent /world/<name>/set_pose client.
set(gz_prefix /opt/ros/jazzy/opt)
add_executable(follow_cameras src/follow_cameras.cpp)
ament_target_dependencies(follow_cameras rclcpp tf2_ros tf2 geometry_msgs)
target_include_directories(follow_cameras PRIVATE
  ${gz_prefix}/gz_transport_vendor/include/gz/transport13
  ${gz_prefix}/gz_msgs_vendor/include/gz/msgs10
  ${gz_prefix}/gz_utils_vendor/include/gz/utils2)
target_link_directories(follow_cameras PRIVATE
  ${gz_prefix}/gz_transport_vendor/lib
  ${gz_prefix}/gz_msgs_vendor/lib
  ${gz_prefix}/gz_utils_vendor/lib)
target_link_libraries(follow_cameras gz-transport13 gz-msgs10 gz-utils2 protobuf)
set_target_properties(follow_cameras PROPERTIES
  BUILD_RPATH "${gz_prefix}/gz_transport_vendor/lib;${gz_prefix}/gz_msgs_vendor/lib;${gz_prefix}/gz_utils_vendor/lib"
  INSTALL_RPATH "${gz_prefix}/gz_transport_vendor/lib;${gz_prefix}/gz_msgs_vendor/lib;${gz_prefix}/gz_utils_vendor/lib")

install(TARGETS follow_cameras DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/optical_cloud.py DESTINATION lib/${PROJECT_NAME})
ament_package()
