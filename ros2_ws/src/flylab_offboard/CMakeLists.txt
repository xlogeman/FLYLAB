cmake_minimum_required(VERSION 3.10)
project(flylab_offboard)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)

# 纯头文件库: PX4 offboard 执行层公共抽象 (MAVROS / uXRCE-DDS 双链路),
# 供 flylab_vision (teleop / 视觉降落 / 追踪接管) 等控制飞机的节点复用
add_library(flylab_offboard INTERFACE)
target_include_directories(flylab_offboard INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(flylab_offboard INTERFACE rclcpp px4_msgs geometry_msgs mavros_msgs)

install(TARGETS flylab_offboard EXPORT export_flylab_offboard)
install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_flylab_offboard HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp px4_msgs geometry_msgs mavros_msgs)

ament_package()
