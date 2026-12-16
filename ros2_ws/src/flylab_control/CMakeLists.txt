cmake_minimum_required(VERSION 3.10)
project(flylab_control)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(quadrotor_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(composite_cbf REQUIRED)

# 纯头文件库: PX4 控制执行层
# - offboard 执行抽象 (MAVROS / uXRCE-DDS 双链路), 供 flylab_vision
#   (teleop / 视觉降落 / 追踪接管) 等控制飞机的节点复用;
#   CBF 安全滤波装饰器 (cbf_offboard_client.hpp) 经 composite_cbf::cbf_filter
#   下沉到执行层入口
# - 控制原语 (track/ marker/ common/) 与规划轨迹跟踪组件
#   (trajectory_tracker.hpp), 从 flylab_vision / flylab_flight 迁入,
#   不依赖任何视觉检测实现, 视觉侧经 gcs_topics.hpp 契约头对接
add_library(flylab_control INTERFACE)
target_include_directories(flylab_control INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIR})
target_link_libraries(flylab_control INTERFACE
  composite_cbf::cbf_filter ${OpenCV_LIBS})
ament_target_dependencies(
  flylab_control INTERFACE
  rclcpp px4_msgs geometry_msgs mavros_msgs sensor_msgs std_msgs quadrotor_msgs OpenCV)

install(TARGETS flylab_control EXPORT export_flylab_control)
install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_flylab_control HAS_LIBRARY_TARGET)
ament_export_dependencies(
  rclcpp px4_msgs geometry_msgs mavros_msgs sensor_msgs std_msgs
  quadrotor_msgs OpenCV composite_cbf)

ament_package()
