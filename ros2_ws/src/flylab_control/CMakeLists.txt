cmake_minimum_required(VERSION 3.10)
project(flylab_control)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(quadrotor_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(composite_cbf REQUIRED)

# PX4 控制执行层
# - offboard 执行抽象 (MAVROS / uXRCE-DDS 双链路), 供 flylab_vision
#   (teleop / 视觉降落 / 追踪接管) 等控制飞机的节点复用;
#   CBF 安全滤波装饰器 (cbf_offboard_client.hpp) 经 composite_cbf::cbf_filter
#   下沉到执行层入口
# - 控制原语 (track/ marker/ common/) 与规划轨迹跟踪组件
#   (trajectory_tracker.hpp), 从 flylab_vision / flylab_flight 迁入,
#   不依赖任何视觉检测实现, 视觉侧经 gcs_topics.hpp 契约头对接
add_library(flylab_control STATIC
  src/offboard/px4_offboard_client_base.cpp
  src/offboard/px4_offboard_client_mavros.cpp
  src/offboard/px4_offboard_client_uxrce.cpp
  src/safety/cbf_offboard_client.cpp
  src/trajectory/trajectory_tracker.cpp
  src/track/track_takeover.cpp)
# Keep the same package-qualified includes in the build and install trees.
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/include")
execute_process(
  COMMAND "${CMAKE_COMMAND}" -E create_symlink "${CMAKE_CURRENT_SOURCE_DIR}/include"
          "${CMAKE_CURRENT_BINARY_DIR}/include/${PROJECT_NAME}"
  RESULT_VARIABLE link_result)
if(NOT link_result EQUAL 0)
  message(FATAL_ERROR "Could not create the flylab_control build include link")
endif()
# Standalone numerical component. No ROS, PX4 or transport dependencies.
add_library(flylab_control_math STATIC src/controllers/so3/so3_controller.cpp
  src/controllers/teleop/attitude_mapper.cpp
  src/controllers/teleop/so3_teleop.cpp)
target_compile_features(flylab_control_math PUBLIC cxx_std_17)
target_include_directories(flylab_control_math PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(flylab_control_math PUBLIC Eigen3::Eigen)
target_link_libraries(flylab_control PUBLIC
  flylab_control_math composite_cbf::cbf_filter ${OpenCV_LIBS})
ament_target_dependencies(
  flylab_control PUBLIC
  rclcpp rcl_interfaces px4_msgs geometry_msgs mavros_msgs sensor_msgs std_msgs quadrotor_msgs OpenCV)

install(TARGETS flylab_control flylab_control_math EXPORT export_flylab_control
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib)
install(DIRECTORY configs DESTINATION share/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

ament_export_targets(export_flylab_control HAS_LIBRARY_TARGET)
ament_export_dependencies(
  rclcpp rcl_interfaces px4_msgs geometry_msgs mavros_msgs sensor_msgs std_msgs
  quadrotor_msgs OpenCV composite_cbf Eigen3)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_so3_teleop test/test_so3_teleop.cpp)
  target_link_libraries(test_so3_teleop flylab_control_math)
  ament_add_gtest(test_attitude_mapper test/test_attitude_mapper.cpp)
  target_link_libraries(test_attitude_mapper flylab_control_math)
  ament_add_gtest(test_so3_controller test/test_so3_controller.cpp)
  target_link_libraries(test_so3_controller flylab_control_math)
  ament_add_gtest(test_attitude_thrust test/test_attitude_thrust.cpp)
  target_link_libraries(test_attitude_thrust flylab_control)
endif()

ament_package()
