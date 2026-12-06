cmake_minimum_required(VERSION 3.16)
project(composite_cbf)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

find_package(Eigen3 REQUIRED)

include_directories(
    include
    ${EIGEN3_INCLUDE_DIR}
)

# ---------- CBF 核心滤波器库 (纯 Eigen, 无 ROS 依赖) ----------
# 供本包节点与其他包 (flylab_vision/teleop_node 内嵌滤波) 链接复用
add_library(cbf_filter src/CbfSafetyFilter.cpp)
target_include_directories(cbf_filter PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${EIGEN3_INCLUDE_DIR}
)
target_compile_features(cbf_filter PUBLIC cxx_std_17)

add_executable(composite_cbf_node src/CompositeCbfNode.cpp src/CbfSafetyFilter.cpp)

ament_target_dependencies(composite_cbf_node
    rclcpp
    geometry_msgs
    sensor_msgs
    mavros_msgs
    nav_msgs
)

install(TARGETS composite_cbf_node
    DESTINATION lib/${PROJECT_NAME}
)
install(TARGETS cbf_filter EXPORT export_${PROJECT_NAME}
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
)
install(DIRECTORY include/
    DESTINATION include
)
install(DIRECTORY launch config
    DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_targets(export_${PROJECT_NAME})
ament_package()
