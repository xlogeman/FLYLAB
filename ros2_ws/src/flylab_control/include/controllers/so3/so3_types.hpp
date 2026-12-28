// Copyright 2026 flylab
#pragma once

#include <Eigen/Geometry>

namespace flylab_control
{
// 位置 [m] / 速度 [m/s] / 前馈加速度 [m/s²] 一律 ENU 系
struct So3State
{
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
};

struct So3Reference
{
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
  Eigen::Vector3d acceleration = Eigen::Vector3d::Zero();  // 不含重力
  double yaw = 0.0;  // rad, 东=0, 逆时针为正
};

struct So3Config
{
  Eigen::Vector3d kp = Eigen::Vector3d::Zero();  // s^-2
  Eigen::Vector3d kv = Eigen::Vector3d::Zero();  // s^-1
  double hover_thrust = 0.0;  // 必填, 归一化悬停油门 (机型相关)
  double max_tilt_rad = 0.0;  // 必填, 严格取 (0, π/2)
  double gravity = 9.81;  // 与 YOPO-Tracker 同一约定
};

struct So3Output
{
  Eigen::Quaterniond orientation;  // body FLU → world ENU
  double thrust;  // 归一化总推力
  bool tilt_limited;
  bool thrust_limited;
};
}  // namespace flylab_control
