// Copyright 2026 flylab
#pragma once

#include <Eigen/Geometry>

namespace flylab_control
{
// Position [m], velocity [m/s] and feedforward acceleration [m/s²] are ENU.
struct So3State
{
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
};

struct So3Reference
{
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
  Eigen::Vector3d acceleration = Eigen::Vector3d::Zero();  // excludes gravity
  double yaw = 0.0;  // radians, east = 0, counterclockwise positive
};

struct So3Config
{
  Eigen::Vector3d kp = Eigen::Vector3d::Zero();  // s^-2
  Eigen::Vector3d kv = Eigen::Vector3d::Zero();  // s^-1
  double hover_thrust = 0.0;  // required, normalized, specific to the vehicle
  double max_tilt_rad = 0.0;  // required, strictly between 0 and pi/2
  double gravity = 9.81;  // same convention as YOPO-Tracker
};

struct So3Output
{
  Eigen::Quaterniond orientation;  // body FLU to world ENU
  double thrust;  // normalized collective
  bool tilt_limited;
  bool thrust_limited;
};
}  // namespace flylab_control
