// Copyright 2026 flylab
#include <flylab_control/controllers/so3/so3_controller.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace flylab_control
{
So3Controller::So3Controller(const So3Config & c)
: config_(c)
{
  if (!c.kp.allFinite() || !c.kv.allFinite() ||
    (c.kp.array() < 0).any() || (c.kv.array() < 0).any() ||
    !(c.hover_thrust > 0 && c.hover_thrust < 1) ||
    !(c.max_tilt_rad > 0 && c.max_tilt_rad < std::acos(0.0)) ||
    !std::isfinite(c.gravity) || c.gravity <= 0)
  {
    throw std::invalid_argument("Invalid SO(3) gains, hover thrust, tilt limit or gravity");
  }
}

std::optional<So3Output> So3Controller::compute(
  const So3State & state, const So3Reference & ref) const
{
  const auto & c = config_;
  // Work in specific force (N/kg). The hover calibration absorbs vehicle mass.
  Eigen::Vector3d force = ref.acceleration +
    c.kp.cwiseProduct(ref.position - state.position) +
    c.kv.cwiseProduct(ref.velocity - state.velocity);
  const double vertical_acceleration = force.z();
  force.z() += c.gravity;
  if (!force.allFinite() || !std::isfinite(ref.yaw) || force.z() <= 1e-6) {
    return std::nullopt;
  }

  // Match YOPO's scaling of all non-gravity acceleration components.
  // At the cone boundary: s * horizontal = (g + s * az) * tan(max_tilt).
  const double horizontal = std::hypot(force.x(), force.y());
  const double slope = std::tan(c.max_tilt_rad);
  const double limit = force.z() * slope;
  if (!std::isfinite(horizontal) || !std::isfinite(limit)) {
    return std::nullopt;
  }
  const bool tilted = horizontal > limit;
  if (tilted) {
    const double scale = c.gravity * slope / (horizontal - vertical_acceleration * slope);
    if (!std::isfinite(scale) || scale <= 0.0) {
      return std::nullopt;
    }
    force.head<2>() *= scale;
    force.z() = c.gravity + scale * vertical_acceleration;
  }
  const double magnitude = force.stableNorm();
  const double thrust = c.hover_thrust * magnitude / c.gravity;
  if (!std::isfinite(thrust) || thrust <= 0) {
    return std::nullopt;
  }

  const Eigen::Vector3d z = force / magnitude;
  const Eigen::Vector3d heading(std::cos(ref.yaw), std::sin(ref.yaw), 0);
  const Eigen::Vector3d lateral = z.cross(heading);
  if (lateral.squaredNorm() < 1e-12) {
    return std::nullopt;
  }
  Eigen::Matrix3d rotation;
  rotation.col(2) = z;
  rotation.col(1) = lateral.normalized();
  rotation.col(0) = rotation.col(1).cross(z);
  return So3Output{Eigen::Quaterniond(rotation).normalized(),
    std::min(1.0, thrust), tilted, thrust > 1.0};
}
}  // namespace flylab_control
