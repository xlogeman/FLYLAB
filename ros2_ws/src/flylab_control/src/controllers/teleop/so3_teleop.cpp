#include <flylab_control/controllers/teleop/so3_teleop.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace flylab_control
{
bool So3MotionLimits::valid() const
{
  return horizontal > 0 && vertical > 0 && acceleration > 0 &&
         std::isfinite(horizontal) && std::isfinite(vertical) && std::isfinite(acceleration);
}

So3Teleop::So3Teleop(const So3Config & config, const Eigen::Vector3d & position, double yaw,
  So3MotionLimits limits)
: controller_(config), limits_(limits)
{
  if (!limits_.valid()) {throw std::invalid_argument("Invalid SO(3) motion limits");}
  ref_.position = position;
  ref_.yaw = yaw;
}

std::optional<So3Output> So3Teleop::step(
  const So3State & state, StickInput a, double yaw_rate, double dt)
{
  failure_ = Failure::None;
  if (!(dt >= 0 && dt <= max_period)) {
    failure_ = Failure::Period;
    return std::nullopt;
  }
  if (!state.velocity.allFinite() || !state.position.allFinite()) {
    failure_ = Failure::State;
    return std::nullopt;
  }
  if (!std::isfinite(yaw_rate)) {
    failure_ = Failure::Input;
    return std::nullopt;
  }
  for (double axis : {a.forward, a.right, a.up, a.left_yaw}) {
    if (!(std::abs(axis) <= 1)) {
      failure_ = Failure::Input;
      return std::nullopt;
    }
  }

  ref_.yaw = std::remainder(ref_.yaw + a.left_yaw * yaw_rate * dt, 2 * M_PI);
  const double c = std::cos(ref_.yaw), s = std::sin(ref_.yaw);
  const double scale = limits_.horizontal / std::max(1.0, std::hypot(a.forward, a.right));
  const Eigen::Vector3d desired(scale * (c*a.forward + s*a.right),
    scale * (s*a.forward - c*a.right), limits_.vertical * a.up);
  const Eigen::Vector3d delta = desired - ref_.velocity;
  const double distance = delta.norm();
  const auto previous = ref_.velocity;
  if (distance <= limits_.acceleration * dt) {
    ref_.velocity = desired;
  } else {
    ref_.velocity += delta * (limits_.acceleration * dt / distance);
  }
  ref_.acceleration.setZero();
  if (dt > 0) {ref_.acceleration = (ref_.velocity - previous) / dt;}
  // Once braking finishes, keep the stopping point fixed, even under disturbance.
  ref_.position += 0.5 * dt * (previous + ref_.velocity);
  // Reject estimator jumps or a runaway reference instead of chasing it.
  if ((ref_.position - state.position).norm() > max_error) {
    failure_ = Failure::Tracking;
    return std::nullopt;
  }
  auto output = controller_.compute(state, ref_);
  if (!output) {failure_ = Failure::Controller;}
  return output;
}
}
