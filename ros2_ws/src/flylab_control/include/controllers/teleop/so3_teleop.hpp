#pragma once
#include <flylab_control/controllers/so3/so3_controller.hpp>
#include <flylab_control/controllers/teleop/attitude_mapper.hpp>

namespace flylab_control
{
struct So3MotionLimits
{
  double horizontal = 2.0;
  double vertical = 1.0;
  double acceleration = 1.5;
  bool valid() const;
};

// World ENU reference, body-relative stick input. One instance per takeover.
class So3Teleop
{
public:
  enum class Failure {None, Period, State, Input, Tracking, Controller};
  static constexpr double max_period = 0.25;
  static constexpr double max_error = 3.0;
  Failure lastFailure() const {return failure_;}
  So3Teleop(const So3Config & config, const Eigen::Vector3d & position, double yaw,
    So3MotionLimits limits = {});
  std::optional<So3Output> step(
    const So3State & state, StickInput stick, double yaw_rate, double dt);
  // Change the requested speed envelope without resetting position or yaw.
  void setSpeedLimits(double horizontal, double vertical)
  {
    const So3MotionLimits next{horizontal, vertical, limits_.acceleration};
    if (next.valid()) {limits_ = next;}
  }
  const So3Reference & reference() const {return ref_;}

private:
  Failure failure_ = Failure::None;
  So3Controller controller_;
  So3MotionLimits limits_;
  So3Reference ref_;
};
}
