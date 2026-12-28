#pragma once
#include <Eigen/Geometry>
#include <optional>

namespace flylab_control
{
// Same output contract as So3Output. Body FLU to world ENU, collective in [0,1].
struct AttitudeCommand
{
  Eigen::Quaterniond orientation;
  double thrust;
};

struct StickInput
{
  double forward, right, up, left_yaw;
};

struct AttitudeLimits
{
  double hover, span, tilt_rad, yaw_rate;
  bool valid() const;
};

class AttitudeMapper
{
public:
  explicit AttitudeMapper(AttitudeLimits limits) : limits_(limits) {}
  void reset(double yaw_enu) {yaw_ = yaw_enu;}
  std::optional<AttitudeCommand> step(StickInput axes, double dt);

private:
  AttitudeLimits limits_;
  double yaw_ = 0;
};
}  // namespace flylab_control
