#include <flylab_control/controllers/teleop/attitude_mapper.hpp>
#include <algorithm>
#include <cmath>

namespace flylab_control
{
bool AttitudeLimits::valid() const
{
  // 油门域: hover+span ≤ 1 (满杆不超满推), hover > span (负杆仍留余油)
  return span > 0 && hover > span && hover + span <= 1 &&
         tilt_rad > 0 && tilt_rad < M_PI_2 && yaw_rate > 0 && std::isfinite(yaw_rate);
}

std::optional<AttitudeCommand> AttitudeMapper::step(StickInput a, double dt)
{
  if (!limits_.valid() || !std::isfinite(yaw_) || !(dt >= 0 && dt <= 0.25)) {
    return std::nullopt;
  }
  for (double v : {a.forward, a.right, a.up, a.left_yaw}) {
    if (!(std::abs(v) <= 1)) {
      return std::nullopt;
    }
  }
  yaw_ = std::remainder(yaw_ + a.left_yaw * limits_.yaw_rate * dt, 2 * M_PI);
  // FLU 约定: roll+ 右滚, pitch+ 低头
  const double radius = std::hypot(a.forward, a.right);
  Eigen::Quaterniond q(Eigen::AngleAxisd(yaw_, Eigen::Vector3d::UnitZ()));
  if (radius > 0) {
    // 倾斜轴 = (右, 前, 0)/radius: 右杆绕 +x (右滚), 前杆绕 +y (低头);
    // 幅值随 radius 缩放, 对角输入与单轴同倾斜角 (不因斜向放大)
    q = q * Eigen::AngleAxisd(limits_.tilt_rad * std::min(radius, 1.0),
      Eigen::Vector3d(a.right / radius, a.forward / radius, 0));
  }
  return AttitudeCommand{q, limits_.hover + limits_.span * a.up};
}
}  // namespace flylab_control
