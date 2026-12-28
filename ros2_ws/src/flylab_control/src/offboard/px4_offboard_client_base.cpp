// Copyright 2026 flylab
#include <flylab_control/offboard/px4_offboard_client_base.hpp>

namespace flylab_control
{

bool Px4OffboardClientBase::sendAttitudeThrustENU(const AttitudeThrustENU & t)
{
  if (!std::isfinite(t.thrust) || t.thrust < 0.0 || t.thrust > 1.0) {
    return false;
  }
  const double norm = std::hypot(std::hypot(t.w, t.x), std::hypot(t.y, t.z));
  // 只修正浮点舍入误差，拒绝明显异常的姿态输入。
  if (!std::isfinite(norm) || std::abs(norm - 1.0) > 1e-3) {
    return false;
  }
  return publishAttitudeThrust({t.w / norm, t.x / norm, t.y / norm, t.z / norm, t.thrust});
}

double Px4OffboardClientBase::controlHeadingNED() const
{
  const auto a = attitudeNED();
  if (!a.valid) {
    return 0.0;
  }
  return std::atan2(
    2.0 * (a.w * a.z + a.x * a.y),
    1.0 - 2.0 * (a.y * a.y + a.z * a.z));
}

}  // namespace flylab_control
