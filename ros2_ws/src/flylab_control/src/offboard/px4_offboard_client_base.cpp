// Copyright 2026 flylab
#include <flylab_control/offboard/px4_offboard_client_base.hpp>

namespace flylab_control
{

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
