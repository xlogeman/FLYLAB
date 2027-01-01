#pragma once

#include <chrono>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>
#include <string_view>
#include "track/tracking_status.hpp"

namespace flylab_vision
{
struct TrackMeasurements
{
  static constexpr double missing = std::numeric_limits<double>::quiet_NaN();
  bool follow = false;
  double pitch = missing, distance = missing, horizontal = missing;
  double latitude = missing, longitude = missing;
};

class TrackPanel
{
public:
  using Clock = std::chrono::steady_clock;

  bool due(bool force, Clock::time_point now = Clock::now())
  {
    if (!force && now - last_ < std::chrono::milliseconds(33)) {return false;}
    last_ = now;
    return true;
  }

  template<class AppendFields>
  static std::string json(
    std::string_view source, TrackingStatus status, double width, double height,
    const TrackMeasurements & m, AppendFields append)
  {
    std::ostringstream os;
    os << "{\"src\":\"" << source << "\"," << status
       << ",\"state\":\"" << status.phase << "\",";
    append(os);
    os << ",\"w\":" << num(width, 0) << ",\"h\":" << num(height, 0)
       << ",\"follow\":" << (m.follow ? 1 : 0)
       << ",\"pitch\":" << num(m.pitch)
       << ",\"dist\":" << num(m.distance)
       << ",\"dist_h\":" << num(std::isfinite(m.distance) ? m.horizontal : TrackMeasurements::missing)
       << ",\"tlat\":" << num(m.latitude, 6)
       << ",\"tlon\":" << num(m.longitude, 6) << "}";
    return os.str();
  }

  static std::string num(double value, int precision = 1)
  {
    if (!std::isfinite(value)) {return "null";}
    std::ostringstream os;
    os << std::fixed << std::setprecision(precision) << value;
    return os.str();
  }

private:
  Clock::time_point last_{};
};
}  // namespace flylab_vision
