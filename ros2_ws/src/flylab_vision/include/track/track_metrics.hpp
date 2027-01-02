#pragma once
#include <chrono>
#include <cstddef>
#include <cmath>
#include <sstream>
#include <string>
#include "track/track_profile.hpp"

namespace flylab_vision
{
using TrackClock = std::chrono::steady_clock;
inline double elapsed_ms(TrackClock::time_point start)
{
  return std::chrono::duration<double, std::milli>(TrackClock::now() - start).count();
}

struct TrackMetrics
{
  double reid_ms = 0, motion_ms = 0;
  int crops = 0, missed = 0, gallery = 0;
  float similarity = -1;
};

// FPS 按实际处理帧间隔平滑，独立于面板发布频率。
class FrameMetrics
{
public:
  // Count all model results before target selection filters the visible set.
  template<class Infer>
  auto measure(Infer infer)
  {
    begin();
    auto results = infer();
    inference_ = elapsed_ms(start_);
    count_ = results.size();
    return results;
  }

  std::size_t count() const {return count_;}

  std::string json(
    const TrackMetrics & m, TrackProfile profile, TrackProfile requested) const
  {
    const auto & spec = profile_spec(profile);
    std::ostringstream out;
    out.precision(5);
    out << ",\"perf\":{\"fps\":" << (interval_ > 0 ? 1 / interval_ : 0)
        << ",\"infer_ms\":" << inference_ << ",\"reid\":" << spec.reid
        << ",\"profile\":\"" << spec.name << "\""
        << ",\"requested_profile\":\"" << profile_name(requested) << "\""
        << ",\"reid_ms\":" << m.reid_ms << ",\"motion_ms\":" << m.motion_ms
        << ",\"crops\":" << m.crops << ",\"missed\":" << m.missed
        << ",\"gallery\":" << m.gallery;
    if (std::isfinite(m.similarity) && m.similarity >= 0) {
      out << ",\"similarity\":" << m.similarity;
    }
    out << "}";
    return out.str();
  }

private:
  void begin()
  {
    const auto now = TrackClock::now();
    const double dt = std::chrono::duration<double>(now - start_).count();
    if (start_ == TrackClock::time_point{} || dt > 2) {
      interval_ = 0;
    } else if (dt > 0) {
      interval_ = interval_ > 0 ? 0.85 * interval_ + 0.15 * dt : dt;
    }
    start_ = now;
  }

  std::size_t count_ = 0;
  TrackClock::time_point start_{};
  double interval_ = 0, inference_ = 0;
};
}  // namespace flylab_vision
