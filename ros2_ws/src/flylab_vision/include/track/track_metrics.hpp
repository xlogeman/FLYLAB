#pragma once
#include <chrono>
#include <cmath>
#include <sstream>
#include <string>

namespace flylab_vision
{
enum class TrackProfile {Light, Standard, Stabilized, Enhanced};
inline const char * profile_name(TrackProfile p)
{
  switch (p) {
    case TrackProfile::Light: return "light";
    case TrackProfile::Standard: return "standard";
    case TrackProfile::Stabilized: return "stabilized";
    default: return "enhanced";
  }
}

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

  void detected() {inference_ = elapsed_ms(start_);}

  std::string json(const TrackMetrics & m, bool reid = true,
    TrackProfile profile = TrackProfile::Enhanced) const
  {
    std::ostringstream out;
    out.precision(5);
    out << ",\"perf\":{\"fps\":" << (interval_ > 0 ? 1 / interval_ : 0)
        << ",\"infer_ms\":" << inference_ << ",\"reid\":" << reid
        << ",\"profile\":\"" << (reid ? profile_name(profile) : "light") << "\""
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
  TrackClock::time_point start_{};
  double interval_ = 0, inference_ = 0;
};
}  // namespace flylab_vision
