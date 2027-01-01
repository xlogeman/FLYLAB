#pragma once

#include <algorithm>
#include <iomanip>
#include <sstream>
#include <vector>
#include "detect/yolo_detector.hpp"
#include "segment/yolo_segment.hpp"
#include "track/tracking_status.hpp"

namespace flylab_vision
{
// Keep the existing panel protocol: detect counts displayed boxes, seg counts all instances.
inline size_t panel_count(const std::vector<YoloDetection> & visible, size_t)
{
  return visible.size();
}

inline size_t panel_count(const std::vector<YoloSegmentDetection> &, size_t total)
{
  return total;
}

inline double panel_area(const YoloDetection & d) {return d.box.area();}
inline double panel_area(const YoloSegmentDetection & d)
{
  return d.mask.empty() ? 0 : cv::countNonZero(d.mask);
}

template<class Detection>
std::string yolo_panel_json(
  const char * source, const std::vector<Detection> & visible, size_t total,
  double frame_area, const std::string & performance, TrackingStatus status)
{
  std::vector<const Detection *> sorted;
  sorted.reserve(visible.size());
  for (const auto & item : visible) {sorted.push_back(&item);}
  std::sort(sorted.begin(), sorted.end(),
    [](const auto * a, const auto * b) {return a->conf > b->conf;});

  std::ostringstream os;
  os << "{\"src\":\"" << source << "\",\"count\":" << panel_count(visible, total)
     << performance << "," << status << ",\"items\":[" << std::fixed;
  const size_t n = std::min<size_t>(sorted.size(), 3);
  for (size_t i = 0; i < n; ++i) {
    const auto & item = *sorted[i];
    const auto & box = item.box;
    const float area = frame_area > 0 ?
      static_cast<float>(100.0 * panel_area(item) / frame_area) : 0.f;
    if (i) {os << ',';}
    os << "{\"cls\":\"" << item.name << "\",\"conf\":" << std::setprecision(2) << item.conf
       << std::setprecision(0) << ",\"x\":" << box.x + box.width / 2.f
       << ",\"y\":" << box.y + box.height / 2.f
       << ",\"w\":" << box.width << ",\"h\":" << box.height
       << ",\"area\":" << std::setprecision(1) << area << "}";
  }
  os << "]}";
  return os.str();
}
}  // namespace flylab_vision
