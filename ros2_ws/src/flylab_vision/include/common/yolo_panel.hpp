#pragma once

#include <algorithm>
#include <iomanip>
#include <sstream>
#include <vector>
#include "track/tracking_status.hpp"

namespace flylab_vision
{
template<class Detection>
size_t panel_count(const std::vector<Detection> & visible, size_t)
{
  return visible.size();
}

template<class Detection>
double panel_area(const Detection & d) {return d.box.area();}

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
