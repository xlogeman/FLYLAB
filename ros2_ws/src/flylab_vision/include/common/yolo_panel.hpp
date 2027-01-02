#pragma once

#include <algorithm>
#include <opencv2/core.hpp>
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
void write_panel_box(std::ostream & os, const Detection & item, const cv::Rect2f & box,
  double frame_area)
{
  const double area = frame_area > 0 ? 100.0 * panel_area(item) / frame_area : 0.;
  os << std::setprecision(0) << ",\"x\":" << box.x + box.width / 2.f
     << ",\"y\":" << box.y + box.height / 2.f
     << ",\"w\":" << box.width << ",\"h\":" << box.height
     << ",\"area\":" << std::setprecision(1) << area;
}

template<class Detection>
void write_panel_box(std::ostream & os, const Detection &, const cv::RotatedRect & box, double)
{
  os << std::setprecision(0) << ",\"x\":" << box.center.x << ",\"y\":" << box.center.y
     << ",\"w\":" << box.size.width << ",\"h\":" << box.size.height
     << ",\"angle\":" << std::setprecision(1) << box.angle;
}

template<class Detection>
void write_panel_details(std::ostream &, const Detection &) {}

template<class Detection>
std::string yolo_panel_json(
  const char * source, const std::vector<Detection> & visible, size_t total,
  double frame_area, const std::string & performance, TrackingStatus status)
{
  std::vector<const Detection *> sorted;
  sorted.reserve(visible.size());
  for (const auto & item : visible) {sorted.push_back(&item);}
  std::stable_sort(sorted.begin(), sorted.end(),
    [](const auto * a, const auto * b) {return a->conf > b->conf;});

  std::ostringstream os;
  os << "{\"src\":\"" << source << "\",\"count\":" << panel_count(visible, total)
     << performance << "," << status << ",\"items\":[" << std::fixed;
  const size_t n = std::min<size_t>(sorted.size(), 3);
  for (size_t i = 0; i < n; ++i) {
    const auto & item = *sorted[i];
    const auto & box = item.box;
    if (i) {os << ',';}
    os << "{\"cls\":\"" << item.name << "\",\"conf\":" << std::setprecision(2) << item.conf;
    write_panel_box(os, item, box, frame_area);
    write_panel_details(os, item);
    os << "}";
  }
  os << "]}";
  return os.str();
}
}  // namespace flylab_vision
