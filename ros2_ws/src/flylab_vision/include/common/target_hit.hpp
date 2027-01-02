// Copyright 2026 flylab
#ifndef FLYLAB_VISION__COMMON__TARGET_HIT_HPP_
#define FLYLAB_VISION__COMMON__TARGET_HIT_HPP_

#include <cmath>
#include <vector>
#include <opencv2/core.hpp>

namespace flylab_vision
{
template<class Detection>
bool mask_hit(const Detection &, int, int) {return false;}

inline bool box_hit(const cv::Rect2f & box, cv::Point2f p) {return box.contains(p);}
inline float hit_area(const cv::Rect2f & box) {return box.area();}
inline float hit_area(const cv::RotatedRect & box) {return box.size.area();}

inline bool box_hit(const cv::RotatedRect & box, cv::Point2f p)
{
  const auto delta = p - box.center;
  const double angle = box.angle * CV_PI / 180.0;
  const double c = std::cos(angle), s = std::sin(angle);
  return std::abs(c * delta.x + s * delta.y) <= box.size.width / 2 &&
         std::abs(c * delta.y - s * delta.x) <= box.size.height / 2;
}

// 返回值仅在当前帧候选列表有效期间使用。掩膜命中优先，同级取最小框。
template<class Detection>
const Detection * target_at(const std::vector<Detection> & dets, int u, int v)
{
  const Detection * best = nullptr;
  bool best_mask = false;
  for (const auto & d : dets) {
    const bool mask = mask_hit(d, u, v);
    if (!mask && !box_hit(d.box, cv::Point2f(u, v))) {
      continue;
    }
    if (!best || (mask && !best_mask) ||
      (mask == best_mask && hit_area(d.box) < hit_area(best->box)))
    {
      best = &d;
      best_mask = mask;
    }
  }
  return best;
}

}  // namespace flylab_vision

#endif  // FLYLAB_VISION__COMMON__TARGET_HIT_HPP_
