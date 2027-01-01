// Copyright 2026 flylab
#ifndef FLYLAB_VISION__COMMON__TARGET_LOCK_HPP_
#define FLYLAB_VISION__COMMON__TARGET_LOCK_HPP_

#include <vector>
#include <opencv2/core.hpp>

namespace flylab_vision
{
template<class Detection>
bool mask_hit(const Detection &, int, int) {return false;}

// 返回值仅在当前帧候选列表有效期间使用。掩膜命中优先，同级取最小框。
template<class Detection>
const Detection * target_at(const std::vector<Detection> & dets, int u, int v)
{
  const Detection * best = nullptr;
  bool best_mask = false;
  for (const auto & d : dets) {
    const bool mask = mask_hit(d, u, v);
    if (!mask && !d.box.contains(cv::Point2f(u, v))) {
      continue;
    }
    if (!best || (mask && !best_mask) ||
      (mask == best_mask && d.box.area() < best->box.area()))
    {
      best = &d;
      best_mask = mask;
    }
  }
  return best;
}

}  // namespace flylab_vision

#endif  // FLYLAB_VISION__COMMON__TARGET_LOCK_HPP_
