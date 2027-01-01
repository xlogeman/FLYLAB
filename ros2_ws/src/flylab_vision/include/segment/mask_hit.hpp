// Copyright 2026 flylab
#ifndef FLYLAB_VISION__SEGMENT__MASK_HIT_HPP_
#define FLYLAB_VISION__SEGMENT__MASK_HIT_HPP_

#include <cstdint>
#include "common/target_hit.hpp"
#include "segment/yolo_segment.hpp"

namespace flylab_vision
{
inline bool mask_hit(const YoloSegmentDetection & d, int u, int v)
{
  return !d.mask.empty() && v >= 0 && v < d.mask.rows && u >= 0 &&
         u < d.mask.cols && d.mask.at<uint8_t>(v, u) != 0;
}

}  // namespace flylab_vision

#endif  // FLYLAB_VISION__SEGMENT__MASK_HIT_HPP_
