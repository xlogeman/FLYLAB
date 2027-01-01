#pragma once

#include "yolo_session.hpp"

namespace flylab_vision::yolo
{
struct Candidate
{
  cv::Rect2f box, box_lb;
  float conf;
  int cls, anchor;
};

// mask_channels 为零时使用检测的像素框规则，否则保留分割裁剪所需的浮点框。
struct Predictions
{
  const float * data;
  Layout layout;
  int mask_channels = 0;

  float at(int channel, int anchor) const
  {
    return layout.channel_major ?
      data[static_cast<size_t>(channel) * layout.anchors + anchor] :
      data[static_cast<size_t>(anchor) * layout.channels + channel];
  }

  std::vector<Candidate> decode(
    const Input & input, cv::Size size, float confidence, float iou,
    const std::vector<int> & classes) const;
};
}  // namespace flylab_vision::yolo
