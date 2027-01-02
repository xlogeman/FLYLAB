#pragma once

#include <vector>
#include "track/tracking_session.hpp"

namespace flylab_vision
{
// 检测和分割只借用当前帧的原始实例。空白点击保持锁定，命中帧不重复关联。
template<class Detection>
const Detection * update_selection(
  TrackingSession & session, const cv::Mat & frame, const std::vector<Detection> & dets,
  const cv::Point * click = nullptr, const TrackingSession::Report & warn = {})
{
  session.begin_frame();
  if (click) {
    const auto result = session.select_at(frame, dets, *click);
    if (result.outcome == TrackingSession::Click::Selected) {return &dets.at(result.index);}
    if (result.outcome == TrackingSession::Click::Failed) {
      if (warn) {warn("目标裁块无效，已取消选定");}
      return nullptr;
    }
  }
  if (!session.locked()) {return nullptr;}
  const auto match = session.update(frame, dets);
  return match.has && match.detection_index >= 0 ? &dets.at(match.detection_index) : nullptr;
}
}  // namespace flylab_vision
