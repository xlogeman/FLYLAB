#pragma once

#include <string>
#include <vector>
#include <utility>
#include "track/tracking_session.hpp"

namespace flylab_vision
{
// 检测/分割的点选适配层。关联与锁定状态由同一个追踪器维护。
template<class Detection>
class TargetSelection
{
public:
  using Warning = TrackingSession::Report;
  TargetSelection() {configure({}, {}, {}, false);}

  void configure(
    const ReidConfig & cfg, const TrackParams & params, Warning warn, bool allow_reid = true)
  {
    warn_ = std::move(warn);
    session_.configure_yolo(
      cfg, params, TrackingSession::LoadFailure::FallBackToLight, warn_, {}, allow_reid);
  }

  void set_profile(TrackProfile profile) {session_.set_profile(profile);}
  bool locked() const {return session_.locked();}
  TrackingStatus status() const {return session_.status();}
  const char * phase() const {return session_.phase();}
  void reset() {session_.reset();}
  std::string performance(const FrameMetrics & frame) const {return session_.performance(frame);}

  // 空白点击保留选定。返回值只在当前帧有效。
  const Detection * update(
    const cv::Mat & bgr, const std::vector<Detection> & dets,
    const cv::Point * click = nullptr)
  {
    session_.begin_frame();
    if (click) {
      const auto result = session_.select_at(bgr, dets, *click);
      if (result.outcome == TrackingSession::Click::Selected) {return &dets.at(result.index);}
      if (result.outcome == TrackingSession::Click::Failed && warn_) {
        warn_("目标裁块无效，已取消选定");
      }
      if (result.outcome == TrackingSession::Click::Failed) {return nullptr;}
    }
    if (!locked()) {return nullptr;}

    // 保持原始顺序，按返回索引取实例。类别过滤由 YoloTracker 负责。
    const auto match = session_.update(bgr, dets);
    return match.has ? &dets.at(match.detection_index) : nullptr;
  }

private:
  TrackingSession session_;
  Warning warn_;
};
}  // namespace flylab_vision
