#pragma once

#include <functional>
#include <memory>
#include <type_traits>
#include <utility>
#include "common/target_lock.hpp"
#include "track/tracker_factory.hpp"

namespace flylab_vision
{
// 检测/分割的点选适配层。关联与锁定状态由同一个追踪器维护。
template<class Detection>
class ReidTargetLock
{
public:
  using Warning = std::function<void(const std::string &)>;
  ReidTargetLock() {params_.profile = TrackProfile::Light;}

  void configure(
    const ReidConfig & cfg, const TrackParams & params, Warning warn, bool allow_reid = true)
  {
    tracker_.reset();
    cfg_ = cfg;
    params_ = params;
    warn_ = std::move(warn);
    allow_reid_ = allow_reid;
    if (!allow_reid_) {params_.profile = TrackProfile::Light;}
  }

  void set_profile(TrackProfile profile)
  {
    if (!allow_reid_ || params_.profile == profile) {return;}
    if (params_.profile == TrackProfile::Light || profile == TrackProfile::Light) {
      tracker_.reset();
    } else if (tracker_) {
      tracker_->set_profile(profile);
    }
    params_.profile = profile;
  }

  bool locked() const {return tracker_ && tracker_->tracking();}

  std::string performance(const FrameMetrics & frame) const
  {
    return frame.json(tracker_ ? tracker_->metrics() : TrackMetrics{},
      params_.profile != TrackProfile::Light, params_.profile);
  }

  const char * phase() const {return locked() ? phase_ : "IDLE";}

  void reset()
  {
    if (tracker_) {tracker_->reset();}
  }

  // 空白点击保留选定。返回值只在当前帧有效。
  const Detection * update(
    const cv::Mat & bgr, const std::vector<Detection> & dets,
    const cv::Point * click = nullptr)
  {
    if (tracker_) {tracker_->begin_frame();}
    const auto * hit = click ? target_at(dets, click->x, click->y) : nullptr;
    if (hit) {
      if (!tracker_) {create_tracker();}
      if (!tracker_->set_target(bgr, hit->box, hit->class_id)) {
        reset();
        if (warn_) {warn_("目标裁块无效，已取消选定");}
        return nullptr;
      }
      phase_ = "TRACK";
      return hit;
    }
    if (!locked()) {return nullptr;}

    // 保持原始顺序，按返回索引取实例。类别过滤由 YoloTracker 负责。
    TrackState match;
    if constexpr (std::is_same_v<Detection, YoloDetection>) {
      match = tracker_->update(bgr, dets);
    } else {
      std::vector<YoloDetection> boxes;
      boxes.reserve(dets.size());
      for (const auto & d : dets) {
        boxes.push_back({d.box, d.class_id, d.name, d.conf});
      }
      match = tracker_->update(bgr, boxes);
    }
    phase_ = match.phase();
    return match.has ? &dets.at(match.detection_index) : nullptr;
  }

private:
  void create_tracker()
  {
    if (params_.profile == TrackProfile::Light) {
      tracker_ = make_tracker(cfg_, params_);
      return;
    }
    try {
      tracker_ = make_tracker(cfg_, params_);
    } catch (const std::exception & e) {
      // 只降级当前档位。切换到其他外观档位后，下次点选允许重试。
      params_.profile = TrackProfile::Light;
      tracker_ = make_tracker(cfg_, params_);
      if (warn_) {warn_(std::string("ReID 加载失败，已切换轻量档: ") + e.what());}
      return;
    }
    if (cfg_.use_cuda && !tracker_->cuda_active() && warn_) {
      warn_("ReID 已回退 CPU: " + tracker_->cuda_error());
    }
  }

  const char * phase_ = "IDLE";
  bool allow_reid_ = false;
  ReidConfig cfg_;
  TrackParams params_;
  Warning warn_;
  std::unique_ptr<ITargetTracker> tracker_;
};
}  // namespace flylab_vision
