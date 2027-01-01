#pragma once

#include <functional>
#include <memory>
#include <stdexcept>
#include "common/target_lock.hpp"
#include "track/yolo_tracker.hpp"

namespace flylab_vision
{
// 只在首次命中时创建推理会话。浏览时不推理，取消后复用会话。
template<class Detection>
class ReidTargetLock
{
public:
  using Warning = std::function<void(const std::string &)>;

  void configure(const ReidConfig & cfg, const TrackParams & params, Warning warn)
  {
    cfg_ = cfg;
    params_ = params;
    warn_ = std::move(warn);
    enabled_ = true;
  }

  void set_profile(TrackProfile profile)
  {
    if (params_.profile == profile) {return;}
    if (params_.profile == TrackProfile::Light || profile == TrackProfile::Light) {
      reset();
      tracker_.reset();
    } else if (tracker_) {
      tracker_->set_profile(profile);
    }
    params_.profile = profile;
    params_.camera_motion = profile == TrackProfile::Enhanced || profile == TrackProfile::Stabilized;
  }

  bool locked() const {return enabled_ ? class_id_ >= 0 : fallback_.locked();}

  std::string performance(const FrameMetrics & frame) const
  {
    return frame.json(tracker_ ? tracker_->metrics() : TrackMetrics{},
      enabled_ && params_.profile != TrackProfile::Light, params_.profile);
  }

  const char * phase() const
  {
    if (!locked()) {return "IDLE";}
    if (!enabled_) {return fallback_.state().has ? "TRACK" : "LOST";}
    return phase_;
  }

  void reset()
  {
    phase_ = "IDLE";
    class_id_ = -1;
    fallback_.reset();
    if (tracker_) {
      tracker_->reset();
    }
  }

  // 返回原候选的指针，仅当前帧有效。空白点击保留原选定。
  const Detection * update(
    const cv::Mat & bgr, const std::vector<Detection> & dets,
    const cv::Point * click = nullptr)
  {
    if (tracker_) {tracker_->begin_frame();}
    const auto * hit = click ? target_at(dets, click->x, click->y) : nullptr;
    if (hit && enabled_ && !tracker_) {
      try {
        tracker_ = std::make_unique<YoloTracker>(cfg_, params_);
        if (params_.profile != TrackProfile::Light && cfg_.use_cuda && !tracker_->cuda_active()) {
          warn_("ReID 已回退 CPU: " + tracker_->cuda_error());
        }
      } catch (const std::exception & e) {
        enabled_ = false;
        warn_(std::string("ReID 加载失败，本节点改用轻量关联: ") + e.what());
      }
    }
    if (!enabled_) {
      if (hit) {
        fallback_.select_at(dets, click->x, click->y);
        return hit;
      }
      return fallback_.update(dets).det;
    }
    if (hit) {
      if (!tracker_->set_target(bgr, hit->box, hit->class_id)) {
        reset();
        warn_("目标裁块无效，已取消选定");
        return nullptr;
      }
      phase_ = "TRACK";
      class_id_ = hit->class_id;
      return hit;
    }
    if (!locked()) {
      return nullptr;
    }

    // 仅复制框和元数据，不再次运行检测器，不按框坐标猜测掩膜归属。
    std::vector<YoloDetection> boxes;
    std::vector<const Detection *> originals;
    for (const auto & d : dets) {
      if (d.class_id == class_id_) {
        boxes.push_back({d.box, d.class_id, d.name, d.conf});
        originals.push_back(&d);
      }
    }
    const auto match = tracker_->update(bgr, boxes);
    phase_ = match.has ? "TRACK" : (match.searching ? "SEARCH" : "LOST");
    return match.has ? originals.at(match.detection_index) : nullptr;
  }

private:
  const char * phase_ = "IDLE";
  bool enabled_ = false;
  int class_id_ = -1;
  ReidConfig cfg_;
  TrackParams params_;
  Warning warn_;
  std::unique_ptr<YoloTracker> tracker_;
  TargetLock<Detection> fallback_;
};
}  // namespace flylab_vision
