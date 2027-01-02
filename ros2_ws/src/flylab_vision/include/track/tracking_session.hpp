#pragma once

#include <exception>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>
#include "common/target_hit.hpp"
#include "track/tracking_status.hpp"
#include "track/tracker_factory.hpp"

namespace flylab_vision
{
// 单帧线程独占。固定模板追踪器立即注入，YOLO 在首次选定时加载。
class TrackingSession
{
public:
  enum class LoadFailure {FallBackToLight, RejectSelection};
  using Report = std::function<void(const std::string &)>;

  void configure_yolo(
    const ReidConfig & cfg, TrackParams params, LoadFailure failure,
    Report warning, Report error = {}, bool allow_reid = true)
  {
    *this = TrackingSession{};
    requested_profile_ = params.profile;
    retry_on_select_ = false;
    allow_reid_ = allow_reid;
    if (!allow_reid_) {params.profile = TrackProfile::Light;}
    active_profile_ = params.profile;
    failure_ = failure;
    warning_ = std::move(warning);
    error_ = std::move(error);
    // 延迟构造也让仅使用模板追踪的节点不必链接 YOLO 追踪库。
    create_ = [cfg, params](TrackProfile profile) mutable {
        params.profile = profile;
        return make_tracker(cfg, params);
      };
    cuda_requested_ = cfg.use_cuda;
  }

  void configure_fixed(std::unique_ptr<ITargetTracker> tracker)
  {
    *this = TrackingSession{};
    tracker_ = std::move(tracker);
  }

  // 返回 true 表示切换跨越了 ReID 边界，调用方也需清除显示缓存。
  bool set_profile(TrackProfile next)
  {
    if (!create_) {return false;}
    const auto previous = requested_profile_;
    requested_profile_ = next;
    retry_on_select_ = false;
    if (!allow_reid_ || next == active_profile_) {return false;}
    // 降级后重发同档位不打断存活的轻量追踪, 记一次重试等下次点选时执行
    if (previous == next) {
      retry_on_select_ = true;
      return false;
    }
    const bool reselect = requires_reselection(active_profile_, next);
    if (reselect) {
      tracker_.reset();
      last_box_ = {};
    } else if (tracker_) {
      tracker_->set_profile(next);
    }
    active_profile_ = next;
    return reselect;
  }

  bool prepare()
  {
    if (tracker_) {return true;}
    if (!create_) {return false;}
    try {
      tracker_ = create_(active_profile_);
    } catch (const std::exception & e) {
      if (failure_ == LoadFailure::RejectSelection) {
        if (error_) {error_(e.what());}
        return false;
      }
      if (active_profile_ == TrackProfile::Light) {throw;}
      tracker_ = create_(TrackProfile::Light);
      active_profile_ = TrackProfile::Light;
      if (warning_) {warning_(std::string("ReID 加载失败，已切换轻量档: ") + e.what());}
    }
    if (active_profile_ != TrackProfile::Light && cuda_requested_ &&
      !tracker_->cuda_active() && warning_)
    {
      warning_("ReID 已回退 CPU: " + tracker_->cuda_error());
    }
    return true;
  }

  bool locked() const {return tracker_ && tracker_->tracking();}
  const char * phase() const {return locked() ? phase_ : "IDLE";}
  void begin_frame() {if (tracker_) {tracker_->begin_frame();}}
  TrackingStatus status(bool pending_roi = false) const
  {
    if (!locked()) {return {false, pending_roi ? "SELECTED" : "IDLE"};}
    return {true, phase_};
  }
  const cv::Rect2f & last_box() const {return last_box_;}
  void reset()
  {
    if (tracker_) {tracker_->reset();}
    last_box_ = {};
    phase_ = "IDLE";
  }

  enum class Click {Blank, Selected, Failed};

  struct ClickResult
  {
    Click outcome;
    std::size_t index = 0;  // 仅 Selected 时有效, 为候选数组原顺序下标
  };

  template<class Detection>
  ClickResult select_at(
    const cv::Mat & frame, const std::vector<Detection> & choices, cv::Point point)
  {
    const auto * hit = target_at(choices, point.x, point.y);
    if (!hit) {return {Click::Blank};}
    if (!select(frame, hit->box, hit->class_id)) {return {Click::Failed};}
    return {Click::Selected, static_cast<std::size_t>(hit - choices.data())};
  }

  bool select(const cv::Mat & frame, const cv::Rect2f & box, int class_id = -1)
  {
    if (retry_on_select_) {
      retry_on_select_ = false;
      tracker_.reset();
      active_profile_ = requested_profile_;
    }
    if (!prepare()) {return false;}
    if (!tracker_->set_target(frame, box, class_id)) {
      reset();
      return false;
    }
    last_box_ = box;
    phase_ = "TRACK";
    return true;
  }

  TrackState update(const cv::Mat & frame, TrackCandidates candidates)
  {
    const auto state = tracker_ ? tracker_->update(frame, candidates) : TrackState{};
    if (state.has) {last_box_ = state.box;}
    phase_ = state.phase();
    return state;
  }

  std::string performance(const FrameMetrics & frame) const
  {
    return frame.json(tracker_ ? tracker_->metrics() : TrackMetrics{},
      active_profile_, requested_profile_);
  }

private:
  std::unique_ptr<ITargetTracker> tracker_;
  std::function<std::unique_ptr<ITargetTracker>(TrackProfile)> create_;
  Report warning_, error_;
  LoadFailure failure_ = LoadFailure::RejectSelection;
  bool retry_on_select_ = false;
  TrackProfile requested_profile_ = TrackProfile::Light;
  TrackProfile active_profile_ = TrackProfile::Light;
  bool allow_reid_ = false;
  bool cuda_requested_ = false;
  cv::Rect2f last_box_;
  const char * phase_ = "IDLE";
};
}  // namespace flylab_vision
