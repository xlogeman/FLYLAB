#pragma once

#include <vector>
#include "common/target_hit.hpp"
#include "track/tracking_status.hpp"
#include "track/tracker_runtime.hpp"

namespace flylab_vision
{
class TrackingSession
{
public:
  using LoadFailure = TrackerRuntime::LoadFailure;
  using Report = TrackerRuntime::Report;

  void configure_yolo(
    const ReidConfig & cfg, TrackParams params, LoadFailure failure,
    Report warning, Report error = {}, bool allow_reid = true)
  {
    runtime_.configure_yolo(cfg, params, failure, std::move(warning), std::move(error), allow_reid);
    clear_state();
  }

  void configure_fixed(std::unique_ptr<ITargetTracker> tracker)
  {
    runtime_.configure_fixed(std::move(tracker));
    clear_state();
  }

  bool set_profile(TrackProfile next)
  {
    if (!runtime_.set_profile(next)) {return false;}
    clear_state();
    return true;
  }

  bool loaded() const {return runtime_.get() != nullptr;}
  bool locked() const {return runtime_.get() && runtime_.get()->tracking();}
  const char * phase() const {return locked() ? phase_ : "IDLE";}
  void begin_frame() {if (runtime_.get()) {runtime_.get()->begin_frame();}}
  TrackingStatus status(bool pending_roi = false) const
  {
    if (!locked()) {return {false, pending_roi ? "SELECTED" : "IDLE"};}
    return {true, phase_};
  }
  const cv::Rect2f & last_box() const {return last_box_;}
  void reset()
  {
    if (runtime_.get()) {runtime_.get()->reset();}
    clear_state();
  }

  enum class Click {Blank, Selected, Failed};

  struct ClickResult
  {
    Click outcome;
    std::size_t index = 0;  // 仅 Selected 时有效, 为候选数组原顺序下标
  };

  static TrackState initial_observation(TrackCandidates choices, std::size_t index)
  {
    const auto d = choices[index];
    TrackState state;
    state.has = true;
    state.box = d.box;
    state.name = d.name;
    state.conf = d.conf;
    state.detection_index = static_cast<int>(index);
    return state;
  }

  template<class Detection>
  ClickResult select_at(
    const cv::Mat & frame, const std::vector<Detection> & choices, cv::Point point)
  {
    const auto * hit = target_at(choices, point.x, point.y);
    if (!hit) {return {Click::Blank};}
    if (!select(frame, tracking_box(*hit), hit->class_id)) {return {Click::Failed};}
    return {Click::Selected, static_cast<std::size_t>(hit - choices.data())};
  }

  bool select(const cv::Mat & frame, const cv::Rect2f & box, int class_id = -1)
  {
    if (!runtime_.prepare_selection()) {return false;}
    if (!runtime_.get()->set_target(frame, box, class_id)) {
      reset();
      return false;
    }
    last_box_ = box;
    phase_ = "TRACK";
    return true;
  }

  TrackState update(const cv::Mat & frame, TrackCandidates candidates)
  {
    const auto state = runtime_.get() ? runtime_.get()->update(frame, candidates) : TrackState{};
    if (state.has) {last_box_ = state.box;}
    phase_ = state.phase();
    return state;
  }

  std::string performance(const FrameMetrics & frame) const {return runtime_.performance(frame);}

private:
  void clear_state()
  {
    last_box_ = {};
    phase_ = "IDLE";
  }

  TrackerRuntime runtime_;
  cv::Rect2f last_box_;
  const char * phase_ = "IDLE";
};
}  // namespace flylab_vision
