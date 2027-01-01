#pragma once

#include <atomic>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include "common/reid_target_lock.hpp"

namespace flylab_vision
{
// ROS 回调仅缓存选择，下一帧由推理线程应用。
class ProfileControl
{
public:
  void subscribe(rclcpp::Node & node)
  {
    sub_ = node.create_subscription<std_msgs::msg::String>(
      "/flylab/track_profile", rclcpp::QoS(1).reliable().transient_local(),
      [this](const std_msgs::msg::String & msg) {
        for (auto p : {TrackProfile::Light, TrackProfile::Standard,
          TrackProfile::Stabilized, TrackProfile::Enhanced})
        {
          if (msg.data == profile_name(p)) {
            requested_.store(p);
            received_.store(true);
            break;
          }
        }
      });
  }

  // Latched ROI and profile are delivered independently. Keep pending selections
  // until the first profile arrives, with a bounded grace period for standalone use.
  bool ready()
  {
    if (received_.load()) {return true;}
    const auto now = TrackClock::now();
    if (first_frame_ == TrackClock::time_point{}) {first_frame_ = now;}
    return now - first_frame_ >= std::chrono::milliseconds(500);
  }

  bool changed()
  {
    const auto next = requested_.load();
    if (next == current) {return false;}
    current = next;
    return true;
  }
  TrackProfile current = TrackProfile::Enhanced;

private:
  TrackClock::time_point first_frame_{};
  std::atomic<bool> received_{false};
  std::atomic<TrackProfile> requested_{TrackProfile::Enhanced};
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
};

inline void configure_motion(rclcpp::Node & node, TrackParams & p)
{
  p.camera_motion = node.declare_parameter<bool>("camera_motion", p.camera_motion);
  p.search_after = node.declare_parameter<int>("search_after", p.search_after);
  p.recovery_thres = node.declare_parameter<double>("recovery_thres", p.recovery_thres);
  p.ambiguity_margin = node.declare_parameter<double>("ambiguity_margin", p.ambiguity_margin);
}

template<class Detection>
void configure_selection(
  rclcpp::Node & node, ReidTargetLock<Detection> & lock,
  const std::string & model, bool cuda)
{
  const bool enabled = node.declare_parameter<bool>("use_reid", true);
  ReidConfig cfg;
  cfg.model_path = node.declare_parameter<std::string>("reid_model", model);
  cfg.use_cuda = cuda;
  TrackParams params;
  configure_motion(node, params);
  params.match_thres = node.declare_parameter<double>("match_thres", params.match_thres);
  params.iou_gate = node.declare_parameter<double>("iou_gate", params.iou_gate);
  params.max_scan = node.declare_parameter<int>("max_scan", params.max_scan);
  if (enabled) {
    lock.configure(cfg, params, [logger = node.get_logger()](const std::string & msg) {
      RCLCPP_WARN(logger, "%s", msg.c_str());
    });
  }
}
}  // namespace flylab_vision
