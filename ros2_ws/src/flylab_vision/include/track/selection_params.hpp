#pragma once

#include <mutex>
#include <optional>
#include <utility>
#include <chrono>
#include <string>
#include "track/track_profile.hpp"
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include "track/tracking_session.hpp"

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
        if (const auto profile = parse_profile(msg.data)) {
          std::lock_guard<std::mutex> guard(mutex_);
          pending_ = *profile;
        }
      });
  }

  // Latched ROI and profile are delivered independently. Keep pending selections
  // until the first profile arrives, with a bounded grace period for standalone use.
  bool ready()
  {
    std::lock_guard<std::mutex> guard(mutex_);
    if (received_ || pending_) {return true;}
    const auto now = TrackClock::now();
    if (first_frame_ == TrackClock::time_point{}) {first_frame_ = now;}
    return now - first_frame_ >= std::chrono::milliseconds(500);
  }

  // 降级后的重发请求不能被同值去重吞掉, 只在一帧内合并
  std::optional<TrackProfile> consume()
  {
    std::lock_guard<std::mutex> guard(mutex_);
    if (pending_) {received_ = true;}
    return std::exchange(pending_, std::nullopt);
  }

private:
  TrackClock::time_point first_frame_{};
  std::mutex mutex_;
  bool received_ = false;
  std::optional<TrackProfile> pending_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
};

struct TrackingConfig
{
  ReidConfig reid;
  TrackParams params;
};

inline TrackingConfig declare_tracking_config(
  rclcpp::Node & node, const std::string & model, bool cuda)
{
  TrackingConfig config;
  config.reid.model_path = node.declare_parameter<std::string>("reid_model", model);
  config.reid.use_cuda = cuda;
  auto & p = config.params;
  p.match_thres = node.declare_parameter<double>("match_thres", p.match_thres);
  p.iou_gate = node.declare_parameter<double>("iou_gate", p.iou_gate);
  p.max_scan = node.declare_parameter<int>("max_scan", p.max_scan);
  p.camera_motion = node.declare_parameter<bool>("camera_motion", p.camera_motion);
  p.search_after = node.declare_parameter<int>("search_after", p.search_after);
  p.recovery_thres = node.declare_parameter<double>("recovery_thres", p.recovery_thres);
  p.ambiguity_margin = node.declare_parameter<double>("ambiguity_margin", p.ambiguity_margin);
  return config;
}

inline void configure_selection(
  rclcpp::Node & node, TrackingSession & session,
  const std::string & model, bool cuda)
{
  const bool enabled = node.declare_parameter<bool>("use_reid", true);
  const auto [cfg, params] = declare_tracking_config(node, model, cuda);
  session.configure_yolo(
    cfg, params, TrackingSession::LoadFailure::FallBackToLight,
    [logger = node.get_logger()](const std::string & msg) {
      RCLCPP_WARN(logger, "%s", msg.c_str());
    }, {}, enabled);
}
}  // namespace flylab_vision
