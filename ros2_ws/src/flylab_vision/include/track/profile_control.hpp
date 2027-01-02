#pragma once

#include <mutex>
#include <optional>
#include <utility>
#include <chrono>
#include <string>
#include "track/track_profile.hpp"
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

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
    const auto now = std::chrono::steady_clock::now();
    if (first_frame_ == std::chrono::steady_clock::time_point{}) {first_frame_ = now;}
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
  std::chrono::steady_clock::time_point first_frame_{};
  std::mutex mutex_;
  bool received_ = false;
  std::optional<TrackProfile> pending_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
};
}  // namespace flylab_vision
