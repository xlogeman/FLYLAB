#pragma once

#include <chrono>
#include <string>
#include <vector>
#include "common/display_vision_node.hpp"
#include "track/profile_control.hpp"
#include "track/tracking_config.hpp"
#include "track/target_selection.hpp"

namespace flylab_vision
{
// 点选筛选须在画面绘制或逐实例任务 (如 FaceXFormer) 之前执行:
// 锁定后 results 只留命中目标, 未锁定时原样通过。
class SelectableVisionNode : public DisplayVisionNode
{
protected:
  SelectableVisionNode(const char * name, const Hooks & hooks)
  : DisplayVisionNode(name, hooks)
  {
    const auto topic = declare_parameter<std::string>(
      "info_topic", flylab_control::topics::ALGO_INFO_TOPIC);
    info_pub_ = create_publisher<std_msgs::msg::String>(topic, 10);
    profile_.subscribe(*this);
  }

  void configure_tracking(bool cuda)
  {
    configure_selection(
      *this, session_, default_model_path("track", "yolo26s-reid.onnx"), cuda);
  }

  // Pending: ReID 未就绪, 不筛选也不发追踪状态; Skip: 旧帧, 不发标注;
  // All: 未锁定, 全量通过; Locked: 已锁定, results 只留命中 (无命中则清空)
  enum class SelectionFrame {Pending, Skip, All, Locked};

  template<class Detection>
  SelectionFrame filter_selection(const cv::Mat & bgr, std::vector<Detection> & results)
  {
    if (!profile_.ready()) {return SelectionFrame::Pending;}
    if (const auto next = profile_.consume()) {session_.set_profile(*next);}
    const auto request = consume_selection();
    if (!request) {return SelectionFrame::Skip;}
    if (request->cancel) {session_.reset();}
    const auto * hit = update_selection(
      session_, bgr, results, request->point ? &*request->point : nullptr,
      [this](const std::string & msg) {RCLCPP_WARN(get_logger(), "%s", msg.c_str());});
    if (!session_.locked()) {return SelectionFrame::All;}
    if (!hit) {
      results.clear();
    } else {
      if (hit != &results.front()) {results.front() = *hit;}
      results.resize(1);
    }
    return SelectionFrame::Locked;
  }

  void reset_session() override
  {
    session_.reset();
    info_last_ = {};
  }

  ProfileControl profile_;
  FrameMetrics frame_metrics_;
  TrackingSession session_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr info_pub_;
  std::chrono::steady_clock::time_point info_last_;
};
}  // namespace flylab_vision
