#pragma once

#include <algorithm>
#include <chrono>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include "common/display_vision_node.hpp"
#include "track/selection_params.hpp"
#include "track/target_selection.hpp"
#include "common/yolo_labels.hpp"
#include "common/yolo_panel.hpp"
#include "common/yolo_params.hpp"

namespace flylab_vision
{
// Shared frame pipeline for detection and instance segmentation only.
template<class Detection>
class YoloResultNode : public DisplayVisionNode
{
protected:
  YoloResultNode(const char * name, const Hooks & hooks, const char * source)
  : DisplayVisionNode(name, hooks), source_(source)
  {
    const auto topic = declare_parameter<std::string>(
      "info_topic", flylab_control::topics::ALGO_INFO_TOPIC);
    info_pub_ = create_publisher<std_msgs::msg::String>(topic, 10);
    profile_.subscribe(*this);
  }

  template<class Config>
  Config model_config(const char * folder, const char * filename)
  {
    auto cfg = declare_yolo_config<Config>(*this, default_model_path(folder, filename));
    const auto classes = declare_parameter<std::string>("classes", "");
    configure_selection(
      *this, session_, default_model_path("track", "yolo26s-reid.onnx"), cfg.use_cuda);
    if (!classes.empty()) {
      std::stringstream ss(classes);
      std::string name;
      while (std::getline(ss, name, ',')) {
        const auto & names = coco_names();
        const auto it = std::find(names.begin(), names.end(), name);
        if (it == names.end()) {
          throw std::invalid_argument("未知类别名: " + name);
        }
        cfg.class_filter.push_back(static_cast<int>(it - names.begin()));
      }
    }
    return cfg;
  }

  template<class Detector, class Config>
  std::unique_ptr<Detector> load_model(const Config & cfg)
  {
    auto detector = std::make_unique<Detector>(cfg);
    RCLCPP_INFO(
      get_logger(),
      "模型加载完成: %s [%s, input %d, conf %.2f, iou %.2f]",
      cfg.model_path.c_str(), detector->cuda_active() ? "cuda" : "cpu",
      cfg.input_size, cfg.conf_thres, cfg.iou_thres);
    if (cfg.use_cuda && !detector->cuda_active()) {
      RCLCPP_WARN(
        get_logger(), "CUDA EP 注册失败, 已回退 CPU: %s",
        detector->cuda_error().c_str());
    }

    return detector;
  }

private:
  void reset_session() override
  {
    session_.reset();
    info_last_ = {};
  }

  virtual std::vector<Detection> infer(const cv::Mat & bgr) = 0;
  // Invoked only while selected. A null hit means the current frame has no match.
  virtual void on_selected_frame(const cv::Mat &, const Detection *) {}

  std::string process(const cv::Mat & bgr, int) final
  {
    frame_metrics_.begin();
    const auto results = infer(bgr);
    frame_metrics_.detected();
    last_count_ = results.size();
    if (!profile_.ready()) {return to_annotations_json(results, algo_group());}
    if (const auto next = profile_.consume()) {session_.set_profile(*next);}
    const auto request = consume_selection();
    if (!request) {return {};}
    if (request->cancel) {session_.reset();}
    const auto * hit = update_selection(
      session_, bgr, results, request->point ? &*request->point : nullptr,
      [this](const std::string & msg) {RCLCPP_WARN(get_logger(), "%s", msg.c_str());});
    if (!session_.locked()) {return display(bgr, results);}
    on_selected_frame(bgr, hit);
    std::vector<Detection> selected;
    if (hit) {selected.push_back(*hit);}
    return display(bgr, selected);
  }

  std::string display(const cv::Mat & bgr, const std::vector<Detection> & visible)
  {
    const auto now = std::chrono::steady_clock::now();
    if (now - info_last_ >= std::chrono::milliseconds(33)) {
      info_last_ = now;
      std_msgs::msg::String out;
      out.data = yolo_panel_json(
        source_, visible, last_count_, static_cast<double>(bgr.cols) * bgr.rows,
        session_.performance(frame_metrics_), session_.status());
      info_pub_->publish(out);
    }
    return to_annotations_json(visible, algo_group());
  }

  std::string clear_json() const final
  {
    return to_annotations_json(std::vector<Detection>{}, algo_group());
  }

  void log_first_infer(long ms) override
  {
    RCLCPP_INFO(
      get_logger(), "首帧推理耗时 %ldms, 检出 %zu 个目标", ms, last_count_);
  }

  const char * source_;
  ProfileControl profile_;
  FrameMetrics frame_metrics_;
  TrackingSession session_;
  size_t last_count_ = 0;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr info_pub_;
  std::chrono::steady_clock::time_point info_last_;
};
}  // namespace flylab_vision
