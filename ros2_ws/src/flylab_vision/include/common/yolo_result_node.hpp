#pragma once

#include <algorithm>
#include <chrono>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include "segment/mask_hit.hpp"
#include "common/display_vision_node.hpp"
#include "track/selection_params.hpp"
#include "common/yolo_panel.hpp"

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
    Config cfg;
    cfg.model_path = declare_parameter<std::string>("model", default_model_path(folder, filename));
    cfg.input_size = declare_parameter<int>("input_size", 640);
    cfg.conf_thres = static_cast<float>(declare_parameter<double>("conf", 0.25));
    cfg.iou_thres = static_cast<float>(declare_parameter<double>("iou", 0.45));
    cfg.use_cuda = declare_parameter<std::string>("device", "cpu") == "cuda";
    const auto classes = declare_parameter<std::string>("classes", "");
    configure_selection(
      *this, selection_, default_model_path("track", "yolo26s-reid.onnx"), cfg.use_cuda);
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
    if (profile_.changed()) {selection_.set_profile(profile_.current);}
    bool reset = false;
    cv::Point point;
    const bool event = consume_selection(reset, point.x, point.y);
    if (event && reset) {
      selection_.reset();
    }
    const auto * hit = selection_.update(bgr, results, event && !reset ? &point : nullptr);
    if (!selection_.locked()) {return display(bgr, results);}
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
        selection_.performance(frame_metrics_), {selection_.locked(), selection_.phase()});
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
  TargetSelection<Detection> selection_;
  size_t last_count_ = 0;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr info_pub_;
  std::chrono::steady_clock::time_point info_last_;
};
}  // namespace flylab_vision
