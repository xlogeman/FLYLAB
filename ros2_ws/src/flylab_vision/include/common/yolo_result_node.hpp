#pragma once

#include <algorithm>
#include <chrono>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include "common/selectable_vision_node.hpp"
#include "common/yolo_labels.hpp"
#include "common/yolo_panel.hpp"
#include "common/yolo_params.hpp"
#include "common/yolo_model.hpp"

namespace flylab_vision
{
// 检测、姿态估计和实例分割共用的帧处理管线 (点选锁定 + ReID 档位)。
template<class Detection>
class YoloResultNode : public SelectableVisionNode
{
protected:
  YoloResultNode(const char * name, const Hooks & hooks, const char * source)
  : SelectableVisionNode(name, hooks), source_(source) {}

  template<class Config>
  Config tracking_model_config(const char * folder, const char * filename)
  {
    auto cfg = declare_yolo_config<Config>(*this, default_model_path(folder, filename));
    configure_tracking(cfg.use_cuda);
    return cfg;
  }

  template<class Config>
  Config model_config(const char * folder, const char * filename,
    const std::vector<std::string> & names = coco_names())
  {
    auto cfg = tracking_model_config<Config>(folder, filename);
    const auto classes = declare_parameter<std::string>("classes", "");
    if (!classes.empty()) {
      std::stringstream ss(classes);
      std::string name;
      while (std::getline(ss, name, ',')) {
        const auto it = std::find(names.begin(), names.end(), name);
        if (it == names.end()) {
          throw std::invalid_argument("未知类别名: " + name);
        }
        cfg.class_filter.push_back(static_cast<int>(it - names.begin()));
      }
    }
    return cfg;
  }

private:
  virtual std::vector<Detection> infer(const cv::Mat & bgr) = 0;
  // Invoked only while selected. A null hit means the current frame has no match.
  virtual void on_selected_frame(const cv::Mat &, const Detection *) {}

  std::string process(const cv::Mat & bgr, int) final
  {
    auto results = frame_metrics_.measure([&]() {return infer(bgr);});
    const auto phase = filter_selection(bgr, results);
    if (phase == SelectionFrame::Pending) {return annotations(results);}
    if (phase == SelectionFrame::Skip) {return {};}
    if (phase == SelectionFrame::Locked) {
      on_selected_frame(bgr, results.empty() ? nullptr : &results.front());
    }
    return display(bgr, results);
  }

  std::string display(const cv::Mat & bgr, const std::vector<Detection> & visible)
  {
    const auto now = std::chrono::steady_clock::now();
    if (now - info_last_ >= std::chrono::milliseconds(33)) {
      info_last_ = now;
      std_msgs::msg::String out;
      out.data = yolo_panel_json(
        source_, visible, frame_metrics_.count(), static_cast<double>(bgr.cols) * bgr.rows,
        session_.performance(frame_metrics_), session_.status());
      info_pub_->publish(out);
    }
    return annotations(visible);
  }

  virtual std::string annotations(const std::vector<Detection> & visible) const
  {
    return to_annotations_json(visible, algo_group());
  }

  std::string clear_json() const final
  {
    return to_annotations_json(std::vector<Detection>{}, algo_group());
  }

  void log_first_infer(long ms) override
  {
    RCLCPP_INFO(
      get_logger(), "首帧推理耗时 %ldms, 检出 %zu 个目标", ms, frame_metrics_.count());
  }

  const char * source_;
};
}  // namespace flylab_vision
