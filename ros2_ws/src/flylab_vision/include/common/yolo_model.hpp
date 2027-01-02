#pragma once

#include <memory>
#include <rclcpp/rclcpp.hpp>

namespace flylab_vision
{
template<class Detector, class Config>
std::unique_ptr<Detector> load_yolo_model(const rclcpp::Logger & logger, const Config & cfg)
{
  auto detector = std::make_unique<Detector>(cfg);
  RCLCPP_INFO(
    logger,
    "模型加载完成: %s [%s, input %d, conf %.2f, iou %.2f]",
    cfg.model_path.c_str(), detector->cuda_active() ? "cuda" : "cpu",
    cfg.input_size, cfg.conf_thres, cfg.iou_thres);
  if (cfg.use_cuda && !detector->cuda_active()) {
    RCLCPP_WARN(
      logger, "CUDA EP 注册失败, 已回退 CPU: %s",
      detector->cuda_error().c_str());
  }

  return detector;
}
}  // namespace flylab_vision
