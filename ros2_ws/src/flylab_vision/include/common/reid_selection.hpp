#pragma once

#include <rclcpp/rclcpp.hpp>
#include "common/reid_target_lock.hpp"

namespace flylab_vision
{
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
