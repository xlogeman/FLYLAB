#pragma once

#include <rclcpp/rclcpp.hpp>
#include "common/reid_target_lock.hpp"

namespace flylab_vision
{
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
