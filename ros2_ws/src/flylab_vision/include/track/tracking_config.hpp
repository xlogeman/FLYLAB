#pragma once

#include <string>
#include <rclcpp/rclcpp.hpp>
#include "track/tracking_session.hpp"

namespace flylab_vision
{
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
