#pragma once

#include <string>
#include <rclcpp/rclcpp.hpp>

namespace flylab_vision
{
template<class Config>
Config declare_yolo_config(rclcpp::Node & node, const std::string & model)
{
  Config cfg;
  cfg.model_path = node.declare_parameter<std::string>("model", model);
  cfg.input_size = node.declare_parameter<int>("input_size", cfg.input_size);
  cfg.conf_thres = static_cast<float>(node.declare_parameter<double>("conf", 0.25));
  cfg.iou_thres = static_cast<float>(node.declare_parameter<double>("iou", 0.45));
  cfg.use_cuda = node.declare_parameter<std::string>("device", "cpu") == "cuda";
  return cfg;
}
}  // namespace flylab_vision
