// Copyright 2026 flylab
/// 码检测观察结构 —— 控制层与视觉检测层的数据边界。
///
/// 视觉侧 (flylab_vision 的 aruco_detector / fractal_detector) 负责填充,
/// 控制侧 (flylab_control 的 target_selector / marker_link / 降落状态机)
/// 只读本结构, 不依赖任何检测实现; 视觉侧经别名
/// `using Detection = flylab_control::MarkerObservation;` 保持原名使用。
#ifndef FLYLAB_CONTROL__MARKER__MARKER_OBSERVATION_HPP_
#define FLYLAB_CONTROL__MARKER__MARKER_OBSERVATION_HPP_

#include <vector>

#include <opencv2/core.hpp>

namespace flylab_control
{

/// 单个码的一帧观察结果 (相机系: x右 y下 z前, 米)
struct MarkerObservation
{
  int id = -1;
  std::vector<cv::Point2f> corners;  // 4 角点: 左上/右上/右下/左下 (像素)
  cv::Point2f center_px{0.f, 0.f};   // 中心像素坐标
  cv::Point2f center_norm{0.f, 0.f}; // 中心归一化坐标
  cv::Point2f bbox_wh{0.f, 0.f};     // 外接框宽高
  cv::Vec3d tvec{0.0, 0.0, 0.0};     // 相机系位姿 (x右 y下 z前, 米)
  bool has_pose = false;             // solvePnP 是否成功
  // Case2 关键点跟踪标记 (分形码专用): detect 失败由上一帧位姿 + 关键点
  // 匹配接管位姿, 角点为外框投影 (虚拟框, id=-1); 普通 ArUco 恒为 false
  bool kp_tracked = false;
  // 位姿轴端点投影: [原点, x端, y端, z端] (像素); has_pose 时有效,
  // 供可视化画 RGB 轴
  std::vector<cv::Point2f> axis_pts;
};

}  // namespace flylab_control

#endif  // FLYLAB_CONTROL__MARKER__MARKER_OBSERVATION_HPP_
