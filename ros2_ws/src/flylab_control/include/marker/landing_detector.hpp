// Copyright 2026 flylab
/// 降落检测器抽象层 —— 控制层与视觉检测层之间的接口边界。
///
/// ArucoDetector (flylab_vision) 与 FractalDetector (flylab_vision) 输出
/// 同构的 MarkerObservation 流, 但类型不同; 降落节点经本抽象接口使用,
/// 不再做 fractal_mode_ 分支散播 (模式分支收敛在视觉侧适配器里)。
/// 另附两个检测相关的纯函数: 分形目标层选取与码 0° 方向方位测量。
#ifndef FLYLAB_CONTROL__MARKER__LANDING_DETECTOR_HPP_
#define FLYLAB_CONTROL__MARKER__LANDING_DETECTOR_HPP_

#include <vector>

#include <opencv2/core.hpp>
#include <geometry_msgs/msg/quaternion.hpp>

#include <flylab_control/marker/landing_math.hpp>
#include <flylab_control/marker/marker_observation.hpp>

namespace flylab_control
{

/// 检测器抽象接口: 输入一帧 BGR, 输出观察结果流 (无码返回空)。
/// 单实例单线程使用 (回调与控制拍同执行器串行)。
class LandingDetectorBase
{
public:
  virtual ~LandingDetectorBase() = default;

  virtual std::vector<MarkerObservation> detect(const cv::Mat & bgr) = 0;

  /// 是否使用真实标定 (false 时内参为按 FOV 估算值, 位姿尺度仅供参考)
  virtual bool calibrated() const = 0;

  /// 焦距 fx (像素, 标定 K 的 (0,0)); 未标定返回 0 占位
  virtual double fx() const = 0;

  /// 运行中更新码边长 (米): 下一帧位姿解算尺度生效, 检测本身不受影响
  virtual void set_marker_length(double length_m) = 0;

  /// 运行中更新 FOV (度): 仅无标定时有意义, 下一帧生效
  virtual void set_fov(double fov_deg) = 0;
};

/// fractal 目标层选取 (纯函数, 每帧/每拍调用): 各层同心同姿, 每帧取画面
/// 面积最大层 —— 层级随距离切换 (近了外层出画换内层) 无水平/朝向跳变;
/// Case2 关键点跟踪的虚拟框 (kp_tracked, 唯一) 优先 —— 无层轮廓时它带着
/// 连续位姿。返回 nullptr = 本帧无码
inline const MarkerObservation * pick_largest_fractal_layer(
  const std::vector<MarkerObservation> & detections)
{
  const MarkerObservation * kp = nullptr;
  const MarkerObservation * best = nullptr;
  double best_area = -1.0;
  for (const auto & d : detections) {
    if (d.kp_tracked) {
      kp = &d;
      continue;
    }
    const double a = d.bbox_wh.x * d.bbox_wh.y;
    if (a > best_area) {
      best_area = a;
      best = &d;
    }
  }
  return kp != nullptr ? kp : best;
}

/// 码 0° 方向 (OpenCV 角点 c0→c1, 即码图案 x 轴) 在机体系的方位角
/// (度, 右正): 图像内平面方向 (0, dx, dy) 经云台姿态旋到机体系取水平
/// 方位 —— 与水平对齐同一姿态链, 不假设相机垂直向下。
/// 须在云台姿态数据新鲜时调用 (降落状态机已保证)
inline double marker_yaw_deg(
  const MarkerObservation & d, const geometry_msgs::msg::Quaternion & cam_ori)
{
  const double dx = d.corners[1].x - d.corners[0].x;
  const double dy = d.corners[1].y - d.corners[0].y;
  const cv::Point3d b = quat_rot(cam_ori, 0.0, dx, dy);
  return std::atan2(b.y, b.x) * 180.0 / M_PI;
}

}  // namespace flylab_control

#endif  // FLYLAB_CONTROL__MARKER__LANDING_DETECTOR_HPP_
