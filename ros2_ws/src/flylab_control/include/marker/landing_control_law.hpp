// Copyright 2026 flylab
/// 降落伺服控制律 —— image / pose3d 两种降落模式的水平对中 + 下降调度,
/// 纯计算类 (不持有发布器/客户端, 指令由降落状态机下发)。
///
/// 两模式输出同一组量 (水平机体系速度 + 基础下降速度 + 对齐误差/门控),
/// 下游 (门控下降/触发判定/面板) 无感差异; 朝向对齐 (YawAligner) 与
/// 航向门控在状态机层叠加, 不在本文件。
#ifndef FLYLAB_CONTROL__MARKER__LANDING_CONTROL_LAW_HPP_
#define FLYLAB_CONTROL__MARKER__LANDING_CONTROL_LAW_HPP_

#include <cmath>

#include <opencv2/core.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <rclcpp/rclcpp.hpp>

#include <flylab_control/marker/landing_math.hpp>
#include <flylab_control/marker/marker_observation.hpp>

namespace flylab_control
{

/// 一次伺服计算输出 (image 与 pose3d 同构)
struct LandingServoOut
{
  double v_fwd = 0.0;       // 机体系水平速度 (前, m/s, 已限幅)
  double v_right = 0.0;     // 机体系水平速度 (右, m/s, 已限幅)
  double v_down_base = 0.0; // 基础下降速度 (正值=向下, m/s, 门控前;
                            // 状态机再乘对齐/航向门控)
  double align_err = 0.0;   // 水平对齐误差 (image=归一化画面, pose3d=米)
  bool aligned = false;     // 对齐容差内 (分别对 align_tol / pose align_tol)
  double align_gate = 1.0;  // 对齐门控 [0,1] (线性斜坡)
  // pose3d 模式补充 (image 模式无效): NED 水平误差 (北, 东) 与离码高度 (米)
  double e_n = 0.0;
  double e_e = 0.0;
  double h_m = -1.0;
};

inline geometry_msgs::msg::Quaternion quat_from(double w, double x, double y, double z)
{
  geometry_msgs::msg::Quaternion q;
  q.w = w; q.x = x; q.y = y; q.z = z;
  return q;
}

/// 四元数共轭 (单位四元数的逆: R(q*)·v = R(q)^T·v, 反向旋转)
inline geometry_msgs::msg::Quaternion quat_conj(const geometry_msgs::msg::Quaternion & q)
{
  geometry_msgs::msg::Quaternion r;
  r.w = q.w; r.x = -q.x; r.y = -q.y; r.z = -q.z;
  return r;
}

inline double point3_dist(const cv::Point3d & a, const cv::Point3d & b)
{
  const cv::Point3d d = a - b;
  return std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z);
}

// ---------------------------------------------------------------------------
// image 模式: 图像空间伺服 (只用 cx/cy/面积, 不依赖 3D 位姿, 未标定时尺度
// 不可信)
// ---------------------------------------------------------------------------
class ImageLandingServo
{
public:
  struct Params
  {
    double land_cx = 0.5;          // 期望对中的画面位置 (归一化)
    double land_cy = 0.5;
    double vel_gain = 1.0;         // 水平对齐 P 增益
    double max_h_vel = 1.2;        // 水平速度限幅 (m/s)
    double align_ref_alt = 2.5;    // 高度增益缩放基准高度 (m, 0=禁用)
    double max_height_scale = 3.0; // 高度缩放上限
    double align_tol = 0.06;       // 对齐容差 (归一化画面)
    double gate_width = 0.15;      // 对齐门控斜坡宽度 (归一化误差)
    double descend_close = 0.3;    // 面积大(近)时下降速度 (正值=向下, m/s)
    double descend_far = 0.5;      // 面积小(远)时下降速度 (m/s)
    double area_s_thresh = 0.85;   // 下降速度调度分段点
  };

  explicit ImageLandingServo(const Params & p)
  : p_(p) {}

  const Params & params() const {return p_;}

  /// cx/cy: 码中心归一化画面坐标; area: 码面积占比;
  /// cam_ori: 云台姿态 (相机 NED 体约定, 相对机体 FRD);
  /// z_valid/height_m: 机体高度有效性与数值 (米, 高度 = -NED z)
  LandingServoOut run(
    double cx, double cy, double area,
    const geometry_msgs::msg::Quaternion & cam_ori, bool z_valid, double height_m)
  {
    LandingServoOut out;
    const double dist_factor = (1.0 - area) * (1.0 - area);  // 距离越近增益越小, 防近距振荡
    // 高度增益缩放: 归一化误差在高空对应更大水平距离, 按高度/基准高度放大
    // 增益使收敛速率与高度无关; 封顶防高空过冲, 低空不放大
    double height_scale = 1.0;
    if (p_.align_ref_alt > 0.0 && z_valid) {
      const double h = std::fmax(0.5, height_m);
      height_scale = std::fmin(
        std::fmax(h / p_.align_ref_alt, 1.0), p_.max_height_scale);
    }
    // 用相机姿态四元数把"图右/图下"方向 R(q)·(0,1,0)、R(q)·(0,0,1) 旋到
    // 机体系, 垂直分量只取水平投影 —— 不假设相机垂直向下, 刚性/自稳/yaw
    // 随动云台全适用
    const cv::Point3d u_b = quat_rot(cam_ori, 0.0, 1.0, 0.0);  // 图右 (机体系)
    const cv::Point3d v_b = quat_rot(cam_ori, 0.0, 0.0, 1.0);  // 图下 (机体系)
    const double k = p_.vel_gain * dist_factor * height_scale;
    out.v_fwd = clampd(k * ((cx - p_.land_cx) * u_b.x + (cy - p_.land_cy) * v_b.x), p_.max_h_vel);
    out.v_right = clampd(k * ((cx - p_.land_cx) * u_b.y + (cy - p_.land_cy) * v_b.y), p_.max_h_vel);
    out.align_err = std::hypot(cx - p_.land_cx, cy - p_.land_cy);
    out.aligned = out.align_err < p_.align_tol;
    out.align_gate = std::fmin(1.0, std::fmax(0.0,
      1.0 - (out.align_err - p_.align_tol) / std::fmax(1e-3, p_.gate_width)));
    // 下降速度 = 面积调度 (近慢远快), 门控由状态机叠加
    out.v_down_base = descend_schedule(area, p_.descend_close, p_.descend_far, p_.area_s_thresh);
    return out;
  }

private:
  Params p_;
};

// ---------------------------------------------------------------------------
// pose3d 模式: 3D 位姿闭环 (位姿尺度可信时)
//   tvec 经云台姿态旋到机体系, 再经机体姿态旋到 NED 加机体位置 = 码的世界
//   系 (NED) 落点估计 —— 落点固定于世界, 对其做野值剔除 + EMA 低通
//   (顺带压掉 IPPE 深度噪声), 误差与速度指令全在世界系里算, 只把最终
//   速度转回机体系下发。不在机体系闭环的原因: 机体前倾 θ 时"世界正下方
//   的码"在机体系读出 h·sinθ 的虚假前向误差, 而前飞又需要前倾 —— 正反馈,
//   k·h≥g 即失稳 (12m 高度恰在边界); 世界系落点固定后该耦合消失。
// ---------------------------------------------------------------------------
class Pose3dLandingServo
{
public:
  /// run() 的就绪状态: 非 Ready 时须原地悬停等待 (原因见各枚举注释)
  enum class Status
  {
    Ready,       // 本拍可闭环
    NoPose,      // 目标码位姿解算失败 (solvePnP)
    NoAttitude,  // 机体姿态数据不可用
    NoPosition,  // 机体位置数据不可用
  };

  /// run() 结果: status != Ready 时 out 字段无效
  struct Result
  {
    Status status = Status::Ready;
    LandingServoOut out;
  };

  struct Params
  {
    double max_h_vel = 1.2;      // 水平速度限幅 (m/s, 与 image 模式同源)
    double h_gain = 0.8;         // 水平 P 增益 (1/s): 速度 = 增益 × 米级偏移,
                                 // 增益即误差收敛时间常数的倒数
    double descend_gain = 0.15;  // 下降 P 增益 (1/s): 速度 = 增益 × 离码高度
    double descend_max = 1.0;    // 下降速度限幅 (m/s, 门控前)
    double descend_min = 0.2;    // 下限 (保证低空仍有下降进度)
    double align_tol = 0.20;     // 水平对齐容差 (m)
    double gate_width = 0.50;    // 对齐门控斜坡宽度 (m)
    double land_alt = 1.5;       // 切 AUTO.LAND 的离码高度门限 (m)
    double filter_alpha = 0.25;  // 落点估计 EMA 系数 (0~1, 越小越平滑)
    double outlier_m = 1.5;      // 落点估计野值剔除门限 (m)
    // 云台支点相对机体中心的安装偏置 (机体系 FRD, 米): 把码偏移平移到
    // 机体中心; 支点在旋转中心时全 0 (AirSim 云台默认在机体原点)
    double cam_offset_fwd = 0.0;
    double cam_offset_right = 0.0;
    double cam_offset_down = 0.0;
  };

  Pose3dLandingServo(rclcpp::Logger logger, rclcpp::Clock::SharedPtr clock, const Params & p)
  : logger_(logger), clock_(clock), p_(p) {}

  const Params & params() const {return p_;}

  /// 落点估计滤波复位 (降落流程重启重新捕获)
  void reset()
  {
    marker_ned_valid_ = false;
    marker_ned_id_ = -1;
  }

  /// 一次伺服计算 (返回的 status != Ready 时其余字段无效, 上层悬停等待)。
  ///   tvec: 目标码相机系位姿 (x右 y下 z前, 米; has_pose=false 时忽略)
  ///   cam_ori: 云台姿态 (相机 NED 体约定, 相对机体 FRD)
  ///   att_*: 机体姿态快照 (NED→FRD 四元数, att_valid=false 时无效)
  ///   xy_valid/z_valid + pos_*: 机体位置快照 (NED, 米)
  ///   marker_id: 当前目标码 ID (非 fractal 模式切换即复位滤波);
  ///   is_fractal: fractal 各层是同一个码, 层级切换不复位 (落点固定于
  ///               世界, 滤波跨层级连续)
  Pose3dLandingServo::Result run(
    bool has_pose, const cv::Vec3d & tvec,
    const geometry_msgs::msg::Quaternion & cam_ori,
    bool att_valid, double att_w, double att_x, double att_y, double att_z,
    bool xy_valid, bool z_valid, double pos_x, double pos_y, double pos_z,
    int marker_id, bool is_fractal)
  {
    Result r;
    LandingServoOut & out = r.out;
    // 检出但位姿解算失败 (罕见): pose3d 模式无法米级闭环
    if (!has_pose) {
      r.status = Status::NoPose;
      return r;
    }
    // 机体姿态/位置数据不可用: 世界系落点无法估计
    if (!att_valid) {
      r.status = Status::NoAttitude;
      return r;
    }
    if (!xy_valid || !z_valid) {
      r.status = Status::NoPosition;
      return r;
    }
    // tvec (OpenCV 相机系 x右 y下 z前) 先换轴序到云台约定 (x视轴 y图右
    // z图下, 与 gimbal_state 四元数同一约定), 经云台姿态旋到机体系 FRD,
    // 加云台支点安装偏置 = 码相对机体中心的米级偏移 (前, 右, 下)
    cv::Point3d p_b = quat_rot(cam_ori, tvec[2], tvec[0], tvec[1]);
    p_b.x += p_.cam_offset_fwd;
    p_b.y += p_.cam_offset_right;
    p_b.z += p_.cam_offset_down;
    const geometry_msgs::msg::Quaternion aq = quat_from(att_w, att_x, att_y, att_z);
    // p_b (FRD) -> NED: NED→FRD 四元数取共轭反向旋转
    const cv::Point3d p_n = quat_rot(quat_conj(aq), p_b.x, p_b.y, p_b.z);
    const cv::Point3d mk{pos_x + p_n.x, pos_y + p_n.y, pos_z + p_n.z};
    // 目标码切换即复位滤波 (不同码落点不同)
    if (!is_fractal && marker_id != marker_ned_id_) {
      marker_ned_id_ = marker_id;
      marker_ned_valid_ = false;
    }
    // 野值剔除 + EMA 低通: 码固定于世界, 对落点估计滤波合法, 顺带压掉
    // IPPE 深度噪声 (角点 1px ≈ 0.3m @12m); 单帧跳变超门限剔除保旧值
    if (!marker_ned_valid_) {
      marker_ned_ = mk;
      marker_ned_valid_ = true;
    } else if (point3_dist(mk, marker_ned_) <= p_.outlier_m) {
      marker_ned_ += p_.filter_alpha * (mk - marker_ned_);
    } else {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 2000,
        "\033[33m[3D位姿] 落点估计野值 (%.2fm 跳变) 已剔除, 保旧值\033[0m",
        point3_dist(mk, marker_ned_));
    }
    // 误差与离码高度 (NED, z 下正): e 指向码
    const double e_n = marker_ned_.x - pos_x;
    const double e_e = marker_ned_.y - pos_y;
    const double h_m = marker_ned_.z - pos_z;
    out.align_err = std::hypot(e_n, e_e);
    out.aligned = out.align_err < p_.align_tol;
    out.align_gate = std::fmin(1.0, std::fmax(0.0,
      1.0 - (out.align_err - p_.align_tol) / std::fmax(1e-3, p_.gate_width)));
    // 世界系速度指令 -> 机体系 FRD (NED→FRD 四元数正向旋转, 只取水平两轴;
    // 机体俯仰/横滚不再进入误差与指令, 俯仰正反馈消失)
    const cv::Point3d v_b = quat_rot(aq, p_.h_gain * e_n, p_.h_gain * e_e, 0.0);
    out.v_fwd = clampd(v_b.x, p_.max_h_vel);
    out.v_right = clampd(v_b.y, p_.max_h_vel);
    // 下降速度 = 离码高度线性调度 (增益×高度, 夹在 [min, max] 保证低空
    // 仍有下降进度), 门控由状态机叠加
    const double vd = p_.descend_gain * std::fmax(0.0, h_m);
    out.v_down_base = std::fmin(p_.descend_max, std::fmax(p_.descend_min, vd));
    out.e_n = e_n;
    out.e_e = e_e;
    out.h_m = h_m;
    return r;
  }

private:
  rclcpp::Logger logger_ = rclcpp::get_logger("pose3d_landing_servo");
  rclcpp::Clock::SharedPtr clock_;
  Params p_;
  // 落点估计 (NED 世界系固定): EMA 滤波值 + 有效性 + 所属码 ID
  cv::Point3d marker_ned_{0.0, 0.0, 0.0};
  bool marker_ned_valid_ = false;
  int marker_ned_id_ = -1;
};

}  // namespace flylab_control

#endif  // FLYLAB_CONTROL__MARKER__LANDING_CONTROL_LAW_HPP_
