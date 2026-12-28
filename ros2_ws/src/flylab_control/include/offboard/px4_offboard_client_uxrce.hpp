// Copyright 2026 flylab
#ifndef PX4_OFFBOARD_CLIENT_UXRCE_HPP_
#define PX4_OFFBOARD_CLIENT_UXRCE_HPP_

/// PX4 offboard 执行层 —— uXRCE-DDS 直连链路实现 (与 flylab/tracker_uxrce
/// 同一套 /fmu 话题, 不依赖 MAVROS, 需 MicroXRCEAgent udp4 -p 8888)。
///
///   - /fmu/in 三个发布者: offboard_control_mode / trajectory_setpoint / vehicle_command
///     (QoS 与 flylab/tracker_uxrce 一致: best_effort + transient_local)
///   - /fmu/out 四个订阅者: vehicle_status / vehicle_local_position /
///     vehicle_attitude / vehicle_command_ack

#include <cmath>
#include <cstdint>

#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <px4_msgs/msg/vehicle_attitude_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

#include <flylab_control/offboard/px4_offboard_client_base.hpp>

namespace flylab_control
{

/// 飞控导航模式名 (VehicleStatus.msg 常用枚举), 诊断日志用
inline const char * nav_state_name(uint8_t s)
{
  switch (s) {
    case 0: return "MANUAL";
    case 1: return "ALTCTL";
    case 2: return "POSCTL";
    case 3: return "AUTO_MISSION";
    case 4: return "AUTO_LOITER";
    case 5: return "AUTO_RTL";
    case 10: return "ACRO";
    case 12: return "DESCEND";
    case 13: return "TERMINATION";
    case 14: return "OFFBOARD";
    case 15: return "STAB";
    case 17: return "AUTO_TAKEOFF";
    case 18: return "AUTO_LAND";
    case 19: return "AUTO_FOLLOW";
    case 20: return "AUTO_PRECLAND";
    case 21: return "ORBIT";
    default: return "UNKNOWN";
  }
}

/// 指令回执结果名 (MAV_RESULT), 诊断日志用
inline const char * ack_result_name(uint8_t r)
{
  switch (r) {
    case 0: return "ACCEPTED(已接受)";
    case 1: return "TEMPORARILY_REJECTED(暂时拒绝)";
    case 2: return "DENIED(永久拒绝)";
    case 3: return "UNSUPPORTED(不支持)";
    case 4: return "FAILED(执行失败)";
    case 5: return "IN_PROGRESS(执行中)";
    case 6: return "CANCELLED(已取消)";
    default: return "UNKNOWN";
  }
}

class Px4OffboardClientUxrce : public Px4OffboardClientBase
{
public:
  // 模式码 (px4_custom_mode.h): 主模式 OFFBOARD=6 / AUTO=4; 子模式 LOITER=3 / LAND=6
  static constexpr float kMainOffboard = 6.0f;
  static constexpr float kMainAuto = 4.0f;
  static constexpr float kSubLoiter = 3.0f;
  static constexpr float kSubLand = 6.0f;

  explicit Px4OffboardClientUxrce(rclcpp::Node & node);

  // ---------------- 状态查询 ----------------

  bool gotStatus() const override {return got_status_;}
  bool armed() const override;
  bool isOffboard() const override;
  bool isAutoLand() const override;
  std::string modeName() const override {return nav_state_name(status_.nav_state);}

  /// 最近一次飞控状态距现在是否仍在 timeout_sec 内 (链路断链判定)
  bool linkFresh(double timeout_sec) const override;

  LocalPosNED localPosition() const override;

  /// 机体姿态 (NED→FRD 四元数, v_body = R(q)·v_ned)。
  /// vehicle_attitude q 约定为 FRD→NED (v_ned = R(q)·v_frd, 见 msg 注释),
  /// 取共轭 (单位四元数逆 = 共轭) 即得 NED→FRD
  AttitudeNED attitudeNED() const override;

  /// 速度 (VehicleLocalPosition vx/vy/vz 即 NED 语义, z 下正)
  VelocityNED velocityNED() const override;

  /// sendVelocityFRD 内部回旋用的航向: 与实现保持同一来源 (EKF 航向
  /// 未就绪时按 0, 见 sendVelocityFRD), 保证上层反旋与本层回旋闭合
  double controlHeadingNED() const override;

  // ---------------- 控制指令 ----------------

  /// 机体系 FRD 速度 setpoint (x前 y右 z下, "下"为正) 并同时发 offboard 心跳。
  /// 内部按当前 heading 旋转到 NED; yaw 保持当前机头。
  /// offboard 模式下必须持续调用 (断流会触发 offboard failsafe)
  void sendVelocityFRD(double fwd, double right, double down) override;

  /// 机体系 FRD 速度 + 偏航角速率 (NED: 正=右转)。yaw 位置置 NaN, 只用 yawspeed
  void sendVelocityFRDYawRate(
    double fwd, double right, double down, double yaw_rate) override;

  /// 原地悬停 (零速度 setpoint)
  void sendHover() override {sendVelocityFRD(0.0, 0.0, 0.0);}

  // ---------------- 规划轨迹通道 (避障 tracker, 与 tracker_uxrce 同一套换算) ----------------

  /// 规划通道心跳: 位置/速度/加速度控制模式全开 (轨迹 setpoint 三段都带)
  void plannerHeartbeat() override;

  /// 全量轨迹 setpoint: ENU -> NED (x_NED=y_ENU, y_NED=x_ENU, z_NED=-z_ENU;
  /// yaw_NED = π/2 − yaw_ENU, yaw_rate_NED = −yaw_rate_ENU)
  void sendPlannerSetpointENU(const PlannerSetpointENU & s) override;

  /// 规划通道悬停保护: 位置定点 (统一两链路悬停语义, 原 tracker_uxrce 为
  /// 零速度 setpoint); 无定位时零速度兜底
  void sendPlannerHover() override;

  void requestOffboard() override {requestMode(kMainOffboard, 0.0f);}
  void requestAutoLand() override {requestMode(kMainAuto, kSubLand);}
  void requestLoiter() override {requestMode(kMainAuto, kSubLoiter);}

  /// 切飞控模式: DO_SET_MODE (param2=主模式, param3=子模式)
  void requestMode(float main_mode, float sub_mode);

  // ---------------- offboard 接管状态机 ----------------

  /// 开始一次接管流程 (复位内部计时与计数)
  void takeoverReset(const rclcpp::Time & now) override;

  /// 每 tick 调用直到返回 ENGAGED 或 FAILED:
  ///   未进入 offboard 期间自动发心跳+悬停 setpoint (PX4 要求先收到流才接受切模式),
  ///   预热 warmup_sec 后每 0.5s 重发请求, 超过 warmup+retry_sec 报 FAILED。
  /// 返回 ENGAGED 后上层接管 setpoint 发送 (心跳由 sendVelocityFRD 携带)。
  Takeover takeoverTick(const rclcpp::Time & now, double warmup_sec, double retry_sec) override;

private:
  bool publishAttitudeThrust(const AttitudeThrustENU & target) override;
  rclcpp::Publisher<px4_msgs::msg::VehicleAttitudeSetpoint>::SharedPtr attitude_pub_;

  static constexpr double kVelFreshSec = 1.0;   // 位置/速度数据新鲜度上限
  static uint64_t timestamp_now();

  /// 只发 offboard 心跳 (声明速度控制模式), 不发 setpoint
  void heartbeatVelocity();

  rclcpp::Node & node_;
  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_control_mode_pub_;
  rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr trajectory_setpoint_pub_;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr vehicle_command_pub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr vehicle_status_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr position_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleAttitude>::SharedPtr attitude_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleCommandAck>::SharedPtr command_ack_sub_;

  px4_msgs::msg::VehicleStatus status_;
  px4_msgs::msg::VehicleLocalPosition position_;
  px4_msgs::msg::VehicleAttitude attitude_;
  bool got_status_ = false;
  bool got_attitude_ = false;
  uint8_t last_nav_state_ = 255;    // 模式切换日志用
  bool last_failsafe_ = false;      // failsafe 告警用
  rclcpp::Time last_status_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_pos_time_{0, 0, RCL_ROS_TIME};   // 速度新鲜度判定

  // 接管状态机
  rclcpp::Time takeover_start_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_request_{0, 0, RCL_ROS_TIME};
  uint32_t attempts_ = 0;
  bool engaged_logged_ = false;
};

}  // namespace flylab_control

#endif  // PX4_OFFBOARD_CLIENT_UXRCE_HPP_
