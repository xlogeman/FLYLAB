// Copyright 2026 flylab
#ifndef PX4_OFFBOARD_CLIENT_MAVROS_HPP_
#define PX4_OFFBOARD_CLIENT_MAVROS_HPP_

/// PX4 offboard 执行层 —— MAVROS 链路实现 (与 flylab/tracker_mavros 同一套
/// 话题与服务, 可共用同一 MAVROS 桥, fcu_url:=udp://:14542@ 专属实例)。
///
///   - 状态: /mavros/state; 位置: /mavros/local_position/pose
///   - setpoint: /mavros/setpoint_raw/local (PositionTarget, ENU 语义,
///     插件内部负责 ENU->NED 转换; 不发额外心跳——持续 setpoint 流即心跳)
///   - 模式切换: /mavros/set_mode 服务 (OFFBOARD / AUTO.LAND / AUTO.LOITER)

#include <cmath>
#include <cstdint>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/srv/set_parameters.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <mavros_msgs/msg/attitude_target.hpp>
#include <mavros_msgs/msg/position_target.hpp>
#include <mavros_msgs/msg/state.hpp>
#include <mavros_msgs/srv/set_mode.hpp>

#include <flylab_control/offboard/px4_offboard_client_base.hpp>

namespace flylab_control
{

class Px4OffboardClientMavros : public Px4OffboardClientBase
{
public:
  explicit Px4OffboardClientMavros(rclcpp::Node & node);

  // ---------------- 状态查询 ----------------
  bool gotStatus() const override {return got_status_;}
  bool armed() const override {return state_.armed;}
  bool isOffboard() const override {return state_.mode == "OFFBOARD";}
  bool isAutoLand() const override {return state_.mode == "AUTO.LAND";}
  std::string modeName() const override {return state_.mode;}
  /// 姿态指令通道就绪 = setpoint_raw 插件 thrust_scaling 已设置 (见构造函数)
  bool attitudeSetpointReady() const override {return thrust_scaling_ready_;}

  /// 最近一次飞控数据 (state 或 pose) 距现在是否仍在 timeout_sec 内 (断链判定)
  bool linkFresh(double timeout_sec) const override;

  LocalPosNED localPosition() const override;

  /// 机体姿态 (NED→FRD 四元数, v_body = R(q)·v_ned)。
  /// mavros pose.orientation 语义为 v_enu = R(q_ef)·v_flu, 经轴重排四元数
  /// 链 q_ned_frd = conj(q_ne ⊗ q_ef ⊗ q_ff) 换算
  ///   (q_ne: ENU↔NED 轴重排 = 180°绕(1,1,0)/√2; q_ff: FRD↔FLU = 180°绕x),
  /// 已用 朝北=恒等 / 朝东=-90°绕z 两基准姿态手工验证
  AttitudeNED attitudeNED() const override;

  /// 速度 (ENU map 系 → NED 语义: x_NED = y_ENU, y_NED = x_ENU, z_NED = -z_ENU)
  VelocityNED velocityNED() const override;

  // ---------------- 控制指令 ----------------
  /// 机体系 FRD 速度 (x前 y右 z下) -> FLU 机体系 -> 按当前 yaw 旋到 ENU map 系,
  /// 经 /mavros/setpoint_raw/local 下发 (MAVROS 插件内部 ENU->NED)。
  /// 持续 setpoint 流即 offboard 心跳 (与 tracker_mavros 一致, 无需额外消息)
  void sendVelocityFRD(double fwd, double right, double down) override;

  /// 机体系 FRD 速度 + 偏航角速率 (NED: 正=右转)。yaw 位置设定屏蔽,
  /// 只下发 yaw_rate。注意 mavros 的 setpoint_raw 插件把输入当 ENU 语义,
  /// ENU→NED 转换时 z 轴翻转会取反 yaw_rate (setpoint_raw.cpp local_cb),
  /// 故这里发负值 → PX4 收到 NED 正=右转
  void sendVelocityFRDYawRate(
    double fwd, double right, double down, double yaw_rate) override;

  /// 原地悬停: 定点 (位置+yaw, 与 tracker_mavros 悬停保护一致); 无定位时零速度兜底
  void sendHover() override;

  void requestOffboard() override {requestMode("OFFBOARD");}
  void requestAutoLand() override {requestMode("AUTO.LAND");}
  void requestLoiter() override {requestMode("AUTO.LOITER");}

  // ---------------- 规划轨迹通道 (避障 tracker, 与 tracker_mavros 同一套透传) ----------------

  /// 规划通道心跳: 持续 setpoint 流即心跳, 无需额外消息 (与速度通道一致)
  void plannerHeartbeat() override {}

  /// 全量轨迹 setpoint: ENU 语义透传, 插件内部 ENU->NED (含 yaw/yaw_rate 取反)。
  /// type_mask = 0: 位置+速度+加速度+yaw+yaw_rate 全字段生效, 不带 IGNORE 位;
  /// 切勿置 FORCE 位(512)——PX4 不支持力设定点, 见到即丢弃整条 setpoint
  void sendPlannerSetpointENU(const PlannerSetpointENU & s) override;

  /// 规划通道悬停保护: 与 sendHover 同语义 (位置定点, 无定位时零速度兜底)
  void sendPlannerHover() override {sendHover();}

  // ---------------- offboard 接管状态机 (与 uXRCE 版同逻辑) ----------------
  void takeoverReset(const rclcpp::Time & now) override;

  Takeover takeoverTick(const rclcpp::Time & now, double warmup_sec, double retry_sec) override;

private:
  bool publishAttitudeThrust(const AttitudeThrustENU & target) override;
  /// 运行时向 setpoint_raw 插件子节点设置 thrust_scaling=1.0 (就绪前每秒重试)
  void ensureThrustScaling();
  rclcpp::Publisher<mavros_msgs::msg::AttitudeTarget>::SharedPtr attitude_pub_;

  static constexpr double kVelFreshSec = 1.0;   // 速度数据新鲜度上限 (过期判无效)
  /// 模式切换: /mavros/set_mode 服务 (custom_mode 字符串, 与 tracker_mavros 一致)
  void requestMode(const std::string & mode);

  double currentYaw() const;

  // setpoint type_mask 常用组合
  static constexpr uint16_t kIgnorePosAcc =
    mavros_msgs::msg::PositionTarget::IGNORE_PX | mavros_msgs::msg::PositionTarget::IGNORE_PY |
    mavros_msgs::msg::PositionTarget::IGNORE_PZ | mavros_msgs::msg::PositionTarget::IGNORE_AFX |
    mavros_msgs::msg::PositionTarget::IGNORE_AFY | mavros_msgs::msg::PositionTarget::IGNORE_AFZ;
  static constexpr uint16_t kIgnoreVelAcc =
    mavros_msgs::msg::PositionTarget::IGNORE_VX | mavros_msgs::msg::PositionTarget::IGNORE_VY |
    mavros_msgs::msg::PositionTarget::IGNORE_VZ | mavros_msgs::msg::PositionTarget::IGNORE_AFX |
    mavros_msgs::msg::PositionTarget::IGNORE_AFY | mavros_msgs::msg::PositionTarget::IGNORE_AFZ;

  rclcpp::Node & node_;
  rclcpp::Publisher<mavros_msgs::msg::PositionTarget>::SharedPtr setpoint_pub_;
  rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr vel_sub_;
  rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr set_mode_client_;
  rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedPtr setparam_client_;
  rclcpp::TimerBase::SharedPtr thrust_param_timer_;
  bool thrust_scaling_ready_ = false;

  mavros_msgs::msg::State state_;
  geometry_msgs::msg::PoseStamped current_pose_;   // 当前位置 (ENU)
  geometry_msgs::msg::TwistStamped current_vel_;   // 当前速度 (ENU map 系)
  std::string last_mode_;
  bool got_status_ = false;
  bool got_pose_ = false;
  bool got_vel_ = false;
  rclcpp::Time last_update_{0, 0, RCL_ROS_TIME};   // state/pose 任一到达即刷新 (断链判定)
  rclcpp::Time last_vel_time_{0, 0, RCL_ROS_TIME}; // 速度新鲜度判定

  // 接管状态机
  rclcpp::Time takeover_start_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_request_{0, 0, RCL_ROS_TIME};
  uint32_t attempts_ = 0;
  bool engaged_logged_ = false;
};

}  // namespace flylab_control

#endif  // PX4_OFFBOARD_CLIENT_MAVROS_HPP_
