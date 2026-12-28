// Copyright 2026 flylab
#ifndef PX4_OFFBOARD_CLIENT_BASE_HPP_
#define PX4_OFFBOARD_CLIENT_BASE_HPP_

/// PX4 offboard 执行层公共接口 —— MAVROS / uXRCE-DDS 双链路的抽象
/// (组件用途 / 链路选择 / 与避障 tracker 的互斥见 px4_offboard_client.hpp 总入口)。
///
/// 坐标/符号约定 (两链路统一, 上层无感):
///   - 速度指令一律机体系 FRD: x 前 y 右 z 下, "下"为正 = 下降
///   - localPosition() 一律返回 NED 语义 (z 下正), MAVROS 侧由 ENU pose 换算

#include <chrono>
#include <cmath>
#include <string>

#include <rclcpp/rclcpp.hpp>

namespace flylab_control
{

/// PX4 offboard 执行层公共接口 (MAVROS / uXRCE 两个实现)
class Px4OffboardClientBase
{
public:
  /// offboard 接管状态机输出
  enum class Takeover
  {
    ENGAGED,     // 已确认进入 OFFBOARD, 上层可以开始发控制 setpoint
    REQUESTING,  // 请求中 (内部已在发心跳+悬停, 继续每 tick 调用)
    FAILED       // 超过 warmup+retry 仍未进入 (上层决定放弃/交还)
  };

  /// 位置快照, NED 语义 (z 下正)。MAVROS 侧由 ENU pose 换算, uXRCE 侧取自 VehicleLocalPosition
  struct LocalPosNED
  {
    bool xy_valid = false;
    bool z_valid = false;
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
  };

  // Freshness of the transport's own attitude subscription (steady wall clock).
  bool attitudeFresh() const
  {
    return std::chrono::steady_clock::now() - attitude_rx_ < std::chrono::milliseconds(500);
  }

  /// 姿态指令通道是否就绪 (MAVROS 侧 = thrust_scaling 已设置完成;
  /// 其余链路恒真)。未就绪时插件会整条丢弃带 thrust 的姿态 setpoint,
  /// 上层不得切入姿态模式 (offboard 心跳断流触发 failsafe)
  virtual bool attitudeSetpointReady() const {return true;}

  /// 机体姿态快照: NED→FRD 旋转四元数 (v_body = R(q)·v_ned)。
  /// MAVROS 侧由 ENU pose (v_enu = R(q)·v_flu) 换算, uXRCE 侧取 vehicle_attitude
  /// (FRD→NED) 共轭; valid=false = 尚无姿态数据
  struct AttitudeNED
  {
    bool valid = false;
    double w = 1.0, x = 0.0, y = 0.0, z = 0.0;
  };

  /// 速度快照, NED 语义 (z 下正)。MAVROS 侧由 ENU 速度换算, uXRCE 侧取
  /// VehicleLocalPosition 的 vx/vy/vz; valid=false = 尚无 (新鲜) 速度数据
  struct VelocityNED
  {
    bool valid = false;
    double x = 0.0, y = 0.0, z = 0.0;
  };

  /// 单位四元数将机体 FLU 旋到世界 ENU，thrust 为归一化总推力，非牛顿。
  struct AttitudeThrustENU
  {
    double w = 0, x = 0, y = 0, z = 0;
    double thrust = -1;
  };

  /// 仅在接管成功后持续调用。true 表示已发布，不代表飞控已接受。
  /// 无效输入或不支持的通道（含速度 CBF 装饰器）返回 false，不发布心跳。
  [[nodiscard]] bool sendAttitudeThrustENU(const AttitudeThrustENU & target);

  virtual ~Px4OffboardClientBase() = default;

  // ---------------- 状态查询 ----------------
  virtual bool gotStatus() const = 0;        // 已收到飞控状态 (链路可用)
  virtual bool armed() const = 0;
  virtual bool isOffboard() const = 0;
  virtual bool isAutoLand() const = 0;
  virtual bool linkFresh(double timeout_sec) const = 0;  // 断链判定
  /// 当前飞控导航模式名 (诊断日志用, 如 "OFFBOARD" / "AUTO.RTL")
  virtual std::string modeName() const = 0;
  virtual LocalPosNED localPosition() const = 0;
  virtual AttitudeNED attitudeNED() const = 0;
  virtual VelocityNED velocityNED() const = 0;

  /// sendVelocityFRD 内部 FRD→NED 回旋所用的航向 (NED yaw, 弧度, 北=0 右正)。
  /// 上层若自行做 NED→FRD 反旋 (如 route_node 的 P 律), 必须用本值而非
  /// 姿态四元数自算 —— 两处航向来源不一致时旋转不闭合, 指令方向会偏转
  /// 二者之差 (EKF 航向未就绪时典型偏差即整机朝向, 表现为起步绕弯)。
  /// 默认实现从姿态四元数解出; uXRCE 实现覆盖为与内部一致的 heading。
  virtual double controlHeadingNED() const;

  // ---------------- offboard 接管状态机 ----------------
  virtual void takeoverReset(const rclcpp::Time & now) = 0;
  virtual Takeover takeoverTick(const rclcpp::Time & now, double warmup_sec, double retry_sec) = 0;

  // ---------------- 控制指令 ----------------
  /// 机体系 FRD 速度 setpoint (x前 y右 z下, "下"为正) 并同时发 offboard 心跳。
  /// offboard 模式下必须持续调用 (断流会触发 offboard failsafe)
  virtual void sendVelocityFRD(double fwd, double right, double down) = 0;
  /// 同上, 附加偏航角速率 (NED 语义: 正=顺时针/右转, 负=左转)。
  /// 实现需屏蔽 yaw 位置设定, 只用角速率 (手动遥控用)
  virtual void sendVelocityFRDYawRate(
    double fwd, double right, double down, double yaw_rate) = 0;
  /// 原地悬停
  virtual void sendHover() = 0;
  virtual void requestOffboard() = 0;
  virtual void requestAutoLand() = 0;
  virtual void requestLoiter() = 0;

  // ---------------- 规划轨迹通道 (避障 tracker 用, ENU 语义) ----------------
  /// 规划轨迹点: 规划器输出原样 (位置/速度/加速度/yaw/yaw_rate, ENU map 系)。
  /// 与速度通道并行: 速度指令是机体系 FRD, 轨迹点是 ENU, 两通道不混用
  struct PlannerSetpointENU
  {
    double x = 0.0, y = 0.0, z = 0.0;      // 位置 (ENU)
    double vx = 0.0, vy = 0.0, vz = 0.0;   // 速度
    double ax = 0.0, ay = 0.0, az = 0.0;   // 加速度
    double yaw = 0.0;                      // 偏航 (ENU, x轴=东 为 0, 右手系正)
    double yaw_rate = 0.0;                 // 偏航角速率 (ENU 语义, 正=左转)
  };

  /// 全量轨迹 setpoint 下发, 同时携带规划通道 offboard 心跳 (位置/速度/加速度
  /// 控制模式)。offboard 模式下必须持续调用 (断流会触发 offboard failsafe)
  virtual void sendPlannerSetpointENU(const PlannerSetpointENU & s) = 0;
  /// 只发规划通道 offboard 心跳, 不发 setpoint (等规划器出轨迹期间补流用)
  virtual void plannerHeartbeat() = 0;
  /// 规划通道悬停保护: 位置定点 (当前位置+当前机头, 两链路统一语义),
  /// 无定位时零速度兜底。等待规划器出轨迹期间持续调用
  virtual void sendPlannerHover() = 0;
protected:
  std::chrono::steady_clock::time_point attitude_rx_{};
  // 默认拒绝，防止仅支持速度的装饰器隐式透传姿态指令。
  virtual bool publishAttitudeThrust(const AttitudeThrustENU &) {return false;}
};

}  // namespace flylab_control

#endif  // PX4_OFFBOARD_CLIENT_BASE_HPP_
