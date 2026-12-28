// Copyright 2026 flylab
#ifndef TRAJECTORY_TRACKER_HPP_
#define TRAJECTORY_TRACKER_HPP_

/// 规划器轨迹跟踪组件 (组合式, 规划算法无关) —— 订阅 quadrotor_msgs/
/// PositionCommand 轨迹流并经执行层下发给 PX4, 任何能输出该消息的规划器
/// 均可对接 (规划器输出异构消息时写桥接节点转成 PositionCommand 即可)。
///
/// 原 flylab_flight/src/control/tracker_base.hpp 的继承式基类迁移而来:
///   - 原设计: TrackerBase (rclcpp::Node 子类) 派生链路实现, 链路编码各自一份
///   - 本设计: 不继承 Node、不管链路, 构造时注入外部节点与执行层客户端,
///     一切 PX4 指令经 Px4OffboardClientBase 的速度/轨迹通道下发
///     (含 sendPlannerSetpointENU 规划轨迹通道)
///
/// 职责 (与原 TrackerBase 逐一对应):
///   - RViz /goal_pose 拦截: 强制修改高度 -> 记录目标(ENU) -> 转发 /goal_pose_3d
///     给规划器, 并进入避障规划模式
///   - 订阅 pos_cmd_topic (quadrotor_msgs/PositionCommand, ENU): 缓存最新轨迹点,
///     OFFBOARD 下事件驱动下发 (收到一帧发一帧), 与规划器同步
///   - 定时器状态机: 未解锁等待 QGC / OFFBOARD 下无轨迹则悬停保护、有轨迹则
///     重发缓存点 (心跳兜底) + 到达检测 / 非 OFFBOARD 补发悬停并请求切换 /
///     AUTO.LAND 不干预
///   - 到达检测: 距离+速度双条件, 到达后切回 AUTO.LOITER 交还 QGC
///
/// 链路自检: 经客户端 gotStatus()/linkFresh() 判定, 无飞控数据只告警不进入
/// 状态机 (等待 MicroXRCEAgent / MAVROS)。
///
/// 线程约定: 订阅回调与定时器同在节点默认回调组串行, 状态无需加锁。

#include <array>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <quadrotor_msgs/msg/position_command.hpp>

#include <flylab_control/offboard/px4_offboard_client_base.hpp>

namespace flylab_control
{

class TrajectoryTracker
{
public:
  /// node: 借用外部节点 (参数声明/订阅/发布/定时器挂在其上);
  /// px4: 执行层客户端 (Mavros/Uxrce, 可套 CbfOffboardClient 装饰器);
  /// default_rate_hz: 状态机/心跳频率 (PX4 要求 setpoint >= 2Hz;
  ///   原约定 mavros 链路 20Hz / uxrce 链路 50Hz);
  /// banner: 启动日志横幅
  TrajectoryTracker(
    rclcpp::Node & node, Px4OffboardClientBase & px4,
    double default_rate_hz, const std::string & banner);

private:
  // ================= 状态机主循环 =================
  void tick();

  // ================= 规划指令回调 =================
  /// 缓存为 ENU 轨迹点 (编码在执行层各链路实现内完成) -> OFFBOARD 下事件驱动下发
  void plannerCmdCallback(const quadrotor_msgs::msg::PositionCommand & msg);

  // ================= RViz 目标点回调 =================
  /// 强制高度 -> 记录目标(ENU) -> 接管控制权 -> 转发规划器
  void rvizGoalCallback(const geometry_msgs::msg::PoseStamped & msg);

  // ================= 到达检测 =================
  /// 位置距离与速度双条件判定, 到达后交还控制权
  void checkGoalReached();

  // ================= 状态 =================
  rclcpp::Node & node_;
  Px4OffboardClientBase & px4_;
  rclcpp::Logger logger_{rclcpp::get_logger("trajectory_tracker")};

  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_3d_publisher_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr rviz_goal_subscriber_;
  rclcpp::Subscription<quadrotor_msgs::msg::PositionCommand>::SharedPtr pos_cmd_subscriber_;
  rclcpp::TimerBase::SharedPtr timer_;

  bool planner_active_ = false;       // 当前是否处于避障规划自动飞行模式
  bool has_goal_ = false;             // 是否有目标点
  bool has_planner_cmd_ = false;      // 是否收到过规划器的指令
  std::array<double, 3> goal_enu_{};  // 当前目标点 (ENU 坐标)
  Px4OffboardClientBase::PlannerSetpointENU planner_cmd_{};  // 缓存的最新规划轨迹点 (ENU)
};

}  // namespace flylab_control

#endif  // TRAJECTORY_TRACKER_HPP_
