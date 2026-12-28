// Copyright 2026 flylab
#include <flylab_control/trajectory/trajectory_tracker.hpp>

#include <chrono>
#include <cmath>

namespace flylab_control
{

TrajectoryTracker::TrajectoryTracker(
  rclcpp::Node & node, Px4OffboardClientBase & px4,
  double default_rate_hz, const std::string & banner)
: node_(node), px4_(px4)
{
  logger_ = node_.get_logger();

  // ---------------- 参数 (launch / ros2 run 可覆盖) ----------------
  node_.declare_parameter<double>("goal_z_height", 2.0);    // RViz 目标点强制修改的高度 (米)
  node_.declare_parameter<double>("goal_reach_dist", 0.5);  // 到达目标点的距离阈值 (米)
  node_.declare_parameter<double>("goal_reach_speed", 0.5); // 到达目标点的速度阈值 (米/秒)
  node_.declare_parameter<bool>("return_to_loiter", true);  // 到达后切回 LOITER (false 则保持 OFFBOARD 悬停)
  node_.declare_parameter<double>("control_rate_hz", default_rate_hz);
  node_.declare_parameter<std::string>("pos_cmd_topic", "/planning/pos_cmd"); // 规划指令话题 (桥接节点输出)
  node_.declare_parameter<double>("link_timeout_sec", 3.0); // 飞控数据断链判定超时 (秒)
  // 追踪接管模式 (YOPO 端到端追踪等自主追目标算法): 与"点 RViz 目标 ->
  // 规划 -> 到达交还"的一次性任务语义不同, 算法持续追移动目标 —— 启动即
  // 进入规划模式 (解锁后自动切 OFFBOARD, 算法未锁定目标前悬停等待), 且
  // 到达检测禁用 (目标静止悬停时速度 < 阈值, 靠近任意静态目标点会被误判
  // 到达而交还控制权)
  node_.declare_parameter<bool>("chase_mode", false);
  planner_active_ = node_.get_parameter("chase_mode").as_bool();

  // ---------------- 订阅 / 发布 / 定时器 ----------------
  goal_3d_publisher_ = node_.create_publisher<geometry_msgs::msg::PoseStamped>("/goal_pose_3d", 10);
  rviz_goal_subscriber_ = node_.create_subscription<geometry_msgs::msg::PoseStamped>(
    "/goal_pose", 10,
    [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) { rvizGoalCallback(*msg); });
  pos_cmd_subscriber_ = node_.create_subscription<quadrotor_msgs::msg::PositionCommand>(
    node_.get_parameter("pos_cmd_topic").as_string(), 10,
    [this](const quadrotor_msgs::msg::PositionCommand::SharedPtr msg) { plannerCmdCallback(*msg); });
  timer_ = node_.create_wall_timer(
    std::chrono::milliseconds(
      static_cast<int>(1000.0 / node_.get_parameter("control_rate_hz").as_double())),
    [this]() { tick(); });

  RCLCPP_INFO(logger_, "%s", banner.c_str());
}

void TrajectoryTracker::tick()
{
  // 链路自检: 无飞控数据不进入状态机 (原 uxrce 版断链只报警不中断, 但无数据时
  // armed()=false 一样空转, 统一为跳过; 超时判定经客户端统一)
  if (!px4_.gotStatus()) {
    RCLCPP_WARN_THROTTLE(
      logger_, *node_.get_clock(), 3000,
      "\033[33m尚未收到 PX4 飞控数据！请检查通信链路 "
      "(MicroXRCEAgent udp4 -p 8888 / MAVROS)。\033[0m");
    return;
  }
  if (!px4_.linkFresh(node_.get_parameter("link_timeout_sec").as_double())) {
    RCLCPP_WARN_THROTTLE(
      logger_, *node_.get_clock(), 3000,
      "\033[33mPX4 飞控数据已中断，通信链路可能已断开！\033[0m");
    return;
  }

  // 规划通道 offboard 心跳 (mavros 为空操作——setpoint 流即心跳)
  px4_.plannerHeartbeat();

  if (!px4_.armed()) {
    // 未解锁: 等待 QGC 起飞解锁, 不干预
  } else if (px4_.isOffboard()) {
    if (planner_active_) {
      if (!has_planner_cmd_) {
        // 安全保护: 点击目标点后, 规划器还没算出轨迹时, 原地悬停
        px4_.sendPlannerHover();
      } else {
        // 重发缓存轨迹点 (心跳兜底) + 到达检测
        px4_.sendPlannerSetpointENU(planner_cmd_);
        checkGoalReached();
      }
    } else {
      // 非规划模式下保持悬停, 等待下一次 RViz 点目标或 QGC 切走模式
      px4_.sendPlannerHover();
    }
  } else if (px4_.isAutoLand()) {
    // 降落由 QGC 控制, 不干预
  } else if (planner_active_) {
    // 规划器已接管但还没进 OFFBOARD: PX4 要求切入前必须有持续 setpoint 流,
    // 请求切换的同时补发悬停 setpoint 凑齐切换条件
    px4_.requestOffboard();
    px4_.sendPlannerHover();
    RCLCPP_INFO_THROTTLE(
      logger_, *node_.get_clock(), 2000,
      "规划器已接管，正在补发悬停 setpoint 并切入 OFFBOARD 模式 ...");
  }
  // 其他状态 (AUTO_LOITER 悬停 / 手动模式等): 不干预
}

void TrajectoryTracker::plannerCmdCallback(const quadrotor_msgs::msg::PositionCommand & msg)
{
  has_planner_cmd_ = true;
  planner_cmd_.x = msg.position.x;
  planner_cmd_.y = msg.position.y;
  planner_cmd_.z = msg.position.z;
  planner_cmd_.vx = msg.velocity.x;
  planner_cmd_.vy = msg.velocity.y;
  planner_cmd_.vz = msg.velocity.z;
  planner_cmd_.ax = msg.acceleration.x;
  planner_cmd_.ay = msg.acceleration.y;
  planner_cmd_.az = msg.acceleration.z;
  planner_cmd_.yaw = msg.yaw;
  planner_cmd_.yaw_rate = msg.yaw_dot;

  // 事件驱动: 只要处于避障规划模式下, 收到一帧就发一帧, 实现飞控和规划器同步
  if (px4_.isOffboard() && planner_active_) {
    px4_.sendPlannerSetpointENU(planner_cmd_);
  }
}

void TrajectoryTracker::rvizGoalCallback(const geometry_msgs::msg::PoseStamped & msg)
{
  // 追踪接管模式: 控制权已在算法手中, 静态目标点语义不适用 (会引入
  // 到达交还), 忽略并提示
  if (node_.get_parameter("chase_mode").as_bool()) {
    RCLCPP_WARN(logger_, "追踪接管模式忽略 RViz 目标点 (控制权归追踪算法)");
    return;
  }
  const double target_z = node_.get_parameter("goal_z_height").as_double();
  geometry_msgs::msg::PoseStamped goal = msg;
  goal.pose.position.z = target_z;
  RCLCPP_INFO(
    logger_, "拦截到RViz目标点，已将其高度修改为 Z = %.1f 米，并转发至规划器", target_z);

  // 点击目标点即接管控制权: 记录目标点(ENU)并进入避障规划自动飞行模式
  goal_enu_[0] = goal.pose.position.x;
  goal_enu_[1] = goal.pose.position.y;
  goal_enu_[2] = goal.pose.position.z;
  has_goal_ = true;
  has_planner_cmd_ = false;
  planner_active_ = true;
  RCLCPP_INFO(
    logger_, "控制权已接管，等待轨迹规划，将自动飞往目标点，到达后自动切回 AUTO_LOITER");

  goal_3d_publisher_->publish(goal);
}

void TrajectoryTracker::checkGoalReached()
{
  if (!has_goal_) {
    return;
  }

  // 当前位置/速度经执行层取 (NED 语义), 换算回 ENU 判定
  const auto p = px4_.localPosition();
  const auto v = px4_.velocityNED();
  if (!(p.xy_valid && p.z_valid) || !v.valid) {
    return;   // 无定位/速度数据, 不判定
  }
  const double ex = p.y, ey = p.x, ez = -p.z;   // NED -> ENU
  const double speed = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);

  const double dx = goal_enu_[0] - ex;
  const double dy = goal_enu_[1] - ey;
  const double dz = goal_enu_[2] - ez;
  const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);

  if (dist < node_.get_parameter("goal_reach_dist").as_double() &&
    speed < node_.get_parameter("goal_reach_speed").as_double())
  {
    planner_active_ = false;
    has_goal_ = false;
    if (node_.get_parameter("return_to_loiter").as_bool()) {
      // 自动交还控制权: 切回 AUTO_LOITER, 由 PX4 定点悬停, QGC 可直接接管
      px4_.requestLoiter();
      RCLCPP_INFO(
        logger_, "\033[32m已到达目标点 (距离 %.2f 米)，已切回 AUTO_LOITER，控制权交还 QGC\033[0m",
        dist);
    } else {
      RCLCPP_INFO(
        logger_, "\033[32m已到达目标点 (距离 %.2f 米)，保持 OFFBOARD 悬停\033[0m", dist);
    }
  }
}

}  // namespace flylab_control
