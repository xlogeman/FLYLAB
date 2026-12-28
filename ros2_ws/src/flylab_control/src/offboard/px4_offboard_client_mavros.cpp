// Copyright 2026 flylab
#include <flylab_control/offboard/px4_offboard_client_mavros.hpp>

namespace flylab_control
{

Px4OffboardClientMavros::Px4OffboardClientMavros(rclcpp::Node & node)
: node_(node)
{
  attitude_pub_ = node_.create_publisher<mavros_msgs::msg::AttitudeTarget>(
    "/mavros/setpoint_raw/attitude", 1);
  setpoint_pub_ = node_.create_publisher<mavros_msgs::msg::PositionTarget>(
    "/mavros/setpoint_raw/local", 10);

  state_sub_ = node_.create_subscription<mavros_msgs::msg::State>(
    "/mavros/state", 10,
    [this](const mavros_msgs::msg::State::SharedPtr msg) {
      const bool first_connected = msg->connected && !state_.connected;
      const bool mode_changed = state_.connected && msg->mode != state_.mode;
      state_ = *msg;
      last_update_ = node_.now();
      if (first_connected) {
        got_status_ = true;
        RCLCPP_INFO(
          node_.get_logger(), "\033[32m已连接 PX4 (MAVROS 链路, 当前模式: %s, %s)\033[0m",
          state_.mode.c_str(), state_.armed ? "已解锁" : "未解锁");
      }
      // 模式切换跟踪: 任何模式变化 (含 failsafe 接管) 都打印, 链路问题一眼可见
      if (mode_changed) {
        RCLCPP_INFO(
          node_.get_logger(), "\033[36m飞控模式切换: %s -> %s\033[0m",
          last_mode_.c_str(), state_.mode.c_str());
      }
      last_mode_ = state_.mode;
    });
  pose_sub_ = node_.create_subscription<geometry_msgs::msg::PoseStamped>(
    "/mavros/local_position/pose", rclcpp::SensorDataQoS(),
    [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
      current_pose_ = *msg;
      got_pose_ = true;
      attitude_rx_ = std::chrono::steady_clock::now();
      last_update_ = node_.now();
    });
  // 速度 (ENU local 系, m/s): CBF 安全滤波的机体速度来源; 1s 未更新视为
  // 速度无效 (滤波器退化为指令直通, 见 teleop_node.applyTwist)。
  // 注: mavros 2.x 无 ~/velocity, 只有 velocity_local (ENU) / velocity_body
  vel_sub_ = node_.create_subscription<geometry_msgs::msg::TwistStamped>(
    "/mavros/local_position/velocity_local", rclcpp::SensorDataQoS(),
    [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
      current_vel_ = *msg;
      got_vel_ = true;
      last_vel_time_ = node_.now();
    });

  set_mode_client_ = node_.create_client<mavros_msgs::srv::SetMode>("/mavros/set_mode");

  // setpoint_raw 插件的 thrust_scaling 默认 NaN: 姿态 setpoint 带 thrust 即被
  // 整条丢弃 (setpoint_raw.cpp attitude_cb) → PX4 断 setpoint 流触发 offboard
  // failsafe 离开 OFFBOARD。插件是独立子节点且 use_global_arguments(false),
  // 命令行 -p / params-file 均传不进去, 只能运行时对插件节点设参。
  // 服务未就绪时每秒重试, 成功后姿态指令通道才算可用 (attitudeSetpointReady)
  setparam_client_ = node_.create_client<rcl_interfaces::srv::SetParameters>(
    "/mavros/setpoint_raw/set_parameters");
  thrust_param_timer_ = node_.create_wall_timer(
    std::chrono::seconds(1), [this] {ensureThrustScaling();});
}

void Px4OffboardClientMavros::ensureThrustScaling()
{
  if (thrust_scaling_ready_ || !setparam_client_->service_is_ready()) {
    return;
  }
  auto request = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
  rcl_interfaces::msg::Parameter p;
  p.name = "thrust_scaling";
  p.value.type = rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE;
  p.value.double_value = 1.0;
  request->parameters.push_back(p);
  setparam_client_->async_send_request(request,
    [this](rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedFuture future) {
      const auto & results = future.get()->results;
      if (!results.empty() && results[0].successful) {
        thrust_scaling_ready_ = true;
        thrust_param_timer_->cancel();
        RCLCPP_INFO(
          node_.get_logger(),
          "MAVROS setpoint_raw thrust_scaling=1.0 已设置, 姿态指令通道就绪");
      } else {
        RCLCPP_WARN(node_.get_logger(), "MAVROS setpoint_raw thrust_scaling 设置失败, 将重试");
      }
    });
}

bool Px4OffboardClientMavros::linkFresh(double timeout_sec) const
{
  return got_status_ && (node_.now() - last_update_).seconds() <= timeout_sec;
}

Px4OffboardClientMavros::LocalPosNED Px4OffboardClientMavros::localPosition() const
{
  LocalPosNED p;
  if (!got_pose_) {
    return p;
  }
  p.xy_valid = p.z_valid = true;
  p.x = current_pose_.pose.position.y;   // ENU -> NED: x_NED = y_ENU
  p.y = current_pose_.pose.position.x;   //            y_NED = x_ENU
  p.z = -current_pose_.pose.position.z;  //            z_NED = -z_ENU
  return p;
}

Px4OffboardClientMavros::AttitudeNED Px4OffboardClientMavros::attitudeNED() const
{
  AttitudeNED a;
  if (!got_pose_) {
    return a;
  }
  const auto & q = current_pose_.pose.orientation;
  // ENU/FLU pose -> NED/FRD 姿态: q_NED_FRD = q_NED_ENU · q_ENU_FLU · q_FLU_FRD
  // 展开式 (√1/2 = 1/√2), 与 uXRCE 后端 vehicle_attitude 取共轭同语义
  const double s = 0.7071067811865476;   // √1/2
  a.w = -s * (q.w + q.z);
  a.x =  s * (q.x + q.y);
  a.y =  s * (q.x - q.y);
  a.z =  s * (q.w - q.z);
  a.valid = true;
  return a;
}

Px4OffboardClientMavros::VelocityNED Px4OffboardClientMavros::velocityNED() const
{
  VelocityNED v;
  if (!got_vel_ || (node_.now() - last_vel_time_).seconds() > kVelFreshSec) {
    return v;
  }
  v.valid = true;
  v.x = current_vel_.twist.linear.y;
  v.y = current_vel_.twist.linear.x;
  v.z = -current_vel_.twist.linear.z;
  return v;
}

void Px4OffboardClientMavros::sendVelocityFRD(double fwd, double right, double down)
{
  const double bx = fwd;          // FRD x 前 = FLU x 前
  const double by = -right;       // FRD y 右 = FLU -y
  const double bz = -down;        // FRD z 下 = FLU -z
  const double yaw = currentYaw();
  const double c = std::cos(yaw), s = std::sin(yaw);
  // FRD→FLU 符号翻转后按 ENU yaw 旋到世界系; setpoint_raw 插件再做
  // ENU→NED 转换 (uXRCE 链路无此自动转换, 需手动换算)

  mavros_msgs::msg::PositionTarget sp;
  sp.header.stamp = node_.now();
  sp.coordinate_frame = mavros_msgs::msg::PositionTarget::FRAME_LOCAL_NED;
  sp.type_mask = kIgnorePosAcc | mavros_msgs::msg::PositionTarget::IGNORE_YAW_RATE;
  sp.velocity.x = c * bx - s * by;
  sp.velocity.y = s * bx + c * by;
  sp.velocity.z = bz;
  sp.yaw = yaw;                   // 保持当前机头
  setpoint_pub_->publish(sp);
}

void Px4OffboardClientMavros::sendVelocityFRDYawRate(
  double fwd, double right, double down, double yaw_rate)
{
  const double bx = fwd;
  const double by = -right;
  const double bz = -down;
  const double yaw = currentYaw();
  const double c = std::cos(yaw), s = std::sin(yaw);

  mavros_msgs::msg::PositionTarget sp;
  sp.header.stamp = node_.now();
  sp.coordinate_frame = mavros_msgs::msg::PositionTarget::FRAME_LOCAL_NED;
  sp.type_mask = kIgnorePosAcc | mavros_msgs::msg::PositionTarget::IGNORE_YAW;
  sp.velocity.x = c * bx - s * by;
  sp.velocity.y = s * bx + c * by;
  sp.velocity.z = bz;
  sp.yaw_rate = -yaw_rate;
  setpoint_pub_->publish(sp);
}

bool Px4OffboardClientMavros::publishAttitudeThrust(const AttitudeThrustENU & t)
{
  using Target = mavros_msgs::msg::AttitudeTarget;
  Target msg{};
  msg.header.stamp = node_.now();
  msg.type_mask = Target::IGNORE_ROLL_RATE | Target::IGNORE_PITCH_RATE | Target::IGNORE_YAW_RATE;
  // setpoint_raw 插件负责 ENU/FLU 转换; thrust_scaling=1.0 由本类构造时
  // 自动向插件节点设置 (见 ensureThrustScaling)。
  msg.orientation.w = t.w;
  msg.orientation.x = t.x;
  msg.orientation.y = t.y;
  msg.orientation.z = t.z;
  msg.thrust = static_cast<float>(t.thrust);
  attitude_pub_->publish(msg);
  return true;
}

void Px4OffboardClientMavros::sendHover()
{
  mavros_msgs::msg::PositionTarget sp;
  sp.header.stamp = node_.now();
  sp.coordinate_frame = mavros_msgs::msg::PositionTarget::FRAME_LOCAL_NED;
  if (got_pose_) {
    sp.type_mask = kIgnoreVelAcc | mavros_msgs::msg::PositionTarget::IGNORE_YAW_RATE;
    sp.position = current_pose_.pose.position;
    sp.yaw = currentYaw();
  } else {
    sp.type_mask = kIgnorePosAcc | mavros_msgs::msg::PositionTarget::IGNORE_YAW |
      mavros_msgs::msg::PositionTarget::IGNORE_YAW_RATE;
    sp.velocity.x = 0.0f;
    sp.velocity.y = 0.0f;
    sp.velocity.z = 0.0f;
  }
  setpoint_pub_->publish(sp);
}

void Px4OffboardClientMavros::sendPlannerSetpointENU(const PlannerSetpointENU & s)
{
  // ENU 原样透传: setpoint_raw 插件负责 ENU→NED (uXRCE 后端需手动 x/y 互换)
  mavros_msgs::msg::PositionTarget sp;
  sp.header.stamp = node_.now();
  sp.coordinate_frame = mavros_msgs::msg::PositionTarget::FRAME_LOCAL_NED;
  sp.type_mask = 0;
  sp.position.x = s.x;
  sp.position.y = s.y;
  sp.position.z = s.z;
  sp.velocity.x = s.vx;
  sp.velocity.y = s.vy;
  sp.velocity.z = s.vz;
  sp.acceleration_or_force.x = s.ax;
  sp.acceleration_or_force.y = s.ay;
  sp.acceleration_or_force.z = s.az;
  sp.yaw = s.yaw;
  sp.yaw_rate = s.yaw_rate;
  setpoint_pub_->publish(sp);
}

void Px4OffboardClientMavros::takeoverReset(const rclcpp::Time & now)
{
  takeover_start_ = now;
  last_request_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
  attempts_ = 0;
  engaged_logged_ = false;
}

Px4OffboardClientMavros::Takeover Px4OffboardClientMavros::takeoverTick(const rclcpp::Time & now, double warmup_sec, double retry_sec)
{
  if (isOffboard()) {
    if (!engaged_logged_) {
      engaged_logged_ = true;
      RCLCPP_INFO(
        node_.get_logger(), "\033[32mOFFBOARD 接管成功 (尝试 %u 次, 耗时 %.1fs)\033[0m",
        attempts_, (now - takeover_start_).seconds());
    }
    return Takeover::ENGAGED;
  }
  sendHover();   // 预热/等待期间持续发悬停 setpoint (满足切换条件又保持姿态稳定)
  const double elapsed = (now - takeover_start_).seconds();
  if (elapsed > warmup_sec && (now - last_request_).seconds() > 0.5) {
    attempts_++;
    RCLCPP_INFO(
      node_.get_logger(), "请求进入 OFFBOARD (第 %u 次): 当前模式=%s, "
      "已预热 %.1fs, 悬停 setpoint 持续发送中, 等待 /mavros/set_mode 服务确认 ...",
      attempts_, modeName().c_str(), elapsed);
    requestOffboard();
    last_request_ = now;
  }
  if (elapsed > warmup_sec + retry_sec) {
    RCLCPP_WARN(
      node_.get_logger(), "无法进入 OFFBOARD (检查 MAVROS / 是否有其他链路占用 setpoint)");
    return Takeover::FAILED;
  }
  return Takeover::REQUESTING;
}

void Px4OffboardClientMavros::requestMode(const std::string & mode)
{
  if (!set_mode_client_->service_is_ready()) {
    RCLCPP_WARN_THROTTLE(
      node_.get_logger(), *node_.get_clock(), 2000, "/mavros/set_mode 服务未就绪");
    return;
  }
  auto request = std::make_shared<mavros_msgs::srv::SetMode::Request>();
  request->custom_mode = mode;
  set_mode_client_->async_send_request(request,
    [this, mode](rclcpp::Client<mavros_msgs::srv::SetMode>::SharedFuture future) {
      if (!future.get()->mode_sent) {
        RCLCPP_WARN(node_.get_logger(), "切换到 %s 模式请求被拒", mode.c_str());
      }
    });
}

double Px4OffboardClientMavros::currentYaw() const
{
  if (!got_pose_) {
    return 0.0;
  }
  const auto & q = current_pose_.pose.orientation;
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

}  // namespace flylab_control
