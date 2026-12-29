// Copyright 2026 flylab
#include <flylab_control/offboard/px4_offboard_client_uxrce.hpp>

namespace flylab_control
{

Px4OffboardClientUxrce::Px4OffboardClientUxrce(rclcpp::Node & node)
: node_(node)
{
  rclcpp::QoS fmu_qos(rclcpp::KeepLast(1));
  // 与 PX4 发布端 QoS 对齐: best_effort 抗高频遥测背压, transient_local
  // 后接入即补最近一帧 (status/position 冷启动即有值)
  fmu_qos.best_effort().transient_local();

  offboard_control_mode_pub_ = node_.create_publisher<px4_msgs::msg::OffboardControlMode>(
    "/fmu/in/offboard_control_mode", fmu_qos);
  attitude_pub_ = node_.create_publisher<px4_msgs::msg::VehicleAttitudeSetpoint>(
    "/fmu/in/vehicle_attitude_setpoint", fmu_qos);
  trajectory_setpoint_pub_ = node_.create_publisher<px4_msgs::msg::TrajectorySetpoint>(
    "/fmu/in/trajectory_setpoint", fmu_qos);
  vehicle_command_pub_ = node_.create_publisher<px4_msgs::msg::VehicleCommand>(
    "/fmu/in/vehicle_command", fmu_qos);

  vehicle_status_sub_ = node_.create_subscription<px4_msgs::msg::VehicleStatus>(
    "/fmu/out/vehicle_status", fmu_qos,
    [this](const px4_msgs::msg::VehicleStatus::SharedPtr msg) {
      status_ = *msg;
      last_status_time_ = node_.now();
      if (!got_status_) {
        got_status_ = true;
        RCLCPP_INFO(
          node_.get_logger(), "\033[32m已接收到 PX4 飞控数据, MicroXRCEAgent 链路正常 "
          "(当前模式: %s, %s)\033[0m",
          nav_state_name(msg->nav_state),
          msg->arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED ? "已解锁" : "未解锁");
        last_nav_state_ = msg->nav_state;
      }
      // 模式切换跟踪: 任何模式变化 (含 failsafe 接管) 都打印, 链路问题一眼可见
      if (msg->nav_state != last_nav_state_) {
        RCLCPP_INFO(
          node_.get_logger(), "\033[36m飞控模式切换: %s -> %s%s\033[0m",
          nav_state_name(last_nav_state_), nav_state_name(msg->nav_state),
          msg->failsafe ? " [failsafe!]" : "");
        last_nav_state_ = msg->nav_state;
      }
      // failsafe 触发/解除告警 (failsafe 会强制接管模式, 是 "抖动/不降落" 的常见元凶)
      if (msg->failsafe != last_failsafe_) {
        RCLCPP_WARN(
          node_.get_logger(), "\033[33m飞控 failsafe %s (user_took_over=%d)\033[0m",
          msg->failsafe ? "触发" : "解除", msg->failsafe_and_user_took_over);
        last_failsafe_ = msg->failsafe;
      }
    });
  position_sub_ = node_.create_subscription<px4_msgs::msg::VehicleLocalPosition>(
    "/fmu/out/vehicle_local_position", fmu_qos,
    [this](const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg) {
      position_ = *msg;
      last_pos_time_ = node_.now();
    });
  attitude_sub_ = node_.create_subscription<px4_msgs::msg::VehicleAttitude>(
    "/fmu/out/vehicle_attitude", fmu_qos,
    [this](const px4_msgs::msg::VehicleAttitude::SharedPtr msg) {
      attitude_ = *msg;
      got_attitude_ = true;
      attitude_rx_ = std::chrono::steady_clock::now();
    });

  // 切模式指令回执: 被拒绝时给出原因 (如 offboard 流未就绪 / 模式不可用)
  command_ack_sub_ = node_.create_subscription<px4_msgs::msg::VehicleCommandAck>(
    "/fmu/out/vehicle_command_ack", fmu_qos,
    [this](const px4_msgs::msg::VehicleCommandAck::SharedPtr ack) {
      if (ack->command != px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE) {
        return;
      }
      if (ack->result == px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED) {
        RCLCPP_INFO(node_.get_logger(), "切模式指令已被飞控接受");
      } else {
        RCLCPP_WARN(
          node_.get_logger(),
          "\033[33m切模式指令被拒绝: result=%u (%s), param1=%u param2=%d "
          "(常见原因: offboard 数据流未就绪/被打断, 或当前模式不允许切换)\033[0m",
          ack->result, ack_result_name(ack->result), ack->result_param1, ack->result_param2);
      }
    });
}

bool Px4OffboardClientUxrce::armed() const
{
  return status_.arming_state != px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
}

bool Px4OffboardClientUxrce::isOffboard() const
{
  return status_.nav_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD;
}

bool Px4OffboardClientUxrce::isAutoLand() const
{
  return status_.nav_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LAND;
}

bool Px4OffboardClientUxrce::linkFresh(double timeout_sec) const
{
  return got_status_ && (node_.now() - last_status_time_).seconds() <= timeout_sec;
}

Px4OffboardClientUxrce::LocalPosNED Px4OffboardClientUxrce::localPosition() const
{
  LocalPosNED p;
  p.xy_valid = position_.xy_valid;
  p.z_valid = position_.z_valid;
  p.x = position_.x;
  p.y = position_.y;
  p.z = position_.z;
  return p;
}

Px4OffboardClientUxrce::AttitudeNED Px4OffboardClientUxrce::attitudeNED() const
{
  AttitudeNED a;
  if (!got_attitude_) {
    return a;
  }
  a.w = attitude_.q[0];
  a.x = -attitude_.q[1];
  a.y = -attitude_.q[2];
  a.z = -attitude_.q[3];
  a.valid = true;
  return a;
}

Px4OffboardClientUxrce::VelocityNED Px4OffboardClientUxrce::velocityNED() const
{
  VelocityNED v;
  if ((node_.now() - last_pos_time_).seconds() > kVelFreshSec) {
    return v;
  }
  v.valid = position_.v_xy_valid && position_.v_z_valid;
  v.x = position_.vx;
  v.y = position_.vy;
  v.z = position_.vz;
  return v;
}

double Px4OffboardClientUxrce::controlHeadingNED() const
{
  return position_.heading_good_for_control ? position_.heading : 0.0f;
}

void Px4OffboardClientUxrce::sendVelocityFRD(double fwd, double right, double down)
{
  heartbeatVelocity();
  // FRD→NED 手动换算 (uXRCE 无 mavros 的自动 ENU/NED 转换): 按 EKF heading
  // 旋转; 位置/加速度置 NaN 走纯速度控制, yaw 锁当前机头
  const float heading = position_.heading_good_for_control ? position_.heading : 0.0f;
  const float c = std::cos(heading), s = std::sin(heading);
  px4_msgs::msg::TrajectorySetpoint sp;
  sp.position = {NAN, NAN, NAN};
  sp.velocity = {c * static_cast<float>(fwd) - s * static_cast<float>(right),
    s * static_cast<float>(fwd) + c * static_cast<float>(right),
    static_cast<float>(down)};
  sp.acceleration = {NAN, NAN, NAN};
  sp.yaw = heading;
  sp.yawspeed = NAN;
  sp.timestamp = timestamp_now();
  trajectory_setpoint_pub_->publish(sp);
}

void Px4OffboardClientUxrce::sendVelocityFRDYawRate(
  double fwd, double right, double down, double yaw_rate)
{
  heartbeatVelocity();
  const float heading = position_.heading_good_for_control ? position_.heading : 0.0f;
  const float c = std::cos(heading), s = std::sin(heading);
  px4_msgs::msg::TrajectorySetpoint sp;
  sp.position = {NAN, NAN, NAN};
  sp.velocity = {c * static_cast<float>(fwd) - s * static_cast<float>(right),
    s * static_cast<float>(fwd) + c * static_cast<float>(right),
    static_cast<float>(down)};
  sp.acceleration = {NAN, NAN, NAN};
  sp.yaw = NAN;
  sp.yawspeed = static_cast<float>(yaw_rate);
  sp.timestamp = timestamp_now();
  trajectory_setpoint_pub_->publish(sp);
}

bool Px4OffboardClientUxrce::publishAttitudeThrust(const AttitudeThrustENU & t)
{
  px4_msgs::msg::OffboardControlMode mode{};
  mode.timestamp = timestamp_now();
  mode.attitude = true;

  px4_msgs::msg::VehicleAttitudeSetpoint msg{};
  msg.timestamp = mode.timestamp;
  // q_NED_FRD = q_NED_ENU * q_ENU_FLU * q_FLU_FRD，按 PX4 的 wxyz 顺序。
  constexpr double s = 0.7071067811865475244;
  msg.q_d = {static_cast<float>(s * (t.w + t.z)), static_cast<float>(s * (t.x + t.y)),
    static_cast<float>(s * (t.x - t.y)), static_cast<float>(s * (t.w - t.z))};
  msg.thrust_body[2] = -static_cast<float>(t.thrust);
  offboard_control_mode_pub_->publish(mode);
  attitude_pub_->publish(msg);
  return true;
}

void Px4OffboardClientUxrce::plannerHeartbeat()
{
  px4_msgs::msg::OffboardControlMode msg;
  msg.position = true;
  msg.velocity = true;
  msg.acceleration = true;
  msg.attitude = false;
  msg.body_rate = false;
  msg.timestamp = timestamp_now();
  offboard_control_mode_pub_->publish(msg);
}

void Px4OffboardClientUxrce::sendPlannerSetpointENU(const PlannerSetpointENU & s)
{
  plannerHeartbeat();
  px4_msgs::msg::TrajectorySetpoint sp;
  sp.position = {static_cast<float>(s.y), static_cast<float>(s.x), static_cast<float>(-s.z)};
  sp.velocity = {static_cast<float>(s.vy), static_cast<float>(s.vx), static_cast<float>(-s.vz)};
  sp.acceleration = {static_cast<float>(s.ay), static_cast<float>(s.ax), static_cast<float>(-s.az)};
  sp.yaw = static_cast<float>(M_PI / 2.0) - static_cast<float>(s.yaw);
  sp.yawspeed = -static_cast<float>(s.yaw_rate);
  sp.timestamp = timestamp_now();
  trajectory_setpoint_pub_->publish(sp);
}

void Px4OffboardClientUxrce::sendPlannerHover()
{
  plannerHeartbeat();
  px4_msgs::msg::TrajectorySetpoint sp;
  if (position_.xy_valid && position_.z_valid) {
    sp.position = {position_.x, position_.y, position_.z};
  } else {
    sp.velocity = {0.0f, 0.0f, 0.0f};
  }
  sp.yaw = position_.heading;
  sp.yawspeed = NAN;
  sp.timestamp = timestamp_now();
  trajectory_setpoint_pub_->publish(sp);
}

void Px4OffboardClientUxrce::requestMode(float main_mode, float sub_mode)
{
  px4_msgs::msg::VehicleCommand msg;
  msg.command = px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE;
  msg.param1 = 1.0f;   // CUSTOM_MODE_ENABLED
  msg.param2 = main_mode;
  msg.param3 = sub_mode;
  msg.target_system = 1;
  msg.target_component = 1;
  msg.source_system = 1;
  msg.source_component = 1;
  msg.from_external = true;
  msg.timestamp = timestamp_now();
  vehicle_command_pub_->publish(msg);
}

void Px4OffboardClientUxrce::takeoverReset(const rclcpp::Time & now)
{
  takeover_start_ = now;
  last_request_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
  attempts_ = 0;
  engaged_logged_ = false;
}

Px4OffboardClientUxrce::Takeover Px4OffboardClientUxrce::takeoverTick(const rclcpp::Time & now, double warmup_sec, double retry_sec)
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
  sendHover();   // 预热/等待期间持续发心跳+悬停 (既满足切换条件又保持姿态稳定)
  const double elapsed = (now - takeover_start_).seconds();
  if (elapsed > warmup_sec && (now - last_request_).seconds() > 0.5) {
    attempts_++;
    RCLCPP_INFO(
      node_.get_logger(), "请求进入 OFFBOARD (第 %u 次): 当前模式=%s, "
      "已预热 %.1fs, offboard 心跳+悬停 setpoint 持续发送中, 等待飞控确认/ACK ...",
      attempts_, modeName().c_str(), elapsed);
    requestOffboard();
    last_request_ = now;
  }
  if (elapsed > warmup_sec + retry_sec) {
    RCLCPP_WARN(
      node_.get_logger(), "无法进入 OFFBOARD (检查 MicroXRCEAgent / 是否有其他链路占用)");
    return Takeover::FAILED;
  }
  return Takeover::REQUESTING;
}

uint64_t Px4OffboardClientUxrce::timestamp_now()
{
  return static_cast<uint64_t>(rclcpp::Clock(RCL_SYSTEM_TIME).now().nanoseconds() / 1000);
}

void Px4OffboardClientUxrce::heartbeatVelocity()
{
  px4_msgs::msg::OffboardControlMode msg;
  msg.position = false;
  msg.velocity = true;
  msg.acceleration = false;
  msg.attitude = false;
  msg.body_rate = false;
  msg.timestamp = timestamp_now();
  offboard_control_mode_pub_->publish(msg);
}

}  // namespace flylab_control
