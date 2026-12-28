// Copyright 2026 flylab
#include <flylab_control/safety/cbf_offboard_client.hpp>

namespace flylab_control
{

CbfOffboardClient::CbfOffboardClient(
  rclcpp::Node & node, std::unique_ptr<Px4OffboardClientBase> inner,
  const CbfClientConfig & cfg,
  const std::string & enable_topic,
  const std::string & obstacle_topic)
: node_(node), inner_(std::move(inner)), cfg_(cfg), cbf_enable_(cfg.enable)
{
  cbf_.setConfig(cfg_.filter);

  // 开关 (latched): 地面站安全模式按钮下发, 后接入的节点一进来即拿到当前状态
  cbf_enable_sub_ = node_.create_subscription<std_msgs::msg::Bool>(
    enable_topic, rclcpp::QoS(1).reliable().transient_local(),
    [this](const std_msgs::msg::Bool::SharedPtr msg) {setCbfEnabled(msg->data);});
  // 障碍点云: cbf_pc_selector 输出, 机体系 (FRD 语义) 降采样
  obstacle_sub_ = node_.create_subscription<sensor_msgs::msg::PointCloud2>(
    obstacle_topic, rclcpp::SensorDataQoS(),
    [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {obstacleCb(msg);});
  RCLCPP_INFO(
    node_.get_logger(), "CBF 安全滤波执行层待命 (开关 %s, 障碍 %s, 当前 %s)",
    enable_topic.c_str(), obstacle_topic.c_str(),
    cbf_enable_ ? "开启" : "关闭 (指令直通)");
}

void CbfOffboardClient::setCbfEnabled(bool on)
{
  std::lock_guard<std::mutex> lk(mutex_);
  if (on == cbf_enable_) {
    return;
  }
  cbf_enable_ = on;
  RCLCPP_INFO(
    node_.get_logger(), "\033[32mCBF 安全滤波: %s\033[0m",
    cbf_enable_ ? "开启" : "关闭 (指令直通)");
}

bool CbfOffboardClient::cbfEnabled() const
{
  std::lock_guard<std::mutex> lk(mutex_);
  return cbf_enable_;
}

void CbfOffboardClient::setBypass(bool on)
{
  std::lock_guard<std::mutex> lk(mutex_);
  if (on == bypass_) {
    return;
  }
  bypass_ = on;
  RCLCPP_WARN(
    node_.get_logger(), "\033[33mCBF 安全滤波旁路: %s\033[0m",
    bypass_ ? "开启 (指令直通, 避障暂停)" : "关闭 (避障恢复)");
}

bool CbfOffboardClient::bypassed() const
{
  std::lock_guard<std::mutex> lk(mutex_);
  return bypass_;
}

void CbfOffboardClient::setVelClamp(double v_xy, double v_z)
{
  std::lock_guard<std::mutex> lk(mutex_);
  clamp_v_xy_ = v_xy;
  clamp_v_z_ = v_z;
}

CbfOffboardClient::Takeover CbfOffboardClient::takeoverTick(const rclcpp::Time & now, double warmup_sec, double retry_sec)
{
  return inner_->takeoverTick(now, warmup_sec, retry_sec);
}

void CbfOffboardClient::sendVelocityFRD(double fwd, double right, double down)
{
  const Eigen::Vector3d v = filterVelocity(fwd, right, down);
  inner_->sendVelocityFRD(v.x(), v.y(), v.z());
}

void CbfOffboardClient::sendVelocityFRDYawRate(
  double fwd, double right, double down, double yaw_rate)
{
  const Eigen::Vector3d v = filterVelocity(fwd, right, down);
  inner_->sendVelocityFRDYawRate(v.x(), v.y(), v.z(), yaw_rate);
}

void CbfOffboardClient::sendPlannerSetpointENU(const PlannerSetpointENU & s)
{
  inner_->sendPlannerSetpointENU(s);
}

void CbfOffboardClient::obstacleCb(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  std::vector<Eigen::Vector3f> obstacles;
  obstacles.reserve(msg->width * msg->height);
  const uint8_t * data = msg->data.data();
  for (size_t i = 0; i < msg->width * msg->height; ++i) {
    const uint8_t * p = data + i * msg->point_step;
    Eigen::Vector3f v;
    memcpy(v.data(), p + msg->fields[0].offset, sizeof(float));
    memcpy(v.data() + 1, p + msg->fields[1].offset, sizeof(float));
    memcpy(v.data() + 2, p + msg->fields[2].offset, sizeof(float));
    if (!v.hasNaN()) {
      obstacles.push_back(v);
    }
  }
  const double ts = rclcpp::Time(msg->header.stamp).seconds();
  std::lock_guard<std::mutex> lk(mutex_);
  cbf_.setObstacles(obstacles, ts > 0 ? ts : node_.now().seconds());
}

Eigen::Vector3d CbfOffboardClient::filterVelocity(double fwd, double right, double down)
{
  const Eigen::Vector3d v_des(fwd, right, down);
  std::lock_guard<std::mutex> lk(mutex_);
  if (bypass_ || !cbf_enable_ || v_des.norm() < 1e-6) {
    return v_des;
  }
  const auto vn = inner_->velocityNED();
  const auto q = inner_->attitudeNED();
  if (!(vn.valid && q.valid)) {
    RCLCPP_WARN_THROTTLE(
      node_.get_logger(), *node_.get_clock(), 3000,
      "CBF: 速度/姿态数据无效, 指令直通 (检查飞控里程计)");
    return v_des;
  }

  // NED 速度 → 机体系 FRD: v_body = R(q_ned→frd)·v_ned
  const Eigen::Quaterniond q_ned_frd(q.w, q.x, q.y, q.z);
  const Eigen::Vector3d v_body = q_ned_frd * Eigen::Vector3d(vn.x, vn.y, vn.z);
  // P 律 a_des 必须先饱和到滤波器同一加速度包线: 满速指令起步时裸值可达
  // k·|v_des|, 远超滤波器输出上限 —— 若不饱和, 修正量 (a_safe−a_des)·T 会
  // 变成巨大的反向速度 (饱和落差被误当偏转)。饱和后无障碍时 a_safe≈a_des,
  // 修正天然为零。
  const CbfConfig & cfg = cbf_.config();
  Eigen::Vector3f a_des = (cfg_.k * (v_des - v_body)).cast<float>();
  a_des.x() = std::clamp(a_des.x(), -cfg.max_acc_xy, cfg.max_acc_xy);
  a_des.y() = std::clamp(a_des.y(), -cfg.max_acc_xy, cfg.max_acc_xy);
  a_des.z() = std::clamp(a_des.z(), -cfg.max_acc_z, cfg.max_acc_z);
  Eigen::Vector3f v_body_f = v_body.cast<float>();
  cbf_.setCmd(a_des, node_.now().seconds());
  cbf_.setVel(v_body_f);
  const Eigen::Vector3f a_safe = cbf_.apply_filter(node_.now().seconds());

  // 滤波器状态告警 (节流): 超时/NaN 时滤波器自动退化为直通
  const uint32_t status = cbf_.popStatus();
  if (status & CBF_WARN_OBS_TIMEOUT) {
    RCLCPP_WARN_THROTTLE(
      node_.get_logger(), *node_.get_clock(), 2000,
      "CBF: 障碍点云超时, 修正暂停 (检查 cbf_pc_selector)");
  }
  if (status & CBF_WARN_CMD_TIMEOUT) {
    RCLCPP_WARN_THROTTLE(
      node_.get_logger(), *node_.get_clock(), 2000, "CBF: 指令超时 (内部)");
  }
  if (status & CBF_ERR_NAN_OUTPUT) {
    RCLCPP_ERROR_THROTTLE(
      node_.get_logger(), *node_.get_clock(), 2000,
      "CBF: QP 解 NaN, 本拍按零修正直通");
  }

  // 修正量折算回速度指令, 按调用方速度上限二次夹紧
  const Eigen::Vector3d corr =
    (a_safe.cast<double>() - a_des.cast<double>()) * cfg_.T;
  Eigen::Vector3d v_cmd = v_des + corr;
  if (clamp_v_xy_ > 0.0) {
    v_cmd.x() = std::clamp(v_cmd.x(), -clamp_v_xy_, clamp_v_xy_);
    v_cmd.y() = std::clamp(v_cmd.y(), -clamp_v_xy_, clamp_v_xy_);
  }
  if (clamp_v_z_ > 0.0) {
    v_cmd.z() = std::clamp(v_cmd.z(), -clamp_v_z_, clamp_v_z_);
  }

  // 偏转可视化 (节流): 输入/输出机体系 FRD 速度 + 当前机体速度
  if (corr.norm() > 0.1) {
    RCLCPP_INFO_THROTTLE(
      node_.get_logger(), *node_.get_clock(), 1000,
      "CBF v_in=[%.2f %.2f %.2f] v_out=[%.2f %.2f %.2f] |Δv|=%.2f",
      v_des.x(), v_des.y(), v_des.z(),
      v_cmd.x(), v_cmd.y(), v_cmd.z(), corr.norm());
  }
  return v_cmd;
}

}  // namespace flylab_control
