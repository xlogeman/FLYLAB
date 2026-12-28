// Copyright 2026 flylab
#ifndef CBF_OFFBOARD_CLIENT_HPP_
#define CBF_OFFBOARD_CLIENT_HPP_

/// CBF 安全滤波执行层 —— Px4OffboardClientBase 装饰器。
///
/// 把 composite_cbf 的 CbfSafetyFilter 沉到 offboard 执行层入口: 所有上层
/// 模式 (手动遥控 / 视觉降落 / 追踪反控) 的速度指令统一在 sendVelocityFRD*
/// 处过防碰撞偏转, 一处接入全链路受保护。
///
/// 每 tick (速度指令非零时):
///   v_body  = R(q_ned→frd)·v_ned            飞控速度旋到机体系 FRD
///   a_des   = k·(v_des − v_body)            P 律转加速度设定点 (饱和到包线)
///   a_safe  = CBF.apply_filter(a_des)       障碍约束下的最小修正
///   v_cmd   = v_des + (a_safe − a_des)·T    修正量折算回速度指令
///   v_cmd   按调用方速度上限二次夹紧 (setVelClamp)
///
/// 失效安全:
///   - 障碍点云超时 → 滤波器内部清空障碍, 修正归零自动直通
///   - 速度/姿态数据无效 → 跳过滤波直接下发
///   - QP 解 NaN → 本拍零修正直通
///
/// 不滤波的通道:
///   - sendHover(): 悬停是定点环职责, 修正会让飞机自行漂移, 永远直通
///   - v_des ≈ 0 的速度指令: 与悬停同理 (如降落末段的低速下降)
///
/// 蓄意贴近目标的模式 (俯冲打击) 用 setBypass(true) 整体旁路。

#include <cmath>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/bool.hpp>

#include "composite_cbf/CbfSafetyFilter.hpp"
#include <flylab_control/safety/cbf_topics.hpp>
#include <flylab_control/offboard/px4_offboard_client_base.hpp>

namespace flylab_control
{

/// 装饰器配置 (namespace 级: 默认参数语法要求在类定义完成前可见)
struct CbfClientConfig
{
  double k = 2.0;       // P 律增益 (v→a)
  double T = 0.9;       // 偏转时间常数 (a→v 折算)
  bool enable = false;  // 初始开关 (运行时由 enable_topic latched Bool 覆盖)
  CbfConfig filter{};   // CBF 核心参数 (epsilon/kappa/gamma/max_acc_*/...)
};

class CbfOffboardClient : public Px4OffboardClientBase
{
public:

  /// inner: 具体链路客户端 (Mavros/Uxrce), 被本装饰器持有并转发
  /// enable_topic / obstacle_topic: CBF 开关与障碍点云话题
  CbfOffboardClient(
    rclcpp::Node & node, std::unique_ptr<Px4OffboardClientBase> inner,
    const CbfClientConfig & cfg = CbfClientConfig{},
    const std::string & enable_topic = cbf_topics::ENABLE_TOPIC,
    const std::string & obstacle_topic = cbf_topics::OBSTACLE_TOPIC)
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

  // ---------------- 滤波控制 ----------------

  /// 开关 (开关话题回调也走这里; 值不变时不刷日志)。
  /// 线程安全: 订阅回调与上层控制 tick 可能并发 (MultiThreadedExecutor),
  /// 滤波器状态与开关/旁路/夹紧标志统一由 mutex_ 保护
  void setCbfEnabled(bool on)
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
  bool cbfEnabled() const
  {
    std::lock_guard<std::mutex> lk(mutex_);
    return cbf_enable_;
  }

  /// 整体旁路: 蓄意贴近目标的模式 (俯冲打击) 开启后所有指令直通
  void setBypass(bool on)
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
  bool bypassed() const
  {
    std::lock_guard<std::mutex> lk(mutex_);
    return bypass_;
  }

  /// 修正后速度指令二次夹紧上限 [m/s] (<=0 = 该轴不夹紧)。飞控侧仍会再夹紧
  void setVelClamp(double v_xy, double v_z)
  {
    std::lock_guard<std::mutex> lk(mutex_);
    clamp_v_xy_ = v_xy;
    clamp_v_z_ = v_z;
  }

  // ---------------- 状态查询 / 接管状态机: 全部转发内层 ----------------

  bool gotStatus() const override {return inner_->gotStatus();}
  bool armed() const override {return inner_->armed();}
  bool isOffboard() const override {return inner_->isOffboard();}
  bool isAutoLand() const override {return inner_->isAutoLand();}
  bool linkFresh(double timeout_sec) const override {return inner_->linkFresh(timeout_sec);}
  std::string modeName() const override {return inner_->modeName();}
  LocalPosNED localPosition() const override {return inner_->localPosition();}
  AttitudeNED attitudeNED() const override {return inner_->attitudeNED();}
  VelocityNED velocityNED() const override {return inner_->velocityNED();}
  double controlHeadingNED() const override {return inner_->controlHeadingNED();}

  void takeoverReset(const rclcpp::Time & now) override {inner_->takeoverReset(now);}
  Takeover takeoverTick(const rclcpp::Time & now, double warmup_sec, double retry_sec) override
  {
    return inner_->takeoverTick(now, warmup_sec, retry_sec);
  }

  // ---------------- 控制指令: 速度指令过 CBF, 其余转发 ----------------

  void sendVelocityFRD(double fwd, double right, double down) override
  {
    const Eigen::Vector3d v = filterVelocity(fwd, right, down);
    inner_->sendVelocityFRD(v.x(), v.y(), v.z());
  }

  void sendVelocityFRDYawRate(
    double fwd, double right, double down, double yaw_rate) override
  {
    const Eigen::Vector3d v = filterVelocity(fwd, right, down);
    inner_->sendVelocityFRDYawRate(v.x(), v.y(), v.z(), yaw_rate);
  }

  /// 原地悬停: 永远直通 (悬停防撞是飞控定点环的职责, 见文件头注)
  void sendHover() override {inner_->sendHover();}

  // ---------------- 规划轨迹通道: 直通转发 ----------------
  // 不过 CBF: 轨迹由规划器基于地图避障生成, CBF 只保护机体系速度指令通道
  void sendPlannerSetpointENU(const PlannerSetpointENU & s) override
  {
    inner_->sendPlannerSetpointENU(s);
  }
  void plannerHeartbeat() override {inner_->plannerHeartbeat();}
  void sendPlannerHover() override {inner_->sendPlannerHover();}

  void requestOffboard() override {inner_->requestOffboard();}
  void requestAutoLand() override {inner_->requestAutoLand();}
  void requestLoiter() override {inner_->requestLoiter();}

private:
  /// CBF 障碍输入: cbf_pc_selector 降采样点云 (机体系, FRD), 提取 x/y/z 送滤波器;
  /// 点带 range 第 4 字段但滤波器只需方向距离三维, NaN 点跳过
  void obstacleCb(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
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

  /// 机体系 FRD 速度指令 → CBF 防碰撞偏转 (FRD 全程一致: 点云/速度/加速度同系)。
  /// 仅在指令非零时介入; 零指令 (悬停/低速微调) 与旁路/关闭/数据无效时直通。
  /// 全程持锁: 障碍回调可能并发改写滤波器状态 (MultiThreadedExecutor)
  Eigen::Vector3d filterVelocity(double fwd, double right, double down)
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

  rclcpp::Node & node_;
  std::unique_ptr<Px4OffboardClientBase> inner_;
  CbfClientConfig cfg_;
  CbfSafetyFilter cbf_;
  bool cbf_enable_ = false;
  bool bypass_ = false;
  double clamp_v_xy_ = 0.0;
  double clamp_v_z_ = 0.0;
  mutable std::mutex mutex_;   // 保护 cbf_ / 开关 / 旁路 / 夹紧标志
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr cbf_enable_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr obstacle_sub_;
};

}  // namespace flylab_control

#endif  // CBF_OFFBOARD_CLIENT_HPP_
