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
    const std::string & obstacle_topic = cbf_topics::OBSTACLE_TOPIC);

  // ---------------- 滤波控制 ----------------

  /// 开关 (开关话题回调也走这里; 值不变时不刷日志)。
  /// 线程安全: 订阅回调与上层控制 tick 可能并发 (MultiThreadedExecutor),
  /// 滤波器状态与开关/旁路/夹紧标志统一由 mutex_ 保护
  void setCbfEnabled(bool on);
  bool cbfEnabled() const;

  /// 整体旁路: 蓄意贴近目标的模式 (俯冲打击) 开启后所有指令直通
  void setBypass(bool on);
  bool bypassed() const;

  /// 修正后速度指令二次夹紧上限 [m/s] (<=0 = 该轴不夹紧)。飞控侧仍会再夹紧
  void setVelClamp(double v_xy, double v_z);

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
  Takeover takeoverTick(const rclcpp::Time & now, double warmup_sec, double retry_sec) override;

  // ---------------- 控制指令: 速度指令过 CBF, 其余转发 ----------------

  void sendVelocityFRD(double fwd, double right, double down) override;

  void sendVelocityFRDYawRate(
    double fwd, double right, double down, double yaw_rate) override;

  /// 原地悬停: 永远直通 (悬停防撞是飞控定点环的职责, 见文件头注)
  void sendHover() override {inner_->sendHover();}

  // ---------------- 规划轨迹通道: 直通转发 ----------------
  // 不过 CBF: 轨迹由规划器基于地图避障生成, CBF 只保护机体系速度指令通道
  void sendPlannerSetpointENU(const PlannerSetpointENU & s) override;
  void plannerHeartbeat() override {inner_->plannerHeartbeat();}
  void sendPlannerHover() override {inner_->sendPlannerHover();}

  void requestOffboard() override {inner_->requestOffboard();}
  void requestAutoLand() override {inner_->requestAutoLand();}
  void requestLoiter() override {inner_->requestLoiter();}

private:
  /// CBF 障碍输入: cbf_pc_selector 降采样点云 (机体系, FRD), 提取 x/y/z 送滤波器;
  /// 点带 range 第 4 字段但滤波器只需方向距离三维, NaN 点跳过
  void obstacleCb(const sensor_msgs::msg::PointCloud2::SharedPtr msg);

  /// 机体系 FRD 速度指令 → CBF 防碰撞偏转 (FRD 全程一致: 点云/速度/加速度同系)。
  /// 仅在指令非零时介入; 零指令 (悬停/低速微调) 与旁路/关闭/数据无效时直通。
  /// 全程持锁: 障碍回调可能并发改写滤波器状态 (MultiThreadedExecutor)
  Eigen::Vector3d filterVelocity(double fwd, double right, double down);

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
