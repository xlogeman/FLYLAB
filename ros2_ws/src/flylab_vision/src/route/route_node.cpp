// Copyright 2026 flylab
/// 航线飞行执行节点 —— 地面站地图航点 → offboard 逐航点飞行
///
/// 状态机: IDLE(等 route_start) → ENGAGING(接管 offboard) →
///         FLYING(逐航点位置 P 律导航, 全部到达后交还) →
///         RELEASE(悬停 + 请求 LOITER, 确认退出 offboard 后回 IDLE)
///
/// 导航律 (方案 b): 每 tick 按当前航点算 NED 期望速度
///   v_des = Kp · (p_target − p_now), 按限速夹紧,
/// 再按当前 heading 旋到机体系 FRD 调 sendVelocityFRD —— 速度指令
/// 统一过执行层 CbfOffboardClient 防碰撞偏转 (装饰器, 同 teleop_node)。
/// 机头保持当前航向 (sendVelocityFRD 内部 yaw 设定 = heading)。
///
/// 航点输入 (Float64MultiArray, latched, 地面站 map_view 航点任何编辑
/// 即整条重发): 扁平 [n0,e0,a0, n1,e1,a1, ...] 世界坐标 NED (米)。
/// 飞行中收到新航线即时生效, 目标按"槽位"认点: 目标索引不变, 指向
/// 新列表同槽航点 (越界夹到末点), 与地图高亮"第 done 槽为下一待飞点"
/// 一致 —— 互换/编辑后飞机转向该槽现内容; 置灰进度由 visited 标记按
/// 坐标继承, 独立于目标槽位。空列表视为撤线 → 中断交还。
///
/// 到达判定: 水平距 < reach_dist 且 |Δz| < reach_z 且速度 < reach_speed
/// (防高速穿越误判), 依次切换, 最后一点到达后交还控制权 (LOITER)。
///
/// 安全防御: 上锁 / AUTO.LAND 接管 / 断链 → 立即交还控制权 (同 teleop)。
/// 使用前提: 已解锁升空 (地面 unarmed 状态 offboard 无法接管)。
/// 运行: ros2 run flylab_vision route_node --ros-args -p link:=mavros|uxrce
///       -p v_xy:=8.0 -p v_z:=2.0 -p kp:=0.8
///
/// CBF 安全滤波: 与 teleop_node 同构 —— 节点声明 CBF 参数转发装饰器,
/// 开关经 /flylab/cbf_enable (latched) 下发; 限速值同时作二次夹紧。

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>

#include "composite_cbf/CbfSafetyFilter.hpp"
#include <flylab_control/safety/cbf_offboard_client.hpp>
#include <flylab_control/offboard/px4_offboard_client.hpp>
#include <flylab_control/common/gcs_topics.hpp>

namespace flylab_vision
{

// 执行层 / 控制原语在 flylab_control 包 (control/*), 注入别名
using namespace flylab_control;  // NOLINT

namespace
{
constexpr const char kCmdStart[] = "route_start";
constexpr const char kCmdStop[] = "route_stop";
constexpr double kWarmupSec = 1.0;     // 接管: setpoint 预热时长
constexpr double kRetrySec = 5.0;      // 接管重试窗口 (超时判 FAILED)
constexpr double kReleaseSec = 2.0;    // 交还: 等 LOITER 确认的上限
constexpr double kPendingSec = 10.0;   // start 早到: 等飞控状态就绪的上限
}  // namespace

class RouteNode : public rclcpp::Node
{
public:
  RouteNode()
  : Node("route_node")
  {
    const auto cmd_topic = declare_parameter<std::string>("cmd_topic", flylab_control::topics::CMD_TOPIC);
    const auto wp_topic =
      declare_parameter<std::string>("waypoints_topic", flylab_control::topics::ROUTE_WAYPOINTS_TOPIC);
    const auto status_topic =
      declare_parameter<std::string>("status_topic", flylab_control::topics::ROUTE_STATUS_TOPIC);
    link_ = declare_parameter<std::string>("link", "mavros");
    kp_ = declare_parameter<double>("kp", 0.8);        // 位置 P 律增益 (1/s)
    v_xy_ = declare_parameter<double>("v_xy", 8.0);    // 平移速度上限 (m/s)
    v_z_ = declare_parameter<double>("v_z", 2.0);      // 升降速度上限 (m/s)
    reach_dist_ = declare_parameter<double>("reach_dist", 1.0);    // 到达: 水平距阈值 (m)
    reach_z_ = declare_parameter<double>("reach_z", 1.0);          // 到达: 高度阈值 (m)
    reach_speed_ = declare_parameter<double>("reach_speed", 0.8);  // 到达: 速度阈值 (m/s)
    link_fresh_timeout_ = declare_parameter<double>("link_fresh_timeout", 1.0);

    // ---------- CBF 安全滤波参数 (声明后转发执行层装饰器, 同 teleop) ----------
    cbf_enable_ = declare_parameter<bool>("cbf_enable", false);
    CbfClientConfig ccfg;
    ccfg.enable = cbf_enable_;
    ccfg.k = declare_parameter<double>("cbf_k", 2.0);   // P 律增益 (v→a)
    ccfg.T = declare_parameter<double>("cbf_T", 0.9);   // 偏转时间常数 (a→v 折算)
    CbfConfig cfg;
    cfg.epsilon = declare_parameter<float>("epsilon", 1.0f);   // 避障半径 [m] (含机体尺寸)
    cfg.pole_0 = declare_parameter<float>("pole_0", -2.5f);
    cfg.kappa = declare_parameter<float>("kappa", 70.f);
    cfg.gamma = declare_parameter<float>("gamma", 60.f);
    cfg.alpha = declare_parameter<float>("alpha", 2.f);
    cfg.lp_gain_in = declare_parameter<float>("lp_gain_in", 0.4f);
    cfg.lp_gain_out = declare_parameter<float>("lp_gain_out", 0.6f);
    cfg.max_acc_xy = declare_parameter<float>("max_acc_xy", 6.f);
    cfg.max_acc_z = declare_parameter<float>("max_acc_z", 4.f);
    cfg.obs_to = declare_parameter<float>("obs_to", 1.f);
    cfg.cmd_to = declare_parameter<float>("cmd_to", 1.f);
    ccfg.filter = cfg;

    std::unique_ptr<Px4OffboardClientBase> inner;
    if (link_ == "uxrce") {
      inner = std::make_unique<Px4OffboardClientUxrce>(*this);
    } else if (link_ == "mavros") {
      inner = std::make_unique<Px4OffboardClientMavros>(*this);
    } else {
      RCLCPP_ERROR(get_logger(), "未知链路 '%s' (可选 mavros|uxrce)", link_.c_str());
      throw std::runtime_error("unknown link: " + link_);
    }
    client_ = std::make_unique<CbfOffboardClient>(
      *this, std::move(inner), ccfg,
      flylab_control::topics::CBF_ENABLE_TOPIC, flylab_control::topics::CBF_OBSTACLE_TOPIC);
    // 航线限速即作为 CBF 修正后指令的二次夹紧
    client_->setVelClamp(v_xy_, v_z_);

    cmd_sub_ = create_subscription<std_msgs::msg::String>(
      cmd_topic, 10,
      [this](const std_msgs::msg::String::SharedPtr msg) {
        if (msg->data == kCmdStart) {
          requestStart();
        } else if (msg->data == kCmdStop) {
          requestStop();
        }
      });
    // 航点下发 (latched): 地面站航点任何编辑即整条重发, 飞行中即时生效
    wp_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      wp_topic, rclcpp::QoS(1).reliable().transient_local(),
      [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
        onWaypoints(*msg);
      });
    status_pub_ = create_publisher<std_msgs::msg::String>(status_topic, 10);

    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this] {tick();});
    RCLCPP_INFO(
      get_logger(), "航线飞行节点就绪 (link=%s, kp=%.2f v_xy=%.1f v_z=%.1f "
      "reach=%.1f/%.1f m %.1f m/s), 等待 route_start",
      link_.c_str(), kp_, v_xy_, v_z_, reach_dist_, reach_z_, reach_speed_);
  }

private:
  enum class State {IDLE, ENGAGING, FLYING, RELEASE};

  void publishStatus(const std::string & s)
  {
    // JSON 载荷: state + 执行进度 (done=已到达点数, total=航点总数)。
    // 地面站据此联动菜单/地图 (含"已飞过航点置灰")。变化才发布。
    // done 独立于当前目标索引 wp_idx_ 维护: 由 visited_ 标记向量计数,
    // 换线 (互换/插入/删除) 按坐标继承, 不受目标点在列表中的位置影响。
    size_t done = 0, total = 0;
    wp_lock_.lock();
    total = waypoints_.size();
    done = done_;
    wp_lock_.unlock();
    char buf[160];
    std::snprintf(buf, sizeof(buf),
      "{\"state\":\"%s\",\"done\":%zu,\"total\":%zu}", s.c_str(), done, total);
    if (status_json_ == buf) {
      return;
    }
    status_json_ = buf;
    std_msgs::msg::String m;
    m.data = buf;
    status_pub_->publish(m);
  }

  // ---------- 航点缓存 (ROS 回调线程写入, tick 线程消费) ----------

  void onWaypoints(const std_msgs::msg::Float64MultiArray & msg)
  {
    std::vector<Eigen::Vector3d> wps;
    if (msg.data.size() % 3 == 0) {
      wps.reserve(msg.data.size() / 3);
      for (size_t i = 0; i + 2 < msg.data.size(); i += 3) {
        // 地图侧语义 [n, e, alt]: alt = 高度 (向上为正); 本节点内部
        // 一律 NED (z 下正), 故高度取负 —— 不做这步换算, 正的 alt 会被
        // 当成 NED 的 "原点下方 alt 米", P 律持续向下推飞机撞地
        wps.emplace_back(msg.data[i], msg.data[i + 1], -msg.data[i + 2]);
      }
    } else {
      RCLCPP_WARN(get_logger(), "航点消息长度 %zu 不是 3 的倍数, 忽略", msg.data.size());
      return;
    }
    // 已到达标记与旧航线快照 (换线重映射依据: 坐标匹配, 与索引无关)
    wp_lock_.lock();
    const std::vector<Eigen::Vector3d> old_wps = waypoints_;
    const std::vector<char> old_vis = visited_;
    waypoints_ = wps;
    if (state_ != State::FLYING) {
      // 非飞行中: 新航线缓存进槽, visited 清零 (requestStart 时从 0 起)
      visited_.clear();
      done_ = 0;
      wp_lock_.unlock();
      return;
    }
    if (wps.empty()) {
      visited_.clear();
      done_ = 0;
      wp_lock_.unlock();
      RCLCPP_WARN(get_logger(), "飞行中收到空航线, 按撤线处理: 中断交还");
      beginRelease("route-cleared");
      return;
    }
    // visited 重映射: 新航点坐标命中旧航线中已到达点 (0.3m 内) 即继承,
    // 置灰进度跟着"飞过的位置"走, 互换/插入/删除都不虚增
    std::vector<char> vis(wps.size(), 0);
    size_t done = 0;
    for (size_t j = 0; j < wps.size(); ++j) {
      for (size_t i = 0; i < old_wps.size(); ++i) {
        if (old_vis[i] && (wps[j] - old_wps[i]).norm() < 0.3) {
          vis[j] = 1;
          ++done;
          break;
        }
      }
    }
    // 目标按"槽位"认点: 目标索引不变, 指向新列表同槽航点 (越界夹到
    // 末点)。与地图语义一致 —— 高亮的"下一待飞点"就是槽位 done, 用户
    // 互换/编辑后飞机转向该槽现内容。不做按坐标就近匹配: 航点无身份
    // ID, 互换与"在后面插入新点"无法区分, 就近匹配会让互换操作失效
    // (飞机继续飞原物理点, 用户意图被无视)。
    const size_t cur_idx = wp_idx_;
    const size_t tgt_idx = std::min(cur_idx, wps.size() - 1);
    visited_ = vis;
    done_ = done;
    wp_idx_ = tgt_idx;
    target_ = waypoints_[tgt_idx];
    wp_lock_.unlock();
    RCLCPP_INFO(
      get_logger(), "飞行中航线更新: %zu 点, 当前目标为第 %zu 点 (N %.1f E %.1f ALT %.1f)",
      wps.size(), tgt_idx + 1, target_.x(), target_.y(), -target_.z());
    publishStatus("flying");   // 换线可能改变当前目标槽位, 同步进度给地面站
  }

  // ---------- 接管/交还 (照抄 teleop 状态机语义) ----------

  void requestStart()
  {
    if (state_ != State::IDLE) {
      return;
    }
    wp_lock_.lock();
    const bool has_route = !waypoints_.empty();
    wp_lock_.unlock();
    if (!has_route) {
      RCLCPP_ERROR(get_logger(), "航线为空, 请先在地图上添加目标点");
      publishStatus("error: 航线为空");
      return;
    }
    if (!client_->gotStatus()) {
      // 地面站 500ms 重发 start —— 早到置 pending 等链路就绪自动接管
      if (!start_pending_) {
        start_pending_ = true;
        pending_deadline_ = now() + rclcpp::Duration::from_seconds(kPendingSec);
        RCLCPP_WARN(get_logger(), "飞控状态未到, 等链路就绪后自动接管 (最多 %.0fs)", kPendingSec);
        publishStatus("engaging");
      }
      return;
    }
    if (!client_->armed()) {
      RCLCPP_ERROR(get_logger(), "飞机未解锁, offboard 无法接管; 请先用飞行控制起飞");
      publishStatus("error: 未解锁起飞");
      return;
    }
    Eigen::Vector3d first;
    wp_lock_.lock();
    wp_idx_ = 0;
    first = waypoints_.front();
    target_ = first;
    visited_.assign(waypoints_.size(), 0);   // 进度归零: 无点已到达
    done_ = 0;
    const size_t n = waypoints_.size();
    wp_lock_.unlock();
    RCLCPP_INFO(get_logger(), "开始航线飞行: 共 %zu 点, 目标第 1 点 "
      "(N %.1f E %.1f ALT %.1f)", n, first.x(), first.y(), -first.z());
    client_->takeoverReset(now());
    state_ = State::ENGAGING;
    publishStatus("engaging");
  }

  void requestStop()
  {
    start_pending_ = false;
    if (state_ != State::IDLE) {
      beginRelease("cancel");
    }
  }

  void beginRelease(const char * reason)
  {
    RCLCPP_INFO(get_logger(), "航线飞行退出 (%s), 交还控制权 ...", reason);
    release_deadline_ = now() + rclcpp::Duration::from_seconds(kReleaseSec);
    last_loiter_req_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    state_ = State::RELEASE;
    publishStatus("releasing");
  }

  // ---------- 主循环 ----------

  void tick()
  {
    const auto t = now();
    switch (state_) {
      case State::IDLE:
        if (start_pending_) {
          if (client_->gotStatus()) {
            start_pending_ = false;
            requestStart();
          } else if (t > pending_deadline_) {
            start_pending_ = false;
            RCLCPP_ERROR(get_logger(), "等待飞控状态超时 (通信链路是否已开启?)");
            publishStatus("error: 通信链路未通");
          }
        }
        break;
      case State::ENGAGING: {
        const auto rc = client_->takeoverTick(t, kWarmupSec, kRetrySec);
        if (rc == Px4OffboardClientBase::Takeover::ENGAGED) {
          RCLCPP_INFO(get_logger(), "\033[32mOFFBOARD 接管成功, 开始航线飞行\033[0m");
          state_ = State::FLYING;
          publishStatus("flying");
        } else if (rc == Px4OffboardClientBase::Takeover::FAILED) {
          RCLCPP_ERROR(get_logger(), "OFFBOARD 接管失败, 回到待命");
          state_ = State::IDLE;
          publishStatus("failed");
        }
        break;
      }
      case State::FLYING: {
        // 安全防御: 上锁 / 自动降落 / 断链 → 立即交还 (同 teleop)
        if (!client_->armed()) {
          RCLCPP_WARN(get_logger(), "检测到已上锁, 退出航线飞行");
          state_ = State::IDLE;
          publishStatus("idle");
          break;
        }
        if (client_->isAutoLand()) {
          RCLCPP_WARN(get_logger(), "AUTO.LAND 已接管, 停止航线 setpoint");
          state_ = State::IDLE;
          publishStatus("idle");
          break;
        }
        if (!client_->linkFresh(link_fresh_timeout_)) {
          RCLCPP_WARN(get_logger(), "飞控数据断流, 交还控制权");
          beginRelease("link-lost");
          break;
        }
        navigate();
        break;
      }
      case State::RELEASE: {
        client_->sendHover();   // 退出 offboard 前保持流, 防 failsafe 抢模式
        if (!client_->isOffboard()) {
          RCLCPP_INFO(get_logger(), "\033[32m已退出 OFFBOARD, 控制权交还完成\033[0m");
          state_ = State::IDLE;
          publishStatus("idle");
          break;
        }
        if (t > release_deadline_) {
          RCLCPP_WARN(get_logger(), "等待退出 OFFBOARD 超时, 停止 setpoint 流");
          state_ = State::IDLE;
          publishStatus("idle");
          break;
        }
        if ((t - last_loiter_req_).seconds() > 0.5) {
          client_->requestLoiter();
          last_loiter_req_ = t;
        }
        break;
      }
    }
  }

  // ---------- 导航律: 位置 P 律 → NED 期望速度 → 机体系 FRD ----------

  void navigate()
  {
    wp_lock_.lock();
    Eigen::Vector3d tgt = target_;
    const size_t idx = wp_idx_;
    const size_t total = waypoints_.size();
    wp_lock_.unlock();
    if (total == 0) {
      beginRelease("route-empty");
      return;
    }
    const auto pos = client_->localPosition();
    if (!pos.xy_valid || !pos.z_valid) {
      client_->sendHover();   // 位置无效: 保持悬停流, 等定位恢复
      return;
    }
    const Eigen::Vector3d p(pos.x, pos.y, pos.z);
    Eigen::Vector3d err = tgt - p;

    // 到达判定: 水平距 + 高度 + 速度三阈值 (防高速穿越误判)
    const auto vel = client_->velocityNED();
    const double h_err = std::hypot(err.x(), err.y());
    const double speed =
      vel.valid ? std::hypot(vel.x, vel.y) : 0.0;
    if (h_err < reach_dist_ && std::abs(err.z()) < reach_z_ && speed < reach_speed_) {
      if (idx + 1 >= total) {
        RCLCPP_INFO(get_logger(), "\033[32m航线飞行完成 (%zu 点全部到达), 交还控制权\033[0m", total);
        wp_lock_.lock();
        visited_[idx] = 1;
        done_ = std::count(visited_.begin(), visited_.end(), 1);
        wp_lock_.unlock();
        beginRelease("route-finished");
        return;
      }
      wp_lock_.lock();
      if (!visited_[idx]) {   // 换线后重飞已到过的点: 不重复计数
        visited_[idx] = 1;
        done_ += 1;
      }
      wp_idx_ = idx + 1;
      target_ = waypoints_[wp_idx_];
      tgt = target_;
      wp_lock_.unlock();
      RCLCPP_INFO(get_logger(), "\033[32m第 %zu 点已到达, 飞往第 %zu 点 "
        "(N %.1f E %.1f ALT %.1f)\033[0m",
        idx + 1, wp_idx_ + 1, tgt.x(), tgt.y(), -tgt.z());
      publishStatus("flying");   // 进度变化: done 已推进 (JSON 去重, 只真正发有变化的)
      err = tgt - p;   // 换新目标后重算误差
    }

    // NED 期望速度 (P 律) + 限速夹紧
    Eigen::Vector3d v_des = kp_ * err;
    const double v_h = std::hypot(v_des.x(), v_des.y());
    if (v_h > v_xy_) {
      v_des.x() *= v_xy_ / v_h;
      v_des.y() *= v_xy_ / v_h;
    }
    v_des.z() = std::clamp(v_des.z(), -v_z_, v_z_);

    // NED → 机体系 FRD (仅偏航旋转): 航向必须取执行层 controlHeadingNED()
    // (sendVelocityFRD 内部回旋用的同一个值), 来回旋转才严格闭合。
    // 不能自算姿态四元数: EKF 航向未就绪时执行层按 heading=0 回旋,
    // 两处失配 = 指令方向被偏转整机朝向角, 起步阶段表现为绕弯飞偏
    const double heading = client_->controlHeadingNED();
    const double c = std::cos(heading), s = std::sin(heading);
    const double fwd = c * v_des.x() + s * v_des.y();
    const double right = -s * v_des.x() + c * v_des.y();
    client_->sendVelocityFRD(fwd, right, v_des.z());
  }

  State state_ = State::IDLE;
  bool start_pending_ = false;   // start 早到: 等飞控状态就绪后自动接管
  rclcpp::Time pending_deadline_{0, 0, RCL_ROS_TIME};
  std::unique_ptr<CbfOffboardClient> client_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr wp_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::string link_;
  std::string status_json_;   // 上次发布的 JSON (去重)
  double kp_ = 0.8;
  double v_xy_ = 8.0;
  double v_z_ = 2.0;
  double reach_dist_ = 1.0;
  double reach_z_ = 1.0;
  double reach_speed_ = 0.8;
  double link_fresh_timeout_ = 1.0;
  bool cbf_enable_ = false;

  // 航点缓存 (onWaypoints 回调线程写, tick 线程读, wp_lock_ 保护)
  std::mutex wp_lock_;
  std::vector<Eigen::Vector3d> waypoints_;   // NED 世界坐标 (米)
  std::vector<char> visited_;                // 与 waypoints_ 平行的已到达标记
  size_t done_ = 0;                          // 已到达点数 (visited_ 计数, 独立于目标索引)
  size_t wp_idx_ = 0;                        // 当前目标索引
  Eigen::Vector3d target_{0.0, 0.0, 0.0};    // 当前目标点快照

  rclcpp::Time release_deadline_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_loiter_req_{0, 0, RCL_ROS_TIME};
};

}  // namespace flylab_vision

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<flylab_vision::RouteNode>());
  rclcpp::shutdown();
  return 0;
}
