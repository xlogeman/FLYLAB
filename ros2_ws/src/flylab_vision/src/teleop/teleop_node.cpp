// Copyright 2026 flylab
/// 手动遥控节点 —— 地面站双摇杆 → offboard 速度/偏航角速率
///
/// 状态机: IDLE(等 teleop_start) → ENGAGING(接管 offboard) →
///         ENGAGED(按摇杆量下发速度+yaw速率, 回中=悬停, 流不能断) →
///         RELEASE(悬停+请求 LOITER, 确认退出 offboard 后回 IDLE)
///
/// 遥控量输入 (geometry_msgs/Twist, 归一化 -1..1, 地面站双摇杆实时下发):
///   linear.x 前+ linear.y 右+ linear.z 升+ angular.z 左转+
/// 各分量按速度上限换算 (力度 = 拨杆/摇杆偏离中位的距离), 死区 0.06;
/// 全部回中 = 零速度悬停 (流不能断)
///
/// 安全防御: 上锁 / AUTO.LAND 接管 / 飞控数据断流 → 立即交还控制权。
/// 使用前提: 已解锁升空 (地面 unarmed 状态 offboard 无法起飞)。
/// 运行: ros2 run flylab_vision teleop_node --ros-args -p link:=mavros|uxrce
///       -p v_xy:=10.0 -p v_z:=2.0 -p yaw_rate_deg:=30.0
///       (v_xy/v_z 仅作初始默认, 运行时由地面站限速滑杆经
///       /flylab/teleop_v_limit 覆盖)
///
/// CBF 安全滤波 (方案 B: 速度层指令偏转, 滤波器内嵌不走话题链):
///   composite_cbf 的 CbfSafetyFilter (纯 Eigen 库, 输入输出均为机体系加速度
///   设定点) 直接编进本节点。安全模式开启 (/flylab/cbf_enable, latched Bool)
///   且速度/姿态数据可用时, 每 tick:
///     v_des  = 摇杆量 × 速度上限 (机体系 FRD)
///     a_des  = k·(v_des − v_body)              P 律转加速度设定点
///     a_safe = CBF.apply_filter(a_des)         障碍约束下的最小修正
///     v_cmd  = v_des + (a_safe − a_des)·T      修正量折算回速度指令 (偏转
///                                              时间常数 T; 无障碍时差值为
///                                              零, 行为与直通完全一致)
///   v_cmd 按摇杆速度上限二次夹紧后走原 offboard 速度链路下发。
///   失效安全: 障碍超时 (CBF_WARN_OBS_TIMEOUT) → 滤波器内部清空障碍 → 修正
///   归零自动直通; 速度/姿态无效 → 跳过滤波直接下发 v_des。

#include <cmath>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>

#include "composite_cbf/CbfSafetyFilter.hpp"
#include "offboard/px4_offboard_client.hpp"
#include "common/gcs_topics.hpp"

namespace flylab_vision
{

namespace
{
constexpr const char kCmdStart[] = "teleop_start";
constexpr const char kCmdStop[] = "teleop_stop";
constexpr double kDeadzone = 0.06;     // 归一化量死区 (拨杆/摇杆回中抖动)
constexpr double kWarmupSec = 1.0;     // 接管: setpoint 预热时长
constexpr double kRetrySec = 5.0;      // 接管重试窗口 (超时判 FAILED)
constexpr double kReleaseSec = 2.0;    // 交还: 等 LOITER 确认的上限
constexpr double kPendingSec = 10.0;   // start 早到: 等飞控状态就绪的上限
}  // namespace

class TeleopNode : public rclcpp::Node
{
public:
  TeleopNode()
  : Node("teleop_node")
  {
    const auto cmd_topic = declare_parameter<std::string>("cmd_topic", topics::CMD_TOPIC);
    const auto twist_topic =
      declare_parameter<std::string>("teleop_cmd_topic", topics::TELEOP_CMD_TOPIC);
    const auto status_topic =
      declare_parameter<std::string>("status_topic", topics::TELEOP_STATUS_TOPIC);
    const auto v_limit_topic =
      declare_parameter<std::string>("v_limit_topic", topics::TELEOP_V_LIMIT_TOPIC);
    link_ = declare_parameter<std::string>("link", "mavros");
    v_xy_ = declare_parameter<double>("v_xy", 10.0);                  // 平移速度上限 (m/s)
    v_z_ = declare_parameter<double>("v_z", 2.0);                     // 升降速度上限 (m/s)
    yaw_rate_rad_ = declare_parameter<double>("yaw_rate_deg", 30.0) * M_PI / 180.0;
    link_fresh_timeout_ = declare_parameter<double>("link_fresh_timeout", 1.0);

    // ---------- CBF 安全滤波参数 ----------
    const auto enable_topic =
      declare_parameter<std::string>("cbf_enable_topic", topics::CBF_ENABLE_TOPIC);
    const auto obstacle_topic =
      declare_parameter<std::string>("cbf_obstacle_topic", topics::CBF_OBSTACLE_TOPIC);
    cbf_enable_ = declare_parameter<bool>("cbf_enable", false);
    cbf_k_ = declare_parameter<double>("cbf_k", 2.0);    // P 律增益 (v→a)
    cbf_T_ = declare_parameter<double>("cbf_T", 0.9);    // 偏转时间常数 (a→v 折算)
    CbfConfig cfg;
    cfg.epsilon = declare_parameter<float>("epsilon", 1.0f);   // 避障半径 [m] (含机体尺寸)
    cfg.pole_0 = declare_parameter<float>("pole_0", -2.5f);
    cfg.kappa = declare_parameter<float>("kappa", 70.f);
    cfg.gamma = declare_parameter<float>("gamma", 60.f);
    cfg.alpha = declare_parameter<float>("alpha", 2.f);
    cfg.lp_gain_in = declare_parameter<float>("lp_gain_in", 0.4f);
    cfg.lp_gain_out = declare_parameter<float>("lp_gain_out", 0.6f);
    // 匹配 v_xy=10m/s 的机动包线: 10m/s 全减速需 ~10m 刹车距离, 3m/s² 拦不住
    cfg.max_acc_xy = declare_parameter<float>("max_acc_xy", 6.f);
    cfg.max_acc_z = declare_parameter<float>("max_acc_z", 4.f);
    cfg.obs_to = declare_parameter<float>("obs_to", 1.f);
    cfg.cmd_to = declare_parameter<float>("cmd_to", 1.f);
    cbf_.setConfig(cfg);

    cbf_enable_sub_ = create_subscription<std_msgs::msg::Bool>(
      enable_topic, rclcpp::QoS(1).reliable().transient_local(),
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        if (msg->data == cbf_enable_) {
          return;
        }
        cbf_enable_ = msg->data;
        RCLCPP_INFO(get_logger(), "\033[32mCBF 安全滤波: %s\033[0m",
                    cbf_enable_ ? "开启" : "关闭 (指令直通)");
      });
    // 障碍点云: cbf_pc_selector 输出, 机体系 (lidar_ned, FRD 语义) 降采样
    obstacle_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      obstacle_topic, rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {obstacleCb(msg);});
    RCLCPP_INFO(
      get_logger(), "CBF 安全滤波待命 (开关 %s, 障碍 %s, 当前 %s)",
      enable_topic.c_str(), obstacle_topic.c_str(),
      cbf_enable_ ? "开启" : "关闭");

    if (link_ == "uxrce") {
      client_ = std::make_unique<Px4OffboardClientUxrce>(*this);
    } else if (link_ == "mavros") {
      client_ = std::make_unique<Px4OffboardClientMavros>(*this);
    } else {
      RCLCPP_ERROR(get_logger(), "未知链路 '%s' (可选 mavros|uxrce)", link_.c_str());
      throw std::runtime_error("unknown link: " + link_);
    }

    cmd_sub_ = create_subscription<std_msgs::msg::String>(
      cmd_topic, 10,
      [this](const std_msgs::msg::String::SharedPtr msg) {
        if (msg->data == kCmdStart) {
          requestStart();
        } else if (msg->data == kCmdStop) {
          requestStop();
        }
      });
    twist_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      twist_topic, 10,
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) {twist_ = *msg;});
    // 速度上限运行时同步 (latched Float64MultiArray [v_xy, v_z], m/s):
    // 地面站右栏限速滑杆下发, 收到即改写换算上限 (夹紧防越界; 后启动的
    // 遥控节点一接入即拿到地面站当前滑杆值)。变化时节流打印, ENGAGED 中
    // 改动即时生效 —— 下一 tick 摇杆量即按新上限换算
    v_limit_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      v_limit_topic, rclcpp::QoS(1).reliable().transient_local(),
      [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
        if (msg->data.size() < 2) {
          RCLCPP_WARN(get_logger(), "速度上限消息格式错误 (期望 [v_xy, v_z])");
          return;
        }
        const double v_xy = std::clamp(msg->data[0], 5.0, 15.0);
        const double v_z = std::clamp(msg->data[1], 1.0, 5.0);
        if (v_xy == v_xy_ && v_z == v_z_) {
          return;
        }
        v_xy_ = v_xy;
        v_z_ = v_z;
        RCLCPP_INFO(get_logger(), "速度上限更新: v_xy=%.1f v_z=%.1f m/s", v_xy_, v_z_);
      });
    status_pub_ = create_publisher<std_msgs::msg::String>(status_topic, 10);

    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this] {tick();});
    RCLCPP_INFO(
      get_logger(), "手动遥控节点就绪 (link=%s, v_xy=%.1f v_z=%.1f yaw=%.0f°/s), 等待 teleop_start",
      link_.c_str(), v_xy_, v_z_, yaw_rate_rad_ * 180.0 / M_PI);
  }

private:
  enum class State {IDLE, ENGAGING, ENGAGED, RELEASE};

  void publishStatus(const std::string & s)
  {
    if (s == status_) {
      return;
    }
    status_ = s;
    std_msgs::msg::String m;
    m.data = s;
    status_pub_->publish(m);
  }

  void requestStart()
  {
    if (state_ != State::IDLE) {
      return;
    }
    if (!client_->gotStatus()) {
      // mavros/uXRCE 刚启动时状态话题要几秒才通, 而地面站按 500ms 重发
      // start —— 早到的 start 置 pending 等状态一到自动接管 (限时, 见
      // tick() 的 IDLE 分支); 报致命错误的话进程会被界面回收, 用户要
      // 点好几次才撞上一次成功
      if (!start_pending_) {
        start_pending_ = true;
        pending_deadline_ = now() + rclcpp::Duration::from_seconds(kPendingSec);
        RCLCPP_WARN(
          get_logger(), "飞控状态未到, 等待通信链路就绪后自动接管 (最多 %.0fs)",
          kPendingSec);
        publishStatus("engaging");
      }
      return;
    }
    if (!client_->armed()) {
      RCLCPP_ERROR(get_logger(), "飞机未解锁, offboard 无法起飞; 请先用飞行控制起飞");
      publishStatus("error: 未解锁起飞");
      return;
    }
    // 注: 允许在 AUTO.LAND 下接管 —— 飞行控制下发的自动降落可被开遥控
    // 打断 (防炸机出口); offboard 接管即切走 AUTO.LAND。接管成功后若
    // 又进入 AUTO.LAND (failsafe), ENGAGED 态的安全防御仍会退出遥控
    client_->takeoverReset(now());
    state_ = State::ENGAGING;
    publishStatus("engaging");
  }

  void requestStop()
  {
    start_pending_ = false;   // 取消等待中的接管 (不能 pending 挂着日后自动接管)
    if (state_ != State::IDLE) {
      beginRelease("stop");
    }
  }

  /// 交还控制权: 保持悬停流 + 请求 LOITER, 确认退出 offboard (或超时) 后回 IDLE
  void beginRelease(const char * reason)
  {
    RCLCPP_INFO(get_logger(), "退出手动遥控 (%s), 交还控制权 ...", reason);
    release_deadline_ = now() + rclcpp::Duration::from_seconds(kReleaseSec);
    last_loiter_req_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    state_ = State::RELEASE;
    publishStatus("releasing");
  }

  void tick()
  {
    const auto now = this->now();
    switch (state_) {
      case State::IDLE:
        if (start_pending_) {
          if (client_->gotStatus()) {
            start_pending_ = false;
            requestStart();   // 飞控状态已到, 回正常接管校验 (解锁检查等)
          } else if (now > pending_deadline_) {
            start_pending_ = false;
            RCLCPP_ERROR(get_logger(), "等待飞控状态超时 (通信链路是否已开启?)");
            publishStatus("error: 通信链路未通");
          }
        }
        break;
      case State::ENGAGING: {
        const auto rc = client_->takeoverTick(now, kWarmupSec, kRetrySec);
        if (rc == Px4OffboardClientBase::Takeover::ENGAGED) {
          RCLCPP_INFO(
            get_logger(), "\033[32m手动遥控接管成功, 摇杆可用 (回中 = 原地悬停)\033[0m");
          state_ = State::ENGAGED;
          publishStatus("engaged");
        } else if (rc == Px4OffboardClientBase::Takeover::FAILED) {
          RCLCPP_ERROR(get_logger(), "OFFBOARD 接管失败, 回到待命");
          state_ = State::IDLE;
          publishStatus("failed");
        }
        break;
      }
      case State::ENGAGED: {
        // 安全防御: 上锁 / 自动降落 / 断链 → 立即交还
        if (!client_->armed()) {
          RCLCPP_WARN(get_logger(), "检测到已上锁, 退出遥控");
          state_ = State::IDLE;
          publishStatus("idle");
          break;
        }
        if (client_->isAutoLand()) {
          RCLCPP_WARN(get_logger(), "AUTO.LAND 已接管, 停止遥控 setpoint");
          state_ = State::IDLE;
          publishStatus("idle");
          break;
        }
        if (!client_->linkFresh(link_fresh_timeout_)) {
          RCLCPP_WARN(get_logger(), "飞控数据断流, 交还控制权");
          beginRelease("link-lost");
          break;
        }
        applyTwist();
        break;
      }
      case State::RELEASE: {
        client_->sendHover();   // 退出 offboard 前保持流, 防止 offboard failsafe 抢模式
        if (!client_->isOffboard()) {
          RCLCPP_INFO(get_logger(), "\033[32m已退出 OFFBOARD, 控制权交还完成\033[0m");
          state_ = State::IDLE;
          publishStatus("idle");
          break;
        }
        if (now > release_deadline_) {
          RCLCPP_WARN(get_logger(), "等待退出 OFFBOARD 超时, 停止 setpoint 流");
          state_ = State::IDLE;
          publishStatus("idle");
          break;
        }
        if ((now - last_loiter_req_).seconds() > 0.5) {
          client_->requestLoiter();
          last_loiter_req_ = now;
        }
        break;
      }
    }
  }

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
    cbf_.setObstacles(obstacles, ts > 0 ? ts : now().seconds());
  }

  /// 归一化遥控量 → 机体系 FRD 速度 + 偏航角速率 (全部回中 = 原地悬停)。
  /// 安全模式开启且数据可用时, 速度指令先过 CBF 防碰撞偏转 (见文件头注)。
  /// 注意: CBF 只在摇杆有输入时介入 —— 回中悬停不做障碍偏转 (悬停点附近的
  /// 修正会让飞机自行漂移, 观感即"松手了自己在飞"); 悬停防撞是定点环+降高
  /// 等飞控行为的职责, 遥控链路不掺和。
  void applyTwist()
  {
    // 死区: 摇杆回中附近的抖动不产生指令
    auto dz = [](double v) {return std::abs(v) < kDeadzone ? 0.0 : v;};
    const double fwd = dz(twist_.linear.x) * v_xy_;
    const double right = dz(twist_.linear.y) * v_xy_;
    const double down = -dz(twist_.linear.z) * v_z_;      // linear.z 升为正
    const double yaw_rate = -dz(twist_.angular.z) * yaw_rate_rad_;  // 左转+
    const bool stick_zero = fwd == 0.0 && right == 0.0 && down == 0.0;

    // 回中: 恢复原语义 —— 定点悬停; 原地转向 (yaw_rate≠0) 走速度链保住角速率
    if (stick_zero) {
      if (yaw_rate == 0.0) {
        client_->sendHover();
        return;
      }
      client_->sendVelocityFRDYawRate(0.0, 0.0, 0.0, yaw_rate);
      return;
    }

    // ---------- CBF 速度指令偏转 (FRD 全程一致: 点云/速度/加速度同系) ----------
    // 仅在主动打杆时生效, 回中永远不修改指令
    Eigen::Vector3d v_cmd(fwd, right, down);
    if (cbf_enable_) {
      const auto vn = client_->velocityNED();
      const auto q = client_->attitudeNED();
      if (vn.valid && q.valid) {
        // NED 速度 → 机体系 FRD: v_body = R(q_ned→frd)·v_ned
        const Eigen::Quaterniond q_ned_frd(q.w, q.x, q.y, q.z);
        const Eigen::Vector3d v_body = q_ned_frd * Eigen::Vector3d(vn.x, vn.y, vn.z);
        const Eigen::Vector3d v_des(fwd, right, down);
        // P 律 a_des 必须先饱和到滤波器同一加速度包线: 满杆起步时裸值可达
        // k·v_xy=20 m/s², 远超滤波器输出上限 max_acc=3 —— 若不饱和, 修正量
        // (a_safe−a_des)·T 会变成巨大的反向速度 (饱和落差被误当偏转), 飞机
        // 朝摇杆反方向飞。饱和后无障碍时 a_safe≈a_des, 修正天然为零。
        const CbfConfig & cfg = cbf_.config();
        Eigen::Vector3f a_des =
          (cbf_k_ * (v_des - v_body)).cast<float>();
        a_des.x() = std::clamp(a_des.x(), -cfg.max_acc_xy, cfg.max_acc_xy);
        a_des.y() = std::clamp(a_des.y(), -cfg.max_acc_xy, cfg.max_acc_xy);
        a_des.z() = std::clamp(a_des.z(), -cfg.max_acc_z, cfg.max_acc_z);
        Eigen::Vector3f v_body_f = v_body.cast<float>();
        cbf_.setCmd(a_des, now().seconds());
        cbf_.setVel(v_body_f);
        const Eigen::Vector3f a_safe = cbf_.apply_filter(now().seconds());

        // 滤波器状态告警 (节流): 超时/NaN 时滤波器自动退化为直通
        const uint32_t status = cbf_.popStatus();
        if (status & CBF_WARN_OBS_TIMEOUT) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "CBF: 障碍点云超时, 修正暂停 (检查 cbf_pc_selector)");
        }
        if (status & CBF_WARN_CMD_TIMEOUT) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000, "CBF: 指令超时 (内部)");
        }
        if (status & CBF_ERR_NAN_OUTPUT) {
          RCLCPP_ERROR_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "CBF: QP 解 NaN, 本拍按零修正直通");
        }

        // 修正量折算回速度指令, 按摇杆速度上限二次夹紧 (飞控侧仍会三次夹紧)
        const Eigen::Vector3d corr =
          (a_safe.cast<double>() - a_des.cast<double>()) * cbf_T_;
        v_cmd = v_des + corr;
        v_cmd.x() = std::clamp(v_cmd.x(), -v_xy_, v_xy_);
        v_cmd.y() = std::clamp(v_cmd.y(), -v_xy_, v_xy_);
        v_cmd.z() = std::clamp(v_cmd.z(), -v_z_, v_z_);

        // 偏转强度可视化 (节流): 有实际修正时才打印
        if (corr.norm() > 0.1) {
          RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), 1000,
            "CBF 偏转: |Δv|=%.2f m/s (障碍修正生效)", corr.norm());
        }
      } else {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 3000,
          "CBF: 速度/姿态数据无效, 指令直通 (检查飞控里程计)");
      }
    }

    client_->sendVelocityFRDYawRate(v_cmd.x(), v_cmd.y(), v_cmd.z(), yaw_rate);
  }

  State state_ = State::IDLE;
  bool start_pending_ = false;   // start 早到: 等飞控状态就绪后自动接管
  rclcpp::Time pending_deadline_{0, 0, RCL_ROS_TIME};
  std::unique_ptr<Px4OffboardClientBase> client_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr cmd_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr v_limit_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr cbf_enable_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr obstacle_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  CbfSafetyFilter cbf_;
  bool cbf_enable_ = false;
  double cbf_k_ = 2.0;
  double cbf_T_ = 0.6;
  rclcpp::TimerBase::SharedPtr timer_;
  std::string link_;
  std::string status_;
  geometry_msgs::msg::Twist twist_;
  double v_xy_ = 1.0;
  double v_z_ = 2.0;
  double yaw_rate_rad_ = 30.0 * M_PI / 180.0;
  double link_fresh_timeout_ = 1.0;
  rclcpp::Time release_deadline_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_loiter_req_{0, 0, RCL_ROS_TIME};
};

}  // namespace flylab_vision

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<flylab_vision::TeleopNode>());
  rclcpp::shutdown();
  return 0;
}
