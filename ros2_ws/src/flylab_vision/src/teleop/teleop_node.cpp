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
/// CBF 安全滤波 (已下沉执行层): offboard 执行层入口套 CbfOffboardClient
/// 装饰器, 所有上层模式 (手动遥控 / 视觉降落 / 追踪反控) 的速度指令统一
/// 过防碰撞偏转, 本节点只负责:
///   - 声明 CBF 参数 (k/T/epsilon/...) 并转发给装饰器
///   - 安全模式开关由地面站经 /flylab/cbf_enable (latched) 下发, 装饰器订阅
///   - 限速滑杆值同时经装饰器 setVelClamp() 作为修正后指令的二次夹紧
/// 回中悬停 (sendHover) 与零指令永不过滤波 (悬停防撞是飞控定点环职责);
/// 俯冲打击等蓄意贴近目标的模式可经装饰器 setBypass() 整体旁路。

#include <flylab_control/controllers/teleop/so3_teleop.hpp>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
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
    const auto cmd_topic = declare_parameter<std::string>("cmd_topic", flylab_control::topics::CMD_TOPIC);
    const auto twist_topic =
      declare_parameter<std::string>("teleop_cmd_topic", flylab_control::topics::TELEOP_CMD_TOPIC);
    const auto status_topic =
      declare_parameter<std::string>("status_topic", flylab_control::topics::TELEOP_STATUS_TOPIC);
    const auto v_limit_topic =
      declare_parameter<std::string>("v_limit_topic", flylab_control::topics::TELEOP_V_LIMIT_TOPIC);
    link_ = declare_parameter<std::string>("link", "mavros");
    motion_.horizontal = declare_parameter<double>("v_xy", 10.0);                  // 平移速度上限 (m/s)
    motion_.vertical = declare_parameter<double>("v_z", 2.0);                     // 升降速度上限 (m/s)
    yaw_rate_rad_ = declare_parameter<double>("yaw_rate_deg", 30.0) * M_PI / 180.0;
    link_fresh_timeout_ = declare_parameter<double>("link_fresh_timeout", 1.0);

    // ---------- CBF 安全滤波参数 (声明后转发执行层装饰器) ----------
    cbf_enable_ = declare_parameter<bool>("cbf_enable", false);
    cbf_k_ = declare_parameter<double>("cbf_k", 2.0);    // P 律增益 (v→a)
    cbf_T_ = declare_parameter<double>("cbf_T", 0.9);    // 偏转时间常数 (a→v 折算)
    CbfClientConfig ccfg;
    ccfg.enable = cbf_enable_;
    ccfg.k = cbf_k_;
    ccfg.T = cbf_T_;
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
    profile_ = declare_parameter<std::string>("vehicle_profile", "manual");
    motion_.acceleration = declare_parameter<double>("so3_accel", 1.5);
    limits_ = {declare_parameter<double>("hover_thrust", 0.5),
      declare_parameter<double>("thrust_span", 0.15),
      declare_parameter<double>("tilt_deg", 15.0) * M_PI / 180, yaw_rate_rad_};
    const double kp = declare_parameter<double>("so3_kp_xy", 2.0);
    const double kv = declare_parameter<double>("so3_kv_xy", 3.0);
    so3_config_.kp = {kp, kp, declare_parameter<double>("so3_kp_z", 4.0)};
    so3_config_.kv = {kv, kv, declare_parameter<double>("so3_kv_z", 4.0)};
    so3_config_.hover_thrust = limits_.hover;
    so3_config_.max_tilt_rad = limits_.tilt_rad;
    RCLCPP_INFO(get_logger(),
      "遥控参数 %s hover=%.3f span=%.3f tilt=%.1f kp=%.2f/%.2f kv=%.2f/%.2f v=%.2f/%.2f a=%.2f",
      profile_.c_str(), limits_.hover, limits_.span, limits_.tilt_rad * 180 / M_PI,
      so3_config_.kp.x(), so3_config_.kp.z(), so3_config_.kv.x(), so3_config_.kv.z(),
      motion_.horizontal, motion_.vertical, motion_.acceleration);
    // Non-owning. Only the guarded attitude output may use the underlying transport.
    transport_ = inner.get();
    client_ = std::make_unique<CbfOffboardClient>(
      *this, std::move(inner), ccfg,
      flylab_control::topics::CBF_ENABLE_TOPIC, flylab_control::topics::CBF_OBSTACLE_TOPIC);
    // 初始限速即作为 CBF 修正后指令的二次夹紧 (地面站滑杆值后续覆盖)
    client_->setVelClamp(motion_.horizontal, motion_.vertical);

    cmd_sub_ = create_subscription<std_msgs::msg::String>(
      cmd_topic, 10,
      [this](const std_msgs::msg::String::SharedPtr msg) {
        if (msg->data == kCmdStart) {
          requestStart();
        } else if (msg->data == kCmdStop) {
          requestStop();
        } else if (state_ == State::ENGAGED) {
          if (msg->data == "teleop_attitude") {
            requested_ = Mode::Attitude;
          } else if (msg->data == "teleop_so3") {
            requested_ = Mode::So3;
          } else if (msg->data == "teleop_velocity") {
            restoreVelocity("");
          }
        }
      });
    twist_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      twist_topic, 1,
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        twist_ = *msg;
        input_rx_ = Clock::now();
      });
    // 速度上限运行时同步 (latched Float64MultiArray [v_xy, v_z], m/s):
    // 地面站右栏限速滑杆下发, 收到即改写换算上限 (夹紧防越界; 后启动的
    // 遥控节点一接入即拿到地面站当前滑杆值)。变化时节流打印, ENGAGED 中
    // 改动即时生效 —— 下一 tick 摇杆量即按新上限换算
    v_limit_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      v_limit_topic, rclcpp::QoS(1).reliable().transient_local(),
      [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
        if (msg->data.size() < 2 || !std::isfinite(msg->data[0]) || !std::isfinite(msg->data[1])) {
          RCLCPP_WARN(get_logger(), "速度上限消息格式错误 (期望 [v_xy, v_z])");
          return;
        }
        const double v_xy = std::clamp(msg->data[0], 5.0, 15.0);
        const double v_z = std::clamp(msg->data[1], 1.0, 5.0);
        if (v_xy == motion_.horizontal && v_z == motion_.vertical) {
          return;
        }
        motion_.horizontal = v_xy;
        motion_.vertical = v_z;
        if (so3_) {so3_->setSpeedLimits(v_xy, v_z);}
        // 限速同时作为 CBF 修正后指令的二次夹紧上限 (执行层装饰器)
        client_->setVelClamp(motion_.horizontal, motion_.vertical);
        RCLCPP_INFO(get_logger(), "速度上限更新: v_xy=%.1f v_z=%.1f m/s", motion_.horizontal, motion_.vertical);
      });
    status_pub_ = create_publisher<std_msgs::msg::String>(status_topic, 10);

    mode_pub_ = create_publisher<std_msgs::msg::String>(topics::TELEOP_MODE_TOPIC, 1);
    timer_ = create_wall_timer(std::chrono::milliseconds(40), [this] {tick();});
    RCLCPP_INFO(
      get_logger(), "手动遥控节点就绪 (link=%s, v_xy=%.1f v_z=%.1f yaw=%.0f°/s), 等待 teleop_start",
      link_.c_str(), motion_.horizontal, motion_.vertical, yaw_rate_rad_ * 180.0 / M_PI);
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
    restoreVelocity("");
    brake_ = false;
    input_rx_ = {};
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
    restoreVelocity("");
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
        drive();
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

  using Clock = std::chrono::steady_clock;
  Clock::time_point input_rx_{}, last_step_{};
  Px4OffboardClientBase * transport_ = nullptr;
  AttitudeLimits limits_{};
  std::optional<AttitudeMapper> mapper_;
  enum class Mode {Velocity, Attitude, So3};
  Mode mode_ = Mode::Velocity;
  std::optional<Mode> requested_;
  So3Config so3_config_;
  So3MotionLimits motion_;
  std::string profile_;
  std::optional<So3Teleop> so3_;
  bool brake_ = false;
  std::string mode_reason_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mode_pub_;

  void restoreVelocity(const std::string & reason)
  {
    brake_ = brake_ || mode_ != Mode::Velocity;
    mode_ = Mode::Velocity;
    so3_.reset();
    mapper_.reset();
    requested_.reset();
    mode_reason_ = reason;
  }

  // Shared by direct attitude and SO(3) (orientation, thrust). CBF is velocity-only.
  bool sendTarget(const Eigen::Quaterniond & q, double thrust)
  {
    return !client_->cbfEnabled() && transport_->sendAttitudeThrustENU(
      {q.w(), q.x(), q.y(), q.z(), thrust});
  }

  // Only format a snapshot on failure, before restoreVelocity clears the reference.
  std::string failureSnapshot(
    const So3State & state, StickInput a, double dt, const std::string & reason) const
  {
    std::ostringstream out;
    out << std::fixed << std::setprecision(3)
        << (so3_ ? "[SO3] " : "[姿态] ") << reason << "，回退速度控制"
        << " | " << link_ << " " << profile_ << " hover=" << limits_.hover << " dt=" << dt * 1000 << " ms"
        << " 杆[前,右,升,左转]=[" << a.forward << "," << a.right << ","
        << a.up << "," << a.left_yaw << "]";
    if (so3_) {
      const auto & ref = so3_->reference();
      const Eigen::Vector3d dp = ref.position - state.position;
      const Eigen::Vector3d dv = ref.velocity - state.velocity;
      out << " | 位置误差=" << dp.norm() << " m (水平=" << dp.head<2>().norm()
          << " 高度差=" << dp.z() << ") 速度误差=" << dv.norm() << " m/s"
          << " | ENU 位置[m] 参考[" << ref.position.transpose()
          << "] 实际[" << state.position.transpose() << "] 速度[m/s] 参考["
          << ref.velocity.transpose() << "] 实际[" << state.velocity.transpose()
          << "] 加速度前馈[m/s²]=[" << ref.acceleration.transpose() << "]";
    }
    return out.str();
  }

  std::string generationFailure(double dt) const
  {
    if (!so3_) {
      return dt >= 0 && dt <= 0.25 ? "姿态映射无效" : "控制周期异常 (允许 0–250 ms)";
    }
    using Failure = So3Teleop::Failure;
    switch (so3_->lastFailure()) {
      case Failure::Period: return "控制周期异常 (允许 0–250 ms)";
      case Failure::State: return "位置或速度含非有限值";
      case Failure::Input: return "摇杆或偏航速率无效";
      case Failure::Tracking: return "三维位置跟踪误差超过 3 m";
      case Failure::Controller: return "SO(3) 外环计算无有效输出";
      case Failure::None: return "未生成姿态指令";
    }
    return "未知计算错误";
  }

  void drive()
  {
    const auto t = Clock::now();
    const bool fresh = t - input_rx_ < std::chrono::milliseconds(400);
    auto dz = [](double v) {return std::abs(v) < kDeadzone ? 0.0 : v;};
    StickInput a{dz(twist_.linear.x), dz(twist_.linear.y),
      dz(twist_.linear.z), dz(twist_.angular.z)};
    const bool centered = !a.forward && !a.right && !a.up && !a.left_yaw;
    const bool valid = std::abs(a.forward) <= 1 && std::abs(a.right) <= 1 &&
      std::abs(a.up) <= 1 && std::abs(a.left_yaw) <= 1;
    So3State state;
    if (requested_ || mode_ != Mode::Velocity) {
      const Mode desired = requested_.value_or(mode_);
      requested_.reset();
      const auto att = client_->attitudeNED();
      const auto v = client_->velocityNED();
      const auto p = client_->localPosition();
      state.position = Eigen::Vector3d(p.y, p.x, -p.z);
      state.velocity = Eigen::Vector3d(v.y, v.x, -v.z);
      const bool odom = p.xy_valid && p.z_valid && v.valid &&
        state.position.allFinite() && state.velocity.allFinite();
      const Eigen::Quaterniond q(att.w, att.x, att.y, att.z);
      if (!fresh || !valid) {
        restoreVelocity(!fresh ? "摇杆输入超时 (≥400 ms)" : "摇杆输入非有限或超过 [-1,1]");
      } else if (client_->cbfEnabled() || !client_->isOffboard()) {
        restoreVelocity("请关闭安全模式并确认 OFFBOARD 接管");
      } else if (!transport_->attitudeSetpointReady()) {
        restoreVelocity("MAVROS 姿态链路未就绪 (thrust_scaling 设置中)");
      } else if (profile_ == "velocity_only") {
        restoreVelocity("无有效机型配置，仅支持速度控制");
      } else if (!limits_.valid()) {
        restoreVelocity("姿态控制参数无效");
      } else if (!transport_->attitudeFresh() || !att.valid || !(std::abs(q.norm()-1) < 0.01)) {
        restoreVelocity("姿态数据过期或无效");
      } else if (mode_ == Mode::So3 && !odom) {
        restoreVelocity("SO(3) 位置或速度反馈无效");
      } else if (desired != mode_) {
        const auto rotation = q.normalized().conjugate().toRotationMatrix();
        const double yaw = std::atan2(rotation(0, 0), rotation(1, 0));
        if (!centered || !v.valid || !(state.velocity.norm() < 0.5) ||
          rotation(2, 2) < std::cos(5 * M_PI / 180)) {
          mode_reason_ = "请回中并稳定悬停后再切换";
        } else if (desired == Mode::So3 && !motion_.valid()) {
          mode_reason_ = "SO(3) 运动限制无效";
        } else if (desired == Mode::So3 && !odom) {
          mode_reason_ = "SO(3) 位置或速度反馈无效";
        } else if (desired == Mode::So3 && (!so3_config_.kp.allFinite() ||
          !so3_config_.kv.allFinite() || so3_config_.kp.minCoeff() <= 0 ||
          so3_config_.kv.minCoeff() <= 0)) {
          mode_reason_ = "SO(3) 增益无效";
        } else {
          mapper_.reset();
          so3_.reset();
          if (desired == Mode::So3) {
            so3_.emplace(so3_config_, state.position, yaw, motion_);
          } else {
            mapper_.emplace(limits_);
            mapper_->reset(yaw);
          }
          mode_ = desired;
          last_step_ = t;
          brake_ = false;
          mode_reason_.clear();
        }
      }
    }
    if (mode_ != Mode::Velocity) {
      const double dt = std::chrono::duration<double>(t - last_step_).count();
      last_step_ = t;
      const auto publish = [&](const auto & target) {
        if (target && sendTarget(target->orientation, target->thrust)) {return;}
        std::string reason;
        if (target) {
          reason = "姿态下发接口拒绝指令 推力=" + std::to_string(target->thrust) +
            " 四元数模长=" + std::to_string(target->orientation.norm());
        } else {
          reason = generationFailure(dt);
        }
        const auto message = failureSnapshot(state, a, dt, reason);
        RCLCPP_ERROR(get_logger(), "%s", message.c_str());
        restoreVelocity(message);
      };
      if (mode_ == Mode::So3) {
        publish(so3_->step(state, a, yaw_rate_rad_, dt));
      } else {
        publish(mapper_->step(a, dt));
      }
    }
    if (mode_ == Mode::Velocity) {
      if (brake_ || !fresh || !valid) {
        client_->sendVelocityFRDYawRate(0, 0, 0, 0);
        brake_ = brake_ && !(fresh && centered);
      } else {
        applyTwist();
      }
    }
    std_msgs::msg::String feedback;
    feedback.data = mode_ == Mode::So3 ? "so3" :
      (mode_ == Mode::Attitude ? "attitude" : "velocity");
    if (!mode_reason_.empty() || brake_) {feedback.data += ":" + mode_reason_;}
    if (brake_) {feedback.data += " 请回中恢复速度控制";}
    mode_pub_->publish(feedback);
  }

  /// 归一化遥控量 → 机体系 FRD 速度 + 偏航角速率 (全部回中 = 原地悬停)。
  /// CBF 防碰撞偏转已下沉执行层装饰器 (sendVelocityFRD* 内统一处理,
  /// 见 cbf_offboard_client.hpp), 本函数只做摇杆换算与回中语义。
  void applyTwist()
  {
    // 死区: 摇杆回中附近的抖动不产生指令
    auto dz = [](double v) {return std::abs(v) < kDeadzone ? 0.0 : v;};
    const double fwd = dz(twist_.linear.x) * motion_.horizontal;
    const double right = dz(twist_.linear.y) * motion_.horizontal;
    const double down = -dz(twist_.linear.z) * motion_.vertical;      // linear.z 升为正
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

    client_->sendVelocityFRDYawRate(fwd, right, down, yaw_rate);
  }

  State state_ = State::IDLE;
  bool start_pending_ = false;   // start 早到: 等飞控状态就绪后自动接管
  rclcpp::Time pending_deadline_{0, 0, RCL_ROS_TIME};
  std::unique_ptr<CbfOffboardClient> client_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr cmd_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr v_limit_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  bool cbf_enable_ = false;
  double cbf_k_ = 2.0;
  double cbf_T_ = 0.9;
  rclcpp::TimerBase::SharedPtr timer_;
  std::string link_;
  std::string status_;
  geometry_msgs::msg::Twist twist_;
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
