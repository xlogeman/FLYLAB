// Copyright 2026 flylab
/// 目标追踪反控接管层 —— 类声明与参数成员。
/// 方法实现见 src/track/track_takeover.cpp (控制原语在
/// track/guidance_math.hpp, 制导律装配留在本类成员函数)。
#ifndef FLYLAB_CONTROL__TRACK__TRACK_TAKEOVER_HPP_
#define FLYLAB_CONTROL__TRACK__TRACK_TAKEOVER_HPP_

#include <chrono>
#include <limits>
#include <memory>
#include <mutex>
#include <string>

#include <geometry_msgs/msg/quaternion.hpp>
#include <rclcpp/rclcpp.hpp>
#include <flylab_control/common/gcs_topics.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>

#include <flylab_control/common/gimbal_follow.hpp>
#include <flylab_control/safety/cbf_offboard_client.hpp>
#include <flylab_control/offboard/px4_offboard_client.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>

namespace flylab_control
{

/// 目标追踪反控接管层 (yolo_track / ortrack 共用): 接管 offboard 拿到飞机
/// 控制权, 按模式二选一:
///   云台追踪 (Gimbal): 原地悬停 + 机头跟随 (视线方位收敛), 云台伺服
///     (GimbalServo) 继续由帧上下文驱动让追踪目标保持在画面中央, 即
///     "悬停跟拍"形态; 地面站设置了俯视角度 (/flylab/track_pitch) 时再
///     叠加高度环: 以"视轴俯角 (gimbal_state) + 目标像素偏角"为测量,
///     P 律控制飞机升降收敛到设定俯视角
///   曲线打击 (Dive): 纯角度制导两相制导 —— 沿"视轴俯角 + 目标像素偏角"
///     合成的目标方向定速撞击 (见 dive_velocity), 机头跟随收口方位;
///   直线打击 (Straight): 全程沿视线飞, 不分相 —— 合速度 = min(V, D/sinθ)
///     使垂直分量恒 ≤ 垂直域 D, 航迹始终贴合视线方向 (θ 在锁定时冻结,
///     近似直线收口; 陡角自动降速是直线打击的固有代价 —— 曲线打击用
///     拉角段绕弯换末段全速); 目标方向缺失超过 dive_lost_timeout_sec
///     均交还
///   机体跟随 (Bodyfollow): 保持设定水平距离跟随目标水平移动, 高度环
///     维持俯视角度 (见 bodyfollow_velocity);
///   机体跟随-直线 (BodyfollowSlant): 以"跟随距离"为斜距半径 d、
///     "俯视角度"为观察角度的双环解耦跟随 —— 高度环维持俯视角, 水平环
///     保持 L = d·cos(p), 调整观察角度时飞机沿半径球面滑动到新观察点
///     (俯角未设 = 保持当前角度只锁半径), 摆脱贴视线尾随形态
///
/// 与 marker_landing_node 同一套组件与流程 (px4_offboard_client, offboard
/// 单写者原则 —— 接管期间偏航指令由本节点注入, 地面站遥控必须退出):
///   激活: takeoverReset → 定时 tick 跑接管状态机 (心跳预热 → 周期请求 →
///         确认), ENGAGED 后持续 sendVelocityFRDYawRate 维持 offboard
///         心跳 (云台追踪: 速度=悬停/高度环升降; 俯冲打击: 速度=沿目标
///         方向定速; 机体跟随: 保持设定水平距离收放; yaw 均为机头跟随);
///         已激活时 activate 即模式切换
///   交还: requestLoiter 切回 AUTO.LOITER; 上锁 / OFFBOARD 被外部切换 /
///         图像断流 / 接管超时 自动交还并回 idle
/// 机头跟随: 经 GimbalFollow 组件 (common/gimbal_follow.hpp, 通道
/// 约定同 marker_landing) 请求相机侧反卷 + 订阅误差, 按误差 P 律注入偏航
/// 角速率; 可经 /flylab/track_follow
/// (latched Bool, 地面站云台面板"跟随"按钮) 开关 —— 关闭时机头保持
/// 航向仅注入零偏航, 云台伺服 (相机侧反卷) 不受影响, 目标仍保持画面
/// 中央, 云台偏航被 ±45° 限位收口。
/// 状态回传 /flylab/track_status (engaged/idle/failed), 地面站据此联动按钮。
/// 控制原语 (抑摆 P 律/一阶低通/限加速度/机体俯仰补偿) 抽在
/// track/guidance_math.hpp, 机头跟随/高度环/跟随距离环三环共用;
/// 按模式拆类的方案不可行 —— dive 与 bodyfollow 共用滤波/限加速度/
/// 丢失计时状态 (activate 切模式统一复位), 制导律装配留在本类。
///
/// 线程约定: activate/deactivate 在指令回调 (默认组), tick 在定时器
/// (默认组) —— 同组串行, 状态无需加锁 (mutex_ 只隔帧上下文并发)。
class TrackTakeover
{
public:
  /// 反控模式 (vision_cmd track_takeover_start [mode], 字符串与
  /// 地面站 config TRACK_TAKEOVER_* 一致)
  enum class Mode
  {
    Gimbal,          // 云台追踪: 悬停跟拍 (悬停/高度环 + 机头跟随, 无后缀指令)
    DiveCurve,       // 曲线打击: 两相制导沿视线撞击 (拉角段收敛到撞击带)
    DiveStraight,    // 直线打击: 全程沿视线飞 (合速度 min(V, D/sinθ), 不分相)
    BodyfollowHoriz, // 机体跟随 (水平): 保持设定水平距离跟随目标移动
    BodyfollowSlant  // 机体跟随 (直线): 斜距半径 + 俯角观察角球面跟随
  };
  static const char * mode_name(Mode m)
  {
    return m == Mode::DiveCurve ? "曲线打击" :
      m == Mode::DiveStraight ? "直线打击" :
      m == Mode::BodyfollowSlant ? "直线跟随" :
      m == Mode::BodyfollowHoriz ? "水平跟随" : "云台追踪";
  }

  /// 构造: 装配参数 + PX4 执行层 (CbfOffboardClient 装饰器) + 地面站
  /// 通道 (状态回传/机头跟随/俯视角度/跟随距离/云台姿态) + 控制主循环
  explicit TrackTakeover(rclcpp::Node & node);

  /// 激活反控 (vision_cmd track_takeover_start [mode]): 幂等; 未激活时
  /// 完整接管, 已激活时仅切换模式 (云台追踪↔俯冲打击↔机体跟随, 接管
  /// 状态不断)
  void activate(Mode mode);

  /// 交还反控 (vision_cmd track_takeover_stop / 异常自愈): 幂等
  void deactivate(const char * reason);

  /// 帧上下文每帧调用 (process 开头): 喂图像断流看门狗
  void notify_frame()
  {
    frame_t_ = std::chrono::steady_clock::now();
  }

  /// 帧上下文每帧调用 (process 里伺服 update 之后): 喂目标像素俯仰/方位
  /// 偏角 (GimbalServo::angle_y_deg/angle_x_deg) 与目标在跟与否 —— 俯冲
  /// 制导测量 = 视轴角 (gimbal_state) + 对应像素偏角, 无目标置 NaN (停控)
  void notify_target(double angle_y_deg, double angle_x_deg, bool has_target);

  /// 当前目标俯角测量 (度, 下正): 视轴俯角 + 像素偏角; 缺失/过期 = NaN
  /// (面板显示用, 帧上下文调用)
  double measure_down_deg() const;

  /// 当前目标距离测量 (米): 斜距 = h / sinθ, 水平距离 = h / tanθ;
  /// θ = 视轴俯角 + 目标像素偏角 (下正), h = localPosition NED z 取负
  /// (假定 EKF 原点在地面)。返回斜距; horiz_out 非 null 时回写水平距离
  /// (始终回写, 失败时 NaN)。测量缺失 (云台姿态过期/目标丢失/位置无效/
  /// 在地面以下) 或 θ < 3° (视线近水平, 反演发散, 数值不可信) 返回 NaN
  /// —— 面板显示用, 帧上下文调用 (与 measure_down_deg 同约定)
  double measure_distance(double * horiz_out = nullptr) const;

  /// 当前目标经纬度 (度, WGS84): 飞机 GNSS 基准 (/airsim/gps 缓存) +
  /// 视线水平偏移的局部平面近似 —— los 方位 = 飞控航向 (controlHeadingNED)
  /// + 机体系视线方位 (measure_locked 的 az_out, 右正), ΔN = L·cos(los),
  /// ΔE = L·sin(los), L = h/tanθ 与 measure_distance 同式; GNSS 基准与
  /// ΔNED 增量同以飞机自身为参考, 坐标系原点自动抵消, 无需 EKF origin。
  /// 失效条件 = measure_distance 同款 + GNSS 缺失/过期 (>1s): 输出置
  /// NaN 返回 false (面板显示用, 帧上下文调用)
  bool measure_target_geo(double * lat_out, double * lon_out) const;

private:
  /// 视线/距离状态复位 (调用方持锁; 俯冲打击与机体跟随共用): 丢失超时
  /// 窗口从复位时刻重新起算; 滤波/迟滞/限斜率状态一并复位 (重新激活时
  /// 飞机近悬停, 水平指令从 0 起坡是安全方向)
  void reset_los_locked();

  /// 控制主循环 (定时器): 断流/上锁/外部切换自愈交还 + 接管状态机 +
  /// 按模式分派速度指令
  void tick();

  /// 俯冲打击速度指令 (纯角度制导): 定速沿"视轴俯角 + 目标像素偏角"
  /// 合成的目标方向撞过去; 两相制导 + 拉角段稳定四闸, 详见实现注释。
  /// 返回 false = 目标方向缺失超时, 由调用方交还 (不盲飞)
  bool dive_velocity();

  /// 机体跟随速度指令 (水平跟随 slant=false / 直线跟随 slant=true):
  /// 距离误差 P 律 + 制动距离限幅 + 方位快闭环, 垂直统一走高度环,
  /// 详见实现注释。返回 false = 持续丢失超长窗, 由调用方交还
  bool bodyfollow_velocity(bool slant);

  /// 机头跟随偏航角速率 (rad/s, NED 正=右转): 误差 × KP, 与转向同号;
  /// 开关关闭 / NaN (未跟随/过期) / 死区内为 0
  double follow_yaw_rate();

  /// 高度环升降速度 (m/s, FRD 下正): 俯角误差 (设定 − 当前) × KP,
  /// 抑摆手法同 follow_yaw_rate; 测量缺失停控 (vz=0 悬停, 不盲飞)
  double alt_vz();

  /// 目标方向测量合成 (须已持锁): 俯角 = 视轴俯角 + 像素俯仰偏角 (下+),
  /// 方位 = 视轴方位 + 像素方位偏角 (右+); 云台姿态过期 (>0.5s 未更新) /
  /// 目标像素偏角缺失 (丢失) 返回 false。az_out 可为 nullptr (高度环只用俯角)
  bool measure_locked(double * out, double * az_out = nullptr) const;

  void publish_status(const char * status);

  rclcpp::Node & node_;
  std::unique_ptr<Px4OffboardClientBase> px4_;
  std::unique_ptr<GimbalFollow> follow_;      // 机头跟随通道 (复用组件)
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr follow_switch_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr pitch_target_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr dist_target_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Quaternion>::SharedPtr gimbal_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  mutable std::mutex mutex_;   // 高度环测量/目标 (帧上下文与 ROS 回调并发)

  bool active_ = false;
  bool ever_engaged_ = false;        // 曾确认进入 offboard (外部切换判定)
  Mode mode_ = Mode::Gimbal;         // 反控模式 (activate 切换)
  bool nose_follow_ = true;          // 机头跟随开关 (/flylab/track_follow)
  std::chrono::steady_clock::time_point frame_t_;
  // ---------- 飞机 GNSS 基准 (mutex_; gps 回调 vs 帧上下文并发) ----------
  // 目标经纬度反演基准点 (/airsim/gps 缓存): 过期/无效时 geo 测量失效
  double gps_lat_ = std::numeric_limits<double>::quiet_NaN();
  double gps_lon_ = std::numeric_limits<double>::quiet_NaN();
  std::chrono::steady_clock::time_point gps_t_;
  // ---------- 高度环测量/目标 (受 mutex_ 保护) ----------
  // 俯视角度目标 (度, 下正); NaN = 未设置 (不启用)
  double pitch_target_ = std::numeric_limits<double>::quiet_NaN();
  double boresight_down_deg_ = 0.0;  // 视轴俯角测量 (度, 下正, gimbal_state)
  double boresight_az_deg_ = 0.0;    // 视轴方位测量 (度, 右正, gimbal_state)
  double angle_y_ = std::numeric_limits<double>::quiet_NaN();
  // 目标像素俯仰偏角 (度, 下正, 帧上下文喂入; 丢失 = NaN)
  double angle_x_ = std::numeric_limits<double>::quiet_NaN();
  // 目标像素方位偏角 (度, 右正, 帧上下文喂入; 丢失 = NaN)
  std::chrono::steady_clock::time_point gimbal_t_;  // 最近云台姿态时刻
  double warmup_sec_ = 1.0;
  double retry_sec_ = 10.0;
  double follow_kp_ = 1.2;
  double follow_rate_max_ = 45.0;
  double follow_deadband_deg_ = 2.0;   // 对准死区 (度, 回差 1.5×)
  double follow_slow_deg_ = 30.0;      // 中心减速段宽度 (度)
  bool in_deadband_ = false;           // 死区状态 (回差迟滞)
  double frame_timeout_sec_ = 2.0;
  // ---------- 高度环 (俯视角度) ----------
  double alt_kp_ = 0.08;               // P 增益 (m/s 每 度)
  double alt_rate_max_ = 2.0;          // 升降速度限幅 (m/s)
  double alt_deadband_deg_ = 2.0;      // 俯角对准死区 (度, 回差 1.5×)
  double alt_slow_deg_ = 5.0;          // 中心减速段宽度 (度)
  bool alt_in_deadband_ = false;       // 死区状态 (回差迟滞)
  // ---------- 俯冲打击 (纯角度制导) ----------
  double dive_speed_ms_ = 12.0;        // 撞击速度 (m/s, 沿目标方向定速)
  double dive_down_max_ms_ = 2.5;      // 垂直分量限速 (m/s, 须 ≤ MPC_Z_VEL_
                                       // MAX_DN; 撞击带 φ_max = asin(D/V))
  double dive_plunge_gain_ = 0.7;      // 拉角段水平收敛比 (<1 = 视线角张开)
  bool dive_in_plunge_ = false;        // 当前在拉角段 (迟滞 + 日志切换用)
  double dive_lost_timeout_sec_ = 1.0; // 目标方向缺失容忍 (超时交还)
  double dive_theta_min_deg_ = 3.0;    // 视线俯角下限钳制 (度)
  double dive_theta_filter_tc_ = 0.4;  // 视线角低通时间常数 (s, 0=关)
  double dive_band_hysteresis_deg_ = 3.0;  // 撞击带段切换迟滞角 (度)
  double dive_vh_accel_ms2_ = 3.0;     // 水平指令限加速度 (m/s²)
  double dt_ = 0.05;                   // tick 周期 (s, 构造时按 takeover_hz 定)
  double dive_theta_raw_deg_ =
    std::numeric_limits<double>::quiet_NaN();  // 最近有效原始测量 (度, 下正)
  double dive_az_raw_deg_ =
    std::numeric_limits<double>::quiet_NaN();  // 最近有效原始测量 (度, 右正)
  double dive_theta_f_rad_ =
    std::numeric_limits<double>::quiet_NaN();  // 滤波后视线俯角 (rad, 下正)
  double dive_az_f_rad_ =
    std::numeric_limits<double>::quiet_NaN();  // 滤波后视线方位 (rad, 右正)
  double dive_vh_cmd_ms_ = 0.0;        // 水平指令斜率状态 (m/s)
  std::chrono::steady_clock::time_point dive_los_t_;  // 最近有效方向时刻
  // ---------- 机体跟随 (水平: 距离环; 滤波/限加速度/丢失复用俯冲状态) ----------
  double bodyfollow_dist_m_ = 10.0;    // 保持水平距离 (m)
  double bodyfollow_kp_ = 0.5;         // 距离环 P 增益 (m/s 每 m)
  double bodyfollow_speed_max_ms_ = 4.0;   // 水平速度限幅 (m/s)
  double bodyfollow_deadband_m_ = 1.0;     // 距离死区 (m, 回差 1.5×)
  double bodyfollow_slow_m_ = 5.0;         // 中心减速段宽度 (m)
  double bodyfollow_lost_timeout_sec_ = 5.0;   // 持续丢失交还超时 (s)
  bool bodyfollow_in_deadband_ = false;    // 死区状态 (回差迟滞)
  double bodyfollow_dist_raw_m_ =
    std::numeric_limits<double>::quiet_NaN();  // 最近有效原始水平距 (m)
  double bodyfollow_dist_f_m_ =
    std::numeric_limits<double>::quiet_NaN();  // 滤波后水平距 (m)
};

}  // namespace flylab_control

#endif  // FLYLAB_CONTROL__TRACK__TRACK_TAKEOVER_HPP_
