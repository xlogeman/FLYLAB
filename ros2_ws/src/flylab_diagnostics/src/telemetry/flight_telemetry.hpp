#pragma once
#include "../logging/session.hpp"
#include "tracking.hpp"
#include "../metrics.hpp"
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <mavros_msgs/msg/state.hpp>
#include <mavros_msgs/msg/position_target.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
using Cloud = sensor_msgs::msg::PointCloud2;

// FlightTelemetry —— 各数据源订阅与 1Hz 汇总采样
//
// watch():   输入类话题 (odom/规划指令/点云): 记原始行 + TopicWindow 统计; 首帧/时间戳回退/
//            断流 1s/恢复各发一条事件, 断流恢复由 silent_ 集合跟踪
// observe(): 状态类话题 (mavros/px4_msgs): 全量落盘; STATUS 内容变化才发 PX4_STATE_CHANGE 事件;
//            VehicleStatus 跟 failsafe 跳变; px4_msgs 源时间戳单位是 us, 其余按 ROS stamp ns
// tracking:  odom 与最近一条规划指令对齐生成 tracking.csv 误差行 (见 tracking.hpp)
// sample():  1Hz 落 clocks.csv (三钟对齐采样) / system.csv (CPU/内存/队列) / timing.csv
class FlightTelemetry {
  rclcpp::Node &node_;
  FlightSession &session_;
  CsvWriter &writer_;
  Cmd command_;
  int64_t command_time_ = -1;
  double max_age_ms_ = 200;
  uint64_t command_seq_ = 0;
  std::map<std::string, std::string> previous_status_;
  int64_t odom_time_ = -1;
  double speed_ = 0;
  std::map<std::string, TopicWindow> windows_;
  int64_t window_start_ = 0;
  SystemSample baseline_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  std::string cloud_topics_, pos_cmd_topic_;
  bool failsafe_ = false;
  std::set<std::string> silent_;

  void setup_cloud_health() {
    std::istringstream input(node_.declare_parameter<std::string>("cloud_topics", defaults::cloud_topics));
    std::string name;
    while (std::getline(input, name, ',')) {
      const auto first = name.find_first_not_of(" \t");
      if (first == std::string::npos) continue;
      name = name.substr(first, name.find_last_not_of(" \t") - first + 1);
      if (name == "off") continue;
      auto topic = node_.get_node_topics_interface()->resolve_topic_name(name);
      if (windows_.count(topic)) continue;   // 去重, 允许配置里出现重叠话题
      watch<Cloud>(topic, CLOUD, [](auto &s, const Cloud &m) {
        s << ',' << uint64_t(m.width)*m.height << ',' << m.data.size();
      });
      if (!cloud_topics_.empty()) cloud_topics_ += ',';
      cloud_topics_ += topic;
    }
  }

  template<class T, class Format>
  void watch(const std::string &topic, Channel ch, Format format) {
    auto &window = windows_[topic];
    subs_.push_back(node_.create_subscription<T>(topic, rclcpp::SensorDataQoS().keep_last(20),
      [this, topic, ch, format, &window]
      (std::shared_ptr<const T> msg) {
        const auto last = window.last, prev = window.prev;
        const auto t = session_.elapsed();
        const auto ros = node_.now().nanoseconds();
        const auto &h = msg->header;
        const int64_t stamp = int64_t(h.stamp.sec)*1000000000 + h.stamp.nanosec;
        // 首帧发 FIRST, 之后时间戳回退发 STAMP_BACKWARD (重置/时钟同步异常的信号)
        if (last < 0 || stamp < prev)
          session_.emit(t, last < 0 ? "FIRST" : "STAMP_BACKWARD", topic, "input", last < 0 ? "info" : "warning");
        if (silent_.erase(topic)) session_.emit(t, "SENSOR_RECOVERED", topic, "sensor");
        std::ostringstream row;
        row << std::setprecision(17) << t << ',' << ros << ',' << stamp << ','
            << (last < 0 ? -1 : t-last) << ',' << topic << ',' << csv(h.frame_id);
        if constexpr (std::is_same_v<T, Odom>) odom_time_ = t;
        if constexpr (std::is_same_v<T, Cmd>) command_time_ = t;
        format(row, *msg);
        writer_.push(ch, row.str());
        window.add(t, ros, stamp);
      }));
  }

  template<class Msg, class Format>
  void observe(const std::string &topic, Channel channel, Format format) {
    subs_.push_back(node_.create_subscription<Msg>(topic, rclcpp::SensorDataQoS().keep_last(20),
      [this, topic, channel, format](std::shared_ptr<const Msg> msg) {
        const auto t = session_.elapsed();
        std::ostringstream row;
        row << std::setprecision(16) << t << ',' << node_.now().nanoseconds() << ',' << topic << ',';
        if constexpr (std::is_same_v<Msg, px4_msgs::msg::VehicleStatus> ||
                      std::is_same_v<Msg, px4_msgs::msg::VehicleLocalPosition> ||
                      std::is_same_v<Msg, px4_msgs::msg::VehicleAttitude> ||
                      std::is_same_v<Msg, px4_msgs::msg::TrajectorySetpoint>)
          row << msg->timestamp << ",us,";
        else row << rclcpp::Time(msg->header.stamp).nanoseconds() << ",ns,";
        std::ostringstream payload;
        payload << std::setprecision(16);
        format(payload, *msg);
        row << payload.str();
        if (channel == STATUS && previous_status_[topic] != payload.str()) {
          previous_status_[topic] = payload.str();
          session_.emit(t, "PX4_STATE_CHANGE", topic, "px4");
        }
        if constexpr (std::is_same_v<Msg, px4_msgs::msg::VehicleStatus>) {
          if (msg->failsafe != failsafe_) {
            failsafe_ = msg->failsafe;
            session_.emit(t, failsafe_ ? "FAILSAFE" : "FAILSAFE_CLEAR", topic, "px4", failsafe_ ? "warning" : "info");
          }
        }
        if (channel == SETPOINT) {
          // 附上最近一条规划指令的序号与龄期, 离线可对齐 setpoint 与规划输出
          if (command_time_ >= 0)
            row << ',' << command_seq_ << ',' << (t-command_time_)/1e6;
          else row << ",,";
        }
        writer_.push(channel, row.str());
      }));
  }

  void setup_flight_logs() {
    observe<mavros_msgs::msg::State>("/mavros/state", STATUS, [](auto &s, const auto &m) {
      s << m.connected << ',' << m.armed << ',' << csv(m.mode) << ',' << +m.system_status << ",,,";
    });
    using Status = px4_msgs::msg::VehicleStatus;
    observe<Status>("/fmu/out/vehicle_status", STATUS, [](auto &s, const auto &m) {
      s << ',' << (m.arming_state == Status::ARMING_STATE_ARMED) << ",,,"
        << +m.arming_state << ',' << +m.nav_state << ',' << m.failsafe;
    });
    observe<geometry_msgs::msg::PoseStamped>("/mavros/local_position/pose", ESTIMATE,
      [](auto &s, const auto &m) {
        s << "ENU"; xyz(s,m.pose.position); s << ",,,";
        xyz(s,m.pose.orientation); s << ',' << m.pose.orientation.w << ",,,,";
      });
    observe<geometry_msgs::msg::TwistStamped>("/mavros/local_position/velocity_local", ESTIMATE,
      [](auto &s, const auto &m) {
        s << "ENU,,,"; xyz(s,m.twist.linear); s << ",,,,,,,,";
      });
    observe<px4_msgs::msg::VehicleLocalPosition>("/fmu/out/vehicle_local_position", ESTIMATE,
      [](auto &s, const auto &m) {
        s << "NED," << m.x << ',' << m.y << ',' << m.z << ',' << m.vx << ',' << m.vy << ',' << m.vz
          << ",,,,," << m.xy_valid << ',' << m.z_valid << ',' << m.v_xy_valid << ',' << m.v_z_valid;
      });
    observe<px4_msgs::msg::VehicleAttitude>("/fmu/out/vehicle_attitude", ESTIMATE,
      [](auto &s, const auto &m) {
        s << "NED,,,,,,," << m.q[1] << ',' << m.q[2] << ',' << m.q[3] << ',' << m.q[0] << ",,,,";
      });
    for (auto topic : {"/mavros/setpoint_raw/local", "/mavros/setpoint_raw/target_local"})
      observe<mavros_msgs::msg::PositionTarget>(topic, SETPOINT, [](auto &s, const auto &m) {
        s << (m.coordinate_frame == 1 ? "ENU" : "RAW") << ',' << +m.coordinate_frame << ',' << m.type_mask;
        xyz(s,m.position); xyz(s,m.velocity); xyz(s,m.acceleration_or_force);
        s << ',' << m.yaw << ',' << m.yaw_rate;
      });
    observe<px4_msgs::msg::TrajectorySetpoint>("/fmu/in/trajectory_setpoint", SETPOINT,
      [](auto &s, const auto &m) {
        s << "NED,,";
        for (const auto &v : {m.position,m.velocity,m.acceleration})
          for (auto x : v) s << ',' << x;
        s << ',' << m.yaw << ',' << m.yawspeed;
      });
  }
  void setup_collision() {
    if (node_.declare_parameter<bool>("collision", defaults::collision)) {
      auto topic = node_.declare_parameter<std::string>("collision_topic", "/flylab/diagnostics/collision");
      subs_.push_back(node_.create_subscription<std_msgs::msg::String>(topic, 20,
        [this, topic](std_msgs::msg::String::ConstSharedPtr msg) {
          const auto t = session_.elapsed();
          const bool hit = msg->data.rfind("HIT,", 0) == 0;
          Json::Value data(Json::objectValue);
          if (hit) data["collision_csv"] = msg->data.substr(4);
          session_.emit(t, hit ? "COLLISION" : msg->data, topic, "airsim",
               hit || msg->data == "COLLISION_RPC_OFFLINE" ? "warning" : "info", data);
          if (!hit) return;
          std::ostringstream row;
          row << t << ',' << node_.now().nanoseconds() << ',';
          if (odom_time_ >= 0) row << speed_ << ',' << (t-odom_time_)/1e6;
          else row << ',';
          row << ',' << msg->data.substr(4);
          writer_.push(HIT, row.str());
        }));
      session_.emit(session_.elapsed(), "COLLISION_ENABLED", topic, "airsim");
    }
  }

public:
  FlightTelemetry(rclcpp::Node &node, FlightSession &session, CsvWriter &writer)
      : node_(node), session_(session), writer_(writer) {}

  void start(const std::string &odom_topic, const std::string &pos_cmd_topic) {
    pos_cmd_topic_ = pos_cmd_topic;
    max_age_ms_ = node_.declare_parameter<double>("cmd_stale_ms", defaults::cmd_stale_ms);
    setup_flight_logs();
    setup_collision();
    watch<Odom>(odom_topic, STATE, [this](auto &s, const Odom &m) {
      const auto &v = m.twist.twist.linear;
      // odom 到达即与最近指令对齐出跟踪误差行 (频率取两者较高者)
      if (command_time_ >= 0)
        writer_.push(TRACKING, tracking_row(m, command_, odom_time_, command_time_,
                                           command_seq_, max_age_ms_));
      speed_ = std::hypot(v.x, v.y, v.z);
      s << ',' << csv(m.child_frame_id);
      xyz(s, m.pose.pose.position);
      const auto &q = m.pose.pose.orientation;
      xyz(s, q);
      s << ',' << q.w;
      xyz(s, m.twist.twist.linear);
      xyz(s, m.twist.twist.angular);
    });
    watch<Cmd>(pos_cmd_topic_, COMMAND, [this](auto &s, const Cmd &m) {
      command_ = m;
      s << ',' << m.trajectory_id;
      xyz(s, m.position);
      xyz(s, m.velocity);
      xyz(s, m.acceleration);
      s << ',' << m.yaw << ',' << m.yaw_dot << ',' << ++command_seq_;
    });
    setup_cloud_health();
    session_.start_archive(max_age_ms_, cloud_topics_);
    baseline_ = SystemSample();
    window_start_ = session_.elapsed();
  }

  // 同一单线程执行器, 与订阅回调串行; 先采一次把尾部不足整窗的数据保留下来
  void sample() {
    const auto t = session_.elapsed();
    const auto dt = t - window_start_;
    if (dt <= 0) return;
    // clocks.csv: 同一时刻的三钟读数, 离线对齐 wall/ros/steady 时间轴
    writer_.push(CLOCK_SAMPLE, std::to_string(t) + "," + std::to_string(session_.wall_ns()) + "," +
         std::to_string(node_.now().nanoseconds()));
    SystemSample current;
    std::ostringstream row;
    row << t << ',' << dt << ',';
    current.append(row, baseline_, dt);
    writer_.append_stats(row);
    writer_.push(SYSTEM, row.str());
    for (auto &[topic, window] : windows_) {
      // 断流超 1s 发 SENSOR_TIMEOUT (只发一次); 指令话题除外——规划器不跑不算传感断流
      if (topic != pos_cmd_topic_ && window.last >= 0 && t-window.last >= 1000000000LL &&
          silent_.insert(topic).second)
        session_.emit(t, "SENSOR_TIMEOUT", topic, "sensor", "warning");
      writer_.push(TIMING, window.finish(t, dt, topic));
    }
    window_start_ = t;
    baseline_ = current;
  }
};
