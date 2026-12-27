#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <quadrotor_msgs/msg/position_command.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <array>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <sstream>
#include <thread>
#include <cmath>
#include <std_msgs/msg/string.hpp>
#include <map>
#include <numeric>
#include "metrics.hpp"
#include "storage_guard.hpp"
#include <json/json.h>
#include <std_srvs/srv/trigger.hpp>
#include <csignal>
#include <set>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>
#include <cerrno>
#include <mavros_msgs/msg/state.hpp>
#include <mavros_msgs/msg/position_target.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>

namespace fs = std::filesystem;
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Odom = nav_msgs::msg::Odometry;
using Cmd = quadrotor_msgs::msg::PositionCommand;
using Cloud = sensor_msgs::msg::PointCloud2;

std::string csv(const std::string &s) {
  std::string out = "\"";
  for (char c : s) {
    if (c == '"') out += '"';
    out += c;
  }
  return out + '"';
}

template<typename V>
void xyz(std::ostream &s, const V &v) {
  s << ',' << v.x << ',' << v.y << ',' << v.z;
}

class Recorder : public rclcpp::Node {
  enum Channel { STATE, COMMAND, CLOUD, EVENT, TIMING, SYSTEM, HIT,
                 STATUS, ESTIMATE, SETPOINT, TRACKING, STRUCTURED, CLOCK_SAMPLE, COUNT };
  Cmd command_;
  int64_t command_time_ = -1;
  double max_age_ms_ = 200;
  uint64_t command_seq_ = 0;
  std::map<std::string, std::string> previous_status_;
  int64_t odom_time_ = -1;
  double speed_ = 0;
  std::map<std::string, TopicWindow> windows_;
  rclcpp::TimerBase::SharedPtr timer_;
  int64_t window_start_ = 0;
  SystemSample baseline_;
  std::array<std::ofstream, COUNT> files_;
  std::array<uint64_t, COUNT> dropped_{}, written_{};
  const Clock::time_point start_ = Clock::now();
  std::mutex mutex_;
  std::condition_variable wake_;
  std::deque<std::pair<Channel, std::string>> queue_;
  bool stopping_ = false;
  std::thread writer_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  fs::path dir_;
  StorageGuard storage_;
  pid_t archive_pid_ = -1;
  std::string cloud_topics_;
  using Text = std_msgs::msg::String;
  using Trigger = std_srvs::srv::Trigger;
  rclcpp::Publisher<Text>::SharedPtr session_pub_, event_pub_;
  rclcpp::Service<Trigger>::SharedPtr trigger_;
  Json::Value session_;
  uint64_t event_id_ = 0;
  bool failsafe_ = false;
  std::set<std::string> silent_;

  static std::string encode(const Json::Value &value) {
    Json::StreamWriterBuilder writer;
    writer["indentation"] = "";
    return Json::writeString(writer, value);
  }

  static int64_t wall_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
  }

  void publish_session(const std::string &state) {
    session_["state"] = state;
    session_["elapsed_ns"] = Json::Int64(elapsed());
    Text msg;
    msg.data = encode(session_);
    session_pub_->publish(msg);
  }

  // All events are numbered by the single executor, including external requests.
  uint64_t emit(int64_t t, const std::string &type, const std::string &topic,
                const std::string &source, const std::string &severity = "info",
                Json::Value data = Json::Value(Json::objectValue)) {
    Json::Value e;
    e["version"] = 1;
    e["session_id"] = session_["session_id"];
    e["event_id"] = Json::UInt64(++event_id_);
    e["elapsed_ns"] = Json::Int64(t);
    e["ros_ns"] = Json::Int64(now().nanoseconds());
    e["source"] = source;
    e["type"] = type;
    e["topic"] = topic;
    e["severity"] = severity;
    e["data"] = std::move(data);
    Text msg;
    msg.data = encode(e);
    push(EVENT, std::to_string(t) + "," + csv(type) + "," + csv(topic));
    push(STRUCTURED, msg.data);
    if (rclcpp::ok()) event_pub_->publish(msg);
    return event_id_;
  }

  void setup_session() {
    const auto origin = std::chrono::duration_cast<std::chrono::nanoseconds>(
        start_.time_since_epoch()).count();
    const auto id = declare_parameter<std::string>("session_id",
      "s" + std::to_string(origin) + "_" + std::to_string(getpid()));
    if (id.empty() || id.front() != 's' || id.size() > 128 ||
        id.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_")
          != std::string::npos)
      throw std::invalid_argument("Invalid session_id");
    const auto prefix = "/flylab/diagnostics/" + id;
    session_["version"] = 1;
    session_["session_id"] = id;
    session_["directory"] = fs::absolute(dir_).string();
    const auto profile = std::getenv("FLYLAB_LOG_PROFILE");
    session_["profile"] = profile ? profile : "direct";
    session_["steady_origin_ns"] = Json::Int64(origin);
    session_["anchor_elapsed_ns"] = Json::Int64(elapsed());
    session_["anchor_wall_ns"] = Json::Int64(wall_ns());
    session_["anchor_ros_ns"] = Json::Int64(now().nanoseconds());
    session_["trigger_service"] = prefix + "/trigger";
    session_["event_input"] = prefix + "/input";
    session_["event_output"] = "/flylab/diagnostics/events";
    std::ofstream identity(dir_/"session_info.json");
    identity.exceptions(std::ios::badbit | std::ios::failbit);
    identity << encode(session_) << '\n';
    identity.close();
    session_pub_ = create_publisher<Text>("/flylab/diagnostics/session",
        rclcpp::QoS(1).reliable().transient_local());
    event_pub_ = create_publisher<Text>("/flylab/diagnostics/events", 100);
    trigger_ = create_service<Trigger>(prefix + "/trigger",
      [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
        auto id = emit(elapsed(), "MANUAL_TRIGGER", "manual", "operator");
        response->success = true;
        response->message = std::to_string(id);
      });
    subs_.push_back(create_subscription<Text>(prefix + "/input", 20,
      [this, id](Text::ConstSharedPtr msg) {
        if (msg->data.size() > 16384) return;
        Json::CharReaderBuilder options;
        options["failIfExtra"] = true;
        options["stackLimit"] = 32;
        Json::Value e;
        std::string errors;
        std::istringstream input(msg->data);
        try {
          if (!Json::parseFromStream(options, input, &e, &errors) || !e.isObject() ||
              e["session_id"] != id || !e["source"].isString() || !e["type"].isString()) return;
          const auto source = e["source"].asString(), type = e["type"].asString();
          const auto severity = e.get("severity","info").asString();
          auto data = e.get("data", Json::Value(Json::objectValue));
          if (source.empty() || source.size()>64 || type.size()>96 || type.size()<=5 ||
              type.rfind("ALGO_",0)!=0 || type.find_first_not_of("ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_") != std::string::npos ||
              !data.isObject() || (severity!="info" && severity!="warning" && severity!="error")) return;
          emit(elapsed(), type, "external", source, severity, data);
        } catch (const Json::Exception &) { return; }
      }));
    RCLCPP_INFO(get_logger(), "Manual event: ros2 service call %s/trigger std_srvs/srv/Trigger",
                prefix.c_str());
    publish_session("active");
    emit(0, "SESSION_START", "all", "recorder");
  }

  void setup_cloud_health() {
    std::istringstream input(declare_parameter<std::string>("cloud_topics", "off"));
    std::string name;
    while (std::getline(input, name, ',')) {
      const auto first = name.find_first_not_of(" \t");
      if (first == std::string::npos) continue;
      name = name.substr(first, name.find_last_not_of(" \t") - first + 1);
      if (name == "off") continue;
      auto topic = get_node_topics_interface()->resolve_topic_name(name);
      if (windows_.count(topic)) continue;
      watch<Cloud>(topic, CLOUD, [](auto &s, const Cloud &m) {
        s << ',' << uint64_t(m.width)*m.height << ',' << m.data.size();
      });
      if (!cloud_topics_.empty()) cloud_topics_ += ',';
      cloud_topics_ += topic;
    }
  }

  void start_archive() {
    if (!declare_parameter<bool>("archive", true)) return;
    std::error_code ec;
    auto script = fs::read_symlink("/proc/self/exe", ec).parent_path() / "session_archive.py";
    if (ec || !fs::exists(script, ec)) {
      RCLCPP_WARN(get_logger(), "Session archive helper unavailable");
      return;
    }
    std::vector<std::string> args = {
      "python3", script.string(), dir_.string(),
      declare_parameter<std::string>("project", "/root/flylab"),
      declare_parameter<std::string>("settings", "auto"),
      declare_parameter<std::string>("vehicle", "PX4"),
      std::to_string(max_age_ms_), get_parameter("collision").as_bool() ? "1" : "0",
      std::to_string(getpid()), cloud_topics_,
      declare_parameter<std::string>("algorithm_archive", "off")};
    std::vector<char*> argv;
    for (auto &arg : args) argv.push_back(arg.data());
    argv.push_back(nullptr);
    if (posix_spawnp(&archive_pid_, "python3", nullptr, nullptr, argv.data(), environ)) {
      archive_pid_ = -1;
      RCLCPP_WARN(get_logger(), "Could not start session archive");
    }
  }

  int64_t elapsed() const {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-start_).count();
  }

  void push(Channel ch, std::string row) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (queue_.size() >= 8192) {
      ++dropped_[ch];
      return;
    }
    queue_.emplace_back(ch, std::move(row));
    wake_.notify_one();
  }

  // Same single-threaded executor as subscriptions. Preserve the final partial window.
  void sample() {
    const auto t = elapsed();
    const auto dt = t - window_start_;
    if (dt <= 0) return;
    push(CLOCK_SAMPLE, std::to_string(t) + "," + std::to_string(wall_ns()) + "," +
         std::to_string(now().nanoseconds()));
    SystemSample current;
    std::ostringstream row;
    row << t << ',' << dt << ',';
    current.append(row, baseline_, dt);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      row << ',' << queue_.size() << ','
          << std::accumulate(dropped_.begin(), dropped_.end(), uint64_t{0});
    }
    push(SYSTEM, row.str());
    for (auto &[topic, window] : windows_) {
      if (topic != "/planning/pos_cmd" && window.last >= 0 && t-window.last >= 1000000000LL &&
          silent_.insert(topic).second)
        emit(t, "SENSOR_TIMEOUT", topic, "sensor", "warning");
      push(TIMING, window.finish(t, dt, topic));
    }
    window_start_ = t;
    baseline_ = current;
  }

  // Only the writer thread touches files after startup.
  void write_loop() {
    try {
      auto deadline = Clock::now() + 1s;
      for (;;) {
        decltype(queue_) batch;
        bool done;
        {
          std::unique_lock<std::mutex> lock(mutex_);
          wake_.wait_until(lock, deadline, [&]{ return stopping_ || !queue_.empty(); });
          batch.swap(queue_);
          done = stopping_;
        }
        for (auto &[ch, line] : batch) {
          files_[ch] << line << '\n';
          ++written_[ch];
        }
        if (done) break;
        if (Clock::now() >= deadline) {
          for (auto &f : files_) f.flush();
          deadline = Clock::now() + 1s;
        }
      }
      for (auto &f : files_) f.close();
      std::ofstream summary;
      summary.exceptions(std::ios::failbit | std::ios::badbit);
      summary.open(dir_ / "summary.csv");
      summary << "channel,written,queue_dropped\n";
      const char *names[] = {"vehicle_state", "commands", "sensors", "events", "timing", "system", "collisions",
                             "px4", "estimates", "setpoints", "tracking", "events_jsonl", "clocks"};
      static_assert(std::size(names) == COUNT);
      for (int i=0; i<COUNT; ++i)
        summary << names[i] << ',' << written_[i]
                << ',' << dropped_[i] << '\n';
      summary.close();
      fs::rename(dir_ / "INCOMPLETE", dir_ / "CLOSED");
    } catch (const std::exception &e) {
      std::cerr << "Recorder write failed: " << e.what() << std::endl;
      failed = true;
      if (rclcpp::ok()) rclcpp::shutdown();
    }
  }

  template<class T, class Format>
  void watch(const std::string &topic, Channel ch, Format format) {
    auto &window = windows_[topic];
    subs_.push_back(create_subscription<T>(topic, rclcpp::SensorDataQoS().keep_last(20),
      [this, topic, ch, format, &window]
      (std::shared_ptr<const T> msg) {
        const auto last = window.last, prev = window.prev;
        const auto t = elapsed();
        const auto ros = now().nanoseconds();
        const auto &h = msg->header;
        const int64_t stamp = int64_t(h.stamp.sec)*1000000000 + h.stamp.nanosec;
        if (last < 0 || stamp < prev)
          emit(t, last < 0 ? "FIRST" : "STAMP_BACKWARD", topic, "input", last < 0 ? "info" : "warning");
        if (silent_.erase(topic)) emit(t, "SENSOR_RECOVERED", topic, "sensor");
        std::ostringstream row;
        row << std::setprecision(17) << t << ',' << ros << ',' << stamp << ','
            << (last < 0 ? -1 : t-last) << ',' << topic << ',' << csv(h.frame_id);
        if constexpr (std::is_same_v<T, Odom>) odom_time_ = t;
        if constexpr (std::is_same_v<T, Cmd>) command_time_ = t;
        format(row, *msg);
        push(ch, row.str());
        window.add(t, ros, stamp);
      }));
  }

  void track(const Odom &m) {
    if (command_time_ < 0) return;
    const auto &p = m.pose.pose.position;
    const auto &v = m.twist.twist.linear;
    const auto &c = command_;
    const double age = (odom_time_ - command_time_) / 1e6;
    std::ostringstream row;
    row << std::setprecision(16) << odom_time_ << ',' << command_time_ << ','
        << command_seq_ << ',' << c.trajectory_id << ',' << age << ',' << (age > max_age_ms_);
    xyz(row, c.position); xyz(row, p);
    xyz(row, c.velocity); xyz(row, v);
    const double x = p.x-c.position.x, y = p.y-c.position.y, z = p.z-c.position.z;
    const double speed = std::hypot(c.velocity.x, c.velocity.y);
    row << ',' << std::hypot(x,y,z) << ',' << std::hypot(x,y) << ',' << z
        << ',' << std::hypot(v.x-c.velocity.x,v.y-c.velocity.y,v.z-c.velocity.z);
    if (speed > 1e-3)
      row << ',' << (x*c.velocity.x+y*c.velocity.y)/speed
          << ',' << (y*c.velocity.x-x*c.velocity.y)/speed;
    else row << ",,";
    const auto &q = m.pose.pose.orientation;
    row << ',';
    if (std::abs(q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z-1) < .01) {
      const auto yaw = std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));
      row << std::remainder(yaw-c.yaw, 2*M_PI);
    }
    push(TRACKING, row.str());
  }

  template<class Msg, class Format>
  void observe(const std::string &topic, Channel channel, Format format) {
    subs_.push_back(create_subscription<Msg>(topic, rclcpp::SensorDataQoS().keep_last(20),
      [this, topic, channel, format](std::shared_ptr<const Msg> msg) {
        const auto t = elapsed();
        std::ostringstream row;
        row << std::setprecision(16) << t << ',' << now().nanoseconds() << ',' << topic << ',';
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
          emit(t, "PX4_STATE_CHANGE", topic, "px4");
        }
        if constexpr (std::is_same_v<Msg, px4_msgs::msg::VehicleStatus>) {
          if (msg->failsafe != failsafe_) {
            failsafe_ = msg->failsafe;
            emit(t, failsafe_ ? "FAILSAFE" : "FAILSAFE_CLEAR", topic, "px4", failsafe_ ? "warning" : "info");
          }
        }
        if (channel == SETPOINT) {
          if (command_time_ >= 0)
            row << ',' << command_seq_ << ',' << (t-command_time_)/1e6;
          else row << ",,";
        }
        push(channel, row.str());
      }));
  }

  void setup_flight_logs() {
    max_age_ms_ = declare_parameter<double>("cmd_stale_ms", 200.0);
    const char *prefix = "elapsed_ns,receive_ros_ns,topic,source_stamp,stamp_unit,";
    files_[STATUS].open(dir_ / "data/px4.csv");
    files_[STATUS] << prefix << "connected,armed,mode,system_status,arming_state,nav_state,failsafe\n";
    files_[ESTIMATE].open(dir_ / "data/estimates.csv");
    files_[ESTIMATE] << prefix << "frame,x,y,z,vx,vy,vz,qx,qy,qz,qw,xy_valid,z_valid,v_xy_valid,v_z_valid\n";
    files_[SETPOINT].open(dir_ / "data/setpoints.csv");
    files_[SETPOINT] << prefix << "frame,coordinate_frame,type_mask,x,y,z,vx,vy,vz,ax,ay,az,yaw,yaw_rate,last_cmd_seq,cmd_age_ms\n";
    files_[TRACKING].open(dir_ / "data/tracking.csv");
    files_[TRACKING] << "elapsed_ns,cmd_elapsed_ns,cmd_seq,trajectory_id,cmd_age_ms,stale,"
      "cmd_x,cmd_y,cmd_z,x,y,z,cmd_vx,cmd_vy,cmd_vz,vx,vy,vz,position_error_m,"
      "horizontal_error_m,vertical_error_m,velocity_error_mps,along_m,lateral_m,yaw_error_rad\n";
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

public:
  bool storage_stop = false;
  std::atomic_bool failed{false};
  Recorder() : Node("flight_recorder") {
    auto root = declare_parameter<std::string>("root", "/root/flylab/flight_logs");
    storage_.start(root, declare_parameter<int>("max_logs_mb", 20480),
      declare_parameter<int>("min_free_mb", 5120), declare_parameter<int>("host_free_mb", 30720),
      declare_parameter<std::string>("host_mount", "/mnt/d"),
      declare_parameter<int>("keep_days", 1), declare_parameter<int>("raw_keep_days", 1));
    auto wall = std::time(nullptr);
    std::ostringstream path;
    path << std::put_time(std::localtime(&wall), "%Y-%m-%d/%H%M%S");
    fs::path base = fs::path(root) / path.str();
    fs::create_directories(base.parent_path());
    dir_ = base;
    for (int n=1; !fs::create_directory(dir_); ++n)
      dir_ = base.string() + "_" + std::to_string(n);
    std::ofstream marker(dir_ / "INCOMPLETE");
    if (!marker) throw std::runtime_error("Cannot create session marker");
    marker.close();
    std::ofstream(dir_ / ".flylab-managed") << "v1\n";
    fs::create_directory(dir_ / "data");
    for (auto &f : files_) f.exceptions(std::ios::failbit | std::ios::badbit);
    setup_flight_logs();
    files_[STATE].open(dir_ / "data/vehicle_state.csv");
    files_[COMMAND].open(dir_ / "data/commands.csv");
    files_[CLOUD].open(dir_ / "data/sensors.csv");
    files_[EVENT].open(dir_ / "events.csv");
    files_[EVENT] << "elapsed_ns,event,topic\n";
    files_[STRUCTURED].open(dir_ / "events.jsonl");
    files_[CLOCK_SAMPLE].open(dir_ / "data/clocks.csv");
    files_[CLOCK_SAMPLE] << "elapsed_ns,wall_ns,ros_ns\n";
    setup_session();
    files_[HIT].open(dir_ / "data/collisions.csv");
    files_[HIT] << "elapsed_ns,receive_ros_ns,latest_speed_mps,odom_receive_age_ms,"
                   "sim_ns,vehicle,object_name,object_id,impact_n,impact_e,impact_d,"
                   "position_n,position_e,position_d,normal_n,normal_e,normal_d,depth_m,rpc_ms\n";
    if (declare_parameter<bool>("collision", false)) {
      auto topic = declare_parameter<std::string>("collision_topic", "/flylab/diagnostics/collision");
      subs_.push_back(create_subscription<std_msgs::msg::String>(topic, 20,
        [this, topic](std_msgs::msg::String::ConstSharedPtr msg) {
          const auto t = elapsed();
          const bool hit = msg->data.rfind("HIT,", 0) == 0;
          Json::Value data(Json::objectValue);
          if (hit) data["collision_csv"] = msg->data.substr(4);
          emit(t, hit ? "COLLISION" : msg->data, topic, "airsim",
               hit || msg->data == "COLLISION_RPC_OFFLINE" ? "warning" : "info", data);
          if (!hit) return;
          std::ostringstream row;
          row << t << ',' << now().nanoseconds() << ',';
          if (odom_time_ >= 0) row << speed_ << ',' << (t-odom_time_)/1e6;
          else row << ',';
          row << ',' << msg->data.substr(4);
          push(HIT, row.str());
        }));
      emit(elapsed(), "COLLISION_ENABLED", topic, "airsim");
    }
    files_[TIMING].open(dir_ / "data/timing.csv");
    files_[SYSTEM].open(dir_ / "data/system.csv");
    files_[TIMING] << "elapsed_ns,topic,window_ns,count,hz,silence_ms,max_interval_ms,backwards,missing_stamp,offset_p50_ms,offset_p95_ms,offset_p99_ms\n";
    files_[SYSTEM] << "elapsed_ns,window_ns,cpu_pct,recorder_cpu_pct,mem_available_kib,recorder_rss_kib,queue_size,queue_dropped_total\n";
    const char *prefix = "elapsed_ns,receive_ros_ns,source_ns,interval_ns,topic,frame_id,";
    files_[STATE] << prefix << "child_frame,x,y,z,qx,qy,qz,qw,vx,vy,vz,wx,wy,wz\n";
    files_[COMMAND] << prefix << "trajectory_id,x,y,z,vx,vy,vz,ax,ay,az,yaw,yaw_dot,cmd_seq\n";
    files_[CLOUD] << prefix << "points,bytes\n";

    watch<Odom>("/airsim/odom", STATE, [this](auto &s, const Odom &m) {
      const auto &v = m.twist.twist.linear;
      track(m);
      speed_ = std::hypot(v.x, v.y, v.z);
      s << ',' << csv(m.child_frame_id);
      xyz(s, m.pose.pose.position);
      const auto &q = m.pose.pose.orientation;
      xyz(s, q);
      s << ',' << q.w;
      xyz(s, m.twist.twist.linear);
      xyz(s, m.twist.twist.angular);
    });
    watch<Cmd>("/planning/pos_cmd", COMMAND, [this](auto &s, const Cmd &m) {
      command_ = m;
      s << ',' << m.trajectory_id;
      xyz(s, m.position);
      xyz(s, m.velocity);
      xyz(s, m.acceleration);
      s << ',' << m.yaw << ',' << m.yaw_dot << ',' << ++command_seq_;
    });
    setup_cloud_health();
    RCLCPP_INFO(get_logger(), "Recording to %s", dir_.c_str());
    start_archive();
    baseline_ = SystemSample();
    window_start_ = elapsed();
    timer_ = create_wall_timer(1s, [this]{
      if (!storage_.check()) {
        RCLCPP_ERROR(get_logger(), "Storage guard stopped recording");
        storage_stop = true;
        return;
      }
      sample();
    });
    writer_ = std::thread(&Recorder::write_loop, this);
  }

  ~Recorder() override { stop(); }
  void stop() {
    if (!writer_.joinable()) return;
    sample();
    emit(elapsed(), "SESSION_STOP", "all", "recorder");
    if (rclcpp::ok()) publish_session("stopping");
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopping_ = true;
    }
    wake_.notify_one();
    writer_.join();
    if (rclcpp::ok()) publish_session(failed ? "failed" : "closed");
    if (archive_pid_ > 0) {
      int status = 0;
      std::ofstream(dir_ / "STOP") << "stop\n";
      for (int i=0; ; ++i) {
        auto result = waitpid(archive_pid_, &status, WNOHANG);
        if (result > 0 || (result < 0 && errno != EINTR)) break;
        if (i >= 120) {
          kill(archive_pid_, SIGKILL);
          waitpid(archive_pid_, &status, 0);
          break;
        }
        std::this_thread::sleep_for(25ms);
      }
      if (status != 0)
        std::cerr << "Session archive did not finish, check session.json\n";
    }
  }
};

static volatile std::sig_atomic_t exit_requested = 0;
static void request_stop(int) { exit_requested = 1; }

int main(int argc, char **argv) {
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, request_stop);
  std::signal(SIGTERM, request_stop);
  std::shared_ptr<Recorder> node;
  try { node = std::make_shared<Recorder>(); }
  catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  while (rclcpp::ok() && !exit_requested && !node->storage_stop) executor.spin_once(50ms);
  node->stop();
  if (rclcpp::ok()) rclcpp::shutdown();
  return node->failed || node->storage_stop ? 1 : 0;
}
