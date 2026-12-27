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
  enum Channel { STATE, COMMAND, CLOUD, EVENT, TIMING, SYSTEM, HIT, COUNT };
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
    for (auto &[topic, window] : windows_)
      push(TIMING, window.finish(t, dt, topic));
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
      files_[EVENT] << elapsed() << ",SESSION_STOP,all\n";
      for (auto &f : files_) f.close();
      std::ofstream summary;
      summary.exceptions(std::ios::failbit | std::ios::badbit);
      summary.open(dir_ / "summary.csv");
      summary << "channel,written,queue_dropped\n";
      const char *names[] = {"vehicle_state", "commands", "sensors", "events", "timing", "system", "collisions"};
      for (int i=0; i<COUNT; ++i)
        summary << names[i] << ',' << written_[i] + (i == EVENT ? 2 : 0)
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
          push(EVENT, std::to_string(t) + (last < 0 ? ",FIRST," : ",STAMP_BACKWARD,") + topic);
        std::ostringstream row;
        row << std::setprecision(17) << t << ',' << ros << ',' << stamp << ','
            << (last < 0 ? -1 : t-last) << ',' << topic << ',' << csv(h.frame_id);
        format(row, *msg);
        push(ch, row.str());
        window.add(t, ros, stamp);
      }));
  }

public:
  std::atomic_bool failed{false};
  Recorder() : Node("flight_recorder") {
    auto root = declare_parameter<std::string>("root", "/root/flylab/flight_logs");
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
    fs::create_directory(dir_ / "data");
    for (auto &f : files_) f.exceptions(std::ios::failbit | std::ios::badbit);
    files_[STATE].open(dir_ / "data/vehicle_state.csv");
    files_[COMMAND].open(dir_ / "data/commands.csv");
    files_[CLOUD].open(dir_ / "data/sensors.csv");
    files_[EVENT].open(dir_ / "events.csv");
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
          push(EVENT, std::to_string(t) + "," + (hit ? "COLLISION" : csv(msg->data)) + "," + topic);
          if (!hit) return;
          std::ostringstream row;
          row << t << ',' << now().nanoseconds() << ',';
          if (odom_time_ >= 0) row << speed_ << ',' << (t-odom_time_)/1e6;
          else row << ',';
          row << ',' << msg->data.substr(4);
          push(HIT, row.str());
        }));
      push(EVENT, "0,COLLISION_ENABLED," + topic);
    }
    files_[TIMING].open(dir_ / "data/timing.csv");
    files_[SYSTEM].open(dir_ / "data/system.csv");
    files_[TIMING] << "elapsed_ns,topic,window_ns,count,hz,silence_ms,max_interval_ms,backwards,missing_stamp,offset_p50_ms,offset_p95_ms,offset_p99_ms\n";
    files_[SYSTEM] << "elapsed_ns,window_ns,cpu_pct,recorder_cpu_pct,mem_available_kib,recorder_rss_kib,queue_size,queue_dropped_total\n";
    const char *prefix = "elapsed_ns,receive_ros_ns,source_ns,interval_ns,topic,frame_id,";
    files_[STATE] << prefix << "child_frame,x,y,z,qx,qy,qz,qw,vx,vy,vz,wx,wy,wz\n";
    files_[COMMAND] << prefix << "trajectory_id,x,y,z,vx,vy,vz,ax,ay,az,yaw,yaw_dot\n";
    files_[CLOUD] << prefix << "points,bytes\n";
    files_[EVENT] << "elapsed_ns,event,topic\n0,SESSION_START,all\n";

    watch<Odom>("/airsim/odom", STATE, [this](auto &s, const Odom &m) {
      const auto &v = m.twist.twist.linear;
      odom_time_ = elapsed();
      speed_ = std::hypot(v.x, v.y, v.z);
      s << ',' << csv(m.child_frame_id);
      xyz(s, m.pose.pose.position);
      const auto &q = m.pose.pose.orientation;
      xyz(s, q);
      s << ',' << q.w;
      xyz(s, m.twist.twist.linear);
      xyz(s, m.twist.twist.angular);
    });
    watch<Cmd>("/planning/pos_cmd", COMMAND, [](auto &s, const Cmd &m) {
      s << ',' << m.trajectory_id;
      xyz(s, m.position);
      xyz(s, m.velocity);
      xyz(s, m.acceleration);
      s << ',' << m.yaw << ',' << m.yaw_dot;
    });
    for (auto topic : {"/airsim/lidar/points_raw", "/cloud_registered"})
      watch<Cloud>(topic, CLOUD, [](auto &s, const Cloud &m) {
        s << ',' << uint64_t(m.width)*m.height << ',' << m.data.size();
      });
    RCLCPP_INFO(get_logger(), "Recording to %s", dir_.c_str());
    baseline_ = SystemSample();
    window_start_ = elapsed();
    timer_ = create_wall_timer(1s, [this]{ sample(); });
    writer_ = std::thread(&Recorder::write_loop, this);
  }

  ~Recorder() override { stop(); }
  void stop() {
    if (!writer_.joinable()) return;
    sample();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopping_ = true;
    }
    wake_.notify_one();
    writer_.join();
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Recorder>();
  rclcpp::spin(node);
  node->stop();
  if (rclcpp::ok()) rclcpp::shutdown();
  return node->failed ? 1 : 0;
}
