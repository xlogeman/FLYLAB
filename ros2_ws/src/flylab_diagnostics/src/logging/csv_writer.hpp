#pragma once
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
#include <numeric>
#include <atomic>
#include <rclcpp/utilities.hpp>

namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;

// CsvWriter —— 多通道 CSV 异步写入器
//
// push() 仅入队 (容量 8192, 满则丢弃该通道并计数, 实时流不阻塞订阅回调),
// 唯一写线程 write_loop 批量落盘、每秒 flush 一次 (断电最多丢 1s);
// close() 排空后写 summary.csv (各通道写入/丢弃计数), 并把会话标记 INCOMPLETE→CLOSED
// ——CLOSED 是"本次记录完整结束"的唯一标志, 归档与保留策略都以此为准。
enum Channel { STATE, COMMAND, CLOUD, EVENT, TIMING, SYSTEM, HIT,
               STATUS, ESTIMATE, SETPOINT, TRACKING, STRUCTURED, CLOCK_SAMPLE, COUNT };
inline std::string csv(const std::string &s) {
  std::string out = "\"";
  for (char c : s) {
    if (c == '"') out += '"';
    out += c;
  }
  return out + '"';
}

class CsvWriter {
  std::array<std::ofstream, COUNT> files_;
  std::array<uint64_t, COUNT> dropped_{}, written_{};
  std::mutex mutex_;
  std::condition_variable wake_;
  std::deque<std::pair<Channel, std::string>> queue_;
  bool stopping_ = false;
  std::thread writer_;
  fs::path dir_;
  // 启动后只有写线程碰文件; 任何写失败都会触发整体 shutdown (录制不完整就别硬撑)
  void write_loop() {
    try {
      auto deadline = Clock::now() + std::chrono::seconds(1);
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
          deadline = Clock::now() + std::chrono::seconds(1);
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

public:
  std::atomic_bool failed{false};
  void open(const fs::path &directory) {
    dir_ = directory;
    for (auto &f : files_) f.exceptions(std::ios::failbit | std::ios::badbit);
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
    files_[STATE].open(dir_ / "data/vehicle_state.csv");
    files_[COMMAND].open(dir_ / "data/commands.csv");
    files_[CLOUD].open(dir_ / "data/sensors.csv");
    files_[EVENT].open(dir_ / "events.csv");
    files_[EVENT] << "elapsed_ns,event,topic\n";
    files_[STRUCTURED].open(dir_ / "events.jsonl");
    files_[CLOCK_SAMPLE].open(dir_ / "data/clocks.csv");
    files_[CLOCK_SAMPLE] << "elapsed_ns,wall_ns,ros_ns\n";
    files_[HIT].open(dir_ / "data/collisions.csv");
    files_[HIT] << "elapsed_ns,receive_ros_ns,latest_speed_mps,odom_receive_age_ms,"
                   "sim_ns,vehicle,object_name,object_id,impact_n,impact_e,impact_d,"
                   "position_n,position_e,position_d,normal_n,normal_e,normal_d,depth_m,rpc_ms\n";
    files_[TIMING].open(dir_ / "data/timing.csv");
    files_[SYSTEM].open(dir_ / "data/system.csv");
    files_[TIMING] << "elapsed_ns,topic,window_ns,count,hz,silence_ms,max_interval_ms,backwards,missing_stamp,offset_p50_ms,offset_p95_ms,offset_p99_ms\n";
    files_[SYSTEM] << "elapsed_ns,window_ns,cpu_pct,recorder_cpu_pct,mem_available_kib,recorder_rss_kib,queue_size,queue_dropped_total\n";
    const char *input_prefix = "elapsed_ns,receive_ros_ns,source_ns,interval_ns,topic,frame_id,";
    files_[STATE] << input_prefix << "child_frame,x,y,z,qx,qy,qz,qw,vx,vy,vz,wx,wy,wz\n";
    files_[COMMAND] << input_prefix << "trajectory_id,x,y,z,vx,vy,vz,ax,ay,az,yaw,yaw_dot,cmd_seq\n";
    files_[CLOUD] << input_prefix << "points,bytes\n";
  }

  void start() { writer_ = std::thread(&CsvWriter::write_loop, this); }
  bool running() const { return writer_.joinable(); }
  void close() {
    if (!running()) return;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopping_ = true;
    }
    wake_.notify_one();
    writer_.join();
  }
  ~CsvWriter() { close(); }

  void append_stats(std::ostream &row) {
    std::lock_guard<std::mutex> lock(mutex_);
    row << ',' << queue_.size() << ','
        << std::accumulate(dropped_.begin(), dropped_.end(), uint64_t{0});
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
};
