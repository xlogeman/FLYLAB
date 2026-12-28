#pragma once
#include <rclcpp/rclcpp.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <rosbag2_transport/qos.hpp>
#include <json/json.h>
#include <atomic>
#include <condition_variable>
#include <deque>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <set>
#include <thread>
#include <sys/file.h>
#include <fcntl.h>
#include <unistd.h>

// BagSink —— raw_recorder 的 rosbag2 写入端
//
// 单写线程独占全部 writer 操作, 订阅回调只入队: 序列化消息按 shared_ptr 别名传递
// (零拷贝、不反序列化, 尽量不拖累 DDS 缓冲)。入队上限 8192 条 / queue_mb 字节, 满则丢弃计数;
// 写线程按磁盘余量 (reserve_bytes) 与 payload 配额放行, 不够即停写并把 stop_reason 写进 manifest。
// RunLock: flock 会话 run 目录, 崩溃由内核释放——recover_bag 靠"能否抢到锁"区分 writer 存活/中断。
// manifest.json 先落初版 (state=recording), close() 补齐统计后经 tmp+rename 原子替换,
// 终态 closed / partial (有丢弃或截断) / failed。
struct StorageBudget {
  uint64_t reserve_bytes;
  uint64_t payload_limit;
};

class BagSink {
public:
  using Metadata = rosbag2_storage::TopicMetadata;
  struct Pending {
    std::shared_ptr<const Metadata> meta;
    std::shared_ptr<rclcpp::SerializedMessage> message;
    int64_t elapsed;
  };
private:
  // 进程存活期间一直持有, 终版 manifest 写完后析构释放; 崩溃时由内核自动释放
  struct RunLock {
    int fd = -1;
    void acquire(const std::filesystem::path &path) {
      fd = ::open(path.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC | O_NOFOLLOW);
      if (fd < 0 || ::flock(fd, LOCK_EX | LOCK_NB) != 0)
        throw std::runtime_error("Cannot lock bag directory");
    }
    ~RunLock() { if (fd >= 0) ::close(fd); }
  } lock_;
  StorageBudget budget_;
  std::atomic<uint64_t> available_{0}, payload_{0};
  std::atomic<bool> limited_{false};
  bool permits(size_t next) {
    const auto free = std::filesystem::space(run_).available;
    if (free == uintmax_t(-1)) throw std::runtime_error("Cannot determine free disk space");
    available_ = free;
    // 两条硬线: 磁盘余量低于 reserve, 或本次写入会击穿 payload 配额 → 停录并记原因
    const bool low = free <= budget_.reserve_bytes || next > free - budget_.reserve_bytes;
    if (!low && (!budget_.payload_limit || next <= budget_.payload_limit - payload_.load()))
      return true;
    const char *reason = low ? "low_disk_space" : "payload_limit";
    manifest_["stop_reason"] = reason;
    limited_ = true;
    RCLCPP_WARN(rclcpp::get_logger("raw_recorder"), "Stopping raw recording: %s", reason);
    return false;
  }
  std::deque<Pending> history_;
  std::mutex mutex_;
  std::condition_variable wake_;
  std::deque<Pending> queue_;
  size_t bytes_ = 0, limit_;
  bool stopping_ = false;
  std::thread worker_;
  int64_t epoch_;
  std::filesystem::path run_;
  Json::Value manifest_;
  std::atomic<uint64_t> written_{0}, dropped_{0};
  std::atomic<bool> failed_{false};

  void loop() {
    try {
      if (!permits(0)) return;
      rosbag2_cpp::Writer writer;
      rosbag2_storage::StorageOptions options{};
      options.uri = (run_/"bag").string();
      options.storage_id = "sqlite3";
      options.storage_preset_profile = "resilient";
      writer.open(options);
      std::set<std::string> registered;
      while (true) {
        Pending item;
        if (!history_.empty()) {
          // event 模式: 构造时带来的事件前缓存先入 bag (保持时间序, 写线程内无竞争)
          item = std::move(history_.front());
          history_.pop_front();
        } else {
          std::unique_lock<std::mutex> lock(mutex_);
          wake_.wait(lock, [&]{return stopping_ || !queue_.empty();});
          if (queue_.empty()) break;
          item = std::move(queue_.front());
          queue_.pop_front();
          bytes_ -= item.message->capacity();
        }
        const auto size = item.message->size();
        if (!permits(size)) {
          ++dropped_;
          break;
        }
        const auto &name = item.meta->name;
        if (registered.insert(name).second) writer.create_topic(*item.meta);
        auto bag_msg = std::make_shared<rosbag2_storage::SerializedBagMessage>();
        bag_msg->topic_name = name;
        bag_msg->time_stamp = epoch_ + item.elapsed;
        // 别名同一块序列化缓冲 (不拷贝), 零拷贝交给 rosbag2
        bag_msg->serialized_data = std::shared_ptr<rcutils_uint8_array_t>(
            item.message, &item.message->get_rcl_serialized_message());
        writer.write(bag_msg);
        payload_ += size;
        if (!written_) manifest_["first_elapsed_ns"] = Json::Int64(item.elapsed);
        manifest_["last_elapsed_ns"] = Json::Int64(item.elapsed);
        ++written_;
      }
      writer.close();
    } catch (const std::exception &e) {
      failed_ = true;
      manifest_["error"] = e.what();
      RCLCPP_ERROR(rclcpp::get_logger("raw_recorder"), "Bag writer: %s", e.what());
    }
  }

public:
  BagSink(const Json::Value &session, const std::string &root, size_t limit, StorageBudget budget,
          Json::Value capture = {}, std::deque<Pending> history = {})
      : budget_(budget), history_(std::move(history)), limit_(limit) {
    namespace fs = std::filesystem;
    const auto base = fs::canonical(root);
    const auto dir = fs::canonical(session["directory"].asString());
    Json::Value local;
    std::ifstream identity(dir/"session_info.json");
    // 校验目标会话确实属于本 root 且 INCOMPLETE 未关闭, 防止绑到陌生目录
    if (dir.parent_path().parent_path() != base || !fs::is_regular_file(dir/"INCOMPLETE") ||
        !identity || !(identity >> local) || local["session_id"] != session["session_id"] ||
        local["steady_origin_ns"] != session["steady_origin_ns"] ||
        !local["anchor_wall_ns"].isInt64() || !local["anchor_elapsed_ns"].isInt64())
      throw std::runtime_error("Active session does not match local root or session_info.json");
    // bag 时间戳 = 会话起点墙钟 + elapsed, 与 flight_recorder 的时间轴完全一致
    epoch_ = local["anchor_wall_ns"].asInt64() - local["anchor_elapsed_ns"].asInt64();
    auto parent = dir/"recorder";
    fs::create_directory(parent);
    if (fs::canonical(parent).parent_path() != dir || fs::is_symlink(parent))
      throw std::runtime_error("Invalid recorder directory");
    for (unsigned i=1; ; ++i) {
      run_ = parent/((capture.isNull() ? "continuous_" : "event_") + std::to_string(i));
      if (fs::create_directory(run_)) break;
    }
    lock_.acquire(run_);
    manifest_["session_id"] = session["session_id"];
    manifest_["writer_pid"] = Json::Int64(getpid());
    manifest_["reserve_bytes"] = Json::UInt64(budget_.reserve_bytes);
    manifest_["payload_limit_bytes"] = Json::UInt64(budget_.payload_limit);
    manifest_["bag_epoch_ns"] = Json::Int64(epoch_);
    manifest_["queue_limit_bytes"] = Json::UInt64(limit_);
    manifest_["state"] = "recording";
    if (!capture.isNull()) manifest_["capture"] = capture;
    std::ofstream initial(run_/"manifest.json");
    initial.exceptions(std::ios::badbit | std::ios::failbit);
    initial << manifest_;
    initial.close();
    RCLCPP_INFO(rclcpp::get_logger("raw_recorder"), "Recording: %s/bag", run_.c_str());
    worker_ = std::thread(&BagSink::loop, this);
  }

  bool failed() const { return failed_ || limited_; }
  void enqueue(std::shared_ptr<const Metadata> meta,
               std::shared_ptr<rclcpp::SerializedMessage> msg, int64_t elapsed) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (failed() || stopping_ || queue_.size() >= 8192 || msg->capacity() > limit_-bytes_) {
      ++dropped_;
      return;
    }
    bytes_ += msg->capacity();
    queue_.push_back({std::move(meta), std::move(msg), elapsed});
    wake_.notify_one();
  }

  void status(Json::Value &out) const {
    out["written"] = Json::UInt64(written_.load());
    out["disk_available_bytes"] = Json::UInt64(available_.load());
    out["payload_bytes"] = Json::UInt64(payload_.load());
    out["storage_limited"] = limited_.load();
    out["queue_dropped"] = Json::UInt64(dropped_.load());
    out["run_directory"] = run_.string();
  }

  void close(Json::Value capture = {}) {
    if (!worker_.joinable()) return;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopping_ = true;
    }
    wake_.notify_one();
    worker_.join();
    if (failed()) {
      dropped_ += history_.size() + queue_.size();
      history_.clear();
      queue_.clear();
    }
    if (!capture.isNull()) manifest_["capture"] = capture;
    status(manifest_);
    // partial = 有丢弃/限额/事件后段被截断/缓存缺口/空捕获, 与 closed 区分, 摘要端据此提示
    const bool partial = limited_ || dropped_ || (!capture.isNull() &&
        (capture["post_truncated"].asBool() || capture["history_limited"].asBool() || !written_));
    manifest_["state"] = failed_ ? "failed" : (partial ? "partial" : "closed");
    std::ofstream out(run_/"manifest.tmp");
    out.exceptions(std::ios::badbit | std::ios::failbit);
    out << manifest_;
    out.close();
    std::filesystem::rename(run_/"manifest.tmp", run_/"manifest.json");
    if (dropped_) RCLCPP_WARN(rclcpp::get_logger("raw_recorder"), "Dropped %lu messages", dropped_.load());
  }

  ~BagSink() {
    try { close(); }
    catch (const std::exception &e) { RCLCPP_ERROR(rclcpp::get_logger("raw_recorder"), "%s", e.what()); }
  }
};
