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

// A single worker owns all writer operations. Keep the DDS buffer alive by aliasing
// its shared_ptr rather than copying or deserializing the payload.
class BagSink {
public:
  using Metadata = rosbag2_storage::TopicMetadata;
  struct Pending {
    std::shared_ptr<const Metadata> meta;
    std::shared_ptr<rclcpp::SerializedMessage> message;
    int64_t elapsed;
  };
private:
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
      rosbag2_cpp::Writer writer;
      rosbag2_storage::StorageOptions options{};
      options.uri = (run_/"bag").string();
      options.storage_id = "sqlite3";
      writer.open(options);
      std::set<std::string> registered;
      while (true) {
        Pending item;
        if (!history_.empty()) {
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
        const auto &name = item.meta->name;
        if (registered.insert(name).second) writer.create_topic(*item.meta);
        auto bag_msg = std::make_shared<rosbag2_storage::SerializedBagMessage>();
        bag_msg->topic_name = name;
        bag_msg->time_stamp = epoch_ + item.elapsed;
        bag_msg->serialized_data = std::shared_ptr<rcutils_uint8_array_t>(
            item.message, &item.message->get_rcl_serialized_message());
        writer.write(bag_msg);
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
  BagSink(const Json::Value &session, const std::string &root, size_t limit,
          Json::Value capture = {}, std::deque<Pending> history = {})
      : history_(std::move(history)), limit_(limit) {
    namespace fs = std::filesystem;
    const auto base = fs::canonical(root);
    const auto dir = fs::canonical(session["directory"].asString());
    Json::Value local;
    std::ifstream identity(dir/"session_info.json");
    if (dir.parent_path().parent_path() != base || !fs::is_regular_file(dir/"INCOMPLETE") ||
        !identity || !(identity >> local) || local["session_id"] != session["session_id"] ||
        local["steady_origin_ns"] != session["steady_origin_ns"] ||
        !local["anchor_wall_ns"].isInt64() || !local["anchor_elapsed_ns"].isInt64())
      throw std::runtime_error("Active session does not match local root or session_info.json");
    epoch_ = local["anchor_wall_ns"].asInt64() - local["anchor_elapsed_ns"].asInt64();
    auto parent = dir/"recorder";
    fs::create_directory(parent);
    if (fs::canonical(parent).parent_path() != dir || fs::is_symlink(parent))
      throw std::runtime_error("Invalid recorder directory");
    for (unsigned i=1; ; ++i) {
      run_ = parent/((capture.isNull() ? "continuous_" : "event_") + std::to_string(i));
      if (fs::create_directory(run_)) break;
    }
    manifest_["session_id"] = session["session_id"];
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

  bool failed() const { return failed_; }
  void enqueue(std::shared_ptr<const Metadata> meta,
               std::shared_ptr<rclcpp::SerializedMessage> msg, int64_t elapsed) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (failed_ || stopping_ || queue_.size() >= 8192 || msg->capacity() > limit_-bytes_) {
      ++dropped_;
      return;
    }
    bytes_ += msg->capacity();
    queue_.push_back({std::move(meta), std::move(msg), elapsed});
    wake_.notify_one();
  }

  void status(Json::Value &out) const {
    out["written"] = Json::UInt64(written_.load());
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
    if (!capture.isNull()) manifest_["capture"] = capture;
    status(manifest_);
    const bool partial = dropped_ || (!capture.isNull() &&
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
