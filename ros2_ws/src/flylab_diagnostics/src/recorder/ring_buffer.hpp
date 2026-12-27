#pragma once
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_storage/topic_metadata.hpp>
#include <json/json.h>
#include <algorithm>
#include <deque>
#include <list>
#include <map>
#include <memory>
#include <stdexcept>

// Single executor. A chronological list and per-topic indices share the same payloads.
class RingBuffer {
public:
  struct Entry {
    std::shared_ptr<const rosbag2_storage::TopicMetadata> meta;
    std::shared_ptr<rclcpp::SerializedMessage> message;
    int64_t elapsed;
    size_t bytes;
  };

private:
  using History = std::list<Entry>;
  struct Channel {
    std::deque<History::iterator> index;
    size_t bytes = 0;
    uint64_t expired = 0, evicted = 0, oversized = 0;
  };
  History history_;
  std::map<std::string, Channel> channels_;
  const int64_t duration_;
  const size_t limit_, topic_limit_, max_messages_;
  size_t bytes_ = 0, peak_ = 0;
  uint64_t expired_ = 0, evicted_ = 0, oversized_ = 0;
  int64_t last_loss_ = -1;

  // Every eviction removes the oldest entry for its topic, even for global limits.
  void remove(History::iterator it, bool expired) {
    auto &c = channels_.at(it->meta->name);
    last_loss_ = std::max(last_loss_, it->elapsed);
    c.index.pop_front();
    c.bytes -= it->bytes;
    bytes_ -= it->bytes;
    if (expired) { ++expired_; ++c.expired; }
    else { ++evicted_; ++c.evicted; }
    history_.erase(it);
  }

public:
  RingBuffer(int64_t duration, size_t limit, size_t topic_limit, size_t max_messages)
    : duration_(duration), limit_(limit),
      topic_limit_(topic_limit ? std::min(topic_limit, limit) : limit), max_messages_(max_messages) {
    if (duration <= 0 || !limit || !max_messages) throw std::invalid_argument("Invalid ring limits");
  }
  RingBuffer(const RingBuffer &) = delete;
  RingBuffer &operator=(const RingBuffer &) = delete;

  void expire(int64_t now) {
    while (!history_.empty() && now - history_.front().elapsed > duration_)
      remove(history_.begin(), true);
  }

  void push(std::shared_ptr<const rosbag2_storage::TopicMetadata> meta,
            std::shared_ptr<rclcpp::SerializedMessage> message, int64_t elapsed) {
    expire(elapsed);
    auto &c = channels_[meta->name];
    const auto bytes = message->capacity();
    if (bytes > topic_limit_) {
      last_loss_ = elapsed;
      ++oversized_;
      ++c.oversized;
      return;
    }
    while (bytes > topic_limit_ - c.bytes) remove(c.index.front(), false);
    while (bytes > limit_ - bytes_ || history_.size() >= max_messages_)
      remove(history_.begin(), false);
    history_.push_back({std::move(meta), std::move(message), elapsed, bytes});
    c.index.push_back(std::prev(history_.end()));
    c.bytes += bytes;
    bytes_ += bytes;
    peak_ = std::max(peak_, bytes_);
  }

  int64_t last_loss() const { return last_loss_; }

  // Inclusive session-time interval.
  template<class Visit>
  void visit(int64_t from, int64_t until, Visit consume) const {
    for (const auto &entry : history_) {
      if (entry.elapsed > until) break;
      if (entry.elapsed >= from) consume(entry);
    }
  }

  void status(Json::Value &root) const {
    auto &b = root["buffer"];
    b["window_ns"] = Json::Int64(duration_);
    b["limit_bytes"] = Json::UInt64(limit_);
    b["topic_limit_bytes"] = Json::UInt64(topic_limit_);
    b["max_messages"] = Json::UInt64(max_messages_);
    b["messages"] = Json::UInt64(history_.size());
    b["bytes"] = Json::UInt64(bytes_);
    b["peak_bytes"] = Json::UInt64(peak_);
    b["expired"] = Json::UInt64(expired_);
    b["evicted"] = Json::UInt64(evicted_);
    b["oversized"] = Json::UInt64(oversized_);
    if (!history_.empty()) {
      b["oldest_ns"] = Json::Int64(history_.front().elapsed);
      b["newest_ns"] = Json::Int64(history_.back().elapsed);
      b["span_s"] = (history_.back().elapsed - history_.front().elapsed) / 1e9;
    }
    for (const auto &[name, c] : channels_) {
      auto &v = root["topics"][name]["buffer"];
      v["messages"] = Json::UInt64(c.index.size());
      v["bytes"] = Json::UInt64(c.bytes);
      v["expired"] = Json::UInt64(c.expired);
      v["evicted"] = Json::UInt64(c.evicted);
      v["oversized"] = Json::UInt64(c.oversized);
      if (!c.index.empty())
        v["span_s"] = (c.index.back()->elapsed - c.index.front()->elapsed) / 1e9;
    }
  }
};
