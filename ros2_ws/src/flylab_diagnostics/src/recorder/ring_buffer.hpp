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

// RingBuffer —— 事件前环形缓存 (纯内存, 时间用会话 elapsed_ns)
//
// 全局时间序 list + 每话题下标 deque 共享同一批 payload (零拷贝, 只存指针)。
// 三重上限: 时长 duration / 全局字节 limit / 单话题字节 topic_limit 与总条数 max_messages。
// 驱逐策略: 每次只删"对应话题"最旧的条目 (全局超限也按话题轮转), 保证单话题时间连续;
// 任何缺口都推高 last_loss_ —— 事件回看时据此判定缓存不完整 (history_limited)。
// 单线程使用 (与订阅回调同一执行器), 无锁。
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

  // 驱逐总是删该话题最旧条目, 全局限额也一样 (保证单话题内部时间连续)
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

  // 过期限逐: 超出滑动窗口的旧条目按时间序整体淘汰 (区别于超限驱逐, 便于统计区分)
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

  // 会话时间闭区间回放 [from, until]; 区间外的直接跳过 (list 有序, 可提前 break)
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
