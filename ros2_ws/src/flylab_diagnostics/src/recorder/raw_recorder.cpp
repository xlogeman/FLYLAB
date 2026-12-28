#include "diagnostic_defaults.hpp"
// raw_recorder —— 原始 ROSBag2 录制器, 四种模式:
//   monitor     仅订阅统计与状态上报, 不落盘
//   continuous  绑定会话后全量直写 bag
//   buffer      仅维护事件前环形缓存 (RingBuffer), 不落盘
//   event       缓存 pre_event_sec, 触发事件到达时回看 pre + 持续 post_event_sec 截取入 bag
//
// 会话绑定: 监听 /flylab/diagnostics/session (latched), 按 publisher GID 认主且只跟一个
// flight_recorder (多会话未指定 session_id 则报 ambiguous); 会话消失或写失败即 finish 收尾。
// 话题发现: tick() 周期性枚举发布端, 类型冲突即断开; 订阅 QoS 取所有发布端的交集
// (reliable/transient_local 全真才用), 保证兼容任意发布者组合。
// 状态经 /flylab/diagnostics/raw_status 500ms 一报 (话题/QoS/计数/缓存/磁盘)。
#include "bag_sink.hpp"
#include "ring_buffer.hpp"
#include <cmath>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <json/json.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <map>
#include <set>
#include <sstream>

using namespace std::chrono_literals;
using Text = std_msgs::msg::String;
using Gid = std::array<uint8_t, RMW_GID_STORAGE_SIZE>;
using Clock = std::chrono::steady_clock;

struct Stream {
  std::string type, state = "waiting";
  rclcpp::GenericSubscription::SharedPtr subscription;
  bool reliable = false, transient = false;
  uint64_t count = 0, bytes = 0, reconnects = 0, generation = 0;
  int64_t last_ns = -1;
};

class RawRecorder : public rclcpp::Node {
  static constexpr auto session_topic = "/flylab/diagnostics/session";
  static constexpr auto status_topic = "/flylab/diagnostics/raw_status";
  std::map<std::string, Stream> streams_;
  std::map<Gid, Json::Value> sessions_;
  std::string requested_, id_;
  Gid owner_{};
  int64_t origin_ = 0;
  bool done_ = false;
  std::string mode_, root_;
  int queue_mb_;
  StorageBudget budget_{};
  std::unique_ptr<BagSink> sink_;
  std::unique_ptr<RingBuffer> buffer_;
  rclcpp::Subscription<Text>::SharedPtr events_;
  rclcpp::TimerBase::SharedPtr deadline_timer_;
  std::set<std::string> triggers_;
  Json::Value bound_session_, capture_;
  int64_t pre_ns_ = 0, post_ns_ = 0, end_ns_ = 0, armed_ns_ = 0;
  uint64_t last_event_ = 0, captures_ = 0;
  bool writer_failed_ = false;
  rclcpp::Subscription<Text>::SharedPtr session_sub_;
  rclcpp::Publisher<Text>::SharedPtr status_;
  rclcpp::TimerBase::SharedPtr timer_;

  static int64_t steady_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      Clock::now().time_since_epoch()).count();
  }

  void seal(int64_t now) {
    if (!sink_ || mode_ != "event") return;
    capture_["post_truncated"] = now < end_ns_;
    capture_["closed_elapsed_ns"] = Json::Int64(now);
    sink_->close(capture_);
    writer_failed_ = sink_->failed();
    sink_.reset();
    capture_.clear();
  }

  // event 模式: 事件触发 → 建捕获 (缓存回看) 或延长进行中的捕获
  void trigger(const Text &msg) {
    if (done_ || id_.empty() || msg.data.size() > 131072 || failed()) return;
    Json::Value e;
    Json::CharReaderBuilder options;
    options["stackLimit"] = 32;
    options["failIfExtra"] = true;
    std::istringstream in(msg.data);
    std::string error;
    try {
      // 只认本会话、在 triggers 白名单内且字段完整的事件
      if (!Json::parseFromStream(options, in, &e, &error) || !e.isObject() ||
          e["version"] != 1 || e["session_id"] != id_ || !e["type"].isString() ||
          !triggers_.count(e["type"].asString()) || !e["event_id"].isUInt64() ||
          !e["elapsed_ns"].isInt64()) return;
    } catch (const Json::Exception &) { return; }
    const auto t = e["elapsed_ns"].asInt64();
    const auto now = steady_ns()-origin_;
    const auto number = e["event_id"].asUInt64();
    // 事件编号单调去重 (重复投递忽略); 时窗外的过旧/未来事件丢弃
    if (number <= last_event_ || t < armed_ns_ || t > now) return;
    last_event_ = number;
    // 事件落在当前捕获窗之外才封上一段; 落在窗内则视作同一事件的补触发
    if (sink_ && t > end_ns_) seal(now);
    if (failed()) return;
    const auto from = std::max<int64_t>(0, t-pre_ns_);
    const int64_t until = t + post_ns_;
    if (!sink_) {
      capture_ = Json::Value(Json::objectValue);
      capture_["from_ns"] = Json::Int64(from);
      capture_["pre_ns"] = Json::Int64(pre_ns_);
      capture_["post_ns"] = Json::Int64(post_ns_);
      // 事件前段不足 (早于布防点) 或缓存存在缺口 → 标记缓存不完整
      capture_["history_limited"] = t-pre_ns_ < armed_ns_ || buffer_->last_loss() >= from;
      buffer_->status(capture_);
      end_ns_ = until;
    } else {
      // 上次触发后到本次事件之间, 消息只进了缓存还没入 bag —— 从缓存补齐这段
      if (until > end_ns_) {
        if (buffer_->last_loss() > end_ns_) capture_["history_limited"] = true;
        buffer_->visit(end_ns_+1, until, [this](const auto &x) {
          sink_->enqueue(x.meta, x.message, x.elapsed);
        });
        end_ns_ = until;
      }
    }
    capture_["until_ns"] = Json::Int64(end_ns_);
    auto &entry = capture_["events"].append(Json::Value(Json::objectValue));
    for (const char *field : {"event_id", "type", "source", "elapsed_ns"}) entry[field] = e[field];
    if (!sink_) {
      std::deque<BagSink::Pending> history;
      buffer_->visit(from, until, [&](const auto &x) {
        history.push_back({x.meta, x.message, x.elapsed});
      });
      capture_["snapshot_messages"] = Json::UInt64(history.size());
      sink_ = std::make_unique<BagSink>(bound_session_, root_, size_t(queue_mb_)*1024*1024, budget_,
                                        capture_, std::move(history));
      ++captures_;
    }
  }

  void session(const Text &msg, const rclcpp::MessageInfo &info) {
    Json::Value value;
    std::istringstream input(msg.data);
    std::string error;
    try {
      if (!Json::parseFromStream(Json::CharReaderBuilder(), input, &value, &error) ||
          !value.isObject() || value["version"] != 1 || !value["session_id"].isString() ||
          value["session_id"].asString().empty() || !value["steady_origin_ns"].isInt64() ||
          !value["state"].isString()) return;
      Gid gid;
      std::copy_n(info.get_rmw_message_info().publisher_gid.data, gid.size(), gid.begin());
      if (value["state"] == "active") sessions_[gid] = value;
      else {
        sessions_.erase(gid);
        if (!id_.empty() && gid == owner_) finish();
      }
    } catch (const Json::Exception &) {
      RCLCPP_WARN(get_logger(), "Ignoring invalid session metadata");
    }
  }

  void disconnect(Stream &s, const std::string &state) {
    if (s.subscription) {
      ++s.generation;   // 代数号失效旧回调, 防止重订阅竞态下旧消息误入
      s.subscription.reset();
    }
    s.state = state;
  }

  void discover(const std::string &topic, Stream &s) {
    const auto endpoints = get_publishers_info_by_topic(topic);
    if (endpoints.empty()) {
      disconnect(s, s.type.empty() ? "waiting" : "offline");
      return;
    }
    // 类型冲突 (同话题异类型/与上次不同) 直接断开, 不猜
    const auto type = endpoints.front().topic_type();
    bool reliable = true, transient = true;
    for (const auto &ep : endpoints) {
      if (ep.topic_type() != type || (!s.type.empty() && s.type != type)) {
        disconnect(s, "type_conflict");
        return;
      }
      // QoS 取所有发布端交集, 保证与任意组合兼容
      const auto &q = ep.qos_profile().get_rmw_qos_profile();
      reliable &= q.reliability == RMW_QOS_POLICY_RELIABILITY_RELIABLE;
      transient &= q.durability == RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
    }
    // QoS 组合没变就不动订阅, 避免发布端上下线抖动引起反复重连
    if (s.subscription && reliable == s.reliable && transient == s.transient) return;
    disconnect(s, "connecting");
    rclcpp::QoS qos(5);
    if (!reliable) qos.best_effort();
    if (transient) qos.transient_local();
    const auto generation = ++s.generation;
    auto meta = std::make_shared<rosbag2_storage::TopicMetadata>();
    meta->name = topic;
    meta->type = type;
    meta->serialization_format = "cdr";
    YAML::Node profiles;
    for (const auto &ep : endpoints)
      profiles.push_back(rosbag2_transport::Rosbag2QoS(ep.qos_profile()));
    meta->offered_qos_profiles = YAML::Dump(profiles);
    s.subscription = create_generic_subscription(topic, type, qos,
      [this, &s, generation, meta](std::shared_ptr<rclcpp::SerializedMessage> message) {
        if (generation != s.generation || done_) return;
        s.last_ns = steady_ns() - origin_;
        ++s.count;
        s.bytes += message->size();
        s.state = "receiving";
        if (buffer_) buffer_->push(meta, message, s.last_ns);
        // continuous 全量入 bag; event 只收捕获窗内的 (窗外的由缓存回看补)
        if (sink_ && (mode_ == "continuous" || s.last_ns <= end_ns_))
          sink_->enqueue(meta, std::move(message), s.last_ns);
      });
    if (!s.type.empty()) ++s.reconnects;
    s.type = type;
    s.reliable = reliable;
    s.transient = transient;
    s.state = "subscribed";
    RCLCPP_INFO(get_logger(), "%s [%s] %s %s", topic.c_str(), type.c_str(),
      reliable ? "reliable" : "best_effort", transient ? "transient_local" : "volatile");
  }

  void report(const std::string &state) {
    Json::Value root;
    root["version"] = 1;
    root["session_id"] = id_;
    root["state"] = state;
    root["mode"] = mode_;
    if (mode_ == "event") {
      root["captures"] = Json::UInt64(captures_);
      root["capturing"] = bool(sink_);
      if (sink_) root["until_ns"] = Json::Int64(end_ns_);
    }
    if (sink_) sink_->status(root);
    if (!id_.empty()) root["elapsed_ns"] = Json::Int64(steady_ns()-origin_);
    for (const auto &[topic, s] : streams_) {
      auto &item = root["topics"][topic];
      item["type"] = s.type;
      item["state"] = s.state;
      item["messages"] = Json::UInt64(s.count);
      item["serialized_bytes"] = Json::UInt64(s.bytes);
      item["resubscriptions"] = Json::UInt64(s.reconnects);
      if (s.last_ns >= 0) item["last_elapsed_ns"] = Json::Int64(s.last_ns);
      if (s.subscription) {
        item["reliability"] = s.reliable ? "reliable" : "best_effort";
        item["durability"] = s.transient ? "transient_local" : "volatile";
      }
    }
    if (buffer_) {
      if (!id_.empty()) buffer_->expire(steady_ns() - origin_);
      buffer_->status(root);
    }
    Json::StreamWriterBuilder builder;
    builder["indentation"] = "";
    Text msg;
    msg.data = Json::writeString(builder, root);
    status_->publish(msg);
  }

  void finish() {
    if (done_) return;
    done_ = true;
    seal(steady_ns()-origin_);
    for (auto &[topic,s] : streams_) disconnect(s, "stopped");
    if (sink_) sink_->close();
    if (rclcpp::ok()) report(failed() ? "failed" : "stopped");
  }

  void tick() {
    if (failed()) return finish();
    // 只认"当前还有发布端在线"的会话, latched 残留的旧会话不算
    const auto writers = get_publishers_info_by_topic(session_topic);
    std::set<Gid> live;
    for (const auto &writer : writers) live.insert(writer.endpoint_gid());
    if (id_.empty()) {
      // 未指定 session_id 且多个会话在线 → 不猜, 报 ambiguous 等人工指定
      if (requested_.empty() && live.size() > 1) return report("ambiguous_session");
      for (const auto &[gid, value] : sessions_) {
        if (!live.count(gid)) continue;
        const auto id = value["session_id"].asString();
        if (!requested_.empty() && id != requested_) continue;
        origin_ = value["steady_origin_ns"].asInt64();
        if (origin_ <= 0 || origin_ > steady_ns()) continue;   // 时钟锚点不合法的会话跳过
        id_ = id;
        owner_ = gid;
        bound_session_ = value;
        armed_ns_ = steady_ns()-origin_;   // 布防点: 此前的事件时间一律不认
        if (mode_ == "continuous")
          sink_ = std::make_unique<BagSink>(value, root_, size_t(queue_mb_) * 1024 * 1024, budget_);
        RCLCPP_INFO(get_logger(), "Attached to %s", id_.c_str());
        break;
      }
      if (id_.empty()) return report("waiting_session");
    }
    if (!live.count(owner_)) return finish();   // 主记录器下线 → 同步收尾
    for (auto &[topic, stream] : streams_) {
      try {
        discover(topic, stream);
      } catch (const std::exception &e) {
        disconnect(stream, "subscription_error");
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s: %s", topic.c_str(), e.what());
      }
    }
    report("active");
  }

public:
  RawRecorder() : Node("raw_recorder") {
    mode_ = declare_parameter<std::string>("mode", "monitor");
    root_ = declare_parameter<std::string>("root", defaults::root);
    queue_mb_ = declare_parameter<int>("queue_mb", defaults::queue_mb);
    const int reserve = declare_parameter<int>("min_free_mb", defaults::min_free_mb);
    const int payload = declare_parameter<int>("max_payload_mb", defaults::max_payload_mb);
    if (reserve < 0 || payload < 0) throw std::invalid_argument("Negative storage limit");
    budget_ = {uint64_t(reserve) << 20, uint64_t(payload) << 20};
    if ((mode_ != "monitor" && mode_ != "continuous" && mode_ != "buffer" && mode_ != "event") || queue_mb_ <= 0)
      throw std::invalid_argument("Use mode:=monitor, buffer, event or continuous, queue_mb > 0");
    if (mode_ == "buffer" || mode_ == "event") {
      const auto seconds = declare_parameter<double>("pre_event_sec", defaults::pre_event_sec);
      const auto total = declare_parameter<int>("max_buffer_mb", defaults::max_buffer_mb);
      const auto per_topic = declare_parameter<int>("max_topic_mb", defaults::max_topic_mb);
      const auto count = declare_parameter<int>("max_buffer_messages", defaults::max_buffer_messages);
      if (!std::isfinite(seconds) || seconds < 1e-9 || seconds >= 9e9 ||
          total <= 0 || per_topic < 0 || count <= 0)
        throw std::invalid_argument("Invalid buffer duration, capacity or count");
      constexpr size_t mib = 1024 * 1024;
      pre_ns_ = int64_t(seconds*1e9);
      buffer_ = std::make_unique<RingBuffer>(pre_ns_, total*mib, per_topic*mib, count);
    }
    if (mode_ == "event") {
      const auto post = declare_parameter<double>("post_event_sec", defaults::post_event_sec);
      if (!std::isfinite(post) || post < 0 || post > 86400)
        throw std::invalid_argument("post_event_sec must be between 0 and 86400");
      post_ns_ = int64_t(post*1e9);
      const auto types = declare_parameter<std::vector<std::string>>(
          "triggers", defaults::triggers);
      triggers_.insert(types.begin(), types.end());
      if (triggers_.empty() || triggers_.count("") || triggers_.count("SESSION_STOP"))
        throw std::invalid_argument("Choose at least one valid trigger, excluding SESSION_STOP");
      events_ = create_subscription<Text>("/flylab/diagnostics/events", 100,
          [this](const Text &msg){ trigger(msg); });
      // post 段没有事件可等, 50ms 定时器到期即封窗 (防捕获无限挂着)
      deadline_timer_ = create_wall_timer(50ms, [this] {
        const auto now = steady_ns()-origin_;
        if (sink_ && now >= end_ns_) seal(now);
      });
    }
    requested_ = declare_parameter<std::string>("session_id", "");
    const auto topics = declare_parameter<std::vector<std::string>>("topics", std::vector<std::string>{});
    for (const auto &name : topics) {
      auto topic = get_node_topics_interface()->resolve_topic_name(name);
      if (topic == status_topic || topic == session_topic)
        throw std::invalid_argument("Recorder control topics cannot be recorded");
      streams_.try_emplace(topic);
    }
    if (streams_.empty()) throw std::invalid_argument("Specify -p 'topics:=[/airsim/odom]'");
    status_ = create_publisher<Text>(status_topic, 5);
    session_sub_ = create_subscription<Text>(session_topic, rclcpp::QoS(32).reliable().transient_local(),
      [this](const Text &msg, const rclcpp::MessageInfo &info) { session(msg, info); });
    timer_ = create_wall_timer(500ms, [this]{ tick(); });
  }
  bool done() const { return done_; }
  bool failed() const { return writer_failed_ || (sink_ && sink_->failed()); }
  void stop() { finish(); }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    auto node = std::make_shared<RawRecorder>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    while (rclcpp::ok() && !node->done()) executor.spin_once(100ms);
    node->stop();
    if (node->failed()) result = 1;
  } catch (const std::exception &e) {
    RCLCPP_ERROR(rclcpp::get_logger("raw_recorder"), "%s", e.what());
    result = 1;
  }
  if (rclcpp::ok()) rclcpp::shutdown();
  return result;
}
