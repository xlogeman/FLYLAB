// Session-bound discovery and optional continuous recording.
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
  std::unique_ptr<BagSink> sink_;
  std::unique_ptr<RingBuffer> buffer_;
  rclcpp::Subscription<Text>::SharedPtr session_sub_;
  rclcpp::Publisher<Text>::SharedPtr status_;
  rclcpp::TimerBase::SharedPtr timer_;

  static int64_t steady_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      Clock::now().time_since_epoch()).count();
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
      ++s.generation;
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
    const auto type = endpoints.front().topic_type();
    bool reliable = true, transient = true;
    for (const auto &ep : endpoints) {
      if (ep.topic_type() != type || (!s.type.empty() && s.type != type)) {
        disconnect(s, "type_conflict");
        return;
      }
      const auto &q = ep.qos_profile().get_rmw_qos_profile();
      reliable &= q.reliability == RMW_QOS_POLICY_RELIABILITY_RELIABLE;
      transient &= q.durability == RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
    }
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
        if (buffer_) buffer_->push(meta, std::move(message), s.last_ns);
        else if (sink_) sink_->enqueue(meta, std::move(message), s.last_ns);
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
    for (auto &[topic,s] : streams_) disconnect(s, "stopped");
    if (sink_) sink_->close();
    if (rclcpp::ok()) report(failed() ? "failed" : "stopped");
  }

  void tick() {
    if (failed()) return finish();
    const auto writers = get_publishers_info_by_topic(session_topic);
    std::set<Gid> live;
    for (const auto &writer : writers) live.insert(writer.endpoint_gid());
    if (id_.empty()) {
      if (requested_.empty() && live.size() > 1) return report("ambiguous_session");
      for (const auto &[gid, value] : sessions_) {
        if (!live.count(gid)) continue;
        const auto id = value["session_id"].asString();
        if (!requested_.empty() && id != requested_) continue;
        origin_ = value["steady_origin_ns"].asInt64();
        if (origin_ <= 0 || origin_ > steady_ns()) continue;
        id_ = id;
        owner_ = gid;
        if (mode_ == "continuous")
          sink_ = std::make_unique<BagSink>(value, root_, size_t(queue_mb_) * 1024 * 1024);
        RCLCPP_INFO(get_logger(), "Attached to %s", id_.c_str());
        break;
      }
      if (id_.empty()) return report("waiting_session");
    }
    if (!live.count(owner_)) return finish();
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
    root_ = declare_parameter<std::string>("root", "/root/flylab/flight_logs");
    queue_mb_ = declare_parameter<int>("queue_mb", 64);
    if ((mode_ != "monitor" && mode_ != "continuous" && mode_ != "buffer") || queue_mb_ <= 0)
      throw std::invalid_argument("Use mode:=monitor, buffer or continuous, queue_mb > 0");
    if (mode_ == "buffer") {
      const auto seconds = declare_parameter<double>("pre_event_sec", 10.0);
      const auto total = declare_parameter<int>("max_buffer_mb", 512);
      const auto per_topic = declare_parameter<int>("max_topic_mb", 0);
      const auto count = declare_parameter<int>("max_buffer_messages", 65536);
      if (!std::isfinite(seconds) || seconds < 1e-9 || seconds >= 9e9 ||
          total <= 0 || per_topic < 0 || count <= 0)
        throw std::invalid_argument("Invalid buffer duration, capacity or count");
      constexpr size_t mib = 1024 * 1024;
      buffer_ = std::make_unique<RingBuffer>(int64_t(seconds*1e9), total*mib, per_topic*mib, count);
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
  bool failed() const { return sink_ && sink_->failed(); }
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
