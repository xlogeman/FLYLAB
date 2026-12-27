#include "../src/recorder/ring_buffer.hpp"
#include <vector>

void check(bool condition) {
  if (!condition) throw std::runtime_error("Ring buffer invariant failed");
}

int main() {
  RingBuffer ring(10, 100, 70, 3);
  auto add = [&](std::string topic, int64_t t, size_t bytes) {
    auto meta = std::make_shared<rosbag2_storage::TopicMetadata>();
    meta->name = topic;
    auto msg = std::make_shared<rclcpp::SerializedMessage>(bytes);
    msg->get_rcl_serialized_message().buffer[0] = t;
    ring.push(meta, msg, t);
    return std::weak_ptr<rclcpp::SerializedMessage>(msg);
  };
  auto verify = [&](std::vector<int64_t> expected, size_t bytes) {
    std::vector<int64_t> result;
    ring.visit(0, 100, [&](const auto &e) {
      result.push_back(e.elapsed);
      check(e.message->get_rcl_serialized_message().buffer[0] == e.elapsed);
    });
    check(result == expected);
    Json::Value report;
    ring.status(report);
    check(report["buffer"]["bytes"].asUInt64() == bytes);
    check(report["buffer"]["peak_bytes"].asUInt64() <= 100);
  };
  auto b = add("b", 1, 20);
  auto a = add("a", 2, 50);
  add("a", 3, 60);  // topic cap evicts a, preserving older b
  check(a.expired() && !b.expired());
  verify({1,3}, 80);
  check(add("a", 4, 71).expired());
  verify({1,3}, 80);
  add("c", 5, 40);  // global capacity
  check(b.expired());
  verify({3,5}, 100);
  add("d", 6, 1);
  add("d", 7, 1);
  add("d", 8, 1);  // count cap
  verify({6,7,8}, 3);
  int matches = 0;
  ring.visit(7,7,[&](const auto &){ ++matches; });
  check(matches == 1);
  ring.expire(16);
  verify({6,7,8}, 3);
  ring.expire(19);
  verify({}, 0);
  Json::Value report;
  ring.status(report);
  check(report["buffer"]["oversized"].asUInt() == 1);
  check(report["buffer"]["expired"].asUInt() == 3);
  check(report["buffer"]["evicted"].asUInt() == 4);
}
