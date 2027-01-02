#include <future>
#include <thread>
#include "common/display_vision_node.hpp"

using namespace std::chrono_literals;
using String = std_msgs::msg::String;
using Image = sensor_msgs::msg::Image;

// Hold the first frame across stop and restart. Both annotations use the same
// reliable publisher, so the fresh result also serves as a delivery barrier.
class Probe final : public flylab_vision::DisplayVisionNode
{
public:
  Probe() : DisplayVisionNode("display_stop_test", {"start", "stop", "probe", "probe"}) {}
  std::promise<void> entered, release;

private:
  std::string process(const cv::Mat &, int) override
  {
    if (first_) {
      first_ = false;
      entered.set_value();
      release.get_future().wait();
      return "stale";
    }
    return reset_ ? "fresh" : "missing reset";
  }
  void reset_session() override {reset_ = true;}
  std::string clear_json() const override {return "clear";}
  bool first_ = true, reset_ = false;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Probe>();
  auto cmd = node->create_publisher<String>(node->get_parameter("cmd_topic").as_string(), 10);
  auto image = node->create_publisher<Image>(
    node->get_parameter("image_topic").as_string(), rclcpp::QoS(2).best_effort());
  std::promise<void> cleared, finished;
  std::vector<std::string> results;
  auto sub = node->create_subscription<String>(
    node->get_parameter("annotation_topic").as_string(), 10, [&](const String & msg) {
      results.push_back(msg.data);
      if (results.size() == 1) {cleared.set_value();}
      if (results.size() == 2) {finished.set_value();}
    });
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions{}, 3);
  executor.add_node(node);
  std::thread worker([&]() {executor.spin();});
  Image frame;
  frame.width = frame.height = 1;
  frame.step = 3;
  frame.encoding = "bgr8";
  frame.data = {0, 0, 0};
  String command;
  command.data = "start";
  auto entered = node->entered.get_future();
  for (int i = 0; i < 100 && entered.wait_for(30ms) != std::future_status::ready; ++i) {
    cmd->publish(command);
    image->publish(frame);
  }
  command.data = "stop";
  cmd->publish(command);
  const bool stopped = cleared.get_future().wait_for(3s) == std::future_status::ready;
  command.data = "start";
  cmd->publish(command);
  std::this_thread::sleep_for(100ms);
  node->release.set_value();
  auto done = finished.get_future();
  for (int i = 0; i < 100 && done.wait_for(30ms) != std::future_status::ready; ++i) {
    image->publish(frame);
  }
  executor.cancel();
  worker.join();
  rclcpp::shutdown();
  for (const auto & result : results) {
    if (result != "clear" && result != "fresh") {return 1;}
  }
  return stopped && results.size() >= 2 && results[0] == "clear" && results[1] == "fresh" ? 0 : 1;
}
