#include "telemetry/flight_telemetry.hpp"
#include "storage_guard.hpp"

using namespace std::chrono_literals;

class Recorder : public rclcpp::Node {
  StorageGuard storage_;
  CsvWriter writer_;
  FlightSession session_{*this, writer_};
  FlightTelemetry telemetry_{*this, session_, writer_};
  rclcpp::TimerBase::SharedPtr timer_;

public:
  bool storage_stop = false;
  bool failed() const { return writer_.failed || storage_stop; }

  Recorder() : Node("flight_recorder") {
    auto root = declare_parameter<std::string>("root", defaults::root);
    const auto odom = declare_parameter<std::string>("odom_topic", defaults::odom_topic);
    const auto cmd = declare_parameter<std::string>("pos_cmd_topic", defaults::pos_cmd_topic);
    const auto topics = get_node_topics_interface();
    if (odom.empty() || cmd.empty() ||
        topics->resolve_topic_name(odom) == topics->resolve_topic_name(cmd))
      throw std::invalid_argument("odom_topic and pos_cmd_topic must be nonempty and distinct");
    storage_.start(root, declare_parameter<int>("max_logs_mb", defaults::max_logs_mb),
      declare_parameter<int>("min_free_mb", defaults::min_free_mb), declare_parameter<int>("host_free_mb", defaults::host_free_mb),
      declare_parameter<std::string>("host_mount", defaults::host_mount),
      declare_parameter<int>("keep_days", defaults::keep_days), declare_parameter<int>("raw_keep_days", defaults::raw_keep_days));
    session_.open(root, odom, cmd);
    RCLCPP_INFO(get_logger(), "Recording to %s", session_.directory().c_str());
    telemetry_.start(odom, cmd);
    timer_ = create_wall_timer(1s, [this]{
      if (!storage_.check()) {
        RCLCPP_ERROR(get_logger(), "Storage guard stopped recording");
        storage_stop = true;
        return;
      }
      telemetry_.sample();
    });
    writer_.start();
  }

  ~Recorder() override { stop(); }
  void stop() {
    if (!writer_.running()) return;
    telemetry_.sample();
    session_.finish();
  }
};

static volatile std::sig_atomic_t exit_requested = 0;
static void request_stop(int) { exit_requested = 1; }

int main(int argc, char **argv) {
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, request_stop);
  std::signal(SIGTERM, request_stop);
  std::shared_ptr<Recorder> node;
  try { node = std::make_shared<Recorder>(); }
  catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  while (rclcpp::ok() && !exit_requested && !node->storage_stop) executor.spin_once(50ms);
  node->stop();
  if (rclcpp::ok()) rclcpp::shutdown();
  return node->failed() ? 1 : 0;
}
