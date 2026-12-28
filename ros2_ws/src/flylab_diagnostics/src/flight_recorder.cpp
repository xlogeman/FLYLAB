// flight_recorder —— 主飞行记录器: 把里程计/规划指令/飞控状态/传感/碰撞/系统指标落到会话目录 CSV
//
// 组成 (同一单线程执行器串行驱动, 无锁):
//   StorageGuard    独立 python 子进程做磁盘配额与保留策略检查, 判停则整体退出 (退出码 1)
//   CsvWriter       多通道异步落盘, 关闭时写 summary.csv 并 INCOMPLETE→CLOSED
//   FlightSession   会话生命周期: 目录/事件序列/触发服务/外部事件输入/收尾归档
//   FlightTelemetry 各数据源订阅 + 1Hz 采样统计
// 停止: SIGINT/SIGTERM (自定义 handler 走优雅收尾, 保证 flush 与归档完成) 或存储门禁判停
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
    // odom 与指令是跟踪误差的两路输入, 同话题无意义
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
    // 1Hz: 存储门禁轮询 + 采样窗口落盘; 门禁判停后主循环退出并走 stop() 收尾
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
  // 收尾前再采一次, 把最后一段不足 1s 的窗口也落盘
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
