#pragma once
#include "diagnostic_defaults.hpp"
#include "csv_writer.hpp"
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <json/json.h>
#include <std_srvs/srv/trigger.hpp>
#include <csignal>
#include <set>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>
#include <cerrno>

// FlightSession —— 会话生命周期与事件总线
//
// open():  建日期/时分秒会话目录 (同秒重名加 _n), 写 INCOMPLETE (未完成标记) 与
//          .flylab-managed (归属标记, 保留策略只清理带此标记的目录)
// setup:   session_id 白名单校验 → session_info.json 落盘三钟锚点 (steady/wall/ros, raw_recorder
//          和离线工具换算时间轴全靠它) → 发布 /flylab/diagnostics/session (latched, raw_recorder
//          按 publisher GID 认主) → 触发服务 <prefix>/trigger 与外部事件输入 <prefix>/input
//          (后者做严格 schema 校验: 会话匹配/ALGO_ 前缀/长度/枚举, 拒绝不合规事件)
// emit():  事件统一编号, 同步写 events.csv + events.jsonl 并发话题; 编号依赖单线程执行器天然串行
// 收尾:    spawn session_archive.py 采集现场, finish() 写 STOP 等其退出 (最多 3s, 超时 SIGKILL)
class FlightSession {
  rclcpp::Node &node_;
  CsvWriter &writer_;
  const Clock::time_point start_ = Clock::now();
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  fs::path dir_;
  pid_t archive_pid_ = -1;
  using Text = std_msgs::msg::String;
  using Trigger = std_srvs::srv::Trigger;
  rclcpp::Publisher<Text>::SharedPtr session_pub_, event_pub_;
  rclcpp::Service<Trigger>::SharedPtr trigger_;
  Json::Value session_;
  uint64_t event_id_ = 0;
  static std::string encode(const Json::Value &value) {
    Json::StreamWriterBuilder writer;
    writer["indentation"] = "";
    return Json::writeString(writer, value);
  }

  void setup_session() {
    const auto origin = std::chrono::duration_cast<std::chrono::nanoseconds>(
        start_.time_since_epoch()).count();
    const auto id = node_.declare_parameter<std::string>("session_id",
      "s" + std::to_string(origin) + "_" + std::to_string(getpid()));
    if (id.empty() || id.front() != 's' || id.size() > 128 ||
        id.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_")
          != std::string::npos)
      throw std::invalid_argument("Invalid session_id");
    const auto prefix = "/flylab/diagnostics/" + id;
    session_["version"] = 1;
    session_["session_id"] = id;
    session_["directory"] = fs::absolute(dir_).string();
    const auto profile = std::getenv("FLYLAB_LOG_PROFILE");
    session_["profile"] = profile ? profile : "direct";
    // anchor_* 三钟锚点: 任意时刻 elapsed = wall - steady_origin, ros 时间轴可离线映射
    session_["steady_origin_ns"] = Json::Int64(origin);
    session_["anchor_elapsed_ns"] = Json::Int64(elapsed());
    session_["anchor_wall_ns"] = Json::Int64(wall_ns());
    session_["anchor_ros_ns"] = Json::Int64(node_.now().nanoseconds());
    session_["trigger_service"] = prefix + "/trigger";
    session_["event_input"] = prefix + "/input";
    session_["event_output"] = "/flylab/diagnostics/events";
    std::ofstream identity(dir_/"session_info.json");
    identity.exceptions(std::ios::badbit | std::ios::failbit);
    identity << encode(session_) << '\n';
    identity.close();
    session_pub_ = node_.create_publisher<Text>("/flylab/diagnostics/session",
        rclcpp::QoS(1).reliable().transient_local());
    event_pub_ = node_.create_publisher<Text>("/flylab/diagnostics/events", 100);
    trigger_ = node_.create_service<Trigger>(prefix + "/trigger",
      [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
        auto id = emit(elapsed(), "MANUAL_TRIGGER", "manual", "operator");
        response->success = true;
        response->message = std::to_string(id);
      });
    subs_.push_back(node_.create_subscription<Text>(prefix + "/input", 20,
      [this, id](Text::ConstSharedPtr msg) {
        if (msg->data.size() > 16384) return;  // 上限防滥用, 合规事件都远小于此
        Json::CharReaderBuilder options;
        options["failIfExtra"] = true;         // 多余字段即拒绝, schema 演进须显式升 version
        options["stackLimit"] = 32;            // 防深嵌套 JSON 打爆栈
        Json::Value e;
        std::string errors;
        std::istringstream input(msg->data);
        try {
          if (!Json::parseFromStream(options, input, &e, &errors) || !e.isObject() ||
              e["session_id"] != id || !e["source"].isString() || !e["type"].isString()) return;
          const auto source = e["source"].asString(), type = e["type"].asString();
          const auto severity = e.get("severity","info").asString();
          auto data = e.get("data", Json::Value(Json::objectValue));
          if (source.empty() || source.size()>64 || type.size()>96 || type.size()<=5 ||
              type.rfind("ALGO_",0)!=0 || type.find_first_not_of("ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_") != std::string::npos ||
              !data.isObject() || (severity!="info" && severity!="warning" && severity!="error")) return;
          emit(elapsed(), type, "external", source, severity, data);
        } catch (const Json::Exception &) { return; }
      }));
    RCLCPP_INFO(node_.get_logger(), "Manual event: ros2 service call %s/trigger std_srvs/srv/Trigger",
                prefix.c_str());
    publish_session("active");
    emit(0, "SESSION_START", "all", "recorder");
  }
public:
  FlightSession(rclcpp::Node &node, CsvWriter &writer) : node_(node), writer_(writer) {}

  void open(const std::string &root, const std::string &odom, const std::string &cmd) {
    session_["odom_topic"] = odom;
    session_["pos_cmd_topic"] = cmd;
    auto wall = std::time(nullptr);
    std::ostringstream path;
    path << std::put_time(std::localtime(&wall), "%Y-%m-%d/%H%M%S");
    fs::path base = fs::path(root) / path.str();
    fs::create_directories(base.parent_path());
    dir_ = base;
    for (int n=1; !fs::create_directory(dir_); ++n)   // 同秒重名依次加 _n
      dir_ = base.string() + "_" + std::to_string(n);
    std::ofstream marker(dir_ / "INCOMPLETE");        // 未完成标记, 收尾时才改名 CLOSED
    if (!marker) throw std::runtime_error("Cannot create session marker");
    marker.close();
    std::ofstream(dir_ / ".flylab-managed") << "v1\n";
    fs::create_directory(dir_ / "data");
    writer_.open(dir_);
    setup_session();
  }
  const fs::path &directory() const { return dir_; }
  int64_t elapsed() const {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-start_).count();
  }
  static int64_t wall_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
  }

  void publish_session(const std::string &state) {
    session_["state"] = state;
    session_["elapsed_ns"] = Json::Int64(elapsed());
    Text msg;
    msg.data = encode(session_);
    session_pub_->publish(msg);
  }

  // 事件统一编号入口 (含外部请求), 单线程执行器保证天然串行、编号无竞争
  uint64_t emit(int64_t t, const std::string &type, const std::string &topic,
                const std::string &source, const std::string &severity = "info",
                Json::Value data = Json::Value(Json::objectValue)) {
    Json::Value e;
    e["version"] = 1;
    e["session_id"] = session_["session_id"];
    e["event_id"] = Json::UInt64(++event_id_);
    e["elapsed_ns"] = Json::Int64(t);
    e["ros_ns"] = Json::Int64(node_.now().nanoseconds());
    e["source"] = source;
    e["type"] = type;
    e["topic"] = topic;
    e["severity"] = severity;
    e["data"] = std::move(data);
    Text msg;
    msg.data = encode(e);
    writer_.push(EVENT, std::to_string(t) + "," + csv(type) + "," + csv(topic));
    writer_.push(STRUCTURED, msg.data);
    if (rclcpp::ok()) event_pub_->publish(msg);
    return event_id_;
  }

  void start_archive(double max_age_ms, const std::string &cloud_topics) {
    if (!node_.declare_parameter<bool>("archive", defaults::archive)) return;
    std::error_code ec;
    auto script = fs::read_symlink("/proc/self/exe", ec).parent_path() / "session_archive.py";
    if (ec || !fs::exists(script, ec)) {
      RCLCPP_WARN(node_.get_logger(), "Session archive helper unavailable");
      return;
    }
    std::vector<std::string> args = {
      "python3", script.string(), dir_.string(),
      node_.declare_parameter<std::string>("project", defaults::project),
      node_.declare_parameter<std::string>("settings", defaults::settings),
      node_.declare_parameter<std::string>("vehicle", defaults::vehicle),
      std::to_string(max_age_ms), node_.get_parameter("collision").as_bool() ? "1" : "0",
      std::to_string(getpid()), cloud_topics,
      node_.declare_parameter<std::string>("algorithm_archive", defaults::algorithm_archive)};
    std::vector<char*> argv;
    for (auto &arg : args) argv.push_back(arg.data());
    argv.push_back(nullptr);
    if (posix_spawnp(&archive_pid_, "python3", nullptr, nullptr, argv.data(), environ)) {
      archive_pid_ = -1;
      RCLCPP_WARN(node_.get_logger(), "Could not start session archive");
    }
  }

  void finish() {
    emit(elapsed(), "SESSION_STOP", "all", "recorder");
    if (rclcpp::ok()) publish_session("stopping");
    writer_.close();
    if (rclcpp::ok()) publish_session(writer_.failed ? "failed" : "closed");
    if (archive_pid_ > 0) {
      int status = 0;
      std::ofstream(dir_ / "STOP") << "stop\n";    // 归档助手轮询此文件决定收尾
      for (int i=0; ; ++i) {                       // 最多等 3s, 大会话留给后台独立完成
        auto result = waitpid(archive_pid_, &status, WNOHANG);
        if (result > 0 || (result < 0 && errno != EINTR)) break;
        if (i >= 120) {
          kill(archive_pid_, SIGKILL);
          waitpid(archive_pid_, &status, 0);
          break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
      }
      if (status != 0)
        std::cerr << "Session archive did not finish, check session.json\n";
    }
  }
};
