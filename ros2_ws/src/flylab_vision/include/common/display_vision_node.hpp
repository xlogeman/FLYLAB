// Copyright 2026 flylab
#ifndef FLYLAB_VISION__COMMON__DISPLAY_VISION_NODE_HPP_
#define FLYLAB_VISION__COMMON__DISPLAY_VISION_NODE_HPP_

#include <cstdint>
#include <chrono>
#include <deque>
#include <memory>
#include <mutex>
#include <string>

#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>

#include "common/image_utils.hpp"
#include "common/selection_message.hpp"
#include <flylab_control/common/gcs_topics.hpp>

namespace flylab_vision
{

/// 接入地面站视觉工具体系的展示型算法节点基类 (flylab_gcs 既有约定)。
///
/// 封装统一链路 (话题名与 flylab_gcs/config.py 保持一致, 均可用参数覆盖):
///   1. 图像输入: 订阅地面站"当前显示的帧" /flylab/display/image_raw
///   2. 工具按钮: 订阅 /flylab/vision_cmd, 收 cmd_start / cmd_stop 启停
///      (常驻运行, 不用每次重启节点); 停止时发 clear_json() 清自己的分组标注
///   3. 画面叠加: 每帧把 process() 返回的 JSON 发往 /flylab/annotations
///      (schema 见 flylab_gcs/overlay.py, 各算法独立分组, 可并存)
///   4. 诊断: 首帧图像/首帧推理日志; 解码失败告警 (5s 节流)
///
/// 子类职责 (三步接入, 不用再碰任何通信代码):
///   - 构造函数: 声明自己的参数并构建算法, 最后 log_ready()
///   - 实现 process()   —— 逐帧推理 + 序列化成标注 JSON (空串 = 本帧不发)
///   - 实现 clear_json() —— 停止时的清屏标注
///   - 可选重写 log_first_infer() 定制首帧推理日志 (调用时 process() 已执行,
///     子类可把首帧结果暂存成员再打印)
///
/// 注: 基类构造即建好订阅, 子类构造体在其后运行——rclcpp 在 spin() 前不派发
/// 回调, 首帧不会先于模型加载到达, 时序安全。
class DisplayVisionNode : public rclcpp::Node
{
public:
  /// 子类差异点聚合: 指令词 / 标注分组 / 日志文案
  struct Hooks
  {
    const char * cmd_start;       // 启动指令词, 如 "detect_start"
    const char * cmd_stop;        // 停止指令词, 如 "detect_stop"
    const char * algo_group;      // 标注分组名, 如 "yolo" (schema 见 overlay.py)
    const char * start_label;     // 启停日志文案, 如 "检测" -> "检测已启动"
    bool large_payload = false;   // 标注含 base64 大图 (深度/语义) -> 发布 QoS 限深 5
    bool log_first_infer = true;  // 无首帧推理日志诉求 (如 aruco) 时置 false
  };

  DisplayVisionNode(const std::string & node_name, const Hooks & hooks)
  : Node(node_name), hooks_(hooks)
  {
    // ---------- 通用参数 ----------
    image_topic_ = declare_parameter<std::string>(
      "image_topic", flylab_control::topics::DISPLAY_IMAGE_TOPIC);
    const auto cmd_topic =
      declare_parameter<std::string>("cmd_topic", flylab_control::topics::CMD_TOPIC);
    const auto anno_topic =
      declare_parameter<std::string>("annotation_topic", flylab_control::topics::ANNOTATION_TOPIC);

    // ---------- 通信 ----------
    // base64 大图标注体积大 (几十 KB), 队列限深防积压旧标注
    anno_pub_ = create_publisher<std_msgs::msg::String>(
      anno_topic, hooks_.large_payload ? rclcpp::QoS(5) : rclcpp::QoS(10));
    cmd_sub_ = create_subscription<std_msgs::msg::String>(
      cmd_topic, 10,
      [this](const std_msgs::msg::String::SharedPtr msg) {on_cmd(*msg);});
    // 画面点选 (仅处理订阅后的点击, 避免 QoS 瞬态残留导致重启误锁定):
    // 地面站单击画面发 {"point":[u,v]}, "取消
    // 选定"按钮发 {"reset":true} —— 与算法类型无关, 基类统一订阅缓存,
    // 子类在 process 帧首经 consume_selection() (追踪类经 TrackRequest)
    // 按需消费 (不消费 = 不关心点选, 天然忽略)。解析与线程约定同
    // track_node_base 的 ROI
    sel_sub_ = create_subscription<std_msgs::msg::String>(
      flylab_control::topics::VISION_SELECT_TOPIC,
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable(),
      [this](const std_msgs::msg::String::SharedPtr msg) {on_select(*msg);});
    // 收帧/推理双回调组 (须配 MultiThreadedExecutor, 见各节点 main):
    // 推理一帧耗时可达几十 ms, 若与收帧同线程, SHM 传输的 buffer 要等
    // take 才归还, 发布端会被背压阻塞 (实测拖慢地面站抓取线程)。
    // 故收帧回调只缓存帧引用立即释放, 推理由 proc 定时器驱动。
    // 缓存用深度 2 队列 + tick 排空而非单槽: 地面站 3 worker 并发拉图
    // 回包常成簇 (2ms 内两帧到达), 单槽会把一对帧坍缩成一帧推理
    // (实测收 38fps 只推出 21fps); 队列排空后成对帧全走推理,
    // 输出 ≈ min(收帧, 推理能力)
    img_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    proc_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions img_opts;
    img_opts.callback_group = img_group_;
    img_sub_ = create_subscription<sensor_msgs::msg::Image>(
      image_topic_, rclcpp::QoS(rclcpp::KeepLast(2)).best_effort(),
      [this](const sensor_msgs::msg::Image::SharedPtr msg) {on_image(msg);},
      img_opts);

    // 推理驱动: 10ms 轮询排空帧队列 (推理慢时自动丢帧积压, 永远追最新画面)
    process_timer_ = create_wall_timer(
      std::chrono::milliseconds(10),
      [this]() {process_tick();},
      proc_group_);
  }

protected:
  // 仅互斥的处理回调线程访问 (帧队列出队后立即覆盖, 子类在 process 内读取)
  // source_header_: 当前处理帧的原始头 (掩码发布沿用源帧时间戳, UAST 时间对齐依赖)
  // latest_only_: true = 队列只留最新帧 (掩码流下游只关心最新, 不背压)
  std_msgs::msg::Header source_header_;
  bool latest_only_ = false;
  /// 处理一帧 (BGR), 返回该帧的标注 JSON; 返回空串则本帧不发
  virtual std::string process(const cv::Mat & bgr, int frame_width) = 0;

  // Stop and publication share this lock. Never hold it during inference.
  std::mutex lifecycle_mutex_;
  bool current_frame_locked() const {return enabled_ && frame_epoch_ == epoch_;}
  virtual void reset_session() {}  // proc_group_ only
  virtual void discard_requests() {sel_pending_ = false;}
  virtual void queue_selection(const cv::Point * point)
  {
    sel_pending_ = true;
    sel_reset_ = !point;
    sel_u_ = point ? point->x : 0;
    sel_v_ = point ? point->y : 0;
  }

  /// 画面点选消费 (子类在 process 帧首调用, 与帧上下文同步): 有请求返回
  /// true 并清空缓存; reset=true 为取消选定, 否则 (u,v) 为原图点击坐标。
  /// 不调用 = 不关心点选 (请求在缓存里被下一次覆盖, 天然忽略)
  bool consume_selection(bool & reset, int & u, int & v)
  {
    std::lock_guard<std::mutex> lk(lifecycle_mutex_);
    if (!current_frame_locked() || !sel_pending_) {
      return false;
    }
    sel_pending_ = false;
    reset = sel_reset_;
    u = sel_u_;
    v = sel_v_;
    return true;
  }

  /// 停止时的清屏标注 JSON (发空 items 清掉自己的分组)
  virtual std::string clear_json() const = 0;

  /// 首帧推理完成后的定制日志 (仅 log_first_infer 为 true 时调用一次;
  /// 此前 process() 已执行, 子类可把首帧结果暂存成员再打印)
  virtual void log_first_infer(long ms) {(void)ms;}

  /// 算法加载完成后的就绪日志 (label 如 "YOLO 检测")
  void log_ready(const std::string & label)
  {
    RCLCPP_INFO(
      get_logger(), "%s节点就绪: 订阅 %s, 等待 %s 指令",
      label.c_str(), image_topic_.c_str(), hooks_.cmd_start);
  }

  /// 标注分组名 (传给各算法库的 to_xxx_annotations_json)
  const char * algo_group() const {return hooks_.algo_group;}
  /// 图像输入话题 (子类就绪日志需要时用)
  const std::string & image_topic() const {return image_topic_;}

private:
  void on_cmd(const std_msgs::msg::String & msg)
  {
    std::lock_guard<std::mutex> lock(lifecycle_mutex_);
    if (msg.data == hooks_.cmd_start && !enabled_) {
      enabled_ = true;
      RCLCPP_INFO(get_logger(), "%s已启动", hooks_.start_label);
    } else if (msg.data == hooks_.cmd_stop && enabled_) {
      enabled_ = false;
      ++epoch_;
      frame_queue_.clear();
      discard_requests();
      std_msgs::msg::String out;
      out.data = clear_json();   // 清自己的分组标注
      anno_pub_->publish(out);
      RCLCPP_INFO(get_logger(), "%s已停止", hooks_.start_label);
    }
  }

  /// 点选消息解析收敛到 parse_selection (schema 与 TrackRequest 同源);
  /// 本节点只关心点选与取消, roi 由追踪请求通道处理
  void on_select(const std_msgs::msg::String & msg)
  {
    const auto event = parse_selection(msg.data);
    if (!event || std::holds_alternative<cv::Rect2f>(*event)) {return;}
    const auto * point = std::get_if<cv::Point>(&*event);
    std::lock_guard<std::mutex> lock(lifecycle_mutex_);
    queue_selection(point);
  }

  void on_image(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(lifecycle_mutex_);
    if (!enabled_) {
      return;
    }
    if (!got_first_frame_) {
      got_first_frame_ = true;
      RCLCPP_INFO(
        get_logger(), "收到首帧图像: %ux%u (%s)",
        msg->width, msg->height, msg->encoding.c_str());
    }
    // 只缓存引用 (O(1)), SHM buffer 由 rclcpp take 后立即归还发布端;
    // 真正的转码/推理在 process_tick (独立回调组)。队列限深 2 与订阅
    // KeepLast(2) 对齐, 超出丢最旧 (旧帧价值低于新帧)
    {
      frame_queue_.push_back(msg);
      if (frame_queue_.size() > 2) {
        frame_queue_.pop_front();
      }
    }
  }

  /// 推理驱动回调 (proc_group_): 排空帧队列, 逐帧转码+推理+发标注。
  /// 推理慢时队列只进 2 帧, 多余的自然丢, 永远追最新画面
  void process_tick()
  {
    for (;;) {
      sensor_msgs::msg::Image::SharedPtr msg;
      {
        std::unique_lock<std::mutex> lk(lifecycle_mutex_);
        if (frame_epoch_ != epoch_) {
          frame_epoch_ = epoch_;
          lk.unlock();
          reset_session();
          continue;
        }
        if (frame_queue_.empty() || !enabled_) {
          break;
        }
        if (latest_only_) {
          msg = frame_queue_.back();
          frame_queue_.clear();
        } else {
          msg = frame_queue_.front();
          frame_queue_.pop_front();
        }
      }
      const cv::Mat bgr = to_bgr(*msg);
      if (bgr.empty()) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "图像数据不完整或编码不支持 (%s), 跳过", msg->encoding.c_str());
        continue;
      }
      const auto t0 = std::chrono::steady_clock::now();
      source_header_ = msg->header;
      const std::string json = process(bgr, static_cast<int>(msg->width));
      if (!first_infer_done_) {
        first_infer_done_ = true;
        if (hooks_.log_first_infer) {
          const auto ms =
            std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - t0).count();
          log_first_infer(static_cast<long>(ms));
        }
      }
      if (!json.empty()) {
        std_msgs::msg::String out;
        out.data = json;
        std::lock_guard<std::mutex> lock(lifecycle_mutex_);
        if (current_frame_locked()) {anno_pub_->publish(out);}
      }
    }
  }

  const Hooks hooks_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr anno_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sel_sub_;
  // 画面点选缓存 (on_select ROS 线程写, process 帧上下文经
  // consume_selection 读清, 互斥保护)
  bool sel_pending_ = false;
  bool sel_reset_ = false;
  int sel_u_ = 0;
  int sel_v_ = 0;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr img_sub_;
  rclcpp::CallbackGroup::SharedPtr img_group_;
  rclcpp::CallbackGroup::SharedPtr proc_group_;
  rclcpp::TimerBase::SharedPtr process_timer_;
  std::string image_topic_;
  std::deque<sensor_msgs::msg::Image::SharedPtr> frame_queue_;  // 待推理帧 (限深 2)
  std::uint64_t epoch_ = 0, frame_epoch_ = 0;
  bool enabled_ = false;
  bool got_first_frame_ = false;
  bool first_infer_done_ = false;
};

}  // namespace flylab_vision

#endif  // FLYLAB_VISION__COMMON__DISPLAY_VISION_NODE_HPP_
