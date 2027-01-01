// Copyright 2026 flylab
#ifndef FLYLAB_VISION__TRACK__TRACK_NODE_BASE_HPP_
#define FLYLAB_VISION__TRACK__TRACK_NODE_BASE_HPP_

#include <sstream>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "common/display_vision_node.hpp"
#include "common/target_hit.hpp"
#include "track/tracking_session.hpp"
#include "track/track_control_bridge.hpp"
#include "track/track_request.hpp"
#include "track/track_panel.hpp"
#include <flylab_control/common/gcs_topics.hpp>

namespace flylab_vision
{
// ROS 回调只提交框选请求。追踪会话与显示状态由帧线程独占。
class TrackNodeBase : public DisplayVisionNode
{
public:
  TrackNodeBase(const std::string & node_name, const Hooks & hooks)
  : DisplayVisionNode(node_name, hooks), control_(*this)
  {
    const auto roi_topic =
      declare_parameter<std::string>("roi_topic", flylab_control::topics::TRACK_ROI_TOPIC);
    const auto ctl_topic =
      declare_parameter<std::string>("ctl_topic", flylab_control::topics::CMD_TOPIC);
    const auto info_topic =
      declare_parameter<std::string>("info_topic", flylab_control::topics::ALGO_INFO_TOPIC);

    // ---------- 通信 (基类之外: ROI 框选 / 开始取消指令 / 面板数据) ----------
    // latched: 地面站先框选后启动节点也能拿到当前框选区域
    roi_sub_ = create_subscription<std_msgs::msg::String>(
      roi_topic, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
      [this](const std_msgs::msg::String::SharedPtr msg) {
        if (!requests_.submit(msg->data, min_roi_px_)) {
          RCLCPP_WARN(get_logger(), "框选区域无效: %s", msg->data.c_str());
        }
      });
    ctl_sub_ = create_subscription<std_msgs::msg::String>(
      ctl_topic, 10,
      [this](const std_msgs::msg::String::SharedPtr msg) {
        if (msg->data == "track_begin") {requests_.begin();}
        else {control_.handle(msg->data);}
      });
    info_pub_ = create_publisher<std_msgs::msg::String>(info_topic, 10);
  }

protected:
  // ---------- 子类差异点 ----------
  TrackingSession session_;
  bool is_tracking() const {return session_.locked();}
  /// 复位内部追踪器与追踪标志 (consume_begin 换目标时调用)
  virtual void stop_tracking()
  {
    session_.reset();
    track_box_ = {};
    track_state_ = "IDLE";
  }

  // 只有收到点击才请求候选，允许模板追踪器按需加载检测器。
  template<class Candidates>
  TrackState track_frame(
    const cv::Mat & bgr, const std::vector<YoloDetection> & dets, Candidates candidates)
  {
    session_.begin_frame();
    consume_begin(bgr);
    bool reset = false;
    int u = 0, v = 0;
    if (consume_selection(reset, u, v)) {
      if (reset) {
        stop_tracking();
        clear_roi();
      } else {
        const auto & choices = candidates();
        if (const auto * hit = target_at(choices, u, v)) {
          stop_tracking();
          clear_roi();
          if (!session_.select(bgr, hit->box, hit->class_id)) {
            RCLCPP_WARN(get_logger(), "点选目标初始化失败");
          }
        }
      }
    }
    const auto st = session_.update(bgr, dets);
    track_state_ = !is_tracking() && has_roi_ ? "SELECTED" : st.phase();
    if (st.has) {track_box_ = st.box;}
    control_.follow(st.box, bgr, st.has);
    return st;
  }
  /// 开始追踪 (调用方保证 has_roi_): 用当前帧锁定框选区域内的目标
  virtual void begin_tracking(const cv::Mat & bgr) = 0;
  /// 面板差异字段 (cls/conf/sim[/count]); 前后无逗号要求:
  /// 基类在 "state", 之后与 ,"w" 之前留空位
  virtual void append_info_fields(std::ostringstream & os, bool force) = 0;

  // ---------- 帧上下文公共流程 ----------
  /// begin 请求消费 (process 帧首调用): 追踪中带新框选即换目标
  /// (复位后重新锁定; 锁定需要当前帧, 故不在 ROS 回调里直接做)
  void consume_begin(const cv::Mat & bgr)
  {
    const auto [pending, begin] = requests_.consume();
    if (pending) {
      if (pending->empty()) {
        clear_roi();
        return;
      }
      roi_ = *pending;
      has_roi_ = true;
    }
    if (begin && has_roi_) {
      if (is_tracking()) {
        stop_tracking();
      }
      if (session_.prepare()) {begin_tracking(bgr);} else {clear_roi();}
    }
  }

  /// 锁定成功收尾: ROI 已消费 (画面黄框随之消失, 停止算法后再框选重新开始)
  void clear_roi()
  {
    has_roi_ = false;
    roi_ = cv::Rect2f();
  }

  // ---------- 标注 ----------
  /// 追踪中标注: 单目标框 (锁定青色 / 丢失红色), 画面干净聚焦目标
  std::string target_box_json(
    const cv::Rect2f & box, const std::string & label, bool lost) const
  {
    std::ostringstream os;
    os << "{\"algo\":\"" << algo_group() << "\",\"items\":["
       << "{\"type\":\"bbox\",\"box\":[" << num(box.x) << ","
       << num(box.y) << "," << num(box.width) << ","
       << num(box.height) << "],"
       << "\"label\":\"" << label << "\","
       << (lost ? "\"color\":[255,0,0]}" : "\"color\":[0,255,255]}")
       << "]}";
    return os.str();
  }

  /// 框选区域标注图元 (黄色折线框, 未追踪浏览态回显)
  std::string roi_polyline_item() const
  {
    std::ostringstream os;
    os << "{\"type\":\"polyline\",\"close\":true,\"color\":[255,255,0],"
       << "\"points\":[[" << num(roi_.x) << "," << num(roi_.y) << "],"
       << "[" << num(roi_.x + roi_.width) << "," << num(roi_.y) << "],"
       << "[" << num(roi_.x + roi_.width) << "," << num(roi_.y + roi_.height) << "],"
       << "[" << num(roi_.x) << "," << num(roi_.y + roi_.height) << "]]}";
    return os.str();
  }

  // ---------- 面板数据 ----------
  /// {"src":"track", ...}: ~30Hz 限频, force=True 状态切换立即发
  void publish_info(bool force = false)
  {
    if (!panel_.due(force)) {return;}
    std_msgs::msg::String out;
    out.data = TrackPanel::json(
      algo_group(), {is_tracking(), track_state_}, track_box_.width, track_box_.height,
      control_.measurements(),
      [this, force](std::ostringstream & os) {append_info_fields(os, force);});
    info_pub_->publish(out);
  }

  static std::string num(double v, int prec = 1) {return TrackPanel::num(v, prec);}

  /// 停止时的清屏标注 (两个追踪节点分组一致, 在此统一实现)
  std::string clear_json() const override
  {
    return "{\"algo\":\"" + std::string(algo_group()) + "\",\"items\":[]}";
  }

  // ---------- 可调差异参数与共享状态 (proc_group_ 单线程访问) ----------
  double min_roi_px_ = 1.0;                      // 框选最小边长 (像素)
  TrackControlBridge control_;
  cv::Rect2f roi_;
  bool has_roi_ = false;
  std::string track_state_ = "IDLE";
  cv::Rect2f track_box_;   // 最近目标框 (面板宽高 + 丢失时最后已知位置)

private:
  TrackRequest requests_;
  TrackPanel panel_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr roi_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr ctl_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr info_pub_;
};

}  // namespace flylab_vision

#endif  // FLYLAB_VISION__TRACK__TRACK_NODE_BASE_HPP_
