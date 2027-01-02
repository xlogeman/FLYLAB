// Copyright 2026 flylab
/// YOLO 实例分割 ROS2 节点 —— 接入地面站视觉工具体系 (基类 common/yolo_result_node.hpp)。
///
/// 链路 (与 yolo_node 相同, 话题名与 flylab_gcs/config.py 保持一致, 均可用参数覆盖):
///   1. 图像输入: 订阅地面站"当前显示的帧" /flylab/display/image_raw
///   2. 工具按钮: /flylab/vision_cmd 收 seg_start / seg_stop 启停
///   3. 画面叠加: 分割结果转 JSON 标注发 /flylab/annotations
///      (组名 "seg", 掩码轮廓多边形 + 类别置信度文字)
///   4. 面板数据: {"src":"seg", ...} 发 /flylab/algo_info (~30Hz 限频,
///      摘要 = 实例数 + 主目标 [最高置信度] 的类别/位置/尺寸/掩码占比)
///   5. 画面点选 (通用, 基类统一订阅 /flylab/vision_select): 单击画面
///      锁定命中实例，默认用 ReID 匹配同类候选 (use_reid:=false 使用
///      轻量关联), 选定后画面/面板只显示该实例, 并持续发布其实例掩码到
///      flylab_control::topics::SEG_TARGET_MASK_TOPIC (mono8 原图尺寸,
///      255=目标; 丢失帧发全零, 未选定不发布) —— 下游用户: UAST 掩膜
///      分支。右栏"取消选定"按钮解除 ({"reset":true})
///
/// 模型默认取 share/flylab_vision/models/segment/yolo26s-seg.onnx
/// (CMakeLists 安装), 可用 model 参数覆盖; 默认输入边长 640。
///
/// 运行:
///   ros2 run flylab_vision yolo_segment_node
///   ros2 run flylab_vision yolo_segment_node --ros-args
///       -p model:=/path/to/xx.onnx -p conf:=0.35 -p device:=cuda
#include <opencv2/imgproc.hpp>
#include "segment/mask_hit.hpp"
#include "common/yolo_result_node.hpp"

namespace flylab_vision
{

class YoloSegmentNode final : public YoloResultNode<YoloSegmentDetection>
{
public:
  YoloSegmentNode()
  : YoloResultNode("yolo_segment_node",
      {"seg_start", "seg_stop", "seg", "实例分割"}, "seg")
  {
    auto cfg = model_config<YoloSegmentConfig>("segment", "yolo26s-seg.onnx");
    cfg.mask_thres = static_cast<float>(declare_parameter<double>("mask_thres", 0.5));
    detector_ = load_yolo_model<YoloSegmentDetector>(get_logger(), cfg);
    const auto mask_topic =
      declare_parameter<std::string>("mask_topic", flylab_control::topics::SEG_TARGET_MASK_TOPIC);

    // KeepLast(1) best_effort: 下游 (UAST) 只关心最新掩码, 丢旧帧无妨
    latest_only_ = true;
    mask_pub_ = create_publisher<sensor_msgs::msg::Image>(
      mask_topic, rclcpp::QoS(rclcpp::KeepLast(1)).best_effort());
    RCLCPP_INFO(get_logger(), "mask_thres: %.2f", cfg.mask_thres);
    log_ready("YOLO 实例分割");
  }

private:
  std::vector<YoloSegmentDetection> infer(const cv::Mat & bgr) override
  {
    return detector_->segment(bgr);
  }

  void on_selected_frame(const cv::Mat & bgr, const YoloSegmentDetection * hit) override
  {
    publish_mask(bgr, hit ? hit->mask : cv::Mat{});
  }

  void publish_mask(const cv::Mat & bgr, const cv::Mat & mask_in)
  {
    cv::Mat mask;
    if (!mask_in.empty()) {
      mask = mask_in;
    } else {
      mask = cv::Mat::zeros(bgr.rows, bgr.cols, CV_8UC1);
    }
    if (mask.cols != bgr.cols || mask.rows != bgr.rows) {
      // 掩码尺寸异常兜底: 按帧尺寸对齐 (正常应与原图同尺寸)
      cv::resize(mask, mask, bgr.size(), 0, 0, cv::INTER_NEAREST);
    }
    if (!mask.isContinuous()) {
      mask = mask.clone();
    }
    sensor_msgs::msg::Image out;
    out.header = source_header_;
    out.height = static_cast<uint32_t>(mask.rows);
    out.width = static_cast<uint32_t>(mask.cols);
    out.encoding = "mono8";
    out.is_bigendian = false;
    out.step = static_cast<sensor_msgs::msg::Image::_step_type>(mask.cols);
    out.data.assign(mask.datastart, mask.datastart + mask.total());
    mask_pub_->publish(out);
  }

  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr mask_pub_;
  std::unique_ptr<YoloSegmentDetector> detector_;
};

}  // namespace flylab_vision

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<flylab_vision::YoloSegmentNode>();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
