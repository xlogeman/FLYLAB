// Copyright 2026 flylab
/// YOLO 目标检测 ROS2 节点 —— 接入地面站视觉工具体系 (基类 common/yolo_result_node.hpp)。
///
/// 链路 (话题名与 flylab_gcs/config.py 保持一致, 均可用参数覆盖):
///   1. 图像输入: 订阅地面站"当前显示的帧" /flylab/display/image_raw
///   2. 工具按钮: /flylab/vision_cmd 收 detect_start / detect_stop 启停
///   3. 画面叠加: 检测结果转 JSON 标注发 /flylab/annotations (组名 "yolo")
///   4. 面板数据: {"src":"detect", ...} 发 /flylab/algo_info (~30Hz 限频,
///      摘要 = 检出数 + 前 3 目标 [按置信度降序] 的类别/位置/尺寸/框占比)
///
/// 模型默认取 share/flylab_vision/models/detect/yolo26s.onnx
/// (CMakeLists 安装), 可用 model 参数覆盖。
///
/// 运行:
///   ros2 run flylab_vision yolo_detector_node
///   ros2 run flylab_vision yolo_detector_node --ros-args
///       -p model:=/path/to/xx.onnx -p conf:=0.35 -p device:=cuda
#include "detect/yolo_detector.hpp"
#include "common/yolo_result_node.hpp"

namespace flylab_vision
{

class YoloDetectorNode final : public YoloResultNode<YoloDetection>
{
public:
  YoloDetectorNode()
  : YoloResultNode("yolo_detector_node",
      {"detect_start", "detect_stop", "yolo", "检测"}, "detect")
  {
    auto cfg = model_config<YoloConfig>("detect", "yolo26s.onnx");
    detector_ = load_yolo_model<YoloDetector>(get_logger(), cfg);
    log_ready("YOLO 检测");
  }

private:
  std::vector<YoloDetection> infer(const cv::Mat & bgr) override
  {
    return detector_->detect(bgr);
  }

  std::unique_ptr<YoloDetector> detector_;
};

}  // namespace flylab_vision

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<flylab_vision::YoloDetectorNode>();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
