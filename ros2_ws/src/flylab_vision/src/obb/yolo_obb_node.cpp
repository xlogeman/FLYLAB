// Copyright 2026 flylab
/// YOLO OBB (旋转框) 检测 ROS2 节点 —— 接入地面站视觉工具体系 (基类 common/yolo_result_node.hpp)。
///
/// 链路 (与 yolo_detector_node 相同, 话题名与 flylab_gcs/config.py 保持一致, 均可用参数覆盖):
///   1. 图像输入: 订阅地面站"当前显示的帧" /flylab/display/image_raw
///   2. 工具按钮: /flylab/vision_cmd 收 obb_start / obb_stop 启停
///   3. 画面叠加: 检测结果转 JSON 标注发 /flylab/annotations
///      (组名 "obb", 4 角点闭合多边形 + 类别置信度文字)
///   4. 面板数据: {"src":"obb", ...} 发 /flylab/algo_info (~30Hz 限频,
///      摘要 = 检出数 + 前 3 旋转框 [按置信度降序] 的类别/位置/尺寸/角度)
///
/// 模型默认取 share/flylab_vision/models/obb/yolo26s-obb.onnx
/// (CMakeLists 安装), 可用 model 参数覆盖; 默认输入边长 1024。
///
/// 运行:
///   ros2 run flylab_vision yolo_obb_node
///   ros2 run flylab_vision yolo_obb_node --ros-args
///       -p model:=/path/to/xx.onnx -p conf:=0.35 -p device:=cuda
#include "obb/yolo_obb.hpp"
#include "common/yolo_result_node.hpp"

namespace flylab_vision
{

class YoloObbNode final : public YoloResultNode<YoloObbDetection>
{
public:
  YoloObbNode()
  : YoloResultNode("yolo_obb_node", {"obb_start", "obb_stop", "obb", "OBB 检测"}, "obb")
  {
    auto cfg = model_config<YoloObbConfig>("obb", "yolo26s-obb.onnx", dota_names());
    detector_ = load_yolo_model<YoloObbDetector>(get_logger(), cfg);
    log_ready("YOLO OBB");
  }

private:
  std::vector<YoloObbDetection> infer(const cv::Mat & bgr) override
  {
    return detector_->detect(bgr);
  }

  std::unique_ptr<YoloObbDetector> detector_;
};

}  // namespace flylab_vision

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<flylab_vision::YoloObbNode>();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
