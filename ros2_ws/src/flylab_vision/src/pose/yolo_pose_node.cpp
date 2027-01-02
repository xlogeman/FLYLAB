// Copyright 2026 flylab
/// YOLO Pose (人体关键点) 估计 ROS2 节点 —— 接入地面站视觉工具体系 (基类 common/yolo_result_node.hpp)。
///
/// 链路 (与 yolo_obb_node 相同, 话题名与 flylab_gcs/config.py 保持一致, 均可用参数覆盖):
///   1. 图像输入: 订阅地面站"当前显示的帧" /flylab/display/image_raw
///   2. 工具按钮: /flylab/vision_cmd 收 pose_start / pose_stop 启停
///   3. 画面叠加: 检测结果转 JSON 标注发 /flylab/annotations
///      (组名 "pose", 骨架连线 + 可见关键点; 框仅用于内部 NMS 不绘制)
///   4. 面板数据: {"src":"pose", "items":[...]} 发 /flylab/algo_info
///      (~30Hz 限频, 按置信度降序前 3 人体: 置信度/位置/尺寸/可见点)
///
/// 模型默认取 share/flylab_vision/models/pose/yolo26s-pose.onnx
/// (CMakeLists 安装), 可用 model 参数覆盖; 默认输入边长 640。
///
/// 运行:
///   ros2 run flylab_vision yolo_pose_node
///   ros2 run flylab_vision yolo_pose_node --ros-args
///       -p model:=/path/to/xx.onnx -p conf:=0.35 -p device:=cuda
#include <algorithm>
#include <numeric>
#include "pose/yolo_pose.hpp"
#include "common/yolo_result_node.hpp"

namespace flylab_vision
{

// 检测器已把低于 kpt_conf 的点置信度清零 (与画面绘制同阈值), 直接按非零计数
inline void write_panel_details(std::ostream & os, const YoloPoseDetection & d)
{
  const auto visible = std::count_if(d.kpt_conf.begin(), d.kpt_conf.end(),
    [](float confidence) {return confidence > 0.f;});
  os << ",\"kpts\":" << visible << ",\"kpts_total\":" << d.kpt_conf.size();
}

class YoloPoseNode final : public YoloResultNode<YoloPoseDetection>
{
public:
  YoloPoseNode()
  : YoloResultNode("yolo_pose_node", {"pose_start", "pose_stop", "pose", "姿态估计"}, "pose")
  {
    auto cfg = tracking_model_config<YoloPoseConfig>("pose", "yolo26s-pose.onnx");
    cfg.kpt_conf = static_cast<float>(declare_parameter<double>("kpt_conf", 0.5));
    detector_ = load_yolo_model<YoloPoseDetector>(get_logger(), cfg);
    log_ready("YOLO Pose");
  }

private:
  std::vector<YoloPoseDetection> infer(const cv::Mat & bgr) override
  {
    return detector_->detect(bgr);
  }

  std::string annotations(const std::vector<YoloPoseDetection> & visible) const override
  {
    // Pose NMS 输出即置信度降序, 直接按序编号 (1 起始, 与面板列序一致)
    std::vector<int> ranks(visible.size());
    std::iota(ranks.begin(), ranks.end(), 1);
    return to_annotations_json(visible, algo_group(), ranks);
  }

  std::unique_ptr<YoloPoseDetector> detector_;
};

}  // namespace flylab_vision

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<flylab_vision::YoloPoseNode>();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
