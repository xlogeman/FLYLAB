// Copyright 2026 flylab
#ifndef FLYLAB_VISION__YOLO_TRACKER_HPP_
#define FLYLAB_VISION__YOLO_TRACKER_HPP_

#include <memory>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "detect/yolo_detector.hpp"
#include "track/target_tracker.hpp"

namespace flylab_vision
{

/// ReID 嵌入模型配置 (models/track/yolo26s-reid.onnx, Ultralytics 导出)
struct ReidConfig
{
  std::string model_path;        // ONNX 模型路径
  int input_size = 448;          // 裁块缩放边长 (模型 metadata imgsz 448x448)
  bool use_cuda = false;         // onnxruntime 无 CUDA EP 时自动回退 CPU
};

/// 跟踪匹配参数
struct TrackParams
{
  float match_thres = 0.30f;     // 余弦相似度匹配阈值, 低于视为丢失
  float iou_gate = 0.10f;        // 预测框邻域门槛
  float recovery_thres = 0.65f;
  float ambiguity_margin = 0.06f;
  int search_after = 8;
  TrackProfile profile = standalone_profile;
  bool camera_motion = true;
  bool use_camera_motion() const
  {
    return camera_motion && profile_spec(profile).camera_motion;
  }
  int max_scan = 15;             // 全量兜底扫描时按置信度截断的候选数
};

/// 两框 IoU (float 域) —— 跟踪候选筛选与节点框选匹配共用
float box_iou(const cv::Rect2f & a, const cv::Rect2f & b);

/// 单目标跟踪器 —— 检测框 + ReID 外观匹配 (检测由 YoloDetector 负责,
/// 本类只做身份关联): 目标框裁块出 512 维嵌入向量, 逐帧在检测候选里找
/// 外观与运动一致的候选续跟。纯算法, 不含 ROS / 窗口显示; 单实例单线程使用。
class YoloTracker : public ITargetTracker
{
public:
  /// 模型加载/空跑校验失败抛 std::runtime_error
  YoloTracker(const ReidConfig & reid_cfg, const TrackParams & params = {});
  ~YoloTracker();

  void set_profile(TrackProfile profile) override;
  bool tracking() const override;

  /// 锁定目标: 从图内 box 裁块提取外观向量, 开始跟踪
  /// (区域越界/退化裁不出有效块时返回 false)
  bool set_target(const cv::Mat & bgr, const cv::Rect2f & box, int class_id = -1) override;

  /// 取消跟踪 (清外观向量, 回到未跟踪态)
  void reset() override;

  /// 逐帧更新: 在检测结果里续跟目标。
  /// 运动预测与外观联合匹配，局部失败时全局重搜。
  TrackState update(const cv::Mat & bgr, const std::vector<YoloDetection> & dets) override;

  /// CUDA EP 是否真正生效 (use_cuda=true 但注册失败时为 false, 已回退 CPU)
  bool cuda_active() const override;
  /// CUDA EP 注册失败原因 (成功/未启用为空)
  std::string cuda_error() const override;

private:
  struct Impl;
  struct Association;
  cv::Rect2f predict(const cv::Mat & bgr);
  Association associate(
    const cv::Mat & bgr, const std::vector<YoloDetection> & dets, const cv::Rect2f & prediction);
  TrackState record_miss(float similarity);
  TrackState accept_match(const cv::Mat & bgr, const YoloDetection & d, Association & match);
  /// 裁块 -> ReID 推理 -> L2 归一化嵌入向量 (越界/退化裁块返回空)
  std::vector<float> embed_crop(
    const cv::Mat & bgr, const cv::Rect2f & box) const;
  std::unique_ptr<Impl> impl_;   // pimpl: 隔离 onnxruntime 依赖
  TrackParams params_;
};

}  // namespace flylab_vision

#endif  // FLYLAB_VISION__YOLO_TRACKER_HPP_
