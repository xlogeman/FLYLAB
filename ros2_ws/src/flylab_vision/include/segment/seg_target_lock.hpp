// Copyright 2026 flylab
#ifndef FLYLAB_VISION__SEGMENT__SEG_TARGET_LOCK_HPP_
#define FLYLAB_VISION__SEGMENT__SEG_TARGET_LOCK_HPP_

#include <algorithm>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "segment/yolo_segment.hpp"

namespace flylab_vision
{

/// 锁定目标的一帧快照 (update() 返回值, 只读使用)
struct SegTargetState
{
  bool has = false;      // 本帧有同类匹配实例
  int class_id = -1;     // 锁定类别 id (-1 = 未锁定)
  std::string name;      // 锁定类别名
  float conf = 0.f;      // 最近一次命中的实例置信度
  cv::Rect2f box;        // 最近命中框; 丢失时保持最后已知位置 (供标注/续跟)
  const YoloSegmentDetection * det = nullptr;  // 本帧命中实例 (含 mask), 丢失 = nullptr
};

/// 分割实例选择 + 简化目标关联 (纯算法, 无 ROS 依赖), 分割目标追踪链路的
/// 可复用核心 —— 首个用户是 yolo_segment_node 的画面点选锁定, UAST mask
/// 输入链等下游按同样方式接入。
///
/// 职责边界 (三件事, 通信/推理都不在本层):
///   1. 实例选择: select_at() 画面点选 (命中掩码/框的实例取框面积最小者),
///      select() 框选 roi (IoU 最大者, 预留接口)。区内无实例不锁定 (mask
///      输出必须有真实分割实例, 不做框选区域兜底)。
///   2. 目标关联 update(): 简化策略 —— 假设画面中锁定类别仅一个目标,
///      本帧该类别的实例即同一目标; 与最后已知框有重叠时取 IoU 最大者,
///      全无重叠 (大幅位移/重现) 时按同类最高置信度兜底; 短暂丢失不
///      解除锁定, 类别重现自动续跟。多目标场景后续再引入位置门限/ReID。
///   3. mask 输出: update() 命中时 state().det->mask 即该实例原图尺寸
///      二值掩码 (8U, 255/0), 调用方直接转 sensor_msgs/Image 发布。
///
/// 单线程使用 (与推理同帧上下文, 禁止跨线程并发调用)。
class SegTargetTracker
{
public:
  /// 点选锁定: 命中点击点 (u,v) 的实例中取框面积最小者 (点选语义 =
  /// 命中处选更近/更小的目标), 锁定其类别。判定次序: 掩码像素命中
  /// (点在轮廓内部) 优先, 退化到检测框包含点。无命中返回 false。
  bool select_at(
    const std::vector<YoloSegmentDetection> & dets, int u, int v)
  {
    const YoloSegmentDetection * best = nullptr;
    float best_area = 0.f;
    for (const auto & d : dets) {
      const bool in_mask = !d.mask.empty() &&
        v >= 0 && v < d.mask.rows && u >= 0 && u < d.mask.cols &&
        d.mask.at<uint8_t>(v, u) != 0;
      const bool in_box = u >= d.box.x && u < d.box.x + d.box.width &&
        v >= d.box.y && v < d.box.y + d.box.height;
      if (!in_mask && !in_box) {
        continue;
      }
      const float area = d.box.area();
      if (best == nullptr || area < best_area) {
        best_area = area;
        best = &d;
      }
    }
    return best != nullptr && lock_instance(*best);
  }

  /// 框选锁定: 取与 roi IoU 最大的实例并锁定其类别 (预留接口, 当前
  /// 画面点选链路走 select_at)。
  /// @return 区内无实例 = false (不锁定, 直接框选重试)
  bool select(const std::vector<YoloSegmentDetection> & dets, const cv::Rect2f & roi)
  {
    const YoloSegmentDetection * best = nullptr;
    float best_iou = 0.f;
    for (const auto & d : dets) {
      const float v = iou(roi, d.box);
      if (v > best_iou) {
        best_iou = v;
        best = &d;
      }
    }
    return best != nullptr && lock_instance(*best);
  }

  /// 逐帧关联: 在 dets 里找锁定类别的实例 (简化策略见类注)。
  /// 未锁定时原样返回空状态。丢失时保持锁定与最后已知框, det 置空。
  const SegTargetState & update(const std::vector<YoloSegmentDetection> & dets)
  {
    if (!locked()) {
      return state_;
    }
    // 第一优先: 与最后已知框重叠的同类实例取 IoU 最大者 (位置连续性)
    const YoloSegmentDetection * best = nullptr;
    float best_iou = 0.f;
    for (const auto & d : dets) {
      if (d.class_id != state_.class_id) {
        continue;
      }
      const float v = iou(state_.box, d.box);
      if (v > best_iou) {
        best_iou = v;
        best = &d;
      }
    }
    // 兜底: 全无重叠 (目标大幅位移 / 丢失后重现) 取同类最高置信度
    if (best == nullptr) {
      float best_conf = 0.f;
      for (const auto & d : dets) {
        if (d.class_id == state_.class_id && d.conf > best_conf) {
          best_conf = d.conf;
          best = &d;
        }
      }
    }
    if (best != nullptr) {
      state_.has = true;
      state_.conf = best->conf;
      state_.box = best->box;
      state_.det = best;
    } else {
      // 简化策略: 丢失不解除锁定, 类别重现即同一目标
      state_.has = false;
      state_.det = nullptr;
    }
    return state_;
  }

  /// 解除锁定 (换目标 / 停止算法)
  void reset() {state_ = SegTargetState{};}

  bool locked() const {return state_.class_id >= 0;}
  const SegTargetState & state() const {return state_;}

private:
  /// 锁定实例 (select/select_at 公共收尾)
  bool lock_instance(const YoloSegmentDetection & d)
  {
    state_.has = true;
    state_.class_id = d.class_id;
    state_.name = d.name;
    state_.conf = d.conf;
    state_.box = d.box;
    state_.det = &d;
    return true;
  }

  static float iou(const cv::Rect2f & a, const cv::Rect2f & b)
  {
    const float inter_w =
      std::min(a.x + a.width, b.x + b.width) - std::max(a.x, b.x);
    const float inter_h =
      std::min(a.y + a.height, b.y + b.height) - std::max(a.y, b.y);
    if (inter_w <= 0.f || inter_h <= 0.f) {
      return 0.f;
    }
    const float inter = inter_w * inter_h;
    return inter / (a.area() + b.area() - inter);
  }

  SegTargetState state_;
};

}  // namespace flylab_vision

#endif  // FLYLAB_VISION__SEGMENT__SEG_TARGET_LOCK_HPP_
