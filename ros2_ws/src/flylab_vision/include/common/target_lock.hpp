// Copyright 2026 flylab
#ifndef FLYLAB_VISION__COMMON__TARGET_LOCK_HPP_
#define FLYLAB_VISION__COMMON__TARGET_LOCK_HPP_

#include <algorithm>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include <cstdint>

namespace flylab_vision
{

/// 锁定目标的一帧快照 (update() 返回值, 只读使用)
template<class Detection>
struct TargetState
{
  bool has = false;      // 本帧有同类匹配实例
  int class_id = -1;     // 锁定类别 id (-1 = 未锁定)
  std::string name;      // 锁定类别名
  float conf = 0.f;      // 最近一次命中的实例置信度
  cv::Rect2f box;        // 最近命中框; 丢失时保持最后已知位置 (供标注/续跟)
  const Detection * det = nullptr;  // 本帧命中实例 (含 mask), 丢失 = nullptr
};

template<class Detection>
bool mask_hit(const Detection &, int, int) {return false;}

// 返回值仅在当前帧候选列表有效期间使用。掩膜命中优先，同级取最小框。
template<class Detection>
const Detection * target_at(const std::vector<Detection> & dets, int u, int v)
{
  const Detection * best = nullptr;
  bool best_mask = false;
  for (const auto & d : dets) {
    const bool mask = mask_hit(d, u, v);
    if (!mask && !d.box.contains(cv::Point2f(u, v))) {
      continue;
    }
    if (!best || (mask && !best_mask) ||
      (mask == best_mask && d.box.area() < best->box.area()))
    {
      best = &d;
      best_mask = mask;
    }
  }
  return best;
}

template<class Detection>
class TargetLock
{
public:
  bool select_at(const std::vector<Detection> & dets, int u, int v)
  {
    const auto * best = target_at(dets, u, v);
    return best && lock_instance(*best);
  }

  /// 框选锁定: 取与 roi IoU 最大的实例并锁定其类别 (预留接口, 当前
  /// 画面点选链路走 select_at)。
  /// @return 区内无实例 = false (不锁定, 直接框选重试)
  bool select(const std::vector<Detection> & dets, const cv::Rect2f & roi)
  {
    const Detection * best = nullptr;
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

  /// 逐帧关联: 在 dets 里找锁定类别的实例。
  /// 未锁定时原样返回空状态。丢失时保持锁定与最后已知框, det 置空。
  const TargetState<Detection> & update(const std::vector<Detection> & dets)
  {
    if (!locked()) {
      return state_;
    }
    // 第一优先: 与最后已知框重叠的同类实例取 IoU 最大者 (位置连续性)
    const Detection * best = nullptr;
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
      state_.name = best->name;
    } else {
      // 简化策略: 丢失不解除锁定, 类别重现即同一目标
      state_.has = false;
      state_.det = nullptr;
    }
    return state_;
  }

  /// 解除锁定 (换目标 / 停止算法)
  void reset() {state_ = TargetState<Detection>{};}

  bool locked() const {return state_.class_id >= 0;}
  const TargetState<Detection> & state() const {return state_;}

private:
  /// 锁定实例 (select/select_at 公共收尾)
  bool lock_instance(const Detection & d)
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

  TargetState<Detection> state_;
};

}  // namespace flylab_vision

#endif  // FLYLAB_VISION__COMMON__TARGET_LOCK_HPP_
