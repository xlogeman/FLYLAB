#pragma once
#include "track/ortrack.hpp"
#include "track/yolo_tracker.hpp"

namespace flylab_vision
{
// 由调用端决定加载时机，返回独占实例，不在节点间共享目标状态。
inline std::unique_ptr<ITargetTracker> make_tracker(
  const ReidConfig & config, const TrackParams & params)
{
  return std::make_unique<YoloTracker>(config, params);
}

inline std::unique_ptr<ITargetTracker> make_tracker(const ORTrackConfig & config)
{
  return std::make_unique<ORTracker>(config);
}
}  // namespace flylab_vision
