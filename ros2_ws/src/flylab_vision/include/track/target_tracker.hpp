#pragma once

#include <ostream>
#include <string_view>
#include "detect/yolo_detector.hpp"
#include "track/track_metrics.hpp"

namespace flylab_vision
{
// Selection persists across LOST/SEARCH. A pending ROI alone is not a lock.
struct TrackingStatus
{
  bool selected;
  std::string_view phase;
};

inline std::ostream & operator<<(std::ostream & out, const TrackingStatus & status)
{
  return out << "\"sel\":" << (status.selected ? 1 : 0)
             << ",\"track_state\":\"" << status.phase << "\"";
}

/// 单帧跟踪状态
struct TrackState
{
  bool searching = false;
  int missed = 0;
  bool has = false;              // 本帧锁定到目标 (box/sim 有效)
  bool lost = false;             // 追踪中但本帧无匹配 (box = 最后已知位置)
  cv::Rect2f box;                // 目标框 (原图像素)
  int detection_index = -1;      // 本帧输入候选的索引，保留对应实例掩膜
  float sim = 0.f;  // ReID 余弦相似度或 ORTrack 响应峰值
  std::string name;              // 匹配检测的类别名
  float conf = 0.f;              // 匹配检测的置信度
  const char * phase() const
  {
    if (has) {return "TRACK";}
    if (searching) {return "SEARCH";}
    return lost ? "LOST" : "IDLE";
  }
};


// 每个算法实例独占推理资源。候选和结果索引只属于当前帧。
// tracking() 表示已选定目标，遇到丢失时仍为真；has 才表示有本帧观测。
class ITargetTracker
{
public:
  virtual ~ITargetTracker() = default;
  virtual bool set_target(const cv::Mat &, const cv::Rect2f &, int class_id = -1) = 0;
  virtual TrackState update(const cv::Mat &, const std::vector<YoloDetection> &) = 0;
  virtual void reset() = 0;
  virtual bool tracking() const = 0;
  virtual bool cuda_active() const = 0;
  virtual std::string cuda_error() const = 0;
  virtual void set_profile(TrackProfile) {}  // 仅检测关联策略使用
  void begin_frame() {metrics_ = {};}
  const TrackMetrics & metrics() const {return metrics_;}

  bool select_detection(const cv::Mat & frame, const YoloDetection & d)
  {
    return set_target(frame, d.box, d.class_id);
  }

protected:
  TrackMetrics metrics_;
};
}  // namespace flylab_vision
