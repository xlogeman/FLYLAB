#pragma once

#include <mutex>
#include <optional>
#include <string>
#include "common/selection_message.hpp"

namespace flylab_vision
{
// ROS 回调写入最新请求，帧线程一次取走框和开始标志。清除框选不取消正在追踪的目标。
class TrackRequest
{
public:
  struct Pending
  {
    std::optional<cv::Rect2f> roi;  // 无值表示保持，空框表示清除
    bool begin = false;
  };

  bool submit(const std::string & data, double min_side)
  {
    const auto msg = parse_selection(data);
    if (!msg) {return false;}
    Pending next;
    if (const auto * box = std::get_if<cv::Rect2f>(&*msg)) {
      if (box->width < min_side || box->height < min_side) {return false;}
      next = {*box, true};
    } else if (std::holds_alternative<SelectionReset>(*msg)) {
      next = {cv::Rect2f{}, false};
    } else {
      return false;
    }
    std::lock_guard<std::mutex> guard(mutex_);
    pending_ = next;
    return true;
  }

  void begin()
  {
    std::lock_guard<std::mutex> guard(mutex_);
    pending_.begin = true;
  }

  Pending consume()
  {
    std::lock_guard<std::mutex> guard(mutex_);
    const auto result = pending_;
    pending_ = {};
    return result;
  }

private:
  std::mutex mutex_;
  Pending pending_;
};
}  // namespace flylab_vision
