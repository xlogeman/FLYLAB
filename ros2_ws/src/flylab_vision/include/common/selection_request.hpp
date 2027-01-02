#pragma once

#include <utility>
#include <optional>
#include <string>
#include "common/selection_message.hpp"

namespace flylab_vision
{
// 由 DisplayVisionNode 的生命周期锁保护，停止和消费请求互斥。
class SelectionRequest
{
public:
  struct Pending
  {
    std::optional<cv::Rect2f> roi;  // 无值表示保持，空框表示清除
    bool begin = false;
    std::optional<cv::Point> point;
    bool cancel = false;
  };

  bool submit_roi(const std::string & data, double min_side)
  {
    const auto msg = parse_selection(data);
    if (!msg) {return false;}
    Pending next;
    if (const auto * box = std::get_if<cv::Rect2f>(&*msg)) {
      if (box->width < min_side || box->height < min_side) {return false;}
      next.roi = *box;
      next.begin = true;
    } else if (std::holds_alternative<SelectionReset>(*msg)) {
      next.roi = cv::Rect2f{};
    } else {
      return false;
    }
    if (next.begin) {
      pending_ = next;
    } else {
      // Clearing the retained ROI must not swallow a click or cancellation.
      pending_.roi = next.roi;
      pending_.begin = false;
    }
    return true;
  }

  // Last valid selection received before the frame wins across both topics.
  bool submit_selection(const std::string & data)
  {
    const auto msg = parse_selection(data);
    if (!msg || std::holds_alternative<cv::Rect2f>(*msg)) {return false;}
    pending_ = {};
    if (const auto * point = std::get_if<cv::Point>(&*msg)) {pending_.point = *point;}
    else {pending_.cancel = true;}
    return true;
  }

  // Compatibility with clients that explicitly retry a pending ROI.
  void begin()
  {
    if (!pending_.point && !pending_.cancel) {pending_.begin = true;}
  }

  Pending consume() {return std::exchange(pending_, Pending{});}

private:
  Pending pending_;
};
}  // namespace flylab_vision
