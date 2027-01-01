#pragma once

#include <cmath>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <opencv2/core.hpp>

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
    if (data.find("\"reset\"") != std::string::npos) {
      std::lock_guard<std::mutex> guard(mutex_);
      pending_ = {cv::Rect2f{}, false};
      return true;
    }
    const auto key = data.find("\"roi\"");
    if (key == std::string::npos) {return false;}
    std::istringstream input(data.substr(key + 5));
    cv::Rect2f box;
    char colon, open, a, b, c, close;
    if (!(input >> colon >> open >> box.x >> a >> box.y >> b >> box.width >> c >>
      box.height >> close) || colon != ':' || open != '[' || close != ']' ||
      a != ',' || b != ',' || c != ',' ||
      !std::isfinite(box.x) || !std::isfinite(box.y) ||
      !std::isfinite(box.width) || !std::isfinite(box.height) ||
      box.width < min_side || box.height < min_side)
    {
      return false;
    }
    std::lock_guard<std::mutex> guard(mutex_);
    pending_ = {box, true};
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
