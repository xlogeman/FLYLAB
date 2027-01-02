#pragma once

#include <cstddef>
#include <string>
#include <vector>
#include <opencv2/core.hpp>

namespace flylab_vision
{
template<class Detection>
const cv::Rect2f & tracking_box(const Detection & d) {return d.box;}

// 只借用当前帧的候选字段。掩膜等附加数据留在源数组中。
struct TrackCandidate
{
  const cv::Rect2f & box;
  int class_id;
  const std::string & name;
  float conf;
};

// 只读视图，索引与源数组一一对应。更新期间源数组不得销毁或重新分配。
class TrackCandidates
{
public:
  TrackCandidates() = default;

  template<class Detection>
  TrackCandidates(const std::vector<Detection> & source)
  : data_(source.data()), size_(source.size()),
    read_([](const void * data, std::size_t index) -> TrackCandidate {
      const auto & d = static_cast<const Detection *>(data)[index];
      return {tracking_box(d), d.class_id, d.name, d.conf};
    }) {}

  template<class Detection>
  TrackCandidates(const std::vector<Detection> &&) = delete;

  std::size_t size() const {return size_;}
  TrackCandidate operator[](std::size_t index) const {return read_(data_, index);}

private:
  const void * data_ = nullptr;
  std::size_t size_ = 0;
  TrackCandidate (*read_)(const void *, std::size_t) = nullptr;
};
}  // namespace flylab_vision
