#pragma once

#include "common/yolo_session.hpp"

namespace flylab_vision
{
struct ReidConfig;

// One encoder per non-light tracker. Crops share the session input buffers.
class ReidEncoder
{
public:
  explicit ReidEncoder(const ReidConfig & cfg);
  std::vector<float> encode(const cv::Mat & bgr, const cv::Rect2f & box);
  bool cuda_active() const {return session_.cuda_active();}
  const std::string & cuda_error() const {return session_.cuda_error();}

private:
  yolo::Session session_;
};
}  // namespace flylab_vision
