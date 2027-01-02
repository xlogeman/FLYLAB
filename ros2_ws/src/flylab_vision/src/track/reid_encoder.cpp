// Copyright 2026 flylab
#include "reid_encoder.hpp"

#include <cmath>
#include <stdexcept>
#include "track/yolo_tracker.hpp"

namespace flylab_vision
{
// YOLO26s ReID: directly resize the crop to RGB 448x448, then normalize the
// embedding. The output dimension is determined by the supplied model.
ReidEncoder::ReidEncoder(const ReidConfig & cfg)
: session_("yolo_tracker", cfg.model_path, cfg.input_size, cfg.use_cuda, 1,
    yolo::ResizeMode::Stretch)
{
  const cv::Mat probe(cfg.input_size, cfg.input_size, CV_8UC3, cv::Scalar::all(114));
  const float side = static_cast<float>(cfg.input_size);
  if (encode(probe, {0, 0, side, side}).empty()) {
    throw std::runtime_error("YoloTracker: ReID 模型空跑失败");
  }
}

std::vector<float> ReidEncoder::encode(const cv::Mat & bgr, const cv::Rect2f & boxf)
{
  cv::Rect2f clipped =
    boxf & cv::Rect2f(0, 0, static_cast<float>(bgr.cols), static_cast<float>(bgr.rows));
  cv::Rect box(
    cvRound(clipped.x), cvRound(clipped.y),
    cvRound(clipped.width), cvRound(clipped.height));
  box &= cv::Rect(0, 0, bgr.cols, bgr.rows);
  if (box.width < 2 || box.height < 2) {
    return {};
  }
  auto outs = session_.run(bgr(box));
  const auto info = outs[0].GetTensorTypeAndShapeInfo();
  if (info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT) {
    throw std::runtime_error("ReID output must be a float tensor");
  }
  const size_t dim = info.GetElementCount();
  if (!dim) {return {};}
  const float * data = outs[0].GetTensorData<float>();
  std::vector<float> emb(data, data + dim);
  float norm = 0.f;
  for (const float v : emb) {
    norm += v * v;
  }
  norm = std::sqrt(norm);
  if (norm > 1e-6f) {
    for (float & v : emb) {
      v /= norm;
    }
  }
  return emb;
}

}  // namespace flylab_vision
