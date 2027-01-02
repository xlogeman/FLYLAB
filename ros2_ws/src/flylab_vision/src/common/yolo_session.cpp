#include "yolo_session.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <opencv2/imgproc.hpp>

namespace flylab_vision::yolo
{
// CUDA EP 的专用注册接口 (GPU 构建的 libonnxruntime 导出; 字符串版
// AppendExecutionProvider("CUDAExecutionProvider") 不认 CUDA, 会抛
// "Unknown provider name", 必须走这个 C 接口)
extern "C" OrtStatus * OrtSessionOptionsAppendExecutionProvider_CUDA(
  OrtSessionOptions * options, int device_id);

namespace
{
void letterbox_into(
  const cv::Mat & bgr, cv::Mat & canvas, int size,
  float & scale, int & pad_x, int & pad_y)
{
  const float r = std::min(size / (float)bgr.rows, size / (float)bgr.cols);
  const int nh = std::round(bgr.rows * r), nw = std::round(bgr.cols * r);
  pad_x = (size - nw) / 2;
  pad_y = (size - nh) / 2;
  scale = r;
  if (canvas.size() != cv::Size(size, size) || canvas.type() != CV_8UC3) {
    canvas.create(size, size, CV_8UC3);
  }
  canvas.setTo(cv::Scalar(114, 114, 114));
  cv::resize(bgr, canvas(cv::Rect(pad_x, pad_y, nw, nh)),
             cv::Size(nw, nh), 0, 0, cv::INTER_LINEAR);
}

void make_blob_into(const cv::Mat & canvas, cv::Mat & blob)
{
  const int size = canvas.rows;
  const int plane = size * size;
  if (blob.total() != static_cast<size_t>(3) * plane || blob.type() != CV_32F) {
    blob.create(1, 3 * plane, CV_32F);
  }
  float * base = blob.ptr<float>();
  for (int y = 0; y < size; ++y) {
    const uchar * row = canvas.ptr<uchar>(y);
    float * dr = base + static_cast<size_t>(y) * size;
    float * dg = dr + plane;
    float * db = dg + plane;
    for (int x = 0; x < size; ++x) {
      dr[x] = row[3 * x + 2] * (1.f / 255.f);   // R (BGR -> RGB)
      dg[x] = row[3 * x + 1] * (1.f / 255.f);   // G
      db[x] = row[3 * x + 0] * (1.f / 255.f);   // B
    }
  }
}

}  // namespace

Layout layout_of(const std::vector<int64_t> & shape)
{
  std::vector<int64_t> s = shape;
  while (s.size() > 2 && s.front() == 1) {
    s.erase(s.begin());
  }
  while (s.size() > 2 && s.back() == 1) {
    s.pop_back();
  }
  if (s.size() != 2) {
    return {};
  }
  Layout lay;
  // 当前模型的通道数（4 个框坐标、类别及可选掩码系数）小于 anchor 数。
  lay.channel_major = s[0] < s[1];
  lay.channels = static_cast<int>(lay.channel_major ? s[0] : s[1]);
  lay.anchors = static_cast<int>(lay.channel_major ? s[1] : s[0]);
  return lay;
}

void Input::prepare(const cv::Mat & bgr, int size, ResizeMode mode)
{
  if (mode == ResizeMode::Stretch) {
    // ReID has no boxes to map back. Do not retain geometry from a previous letterbox.
    scale = 1.f;
    pad_x = pad_y = 0;
    cv::resize(bgr, canvas, cv::Size(size, size), 0, 0, cv::INTER_LINEAR);
  } else {
    letterbox_into(bgr, canvas, size, scale, pad_x, pad_y);
  }
  make_blob_into(canvas, blob);
}

Session::Session(
  const char * name, const std::string & path, int size, bool cuda, size_t outputs,
  ResizeMode mode)
: env_(ORT_LOGGING_LEVEL_WARNING, name), outputs_(outputs), size_(size), mode_(mode)
{
  if (path.empty() || size <= 0 || outputs == 0 || outputs > output_names_.size()) {
    throw std::invalid_argument(std::string(name) + ": invalid model path, size or output count");
  }
  Ort::SessionOptions opts;
  opts.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
  if (cuda) {
    if (auto * status = OrtSessionOptionsAppendExecutionProvider_CUDA(opts, 0)) {
      cuda_err_ = Ort::GetApi().GetErrorMessage(status);
      Ort::GetApi().ReleaseStatus(status);
    } else {
      cuda_ok_ = true;
    }
  }
  session_ = std::make_unique<Ort::Session>(env_, path.c_str(), opts);
  Ort::AllocatorWithDefaultOptions alloc;
  input_name_ = session_->GetInputNameAllocated(0, alloc).get();
  for (size_t i = 0; i < outputs_; ++i) {
    output_names_[i] = session_->GetOutputNameAllocated(i, alloc).get();
  }
}

std::vector<Ort::Value> Session::run(const cv::Mat & bgr)
{
  input_.prepare(bgr, size_, mode_);
  const std::array<int64_t, 4> shape{1, 3, size_, size_};
  auto tensor = Ort::Value::CreateTensor<float>(
    mem_, input_.blob.ptr<float>(), input_.blob.total(), shape.data(), shape.size());
  const char * input_names[] = {input_name_.c_str()};
  const char * names[] = {output_names_[0].c_str(), output_names_[1].c_str()};
  return session_->Run(Ort::RunOptions{nullptr}, input_names, &tensor, 1, names, outputs_);
}

std::vector<Ort::Value> Session::warmup()
{
  return run(cv::Mat(size_, size_, CV_8UC3, cv::Scalar::all(114)));
}
}  // namespace flylab_vision::yolo
