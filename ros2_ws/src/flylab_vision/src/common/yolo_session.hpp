#pragma once

#include <array>
#include <memory>
#include <string>
#include <vector>
#include <onnxruntime_cxx_api.h>
#include <opencv2/core.hpp>

namespace flylab_vision::yolo
{
struct Layout
{
  int channels = 0;
  int anchors = 0;
  bool channel_major = true;
};

Layout layout_of(const std::vector<int64_t> & shape);

enum class ResizeMode {Letterbox, Stretch};

// One set of buffers per model. Never share a session across inference threads.
struct Input
{
  cv::Mat canvas, blob;
  float scale = 1.f;
  int pad_x = 0, pad_y = 0;
  void prepare(const cv::Mat & bgr, int size, ResizeMode mode = ResizeMode::Letterbox);
};

class Session
{
public:
  Session(const char * name, const std::string & path, int size, bool cuda, size_t outputs,
    ResizeMode mode = ResizeMode::Letterbox);
  std::vector<Ort::Value> run(const cv::Mat & bgr);
  std::vector<Ort::Value> warmup();
  const Input & input() const {return input_;}
  bool cuda_active() const {return cuda_ok_;}
  const std::string & cuda_error() const {return cuda_err_;}

private:
  Ort::Env env_;
  std::unique_ptr<Ort::Session> session_;
  Ort::MemoryInfo mem_{Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault)};
  std::string input_name_;
  std::array<std::string, 2> output_names_;
  size_t outputs_;
  int size_;
  ResizeMode mode_;
  bool cuda_ok_ = false;
  std::string cuda_err_;
  Input input_;
};
}  // namespace flylab_vision::yolo
