// Copyright 2026 flylab
/// YOLO 目标检测器实现 —— onnxruntime 推理 + 解码 + NMS + 地面站标注 JSON。
///
/// 模型: Ultralytics ONNX 标准导出 (models/detect/yolo26s.onnx)
///   输入  1x3x640x640 (RGB, /255, letterbox)
///   输出  1x84x8400: 前 4 通道 = cx/cy/w/h (letterbox 输入坐标系, 像素),
///         后 80 通道 = 各类分数; 兼容 1x8400x84 anchor-major 布局
///
/// 为什么用 onnxruntime 而不是 OpenCV DNN: 系统 OpenCV 4.5.x 的 DNN
/// 解析不了 yolo26 attention 里的动态 Split 节点 (已实测), python 侧
/// pip OpenCV 5.0 虽然支持但 C++ 侧不能依赖。库随包发布在
/// thirdparty/onnxruntime/, 安装时拷到 lib/ 由 rpath 解析。
#include "detect/yolo_detector.hpp"

#include <algorithm>
#include <iomanip>
#include "../common/yolo_decode.hpp"
#include <sstream>
#include <stdexcept>
#include <vector>

#include <opencv2/imgproc.hpp>

namespace flylab_vision
{

namespace
{

/// COCO 80 类
const std::vector<std::string> kCocoNames = {
  "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train",
  "truck", "boat", "traffic light", "fire hydrant", "stop sign",
  "parking meter", "bench", "bird", "cat", "dog", "horse", "sheep", "cow",
  "elephant", "bear", "zebra", "giraffe", "backpack", "umbrella", "handbag",
  "tie", "suitcase", "frisbee", "skis", "snowboard", "sports ball", "kite",
  "baseball bat", "baseball glove", "skateboard", "surfboard",
  "tennis racket", "bottle", "wine glass", "cup", "fork", "knife", "spoon",
  "bowl", "banana", "apple", "sandwich", "orange", "broccoli", "carrot",
  "hot dog", "pizza", "donut", "cake", "chair", "couch", "potted plant",
  "bed", "dining table", "toilet", "tv", "laptop", "mouse", "remote",
  "keyboard", "cell phone", "microwave", "oven", "toaster", "sink",
  "refrigerator", "book", "clock", "vase", "scissors", "teddy bear",
  "hair drier", "toothbrush"};

std::string num(double v, int prec = 1)
{
  std::ostringstream os;
  os << std::fixed << std::setprecision(prec) << v;
  return os.str();
}

}  // namespace

const std::vector<std::string> & coco_names()
{
  return kCocoNames;
}

cv::Scalar class_color(int class_id)
{
  // 色环按 37 取模错开相邻类别, HSV->BGR 得到饱和度较高的可辨识颜色
  const int hue = (class_id * 37) % 180;
  cv::Mat hsv(1, 1, CV_8UC3), bgr;
  hsv.at<cv::Vec3b>(0, 0) = cv::Vec3b(static_cast<uchar>(hue), 235, 255);
  cv::cvtColor(hsv, bgr, cv::COLOR_HSV2BGR);
  const cv::Vec3b v = bgr.at<cv::Vec3b>(0, 0);
  return cv::Scalar(v[0], v[1], v[2]);
}

/// pimpl: onnxruntime 对象全部藏在实现里, 头文件不暴露其依赖
struct YoloDetector::Impl
{
  explicit Impl(const YoloConfig & cfg)
  : session("yolo_detector", cfg.model_path, cfg.input_size, cfg.use_cuda, 1) {}

  yolo::Session session;
  yolo::Layout layout;
};

YoloDetector::YoloDetector(const YoloConfig & config)
: impl_(std::make_unique<Impl>(config)), config_(config)
{
  auto outs = impl_->session.warmup();
  impl_->layout = yolo::layout_of(
    outs[0].GetTensorTypeAndShapeInfo().GetShape());
  if (impl_->layout.channels < 6) {
    throw std::runtime_error("YoloDetector: 不支持的输出布局");
  }
}

YoloDetector::~YoloDetector() = default;

bool YoloDetector::cuda_active() const
{
  return impl_->session.cuda_active();
}

std::string YoloDetector::cuda_error() const
{
  return impl_->session.cuda_error();
}

std::vector<YoloDetection> YoloDetector::detect(const cv::Mat & bgr)
{
  if (bgr.empty()) {
    return {};
  }
  auto outs = impl_->session.run(bgr);
  const auto & input = impl_->session.input();
  const yolo::Predictions predictions{outs[0].GetTensorData<float>(), impl_->layout};
  const auto kept = predictions.decode(
    input, bgr.size(), config_.conf_thres, config_.iou_thres, config_.class_filter);
  std::vector<YoloDetection> results;
  results.reserve(kept.size());
  for (const auto & c : kept) {
    const auto name = static_cast<size_t>(c.cls) < kCocoNames.size() ?
      kCocoNames[c.cls] : std::to_string(c.cls);
    results.push_back({c.box, c.cls, name, c.conf});
  }
  return results;
}

std::string to_annotations_json(
  const std::vector<YoloDetection> & results, const std::string & algo)
{
  std::ostringstream os;
  os << "{\"algo\":\"" << algo << "\",\"items\":[";
  for (size_t i = 0; i < results.size(); ++i) {
    const auto & d = results[i];
    if (i > 0) {
      os << ",";
    }
    const cv::Scalar c = class_color(d.class_id);
    os << "{\"type\":\"bbox\",\"box\":[" << num(d.box.x) << ","
       << num(d.box.y) << "," << num(d.box.width) << ","
       << num(d.box.height) << "],"
       << "\"label\":\"" << d.name << " " << num(d.conf, 2) << "\","
       << "\"color\":[" << static_cast<int>(c[0]) << ","
       << static_cast<int>(c[1]) << "," << static_cast<int>(c[2]) << "]}";
  }
  os << "]}";
  return os.str();
}

}  // namespace flylab_vision
