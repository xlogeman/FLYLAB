// Copyright 2026 flylab
/// YOLO 实例分割器实现 —— onnxruntime 推理 + 解码 + NMS + 掩码还原。
///
/// 模型: Ultralytics 分割 ONNX 标准导出 (models/segment/yolo26s-seg.onnx)
///   输入   1x3x640x640 (RGB, /255, letterbox)
///   输出0  1x116x8400: 前 4 通道 = cx/cy/w/h (letterbox 输入坐标系, 像素),
///          中间 80 通道 = COCO 各类分数, 末尾 32 通道 = 掩码系数;
///          兼容 1x8400x116 anchor-major 布局
///   输出1  原型掩码 1x32x160x160
///
/// 掩码还原 (同 Ultralytics 后处理): mask = sigmoid(系数ᵀ · 原型) 得到
/// 160x160 全图概率, 按检测框裁剪 (掩码只保留框内区域), 上采样到原图
/// 框尺寸后按阈值二值化, 贴回原图尺寸的 0/255 掩码图。
///
/// 与 yolo_detector 的差异: 输出多一路原型掩码 + 32 个掩码系数通道,
/// 共用候选解码，分割保留浮点框 NMS，随后还原掩码。
#include "segment/yolo_segment.hpp"

#include <algorithm>
#include <cmath>
#include "../common/yolo_decode.hpp"
#include <stdexcept>
#include <utility>
#include <vector>

#include <opencv2/imgproc.hpp>

#include "common/yolo_labels.hpp"

namespace flylab_vision
{

/// pimpl: onnxruntime 对象全部藏在实现里, 头文件不暴露其依赖
struct YoloSegmentDetector::Impl
{
  explicit Impl(const YoloSegmentConfig & cfg)
  : session("yolo_segment", cfg.model_path, cfg.input_size, cfg.use_cuda, 2) {}

  yolo::Session session;
  yolo::Layout layout;
  int proto_c = 0;        // 原型掩码: 系数通道数 (32)
  int proto_h = 0;        // 原型掩码高 (输入边长 / 4)
  int proto_w = 0;        // 原型掩码宽
};

YoloSegmentDetector::YoloSegmentDetector(const YoloSegmentConfig & config)
: impl_(std::make_unique<Impl>(config)), config_(config)
{
  auto outs = impl_->session.warmup();
  impl_->layout = yolo::layout_of(
    outs[0].GetTensorTypeAndShapeInfo().GetShape());
  const auto proto_shape = outs[1].GetTensorTypeAndShapeInfo().GetShape();
  if (impl_->layout.channels < 7 || proto_shape.size() != 4) {   // 至少 4 坐标 + 1 类 + 2 系数
    throw std::runtime_error("YoloSegmentDetector: 不支持的输出布局");
  }
  impl_->proto_c = static_cast<int>(proto_shape[1]);
  impl_->proto_h = static_cast<int>(proto_shape[2]);
  impl_->proto_w = static_cast<int>(proto_shape[3]);
}

YoloSegmentDetector::~YoloSegmentDetector() = default;

bool YoloSegmentDetector::cuda_active() const
{
  return impl_->session.cuda_active();
}

std::string YoloSegmentDetector::cuda_error() const
{
  return impl_->session.cuda_error();
}

std::vector<YoloSegmentDetection> YoloSegmentDetector::segment(const cv::Mat & bgr)
{
  if (bgr.empty()) {
    return {};
  }
  auto outs = impl_->session.run(bgr);
  const auto & input = impl_->session.input();
  const int n_coef = impl_->proto_c;
  const yolo::Predictions predictions{outs[0].GetTensorData<float>(), impl_->layout, n_coef};
  const auto kept = predictions.decode(
    input, bgr.size(), config_.conf_thres, config_.iou_thres, config_.class_filter);
  if (kept.empty()) {return {};}
  const float * proto_data = outs[1].GetTensorData<float>();
  const int ph = impl_->proto_h, pw = impl_->proto_w;

  // 掩码还原: 系数 · 原型 -> sigmoid, 框内裁剪 -> 上采样 -> 二值化 -> 贴回原图
  // 原型掩码内存布局为通道优先 [32][ph][pw] (元素 (k,i,j) 在 k*ph*pw+i*pw+j),
  // 行主序 Mat(n_coef, ph*pw) 恰好逐元素对齐: 行 = 系数通道, 列 = 掩码像素
  const cv::Mat proto_2d(n_coef, ph * pw, CV_32F,
      const_cast<float *>(proto_data));
  std::vector<YoloSegmentDetection> results;
  results.reserve(kept.size());
  cv::Mat coef(1, n_coef, CV_32F);
  for (const auto & c : kept) {
    for (int k = 0; k < n_coef; ++k) {
      coef.ptr<float>()[k] = predictions.at(impl_->layout.channels - n_coef + k, c.anchor);
    }
    cv::Mat prob;                        // ph x pw 概率图 (未过 sigmoid)
    cv::gemm(coef, proto_2d, 1.f, cv::Mat(), 0.f, prob);   // 1 x (ph*pw)
    prob = prob.reshape(1, ph);          // 展平向量 -> ph x pw
    // 框内裁剪 (掩码空间), 掩码坐标 = letterbox 坐标 / 下采样比
    const float down_x = static_cast<float>(config_.input_size) / pw;
    const float down_y = static_cast<float>(config_.input_size) / ph;
    const int mx0 = std::clamp(static_cast<int>(std::floor(c.box_lb.x / down_x)), 0, pw - 1);
    const int my0 = std::clamp(static_cast<int>(std::floor(c.box_lb.y / down_y)), 0, ph - 1);
    const int mx1 = std::clamp(static_cast<int>(std::ceil((c.box_lb.x + c.box_lb.width) / down_x)),
      mx0 + 1, pw);
    const int my1 = std::clamp(static_cast<int>(std::ceil((c.box_lb.y + c.box_lb.height) / down_y)),
      my0 + 1, ph);
    cv::Mat crop = prob(cv::Rect(mx0, my0, mx1 - mx0, my1 - my0)).clone();
    cv::exp(-crop, crop);                // sigmoid: 1 / (1 + exp(-x))
    crop = 1.f / (1.f + crop);

    // 掩码空间框区域 -> 原图框区域 (宽高按原图框尺寸插值), 再二值化
    const cv::Rect region(cv::Point(cvRound(c.box.x), cvRound(c.box.y)),
      cv::Point(cvRound(c.box.br().x), cvRound(c.box.br().y)));
    if (region.empty()) {continue;}
    cv::Mat up;
    cv::resize(crop, up, region.size(), 0, 0, cv::INTER_LINEAR);
    cv::Mat mask = cv::Mat::zeros(bgr.size(), CV_8UC1);
    cv::Mat roi = mask(region);
    // threshold 输出与输入同深度 (32F), 先二值化再转 8U 写入掩码 ROI
    cv::Mat bin;
    cv::threshold(up, bin, config_.mask_thres, 255,
      cv::THRESH_BINARY);
    bin.convertTo(roi, CV_8UC1);

    results.push_back({c.box, mask, c.cls,
        yolo::class_name(c.cls, "class_"), c.conf});
  }
  return results;
}

}  // namespace flylab_vision
