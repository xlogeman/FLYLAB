// Copyright 2026 flylab
/// 单目标跟踪器实现 —— ReID 裁块嵌入 + 余弦相似度身份匹配。
///
/// 外观模型: models/track/yolo26s-reid.onnx (Ultralytics YOLO26s-reid,
/// MSMT17 行人重识别训练, 通用外观嵌入)
///   输入  1x3x448x448 (RGB, /255, 裁块直接缩放 —— ReID/分类预处理,
///         不做 letterbox)
///   输出  1x512, L2 归一化后即外观向量, 余弦相似度 = 点积
///
/// 为什么用 onnxruntime: 同 YoloDetector (系统 OpenCV 4.5.x DNN 解析不了
/// yolo26 attention 的动态 Split 节点), 库随包发布在 thirdparty/onnxruntime/。
#include "track/yolo_tracker.hpp"

#include <algorithm>
#include <array>
#include <numeric>
#include <deque>
#include "target_motion.hpp"
#include <cmath>
#include <stdexcept>

#include <onnxruntime_cxx_api.h>
#include <opencv2/imgproc.hpp>

namespace flylab_vision
{

// CUDA EP 的专用注册接口 (同 common/yolo_session.cpp, 字符串版接口不认 CUDA)
extern "C" OrtStatus * OrtSessionOptionsAppendExecutionProvider_CUDA(
  OrtSessionOptions * options, int device_id);

float box_iou(const cv::Rect2f & a, const cv::Rect2f & b)
{
  const float inter_w =
    std::min(a.x + a.width, b.x + b.width) - std::max(a.x, b.x);
  const float inter_h =
    std::min(a.y + a.height, b.y + b.height) - std::max(a.y, b.y);
  if (inter_w <= 0.f || inter_h <= 0.f) {
    return 0.f;
  }
  const float inter = inter_w * inter_h;
  return inter / (a.area() + b.area() - inter);
}

/// pimpl: onnxruntime 对象与跟踪状态全部藏在实现里
struct YoloTracker::Impl
{
  Ort::Env env{ORT_LOGGING_LEVEL_WARNING, "yolo_tracker"};
  std::unique_ptr<Ort::Session> session;
  Ort::MemoryInfo mem{Ort::MemoryInfo::CreateCpu(
      OrtArenaAllocator, OrtMemTypeDefault)};
  std::string input_name, output_name;
  int size = 448;         // 裁块输入边长 (构造时按 ReidConfig 定)
  cv::Mat canvas;         // 裁块缩放画布 (embed 每次复用)
  cv::Mat blob;           // NCHW float 输入 (448 下 ~2.4MB, 首次分配后重写)
  bool cuda_ok = false;
  std::string cuda_err;

  // 跟踪状态
  std::vector<float> target;   // 目标外观向量 (L2 归一化), 空 = 未跟踪
  cv::Rect2f box;              // 目标框 (原图像素, 最后已知位置)
  TargetMotion motion;
  std::deque<std::vector<float>> gallery;
  int verified = 0, skipped = 0;
  bool restart_motion = false;
  int misses = 0, stable = 0, class_id = -1;
  bool tracking = false;
};

YoloTracker::YoloTracker(const ReidConfig & reid_cfg, const TrackParams & params)
: impl_(std::make_unique<Impl>()), params_(params)
{
  if (params.profile == TrackProfile::Light) {return;}
  if (reid_cfg.model_path.empty()) {
    throw std::runtime_error("YoloTracker: reid model_path 为空");
  }
  impl_->size = reid_cfg.input_size;
  Ort::SessionOptions opts;
  opts.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
  if (reid_cfg.use_cuda) {
    OrtStatus * st = OrtSessionOptionsAppendExecutionProvider_CUDA(opts, 0);
    if (st != nullptr) {
      impl_->cuda_err = Ort::GetApi().GetErrorMessage(st);
      Ort::GetApi().ReleaseStatus(st);
    } else {
      impl_->cuda_ok = true;
    }
  }
  impl_->session = std::make_unique<Ort::Session>(
    impl_->env, reid_cfg.model_path.c_str(), opts);
  {
    Ort::AllocatorWithDefaultOptions alloc;
    impl_->input_name = impl_->session->GetInputNameAllocated(0, alloc).get();
    impl_->output_name =
      impl_->session->GetOutputNameAllocated(0, alloc).get();
  }
  // 空跑确认模型可用并确定嵌入维度 (失败在此抛, 不拖到首帧)
  cv::Mat probe(impl_->size, impl_->size, CV_8UC3, cv::Scalar(114, 114, 114));
  const std::vector<float> emb = embed_crop(probe, cv::Rect2f(0, 0, static_cast<float>(impl_->size), static_cast<float>(impl_->size)));
  if (emb.empty()) {
    throw std::runtime_error("YoloTracker: ReID 模型空跑失败");
  }
}

YoloTracker::~YoloTracker() = default;

bool YoloTracker::tracking() const {return impl_->tracking;}

bool YoloTracker::cuda_active() const
{
  return impl_->cuda_ok;
}

std::string YoloTracker::cuda_error() const
{
  return impl_->cuda_err;
}

/// 裁块 -> 画布 (直接缩放, ReID 预处理不做 letterbox) -> NCHW RGB /255
/// blob -> 推理 -> L2 归一化嵌入; 裁块越界/退化返回空
std::vector<float> YoloTracker::embed_crop(
  const cv::Mat & bgr, const cv::Rect2f & boxf) const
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
  const int s = impl_->size;
  if (impl_->canvas.size() != cv::Size(s, s) || impl_->canvas.type() != CV_8UC3) {
    impl_->canvas.create(s, s, CV_8UC3);
  }
  cv::resize(bgr(box), impl_->canvas, cv::Size(s, s), 0, 0, cv::INTER_LINEAR);
  const size_t plane = static_cast<size_t>(s) * s;
  if (impl_->blob.total() != 3 * plane || impl_->blob.type() != CV_32F) {
    impl_->blob.create(1, static_cast<int>(3 * plane), CV_32F);
  }
  // 行级单次遍历手写平面化 (同 yolo_detector make_blob_into)
  float * base = impl_->blob.ptr<float>();
  for (int y = 0; y < s; ++y) {
    const uchar * row = impl_->canvas.ptr<uchar>(y);
    float * dr = base + static_cast<size_t>(y) * s;
    float * dg = dr + plane;
    float * db = dg + plane;
    for (int x = 0; x < s; ++x) {
      dr[x] = row[3 * x + 2] * (1.f / 255.f);   // R (BGR -> RGB)
      dg[x] = row[3 * x + 1] * (1.f / 255.f);   // G
      db[x] = row[3 * x + 0] * (1.f / 255.f);   // B
    }
  }
  const std::array<int64_t, 4> in_shape{1, 3, s, s};
  auto in = Ort::Value::CreateTensor<float>(
    impl_->mem, impl_->blob.ptr<float>(), impl_->blob.total(),
    in_shape.data(), in_shape.size());
  const char * in_names[] = {impl_->input_name.c_str()};
  const char * out_names[] = {impl_->output_name.c_str()};
  auto outs = impl_->session->Run(
    Ort::RunOptions{nullptr}, in_names, &in, 1, out_names, 1);
  const float * data = outs[0].GetTensorData<float>();
  const size_t dim = outs[0].GetTensorTypeAndShapeInfo().GetElementCount();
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

void YoloTracker::set_profile(TrackProfile profile)
{
  if (params_.profile == profile) {return;}
  if (profile != TrackProfile::Light && !impl_->session) {
    throw std::logic_error("ReID session required");
  }
  if (requires_reselection(params_.profile, profile)) {
    reset();
  }
  params_.profile = profile;
  impl_->restart_motion = true;
  impl_->verified = impl_->skipped = 0;
}

bool YoloTracker::set_target(const cv::Mat & bgr, const cv::Rect2f & box, int class_id)
{
  const bool light = params_.profile == TrackProfile::Light;
  const auto start = TrackClock::now();
  std::vector<float> emb;
  if (!light) {
    emb = embed_crop(bgr, box);
    if (emb.empty()) {return false;}
  } else if (bgr.empty() || box.width < 2 || box.height < 2) {
    return false;
  }
  reset();
  if (!light) {
    metrics_.reid_ms = elapsed_ms(start);
    metrics_.crops = 1;
  }
  impl_->class_id = class_id;
  impl_->motion.start(bgr, box, params_.use_camera_motion());
  impl_->target = emb;
  impl_->box = box;
  impl_->tracking = true;
  return true;
}

void YoloTracker::reset()
{
  metrics_ = {};
  impl_->verified = impl_->skipped = 0;
  impl_->restart_motion = false;
  impl_->gallery.clear();
  impl_->misses = impl_->stable = 0;
  impl_->class_id = -1;
  impl_->target.clear();
  impl_->tracking = false;
}

namespace
{
struct Candidates
{
  std::vector<int> local, remote;
};

Candidates collect_candidates(
  TrackCandidates dets, const cv::Rect2f & prediction,
  const TrackParams & params, int class_id, bool search)
{
  Candidates groups;
  for (size_t i = 0; i < dets.size(); ++i) {
    const auto & d = dets[i];
    if (class_id >= 0 && class_id != d.class_id) {continue;}
    const bool near = !search && box_iou(prediction, d.box) >= params.iou_gate;
    (near ? groups.local : groups.remote).push_back(static_cast<int>(i));
  }
  return groups;
}

// 内部关联策略。ROS 可调阈值由 TrackParams 提供。
namespace policy
{
constexpr float light_iou = 0.1f, recovery_iou = 0.3f;
constexpr float min_confidence = 0.6f, isolated_iou = 0.65f;
constexpr int verification_frames = 3, max_skips = 3;
constexpr float anchor_weight = 0.4f, peak_weight = 0.6f;
constexpr float appearance_weight = 0.72f, overlap_weight = 0.20f, shape_weight = 0.08f;
constexpr float stable_margin = 0.12f, min_anchor = 0.7f, redundant_similarity = 0.99f;
constexpr int gallery_interval = 5;
constexpr std::size_t gallery_capacity = 5;
}  // namespace policy

bool isolated_target(
  const Candidates & groups, TrackCandidates dets,
  const cv::Rect2f & prediction)
{
  if (groups.local.size() != 1) {return false;}
  const auto & d = dets[groups.local.front()];
  const cv::Rect2f guard(prediction.x - prediction.width / 2,
    prediction.y - prediction.height / 2, prediction.width * 2, prediction.height * 2);
  return d.conf >= policy::min_confidence && box_iou(prediction, d.box) >= policy::isolated_iou &&
    std::none_of(groups.remote.begin(), groups.remote.end(), [&](int i) {
      return (guard & dets[i].box).area() > 0;
    });
}

void limit_candidates(
  std::vector<int> & ids, TrackCandidates dets, int max_scan)
{
  std::stable_sort(ids.begin(), ids.end(), [&](int a, int b) {
    return dets[a].conf > dets[b].conf;
  });
  if (ids.size() > static_cast<size_t>(std::max(1, max_scan))) {
    ids.resize(std::max(1, max_scan));
  }
}
}  // namespace

struct YoloTracker::Association
{
  int index = -1;
  float score = -1, second = -1, sim = 0, anchor = 0;
  std::vector<float> feature;
  bool global = false, skip = false;

  float margin() const {return score - second;}

  void consider(int id, float value, float similarity = 0, float initial = 0,
    std::vector<float> embedding = {})
  {
    if (value > score) {
      second = score;
      index = id;
      score = value;
      sim = similarity;
      anchor = initial;
      feature = std::move(embedding);
    } else {
      second = std::max(second, value);
    }
  }
};

cv::Rect2f YoloTracker::predict(const cv::Mat & bgr)
{
  auto & t = *impl_;
  const auto start = TrackClock::now();
  if (t.restart_motion) {
    t.motion.start(bgr, t.box, params_.use_camera_motion());
    t.restart_motion = false;
  }
  const auto prediction = t.motion.predict(bgr);
  metrics_.motion_ms = elapsed_ms(start);
  metrics_.gallery = static_cast<int>(t.gallery.size());
  return prediction;
}

YoloTracker::Association YoloTracker::associate(
  const cv::Mat & bgr, TrackCandidates dets, const cv::Rect2f & prediction)
{
  const auto & t = *impl_;
  auto groups = collect_candidates(
    dets, prediction, params_, t.class_id, t.misses >= std::max(1, params_.search_after));
  Association best;
  const bool light = params_.profile == TrackProfile::Light;
  // 标准档连续三帧通过外观验证后，最多跳过三帧 (isolated_target: 邻近无干扰、
  // 高置信度且紧贴预测)。邻近干扰、低置信度和丢失均强制验证。
  best.skip = !light && params_.profile != TrackProfile::Enhanced &&
    !t.misses && t.verified >= policy::verification_frames && t.skipped < policy::max_skips &&
    isolated_target(groups, dets, prediction);
  const float recovery = std::max(params_.match_thres, params_.recovery_thres);
  auto scan = [&](std::vector<int> & ids, bool global) {
    limit_candidates(ids, dets, params_.max_scan);
    for (int i : ids) {
      const auto & box = dets[i].box;
      if (light || best.skip) {
        const float overlap = box_iou(prediction, box);
        if (overlap < (t.misses ? policy::recovery_iou : policy::light_iou)) {continue;}
        best.consider(i, overlap);
        continue;
      }
      const auto crop_start = TrackClock::now();
      auto feature = embed_crop(bgr, box);
      metrics_.reid_ms += elapsed_ms(crop_start);
      ++metrics_.crops;
      if (feature.size() != t.target.size()) {continue;}
      auto cosine = [&](const std::vector<float> & ref) {
        return std::inner_product(feature.begin(), feature.end(), ref.begin(), 0.f);
      };
      const float anchor = cosine(t.target);
      float peak = anchor;
      for (const auto & ref : t.gallery) {
        peak = std::max(peak, cosine(ref));
      }
      const float sim = policy::anchor_weight * anchor + policy::peak_weight * peak;
      if (sim < ((global || t.misses) ? recovery : params_.match_thres)) {continue;}
      const float shape = std::min(box.width, prediction.width) /
        std::max(box.width, prediction.width) * std::min(box.height, prediction.height) /
        std::max(box.height, prediction.height);
      const float score = global ? sim :
        policy::appearance_weight * sim + policy::overlap_weight * box_iou(prediction, box) +
        policy::shape_weight * shape;
      best.consider(i, score, sim, anchor, std::move(feature));
    }
  };
  scan(groups.local, false);
  // 局部有候选但分差不足时仍判歧义，不能继续全局重搜。
  best.global = best.index < 0;
  if (best.global) {scan(groups.remote, true);}
  return best;
}

TrackState YoloTracker::record_miss(float similarity)
{
  auto & t = *impl_;
  TrackState st;
  st.box = t.box;
  st.sim = similarity;
  t.verified = t.skipped = 0;
  t.stable = 0;
  st.lost = true;
  st.missed = ++t.misses;
  metrics_.missed = st.missed;
  st.searching = t.misses >= std::max(1, params_.search_after);
  return st;
}

TrackState YoloTracker::accept_match(
  const cv::Mat & bgr, TrackCandidate d, Association & best)
{
  auto & t = *impl_;
  TrackState st;
  st.sim = best.sim;
  const bool light = params_.profile == TrackProfile::Light;
  const float recovery = std::max(params_.match_thres, params_.recovery_thres);
  if (best.skip) {
    ++t.skipped;
  } else {
    t.skipped = 0;
    t.verified = !light && !best.global && !t.misses && best.sim >= recovery &&
      best.margin() >= policy::stable_margin ? std::min(policy::verification_frames, t.verified + 1) : 0;
  }
  if (best.global || t.misses) {
    t.motion.start(bgr, d.box, params_.use_camera_motion());
    t.stable = 0;
  } else {
    t.motion.correct(d.box);
    // 始终保留初始模板，只吸收稳定且无明显竞争的高质量样本。
    if (!light && !best.skip && ++t.stable >= policy::gallery_interval &&
      d.conf >= policy::min_confidence && best.anchor >= policy::min_anchor &&
      best.margin() >= policy::stable_margin && best.sim < policy::redundant_similarity)
    {
      if (t.gallery.size() >= policy::gallery_capacity) {t.gallery.pop_front();}
      t.gallery.push_back(std::move(best.feature));
      t.stable = 0;
    }
  }
  if (!light && !best.skip) {metrics_.similarity = best.sim;}
  metrics_.gallery = static_cast<int>(t.gallery.size());
  t.misses = 0;
  t.class_id = d.class_id;
  t.box = d.box;
  st.has = true;
  st.detection_index = best.index;
  st.box = d.box;
  st.name = d.name;
  st.conf = d.conf;
  return st;
}

TrackState YoloTracker::update(
  const cv::Mat & bgr, TrackCandidates dets)
{
  if (!impl_->tracking || bgr.empty()) {return {};}
  auto match = associate(bgr, dets, predict(bgr));
  if (match.index < 0 || match.margin() < params_.ambiguity_margin) {
    return record_miss(match.sim);
  }
  return accept_match(bgr, dets[match.index], match);
}

}  // namespace flylab_vision
