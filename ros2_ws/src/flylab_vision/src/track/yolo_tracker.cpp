// Copyright 2026 flylab
#include "track/yolo_tracker.hpp"

#include <algorithm>
#include <deque>
#include <numeric>
#include <stdexcept>
#include <utility>
#include <vector>
#include "reid_encoder.hpp"
#include "target_motion.hpp"

namespace flylab_vision
{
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

struct YoloTracker::Impl
{
  std::unique_ptr<ReidEncoder> encoder;
  std::vector<float> target;   // 初始外观模板，轻量档不提取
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
  if (params.profile != TrackProfile::Light) {
    impl_->encoder = std::make_unique<ReidEncoder>(reid_cfg);
  }
}

YoloTracker::~YoloTracker() = default;

bool YoloTracker::tracking() const {return impl_->tracking;}

bool YoloTracker::cuda_active() const
{
  return impl_->encoder && impl_->encoder->cuda_active();
}

std::string YoloTracker::cuda_error() const
{
  return impl_->encoder ? impl_->encoder->cuda_error() : std::string{};
}

void YoloTracker::set_profile(TrackProfile profile)
{
  if (params_.profile == profile) {return;}
  if (profile != TrackProfile::Light && !impl_->encoder) {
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
    emb = impl_->encoder->encode(bgr, box);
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
  impl_->target = std::move(emb);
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

bool searching(const TrackParams & params, int misses)
{
  return misses >= std::max(1, params.search_after);
}

float recovery_threshold(const TrackParams & params)
{
  return std::max(params.match_thres, params.recovery_thres);
}

float local_score(float similarity, const cv::Rect2f & prediction, const cv::Rect2f & box)
{
  const float shape = std::min(box.width, prediction.width) /
    std::max(box.width, prediction.width) * std::min(box.height, prediction.height) /
    std::max(box.height, prediction.height);
  return appearance_weight * similarity + overlap_weight * box_iou(prediction, box) +
         shape_weight * shape;
}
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
    dets, prediction, params_, t.class_id, policy::searching(params_, t.misses));
  Association best;
  const bool light = params_.profile == TrackProfile::Light;
  // 标准档和稳定档连续三帧通过外观验证后，最多跳过三帧 (isolated_target: 邻近无干扰、
  // 高置信度且紧贴预测)。邻近干扰、低置信度和丢失均强制验证。
  best.skip = !light && params_.profile != TrackProfile::Enhanced &&
    !t.misses && t.verified >= policy::verification_frames && t.skipped < policy::max_skips &&
    isolated_target(groups, dets, prediction);
  const float recovery = policy::recovery_threshold(params_);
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
      auto feature = t.encoder->encode(bgr, box);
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
      // Global recovery must not penalize displacement after occlusion.
      const float score = global ? sim : policy::local_score(sim, prediction, box);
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
  st.searching = policy::searching(params_, t.misses);
  return st;
}

TrackState YoloTracker::accept_match(
  const cv::Mat & bgr, TrackCandidate d, Association & best)
{
  auto & t = *impl_;
  TrackState st;
  st.sim = best.sim;
  const bool light = params_.profile == TrackProfile::Light;
  const float recovery = policy::recovery_threshold(params_);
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
