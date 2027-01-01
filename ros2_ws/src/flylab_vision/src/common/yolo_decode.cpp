#include "yolo_decode.hpp"

#include <algorithm>
#include <stdexcept>
#include <opencv2/dnn.hpp>

namespace flylab_vision::yolo
{
namespace
{
// 检测保留 OpenCV 的严格置信度阈值、整数框 IoU 和按类别输出顺序。
std::vector<Candidate> detection_nms(
  const std::vector<Candidate> & candidates, int classes, float confidence, float iou)
{
  std::vector<std::vector<size_t>> groups(classes);
  for (size_t i = 0; i < candidates.size(); ++i) {
    groups[candidates[i].cls].push_back(i);
  }
  std::vector<Candidate> kept;
  for (const auto & group : groups) {
    if (group.empty()) {continue;}
    std::vector<cv::Rect> boxes;
    std::vector<float> scores;
    for (const auto index : group) {
      const auto & c = candidates[index];
      const auto & b = c.box;
      boxes.emplace_back(cvRound(b.x), cvRound(b.y), cvRound(b.width), cvRound(b.height));
      scores.push_back(c.conf);
    }
    std::vector<int> indices;
    cv::dnn::NMSBoxes(boxes, scores, confidence, iou, indices);
    for (int i : indices) {kept.push_back(candidates[group[i]]);}
  }
  return kept;
}

// 分割保留浮点框 IoU，跨类别按置信度降序输出。
std::vector<Candidate> mask_nms(std::vector<Candidate> & cands, float iou)
{
  std::sort(cands.begin(), cands.end(),
    [](const Candidate & a, const Candidate & b) {return a.conf > b.conf;});
  std::vector<Candidate> kept;
  for (const auto & c : cands) {
    bool suppressed = false;
    for (const auto & k : kept) {
      if (k.cls != c.cls) {
        continue;
      }
      const float ix = std::max(0.f, std::min(c.box.br().x, k.box.br().x) -
        std::max(c.box.x, k.box.x));
      const float iy = std::max(0.f, std::min(c.box.br().y, k.box.br().y) -
        std::max(c.box.y, k.box.y));
      const float inter = ix * iy;
      const float uni = c.box.area() + k.box.area() - inter;
      if (uni > 1e-6f && inter / uni > iou) {
        suppressed = true;
        break;
      }
    }
    if (!suppressed) {
      kept.push_back(c);
    }
  }
  return kept;
}
}  // namespace

std::vector<Candidate> Predictions::decode(
  const Input & input, cv::Size size, float confidence, float iou,
  const std::vector<int> & classes) const
{
  const int n_class = layout.channels - 4 - mask_channels;
  const int n_anchor = layout.anchors;
  if (n_class < 1 || mask_channels < 0) {
    throw std::invalid_argument("invalid YOLO class or mask channel count");
  }
  // 两种布局都沿连续内存扫描类别分数，不把掩膜系数当作类别。
  std::vector<int> best_id(n_anchor, 0);
  std::vector<float> best_score(n_anchor, 0.f);
  if (layout.channel_major) {
    for (int c = 0; c < n_class; ++c) {
      const float * row = data + static_cast<size_t>(4 + c) * n_anchor;
      for (int a = 0; a < n_anchor; ++a) {
        if (row[a] > best_score[a]) {
          best_score[a] = row[a];
          best_id[a] = c;
        }
      }
    }
  } else {
    for (int a = 0; a < n_anchor; ++a) {
      const float * row = data + static_cast<size_t>(a) * layout.channels + 4;
      for (int c = 0; c < n_class; ++c) {
        if (row[c] > best_score[a]) {
          best_score[a] = row[c];
          best_id[a] = c;
        }
      }
    }
  }

  std::vector<Candidate> candidates;
  for (int a = 0; a < n_anchor; ++a) {
    const int cls = best_id[a];
    if (best_score[a] < confidence ||
      (!classes.empty() && std::find(classes.begin(), classes.end(), cls) == classes.end()))
    {
      continue;
    }
    const float x = at(0, a), y = at(1, a), w = at(2, a), h = at(3, a);
    const cv::Rect2f lb(x - w / 2, y - h / 2, w, h);
    cv::Rect2f box;
    box.width = w / input.scale;
    box.height = h / input.scale;
    if (mask_channels) {
      const float cx = (x - input.pad_x) / input.scale;
      const float cy = (y - input.pad_y) / input.scale;
      if (cx < -box.width || cy < -box.height ||
        cx > size.width + box.width || cy > size.height + box.height) {continue;}
      box.x = cx - box.width / 2;
      box.y = cy - box.height / 2;
    } else {
      box.x = std::max(0.f, (lb.x - input.pad_x) / input.scale);
      box.y = std::max(0.f, (lb.y - input.pad_y) / input.scale);
      box.width = std::min(box.width, size.width - box.x);
      box.height = std::min(box.height, size.height - box.y);
      if (box.width <= 1.f || box.height <= 1.f) {continue;}
    }
    candidates.push_back({box, lb, best_score[a], cls, a});
  }
  if (candidates.empty()) {return {};}
  return mask_channels ? mask_nms(candidates, iou) :
    detection_nms(candidates, n_class, confidence, iou);
}
}  // namespace flylab_vision
