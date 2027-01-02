#include "segment/yolo_segment.hpp"
#include "common/annotation_builder.hpp"
#include "common/yolo_labels.hpp"
#include <algorithm>
#include <opencv2/imgproc.hpp>

namespace flylab_vision
{
std::string to_annotations_json(
  const std::vector<YoloSegmentDetection> & results, const std::string & algo)
{
  AnnotationBuilder out(algo);
  constexpr double eps = 2.0;
  for (const auto & d : results) {
    const cv::Scalar c = yolo::class_color(d.class_id);
    const int r = static_cast<int>(c[2]);   // BGR -> RGB 给前端
    const int g = static_cast<int>(c[1]);
    const int b = static_cast<int>(c[0]);

    // 掩码轮廓: 取最大的 3 个轮廓, 多边形简化控制点数, 闭合 polyline
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(d.mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    std::sort(contours.begin(), contours.end(),
      [](const auto & a, const auto & b) {
        return cv::contourArea(a) > cv::contourArea(b);
      });
    int emitted = 0;
    cv::Point label_anchor{-1, -1};   // 最大轮廓最高顶点, 标签锚定其上方
    for (const auto & cont : contours) {
      if (emitted >= 3 || cont.size() < 3) {
        break;
      }
      std::vector<cv::Point> poly;
      cv::approxPolyDP(cont, poly, eps, true);
      if (poly.size() < 3) {
        continue;
      }
      if (emitted == 0) {
        label_anchor = poly[0];
        for (size_t k = 1; k < poly.size(); ++k) {
          if (poly[k].y < label_anchor.y) {
            label_anchor = poly[k];
          }
        }
      }
      auto & os = out.item();
      os << "{\"type\":\"polyline\",\"points\":[";
      for (size_t k = 0; k < poly.size(); ++k) {
        if (k > 0) {
          os << ",";
        }
        os << "[" << AnnotationBuilder::num(poly[k].x) << "," << AnnotationBuilder::num(poly[k].y) << "]";
      }
      os << "],\"close\":true,\"fill\":true,\"fill_alpha\":0.45,\"color\":["
         << r << "," << g << "," << b << "]}";
      ++emitted;
    }

    // 标签贴着掩码边界最高点 (无轮廓时回退检测框顶部)
    const double tx = label_anchor.x >= 0 ? label_anchor.x : d.box.x;
    const double ty =
      (label_anchor.y >= 0 ? label_anchor.y : d.box.y) - 4.0;
    auto & os = out.item();
    os << "{\"type\":\"text\",\"pos\":[" << AnnotationBuilder::num(tx) << "," << AnnotationBuilder::num(ty)
       << "],\"text\":\"" << d.name << " "
       << AnnotationBuilder::num(d.conf, 2) << "\",\"color\":[" << r << "," << g << "," << b << "]}";
  }
  return out.serialize();
}
}  // namespace flylab_vision
