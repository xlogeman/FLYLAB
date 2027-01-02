#include "detect/yolo_detector.hpp"
#include "common/annotation_builder.hpp"
#include "common/yolo_labels.hpp"
#include <algorithm>
#include <opencv2/imgproc.hpp>

namespace flylab_vision
{
std::string to_annotations_json(
  const std::vector<YoloDetection> & results, const std::string & algo, const cv::Rect2f * roi)
{
  AnnotationBuilder out(algo);
  for (const auto & d : results) {
    out.box(d.box, d.name + " " + AnnotationBuilder::num(d.conf, 2), yolo::class_color(d.class_id));
  }
  if (roi) {out.roi(*roi);}
  return out.serialize();
}
}  // namespace flylab_vision
