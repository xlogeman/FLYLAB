#include "common/yolo_labels.hpp"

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
}  // namespace

const std::vector<std::string> & coco_names()
{
  return kCocoNames;
}

namespace yolo
{
std::string class_name(int class_id, const char * unknown_prefix)
{
  if (class_id >= 0 && static_cast<size_t>(class_id) < kCocoNames.size()) {
    return kCocoNames[class_id];
  }
  return unknown_prefix + std::to_string(class_id);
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
}  // namespace yolo
}  // namespace flylab_vision
