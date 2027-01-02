#pragma once

#include <iomanip>
#include <sstream>
#include <string>
#include <opencv2/core.hpp>

namespace flylab_vision
{
class AnnotationBuilder
{
public:
  explicit AnnotationBuilder(const std::string & group)
  {
    out_ << "{\"algo\":" << std::quoted(group) << ",\"items\":[";
  }

  std::ostream & item()
  {
    if (!first_) {out_ << ',';}
    first_ = false;
    return out_;
  }

  // OpenCV uses BGR. The GCS annotation protocol uses RGB.
  static std::string rgb(const cv::Scalar & bgr)
  {
    return "[" + std::to_string(static_cast<int>(bgr[2])) + "," +
           std::to_string(static_cast<int>(bgr[1])) + "," +
           std::to_string(static_cast<int>(bgr[0])) + "]";
  }

  void box(const cv::Rect2f & b, const std::string & label, const cv::Scalar & color)
  {
    item() << "{\"type\":\"bbox\",\"box\":[" << num(b.x) << "," << num(b.y) << ","
           << num(b.width) << "," << num(b.height) << "],\"label\":" << std::quoted(label)
           << ",\"color\":" << rgb(color) << "}";
  }

  void roi(const cv::Rect2f & b)
  {
    const auto end = b.br();
    item() << "{\"type\":\"polyline\",\"close\":true,\"color\":[255,255,0],"
           << "\"points\":[[" << num(b.x) << "," << num(b.y) << "],"
           << "[" << num(end.x) << "," << num(b.y) << "],"
           << "[" << num(end.x) << "," << num(end.y) << "],"
           << "[" << num(b.x) << "," << num(end.y) << "]]}";
  }

  std::string serialize() const {return out_.str() + "]}";}

  static std::string num(double value, int precision = 1)
  {
    std::ostringstream os;
    os << std::fixed << std::setprecision(precision) << value;
    return os.str();
  }

private:
  std::ostringstream out_;
  bool first_ = true;
};
}  // namespace flylab_vision
