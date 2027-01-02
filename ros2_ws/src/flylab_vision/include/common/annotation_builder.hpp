#pragma once

#include <array>
#include <iomanip>
#include <vector>
#include <json/json.h>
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
    out_ << "{\"algo\":" << quote(group) << ",\"items\":[";
  }

  void box(const cv::Rect2f & b, const std::string & label, const cv::Scalar & color)
  {
    item() << "{\"type\":\"bbox\",\"box\":[" << num(b.x) << "," << num(b.y) << ","
           << num(b.width) << "," << num(b.height) << "],\"label\":" << quote(label)
           << ",\"color\":" << rgb(color) << "}";
  }

  void polygon(const std::vector<cv::Point> & points, const cv::Scalar & color, double alpha)
  {
    closed_path(points, color, alpha);
  }

  void text(cv::Point2d pos, const std::string & label, const cv::Scalar & color)
  {
    item() << "{\"type\":\"text\",\"pos\":[" << num(pos.x) << "," << num(pos.y)
           << "],\"text\":" << quote(label) << ",\"color\":" << rgb(color) << "}";
  }

  void roi(const cv::Rect2f & b)
  {
    const auto end = b.br();
    const std::array<cv::Point2f, 4> corners{b.tl(), {end.x, b.y}, end, {b.x, end.y}};
    closed_path(corners, cv::Scalar(0, 255, 255), 0);
  }

  std::string serialize() const {return out_.str() + "]}";}

  static std::string num(double value, int precision = 1)
  {
    std::ostringstream os;
    os << std::fixed << std::setprecision(precision) << value;
    return os.str();
  }

private:
  static std::string quote(const std::string & value)
  {
    static const Json::StreamWriterBuilder writer = [] {
        Json::StreamWriterBuilder options;
        options["indentation"] = "";
        options["emitUTF8"] = true;
        return options;
      }();
    return Json::writeString(writer, value);
  }

  template<class Points>
  void closed_path(const Points & points, const cv::Scalar & color, double alpha)
  {
    if (points.size() < 3) {return;}
    auto & os = item();
    os << "{\"type\":\"polyline\",\"points\":[";
    for (std::size_t i = 0; i < points.size(); ++i) {
      if (i) {os << ',';}
      os << "[" << num(points[i].x) << "," << num(points[i].y) << "]";
    }
    os << "],\"close\":true";
    if (alpha > 0) {os << ",\"fill\":true,\"fill_alpha\":" << num(alpha, 2);}
    os << ",\"color\":" << rgb(color) << "}";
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

  std::ostringstream out_;
  bool first_ = true;
};
}  // namespace flylab_vision
