#pragma once

#include <string>
#include <vector>
#include <opencv2/core.hpp>

namespace flylab_vision
{
/// COCO 80 类类别名 (yolo26s 默认训练集), 下标即类别 id
const std::vector<std::string> & coco_names();

namespace yolo
{
std::string class_name(int class_id, const char * unknown_prefix = "");
cv::Scalar class_color(int class_id);
}  // namespace yolo
}  // namespace flylab_vision
