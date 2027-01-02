#pragma once

#include <optional>
#include <string>
#include <variant>
#include <opencv2/core.hpp>

namespace flylab_vision
{
struct SelectionReset {};
using SelectionMessage = std::variant<SelectionReset, cv::Point, cv::Rect2f>;

/// 解析点选消息 {"reset":true} / {"point":[u,v]} / {"roi":[x,y,w,h]}; 非法消息
/// 返回空且不改动调用方已缓存的待处理请求
std::optional<SelectionMessage> parse_selection(const std::string & data);
}  // namespace flylab_vision
