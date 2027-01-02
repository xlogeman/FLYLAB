#include "common/selection_message.hpp"

#include <cmath>
#include <limits>
#include <memory>
#include <json/json.h>

namespace flylab_vision
{
std::optional<SelectionMessage> parse_selection(const std::string & data)
{
  Json::CharReaderBuilder builder;
  // strictMode 拒绝重复键等宽松写法 (防 {"point":[..],"point":[..]} 覆盖歧义),
  // stackLimit 限制嵌套深度防消息打爆栈
  Json::CharReaderBuilder::strictMode(&builder.settings_);
  builder["stackLimit"] = 8;
  std::unique_ptr<Json::CharReader> reader(builder.newCharReader());
  Json::Value msg;
  try {
    if (!reader->parse(data.data(), data.data() + data.size(), &msg, nullptr)) {
      return std::nullopt;
    }
  } catch (const Json::Exception &) {
    return std::nullopt;
  }
  if (!msg.isObject() || msg.size() != 1) {return std::nullopt;}
  if (msg.isMember("reset") && msg["reset"].isBool() && msg["reset"].asBool()) {
    return SelectionReset{};
  }
  if (msg.isMember("point")) {
    const auto & point = msg["point"];
    if (!point.isArray() || point.size() != 2) {return std::nullopt;}
    for (const auto & v : point) {
      if (v.type() == Json::realValue || !v.isInt()) {return std::nullopt;}
    }
    return cv::Point(point[0].asInt(), point[1].asInt());
  }
  if (!msg.isMember("roi")) {return std::nullopt;}
  const auto & roi = msg["roi"];
  if (!roi.isArray() || roi.size() != 4) {return std::nullopt;}
  for (const auto & v : roi) {
    if (!v.isNumeric() || !std::isfinite(v.asDouble()) ||
      std::abs(v.asDouble()) > std::numeric_limits<float>::max())
    {
      return std::nullopt;
    }
  }
  cv::Rect2f box(roi[0].asFloat(), roi[1].asFloat(), roi[2].asFloat(), roi[3].asFloat());
  if (box.width <= 0 || box.height <= 0) {return std::nullopt;}
  return box;
}
}  // namespace flylab_vision
