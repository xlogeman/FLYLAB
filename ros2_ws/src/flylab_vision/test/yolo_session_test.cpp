#include "common/yolo_labels.hpp"
#include "common/yolo_decode.hpp"

#include <cmath>
#include <stdexcept>

namespace
{
void check(bool ok, const char * reason)
{
  if (!ok) {throw std::runtime_error(reason);}
}
void decode_test(bool channel_major, int masks)
{
  using namespace flylab_vision::yolo;
  const Layout layout{6 + masks, 16, channel_major};
  cv::Mat raw = cv::Mat::zeros(layout.channels, layout.anchors, CV_32F);
  for (int i = 0; i < 4; ++i) {
    raw.at<float>(0, i) = i == 3 ? 60 : 6;
    raw.at<float>(1, i) = 30;
    raw.at<float>(2, i) = raw.at<float>(3, i) = 20;
    raw.at<float>(i == 2 ? 5 : 4, i) = i == 3 ? 0.25f : 0.7f + i * 0.1f;
    if (masks) {raw.at<float>(6, i) = 10 + i;}
  }
  if (!channel_major) {raw = raw.t();}
  Predictions predictions{raw.ptr<float>(), layout, masks};
  Input input;
  input.scale = 2;
  input.pad_y = 10;
  auto kept = predictions.decode(input, {40, 40}, 0.25f, 0.45f, {});
  check(kept.size() == (masks ? 3u : 2u), "NMS and exact confidence threshold");
  check(kept[0].anchor == (masks ? 2 : 1) && kept[1].anchor == (masks ? 1 : 2),
    "same-class suppression, cross-class overlap and output order");
  check(kept[0].box == cv::Rect2f(0, 5, 8, 10), "letterbox edge policy");
  if (masks) {
    check(predictions.at(6, kept[1].anchor) == 11 && kept[1].box_lb == cv::Rect2f(0, 20, 16, 20),
      "mask coefficients follow retained anchor");
  }
  kept = predictions.decode(input, {5, 10}, 0.25f, 0.45f, {});
  check(kept.size() == 2 && kept.front().box == cv::Rect2f(0, 5, 5, 5),
    "clip right and bottom, discard outside");
  input.pad_y = 26;
  kept = predictions.decode(input, {40, 40}, 0.25f, 0.45f, {1});
  check(kept.size() == 1 && kept.front().box == cv::Rect2f(0, 0, 8, 7) &&
    kept.front().box_lb == cv::Rect2f(0, 26, 16, 14), "exclude top padding");
  input.pad_y = 10;
  kept = predictions.decode(input, {40, 40}, 0.25f, 0.45f, {1});
  check(kept.size() == 1 && kept.front().anchor == 2, "class filter");
}
}  // namespace

int main()
{
  using namespace flylab_vision::yolo;
  check(flylab_vision::coco_names().size() == 80 && class_name(0) == "person" &&
    class_name(79) == "toothbrush", "COCO labels");
  check(class_name(80) == "80" && class_name(80, "class_") == "class_80", "unknown labels");
  check(class_color(0) == cv::Scalar(20, 20, 255) &&
    class_color(1) == class_color(181), "BGR class colors");
  for (bool major : {true, false}) {
    decode_test(major, 0);
    decode_test(major, 2);
  }
  const auto channel = layout_of({1, 84, 8400, 1});
  check(channel.channel_major && channel.channels == 84 && channel.anchors == 8400,
    "channel-major layout");
  const auto anchor = layout_of({1, 8400, 116});
  check(!anchor.channel_major && anchor.channels == 116 && anchor.anchors == 8400,
    "anchor-major layout");
  check(layout_of({2, 84, 8400}).channels == 0, "unsupported batch");

  Input input;
  cv::Mat storage(5, 7, CV_8UC3, cv::Scalar(0, 128, 255));
  const auto wide = storage(cv::Rect(1, 1, 4, 2));
  check(!wide.isContinuous(), "test requires strided source");
  input.prepare(wide, 8);
  check(input.scale == 2 && input.pad_x == 0 && input.pad_y == 2, "wide geometry");
  const auto * canvas = input.canvas.data;
  const auto * blob = input.blob.ptr<float>();
  check(input.blob.total() == 192 && blob[16] == 1.f &&
    std::abs(blob[80] - 128.f / 255.f) < 1e-6f && blob[144] == 0.f, "RGB planes");
  check(std::abs(blob[0] - 114.f / 255.f) < 1e-6f, "gray padding");

  input.prepare(storage(cv::Rect(1, 1, 2, 4)), 8);
  check(input.pad_x == 2 && input.pad_y == 0, "tall geometry");
  check(canvas == input.canvas.data && blob == input.blob.ptr<float>(), "buffer reuse");
  check(blob[2] == 1.f && blob[16] == blob[0], "previous content cleared");
  input.prepare(wide, 8, ResizeMode::Stretch);
  check(input.pad_x == 0 && input.pad_y == 0 && canvas == input.canvas.data &&
    blob == input.blob.ptr<float>() && blob[0] == 1.f && blob[63] == 1.f &&
    blob[128] == 0.f, "ReID stretches non-square crops without padding");
  input.prepare(storage, 7);
  check(input.blob.total() == 147 && input.pad_y == 1, "input resize");
}
