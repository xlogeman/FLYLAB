#include "common/yolo_session.hpp"

#include <cmath>
#include <stdexcept>

namespace
{
void check(bool ok, const char * reason)
{
  if (!ok) {throw std::runtime_error(reason);}
}
}  // namespace

int main()
{
  using namespace flylab_vision::yolo;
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
  input.prepare(storage, 7);
  check(input.blob.total() == 147 && input.pad_y == 1, "input resize");
}
