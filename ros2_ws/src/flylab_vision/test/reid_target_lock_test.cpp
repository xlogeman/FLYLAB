#include "segment/seg_target_lock.hpp"
#include "common/reid_target_lock.hpp"
#include <stdexcept>
#include <type_traits>

using namespace flylab_vision;

void check(bool ok, const char * message)
{
  if (!ok) {
    throw std::runtime_error(message);
  }
}

template<class Detection>
void exercise(const ReidConfig & cfg)
{
  cv::Mat frame(128, 256, CV_8UC3, cv::Scalar(50, 10, 20));
  cv::randu(frame(cv::Rect(128, 0, 128, 128)), 0, 255);
  std::vector<Detection> dets(3);
  dets[0].box = {0, 0, 128, 128};
  dets[1].box = dets[2].box = {128, 0, 128, 128};
  dets[0].class_id = dets[2].class_id = 1;
  dets[1].class_id = 2;
  dets[0].conf = 0.99f;
  dets[2].conf = 0.5f;
  if constexpr (std::is_same_v<Detection, YoloSegmentDetection>) {
    dets[2].mask = cv::Mat::zeros(frame.size(), CV_8U);
    dets[2].mask(cv::Rect(128, 0, 128, 128)).setTo(255);
  }
  const cv::Point right(160, 60), left(20, 40);
  ReidTargetLock<Detection> lock;
  int warnings = 0;
  TrackParams params;
  params.iou_gate = 0;  // 同时比较两个同类候选，不能靠位置筛选通过测试
  lock.configure(cfg, params, [&](const std::string &) {++warnings;});
  check(!lock.update(frame, dets), "browse");
  std::swap(dets[1], dets[2]);
  check(lock.update(frame, dets, &right) == &dets[1], "select");
  std::swap(dets[1], dets[2]);
  check(lock.update(frame, dets) == &dets[2], "original instance after reorder");
  check(!lock.update(frame, {dets[1]}) && lock.locked(), "wrong class");
  check(!lock.update(frame, {}) && lock.locked(), "lost");
  check(lock.update(frame, dets) == &dets[2], "reacquire");
  check(lock.update(frame, dets, &left) == &dets[0], "switch");
  check(lock.update(frame, dets) == &dets[0], "switched appearance");
  lock.reset();
  check(!lock.locked() && !lock.update(frame, dets) && !warnings, "reset or load failure");

  ReidTargetLock<Detection> fallback;
  fallback.configure({}, params, [&](const std::string &) {++warnings;});
  check(!fallback.update(frame, dets) && !warnings, "lazy load");
  check(fallback.update(frame, dets, &left) == &dets[0], "load fallback");
  check(fallback.update(frame, dets) == &dets[0] && warnings == 1, "fallback update");
}

int main(int argc, char ** argv)
{
  check(argc == 2, "expected ReID model path");
  ReidConfig cfg;
  cfg.model_path = argv[1];
  exercise<YoloDetection>(cfg);
  exercise<YoloSegmentDetection>(cfg);
}
