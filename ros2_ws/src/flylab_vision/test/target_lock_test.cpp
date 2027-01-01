#include <cassert>
#include "detect/yolo_detector.hpp"
#include "segment/seg_target_lock.hpp"

int main()
{
  using namespace flylab_vision;
  std::vector<YoloDetection> boxes(2);
  boxes[0].box = {0, 0, 40, 40};
  boxes[1].box = {5, 5, 10, 10};
  boxes[0].class_id = 0;
  boxes[1].class_id = 1;
  TargetLock<YoloDetection> lock;
  assert(!lock.select_at(boxes, 40, 40));
  assert(lock.select_at(boxes, 6, 6));
  assert(lock.update(boxes).det == &boxes[1]);
  assert(!lock.select_at(boxes, -1, -1));
  assert(!lock.update({}).has && lock.locked());
  assert(lock.update(boxes).det == &boxes[1]);
  assert(lock.select_at(boxes, 1, 1));
  assert(lock.update(boxes).det == &boxes[0]);
  lock.reset();
  assert(!lock.locked() && !lock.update(boxes).det);

  std::vector<YoloSegmentDetection> seg(2);
  seg[0].box = boxes[0].box;
  seg[1].box = boxes[1].box;
  seg[0].mask = cv::Mat::zeros(40, 40, CV_8U);
  seg[0].mask.at<uint8_t>(6, 6) = 255;
  assert(target_at(seg, 6, 6) == &seg[0]);
  assert(target_at(seg, 7, 7) == &seg[1]);
}
