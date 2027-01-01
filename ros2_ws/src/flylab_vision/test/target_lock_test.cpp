#include <stdexcept>
#include "detect/yolo_detector.hpp"
#include "segment/seg_target_lock.hpp"
#include "common/yolo_panel.hpp"

void panel_test()
{
  using namespace flylab_vision;
  std::vector<YoloDetection> boxes(4);
  for (size_t i = 0; i < boxes.size(); ++i) {
    boxes[i].name = std::to_string(i);
    boxes[i].conf = 0.25f * i;
    boxes[i].box = {0, 0, 10, 10};
  }
  const auto all = yolo_panel_json("detect", boxes, 4, 400, "", {false, "IDLE"});
  if (all.find(R"("count":4)") == std::string::npos ||
    all.find(R"("cls":"0")") != std::string::npos ||
    all.find(R"("cls":"3")") >= all.find(R"("cls":"2")") ||
    all.find(R"("cls":"2")") >= all.find(R"("cls":"1")") ||
    all.find(R"("area":25.0)") == std::string::npos || boxes.front().name != "0")
  {
    throw std::runtime_error("detection panel ordering or box area");
  }
  boxes.clear();
  const auto lost = yolo_panel_json("detect", boxes, 4, 400, "", {true, "LOST"});
  if (lost != R"({"src":"detect","count":0,"sel":1,"track_state":"LOST","items":[]})") {
    throw std::runtime_error("lost detection panel");
  }
  std::vector<YoloSegmentDetection> selected(1);
  selected[0].mask = cv::Mat::ones(5, 10, CV_8U);
  const auto seg = yolo_panel_json("seg", selected, 4, 400, "", {true, "TRACK"});
  if (seg.find(R"("count":4)") == std::string::npos ||
    seg.find(R"("area":12.5)") == std::string::npos)
  {
    throw std::runtime_error("segmentation panel total or mask area");
  }
}

int main()
{
  panel_test();
  using namespace flylab_vision;
  std::vector<YoloDetection> boxes(2);
  boxes[0].box = {0, 0, 40, 40};
  boxes[1].box = {5, 5, 10, 10};
  boxes[0].class_id = 0;
  boxes[1].class_id = 1;
  auto check = [](bool ok) {
    if (!ok) {throw std::runtime_error("target_at hit test failed");}
  };
  check(!target_at(boxes, 40, 40));
  check(target_at(boxes, 6, 6) == &boxes[1]);
  check(!target_at(boxes, -1, -1));
  check(target_at(boxes, 1, 1) == &boxes[0]);

  std::vector<YoloSegmentDetection> seg(2);
  seg[0].box = boxes[0].box;
  seg[1].box = boxes[1].box;
  seg[0].mask = cv::Mat::zeros(40, 40, CV_8U);
  seg[0].mask.at<uint8_t>(6, 6) = 255;
  check(target_at(seg, 6, 6) == &seg[0]);
  check(target_at(seg, 7, 7) == &seg[1]);
}
