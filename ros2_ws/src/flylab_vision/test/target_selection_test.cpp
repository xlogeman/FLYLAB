#include <stdexcept>
#include "common/annotation_builder.hpp"
#include "detect/yolo_detector.hpp"
#include "segment/mask_hit.hpp"
#include "common/yolo_panel.hpp"
#include "track/track_panel.hpp"
#include "common/selection_request.hpp"

void request_test()
{
  using namespace flylab_vision;
  const auto click = parse_selection(R"({ "point": [12, 34] })");
  if (!click || std::get<cv::Point>(*click) != cv::Point(12, 34)) {
    throw std::runtime_error("valid point rejected");
  }
  for (const auto * bad : {
    R"({"reset":false})", R"({"reset":1})", R"({"reset":"true"})",
    R"({"point":[1,2],"reset":true})", R"({"point":[1,2],"point":[3,4]})",
    R"({"point":[1,"bad"]})", R"({"point":[1,2.5]})", R"({"point":[1,2,3]})",
    R"({"point":[1,2147483648]})", R"({"point":[1,2]}junk)", R"({"point":[1,2])",
    R"({"roi":[1e50,0,2,3]})", R"({"roi":[0,0,2,-1]})", R"({"roi":[0,0,2,true]})"})
  {
    if (parse_selection(bad)) {throw std::runtime_error(std::string("accepted: ") + bad);}
  }
  SelectionRequest requests;
  requests.submit_roi(R"({"roi":[1,2,3,4]})", 1);
  requests.submit_roi(R"({"roi": [5.5,6,7,8]})", 2);
  for (const auto * bad : {R"({"reset":false})", R"({"point":[12,34]})",
    R"({"roi":[0,0,1,2]})", R"({"roi":[0,0,3,4,5]})",
    R"({"roi":[0,0,3]})", R"({"roi":[nan,0,3,4]})"})
  {
    if (requests.submit_roi(bad, 2)) {throw std::runtime_error("invalid ROI accepted");}
  }
  const auto latest = requests.consume();
  if (!latest.begin || latest.roi != cv::Rect2f(5.5f, 6, 7, 8)) {
    throw std::runtime_error("latest valid ROI lost");
  }
  requests.begin();
  const auto retry = requests.consume();
  if (!retry.begin || retry.roi) {throw std::runtime_error("begin replayed ROI");}
  requests.submit_roi(R"({"roi":[1,2,3,4]})", 1);
  requests.submit_roi(R"({"reset":true})", 1);
  const auto clear = requests.consume();
  const auto empty = requests.consume();
  const cv::Point point{12, 34};
  const auto roi = R"({"roi":[1,2,3,4]})";
  requests.submit_selection(R"({"point":[12,34]})");
  requests.submit_roi(roi, 1);
  const auto box_last = requests.consume();
  if (!box_last.begin || !box_last.roi || box_last.point || box_last.cancel) {
    throw std::runtime_error("later ROI must replace click");
  }
  requests.submit_roi(roi, 1);
  requests.submit_selection(R"({"point":[12,34]})");
  requests.begin();
  if (requests.submit_selection(roi) || requests.submit_selection(R"({"reset":false})")) {
    throw std::runtime_error("invalid click topic payload accepted");
  }
  const auto click_last = requests.consume();
  if (click_last.point != point || click_last.roi || click_last.begin || click_last.cancel) {
    throw std::runtime_error("later click must replace ROI despite delayed begin");
  }
  requests.submit_roi(roi, 1);
  requests.submit_selection(R"({"reset":true})");
  requests.submit_roi(R"({"reset":true})", 1);
  const auto cancel = requests.consume();
  if (!cancel.cancel || cancel.begin || cancel.point || requests.consume().cancel) {
    throw std::runtime_error("ROI clear must preserve cancellation exactly once");
  }
  if (clear.begin || !clear.roi || !clear.roi->empty() || empty.begin || empty.roi) {
    throw std::runtime_error("reset must supersede ROI exactly once");
  }
}

void track_panel_test()
{
  using namespace flylab_vision;
  using namespace std::chrono_literals;
  TrackPanel panel;
  const auto t = TrackPanel::Clock::time_point{} + 1s;
  if (!panel.due(false, t) || panel.due(false, t + 32ms) || !panel.due(true, t + 32ms) ||
    panel.due(false, t + 33ms) || !panel.due(false, t + 65ms))
  {
    throw std::runtime_error("track panel throttle");
  }
  const auto fields = [](std::ostringstream & os) {os << R"("count":2)";};
  const auto lost = TrackPanel::json("track", {true, "LOST"}, 10, 20, {}, fields);
  if (lost != R"({"src":"track","sel":1,"track_state":"LOST","state":"LOST","count":2,)"
    R"("w":10,"h":20,"follow":0,"pitch":null,"dist":null,"dist_h":null,"tlat":null,"tlon":null})")
  {
    throw std::runtime_error("track panel missing measurements: " + lost);
  }
  const auto active = TrackPanel::json("track", {true, "TRACK"}, 10, 20,
    {true, 1.5, 10, 8, 20.123456, -30.25}, fields);
  if (active.find(R"("follow":1,"pitch":1.5,"dist":10.0,"dist_h":8.0,)"
    R"("tlat":20.123456,"tlon":-30.250000})") == std::string::npos)
  {
    throw std::runtime_error("track panel precision: " + active);
  }
}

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
  flylab_vision::AnnotationBuilder out("track");
  if (out.serialize() != R"({"algo":"track","items":[]})") {
    throw std::runtime_error("empty annotations");
  }
  const std::string label = "目标 \"A\"\\B\n\t";
  out.box({1, 2, 3, 4}, label, {0, 255, 255});
  out.roi({5, 6, 7, 8});
  out.polygon({{0, 0}, {4, 0}}, {1, 2, 3}, 0.45);  // degenerate
  out.polygon({{0, 0}, {4, 0}, {2, 5}}, {1, 2, 3}, 0.45);
  out.text({2.5, -4}, label, {1, 2, 3});
  Json::Value document;
  std::istringstream json(out.serialize());
  json >> document;
  const auto & items = document["items"];
  if (items.size() != 4 || items[0]["label"].asString() != label ||
    items[1]["points"].size() != 4 || items[1]["points"][2][0].asDouble() != 12 ||
    items[1].isMember("fill") || !items[1]["close"].asBool() ||
    items[2]["points"].size() != 3 || !items[2]["fill"].asBool() ||
    items[2]["fill_alpha"].asDouble() != 0.45 || items[2]["color"][0].asInt() != 3 ||
    items[3]["color"] != items[2]["color"] || items[3]["text"].asString() != label ||
    items[3]["pos"][0].asDouble() != 2.5)
  {
    throw std::runtime_error("annotation protocol");
  }
  panel_test();
  request_test();
  track_panel_test();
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
