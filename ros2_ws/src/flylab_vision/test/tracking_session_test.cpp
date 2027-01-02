#include "detect/yolo_detector.hpp"
#include "segment/mask_hit.hpp"
#include "track/target_selection.hpp"
#include "track/tracking_status.hpp"
#include <stdexcept>
#include <type_traits>
#include "track/target_motion.hpp"
#include "track/reid_encoder.hpp"
#include <numeric>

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
  const TrackCandidates view(dets);
  check(view.size() == dets.size() && &view[2].box == &dets[2].box &&
    &view[2].name == &dets[2].name, "candidate view borrows original fields");
  static_assert(!std::is_constructible_v<TrackCandidates, std::vector<Detection> &&>);
  TrackingSession lock;
  int warnings = 0;
  TrackParams params;
  params.iou_gate = 0;  // 同时比较两个同类候选，不能靠位置筛选通过测试
  lock.configure_yolo(cfg, params, TrackingSession::LoadFailure::FallBackToLight, [&](const std::string &) {++warnings;});
  check(!update_selection<Detection>(lock, frame, dets), "browse");
  std::swap(dets[1], dets[2]);
  check(update_selection<Detection>(lock, frame, dets, &right) == &dets[1], "select");
  std::swap(dets[1], dets[2]);
  check(update_selection<Detection>(lock, frame, dets) == &dets[2], "original instance after reorder");
  check(!update_selection<Detection>(lock, frame, {dets[1]}) && lock.locked(), "wrong class");
  check(!update_selection<Detection>(lock, frame, {}) && lock.locked(), "lost");
  check(update_selection<Detection>(lock, frame, dets) == &dets[2], "reacquire");
  check(update_selection<Detection>(lock, frame, dets, &left) == &dets[0], "switch");
  check(update_selection<Detection>(lock, frame, dets) == &dets[0], "switched appearance");
  lock.reset();
  check(!lock.locked() && !update_selection<Detection>(lock, frame, dets) && !warnings, "reset or load failure");

  TrackingSession fallback;
  fallback.configure_yolo({}, params, TrackingSession::LoadFailure::FallBackToLight, [&](const std::string &) {++warnings;});
  check(!update_selection(fallback, frame, dets) && !warnings, "lazy load");
  check(update_selection(fallback, frame, dets, &left) == &dets[0], "load fallback");
  check(update_selection(fallback, frame, dets) == &dets[0] && warnings == 1, "fallback update");
}

template<class Detection>
void light_paths_test()
{
  cv::Mat frame(128, 256, CV_8UC3, cv::Scalar::all(0));
  const cv::Point click(20, 20), blank(-1, -1);
  std::vector<Detection> dets(2);
  dets[0].box = {0, 0, 40, 40};
  dets[1].box = {180, 0, 40, 40};
  dets[0].class_id = dets[1].class_id = 1;
  dets[0].conf = 0.8f;
  dets[1].conf = 0.99f;
  enum Path {Manual, Disabled, LoadFailure};
  for (auto path : {Manual, Disabled, LoadFailure}) {
    TrackingSession lock;
    int warnings = 0;
    lock.configure_yolo({}, {}, TrackingSession::LoadFailure::FallBackToLight, [&](const std::string &) {++warnings;}, {}, path != Disabled);
    if (path == Manual) {lock.set_profile(TrackProfile::Light);}
    if (path == Disabled) {lock.set_profile(TrackProfile::Enhanced);}
    check(update_selection<Detection>(lock, frame, dets, &click) == &dets[0], "light select");
    check(update_selection<Detection>(lock, frame, dets, &blank) == &dets[0], "blank preserves selection");
    check(!update_selection<Detection>(lock, frame, {dets[1]}) && lock.locked(), "no distant substitution");
    check(std::string(lock.phase()) == "LOST", "shared lost state");
    check(lock.performance(FrameMetrics{}).find(R"("profile":"light")") !=
      std::string::npos, "report effective profile");
    check(update_selection<Detection>(lock, frame, dets) == &dets[0], "original instance");
    lock.reset();
    check(!lock.locked() && !update_selection<Detection>(lock, frame, dets), "light reset");
    check(update_selection<Detection>(lock, frame, dets, &click) && warnings == (path == LoadFailure ? 1 : 0),
      "no repeated model load");
    if (path == LoadFailure) {
      lock.set_profile(standalone_profile);
      check(lock.locked() && update_selection<Detection>(lock, frame, dets) && warnings == 1, "retry keeps target");
      check(update_selection<Detection>(lock, frame, dets, &click) && warnings == 2, "retry once on hit");
      check(update_selection<Detection>(lock, frame, dets, &click) && warnings == 2, "retry consumed");
    }
    lock.set_profile(TrackProfile::Standard);
    check(lock.locked() == (path == Disabled), "disabled stays light");
    if (path == LoadFailure) {
      check(update_selection<Detection>(lock, frame, dets, &click) && warnings == 3, "explicit profile retry");
    }
  }
}

void profile_contract_test()
{
  check(!parse_profile("") && !parse_profile("unknown"), "ignore invalid profile");
  check(TrackParams{}.profile == TrackProfile::Enhanced, "standalone default");
  for (const auto & from : profile_specs) {
    check(parse_profile(profile_name(from.profile)) == from.profile, "profile round trip");
    const auto json = FrameMetrics{}.json({}, from.profile, from.profile);
    check(json.find(from.reid ? R"("reid":1)" : R"("reid":0)") != std::string::npos,
      "effective ReID flag");
    for (const auto & to : profile_specs) {
      check(requires_reselection(from.profile, to.profile) ==
        ((from.profile == TrackProfile::Light) != (to.profile == TrackProfile::Light)),
        "profile transition");
    }
  }
  std::ostringstream out;
  out << TrackingStatus{true, "LOST"};
  check(out.str() == R"("sel":1,"track_state":"LOST")", "lost selection status");
}

void motion_test()
{
  cv::Mat frame(200, 320, CV_8UC3);
  cv::randu(frame, 0, 255);
  cv::Mat moved;
  const cv::Mat shift = (cv::Mat_<double>(2, 3) << 1, 0, 8, 0, 1, 3);
  cv::warpAffine(frame, moved, shift, frame.size());
  TargetMotion motion;
  motion.start(frame, {60, 50, 30, 40}, true);
  auto box = motion.predict(moved);
  check(std::abs(box.x - 68) < 1 && std::abs(box.y - 53) < 1, "background motion");
  motion.start(frame, {60, 50, 30, 40}, false);
  for (int i = 1; i <= 5; ++i) {
    motion.predict(frame);
    motion.correct({60.f + 4 * i, 50, 30, 40});
  }
  check(std::abs(motion.predict(frame).x - 84) < 2, "constant velocity");
}

void recovery_test(const ReidConfig & cfg)
{
  TrackParams params;
  params.match_thres = params.recovery_thres = 0.995f;
  params.search_after = 2;
  params.camera_motion = false;
  YoloTracker tracker(cfg, params);
  cv::Mat frame(96, 288, CV_8UC3);
  cv::randu(frame, 0, 255);
  YoloDetection left{{0, 0, 96, 96}, 1, "a", 0.9f};
  YoloDetection right{{192, 0, 96, 96}, 1, "b", 0.8f};
  const std::vector<YoloDetection> both{left, right}, duplicates{right, right}, single{right};
  TrackingSession session;
  session.configure_yolo(cfg, params, TrackingSession::LoadFailure::RejectSelection, {});
  const auto click = session.select_at(frame, duplicates, {220, 50});
  check(click.outcome == TrackingSession::Click::Selected, "duplicate click");
  auto initial = TrackingSession::initial_observation(duplicates, click.index);
  check(initial.has && initial.detection_index == 0 && initial.box == right.box &&
    initial.name == right.name && initial.conf == right.conf, "initial observation");
  session.begin_frame();
  check(session.update(frame, duplicates).lost, "ambiguity applies on next frame");
  check(tracker.set_target(frame, left.box, 1), "initialize");
  frame(cv::Rect(0, 0, 96, 96)).copyTo(frame(cv::Rect(192, 0, 96, 96)));
  frame(cv::Rect(0, 0, 96, 96)).setTo(0);
  tracker.begin_frame();
  check(tracker.update(frame, both).detection_index == 1, "local fail global hit");
  check(tracker.metrics().crops == 2 && tracker.metrics().reid_ms > 0 &&
    tracker.metrics().similarity > 0.99f, "local and remote measurements");
  tracker.begin_frame();
  auto st = tracker.update(frame, duplicates);
  check(st.lost && !st.searching && !st.has && st.missed == 1, "ambiguous");
  tracker.begin_frame();
  st = tracker.update(frame, {});
  check(tracker.metrics().missed == 2 && tracker.metrics().crops == 0 &&
    tracker.metrics().similarity < 0 && tracker.metrics().reid_ms == 0, "clear stale metrics");
  check(st.searching && st.lost && st.detection_index == -1, "search");
  st = tracker.update(frame, single);
  check(st.has && !st.searching && !st.missed, "recover");
  tracker.reset();
  st = tracker.update(frame, single);
  check(!st.has && !st.lost && !st.searching, "idle");
}

void encoder_test(const ReidConfig & cfg)
{
  ReidEncoder encoder(cfg);
  cv::Mat frame(80, 140, CV_8UC3);
  cv::RNG rng(42);
  rng.fill(frame, cv::RNG::UNIFORM, 0, 256);
  const auto clipped = encoder.encode(frame, {-20, 10, 60, 64});
  const auto exact = encoder.encode(frame, {0, 10, 40, 64});
  check(!clipped.empty() && clipped.size() == exact.size(), "clipped embedding size");
  const float norm = std::inner_product(exact.begin(), exact.end(), exact.begin(), 0.f);
  const float cosine = std::inner_product(exact.begin(), exact.end(), clipped.begin(), 0.f);
  check(std::abs(norm - 1.f) < 1e-4f && std::abs(cosine - 1.f) < 1e-4f,
    "clipped crop preserves normalized identity");
  check(encoder.encode(frame, {141, 0, 40, 64}).empty() &&
    encoder.encode(frame, {0, 0, 1, 20}).empty(), "invalid crops rejected");
}

void crossing_test(const ReidConfig & cfg)
{
  // Same class, higher-confidence distractor. The two swap sides behind an occluder.
  TrackParams params;
  params.camera_motion = false;
  params.search_after = 2;
  params.match_thres = params.recovery_thres = 0.995f;
  YoloTracker tracker(cfg, params);
  cv::Mat frame(96, 320, CV_8UC3, cv::Scalar::all(0));
  cv::Mat texture(96, 64, CV_8UC3);
  cv::RNG rng(123);
  rng.fill(texture, cv::RNG::UNIFORM, 0, 256);
  YoloDetection target{{0, 0, 64, 96}, 0, "person", 0.75f};
  YoloDetection other{{256, 0, 64, 96}, 0, "person", 0.99f};
  auto draw = [&](int x) {
      frame.setTo(0);
      target.box.x = static_cast<float>(x);
      texture.copyTo(frame(cv::Rect(x, 0, 64, 96)));
    };
  auto step = [&](const std::vector<YoloDetection> & choices) {
      tracker.begin_frame();
      return tracker.update(frame, choices);
    };
  draw(0);
  check(tracker.select_detection(frame, target), "crossing init");
  draw(32);
  other.box.x = 128;
  const auto before = step({other, target});
  check(before.has && before.detection_index == 1, "approach keeps identity");
  frame.setTo(0);
  other.box = before.box;
  const auto hidden = step({other});
  check(hidden.lost && !hidden.has && !hidden.searching && hidden.box == before.box &&
    hidden.missed == 1 && tracker.tracking(), "occluder must not replace target");
  const auto search = step({});
  check(search.searching && search.missed == 2 && search.box == before.box &&
    tracker.metrics().crops == 0, "occlusion enters search");
  check(step({other}).searching && tracker.metrics().gallery == 0,
    "distractor alone cannot end search");
  draw(224);
  const auto after = step({target, other});
  check(after.has && !after.missed && !after.searching && after.detection_index == 0 &&
    after.box == target.box && tracker.metrics().crops == 2, "reacquire across crossing");
  draw(240);
  check(step({other, target}).detection_index == 1, "resume local tracking after recovery");
}

void association_test()
{
  cv::Mat frame(128, 160, CV_8UC3, cv::Scalar::all(0));
  const YoloDetection target{{20, 20, 64, 64}, 1, "a", 0.8f};
  auto other = target;
  other.class_id = 2;
  other.conf = 0.99f;
  auto shifted = target;
  shifted.box.x += 12;
  TrackParams params;
  params.profile = TrackProfile::Light;
  params.max_scan = 1;
  YoloTracker limited({}, params);
  check(limited.set_target(frame, target.box, 1), "limited init");
  const std::vector<YoloDetection> candidates{other, shifted, target}, tied{target, shifted, target};
  const auto first = limited.update(frame, candidates);
  check(first.has && first.detection_index == 1, "filter before stable candidate limit");
  params.max_scan = 3;
  YoloTracker tracker({}, params);
  check(tracker.set_target(frame, target.box, 1), "association init");
  const auto hit = tracker.update(frame, candidates);
  check(hit.has && hit.detection_index == 2, "best overlap keeps original index");
  const auto tie = tracker.update(frame, tied);
  check(tie.lost && tie.missed == 1 && tie.box == hit.box && tie.detection_index == -1,
    "equal best scores preserve last box without selecting an instance");
}

void profile_test(const ReidConfig & cfg)
{
  cv::Mat frame(128, 160, CV_8UC3);
  cv::randu(frame, 0, 255);
  YoloDetection d{{20, 20, 64, 64}, 1, "a", 0.9f};
  const std::vector<YoloDetection> single{d}, duplicates{d, d};
  YoloTracker tracker(cfg);
  tracker.set_profile(TrackProfile::Standard);
  check(tracker.set_target(frame, d.box, 1), "standard init");
  for (int crops : {1, 1, 1, 0, 0, 0, 1}) {
    tracker.begin_frame();
    check(tracker.update(frame, single).has && tracker.metrics().crops == crops, "cadence");
  }
  tracker.begin_frame();
  check(tracker.update(frame, duplicates).lost && tracker.metrics().crops == 2, "force verify");
  for (auto profile : {TrackProfile::Stabilized, TrackProfile::Enhanced}) {
    tracker.set_profile(profile);
    for (int i = 0; i < 3; ++i) {
      tracker.begin_frame();
      check(tracker.update(frame, single).has && tracker.metrics().crops == 1, "keep target");
    }
  }
  TrackParams motion;
  for (auto mode : {TrackProfile::Light, TrackProfile::Standard,
    TrackProfile::Stabilized, TrackProfile::Enhanced})
  {
    motion.profile = mode;
    motion.camera_motion = true;
    check(motion.use_camera_motion() ==
      (mode == TrackProfile::Stabilized || mode == TrackProfile::Enhanced), "motion profile");
    motion.camera_motion = false;
    check(!motion.use_camera_motion(), "explicit motion disable");
  }
  tracker.set_profile(TrackProfile::Light);
  check(!tracker.update(frame, single).has, "switch resets");
  check(tracker.set_target(frame, d.box, 1), "light init");
  check(tracker.update(frame, single).has && tracker.metrics().crops == 0, "light");
  tracker.set_profile(TrackProfile::Standard);
  check(!tracker.update(frame, single).has, "no stale identities");
  TrackingSession selection;
  selection.configure_yolo({}, {}, TrackingSession::LoadFailure::FallBackToLight, [](const std::string &) {throw std::runtime_error("load");});
  selection.set_profile(TrackProfile::Light);
  const cv::Point click(30, 30);
  check(update_selection(selection, frame, single, &click) != nullptr, "model-free selection");
}

void interface_test(const ReidConfig & cfg, const ORTrackConfig & orcfg)
{
  cv::Mat frame(240, 320, CV_8UC3);
  cv::randu(frame, 0, 255);
  const YoloDetection d{{90, 60, 60, 90}, 2, "car", 0.9f};
  TrackParams light;
  light.profile = TrackProfile::Light;
  const std::vector<YoloDetection> single{d};
  std::vector<std::unique_ptr<ITargetTracker>> engines;
  engines.push_back(make_tracker({}, light));
  engines.push_back(make_tracker(cfg, TrackParams{}));
  engines.push_back(make_tracker(orcfg));
  for (size_t i = 0; i < engines.size(); ++i) {
    auto & engine = *engines[i];
    check(!engine.tracking(), "idle engine");
    check(engine.select_detection(frame, d) && engine.tracking(), "detection init");
    engine.begin_frame();
    const auto st = engine.update(frame, single);
    check(st.has && std::string(st.phase()) == "TRACK", "shared result");
    check(st.detection_index == (i == 2 ? -1 : 0), "template never invents mask index");
    engine.reset();
    check(!engine.tracking() && !engine.update(frame, {}).has, "shared reset");
    check(engine.set_target(frame, d.box), "raw ROI");
    if (i == 2) {check(engine.update(frame, {}).has, "template without detector");}
  }
}

void session_test(const ORTrackConfig & config)
{
  cv::Mat frame(200, 320, CV_8UC3);
  cv::randu(frame, 0, 255);
  const cv::Rect2f left(20, 40, 60, 80), right(200, 40, 60, 80);
  TrackingSession session;
  session.configure_fixed(make_tracker(config));
  check(!session.status(true).selected && session.status(true).phase == "SELECTED",
    "pending ROI is not a target");
  std::vector<YoloDetection> choices(2);
  choices[0].box = left;
  choices[1].box = right;
  using Click = TrackingSession::Click;
  check(session.select_at(frame, choices, {30, 50}).outcome == Click::Selected &&
    session.status().selected && session.status().phase == "TRACK" &&
    session.last_box() == left, "template click");
  check(session.select_at(frame, choices, {0, 0}).outcome == Click::Blank &&
    session.locked() && session.last_box() == left, "blank keeps template");
  const auto replacement = session.select_at(frame, choices, {220, 50});
  check(replacement.outcome == Click::Selected && replacement.index == 1 &&
    session.last_box() == right, "replace template without stale box");
  check(!session.set_profile(TrackProfile::Enhanced) && session.locked(),
    "YOLO profiles must not reset template tracking");
  session.reset();
  check(!session.locked() && std::string(session.phase()) == "IDLE", "template reset");
  check(session.select(frame, right), "reselect template");
  const auto result = session.update(frame, {});
  check(result.has && result.box.x > frame.cols / 2 && result.detection_index == -1,
    "new template must replace the previous one");

  int errors = 0;
  session.configure_yolo({}, {}, TrackingSession::LoadFailure::RejectSelection, {},
    [&](const std::string &) {++errors;});
  check(!session.locked() && !errors, "reconfigure drops target without eager loading");
  check(!session.select(frame, left) && !session.locked() && errors == 1,
    "reject missing ReID without fallback");
  check(session.set_profile(TrackProfile::Light) && session.select(frame, right),
    "light selection after rejection");
  session.update(frame, {});
  check(session.status().phase == "LOST" && session.status().selected &&
    session.last_box() == right, "lost retains last observation");
  choices[0].box = {0, 0, 1, 1};
  check(session.select_at(frame, choices, {0, 0}).outcome == Click::Failed &&
    !session.locked() && session.last_box().empty() && session.status().phase == "IDLE",
    "invalid replacement clears target");
}

int main(int argc, char ** argv)
{
  check(argc == 3, "expected ReID model path");
  ReidConfig cfg;
  cfg.model_path = argv[1];
  interface_test(cfg, ORTrackConfig{argv[2], false});
  session_test(ORTrackConfig{argv[2], false});
  profile_contract_test();
  motion_test();
  light_paths_test<YoloDetection>();
  light_paths_test<YoloSegmentDetection>();
  encoder_test(cfg);
  crossing_test(cfg);
  recovery_test(cfg);
  profile_test(cfg);
  association_test();
  exercise<YoloDetection>(cfg);
  exercise<YoloSegmentDetection>(cfg);
}
