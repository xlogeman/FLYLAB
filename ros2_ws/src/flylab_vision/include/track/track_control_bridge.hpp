#pragma once

#include <string>
#include <flylab_control/track/gimbal_servo.hpp>
#include <flylab_control/track/track_takeover.hpp>
#include "track/track_panel.hpp"

namespace flylab_vision
{
class TrackControlBridge
{
  using TrackTakeover = flylab_control::TrackTakeover;

public:
  explicit TrackControlBridge(rclcpp::Node & node) : servo_(node), takeover_(node) {}

  void notify_frame() {takeover_.notify_frame();}

  void follow(const cv::Rect2f & box, const cv::Mat & frame, bool has)
  {
    servo_.update(box, frame, has);
    takeover_.notify_target(servo_.angle_y_deg(), servo_.angle_x_deg(), has);
  }

  TrackMeasurements measurements()
  {
    TrackMeasurements result;
    result.follow = servo_.enabled();
    result.pitch = takeover_.measure_down_deg();
    result.distance = takeover_.measure_distance(&result.horizontal);
    double lat = 0, lon = 0;
    if (takeover_.measure_target_geo(&lat, &lon)) {
      result.latitude = lat;
      result.longitude = lon;
    }
    return result;
  }

  void handle(const std::string & command)
  {
    if (command.rfind("track_takeover_start", 0) == 0) {
      // 目标追踪反控 (接管控制菜单): 可带模式后缀 "track_takeover_start
      // dive_curve"=曲线打击 / " dive_straight"=直线打击 / " bodyfollow_horiz"=
      // 机体跟随-水平 (保持水平距离) / " bodyfollow_slant"=机体跟随-直线
      // (斜距半径+俯角观察角球面跟随), 不带 = 云台追踪 (悬停跟拍); 五串互不包含,
      // 顺序无关; 先开亦可, 框选锁定目标后伺服自动介入; 已接管时为模式切换
      servo_.set_enabled(true);
      takeover_.activate(
        command.find("bodyfollow_slant") != std::string::npos ?
        TrackTakeover::Mode::BodyfollowSlant :
        command.find("bodyfollow_horiz") != std::string::npos ?
        TrackTakeover::Mode::BodyfollowHoriz :
        command.find("dive_straight") != std::string::npos ?
        TrackTakeover::Mode::DiveStraight :
        command.find("dive_curve") != std::string::npos ?
        TrackTakeover::Mode::DiveCurve : TrackTakeover::Mode::Gimbal);
    } else if (command == "track_takeover_stop") {
      servo_.set_enabled(false);
      takeover_.deactivate("地面站取消");
    }
  }

private:
  flylab_control::GimbalServo servo_;
  TrackTakeover takeover_;
};
}  // namespace flylab_vision
