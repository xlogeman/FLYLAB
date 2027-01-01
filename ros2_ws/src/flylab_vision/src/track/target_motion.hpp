#pragma once

#include <opencv2/video/tracking.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace flylab_vision
{
// 每个处理帧一步。背景稀疏光流 + RANSAC 估计平移、旋转和缩放。
class TargetMotion
{
public:
  void start(const cv::Mat & frame, cv::Rect2f box, bool compensate)
  {
    filter_.init(4, 2);
    filter_.transitionMatrix = (cv::Mat_<float>(4, 4) <<
      1, 0, 1, 0, 0, 1, 0, 1, 0, 0, 1, 0, 0, 0, 0, 1);
    cv::setIdentity(filter_.measurementMatrix);
    cv::setIdentity(filter_.processNoiseCov, cv::Scalar(2));
    cv::setIdentity(filter_.measurementNoiseCov, cv::Scalar(9));
    cv::setIdentity(filter_.errorCovPost, cv::Scalar(36));
    filter_.statePost.at<float>(0) = box.x + box.width / 2;
    filter_.statePost.at<float>(1) = box.y + box.height / 2;
    size_ = box.size();
    previous_.release();
    if (compensate) {
      previous_ = thumbnail(frame);
    }
  }

  cv::Rect2f predict(const cv::Mat & frame)
  {
    auto & state = filter_.statePost;
    if (!previous_.empty()) {
      auto next = thumbnail(frame);
      if (next.size() == previous_.size()) {
        compensate(next, static_cast<float>(frame.cols) / next.cols);
      }
      previous_ = next;
    }
    filter_.predict();
    return {state.at<float>(0) - size_.width / 2, state.at<float>(1) - size_.height / 2,
      size_.width, size_.height};
  }

  void correct(cv::Rect2f box)
  {
    filter_.correct((cv::Mat_<float>(2, 1) <<
      box.x + box.width / 2, box.y + box.height / 2));
    size_ = box.size();
  }

private:
  static cv::Mat thumbnail(const cv::Mat & frame)
  {
    cv::Mat small, gray;
    const double scale = std::min(1., 400. / frame.cols);
    cv::resize(frame, small, {}, scale, scale, cv::INTER_AREA);
    cv::cvtColor(small, gray, cv::COLOR_BGR2GRAY);
    return gray;
  }

  void compensate(const cv::Mat & next, float scale)
  {
    auto & s = filter_.statePost;
    cv::Mat mask(previous_.size(), CV_8U, cv::Scalar(255));
    cv::rectangle(mask, cv::Rect(
        cvRound((s.at<float>(0) - size_.width / 2) / scale),
        cvRound((s.at<float>(1) - size_.height / 2) / scale),
        cvRound(size_.width / scale), cvRound(size_.height / scale)), 0, -1);
    std::vector<cv::Point2f> points, flow, from, to;
    cv::goodFeaturesToTrack(previous_, points, 100, 0.015, 8, mask);
    if (points.size() < 10) {return;}
    std::vector<uchar> valid;
    std::vector<float> error;
    cv::calcOpticalFlowPyrLK(previous_, next, points, flow, valid, error);
    for (size_t i = 0; i < points.size(); ++i) {
      if (valid[i] && error[i] < 24) {
        from.push_back(points[i]);
        to.push_back(flow[i]);
      }
    }
    if (from.size() < 10) {return;}
    cv::Mat inliers;
    const auto m = cv::estimateAffinePartial2D(from, to, inliers, cv::RANSAC, 2.0);
    if (m.empty() || cv::countNonZero(inliers) < std::max(8., from.size() * 0.6)) {return;}
    const float a = m.at<double>(0, 0), b = m.at<double>(1, 0);
    const float zoom = std::hypot(a, b);
    if (zoom < 0.85f || zoom > 1.15f || a < 0.8f) {return;}
    const cv::Matx22f rotation(a, -b, b, a);
    const cv::Vec2f shift(m.at<double>(0, 2) * scale, m.at<double>(1, 2) * scale);
    if (cv::norm(shift) > 0.4 * next.cols * scale) {return;}
    const auto p = rotation * cv::Vec2f(s.at<float>(0), s.at<float>(1)) + shift;
    const auto v = rotation * cv::Vec2f(s.at<float>(2), s.at<float>(3));
    s.at<float>(0) = p[0];
    s.at<float>(1) = p[1];
    s.at<float>(2) = v[0];
    s.at<float>(3) = v[1];
    size_ = size_ * zoom;
  }

  cv::KalmanFilter filter_;
  cv::Mat previous_;
  cv::Size2f size_;
};
}  // namespace flylab_vision
