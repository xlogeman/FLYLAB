#pragma once
#include <nav_msgs/msg/odometry.hpp>
#include <quadrotor_msgs/msg/position_command.hpp>
#include <sstream>
#include <iomanip>
#include <cmath>
using Odom = nav_msgs::msg::Odometry;
using Cmd = quadrotor_msgs::msg::PositionCommand;
template<typename V>
void xyz(std::ostream &s, const V &v) {
  s << ',' << v.x << ',' << v.y << ',' << v.z;
}

inline std::string tracking_row(const Odom &m, const Cmd &c, int64_t odom_time,
                                int64_t command_time, uint64_t sequence, double max_age_ms) {
  const auto &p = m.pose.pose.position;
  const auto &v = m.twist.twist.linear;
  const double age = (odom_time - command_time) / 1e6;
  std::ostringstream row;
  row << std::setprecision(16) << odom_time << ',' << command_time << ','
      << sequence << ',' << c.trajectory_id << ',' << age << ',' << (age > max_age_ms);
  xyz(row, c.position); xyz(row, p);
  xyz(row, c.velocity); xyz(row, v);
  const double x = p.x-c.position.x, y = p.y-c.position.y, z = p.z-c.position.z;
  const double speed = std::hypot(c.velocity.x, c.velocity.y);
  row << ',' << std::hypot(x,y,z) << ',' << std::hypot(x,y) << ',' << z
      << ',' << std::hypot(v.x-c.velocity.x,v.y-c.velocity.y,v.z-c.velocity.z);
  if (speed > 1e-3)
    row << ',' << (x*c.velocity.x+y*c.velocity.y)/speed
        << ',' << (y*c.velocity.x-x*c.velocity.y)/speed;
  else row << ",,";
  const auto &q = m.pose.pose.orientation;
  row << ',';
  if (std::abs(q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z-1) < .01) {
    const auto yaw = std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));
    row << std::remainder(yaw-c.yaw, 2*M_PI);
  }
  return row.str();
}
