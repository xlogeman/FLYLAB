#pragma once
#include <nav_msgs/msg/odometry.hpp>
#include <quadrotor_msgs/msg/position_command.hpp>
#include <sstream>
#include <iomanip>
#include <cmath>
// 跟踪误差行: odom 实测 vs 最近一条规划指令, 一条 odom 出一行 (频率随 odom)
// cmd_age 超过 max_age_ms 记 stale=1, 生成摘要时剔除 (规划器停发后误差无意义)
// 误差列: 位置(总/水平/垂直) / 速度差 / 沿航迹与横向分量 (按指令速度方向投影) / 偏航差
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
  if (speed > 1e-3)   // 指令速度近似为零时投影方向无意义, 留空
    row << ',' << (x*c.velocity.x+y*c.velocity.y)/speed
        << ',' << (y*c.velocity.x-x*c.velocity.y)/speed;
  else row << ",,";
  const auto &q = m.pose.pose.orientation;
  row << ',';
  // 四元数未归一 (初始态常见) 则偏航差留空; remainder 归到 [-pi, pi]
  if (std::abs(q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z-1) < .01) {
    const auto yaw = std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));
    row << std::remainder(yaw-c.yaw, 2*M_PI);
  }
  return row.str();
}
