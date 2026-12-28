// Copyright 2026 flylab
#include <gtest/gtest.h>
#include <flylab_control/offboard/px4_offboard_client.hpp>
#include <Eigen/Geometry>
#include <chrono>
#include <thread>

namespace flylab_control
{
using namespace std::chrono_literals;

TEST(AttitudeThrust, BothTransports)
{
  using Mav = mavros_msgs::msg::AttitudeTarget;
  using Att = px4_msgs::msg::VehicleAttitudeSetpoint;
  using Mode = px4_msgs::msg::OffboardControlMode;
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  // Never publish test commands to the flight topics.
  rclcpp::NodeOptions options;
  options.context(context).arguments({
    "--ros-args", "-r", "/mavros/setpoint_raw/attitude:=/flylab_test/mav",
    "-r", "/fmu/in/vehicle_attitude_setpoint:=/flylab_test/att",
    "-r", "/fmu/in/offboard_control_mode:=/flylab_test/mode"});
  auto node = std::make_shared<rclcpp::Node>("test_attitude_thrust", options);
  rclcpp::ExecutorOptions exec_options;
  exec_options.context = context;
  rclcpp::executors::SingleThreadedExecutor exec(exec_options);
  exec.add_node(node);
  Px4OffboardClientMavros mav(*node);
  Px4OffboardClientUxrce dds(*node);
  Mav::SharedPtr m;
  Att::SharedPtr a;
  Mode::SharedPtr mode;
  auto qos = rclcpp::SensorDataQoS();
  auto sm = node->create_subscription<Mav>("/flylab_test/mav", qos, [&](Mav::SharedPtr v) {m = v;});
  auto sa = node->create_subscription<Att>("/flylab_test/att", qos, [&](Att::SharedPtr v) {a = v;});
  auto sh = node->create_subscription<Mode>("/flylab_test/mode", qos, [&](Mode::SharedPtr v) {mode = v;});
  for (int i = 0; i < 300 && (!sm->get_publisher_count() ||
    !sa->get_publisher_count() || !sh->get_publisher_count()); ++i)
  {
    std::this_thread::sleep_for(10ms);
  }
  for (Px4OffboardClientBase * client :
    {static_cast<Px4OffboardClientBase *>(&mav), static_cast<Px4OffboardClientBase *>(&dds)})
  {
    EXPECT_FALSE(client->sendAttitudeThrustENU({0, 0, 0, 0, 0.5}));
    EXPECT_FALSE(client->sendAttitudeThrustENU({2, 0, 0, 0, 0.5}));
    EXPECT_FALSE(client->sendAttitudeThrustENU({NAN, 0, 0, 0, 0.5}));
    for (double thrust : {-0.1, 1.1, double(NAN), double(INFINITY)}) {
      EXPECT_FALSE(client->sendAttitudeThrustENU({1, 0, 0, 0, thrust}));
    }
  }
  exec.spin_some();
  EXPECT_FALSE(m || a || mode);
  const Eigen::Quaterniond q = Eigen::Quaterniond(4, 1, 2, 3).normalized();
  const Px4OffboardClientBase::AttitudeThrustENU target{q.w(), q.x(), q.y(), q.z(), 0.42};
  for (int i = 0; i < 200 && !(m && a && mode && a->timestamp == mode->timestamp); ++i) {
    ASSERT_TRUE(mav.sendAttitudeThrustENU(target));
    ASSERT_TRUE(dds.sendAttitudeThrustENU(target));
    std::this_thread::sleep_for(10ms);
    exec.spin_some();
  }
  ASSERT_TRUE(m && a && mode);
  EXPECT_EQ(m->type_mask, 7);
  EXPECT_FLOAT_EQ(m->thrust, 0.42f);
  EXPECT_NEAR(m->orientation.w, q.w(), 1e-12);
  EXPECT_NEAR(m->orientation.x, q.x(), 1e-12);
  EXPECT_NEAR(m->orientation.y, q.y(), 1e-12);
  EXPECT_NEAR(m->orientation.z, q.z(), 1e-12);
  EXPECT_TRUE(mode->attitude);
  EXPECT_FALSE(mode->position || mode->velocity || mode->acceleration ||
    mode->body_rate || mode->thrust_and_torque || mode->direct_actuator);
  EXPECT_EQ(mode->timestamp, a->timestamp);
  EXPECT_GT(a->timestamp, 0u);
  EXPECT_FLOAT_EQ(a->thrust_body[0], 0);
  EXPECT_FLOAT_EQ(a->thrust_body[1], 0);
  EXPECT_FLOAT_EQ(a->thrust_body[2], -0.42f);
  Eigen::Matrix3d world, body;
  world << 0, 1, 0, 1, 0, 0, 0, 0, -1;
  body << 1, 0, 0, 0, -1, 0, 0, 0, -1;
  const Eigen::Quaterniond actual(a->q_d[0], a->q_d[1], a->q_d[2], a->q_d[3]);
  EXPECT_TRUE(actual.toRotationMatrix().isApprox(world * q.toRotationMatrix() * body, 1e-6));
}
}  // namespace flylab_control
