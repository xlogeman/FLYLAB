#include <gtest/gtest.h>
#include <flylab_control/controllers/teleop/so3_teleop.hpp>
namespace flylab_control
{
namespace
{
const So3Config cfg{{2, 2, 4}, {3, 3, 4}, 0.5, M_PI / 12};
TEST(So3Teleop, LiveSpeedChange)
{
  So3State state;
  So3Teleop m(cfg, state.position, 0, {5, 1, 1.5});
  for (const auto & speed : {std::pair{5., 1.}, std::pair{15., 5.}, std::pair{5., 1.}}) {
    const auto start = m.reference().position;
    m.setSpeedLimits(speed.first, speed.second);
    EXPECT_EQ(start, m.reference().position);
    for (int i = 0; i < 220; ++i) {
      ASSERT_TRUE(m.step(state, {1, 0, 1, 0}, 1, 0.04));
      EXPECT_LE(m.reference().acceleration.norm(), 1.500001);
      state.position = m.reference().position;
      state.velocity = m.reference().velocity;
    }
    EXPECT_DOUBLE_EQ(state.velocity.x(), speed.first);
    EXPECT_DOUBLE_EQ(state.velocity.z(), speed.second);
  }
}
TEST(So3Teleop, VehicleLimits)
{
  So3State state;
  So3Teleop m(cfg, state.position, 0, {0.4, 0.2, 0.5});
  for (int i = 0; i < 30; ++i) {
    ASSERT_TRUE(m.step(state, {1, 0, 1, 0}, 1, 0.04));
    EXPECT_LE(m.reference().acceleration.norm(), 0.500001);
  }
  EXPECT_DOUBLE_EQ(m.reference().velocity.x(), 0.4);
  EXPECT_DOUBLE_EQ(m.reference().velocity.z(), 0.2);
  EXPECT_FALSE((So3MotionLimits{1, 1, 0}.valid()));
  EXPECT_FALSE((So3MotionLimits{1, NAN, 1}.valid()));
}
TEST(So3Teleop, HoldAndCorrect)
{
  So3State state{{5, 2, 3}, {0, 0, 0}};
  So3Teleop m(cfg, state.position, M_PI_2);
  const auto hover = m.step(state, {}, 1, 0).value();
  EXPECT_DOUBLE_EQ(hover.thrust, 0.5);
  EXPECT_NEAR((hover.orientation * Eigen::Vector3d::UnitX()).y(), 1, 1e-9);
  state.position += Eigen::Vector3d(0.1, 0, -0.1);
  auto correction = m.step(state, {}, 1, 0.04).value();
  EXPECT_GT(correction.thrust, 0.5);
  EXPECT_LT((correction.orientation * Eigen::Vector3d::UnitZ()).x(), 0);
}
TEST(So3Teleop, SlewBrakeAndHold)
{
  So3State state;
  So3Teleop m(cfg, state.position, M_PI_2);
  for (int i = 0; i < 100; ++i) {
    ASSERT_TRUE(m.step(state, {1, 1, 1, 0}, 1, 0.04));
    EXPECT_LE(m.reference().acceleration.norm(), 1.500001);
    state.position = m.reference().position;
    state.velocity = m.reference().velocity;
  }
  EXPECT_NEAR(state.velocity.head<2>().norm(), 2, 1e-9);
  EXPECT_GT(state.velocity.x(), 0);
  EXPECT_GT(state.velocity.y(), 0);
  EXPECT_EQ(state.velocity.z(), 1);
  for (int i = 0; i < 50; ++i) {ASSERT_TRUE(m.step(state, {}, 1, 0.04));}
  const auto stop = m.reference().position;
  EXPECT_TRUE(m.reference().velocity.isZero());
  ASSERT_TRUE(m.step(state, {0, 0, 0, 1}, 1, 0.04));
  EXPECT_EQ(stop, m.reference().position);
  EXPECT_NEAR(m.reference().yaw, M_PI_2 + 0.04, 1e-9);
}
TEST(So3Teleop, RejectJumpAndStall)
{
  So3State state;
  So3Teleop m(cfg, state.position, 0);
  EXPECT_FALSE(m.step(state, {}, 1, 0.5));
  EXPECT_EQ(m.lastFailure(), So3Teleop::Failure::Period);
  state.position.x() = 10;
  EXPECT_FALSE(m.step(state, {}, 1, 0.04));
  EXPECT_EQ(m.lastFailure(), So3Teleop::Failure::Tracking);
  state.position.setZero();
  state.velocity.z() = 5;
  EXPECT_FALSE(m.step(state, {}, 1, 0.04));
  EXPECT_EQ(m.lastFailure(), So3Teleop::Failure::Controller);
  state.velocity.setZero();
  EXPECT_TRUE(m.step(state, {}, 1, 0.04));
  EXPECT_EQ(m.lastFailure(), So3Teleop::Failure::None);
}
}
}
