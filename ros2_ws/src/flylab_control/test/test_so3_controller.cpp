// Copyright 2026 flylab
#include <flylab_control/controllers/so3/so3_controller.hpp>
#include <gtest/gtest.h>
#include <cmath>
#include <stdexcept>

namespace flylab_control
{
namespace
{
// Synthetic parameters for dimensionless checks, not an airframe profile.
const So3Config config{{2, 3, 4}, {1, 2, 3}, 0.4, std::atan(1.0), 10};
const So3Controller controller(config);

TEST(So3, HoverAndYaw)
{
  So3Reference ref;
  ref.yaw = std::acos(0.0);
  const auto out = controller.compute({}, ref);
  ASSERT_TRUE(out);
  EXPECT_DOUBLE_EQ(out->thrust, config.hover_thrust);
  EXPECT_FALSE(out->tilt_limited || out->thrust_limited);
  EXPECT_TRUE((out->orientation * Eigen::Vector3d::UnitX()).isApprox(Eigen::Vector3d::UnitY()));
}

TEST(So3, FeedbackAndFeedforward)
{
  So3State state{{1, 1, 1}, {1, 1, 1}};
  So3Reference ref{{2, 0, 2}, {0, 2, 0}, {2, -3, 1}, 0.8};
  const auto out = controller.compute(state, ref);
  ASSERT_TRUE(out);
  const Eigen::Matrix3d r = out->orientation.toRotationMatrix();
  EXPECT_NEAR(r.determinant(), 1, 1e-12);
  EXPECT_NEAR(out->orientation.norm(), 1, 1e-12);
  EXPECT_TRUE((r.col(2) * out->thrust * 25).isApprox(Eigen::Vector3d(3, -4, 12)));
}

TEST(So3, Limits)
{
  So3Reference ref;
  ref.acceleration.x() = 50;
  auto out = controller.compute({}, ref);
  ASSERT_TRUE(out);
  EXPECT_TRUE(out->tilt_limited);
  EXPECT_FALSE(out->thrust_limited);
  EXPECT_NEAR(out->orientation.toRotationMatrix()(2, 2), std::sqrt(0.5), 1e-12);
  EXPECT_NEAR(out->thrust, 0.4 * std::sqrt(2.0), 1e-12);
  ref.acceleration = {0, 0, 30};
  out = controller.compute({}, ref);
  ASSERT_TRUE(out);
  EXPECT_TRUE(out->thrust_limited);
  EXPECT_DOUBLE_EQ(out->thrust, 1.0);
}

TEST(So3, TiltLimitScalesVerticalAccelerationButNotGravity)
{
  for (double az : {-2.0, 2.0}) {
    So3Reference ref;
    ref.acceleration = {12, 16, az};
    const auto out = controller.compute({}, ref);
    ASSERT_TRUE(out);
    ASSERT_TRUE(out->tilt_limited);
    ASSERT_FALSE(out->thrust_limited);
    const double scale = 10.0 / (20.0 - az);
    const Eigen::Vector3d expected =
      scale * ref.acceleration + Eigen::Vector3d(0, 0, config.gravity);
    const Eigen::Vector3d actual = out->orientation.toRotationMatrix().col(2) *
      (out->thrust * config.gravity / config.hover_thrust);
    EXPECT_TRUE(actual.isApprox(expected, 1e-12));
  }
}

TEST(So3, InvalidInputs)
{
  EXPECT_THROW(So3Controller{So3Config{}}, std::invalid_argument);
  auto bad = config;
  bad.kp.x() = -1;
  EXPECT_THROW(So3Controller{bad}, std::invalid_argument);
  So3Reference ref;
  ref.acceleration.z() = -config.gravity;
  EXPECT_FALSE(controller.compute({}, ref));
  ref.acceleration.z() = INFINITY;
  EXPECT_FALSE(controller.compute({}, ref));
  ref = {};
  ref.yaw = NAN;
  EXPECT_FALSE(controller.compute({}, ref));
  So3State state;
  state.velocity.y() = NAN;
  EXPECT_FALSE(controller.compute(state, {}));
}
}  // namespace
}  // namespace flylab_control
