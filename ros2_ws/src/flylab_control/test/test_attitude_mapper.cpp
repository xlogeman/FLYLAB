#include <gtest/gtest.h>
#include <flylab_control/controllers/teleop/attitude_mapper.hpp>
namespace flylab_control
{
TEST(AttitudeMapper, NeutralAndYaw)
{
  AttitudeMapper m({0.5, 0.15, 0.25, 1});
  m.reset(M_PI_2);
  auto c = m.step({}, 0).value();
  EXPECT_NEAR((c.orientation * Eigen::Vector3d::UnitX()).y(), 1, 1e-10);
  EXPECT_DOUBLE_EQ(c.thrust, 0.5);
  c = m.step({0, 0, 1, 1}, 0.1).value();
  EXPECT_NEAR((c.orientation * Eigen::Vector3d::UnitX()).x(), -sin(0.1), 1e-10);
  EXPECT_DOUBLE_EQ(c.thrust, 0.65);
}
TEST(AttitudeMapper, DirectionsAndCone)
{
  AttitudeMapper m({0.5, 0.15, 0.25, 1});
  for (double f : {-1., 0., 1.}) {
    for (double r : {-1., 0., 1.}) {
      auto c = m.step({f, r, -1, 0}, 0.02).value();
      Eigen::Vector3d z = c.orientation * Eigen::Vector3d::UnitZ();
      EXPECT_NEAR(c.orientation.norm(), 1, 1e-12);
      EXPECT_NEAR(z.z(), (f || r) ? cos(0.25) : 1, 1e-12);
      if (f) {EXPECT_GT(z.x() * f, 0);}
      if (r) {EXPECT_LT(z.y() * r, 0);}
      EXPECT_DOUBLE_EQ(c.thrust, 0.35);
    }
  }
}
TEST(AttitudeMapper, RejectInvalid)
{
  AttitudeMapper m({0.5, 0.15, 0.25, 1});
  EXPECT_FALSE(m.step({NAN, 0, 0, 0}, 0.02));
  EXPECT_FALSE(m.step({}, 1));
  EXPECT_FALSE((AttitudeLimits{0.1, 0.15, 0.25, 1}.valid()));
}
}
