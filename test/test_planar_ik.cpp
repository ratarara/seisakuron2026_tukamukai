#include <gtest/gtest.h>

#include "tukamukai/planar_ik.hpp"

TEST(PlanarIk, MatchesObservedElbowAngles)
{
  const double lower = -135.0 * M_PI / 180.0;
  const auto s = tukamukai::planar_joints(0.204, 0.118, 0.186, lower, 0.0);
  const auto l = tukamukai::planar_joints(0.308, 0.109, 0.186, lower, 0.0);
  const auto i = tukamukai::planar_joints(0.230, 0.158, 0.186, lower, 0.0);
  ASSERT_TRUE(s);
  ASSERT_TRUE(l);
  ASSERT_TRUE(i);
  EXPECT_NEAR(s->elbow * 180.0 / M_PI, -118.4, 0.2);
  EXPECT_NEAR(l->elbow * 180.0 / M_PI, -93.8, 0.2);
  EXPECT_NEAR(i->elbow * 180.0 / M_PI, -107.3, 0.2);
}

TEST(PlanarIk, RejectsUnreachableAndElbowLimitedTargets)
{
  EXPECT_FALSE(tukamukai::planar_joints(0.189, 0.0, 0.106,
      -135.0 * M_PI / 180.0, 0.0));
}
