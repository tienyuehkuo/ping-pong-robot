#include <cmath>
#include <stdexcept>

#include <gtest/gtest.h>

#include "racket_sensor/arm_shape.hpp"
#include "two_joint_arm.hpp"

using Eigen::Vector3d;
using racket_sensor::ArmShape;

namespace
{

TEST(ArmShape, FindsTheRacketForJointsInAnyOrder)
{
  const ArmShape arm(kTwoJointArm, "table", "racket");
  const auto racket = arm.racket({"elbow", "finger", "shoulder"}, {-M_PI_2, 7, M_PI_2}, {0, 0, 0});
  ASSERT_TRUE(racket);
  EXPECT_TRUE(racket->place.isApprox(Vector3d(0.5, 1, 1), 1e-9)) << racket->place;
  EXPECT_TRUE((racket->turn * Vector3d::UnitX()).isApprox(Vector3d::UnitZ(), 1e-9));
}

TEST(ArmShape, FindsHowTheRacketMoves)
{
  const ArmShape arm(kTwoJointArm, "table", "racket");
  // The upper arm points along y and the lower one along x.
  const auto racket = arm.racket({"shoulder", "elbow"}, {M_PI_2, -M_PI_2}, {2, 1});
  ASSERT_TRUE(racket);
  // The shoulder moves the racket at 2 rad/s around (0, 0), the elbow at 1 rad/s around (0, 1).
  EXPECT_TRUE(racket->velocity.isApprox(Vector3d(-2, 1.5, 0), 1e-9)) << racket->velocity;
  EXPECT_TRUE(racket->angular_velocity.isApprox(Vector3d(0, 0, 3), 1e-9));
}

TEST(ArmShape, GivesNothingIfAJointIsNotMeasured)
{
  const ArmShape arm(kTwoJointArm, "table", "racket");
  EXPECT_FALSE(arm.racket({"elbow"}, {0}, {0}));
  EXPECT_FALSE(arm.racket({"elbow", "shoulder"}, {0}, {0, 0}));
  EXPECT_FALSE(arm.racket({"elbow", "shoulder"}, {0, 0}, {}));
}

TEST(ArmShape, RefusesADescriptionWithoutTheArm)
{
  EXPECT_THROW(ArmShape("nonsense", "table", "racket"), std::invalid_argument);
  EXPECT_THROW(ArmShape(kTwoJointArm, "table", "bat"), std::invalid_argument);
  EXPECT_THROW(ArmShape(kTwoJointArm, "lower", "racket"), std::invalid_argument);
}

}  // namespace
