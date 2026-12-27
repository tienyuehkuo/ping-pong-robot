#include <cmath>
#include <limits>
#include <stdexcept>

#include <gtest/gtest.h>
#include <Eigen/Geometry>

#include "ball_physics/path_prediction.hpp"
#include "expect_near.hpp"

using ball_physics::Ball;
using ball_physics::ContactModel;
using ball_physics::FlightModel;
using ball_physics::PathPrediction;
using Eigen::Vector3d;

namespace
{

constexpr double kG = 9.81;
constexpr double kRadius = ball_physics::kBallRadius;
const FlightModel kVacuum({.drag = 0, .curve = 0});
const FlightModel kAir({.drag = 0.134, .curve = 0.00342});
const ContactModel kTable({.bounciness = 0.85, .friction = 0.3});
const Vector3d kNoSpin = Vector3d::Zero();

TEST(PathPrediction, AboveTheTableItIsJustAFlight)
{
  const Ball start{{-1.3, 0.2, 0.3}, {5, -0.3, 1.5}, {40, 150, -80}};
  const Ball end = PathPrediction(kAir, kTable).after(start, 0.3);
  const Ball flown = kAir.after(start, 0.3);
  expect_near(end.position, flown.position);
  expect_near(end.velocity, flown.velocity);
}

TEST(PathPrediction, DroppedBallBouncesToTheExpectedHeight)
{
  const double drop = 0.3;
  const double fall_s = std::sqrt(2 * drop / kG);
  const double up = 0.85 * kG * fall_s;
  // Stop at the highest point after the bounce.
  const Ball top = PathPrediction(kVacuum, kTable).after(
    {{0.4, 0.1, kRadius + drop}, {0, 0, 0}, kNoSpin}, fall_s + up / kG);
  EXPECT_NEAR(top.position.z(), kRadius + 0.85 * 0.85 * drop, 1e-6);
  EXPECT_NEAR(top.velocity.z(), 0, 1e-6);
}

TEST(PathPrediction, BallMissesTheTableBeyondItsEdges)
{
  const PathPrediction prediction(kAir, kTable);
  const auto height_after_falling = [&](double x, double y) {
      return prediction.after({{x, y, 0.1}, {0, 0, 0}, kNoSpin}, 0.4).position.z();
    };
  EXPECT_GT(height_after_falling(1.36, 0.75), kRadius);
  EXPECT_LT(height_after_falling(1.38, 0), -0.4);
  EXPECT_LT(height_after_falling(0, -0.77), -0.4);
  // Under the table is not on the table.
  EXPECT_LT(prediction.after({{0, 0, -0.1}, {0, 0, 0}, kNoSpin}, 0.2).position.z(), -0.25);
}

TEST(PathPrediction, BallComesToRestOnTheTable)
{
  const Ball end = PathPrediction(kAir, kTable).after({{0, 0, 0.3}, {0, 0, 0}, kNoSpin}, 20);
  EXPECT_NEAR(end.position.z(), kRadius, 0.002);
  EXPECT_LT(end.velocity.norm(), 0.1);
}

TEST(PathPrediction, RejectsWhatCannotBeRight)
{
  for (const double bad : {-0.1, std::numeric_limits<double>::quiet_NaN(),
    std::numeric_limits<double>::infinity()})
  {
    EXPECT_THROW(
      PathPrediction(kAir, kTable).after({{0, 0, 1}, {0, 0, 0}, kNoSpin}, bad),
      std::invalid_argument);
  }
}

}  // namespace
