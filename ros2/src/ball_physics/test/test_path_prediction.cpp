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

TEST(PathPrediction, CountsBouncesOnOurSideOnly)
{
  // Bounces every 0.41 seconds after the first: at x = 0.6, then at about -0.2 and -1.
  const PathPrediction prediction(kVacuum, ContactModel({.bounciness = 0.85, .friction = 0}));
  const Ball start{{1.1, 0, kRadius + 0.3}, {-2, 0, 0}, kNoSpin};
  EXPECT_EQ(prediction.travel(start, 0.2).bounces_on_our_side, 0);
  EXPECT_EQ(prediction.travel(start, 0.5).bounces_on_our_side, 0);
  EXPECT_EQ(prediction.travel(start, 0.8).bounces_on_our_side, 1);
  EXPECT_EQ(prediction.travel(start, 1.15).bounces_on_our_side, 2);
}

TEST(PathPrediction, BallComesToRestOnTheTable)
{
  const Ball end = PathPrediction(kAir, kTable).after({{0, 0, 0.3}, {0, 0, 0}, kNoSpin}, 20);
  EXPECT_NEAR(end.position.z(), kRadius, 0.002);
  EXPECT_LT(end.velocity.norm(), 0.1);
}

TEST(PathPrediction, FindsABounceThatSpinHides)
{
  // Strong backspin lifts this fast ball. It dips below the table's surface and is above it again
  // within a hundredth of a second.
  const PathPrediction prediction(kAir, ContactModel({.bounciness = 0.85, .friction = 0.3}));
  const Ball start{{0, 0, 0.0203}, {20, 0, -0.3}, {0, -1000, 0}};
  ASSERT_GT(kAir.after(start, 0.01).position.z(), kRadius);
  ASSERT_LT(kAir.after(start, 0.005).position.z(), kRadius);

  const Ball at_once = prediction.after(start, 0.01);
  const Ball in_halves = prediction.after(prediction.after(start, 0.005), 0.005);
  expect_near(at_once.position, in_halves.position, 1e-6);
  expect_near(at_once.velocity, in_halves.velocity, 1e-4);
  expect_near(at_once.spin, in_halves.spin, 1e-3);
  EXPECT_LT(at_once.velocity.x(), kAir.after(start, 0.01).velocity.x() - 0.05);  // Friction.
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
