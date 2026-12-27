#include <cmath>
#include <limits>
#include <stdexcept>

#include <gtest/gtest.h>
#include <Eigen/Geometry>

#include "ball_flight/flight_model.hpp"

using ball_flight::Ball;
using ball_flight::BallPhysics;
using ball_flight::FlightModel;
using Eigen::Vector3d;

namespace
{

constexpr double kG = 9.81;
constexpr BallPhysics kVacuum{.drag = 0, .curve = 0};
constexpr BallPhysics kAir{.drag = 0.134, .curve = 0.00342};
const Vector3d kNoSpin = Vector3d::Zero();

void expect_near(const Vector3d & actual, const Vector3d & expected, double tolerance = 1e-9)
{
  EXPECT_LT((actual - expected).norm(), tolerance)
    << "actual " << actual.transpose() << ", expected " << expected.transpose();
}

TEST(FlightModel, WithoutAirFollowsAParabola)
{
  const Ball start{{-1, 0.2, 0.3}, {4, -1, 2}, {10, 20, 30}};
  const double t = 0.437;
  const Ball end = FlightModel(kVacuum).after(start, t);
  expect_near(end.position, start.position + t * start.velocity + Vector3d(0, 0, -kG * t * t / 2));
  expect_near(end.velocity, start.velocity + Vector3d(0, 0, -kG * t));
  expect_near(end.spin, start.spin);
}

TEST(FlightModel, FallingBallReachesItsFinalSpeed)
{
  // At this speed drag balances gravity: drag * speed^2 = g.
  const double final_speed = std::sqrt(kG / kAir.drag);
  // The exact solution for a ball dropped from rest.
  const double t = 0.6;
  const Ball end = FlightModel(kAir).after({{0, 0, 5}, {0, 0, 0}, kNoSpin}, t);
  EXPECT_NEAR(end.velocity.z(), -final_speed * std::tanh(kG * t / final_speed), 1e-7);
  EXPECT_NEAR(
    end.position.z(), 5 - std::log(std::cosh(kG * t / final_speed)) / kAir.drag, 1e-7);
}

TEST(FlightModel, SpinCurvesTheBallTheRightWay)
{
  const FlightModel model(kAir);
  const Vector3d position(0, 0, 1), forward(5, 0, 0);
  const Ball plain = model.after({position, forward, kNoSpin}, 0.3);
  // Topspin rolls the ball forward over its top, and pushes it down.
  const Ball topspin = model.after({position, forward, {0, 100, 0}}, 0.3);
  EXPECT_LT(topspin.position.z(), plain.position.z() - 0.05);
  const Ball backspin = model.after({position, forward, {0, -100, 0}}, 0.3);
  EXPECT_GT(backspin.position.z(), plain.position.z() + 0.05);
  // Seen from above, spinning to the left curves to the left.
  const Ball sidespin = model.after({position, forward, {0, 0, 100}}, 0.3);
  EXPECT_GT(sidespin.position.y(), 0.05);
}

TEST(FlightModel, SpinAlongTheFlightDoesNotCurveItAtFirst)
{
  // Gravity soon bends the path away from the spin's axis, so look at one short moment.
  const FlightModel model(kAir);
  const Ball plain = model.after({{0, 0, 1}, {5, 0, 0}, kNoSpin}, 1e-4);
  const Ball drill = model.after({{0, 0, 1}, {5, 0, 0}, {200, 0, 0}}, 1e-4);
  expect_near(drill.velocity, plain.velocity, 1e-6);
}

TEST(FlightModel, ManyShortPredictionsEqualOneLong)
{
  const FlightModel model(kAir);
  const Ball start{{-1.3, 0.2, 0.3}, {7, -1, 1.5}, {40, 150, -80}};
  Ball in_parts = start;
  for (int i = 0; i < 600; ++i) {
    in_parts = model.after(in_parts, 0.001);
  }
  const Ball at_once = model.after(start, 0.6);
  // This also shows that the steps are short enough: ten times shorter changes nothing.
  expect_near(in_parts.position, at_once.position, 1e-6);
  expect_near(in_parts.velocity, at_once.velocity, 1e-6);
}

TEST(FlightModel, NoTimeChangesNothing)
{
  const Ball start{{1, 2, 3}, {4, 5, 6}, {7, 8, 9}};
  const Ball end = FlightModel(kAir).after(start, 0);
  EXPECT_EQ(end.position, start.position);
  EXPECT_EQ(end.velocity, start.velocity);
  EXPECT_EQ(end.spin, start.spin);
}

TEST(FlightModel, RejectsWhatCannotBeRight)
{
  constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
  constexpr double kInfinity = std::numeric_limits<double>::infinity();
  for (const double bad : {-0.1, kNan, kInfinity}) {
    SCOPED_TRACE(bad);
    BallPhysics physics = kAir;
    physics.drag = bad;
    EXPECT_THROW(FlightModel{physics}, std::invalid_argument);
    physics = kAir;
    physics.curve = bad;
    EXPECT_THROW(FlightModel{physics}, std::invalid_argument);
    EXPECT_THROW(
      FlightModel(kAir).after({{0, 0, 1}, {0, 0, 0}, kNoSpin}, bad), std::invalid_argument);
  }
}

}  // namespace
