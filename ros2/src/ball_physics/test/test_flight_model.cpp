#include <cmath>
#include <limits>
#include <stdexcept>

#include <gtest/gtest.h>
#include <Eigen/Geometry>

#include "ball_physics/flight_model.hpp"

using ball_physics::Ball;
using ball_physics::BallPhysics;
using ball_physics::FlightModel;
using Eigen::Vector3d;

namespace
{

constexpr double kG = 9.81;
constexpr double kRadius = 0.02;
constexpr BallPhysics kVacuum{.drag = 0, .curve = 0, .bounciness = 0.85, .friction = 0.3};
constexpr BallPhysics kAir{.drag = 0.134, .curve = 0.00342, .bounciness = 0.85, .friction = 0.3};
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

/// The ball just after it bounces in the middle of the table, without air.
Ball bounced(const Vector3d & velocity, const Vector3d & spin)
{
  constexpr double kMoment = 1e-9;
  const Vector3d just_above(0, 0, kRadius);
  return FlightModel(kVacuum).after({just_above, velocity, spin}, kMoment);
}

/// How fast the ball's lowest point slides over the table.
Vector3d sliding(const Ball & ball)
{
  Vector3d speed = ball.velocity + ball.spin.cross(Vector3d(0, 0, -kRadius));
  speed.z() = 0;
  return speed;
}

TEST(FlightModel, DroppedBallBouncesToTheExpectedHeight)
{
  const double drop = 0.3;
  const double fall_s = std::sqrt(2 * drop / kG);
  const double up = kVacuum.bounciness * kG * fall_s;
  // Stop at the highest point after the bounce.
  const Ball top = FlightModel(kVacuum).after(
    {{0.4, 0.1, kRadius + drop}, {0, 0, 0}, kNoSpin}, fall_s + up / kG);
  EXPECT_NEAR(top.position.z(), kRadius + 0.85 * 0.85 * drop, 1e-6);
  EXPECT_NEAR(top.velocity.z(), 0, 1e-6);
}

TEST(FlightModel, BounceTurnsSpeedIntoSpinWhenTheTableGrips)
{
  // Slow enough sideways for friction to stop the sliding completely. A hollow ball without
  // spin then keeps 3/5 of its speed.
  const Ball ball = bounced({1, 0, -3}, kNoSpin);
  expect_near(ball.velocity, {0.6, 0, 0.85 * 3}, 1e-6);
  expect_near(ball.spin, {0, 0.6 / kRadius, 0}, 1e-6);
  expect_near(sliding(ball), Vector3d::Zero(), 1e-6);
}

TEST(FlightModel, FrictionIsLimitedWhenTheBallSlidesFast)
{
  const Ball ball = bounced({6, 0, -1}, kNoSpin);
  // Friction can change the speed by at most 0.3 of the change upward.
  expect_near(ball.velocity, {6 - 0.3 * 1.85, 0, 0.85}, 1e-6);
  EXPECT_GT(sliding(ball).x(), 0);
}

TEST(FlightModel, SpinChangesTheBounce)
{
  const Vector3d velocity(4, 0, -3);
  const double plain = bounced(velocity, kNoSpin).velocity.x();
  EXPECT_GT(bounced(velocity, {0, 300, 0}).velocity.x(), plain);   // Topspin shoots forward.
  EXPECT_LT(bounced(velocity, {0, -300, 0}).velocity.x(), plain);  // Backspin holds it back.
  // A ball that already rolls does not slide, so the table does not grip it at all.
  expect_near(bounced(velocity, {0, 4 / kRadius, 0}).velocity, {4, 0, 0.85 * 3}, 1e-6);
  // Spin around the upright axis turns on the spot.
  expect_near(bounced({0, 0, -3}, {0, 0, 200}).spin, {0, 0, 200}, 1e-6);
}

TEST(FlightModel, BounceNeverAddsEnergy)
{
  const auto energy = [](const Ball & ball) {
      // Per kilogram, for a hollow ball.
      return ball.velocity.squaredNorm() / 2 + kRadius * kRadius / 3 * ball.spin.squaredNorm();
    };
  for (const double spin : {-400., -50., 0., 50., 400.}) {
    for (const double speed : {0., 2., 9.}) {
      const Ball before{{0, 0, kRadius}, {speed, 1, -2}, {spin / 2, spin, spin}};
      EXPECT_LT(energy(bounced(before.velocity, before.spin)), energy(before));
    }
  }
}

TEST(FlightModel, BallMissesTheTableBeyondItsEdges)
{
  const FlightModel model(kAir);
  const auto height_after_falling = [&](double x, double y) {
      return model.after({{x, y, 0.1}, {0, 0, 0}, kNoSpin}, 0.4).position.z();
    };
  EXPECT_GT(height_after_falling(1.36, 0.75), kRadius);
  EXPECT_LT(height_after_falling(1.38, 0), -0.4);
  EXPECT_LT(height_after_falling(0, -0.77), -0.4);
  // Under the table is not on the table.
  EXPECT_LT(model.after({{0, 0, -0.1}, {0, 0, 0}, kNoSpin}, 0.2).position.z(), -0.25);
}

TEST(FlightModel, BallComesToRestOnTheTable)
{
  const Ball end = FlightModel(kAir).after({{0, 0, 0.3}, {0, 0, 0}, kNoSpin}, 20);
  EXPECT_NEAR(end.position.z(), kRadius, 0.002);
  EXPECT_LT(end.velocity.norm(), 0.1);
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
    physics = kAir;
    physics.bounciness = bad;
    EXPECT_THROW(FlightModel{physics}, std::invalid_argument);
    physics = kAir;
    physics.friction = bad;
    EXPECT_THROW(FlightModel{physics}, std::invalid_argument);
    EXPECT_THROW(
      FlightModel(kAir).after({{0, 0, 1}, {0, 0, 0}, kNoSpin}, bad), std::invalid_argument);
  }
  BallPhysics gains_speed = kAir;
  gains_speed.bounciness = 1.01;
  EXPECT_THROW(FlightModel{gains_speed}, std::invalid_argument);
}

}  // namespace
