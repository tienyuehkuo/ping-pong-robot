#include <cmath>
#include <limits>
#include <stdexcept>

#include <gtest/gtest.h>
#include <Eigen/Geometry>

#include "swing_planner/swing_solver.hpp"

using ball_physics::Ball;
using ball_physics::ContactModel;
using ball_physics::FlightModel;
using ball_physics::Material;
using swing_planner::Swing;
using swing_planner::SwingSolver;
using swing_planner::Target;
using Eigen::Vector3d;

namespace
{

constexpr double kRadius = ball_physics::kBallRadius;
const FlightModel kVacuum({.drag = 0, .curve = 0});
const FlightModel kAir({.drag = 0.134, .curve = 0.00342});
constexpr Material kGrippy{.bounciness = 0.85, .friction = 1.5};
constexpr Material kSlippery{.bounciness = 0.85, .friction = 0.3};
const Vector3d kNoSpin = Vector3d::Zero();
constexpr Target kMiddle{.x = 0.7, .y = 0, .flight_time_s = 0.5, .topspin = 0, .sidespin = 0};

const Ball kArriving[] = {
  {{-0.97, 0.1, 0.3}, {-2, 0.1, 0.5}, {0, 0, 0}},
  {{-0.97, -0.4, 0.15}, {-4, -0.5, 1.5}, {40, -90, 30}},
  {{-1.4, 0.5, 0.25}, {-6, 1, -1}, {-60, 80, -100}},
};

/// Where the ball is when it should land, worked out from the racket alone.
Vector3d landing(const Ball & arriving, const Swing & swing, const Material & racket, double time)
{
  const Ball after = ContactModel(racket).after(arriving, swing.facing, swing.velocity);
  return kAir.after(after, time).position;
}

double topspin(const Ball & ball)
{
  const Vector3d ahead = Vector3d(ball.velocity.x(), ball.velocity.y(), 0).normalized();
  return ball.spin.dot(Vector3d::UnitZ().cross(ahead));
}

TEST(SwingSolver, GivesTheBallTheLandingPlaceAndTheSpinAskedFor)
{
  const SwingSolver solver(kAir, kGrippy);
  for (const Ball & arriving : kArriving) {
    for (const Target & target : {kMiddle, Target{1.2, -0.6, 0.4, 100, -50},
        Target{0.3, 0.6, 0.7, -80, 120}})
    {
      const auto swing = solver.solve(arriving, target);
      ASSERT_TRUE(swing);
      EXPECT_NEAR(swing->facing.norm(), 1, 1e-9);
      const Vector3d goal(target.x, target.y, kRadius);
      EXPECT_LT(
        (landing(arriving, *swing, kGrippy, target.flight_time_s) - goal).norm(), 1e-4);
      EXPECT_NEAR(topspin(swing->ball_after), target.topspin, 1e-6);
      EXPECT_NEAR(swing->ball_after.spin.z(), target.sidespin, 1e-6);

      // The third part of the spin is not for the racket to choose.
      const Vector3d change = swing->ball_after.velocity - arriving.velocity;
      EXPECT_NEAR((swing->ball_after.spin - arriving.spin).dot(change), 0, 1e-6);
    }
  }
}

TEST(SwingSolver, WithoutAirAndSpinTheAnswerCanBeWorkedOutByHand)
{
  const Ball arriving{{-0.8, 0, 0.22}, {-3, 0, 0}, kNoSpin};
  const auto swing = SwingSolver(kVacuum, kGrippy).solve(arriving, kMiddle);
  ASSERT_TRUE(swing);
  // 1.5 metres ahead and 0.2 metres down in half a second.
  const Vector3d leaving(3, 0, -0.4 + 9.81 * 0.25);
  EXPECT_LT((swing->ball_after.velocity - leaving).norm(), 1e-9);

  // The racket faces along the change and adds to the bounce only what is missing.
  const Vector3d change = leaving - arriving.velocity;
  EXPECT_LT((swing->facing - change.normalized()).norm(), 1e-9);
  EXPECT_NEAR(
    (swing->velocity - arriving.velocity).dot(swing->facing), change.norm() / 1.85, 1e-9);
}

TEST(SwingSolver, TopspinClosesTheRacketAndBrushesUp)
{
  const SwingSolver solver(kAir, kGrippy);
  Target target = kMiddle;
  const auto flat = solver.solve(kArriving[0], target);
  target.topspin = 100;
  const auto brushed = solver.solve(kArriving[0], target);
  ASSERT_TRUE(flat && brushed);
  EXPECT_LT(brushed->facing.z(), flat->facing.z() - 0.1);
  EXPECT_GT(brushed->velocity.z(), flat->velocity.z() + 1);
}

TEST(SwingSolver, WithTooLittleFrictionTheBallStillLandsInTheRightPlace)
{
  const SwingSolver solver(kAir, kSlippery);
  for (const Ball & arriving : kArriving) {
    double before = -std::numeric_limits<double>::infinity();
    for (const double asked : {0., 100., 1000.}) {
      SCOPED_TRACE(asked);
      Target target = kMiddle;
      target.topspin = asked;
      const auto swing = solver.solve(arriving, target);
      ASSERT_TRUE(swing);
      EXPECT_LT(
        (landing(arriving, *swing, kSlippery, 0.5) - Vector3d(0.7, 0, kRadius)).norm(), 1e-3);
      EXPECT_GT(topspin(swing->ball_after), before);
      before = topspin(swing->ball_after);
    }
    EXPECT_LT(before, 400);  // Far from the 1000 that was asked for.
  }
}

TEST(SwingSolver, ARacketCannotPullTheBall)
{
  // It already flies toward the target, faster than it should.
  const Ball too_fast{{-0.97, 0, 0.3}, {10, 0, 0}, kNoSpin};
  EXPECT_FALSE(SwingSolver(kAir, kGrippy).solve(too_fast, kMiddle));
}

TEST(SwingSolver, RejectsWhatCannotBeRight)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(SwingSolver(kAir, {.bounciness = 1.1, .friction = 0.3}), std::invalid_argument);
  const SwingSolver solver(kAir, kGrippy);
  for (const Target & bad : {Target{nan, 0, 0.5, 0, 0}, Target{0.7, nan, 0.5, 0, 0},
      Target{0.7, 0, 0, 0, 0}, Target{0.7, 0, -0.5, 0, 0}, Target{0.7, 0, nan, 0, 0},
      Target{0.7, 0, 0.5, nan, 0}, Target{0.7, 0, 0.5, 0, nan}})
  {
    EXPECT_THROW(solver.solve(kArriving[0], bad), std::invalid_argument);
  }
}

}  // namespace
