#include <cmath>
#include <limits>
#include <stdexcept>
#include <variant>

#include <gtest/gtest.h>

#include "swing_planner/hit_point.hpp"

using ball_physics::Ball;
using ball_physics::ContactModel;
using ball_physics::FlightModel;
using ball_physics::PathPrediction;
using swing_planner::HitPoint;
using swing_planner::HitPointChooser;
using swing_planner::NoHit;
using Eigen::Vector3d;

namespace
{

constexpr double kG = 9.81;
constexpr double kRadius = ball_physics::kBallRadius;
// Without air and friction, the answers can be worked out by hand.
const PathPrediction kSimple(
  FlightModel({.drag = 0, .curve = 0}), ContactModel({.bounciness = 0.85, .friction = 0}));
const PathPrediction kReal(
  FlightModel({.drag = 0.134, .curve = 0.00342}),
  ContactModel({.bounciness = 0.85, .friction = 0.3}));
constexpr swing_planner::HitLine kLine{.x = -0.97, .lowest_z = 0.1};

/// A ball that starts level, 0.3 metres above the height at which it touches the table.
Ball level_ball(double x, double speed)
{
  return {{x, 0.1, kRadius + 0.3}, {-speed, 0, 0}, Vector3d::Zero()};
}

NoHit reason(const Ball & ball, int bounces_so_far = 0)
{
  return std::get<NoHit>(HitPointChooser(kSimple, kLine).choose(ball, bounces_so_far));
}

TEST(HitPointChooser, FindsWhenAndHowTheBallCrossesTheLine)
{
  const auto hit = std::get<HitPoint>(
    HitPointChooser(kSimple, kLine).choose(level_ball(0.5, 4), 0));
  EXPECT_NEAR(hit.seconds_ahead, 1.47 / 4, 1e-7);
  EXPECT_NEAR(hit.ball.position.x(), -0.97, 1e-7);
  EXPECT_NEAR(hit.ball.position.y(), 0.1, 1e-9);

  const double fall_s = std::sqrt(2 * 0.3 / kG);
  const double since_bounce_s = 1.47 / 4 - fall_s;
  const double up = 0.85 * kG * fall_s;
  EXPECT_NEAR(
    hit.ball.position.z(),
    kRadius + up * since_bounce_s - kG / 2 * since_bounce_s * since_bounce_s, 1e-6);
  EXPECT_NEAR(hit.ball.velocity.x(), -4, 1e-9);
  EXPECT_NEAR(hit.ball.velocity.z(), up - kG * since_bounce_s, 1e-6);
}

TEST(HitPointChooser, TheAnswerStaysTheSameAsTheBallComesCloser)
{
  // Also once the bounce is over and only the count still tells of it.
  const Ball start{{1.2, 0.1, 0.35}, {-4.5, -0.3, 1.5}, {10, -60, 30}};
  const HitPointChooser chooser(kReal, kLine);
  const auto first = std::get<HitPoint>(chooser.choose(start, 0));
  bool after_bounce = false;
  for (double time = 0.05; time < first.seconds_ahead; time += 0.05) {
    SCOPED_TRACE(time);
    const auto now = kReal.travel(start, time);
    const auto hit = std::get<HitPoint>(chooser.choose(now.ball, now.bounces_on_our_side));
    EXPECT_NEAR(time + hit.seconds_ahead, first.seconds_ahead, 1e-5);
    EXPECT_LT((hit.ball.position - first.ball.position).norm(), 1e-4);
    after_bounce |= now.bounces_on_our_side == 1;
  }
  EXPECT_TRUE(after_bounce);
}

TEST(HitPointChooser, TheBallMustHaveBouncedOnce)
{
  const Ball rising{{-0.5, 0, 0.2}, {-4, 0, 1}, Vector3d::Zero()};  // No bounce before the line.
  EXPECT_EQ(reason(rising, 0), NoHit::kNoBounce);
  EXPECT_TRUE(
    std::holds_alternative<HitPoint>(HitPointChooser(kSimple, kLine).choose(rising, 1)));
  EXPECT_EQ(reason(rising, 2), NoHit::kBouncedTwice);
  EXPECT_EQ(reason(level_ball(0.4, 1.7)), NoHit::kBouncedTwice);
}

TEST(HitPointChooser, ABounceOnTheOtherSideDoesNotCount)
{
  // Bounces at x = 0.6 and then beyond the line.
  EXPECT_EQ(reason(level_ball(1.55, 4)), NoHit::kNoBounce);
}

TEST(HitPointChooser, TheBallMustGetThereHighEnough)
{
  EXPECT_EQ(reason(level_ball(-0.05, 3.6)), NoHit::kTooLow);  // It has only just bounced.
  EXPECT_EQ(reason({{0.5, 0, 0.3}, {4, 0, 0}, Vector3d::Zero()}), NoHit::kNeverThere);
  EXPECT_EQ(reason({{-1, 0, 0.3}, {-4, 0, 0}, Vector3d::Zero()}, 1), NoHit::kNeverThere);
}

TEST(HitPointChooser, RejectsALineThatCannotBeRight)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double infinity = std::numeric_limits<double>::infinity();
  for (const swing_planner::HitLine & bad :
    {swing_planner::HitLine{0, 0.1}, {0.97, 0.1}, {nan, 0.1}, {-infinity, 0.1}, {-0.97, nan}})
  {
    EXPECT_THROW(HitPointChooser(kSimple, bad), std::invalid_argument);
  }
}

}  // namespace
