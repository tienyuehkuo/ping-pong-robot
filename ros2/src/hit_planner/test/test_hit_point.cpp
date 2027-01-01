#include <cmath>
#include <limits>
#include <stdexcept>
#include <variant>

#include <gtest/gtest.h>

#include "hit_planner/hit_point.hpp"

using ball_physics::Ball;
using ball_physics::ContactModel;
using ball_physics::FlightModel;
using ball_physics::PathPrediction;
using hit_planner::HitPoint;
using hit_planner::HitPointChooser;
using hit_planner::NoHit;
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
constexpr double kLowestZ = 0.1;

/// A ball that starts level, 0.3 metres above the height at which it touches the table.
Ball level_ball(double x, double speed)
{
  return {{x, 0.1, kRadius + 0.3}, {-speed, 0, 0}, Vector3d::Zero()};
}

NoHit reason(const Ball & ball, int bounces_so_far = 0)
{
  return std::get<NoHit>(HitPointChooser(kSimple, kLowestZ).choose(ball, bounces_so_far));
}

TEST(HitPointChooser, FindsTheTopOfTheBounce)
{
  const auto hit = std::get<HitPoint>(
    HitPointChooser(kSimple, kLowestZ).choose(level_ball(0.5, 4), 0));
  const double fall_s = std::sqrt(2 * 0.3 / kG);
  const double rise_s = 0.85 * fall_s;
  EXPECT_NEAR(hit.seconds_ahead, fall_s + rise_s, 1e-6);
  EXPECT_NEAR(hit.ball.position.x(), 0.5 - 4 * (fall_s + rise_s), 1e-5);
  EXPECT_NEAR(hit.ball.position.y(), 0.1, 1e-9);
  EXPECT_NEAR(hit.ball.position.z(), kRadius + 0.85 * 0.85 * 0.3, 1e-6);
  EXPECT_NEAR(hit.ball.velocity.x(), -4, 1e-9);
  EXPECT_NEAR(hit.ball.velocity.z(), 0, 1e-6);
}

TEST(HitPointChooser, TheTopMayBeBehindTheTable)
{
  const auto hit = std::get<HitPoint>(
    HitPointChooser(kSimple, kLowestZ).choose(level_ball(0.5, 5), 0));
  EXPECT_LT(hit.ball.position.x(), -1.37);
}

TEST(HitPointChooser, TheAnswerStaysTheSameAsTheBallComesCloser)
{
  // Also once the bounce is over and only the count still tells of it.
  const Ball start{{1.2, 0.1, 0.35}, {-4.5, -0.3, 1.5}, {10, -60, 30}};
  const HitPointChooser chooser(kReal, kLowestZ);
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
  const Ball rising{{-0.5, 0, 0.2}, {-2, 0, 1}, Vector3d::Zero()};
  // Without a bounce before, it first has to fall to the table.
  const HitPointChooser chooser(kSimple, kLowestZ);
  EXPECT_GT(std::get<HitPoint>(chooser.choose(rising, 0)).seconds_ahead, 0.3);
  EXPECT_NEAR(std::get<HitPoint>(chooser.choose(rising, 1)).seconds_ahead, 1 / kG, 1e-6);
  EXPECT_EQ(reason(rising, 2), NoHit::kBouncedTwice);
  EXPECT_EQ(reason({{-0.5, 0, 0.2}, {-8, 0, 1}, Vector3d::Zero()}), NoHit::kNoBounce);
}

TEST(HitPointChooser, ABounceOnTheOtherSideDoesNotCount)
{
  // Bounces at x = 0.3 and then beyond the table.
  EXPECT_EQ(reason(level_ball(1.55, 5)), NoHit::kNoBounce);
}

TEST(HitPointChooser, TheTopMustBeHighEnough)
{
  const Ball low{{-0.5, 0, 0.05}, {-4, 0, 0.9}, Vector3d::Zero()};  // Rises by 4 cm.
  EXPECT_EQ(reason(low, 1), NoHit::kTooLow);
  const Ball high{{-0.5, 0, 0.05}, {-4, 0, 1.1}, Vector3d::Zero()};  // Rises by 6 cm.
  EXPECT_TRUE(
    std::holds_alternative<HitPoint>(HitPointChooser(kSimple, kLowestZ).choose(high, 1)));
  // Hardly bounces any more.
  EXPECT_EQ(reason({{-0.5, 0, 0.0201}, {-1, 0, 0}, Vector3d::Zero()}), NoHit::kTooLow);
}

TEST(HitPointChooser, TheBallMustStillComeToTheTop)
{
  const Ball falling{{-1, 0, 0.3}, {-4, 0, -0.1}, Vector3d::Zero()};
  EXPECT_EQ(reason(falling, 1), NoHit::kNeverThere);
  // Our own return that landed on our side, now on its way to the opponent.
  const Ball away{{-0.5, 0, 0.1}, {4, 0, 2}, Vector3d::Zero()};
  EXPECT_EQ(reason(away, 1), NoHit::kNeverThere);
}

TEST(HitPointChooser, RejectsAHeightThatIsNotFinite)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double infinity = std::numeric_limits<double>::infinity();
  for (const double bad : {nan, infinity, -infinity}) {
    EXPECT_THROW(HitPointChooser(kSimple, bad), std::invalid_argument);
  }
}

}  // namespace
