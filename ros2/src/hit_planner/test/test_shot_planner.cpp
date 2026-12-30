#include <limits>
#include <stdexcept>

#include <gtest/gtest.h>

#include "hit_planner/shot_planner.hpp"

using ball_physics::Ball;
using ball_physics::FlightModel;
using ball_physics::kBallRadius;
using ball_physics::Material;
using hit_planner::NetRule;
using hit_planner::Shot;
using hit_planner::ShotPlanner;
using hit_planner::HitSolver;
using hit_planner::Target;
using Eigen::Vector3d;

namespace
{

const FlightModel kAir({.drag = 0.134, .curve = 0.00342});
constexpr Material kRacket{.bounciness = 0.85, .friction = 1.5};
constexpr NetRule kRule{.clearance = 0.05, .longest_flight_s = 1};
const Ball kLow{{-0.97, 0.1, 0.12}, {-3, 0.2, 0.5}, {20, -60, 10}};

Target target_in(double seconds, const Vector3d & spin = Vector3d::Zero())
{
  return {.x = 0.685, .y = -0.2, .flight_time_s = seconds, .spin = spin};
}

/// The air between the net and the ball, found by following the ball in tiny steps.
double clearance(const Ball & after_hit)
{
  double time = 0;
  while (kAir.after(after_hit, time).position.x() < 0) {
    time += 1e-4;
  }
  return kAir.after(after_hit, time).position.z() - kBallRadius - 0.1525;
}

TEST(ShotPlanner, KeepsTheTimeOfABallThatPassesHighEnough)
{
  const auto shot = ShotPlanner(kAir, kRacket, kRule).plan(kLow, target_in(0.5));
  const auto hit = HitSolver(kAir, kRacket).solve(kLow, target_in(0.5));
  ASSERT_TRUE(shot && hit);
  EXPECT_EQ(shot->flight_time_s, 0.5);
  EXPECT_EQ(shot->hit.velocity, hit->velocity);
  EXPECT_EQ(shot->hit.facing, hit->facing);
}

TEST(ShotPlanner, TakesTheShortestTimeThatGetsTheBallOverTheNet)
{
  const ShotPlanner planner(kAir, kRacket, kRule);
  const HitSolver solver(kAir, kRacket);
  for (const Vector3d & spin : {Vector3d(0, 0, 0), Vector3d(0, 200, 0), Vector3d(0, -200, 0),
      Vector3d(50, 0, 200)})
  {
    SCOPED_TRACE(spin.transpose());
    const auto asked = solver.solve(kLow, target_in(0.25, spin));
    ASSERT_TRUE(asked);
    EXPECT_LT(clearance(asked->ball_after), 0.05);

    const auto shot = planner.plan(kLow, target_in(0.25, spin));
    ASSERT_TRUE(shot);
    EXPECT_GT(clearance(shot->hit.ball_after), 0.05 - 1e-3);
    const Vector3d goal(0.685, -0.2, kBallRadius);
    const Vector3d landing = kAir.after(shot->hit.ball_after, shot->flight_time_s).position;
    EXPECT_LT((landing - goal).norm(), 1e-3);

    const auto shorter = solver.solve(kLow, target_in(shot->flight_time_s - 0.005, spin));
    ASSERT_TRUE(shorter);
    EXPECT_LT(clearance(shorter->ball_after), 0.05);
  }
}

TEST(ShotPlanner, DoesNotNeedAShotThatTakesTheLongestTime)
{
  const Ball spinning{{-0.97, 0, 0.12}, {-3, 0, 0.5}, {0, 300, 0}};
  constexpr Material kSlippery{.bounciness = 0.85, .friction = 0.3};
  const Vector3d spin(0, 300, 0);
  // With so much spin, the solver does not get close enough to the target of such a long flight.
  ASSERT_FALSE(HitSolver(kAir, kSlippery).solve(spinning, target_in(1, spin)));
  const auto shot = ShotPlanner(kAir, kSlippery, kRule).plan(spinning, target_in(0.25, spin));
  ASSERT_TRUE(shot);
  EXPECT_LT(shot->flight_time_s, 0.31);
  EXPECT_NEAR(clearance(shot->hit.ball_after), 0.05, 2e-3);
}

TEST(ShotPlanner, FindsNoShotIfTheFlightWouldTakeTooLong)
{
  const ShotPlanner hasty(kAir, kRacket, {.clearance = 0.05, .longest_flight_s = 0.3});
  EXPECT_FALSE(hasty.plan(kLow, target_in(0.25)));
  EXPECT_FALSE(hasty.plan(kLow, target_in(0.3)));
}

TEST(ShotPlanner, RejectsWhatCannotBeRight)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (const NetRule & bad : {NetRule{-0.01, 1}, NetRule{nan, 1}, NetRule{0.05, -1},
      NetRule{0.05, nan}})
  {
    EXPECT_THROW(ShotPlanner(kAir, kRacket, bad), std::invalid_argument);
  }
  const ShotPlanner planner(kAir, kRacket, kRule);
  Target our_side = target_in(0.5);
  our_side.x = -0.5;
  EXPECT_THROW(planner.plan(kLow, our_side), std::invalid_argument);
  EXPECT_THROW(planner.plan(kLow, target_in(nan)), std::invalid_argument);
  // A target may not ask for more than the longest flight either.
  EXPECT_NO_THROW(planner.check(target_in(1)));
  EXPECT_THROW(planner.plan(kLow, target_in(1.01)), std::invalid_argument);
}

}  // namespace
