#include <limits>
#include <optional>
#include <stdexcept>

#include <gtest/gtest.h>

#include "racket_path/racket_path_planner.hpp"

using racket_path::Hit;
using racket_path::Motion;
using racket_path::RacketPathPlanner;
using racket_path::RacketState;
using Eigen::Vector3d;

namespace
{

const Vector3d kHome{-1.7, 0, 0.2};
const Vector3d kForward = Vector3d::UnitX();
const Vector3d kFacing = Vector3d(1, -0.2, 0.3).normalized();
constexpr double kStart = 1000;

Hit hit_at(double time_s, const Vector3d & place = {-0.95, 0.2, 0.25})
{
  return {time_s, place, kFacing, {1.8, 0, 1}};
}

double difference(const Motion & a, const Motion & b)
{
  return (a.value - b.value).norm() + (a.velocity - b.velocity).norm() +
         (a.acceleration - b.acceleration).norm();
}

double difference(const RacketState & a, const RacketState & b)
{
  return difference(a.place, b.place) + difference(a.turn, b.turn);
}

bool is_home(const RacketState & state)
{
  return (state.place.value - kHome).norm() + state.place.velocity.norm() +
         state.turn.value.norm() + state.turn.velocity.norm() < 1e-9;
}

bool hits(const RacketState & state, const Hit & hit)
{
  return (state.place.value - hit.place).norm() < 1e-9 &&
         (state.place.velocity - hit.velocity).norm() < 1e-9 &&
         (racket_path::rotation(state.turn.value) * kForward - hit.facing).norm() < 1e-9;
}

TEST(RacketPathPlanner, WaitsAtHomeWithoutAHit)
{
  RacketPathPlanner planner(kHome, kForward);
  EXPECT_TRUE(is_home(planner.at(kStart)));
  EXPECT_FALSE(planner.replan(std::nullopt, kStart));
  EXPECT_TRUE(is_home(planner.at(kStart + 5)));
  EXPECT_LT(planner.home_from_s(), 0);
}

TEST(RacketPathPlanner, RefusesAHomeThatCannotBeRight)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(RacketPathPlanner({nan, 0, 0}, kForward), std::invalid_argument);
  EXPECT_THROW(RacketPathPlanner(kHome, {0, 0, 0}), std::invalid_argument);
}

TEST(RacketPathPlanner, HitsAndGoesHome)
{
  RacketPathPlanner planner(kHome, kForward);
  const Hit hit = hit_at(kStart + 0.5);
  EXPECT_TRUE(planner.replan(hit, kStart));
  EXPECT_TRUE(is_home(planner.at(kStart)));
  EXPECT_TRUE(hits(planner.at(hit.time_s), hit));
  EXPECT_LT(difference(planner.at(hit.time_s - 1e-9), planner.at(hit.time_s)), 1e-4);
  EXPECT_DOUBLE_EQ(planner.home_from_s(), hit.time_s + 0.5);
  EXPECT_TRUE(is_home(planner.at(planner.home_from_s())));
  EXPECT_TRUE(is_home(planner.at(hit.time_s + 5)));
}

TEST(RacketPathPlanner, FollowsEveryNewPlanWithoutAJump)
{
  RacketPathPlanner planner(kHome, kForward);
  Hit hit = hit_at(kStart + 0.6);
  planner.replan(hit, kStart);
  for (double now = kStart + 0.02; now < kStart + 0.45; now += 0.02) {
    hit.place += Vector3d(0.002, -0.005, 0.003);
    hit.time_s -= 0.002;
    const RacketState before = planner.at(now);
    EXPECT_TRUE(planner.replan(hit, now));
    EXPECT_LT(difference(planner.at(now), before), 1e-9);
  }
  EXPECT_TRUE(hits(planner.at(hit.time_s), hit));
}

TEST(RacketPathPlanner, TheSamePlanAgainChangesNothing)
{
  RacketPathPlanner once(kHome, kForward), often(kHome, kForward);
  const Hit hit = hit_at(kStart + 0.6);
  once.replan(hit, kStart);
  for (double now = kStart; now < kStart + 0.5; now += 0.016) {
    often.replan(hit, now);
    EXPECT_LT(difference(often.at(now + 0.05), once.at(now + 0.05)), 1e-6);
  }
}

TEST(RacketPathPlanner, CarriesOutTheHitOnceItIsTooLateToChange)
{
  RacketPathPlanner planner(kHome, kForward);
  const Hit hit = hit_at(kStart + 0.5);
  planner.replan(hit, kStart);
  EXPECT_FALSE(planner.replan(std::nullopt, kStart + 0.42));
  EXPECT_FALSE(planner.replan(hit_at(kStart + 0.7, {-0.9, 0, 0.3}), kStart + 0.45));
  EXPECT_TRUE(hits(planner.at(hit.time_s), hit));
}

TEST(RacketPathPlanner, GoesHomeOnceIfTheHitIsOff)
{
  RacketPathPlanner planner(kHome, kForward);
  planner.replan(hit_at(kStart + 0.6), kStart);
  const double off = kStart + 0.3;
  const RacketState before = planner.at(off);
  EXPECT_FALSE(is_home(before));
  EXPECT_TRUE(planner.replan(std::nullopt, off));
  EXPECT_LT(difference(planner.at(off), before), 1e-9);
  // Hearing it again must not put off the arrival.
  for (double now = off + 0.02; now < off + 0.5; now += 0.02) {
    EXPECT_FALSE(planner.replan(std::nullopt, now));
  }
  EXPECT_TRUE(is_home(planner.at(off + 0.5)));
}

TEST(RacketPathPlanner, FollowsANewHitOnTheWayHome)
{
  RacketPathPlanner planner(kHome, kForward);
  planner.replan(hit_at(kStart + 0.5), kStart);
  const double now = kStart + 0.7;
  const RacketState before = planner.at(now);
  EXPECT_FALSE(is_home(before));
  const Hit next = hit_at(kStart + 1.3, {-1, -0.3, 0.2});
  EXPECT_TRUE(planner.replan(next, now));
  EXPECT_LT(difference(planner.at(now), before), 1e-9);
  EXPECT_TRUE(hits(planner.at(next.time_s), next));
}

TEST(RacketPathPlanner, DoesNotHitTheSameBallTwice)
{
  RacketPathPlanner planner(kHome, kForward);
  planner.replan(hit_at(kStart + 0.5), kStart);
  // A message from before the hit, which arrives just after it.
  EXPECT_FALSE(planner.replan(hit_at(kStart + 0.65), kStart + 0.51));
  EXPECT_TRUE(is_home(planner.at(kStart + 1)));
  EXPECT_TRUE(planner.replan(hit_at(kStart + 0.85), kStart + 0.52));
}

TEST(RacketPathPlanner, DoesNotRushToAHitThatIsAlmostOver)
{
  RacketPathPlanner planner(kHome, kForward);
  EXPECT_FALSE(planner.replan(hit_at(kStart + 0.05), kStart));
  EXPECT_FALSE(planner.replan(hit_at(kStart - 1), kStart));
  EXPECT_TRUE(is_home(planner.at(kStart + 0.05)));
}

TEST(RacketPathPlanner, StartsFromTheMeasuredRacket)
{
  RacketPathPlanner planner(kHome, kForward);
  const Hit hit = hit_at(kStart + 0.6);
  planner.replan(hit, kStart);
  RacketState racket = planner.at(kStart + 0.3);
  racket.place.value.z() -= 0.02;
  racket.turn.value.y() += 0.05;
  const RacketState expected = racket;
  // Whatever a measurement says about accelerations, it cannot know them.
  racket.place.acceleration = {1, 2, 3};
  racket.turn.acceleration.setZero();
  EXPECT_TRUE(planner.replan(hit, kStart + 0.3, racket));
  EXPECT_LT(difference(planner.at(kStart + 0.3), expected), 1e-9);
  EXPECT_TRUE(hits(planner.at(hit.time_s), hit));
}

TEST(RacketPathPlanner, LeadsARacketThatIsNotHomeGentlyBack)
{
  RacketPathPlanner planner(kHome, kForward);
  RacketState racket = planner.at(kStart);
  racket.place.value.z() -= 0.02;
  EXPECT_TRUE(planner.replan(std::nullopt, kStart, racket));
  EXPECT_LT(difference(planner.at(kStart), racket), 1e-9);
  EXPECT_FALSE(is_home(planner.at(kStart + 0.09)));
  EXPECT_TRUE(is_home(planner.at(kStart + 0.1)));
}

}  // namespace
