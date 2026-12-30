#include <deque>
#include <utility>

#include <gtest/gtest.h>

#include "racket_path/racket_path_planner.hpp"

using Eigen::Vector3d;
using racket_path::Hit;
using racket_path::RacketPathPlanner;
using racket_path::RacketState;

namespace
{

constexpr double kStepS = 0.002;
const Vector3d kHome{-1.5, 0, 0.4};
const Hit kHit{0.6, {-0.95, 0.2, 0.3}, Vector3d(1, -0.2, 0.3).normalized(), {2, 0, 1}};

/// A racket that only gets a part of the speed that the path asks for.
struct Arm
{
  double part = 1;
  Vector3d push{0, 0, 0};  // All at once, 0.3 s before the hit.
};

struct Result
{
  double miss, slow, off_at_home;
};

/// The loop as it will run: a path from every measurement, 500 times a second. It takes 0.01 s until the
/// racket moves as that path says, and until then it follows the path before.
Result play(const Arm & arm, bool replan = true)
{
  RacketPathPlanner planner(kHome, Vector3d::UnitX());
  planner.replan(kHit, 0);
  std::deque<std::pair<double, RacketPathPlanner>> paths{{0, planner}};

  RacketState racket = planner.at(0);
  Result result{};
  for (int step = 0; step < 1000; ++step) {
    const double now = step * kStepS;
    if (step == 150) {
      racket.place.value += arm.push;
    }
    if (step == 300) {
      result.miss = (racket.place.value - kHit.place).norm();
      result.slow = (racket.place.velocity - kHit.velocity).norm();
    }
    if (replan) {
      if (planner.replan(kHit, now, racket)) {
        paths.emplace_back(now + 0.01, planner);
      }
    }
    while (paths.size() > 1 && paths[1].first <= now + 1e-9) {
      paths.pop_front();
    }
    racket.place.velocity =
      arm.part * paths.front().second.at(now + kStepS / 2).place.velocity;
    racket.place.value += kStepS * racket.place.velocity;
  }
  result.off_at_home = (racket.place.value - kHome).norm();
  return result;
}

TEST(RacketLoop, APushedRacketStillHitsAndGetsHome)
{
  const Arm pushed{1, {0, 0.03, -0.04}};
  const Result result = play(pushed);
  EXPECT_LT(result.miss, 1e-4);
  EXPECT_LT(result.slow, 1e-3);
  EXPECT_LT(result.off_at_home, 1e-3);
  // Without the loop, it stays 5 cm off.
  EXPECT_NEAR(play(pushed, false).miss, 0.05, 1e-4);
}

/// Every new path starts from a speed that is already too low. Still, that does not add up.
TEST(RacketLoop, ASlowRacketMissesLessThanWithoutTheLoop)
{
  const Arm slow{0.98, {0, 0, 0}};
  const Result result = play(slow);
  EXPECT_LT(result.miss, 0.005);
  EXPECT_LT(result.miss, 0.5 * play(slow, false).miss);
  EXPECT_LT(result.off_at_home, 1e-3);
}

}  // namespace
