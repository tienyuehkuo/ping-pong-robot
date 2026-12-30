#include <cmath>
#include <deque>
#include <vector>

#include <gtest/gtest.h>

#include "path_follower/follow.hpp"

using Eigen::Vector3d;
using path_follower::Path;
using path_follower::PathPoint;
using path_follower::Paths;
using path_follower::Pose;
using path_follower::Velocity;
using path_follower::velocity_to_follow;

namespace
{

/// Swings 20 cm back and forth twice a second.
Paths swing()
{
  constexpr double kPace = 4 * M_PI;
  std::vector<PathPoint> points;
  for (int i = 0; i <= 200; ++i) {
    const double time_s = 0.01 * i;
    PathPoint point{time_s, {}, {}};
    point.pose.place.x() = 0.2 * std::sin(kPace * time_s);
    point.velocity.linear.x() = 0.2 * kPace * std::cos(kPace * time_s);
    points.push_back(point);
  }
  Paths paths;
  paths.add(Path(points));
  return paths;
}

constexpr double kStepS = 0.001;
constexpr int kDelaySteps = 20;
/// A velocity holds for a whole step, so on average it comes half a step later still.
constexpr double kArmDelayS = (kDelaySteps + 0.5) * kStepS;

/// Follows the swing with an arm that starts 1 cm off and answers late. Gives the largest error of
/// the last second.
double error_with(double assumed_delay_s, double correction_per_s)
{
  const auto paths = swing();
  std::deque<double> on_the_way(kDelaySteps, 0.);
  Pose racket;
  racket.place.x() = 0.01;
  double largest = 0;
  for (int step = 0; step < 1900; ++step) {
    const double time_s = step * kStepS;
    if (time_s > 0.9) {
      largest = std::max(largest, (paths.at(time_s).pose.place - racket.place).norm());
    }
    on_the_way.push_back(
      velocity_to_follow(paths, racket, time_s, {assumed_delay_s, correction_per_s}).linear.x());
    racket.place.x() += on_the_way.front() * kStepS;
    on_the_way.pop_front();
  }
  return largest;
}

TEST(Follow, AsksForTheVelocityThatThePathHasWhenTheArmGetsToIt)
{
  const auto paths = swing();
  const auto velocity = velocity_to_follow(paths, paths.at(0.3).pose, 0.3, {0.02, 10});
  EXPECT_NEAR(velocity.linear.x(), paths.at(0.32).velocity.linear.x(), 1e-9);
}

TEST(Follow, MovesTowardsTheRightPlace)
{
  Paths paths;
  paths.add(Path({PathPoint{0, {{1, 2, 3}, Eigen::Quaterniond::Identity()}, {}}}));
  const Pose measured{{1, 1.9, 3.2}, Eigen::Quaterniond::Identity()};
  const auto velocity = velocity_to_follow(paths, measured, 1, {0, 10});
  EXPECT_TRUE(velocity.linear.isApprox(Vector3d(0, 1, -2)));
  EXPECT_TRUE(velocity.angular.isZero());
}

TEST(Follow, TurnsTheShortWayAroundTheAxesOfTheTable)
{
  const Eigen::Quaterniond start(Eigen::AngleAxisd(1.2, Vector3d::UnitX()));
  Eigen::Quaterniond wanted = Eigen::AngleAxisd(0.1, Vector3d::UnitZ()) * start;
  wanted.coeffs() *= -1;  // The same direction, written the other way.
  Paths paths;
  paths.add(Path({PathPoint{0, {Vector3d::Zero(), wanted}, {}}}));
  const auto velocity = velocity_to_follow(paths, {Vector3d::Zero(), start}, 1, {0, 10});
  EXPECT_TRUE(velocity.angular.isApprox(Vector3d(0, 0, 1), 1e-9)) << velocity.angular;
}

TEST(Follow, AKnownDelayLeavesHardlyAnyError)
{
  EXPECT_LT(error_with(kArmDelayS, 10), 0.0005);
}

TEST(Follow, AnUnknownDelayMakesTheRacketLate)
{
  EXPECT_GT(error_with(0, 10), 0.02);
}

TEST(Follow, WithoutCorrectionAnErrorStays)
{
  EXPECT_GT(error_with(kArmDelayS, 0), 0.009);
}

}  // namespace
