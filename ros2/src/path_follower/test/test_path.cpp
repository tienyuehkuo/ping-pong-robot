#include <stdexcept>

#include <gtest/gtest.h>

#include "path_follower/path.hpp"

using Eigen::Vector3d;
using path_follower::Path;
using path_follower::PathPoint;
using path_follower::Paths;

namespace
{

PathPoint point(double time_s, double x, double speed)
{
  return {time_s, {{x, 0, 0}, Eigen::Quaterniond::Identity()}, {{speed, 0, 0}, Vector3d::Zero()}};
}

/// x = time cubed, which the curve between points can follow exactly.
Path cubic_path()
{
  return Path({point(1, 1, 3), point(2, 8, 12), point(3, 27, 27)});
}

TEST(Path, GoesThroughItsPointsWithTheirVelocities)
{
  const auto middle = cubic_path().at(2);
  EXPECT_NEAR(middle.pose.place.x(), 8, 1e-12);
  EXPECT_NEAR(middle.velocity.linear.x(), 12, 1e-12);
}

TEST(Path, FillsInSmoothlyBetweenPoints)
{
  const auto between = cubic_path().at(2.5);
  EXPECT_NEAR(between.pose.place.x(), 15.625, 1e-12);
  EXPECT_NEAR(between.velocity.linear.x(), 18.75, 1e-12);
}

TEST(Path, TurnsBetweenPoints)
{
  auto first = point(0, 0, 0);
  auto last = point(1, 0, 0);
  last.pose.turn = Eigen::AngleAxisd(0.4, Vector3d::UnitZ());
  first.velocity.angular = last.velocity.angular = {0, 0, 0.4};
  const auto middle = Path({first, last}).at(0.5);
  const Eigen::Quaterniond half(Eigen::AngleAxisd(0.2, Vector3d::UnitZ()));
  EXPECT_NEAR(middle.pose.turn.angularDistance(half), 0, 1e-7);
  EXPECT_NEAR(middle.velocity.angular.z(), 0.4, 1e-12);
}

TEST(Path, StandsStillBeforeAndAfter)
{
  EXPECT_NEAR(cubic_path().at(0).pose.place.x(), 1, 1e-12);
  EXPECT_NEAR(cubic_path().at(9).pose.place.x(), 27, 1e-12);
  EXPECT_TRUE(cubic_path().at(0).velocity.linear.isZero());
  EXPECT_TRUE(cubic_path().at(3).velocity.linear.isZero());
}

TEST(Path, RefusesPointsThatMakeNoPath)
{
  EXPECT_THROW(Path({}), std::invalid_argument);
  EXPECT_THROW(Path({point(1, 0, 0), point(1, 0, 0)}), std::invalid_argument);
}

TEST(Paths, KeepTheOldPathUntilTheNewOneStarts)
{
  Paths paths;
  paths.add(Path({point(0, 1, 0)}));
  paths.add(Path({point(5, 2, 0)}));
  EXPECT_DOUBLE_EQ(paths.at(4.9).pose.place.x(), 1);
  EXPECT_DOUBLE_EQ(paths.at(5).pose.place.x(), 2);
}

TEST(Paths, ANewPathReplacesLaterOnes)
{
  Paths paths;
  paths.add(Path({point(0, 1, 0)}));
  paths.add(Path({point(5, 2, 0)}));
  paths.add(Path({point(4, 3, 0)}));
  EXPECT_DOUBLE_EQ(paths.at(4.5).pose.place.x(), 3);
  EXPECT_DOUBLE_EQ(paths.at(6).pose.place.x(), 3);
}

TEST(Paths, ForgetOnlyWhatNoLongerHolds)
{
  Paths paths;
  paths.add(Path({point(0, 1, 0)}));
  paths.add(Path({point(5, 2, 0)}));
  paths.forget_before(4);
  EXPECT_DOUBLE_EQ(paths.at(4).pose.place.x(), 1);
  paths.forget_before(6);
  EXPECT_DOUBLE_EQ(paths.at(4).pose.place.x(), 2);
}

TEST(Paths, SayWhenThereIsNoPath)
{
  EXPECT_TRUE(Paths().empty());
  EXPECT_THROW(Paths().at(0), std::logic_error);
}

}  // namespace
