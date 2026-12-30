#include <limits>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include "path_follower/path.hpp"

using Eigen::Vector3d;
using path_follower::Path;
using path_follower::Velocity;

namespace
{

const Vector3d kZero = Vector3d::Zero();
const Velocity kSlow{{1, 0, 2}, {0, 0, 4}};
const Velocity kFast{{3, 0, 0}, {0, 2, 0}};

void expect_same(const Velocity & a, const Velocity & b)
{
  EXPECT_LT((a.linear - b.linear).norm(), 1e-9);
  EXPECT_LT((a.angular - b.angular).norm(), 1e-9);
}

TEST(Path, ChangesTheVelocityEvenlyBetweenPoints)
{
  const Path path({{10, kSlow}, {12, kFast}, {13, {kZero, kZero}}});
  expect_same(path.velocity_at(10), kSlow);
  expect_same(path.velocity_at(10.5), {{1.5, 0, 1.5}, {0, 0.5, 3}});
  expect_same(path.velocity_at(12), kFast);
  expect_same(path.velocity_at(12.5), {{1.5, 0, 0}, {0, 1, 0}});
}

TEST(Path, KeepsTheVelocityOfItsEndsOutside)
{
  const Path path({{10, kSlow}, {12, kFast}});
  expect_same(path.velocity_at(9), kSlow);
  expect_same(path.velocity_at(13), kFast);
  expect_same(Path({{10, kSlow}}).velocity_at(10), kSlow);
}

TEST(Path, NeedsPointsWithRisingTimes)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(Path(std::vector<Path::Point>{}), std::invalid_argument);
  EXPECT_THROW(Path({{10, kSlow}, {10, kFast}}), std::invalid_argument);
  EXPECT_THROW(Path({{10, kSlow}, {nan, kFast}}), std::invalid_argument);
}

}  // namespace
