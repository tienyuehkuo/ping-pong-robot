#include <cmath>
#include <numbers>

#include <gtest/gtest.h>

#include "racket_path/racket_path.hpp"

using racket_path::angular_velocity;
using racket_path::Motion;
using racket_path::RacketPath;
using racket_path::RacketState;
using racket_path::rotation;
using racket_path::smallest_turn;
using Eigen::Vector3d;

namespace
{

const Vector3d kZero = Vector3d::Zero();
const Vector3d kForward = Vector3d::UnitX();
const Vector3d kHandle = Vector3d::UnitY();  // Sideways, when the racket is at home.
const RacketState kHome{{{-1.6, 0, 0.2}, kZero, kZero}, {kZero, kZero, kZero}};

RacketState hit(const Vector3d & facing)
{
  return {{{-0.97, 0.3, 0.25}, {1.8, -0.2, 1}, kZero},
    {smallest_turn(kForward, facing), kZero, kZero}};
}

/// The angular velocity, from how the rotation changes in a tiny time.
Vector3d measured_turning(const RacketPath & path, double time)
{
  constexpr double kNudge = 1e-5;
  const Eigen::AngleAxisd change(
    rotation(path.at(time + kNudge).turn.value) *
    rotation(path.at(time - kNudge).turn.value).conjugate());
  return change.angle() / (2 * kNudge) * change.axis();
}

TEST(SmallestTurn, FacesTheRightWayAndMovesTheHandleLittle)
{
  for (const Vector3d & to : {Vector3d(1, 0, 0), Vector3d(1, 0, 0.4), Vector3d(1, -0.5, 0.2),
      Vector3d(0.3, 0.6, -0.5), Vector3d(0, 0, 1)})
  {
    SCOPED_TRACE(to.transpose());
    const Vector3d facing = to.normalized(), turn = smallest_turn(kForward, facing);
    EXPECT_LT((rotation(turn) * kForward - facing).norm(), 1e-9);
    // No turning about the facing itself.
    EXPECT_NEAR(turn.dot(kForward), 0, 1e-9);
    EXPECT_NEAR(turn.norm(), std::acos(kForward.dot(facing)), 1e-7);
  }
  // Tilting up and down leaves a sideways handle where it is.
  const Vector3d up = smallest_turn(kForward, Vector3d(1, 0, 0.4).normalized());
  EXPECT_LT((rotation(up) * kHandle - kHandle).norm(), 1e-9);
  // Even all the way round, it is a turn of half a circle.
  EXPECT_NEAR(smallest_turn(kForward, -kForward).norm(), std::numbers::pi, 1e-6);
}

TEST(RacketPath, ArrivesWithTheRightFacingAndSpeedWithoutTurning)
{
  const Vector3d facing = Vector3d(1, -0.3, 0.3).normalized();
  const RacketPath path(kHome, hit(facing), 0.5);
  const RacketState start = path.at(0), end = path.at(0.5);
  EXPECT_LT((start.place.value - kHome.place.value).norm(), 1e-9);
  EXPECT_LT((rotation(start.turn.value) * kForward - kForward).norm(), 1e-9);
  EXPECT_LT((end.place.value - Vector3d(-0.97, 0.3, 0.25)).norm(), 1e-9);
  EXPECT_LT((end.place.velocity - Vector3d(1.8, -0.2, 1)).norm(), 1e-9);
  EXPECT_LT((rotation(end.turn.value) * kForward - facing).norm(), 1e-9);
  EXPECT_LT(angular_velocity(end.turn).norm(), 1e-9);

  // 10 ms before the hit, it already faces the right way to within a hundredth of a degree.
  const Vector3d early = rotation(path.at(0.49).turn.value) * kForward;
  EXPECT_LT((early - facing).norm(), 2e-4);
  EXPECT_LT(angular_velocity(path.at(0.49).turn).norm(), 0.05);
}

TEST(RacketPath, AngularVelocityIsHowTheRacketReallyTurns)
{
  // From one tilt to quite another, so that the axis changes on the way.
  const RacketState tilted = hit(Vector3d(0.2, 1, 0.3).normalized());
  RacketState turning = hit(Vector3d(1, -0.4, 0.8).normalized());
  turning.turn.velocity = {1, -2, 3};
  const RacketPath path(turning, tilted, 0.5);
  bool axis_matters = false;
  for (double time = 0.02; time < 0.5; time += 0.02) {
    const Motion turn = path.at(time).turn;
    EXPECT_LT((angular_velocity(turn) - measured_turning(path, time)).norm(), 1e-4);
    axis_matters |= (angular_velocity(turn) - turn.velocity).norm() > 0.1;
  }
  EXPECT_TRUE(axis_matters);
}

TEST(RacketPath, AngularVelocityHasNoJumpNearHome)
{
  const Vector3d velocity(1, 2, 3);
  for (const double angle : {0., 0.99e-4, 1.01e-4}) {
    const Vector3d turning = angular_velocity({angle * Vector3d(0, 0.6, 0.8), velocity, kZero});
    EXPECT_LT((turning - velocity).norm(), 3e-4);
  }
}

TEST(RacketPath, FindsTheTurnOfARacketThatIsSeen)
{
  for (const double angle : {0., 1e-5, 0.4, 2.5}) {
    const Motion turn{angle * Vector3d(0, 0.6, 0.8), {1, -2, 3}, kZero};
    const Motion found =
      racket_path::turn_from(racket_path::rotation(turn.value), angular_velocity(turn));
    EXPECT_LT((found.value - turn.value).norm(), 1e-9) << angle;
    EXPECT_LT((found.velocity - turn.velocity).norm(), 1e-9) << angle;
  }
}

}  // namespace
