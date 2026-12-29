#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include <gtest/gtest.h>

#include "racket_path/smooth_curve.hpp"

using racket_path::Motion;
using racket_path::SmoothCurve;
using Eigen::Vector3d;

namespace
{

const Vector3d kZero = Vector3d::Zero();
const Motion kStart{{-1.6, 0.1, 0.2}, {0.5, -1, 0.3}, {2, 5, -4}};
const Motion kEnd{{-0.97, -0.3, 0.3}, {1.9, 0.2, 1.2}, kZero};

void expect_near(const Motion & a, const Motion & b, double error)
{
  EXPECT_LT((a.value - b.value).norm(), error);
  EXPECT_LT((a.velocity - b.velocity).norm(), error);
  EXPECT_LT((a.acceleration - b.acceleration).norm(), error);
}

TEST(SmoothCurve, BeginsAndEndsAsAsked)
{
  for (const double seconds : {0.05, 0.4, 2.}) {
    const SmoothCurve curve(kStart, kEnd, seconds);
    expect_near(curve.at(0), kStart, 1e-9);
    expect_near(curve.at(seconds), kEnd, 1e-9);
    expect_near(curve.at(-1), kStart, 1e-9);
    expect_near(curve.at(seconds + 1), kEnd, 1e-9);
  }
}

TEST(SmoothCurve, VelocityAndAccelerationSayHowTheValueChanges)
{
  const SmoothCurve curve(kStart, kEnd, 0.4);
  constexpr double kNudge = 1e-5;
  for (double time = 0.02; time < 0.4; time += 0.02) {
    const Motion now = curve.at(time), before = curve.at(time - kNudge),
      after = curve.at(time + kNudge);
    EXPECT_LT(((after.value - before.value) / (2 * kNudge) - now.velocity).norm(), 1e-6);
    EXPECT_LT(((after.velocity - before.velocity) / (2 * kNudge) - now.acceleration).norm(), 1e-5);
  }
}

TEST(SmoothCurve, FromRestToRestIsTheKnownSmoothestMotion)
{
  const Motion there{{1, 0, 0}, kZero, kZero};
  const SmoothCurve curve({kZero, kZero, kZero}, there, 2);
  const Motion middle = curve.at(1);
  EXPECT_NEAR(middle.value.x(), 0.5, 1e-12);
  EXPECT_NEAR(middle.velocity.x(), 1.875 / 2, 1e-12);
  EXPECT_NEAR(middle.acceleration.x(), 0, 1e-12);
}

TEST(SmoothCurve, SolvingAgainOnTheWayDoesNotChangeTheRest)
{
  const SmoothCurve curve(kStart, kEnd, 0.4);
  const SmoothCurve again(curve.at(0.15), kEnd, 0.25);
  for (double time = 0; time <= 0.25; time += 0.01) {
    expect_near(again.at(time), curve.at(0.15 + time), 1e-9);
  }
}

TEST(SmoothCurve, KeepsAlmostTheSameVelocityAroundAHit)
{
  // The racket may meet the ball a little earlier than planned.
  const Motion rest{{-1.4, 0, 0.3}, kZero, kZero};
  const SmoothCurve curve(rest, {{-1, 0, 0.3}, {2, 0, 0}, kZero}, 0.5);
  EXPECT_NEAR(curve.at(0.49).velocity.x(), 2, 0.01);
}

TEST(SmoothCurve, GoesBackFirstOnlyIfTheWayIsTooShort)
{
  const auto lowest = [](double distance) {
      const SmoothCurve curve({kZero, kZero, kZero}, {{distance, 0, 0}, {2, 0, 0}, kZero}, 0.5);
      double lowest = 0;
      for (double time = 0; time < 0.5; time += 0.001) {
        lowest = std::min(lowest, curve.at(time).value.x());
      }
      return lowest;
    };
  // The limit is 0.4 times the speed times the time.
  EXPECT_GT(lowest(0.41), -1e-12);
  EXPECT_LT(lowest(0.3), -0.005);
  EXPECT_LT(lowest(0), -0.1);
}

TEST(SmoothCurve, RejectsWhatCannotBeRight)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double infinity = std::numeric_limits<double>::infinity();
  for (const double seconds : {0., -0.1, nan, infinity}) {
    EXPECT_THROW(SmoothCurve(kStart, kEnd, seconds), std::invalid_argument);
  }
  Motion bad = kEnd;
  bad.velocity.y() = nan;
  EXPECT_THROW(SmoothCurve(kStart, bad, 1), std::invalid_argument);
  EXPECT_THROW(SmoothCurve(bad, kEnd, 1), std::invalid_argument);
}

}  // namespace
