#include <gtest/gtest.h>

#include "made_up_flight.hpp"

using flight_estimator::Misses;
using flight_estimator::Unknowns;

namespace
{

TEST(Misses, RightFlightHasNone)
{
  const Unknowns start = incoming_ball();
  const Eigen::VectorXd misses = Misses(kPath, lines_to(start, 0.8), kCameraError).of(start);
  ASSERT_EQ(misses.size(), 3 * 49 + 3);
  EXPECT_LT(misses.head(3 * 49).norm(), 1e-6);
  // Only the pull toward no spin is left.
  EXPECT_LT((misses.tail<3>() - Eigen::Vector3d(0.1, -0.6, 0.3)).norm(), 1e-12);
}

TEST(Misses, AreCountedInCameraErrors)
{
  // A ball straight ahead at 2 m that the camera saw one camera error to the side.
  const Eigen::Vector3d origin(0, 0, 0.5), seen(1, kCameraError, 0);
  Unknowns ball = Unknowns::Zero();
  ball.head<3>() = Eigen::Vector3d(2, 0, 0.5);
  const auto misses = Misses(kPath, {{0, origin, seen.normalized()}}, kCameraError).of(ball);
  EXPECT_NEAR(misses[1], -1, 1e-4);
  EXPECT_NEAR(misses.head<3>().norm(), 1, 1e-4);
  // A ball behind the camera is on the same endless line, but it is no good answer.
  ball[0] = -2;
  EXPECT_GT(Misses(kPath, {{0, origin, seen.normalized()}}, kCameraError).of(ball).norm(), 900);
}

TEST(Misses, ResponsesDoNotDependOnTheSizeOfTheNudges)
{
  // Through a bounce, away from the right answer, as in the middle of a fit.
  Unknowns guess = incoming_ball();
  guess.tail<3>().setZero();
  guess[3] += 0.3;
  const Misses misses(kPath, lines_to(incoming_ball(), 0.8), kCameraError);
  const Eigen::MatrixXd usual = misses.responses(guess);
  for (const double scale : {0.1, 10.}) {
    const Eigen::MatrixXd other = misses.responses(guess, scale);
    for (int i = 0; i < 9; ++i) {
      EXPECT_LT((other.col(i) - usual.col(i)).norm(), 0.002 * usual.col(i).norm())
        << "unknown " << i << ", nudges times " << scale;
    }
  }
}

}  // namespace
