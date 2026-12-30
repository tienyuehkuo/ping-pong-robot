#include <cmath>
#include <limits>
#include <stdexcept>

#include <gtest/gtest.h>
#include <Eigen/Geometry>

#include "hit_planner/hit_solver.hpp"

using ball_physics::Ball;
using ball_physics::ContactModel;
using ball_physics::FlightModel;
using ball_physics::Material;
using hit_planner::Hit;
using hit_planner::HitSolver;
using hit_planner::Target;
using Eigen::Vector3d;

namespace
{

constexpr double kRadius = ball_physics::kBallRadius;
const FlightModel kVacuum({.drag = 0, .curve = 0});
const FlightModel kAir({.drag = 0.134, .curve = 0.00342});
constexpr Material kGrippy{.bounciness = 0.85, .friction = 1.5};
constexpr Material kSlippery{.bounciness = 0.85, .friction = 0.3};
const Vector3d kNoSpin = Vector3d::Zero();
const Target kMiddle{.x = 0.7, .y = 0, .flight_time_s = 0.5, .spin = kNoSpin};

const Ball kArriving[] = {
  {{-0.97, 0.1, 0.3}, {-2, 0.1, 0.5}, {0, 0, 0}},
  {{-0.97, -0.4, 0.15}, {-4, -0.5, 1.5}, {40, -90, 30}},
  {{-1.4, 0.5, 0.25}, {-6, 1, -1}, {-60, 80, -100}},
};

/// Where the ball is when it should land, worked out from the racket alone.
Vector3d landing(const Ball & arriving, const Hit & hit, const Material & racket, double time)
{
  const Ball after = ContactModel(racket).after(arriving, hit.facing, hit.velocity);
  return kAir.after(after, time).position;
}

TEST(HitSolver, GivesTheBallTheLandingPlaceAndTheNearestSpin)
{
  const HitSolver solver(kAir, kGrippy);
  for (const Ball & arriving : kArriving) {
    for (const Target & target : {kMiddle, Target{1.2, -0.6, 0.4, {0, 100, -50}},
        Target{0.3, 0.6, 0.7, {30, -80, 120}}})
    {
      const auto hit = solver.solve(arriving, target);
      ASSERT_TRUE(hit);
      EXPECT_NEAR(hit->facing.norm(), 1, 1e-9);
      const Vector3d goal(target.x, target.y, kRadius);
      EXPECT_LT(
        (landing(arriving, *hit, kGrippy, target.flight_time_s) - goal).norm(), 1e-4);

      // The spin around the push stays what it was, and only there may the spin be wrong.
      const Vector3d push = (hit->ball_after.velocity - arriving.velocity).normalized();
      EXPECT_NEAR((hit->ball_after.spin - arriving.spin).dot(push), 0, 1e-6);
      EXPECT_LT((hit->ball_after.spin - target.spin).cross(push).norm(), 1e-6);
    }
  }
}

TEST(HitSolver, WithoutAirAndSpinTheAnswerCanBeWorkedOutByHand)
{
  const Ball arriving{{-0.8, 0, 0.22}, {-3, 0, 0}, kNoSpin};
  const auto hit = HitSolver(kVacuum, kGrippy).solve(arriving, kMiddle);
  ASSERT_TRUE(hit);
  // 1.5 metres ahead and 0.2 metres down in half a second.
  const Vector3d leaving(3, 0, -0.4 + 9.81 * 0.25);
  EXPECT_LT((hit->ball_after.velocity - leaving).norm(), 1e-9);

  // The racket faces along the change and adds to the bounce only what is missing.
  const Vector3d change = leaving - arriving.velocity;
  EXPECT_LT((hit->facing - change.normalized()).norm(), 1e-9);
  EXPECT_NEAR(
    (hit->velocity - arriving.velocity).dot(hit->facing), change.norm() / 1.85, 1e-9);
}

TEST(HitSolver, TopspinClosesTheRacketAndBrushesUp)
{
  const HitSolver solver(kAir, kGrippy);
  Target target = kMiddle;
  const auto flat = solver.solve(kArriving[0], target);
  target.spin.y() = 100;
  const auto brushed = solver.solve(kArriving[0], target);
  ASSERT_TRUE(flat && brushed);
  EXPECT_LT(brushed->facing.z(), flat->facing.z() - 0.1);
  EXPECT_GT(brushed->velocity.z(), flat->velocity.z() + 1);
}

TEST(HitSolver, WithTooLittleFrictionTheBallStillLandsInTheRightPlace)
{
  const HitSolver solver(kAir, kSlippery);
  for (const Ball & arriving : kArriving) {
    double before = -std::numeric_limits<double>::infinity();
    for (const double asked : {0., 100., 1000.}) {
      SCOPED_TRACE(asked);
      Target target = kMiddle;
      target.spin.y() = asked;
      const auto hit = solver.solve(arriving, target);
      ASSERT_TRUE(hit);
      EXPECT_LT(
        (landing(arriving, *hit, kSlippery, 0.5) - Vector3d(0.7, 0, kRadius)).norm(), 1e-3);
      EXPECT_GT(hit->ball_after.spin.y(), before);
      before = hit->ball_after.spin.y();
    }
    EXPECT_LT(before, 400);  // Far from the 1000 that was asked for.
  }
}

TEST(HitSolver, ARacketCannotPullTheBall)
{
  // It already flies toward the target, faster than it should.
  const Ball too_fast{{-0.97, 0, 0.3}, {10, 0, 0}, kNoSpin};
  EXPECT_FALSE(HitSolver(kAir, kGrippy).solve(too_fast, kMiddle));
}

TEST(HitSolver, RejectsWhatCannotBeRight)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(HitSolver(kAir, {.bounciness = 1.1, .friction = 0.3}), std::invalid_argument);
  const HitSolver solver(kAir, kGrippy);
  for (const Target & bad : {Target{-0.7, 0, 0.5, kNoSpin}, Target{nan, 0, 0.5, kNoSpin}, Target{0.7, nan, 0.5, kNoSpin},
      Target{0.7, 0, 0, kNoSpin}, Target{0.7, 0, -0.5, kNoSpin}, Target{0.7, 0, nan, kNoSpin},
      Target{0.7, 0, 0.5, {nan, 0, 0}}, Target{0.7, 0, 0.5, {0, 0, nan}}})
  {
    EXPECT_THROW(solver.solve(kArriving[0], bad), std::invalid_argument);
  }
}

}  // namespace
