#include <limits>
#include <stdexcept>

#include <gtest/gtest.h>
#include <Eigen/Geometry>

#include "ball_physics/contact_model.hpp"
#include "expect_near.hpp"

using ball_physics::Ball;
using ball_physics::ContactModel;
using Eigen::Vector3d;

namespace
{

constexpr double kRadius = ball_physics::kBallRadius;
const ContactModel kSurface({.bounciness = 0.85, .friction = 0.3});
const Vector3d kUp = Vector3d::UnitZ();
const Vector3d kNoSpin = Vector3d::Zero();

Ball bounced(const Vector3d & velocity, const Vector3d & spin)
{
  return kSurface.after({{0.3, 0.1, kRadius}, velocity, spin}, kUp);
}

/// How fast the ball's lowest point slides over a level surface at rest.
Vector3d sliding(const Ball & ball)
{
  Vector3d speed = ball.velocity + ball.spin.cross(Vector3d(0, 0, -kRadius));
  speed.z() = 0;
  return speed;
}

TEST(ContactModel, BounceTurnsSpeedIntoSpinWhenTheSurfaceGrips)
{
  // Slow enough sideways for friction to stop the sliding completely. A hollow ball without
  // spin then keeps 3/5 of its speed.
  const Ball ball = bounced({1, 0, -3}, kNoSpin);
  expect_near(ball.velocity, {0.6, 0, 0.85 * 3});
  expect_near(ball.spin, {0, 0.6 / kRadius, 0});
  expect_near(sliding(ball), Vector3d::Zero());
  expect_near(ball.position, {0.3, 0.1, kRadius});
}

TEST(ContactModel, FrictionIsLimitedWhenTheBallSlidesFast)
{
  const Ball ball = bounced({6, 0, -1}, kNoSpin);
  // Friction can change the speed by at most 0.3 of the change upward.
  expect_near(ball.velocity, {6 - 0.3 * 1.85, 0, 0.85});
  EXPECT_GT(sliding(ball).x(), 0);
}

TEST(ContactModel, SpinChangesTheBounce)
{
  const Vector3d velocity(4, 0, -3);
  const double plain = bounced(velocity, kNoSpin).velocity.x();
  EXPECT_GT(bounced(velocity, {0, 300, 0}).velocity.x(), plain);   // Topspin shoots forward.
  EXPECT_LT(bounced(velocity, {0, -300, 0}).velocity.x(), plain);  // Backspin holds it back.
  // A ball that already rolls does not slide, so the surface does not grip it at all.
  expect_near(bounced(velocity, {0, 4 / kRadius, 0}).velocity, {4, 0, 0.85 * 3});
  // Spin around the upright axis turns on the spot.
  expect_near(bounced({0, 0, -3}, {0, 0, 200}).spin, {0, 0, 200});
}

TEST(ContactModel, SurfaceAtRestNeverAddsEnergy)
{
  const auto energy = [](const Ball & ball) {
      // Per kilogram, for a hollow ball.
      return ball.velocity.squaredNorm() / 2 + kRadius * kRadius / 3 * ball.spin.squaredNorm();
    };
  for (const double spin : {-400., -50., 0., 50., 400.}) {
    for (const double speed : {0., 2., 9.}) {
      const Ball before{{0, 0, kRadius}, {speed, 1, -2}, {spin / 2, spin, spin}};
      EXPECT_LT(energy(bounced(before.velocity, before.spin)), energy(before));
    }
  }
}

TEST(ContactModel, TiltingEverythingTiltsTheResult)
{
  const Eigen::Matrix3d tilt =
    Eigen::AngleAxisd(1.1, Vector3d(1, -2, 0.5).normalized()).toRotationMatrix();
  const Vector3d velocity(5, 1, -3), spin(40, -150, 80), moving(0.5, 0.2, 1.5);
  const Ball level = kSurface.after({{0, 0, 0}, velocity, spin}, kUp, moving);
  // The length of the facing direction does not matter.
  const Ball tilted = kSurface.after(
    {{0, 0, 0}, tilt * velocity, tilt * spin}, 7 * tilt * kUp, tilt * moving);
  expect_near(tilted.velocity, tilt * level.velocity);
  expect_near(tilted.spin, tilt * level.spin);
}

TEST(ContactModel, MovingSurfaceHitsTheBallHarder)
{
  // An upright racket faces the opponent, along x, and swings that way at 2 m/s. A ball comes at
  // 4 m/s, so they meet at 6 m/s. It leaves the racket at 0.85 * 6, and the racket adds its own 2.
  const Vector3d facing(1, 0, 0), swing(2, 0, 0);
  const Ball ball = kSurface.after({{0, 0, 0.3}, {-4, 0, 0}, kNoSpin}, facing, swing);
  expect_near(ball.velocity, {0.85 * 6 + 2, 0, 0});
  expect_near(ball.spin, kNoSpin);
}

TEST(ContactModel, BrushingUpwardMakesTopspin)
{
  // The racket faces the opponent and also moves up, so it drags the back of the ball upward.
  // The ball then flies along x, and topspin on that flight is spin about +y.
  const Ball ball = kSurface.after(
    {{0, 0, 0.3}, {-4, 0, 0}, kNoSpin}, {1, 0, 0}, {2, 0, 1.5});
  EXPECT_GT(ball.velocity.z(), 0);
  EXPECT_GT(ball.spin.y(), 0);
}

TEST(ContactModel, BallThatMovesAwayIsNotHit)
{
  const Ball leaving{{0, 0, kRadius}, {1, 0, 2}, {10, 20, 30}};
  const Ball same = kSurface.after(leaving, kUp);
  EXPECT_EQ(same.velocity, leaving.velocity);
  EXPECT_EQ(same.spin, leaving.spin);
  // Unless the surface catches up with it.
  EXPECT_GT(kSurface.after(leaving, kUp, {0, 0, 3}).velocity.z(), 3);
}

TEST(ContactModel, RejectsWhatCannotBeRight)
{
  constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
  constexpr double kInfinity = std::numeric_limits<double>::infinity();
  for (const double bad : {-0.1, kNan, kInfinity}) {
    SCOPED_TRACE(bad);
    EXPECT_THROW(ContactModel({.bounciness = bad, .friction = 0}), std::invalid_argument);
    EXPECT_THROW(ContactModel({.bounciness = 0, .friction = bad}), std::invalid_argument);
  }
  EXPECT_THROW(ContactModel({.bounciness = 1.01, .friction = 0}), std::invalid_argument);
  const Ball ball{{0, 0, 0}, {0, 0, -1}, kNoSpin};
  EXPECT_THROW(kSurface.after(ball, {0, 0, 0}), std::invalid_argument);
  EXPECT_THROW(kSurface.after(ball, {0, kNan, 1}), std::invalid_argument);
}

}  // namespace
