#pragma once

#include <Eigen/Core>

#include "ball_physics/ball.hpp"

namespace ball_physics
{

/// How a surface treats the ball. The table and the racket each have their own numbers, found by
/// calibration and never adjusted during play.
struct Material
{
  // The part of the speed toward the surface that the ball keeps, away from it. From 0 to 1.
  double bounciness;
  // How hard the surface can grip the ball sideways, compared with how hard they press together.
  double friction;
};

// Both follow from the ball being a hollow shell (moment of inertia 2/3 m r^2).
// Sliding has stopped once friction has changed the ball's velocity by this part of it.
constexpr double kPartToStopSliding = 0.4;
// The spin changes by this times (from the middle of the ball to the touching point) x (change of
// velocity).
constexpr double kSpinPerPush = 1.5 / (kBallRadius * kBallRadius);

/// Bounces the ball off a flat surface. Does not know when or where they meet.
class ContactModel
{
public:
  /// Throws std::invalid_argument if the numbers cannot be right.
  explicit ContactModel(const Material & material);

  /// The ball just after it touched the surface. It does not change if it was not moving toward it.
  ///
  /// `facing` points out of the surface, on the side of the ball, and may have any length.
  /// `surface_velocity` is that of the place that is hit. The surface is far heavier than the
  /// ball, so the ball does not slow it down.
  /// Throws std::invalid_argument if `facing` has no direction.
  Ball after(
    Ball ball, const Eigen::Vector3d & facing,
    const Eigen::Vector3d & surface_velocity = Eigen::Vector3d::Zero()) const;

private:
  Material material_;
};

}  // namespace ball_physics
