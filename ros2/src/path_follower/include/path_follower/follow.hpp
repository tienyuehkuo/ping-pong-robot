#pragma once

#include "path_follower/path.hpp"

namespace path_follower
{

struct FollowSettings
{
  /// From measuring the racket until a velocity based on that measurement moves it.
  double arm_delay_s;
  /// How much speed to add for each metre or radian that the racket is off.
  double correction_per_s;
};

/// The velocity to ask for now, so that the racket follows the path.
///
/// It is the velocity that the path has when the arm will get to it, plus a correction. The racket
/// is compared with the path at the time when it was measured, because the arm's delay is not an
/// error.
Velocity velocity_to_follow(
  const Paths & paths, const Pose & measured, double measured_at_s, const FollowSettings & settings);

}  // namespace path_follower
