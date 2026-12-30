#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "racket_path/smooth_curve.hpp"

namespace racket_path
{

/// Where the racket is, how it is turned, and how both change. In the table frame.
struct RacketState
{
  Motion place;  // Of the middle of the side that hits the ball, in metres.
  // How the racket is turned away from home: it points along the axis, and its length is the angle
  // in radians. At home it is zero. Its velocity is not the angular velocity; see below.
  Motion turn;
};


/// One smooth way of the whole racket from one state to another.
class RacketPath
{
public:
  /// Throws std::invalid_argument if the time is not positive or a number is not finite.
  RacketPath(const RacketState & start, const RacketState & goal, double seconds);

  /// The state this long after the start. Before the start it is the start, and after the end it
  /// is the goal.
  RacketState at(double seconds) const;

private:
  SmoothCurve place_;
  SmoothCurve turn_;
};

/// The smallest turn that makes a racket face another way. Both facings have a length of 1.
///
/// A facing leaves open where the handle points. The smallest turn moves it as little as possible.
Eigen::Vector3d smallest_turn(
  const Eigen::Vector3d & home_facing, const Eigen::Vector3d & facing);

/// The turn as a rotation. It takes the facing at home to the facing now, and so with the handle.
Eigen::Quaterniond rotation(const Eigen::Vector3d & turn);

/// How fast the racket really turns, in radians per second about the axis it points along.
///
/// While the axis stays the same, this is just the velocity of the turn. If the axis changes too,
/// the rotations mix, because the order of rotations matters.
Eigen::Vector3d angular_velocity(const Motion & turn);

/// The other way round: the turn and its velocity, for a racket that is seen with this rotation and
/// angular velocity. Its acceleration is not known and set to zero.
Motion turn_from(const Eigen::Quaterniond & rotation, const Eigen::Vector3d & angular_velocity);

}  // namespace racket_path
