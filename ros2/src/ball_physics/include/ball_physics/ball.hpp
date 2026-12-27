#pragma once

#include <cmath>

#include <Eigen/Core>

namespace ball_physics
{

constexpr double kBallRadius = 0.02;  // metres

/// The ball at one moment, in the table frame: from the middle of the tabletop, x along the
/// table and z up.
struct Ball
{
  Eigen::Vector3d position;  // metres; the middle of the ball
  Eigen::Vector3d velocity;  // metres per second
  Eigen::Vector3d spin;      // radians per second, about the axis it points along
};

/// Whether a number is usable where a negative one makes no sense. A NaN is not.
inline bool is_finite_and_not_negative(double number)
{
  return number >= 0 && std::isfinite(number);
}

}  // namespace ball_physics
