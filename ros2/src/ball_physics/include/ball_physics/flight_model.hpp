#pragma once

#include <Eigen/Core>

#include "ball_physics/ball.hpp"

namespace ball_physics
{

/// How air acts on this ball. Found by calibration, never adjusted during play.
struct Air
{
  // Slowing down is `drag` times speed squared. In 1/m.
  double drag;
  // The push sideways is `curve` times spin times speed, when they are at right angles.
  double curve;
};

/// Moves the ball through the air. Does not know that there is anything to hit.
class FlightModel
{
public:
  /// Throws std::invalid_argument if the numbers cannot be right.
  explicit FlightModel(const Air & air);

  /// The ball this many seconds later. Throws std::invalid_argument for a negative time.
  Ball after(Ball ball, double seconds) const;

private:
  Eigen::Vector3d acceleration(
    const Eigen::Vector3d & velocity, const Eigen::Vector3d & spin) const;
  Ball step(const Ball & ball, double seconds) const;

  Air air_;
};

}  // namespace ball_physics
