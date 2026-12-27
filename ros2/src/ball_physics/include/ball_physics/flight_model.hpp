#pragma once

#include <Eigen/Core>

namespace ball_physics
{

/// The ball at one moment, in the table frame: from the middle of the tabletop, x along the
/// table and z up.
struct Ball
{
  Eigen::Vector3d position;  // metres; the middle of the ball
  Eigen::Vector3d velocity;  // metres per second
  Eigen::Vector3d spin;      // radians per second, about the axis it points along
};

/// How this ball behaves in air and on this table.
/// Found by calibration, never adjusted during play.
struct BallPhysics
{
  // Slowing down is `drag` times speed squared. In 1/m.
  double drag;
  // The push sideways is `curve` times spin times speed, when they are at right angles.
  double curve;
  // The part of its downward speed that a ball keeps, upward, after a bounce. From 0 to 1.
  double bounciness;
  // How hard the table can grip the ball sideways, compared with how hard they press together.
  double friction;
};

/// Predicts where a flying ball goes, through bounces on the table.
/// Knows nothing about cameras, rackets or ROS.
class FlightModel
{
public:
  /// Throws std::invalid_argument if the numbers cannot be right.
  explicit FlightModel(const BallPhysics & physics);

  /// The ball this many seconds later. Throws std::invalid_argument for a negative time.
  Ball after(Ball ball, double seconds) const;

private:
  Eigen::Vector3d acceleration(
    const Eigen::Vector3d & velocity, const Eigen::Vector3d & spin) const;
  Ball fly(const Ball & ball, double seconds) const;
  double time_to_table(const Ball & ball, double seconds) const;
  Ball bounce(Ball ball) const;

  BallPhysics physics_;
};

}  // namespace ball_physics
