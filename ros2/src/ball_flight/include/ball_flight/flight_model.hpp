#pragma once

#include <Eigen/Core>

namespace ball_flight
{

/// The ball at one moment, in the table frame.
struct Ball
{
  Eigen::Vector3d position;  // metres; the middle of the ball
  Eigen::Vector3d velocity;  // metres per second
  Eigen::Vector3d spin;      // radians per second, about the axis it points along
};

/// How this ball behaves in air. Found by calibration, never adjusted during play.
struct BallPhysics
{
  // Slowing down is `drag` times speed squared. In 1/m.
  double drag;
  // The push sideways is `curve` times spin times speed, when they are at right angles.
  double curve;
};

/// Predicts where a flying ball goes. Knows nothing about cameras, rackets or ROS.
class FlightModel
{
public:
  /// Throws std::invalid_argument if the numbers cannot be right.
  explicit FlightModel(const BallPhysics & physics);

  /// The ball this many seconds later. Throws std::invalid_argument for a negative time.
  Ball after(Ball ball, double seconds) const;

private:
  Eigen::Vector3d acceleration(const Eigen::Vector3d & velocity, const Eigen::Vector3d & spin) const;
  Ball step(const Ball & ball, double seconds) const;

  BallPhysics physics_;
};

}  // namespace ball_flight
