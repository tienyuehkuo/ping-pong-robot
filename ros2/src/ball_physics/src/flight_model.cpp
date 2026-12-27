#include "ball_physics/flight_model.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <Eigen/Geometry>

namespace ball_physics
{

namespace
{
const Eigen::Vector3d kGravity(0, 0, -9.81);
constexpr double kBallRadius = 0.02;
constexpr double kHalfTableLength = 1.37;
constexpr double kHalfTableWidth = 0.7625;
// Short enough that shorter steps change a flight by far less than a millimetre.
constexpr double kLongestStepS = 0.01;

bool is_positive(double number)
{
  // Written so that a NaN fails.
  return number >= 0 && std::isfinite(number);
}

bool is_over_table(const Eigen::Vector3d & position)
{
  return std::abs(position.x()) <= kHalfTableLength && std::abs(position.y()) <= kHalfTableWidth;
}
}  // namespace

FlightModel::FlightModel(const BallPhysics & physics)
: physics_(physics)
{
  if (!is_positive(physics.drag) || !is_positive(physics.curve) ||
    !is_positive(physics.bounciness) || !is_positive(physics.friction))
  {
    throw std::invalid_argument("the ball's numbers must be finite and not negative");
  }
  if (physics.bounciness > 1) {
    throw std::invalid_argument("a ball cannot bounce up faster than it came down");
  }
}

Ball FlightModel::after(Ball ball, double seconds) const
{
  if (!is_positive(seconds)) {
    throw std::invalid_argument("can only predict a finite time ahead");
  }
  while (seconds > 0) {
    const double length = std::min(seconds, kLongestStepS);
    seconds -= length;
    const Ball next = fly(ball, length);
    // The middle of the ball is one radius above the table when they touch.
    const bool reaches_table =
      ball.position.z() >= kBallRadius && next.position.z() < kBallRadius;
    const double fall = reaches_table ? time_to_table(ball, length) : 0;
    const Ball touching = reaches_table ? fly(ball, fall) : next;
    if (!reaches_table || !is_over_table(touching.position)) {
      ball = next;
      continue;
    }
    ball = fly(bounce(touching), length - fall);
    // A ball that hardly bounces any more would sink into the table, so keep it on top.
    ball.position.z() = std::max(ball.position.z(), kBallRadius);
  }
  return ball;
}

Eigen::Vector3d FlightModel::acceleration(
  const Eigen::Vector3d & velocity, const Eigen::Vector3d & spin) const
{
  return kGravity -
         physics_.drag * velocity.norm() * velocity +
         physics_.curve * spin.cross(velocity);
}

/// Moves the ball through the air by one short time.
///
/// The acceleration changes along the way, because it depends on the velocity. So look at it
/// four times, at the start, twice in the middle and at the end, and use a weighted average.
/// This is the classic Runge-Kutta method.
Ball FlightModel::fly(const Ball & ball, double seconds) const
{
  const double half = seconds / 2;
  const Eigen::Vector3d v1 = ball.velocity;
  const Eigen::Vector3d a1 = acceleration(v1, ball.spin);
  const Eigen::Vector3d v2 = ball.velocity + half * a1;
  const Eigen::Vector3d a2 = acceleration(v2, ball.spin);
  const Eigen::Vector3d v3 = ball.velocity + half * a2;
  const Eigen::Vector3d a3 = acceleration(v3, ball.spin);
  const Eigen::Vector3d v4 = ball.velocity + seconds * a3;
  const Eigen::Vector3d a4 = acceleration(v4, ball.spin);
  return {
    ball.position + seconds / 6 * (v1 + 2 * v2 + 2 * v3 + v4),
    ball.velocity + seconds / 6 * (a1 + 2 * a2 + 2 * a3 + a4),
    ball.spin};
}

/// When a ball that is below the table's surface after `seconds` touched it.
double FlightModel::time_to_table(const Ball & ball, double seconds) const
{
  double above = 0, below = seconds;
  // Halve the possible time again and again. Thirty times leaves far less than a nanosecond.
  for (int i = 0; i < 30; ++i) {
    const double middle = (above + below) / 2;
    if (fly(ball, middle).position.z() >= kBallRadius) {
      above = middle;
    } else {
      below = middle;
    }
  }
  return above;
}

/// The table pushes the ball up, and friction acts against the sliding of the ball's lowest
/// point. The bounce takes no time.
Ball FlightModel::bounce(Ball ball) const
{
  const Eigen::Vector3d to_lowest_point(0, 0, -kBallRadius);
  Eigen::Vector3d sliding = ball.velocity + ball.spin.cross(to_lowest_point);
  sliding.z() = 0;
  const double push_up = (1 + physics_.bounciness) * -ball.velocity.z();

  // Friction changes both speed and spin. For a hollow ball, sliding has stopped once the speed
  // has changed by 2/5 of it. Friction may be too weak to get that far.
  const double to_stop_sliding = 0.4 * sliding.norm();
  const double strongest = physics_.friction * push_up;
  const double part = to_stop_sliding > strongest ? strongest / to_stop_sliding : 1;
  const Eigen::Vector3d change = -0.4 * part * sliding;

  ball.velocity += change;
  ball.velocity.z() += push_up;
  // The same push, at the lowest point of a hollow ball (moment of inertia 2/3 m r^2).
  ball.spin += 1.5 / (kBallRadius * kBallRadius) * to_lowest_point.cross(change);
  return ball;
}

}  // namespace ball_physics
