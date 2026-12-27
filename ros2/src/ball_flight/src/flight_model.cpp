#include "ball_flight/flight_model.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <Eigen/Geometry>

namespace ball_flight
{

namespace
{
const Eigen::Vector3d kGravity(0, 0, -9.81);
// Short enough that shorter steps change a flight by far less than a millimetre.
constexpr double kLongestStepS = 0.01;

bool is_positive(double number)
{
  // Written so that a NaN fails.
  return number >= 0 && std::isfinite(number);
}
}  // namespace

FlightModel::FlightModel(const BallPhysics & physics)
: physics_(physics)
{
  if (!is_positive(physics.drag) || !is_positive(physics.curve)) {
    throw std::invalid_argument("drag and curve must be finite and not negative");
  }
}

Ball FlightModel::after(Ball ball, double seconds) const
{
  if (!is_positive(seconds)) {
    throw std::invalid_argument("can only predict a finite time ahead");
  }
  while (seconds > 0) {
    const double length = std::min(seconds, kLongestStepS);
    ball = step(ball, length);
    seconds -= length;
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

/// Moves the ball by one short time.
///
/// The acceleration changes along the way, because it depends on the velocity. So look at it
/// four times, at the start, twice in the middle and at the end, and use a weighted average.
/// This is the classic Runge-Kutta method.
Ball FlightModel::step(const Ball & ball, double seconds) const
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

}  // namespace ball_flight
