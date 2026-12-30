#include "racket_path/racket_path.hpp"

#include <cmath>

namespace racket_path
{

RacketPath::RacketPath(const RacketState & start, const RacketState & goal, double seconds)
: place_(start.place, goal.place, seconds), turn_(start.turn, goal.turn, seconds)
{
}

RacketState RacketPath::at(double seconds) const
{
  return {place_.at(seconds), turn_.at(seconds)};
}

Eigen::Vector3d smallest_turn(
  const Eigen::Vector3d & home_facing, const Eigen::Vector3d & facing)
{
  const Eigen::AngleAxisd turn(Eigen::Quaterniond::FromTwoVectors(home_facing, facing));
  return turn.angle() * turn.axis();
}

Eigen::Quaterniond rotation(const Eigen::Vector3d & turn)
{
  const double angle = turn.norm();
  if (angle == 0) {
    return Eigen::Quaterniond::Identity();
  }
  return Eigen::Quaterniond(Eigen::AngleAxisd(angle, turn / angle));
}

Eigen::Vector3d angular_velocity(const Motion & turn)
{
  const double angle = turn.value.norm();
  // For tiny angles, these are the limits of the two fractions, which would divide by zero.
  const bool tiny = angle < 1e-4;
  const double first = tiny ? 1. / 2 : (1 - std::cos(angle)) / (angle * angle);
  const double second = tiny ? 1. / 6 : (angle - std::sin(angle)) / (angle * angle * angle);
  const Eigen::Vector3d once = turn.value.cross(turn.velocity);
  return turn.velocity + first * once + second * turn.value.cross(once);
}

Motion turn_from(const Eigen::Quaterniond & rotation, const Eigen::Vector3d & angular_velocity)
{
  const Eigen::AngleAxisd angle_axis(rotation);
  Motion turn{angle_axis.angle() * angle_axis.axis(), {0, 0, 0}, {0, 0, 0}};
  // The angular velocity depends linearly on the turn's velocity. Its effect for each of the three
  // directions gives a matrix, and solving with that goes back.
  Eigen::Matrix3d effect;
  for (int i = 0; i < 3; ++i) {
    turn.velocity = Eigen::Vector3d::Unit(i);
    effect.col(i) = racket_path::angular_velocity(turn);
  }
  turn.velocity = effect.inverse() * angular_velocity;
  return turn;
}

}  // namespace racket_path
