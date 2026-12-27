#include "ball_physics/contact_model.hpp"

#include <stdexcept>

#include <Eigen/Geometry>

namespace ball_physics
{

ContactModel::ContactModel(const Material & material)
: material_(material)
{
  if (!is_finite_and_not_negative(material.bounciness) ||
    !is_finite_and_not_negative(material.friction))
  {
    throw std::invalid_argument("bounciness and friction must be finite and not negative");
  }
  if (material.bounciness > 1) {
    throw std::invalid_argument("a ball cannot leave a surface faster than it came");
  }
}

/// The surface pushes the ball away, and friction acts against the sliding of the point that
/// touches. The contact takes no time.
Ball ContactModel::after(
  Ball ball, const Eigen::Vector3d & facing, const Eigen::Vector3d & surface_velocity) const
{
  const double length = facing.norm();
  if (!(length > 0) || !std::isfinite(length)) {
    throw std::invalid_argument("a surface must face some way");
  }
  const Eigen::Vector3d away = facing / length;
  const Eigen::Vector3d to_touching_point = -kBallRadius * away;

  // Only movement compared with the surface matters.
  const Eigen::Vector3d velocity = ball.velocity - surface_velocity;
  const double approach = -velocity.dot(away);
  if (approach <= 0) {
    return ball;
  }
  const double push_away = (1 + material_.bounciness) * approach;
  Eigen::Vector3d sliding = velocity + ball.spin.cross(to_touching_point);
  sliding -= sliding.dot(away) * away;

  // Friction changes both speed and spin. For a hollow ball, sliding has stopped once the speed
  // has changed by 2/5 of it. Friction may be too weak to get that far.
  const double to_stop_sliding = 0.4 * sliding.norm();
  const double strongest = material_.friction * push_away;
  const double part = to_stop_sliding > strongest ? strongest / to_stop_sliding : 1;
  const Eigen::Vector3d change = -0.4 * part * sliding;

  ball.velocity += push_away * away + change;
  // The same push, at the touching point of a hollow ball (moment of inertia 2/3 m r^2).
  ball.spin += 1.5 / (kBallRadius * kBallRadius) * to_touching_point.cross(change);
  return ball;
}

}  // namespace ball_physics
