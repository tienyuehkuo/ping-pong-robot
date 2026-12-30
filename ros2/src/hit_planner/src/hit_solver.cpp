#include "hit_planner/hit_solver.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <Eigen/Geometry>

#include "ball_physics/path_prediction.hpp"

namespace hit_planner
{

namespace
{
using ball_physics::Ball;
using ball_physics::kBallRadius;
using ball_physics::kPartToStopSliding;
using ball_physics::kSpinPerPush;
using Eigen::Vector3d;

// Each round usually makes the miss about five times smaller.
constexpr int kRounds = 10;
constexpr double kLargestMiss = 0.001;  // metres

/// The part of a vector that is at right angles to a direction of length 1.
Vector3d sideways(const Vector3d & vector, const Vector3d & direction)
{
  return vector - vector.dot(direction) * direction;
}
}  // namespace

void check(const Target & target)
{
  if (!std::isfinite(target.x) || !std::isfinite(target.y) || !target.spin.allFinite()) {
    throw std::invalid_argument("a target must be finite");
  }
  if (!(target.x > 0)) {
    throw std::invalid_argument("the target must be on the other side, where x is positive");
  }
  if (target.x > ball_physics::kHalfTableLength ||
    std::abs(target.y) > ball_physics::kHalfTableWidth)
  {
    throw std::invalid_argument("the target must be on the table");
  }
  if (!(target.flight_time_s > 0) || !std::isfinite(target.flight_time_s)) {
    throw std::invalid_argument("the ball needs time to fly to the target");
  }
}

HitSolver::HitSolver(
  const ball_physics::FlightModel & flight, const ball_physics::Material & racket)
: flight_(flight), racket_(racket), contact_(racket)
{
}

std::optional<Hit> HitSolver::solve(const Ball & arriving, const Target & target) const
{
  check(target);
  const double time = target.flight_time_s;
  const Vector3d goal(target.x, target.y, kBallRadius);
  // The spin does not change in the air, so the ball leaves with the spin it lands with.
  const auto miss_with = [&](const Vector3d & velocity) -> Vector3d {
      const Vector3d spin = nearest_spin(arriving, velocity, target.spin);
      return flight_.after({arriving.position, velocity, spin}, time).position - goal;
    };

  // Begin with a straight line. A ball that ends 10 cm short after half a second should leave
  // 0.2 m/s faster. Gravity and air make that a little wrong, so do it again and again.
  Vector3d velocity = (goal - arriving.position) / time;
  for (int round = 0; round < kRounds; ++round) {
    velocity -= miss_with(velocity) / time;
  }

  // The racket can only push. Written so that numbers that are not finite do not pass.
  const Vector3d ahead(velocity.x(), velocity.y(), 0);
  const bool pushes_forward = (velocity - arriving.velocity).dot(ahead) > 0;
  if (!pushes_forward || !(miss_with(velocity).norm() <= kLargestMiss)) {
    return std::nullopt;
  }
  return hit_for(arriving, velocity, nearest_spin(arriving, velocity, target.spin));
}

/// Of all spins that the racket can give a ball that leaves with this velocity, the one nearest to
/// the wanted spin.
Vector3d HitSolver::nearest_spin(
  const Ball & arriving, const Vector3d & velocity, const Vector3d & wanted) const
{
  const Vector3d change = velocity - arriving.velocity;

  // The spin around the direction of the push cannot change.
  const Vector3d spin_change = sideways(wanted - arriving.spin, change.normalized());

  // Friction can push sideways at most `friction` times as hard as the racket pushes straight.
  const double friction = racket_.friction;
  const double strongest_rub = friction / std::hypot(1, friction) * change.norm();
  const double needed_rub = spin_change.norm() / (kSpinPerPush * kBallRadius);
  const double part = needed_rub > strongest_rub ? strongest_rub / needed_rub : 1;
  return arriving.spin + part * spin_change;
}

/// The only hit after which the ball no longer slides on the racket and leaves like this.
Hit HitSolver::hit_for(
  const Ball & arriving, const Vector3d & velocity, const Vector3d & spin) const
{
  const Vector3d change = velocity - arriving.velocity;
  const Vector3d push = change.normalized();

  // Without a change of spin, the racket faces along the push. Tilting it makes a part of the push
  // a rub, which turns the ball.
  const Vector3d tilt =
    push.cross(arriving.spin - spin) / (kSpinPerPush * kBallRadius * change.norm());
  const Vector3d facing = tilt + std::sqrt(1 - tilt.squaredNorm()) * push;

  // Straight out of the racket: fast enough for the push, with the help of the bounce.
  const double straight =
    arriving.velocity.dot(facing) + change.dot(facing) / (1 + racket_.bounciness);
  // Along the racket: slide past the ball's touching point just as fast as the rub needs.
  const Vector3d touching_point =
    arriving.velocity + arriving.spin.cross(-kBallRadius * facing);
  const Vector3d along =
    sideways(touching_point, facing) + sideways(change, facing) / kPartToStopSliding;

  const Vector3d racket_velocity = straight * facing + along;
  return {facing, racket_velocity, contact_.after(arriving, facing, racket_velocity)};
}

}  // namespace hit_planner
