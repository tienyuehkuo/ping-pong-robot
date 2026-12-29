#pragma once

#include <optional>

#include <Eigen/Core>

#include "ball_physics/ball.hpp"
#include "ball_physics/contact_model.hpp"
#include "ball_physics/flight_model.hpp"

namespace swing_planner
{

/// What the ball should do after the hit. In the table frame.
struct Target
{
  double x, y;           // Where it lands on the table, in metres,
  double flight_time_s;  // and how long after the hit. Longer means higher.
  // In radians per second. Topspin turns the top of the ball the way it flies, and sidespin turns
  // it left as seen from above. Less than zero is the other way round.
  double topspin;
  double sidespin;
};

/// How the racket meets the ball.
struct Swing
{
  Eigen::Vector3d facing;    // Out of the side that hits the ball, with a length of 1.
  Eigen::Vector3d velocity;  // Of the place that hits the ball, in metres per second.
  ball_physics::Ball ball_after;
};

/// Finds the swing that sends the ball to a target. Knows no net and no limits of the arm.
///
/// First it searches for the velocity at which the ball must leave. The swing that gives the ball
/// this velocity then follows from formulas.
class SwingSolver
{
public:
  /// Throws std::invalid_argument if the racket's numbers cannot be right.
  SwingSolver(const ball_physics::FlightModel & flight, const ball_physics::Material & racket);

  /// `arriving` is the ball just before the hit. If friction is too weak for the spin that the
  /// target asks for, the ball gets as much of it as possible and still lands in the right place.
  /// Returns nothing if there is no such swing: the racket would have to pull the ball.
  /// Throws std::invalid_argument if the target makes no sense.
  std::optional<Swing> solve(const ball_physics::Ball & arriving, const Target & target) const;

private:
  Eigen::Vector3d spin_after(
    const ball_physics::Ball & arriving, const Eigen::Vector3d & velocity,
    const Target & target) const;
  Swing swing_for(
    const ball_physics::Ball & arriving, const Eigen::Vector3d & velocity,
    const Eigen::Vector3d & spin) const;

  ball_physics::FlightModel flight_;
  ball_physics::Material racket_;
  ball_physics::ContactModel contact_;
};

}  // namespace swing_planner
