#pragma once

#include <optional>

#include <Eigen/Core>

#include "ball_physics/ball.hpp"
#include "ball_physics/contact_model.hpp"
#include "ball_physics/flight_model.hpp"

namespace swing_planner
{

/// How the ball should arrive on the other side. In the table frame.
struct Target
{
  double x, y;           // Where it lands on the table, in metres,
  double flight_time_s;  // and how long after the hit. Longer means higher.
  // In radians per second. For a ball that flies straight ahead, y is topspin and z is sidespin
  // that curves it left. A racket cannot give every spin, so this is a wish.
  Eigen::Vector3d spin;
};

/// Throws std::invalid_argument if the target is not on the other side or makes no sense.
void check(const Target & target);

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

  /// `arriving` is the ball just before the hit. The ball lands in the right place at the right
  /// time, with the spin nearest to the target's that the racket can give.
  /// Returns nothing if the racket would have to pull the ball, or if the search does not get close
  /// enough to the target. That happens for long flights with much spin.
  /// Throws std::invalid_argument if the target is not on the other side or makes no sense.
  std::optional<Swing> solve(const ball_physics::Ball & arriving, const Target & target) const;

private:
  Eigen::Vector3d nearest_spin(
    const ball_physics::Ball & arriving, const Eigen::Vector3d & velocity,
    const Eigen::Vector3d & wanted) const;
  Swing swing_for(
    const ball_physics::Ball & arriving, const Eigen::Vector3d & velocity,
    const Eigen::Vector3d & spin) const;

  ball_physics::FlightModel flight_;
  ball_physics::Material racket_;
  ball_physics::ContactModel contact_;
};

}  // namespace swing_planner
