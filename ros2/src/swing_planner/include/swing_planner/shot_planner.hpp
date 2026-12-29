#pragma once

#include <optional>

#include "ball_physics/ball.hpp"
#include "ball_physics/contact_model.hpp"
#include "ball_physics/flight_model.hpp"
#include "swing_planner/swing_solver.hpp"

namespace swing_planner
{

constexpr double kNetHeight = 0.1525;  // metres above the table, at x = 0

/// How the ball should pass the net.
struct NetRule
{
  double clearance;         // At least this much air between the net and the ball, in metres.
  double longest_flight_s;  // Do not make the flight longer than this to get over the net.
};

struct Shot
{
  Swing swing;
  double flight_time_s;  // At least the target's.
};

/// Finds a swing that sends the ball over the net to a target. Place, time and spin leave only one
/// path to the target. If that is too low over the net, the flight gets longer, and so higher.
class ShotPlanner
{
public:
  /// Throws std::invalid_argument if the numbers of the racket or the rule cannot be right.
  ShotPlanner(
    const ball_physics::FlightModel & flight, const ball_physics::Material & racket,
    const NetRule & net);

  /// `arriving` is the ball just before the hit, on our side. Takes the target's flight time, or
  /// else the shortest longer one that gets the ball over the net. Returns nothing if there is
  /// none. Throws std::invalid_argument if the target is not on the other side or makes no sense.
  std::optional<Shot> plan(const ball_physics::Ball & arriving, Target target) const;

private:
  bool is_over_net(const Swing & swing, double flight_time_s) const;

  ball_physics::FlightModel flight_;
  SwingSolver solver_;
  NetRule net_;
};

}  // namespace swing_planner
