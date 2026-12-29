#include "swing_planner/shot_planner.hpp"

#include <cmath>
#include <stdexcept>

#include "ball_physics/time_of_change.hpp"

namespace swing_planner
{

namespace
{
// Halving a second ten times leaves a millisecond.
constexpr int kHalvings = 10;
constexpr double kStepS = 0.01;

bool is_before_net(const ball_physics::Ball & ball)
{
  return ball.position.x() < 0;
}
}  // namespace

ShotPlanner::ShotPlanner(
  const ball_physics::FlightModel & flight, const ball_physics::Material & racket,
  const NetRule & net)
: flight_(flight), solver_(flight, racket), net_(net)
{
  if (!ball_physics::is_finite_and_not_negative(net.clearance) ||
    !ball_physics::is_finite_and_not_negative(net.longest_flight_s))
  {
    throw std::invalid_argument("clearance and longest flight must be finite and not negative");
  }
}

std::optional<Shot> ShotPlanner::plan(const ball_physics::Ball & arriving, Target target) const
{
  const auto shot_in = [&](double flight_time_s) -> std::optional<Shot> {
      target.flight_time_s = flight_time_s;
      const auto swing = solver_.solve(arriving, target);
      if (!swing || !is_over_net(*swing, flight_time_s)) {
        return std::nullopt;
      }
      return Shot{*swing, flight_time_s};
    };

  double too_short = target.flight_time_s;
  if (const auto shot = shot_in(too_short)) {
    return shot;
  }
  if (too_short >= net_.longest_flight_s) {
    return std::nullopt;
  }
  auto best = shot_in(net_.longest_flight_s);
  for (int i = 0; best && i < kHalvings; ++i) {
    const double middle = (too_short + best->flight_time_s) / 2;
    if (const auto shot = shot_in(middle)) {
      best = shot;
    } else {
      too_short = middle;
    }
  }
  return best;
}

bool ShotPlanner::is_over_net(const Swing & swing, double flight_time_s) const
{
  // Walk until the next step passes the net, then find the moment within that step.
  ball_physics::Ball ball = swing.ball_after;
  for (double time = 0; time < flight_time_s; time += kStepS) {
    const auto next = flight_.after(ball, kStepS);
    if (is_before_net(next)) {
      ball = next;
      continue;
    }
    const double part = ball_physics::time_of_change(
      kStepS, [&](double seconds) {return is_before_net(flight_.after(ball, seconds));});
    const double middle = flight_.after(ball, part).position.z();
    return middle - ball_physics::kBallRadius - kNetHeight >= net_.clearance;
  }
  return false;
}

}  // namespace swing_planner
