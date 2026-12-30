#include "hit_planner/shot_planner.hpp"

#include <algorithm>
#include <stdexcept>

#include "ball_physics/time_of_change.hpp"

namespace hit_planner
{

namespace
{
// How much longer each try is. Halving this six times leaves less than a millisecond.
constexpr double kLongerS = 0.05;
constexpr int kHalvings = 6;
constexpr double kStepS = 0.01;  // along the path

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

void ShotPlanner::check(const Target & target) const
{
  hit_planner::check(target);
  if (target.flight_time_s > net_.longest_flight_s) {
    throw std::invalid_argument("the flight to the target takes longer than the longest allowed");
  }
}

std::optional<Shot> ShotPlanner::plan(const ball_physics::Ball & arriving, Target target) const
{
  check(target);
  const auto shot_in = [&](double flight_time_s) -> std::optional<Shot> {
      target.flight_time_s = flight_time_s;
      const auto hit = solver_.solve(arriving, target);
      if (!hit || !is_over_net(*hit, flight_time_s)) {
        return std::nullopt;
      }
      return Shot{*hit, flight_time_s};
    };

  double too_short = target.flight_time_s;
  if (const auto shot = shot_in(too_short)) {
    return shot;
  }
  // Walk up from the short flights. The solver can fail on long ones with much spin, so a failure
  // at the longest time would say nothing about the shorter ones.
  std::optional<Shot> best;
  while (!best && too_short < net_.longest_flight_s) {
    const double longer = std::min(too_short + kLongerS, net_.longest_flight_s);
    best = shot_in(longer);
    if (!best) {
      too_short = longer;
    }
  }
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

bool ShotPlanner::is_over_net(const Hit & hit, double flight_time_s) const
{
  // Walk until the next step passes the net, then find the moment within that step.
  ball_physics::Ball ball = hit.ball_after;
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

}  // namespace hit_planner
