#include "hit_planner/hit_point.hpp"

#include <cmath>
#include <stdexcept>

#include "ball_physics/time_of_change.hpp"

namespace hit_planner
{

namespace
{
constexpr double kStepS = 0.01;
constexpr int kLongestLook = 200;  // steps

bool is_rising(const ball_physics::Ball & ball)
{
  return ball.velocity.z() > 0;
}
}  // namespace

HitPointChooser::HitPointChooser(const ball_physics::PathPrediction & path, double lowest_z)
: path_(path), lowest_z_(lowest_z)
{
  if (!std::isfinite(lowest_z)) {
    throw std::invalid_argument("the lowest height for a hit must be finite");
  }
}

std::variant<HitPoint, NoHit> HitPointChooser::choose(
  ball_physics::Ball ball, int bounces_so_far) const
{
  int bounces = bounces_so_far;
  if (bounces == 1 && !is_rising(ball)) {
    return NoHit::kNeverThere;
  }
  for (int step = 0; step < kLongestLook; ++step) {
    if (bounces > 1) {
      return NoHit::kBouncedTwice;
    }
    const auto next = path_.travel(ball, kStepS);
    if (bounces == 1 && !is_rising(next.ball)) {
      const double part = ball_physics::time_of_change(
        kStepS, [&](double time) {return is_rising(path_.after(ball, time));});
      const auto top = path_.after(ball, part);
      if (top.velocity.x() >= 0) {
        return NoHit::kNeverThere;
      }
      if (top.position.z() < lowest_z_) {
        return NoHit::kTooLow;
      }
      return HitPoint{step * kStepS + part, top};
    }
    ball = next.ball;
    bounces += next.bounces_on_our_side;
  }
  return NoHit::kNoBounce;
}

}  // namespace hit_planner
