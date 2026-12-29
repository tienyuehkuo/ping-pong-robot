#include "swing_planner/hit_point.hpp"

#include <cmath>
#include <stdexcept>

#include "ball_physics/time_of_change.hpp"

namespace swing_planner
{

namespace
{
constexpr double kStepS = 0.01;
constexpr int kLongestLook = 200;  // steps
}  // namespace

HitPointChooser::HitPointChooser(const ball_physics::PathPrediction & path, const HitLine & line)
: path_(path), line_(line)
{
  if (!(line.x < 0) || !std::isfinite(line.x) || !std::isfinite(line.lowest_z)) {
    throw std::invalid_argument("the hit line must be on our side, where x is negative");
  }
}

std::variant<HitPoint, NoHit> HitPointChooser::choose(
  ball_physics::Ball ball, int bounces_so_far) const
{
  const auto is_before_line = [this](const ball_physics::Ball & at) {
      return at.position.x() > line_.x;
    };
  if (!is_before_line(ball)) {
    return NoHit::kNeverThere;
  }
  int bounces = bounces_so_far;
  for (int step = 0; step < kLongestLook; ++step) {
    auto next = path_.travel(ball, kStepS);
    const bool crosses = !is_before_line(next.ball);
    double part = kStepS;
    if (crosses) {
      part = ball_physics::time_of_change(
        kStepS, [&](double time) {return is_before_line(path_.after(ball, time));});
      next = path_.travel(ball, part);
    }
    ball = next.ball;
    bounces += next.bounces_on_our_side;
    if (bounces > 1) {
      return NoHit::kBouncedTwice;
    }
    if (!crosses) {
      continue;
    }
    if (bounces == 0) {
      return NoHit::kNoBounce;
    }
    if (ball.position.z() < line_.lowest_z) {
      return NoHit::kTooLow;
    }
    return HitPoint{step * kStepS + part, ball};
  }
  return NoHit::kNeverThere;
}

}  // namespace swing_planner
