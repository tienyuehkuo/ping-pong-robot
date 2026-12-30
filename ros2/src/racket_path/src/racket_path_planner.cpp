#include "racket_path/racket_path_planner.hpp"

#include <limits>
#include <stdexcept>

namespace racket_path
{

namespace
{
// Later than this before a hit, even a small correction would need a large acceleration.
constexpr double kTooLateS = 0.1;
// The ball has to fly to the opponent and back before it can be hit again.
constexpr double kSameBallS = 0.3;
constexpr double kWayHomeS = 0.5;
const Eigen::Vector3d kZero = Eigen::Vector3d::Zero();
}  // namespace

RacketPathPlanner::RacketPathPlanner(
  const Eigen::Vector3d & home, const Eigen::Vector3d & home_facing)
: home_facing_(home_facing), home_{{home, kZero, kZero}, {kZero, kZero, kZero}}
{
  if (!home.allFinite() || !home_facing.allFinite() || home_facing.isZero()) {
    throw std::invalid_argument("home needs a finite place and a facing");
  }
}

bool RacketPathPlanner::follow(const std::optional<Hit> & hit, double now_s)
{
  if (to_hit_ && to_hit_->end_s <= now_s) {
    last_hit_s_ = to_hit_->end_s;
    to_hit_.reset();
  }
  if (to_hit_ && to_hit_->end_s - now_s < kTooLateS) {
    return false;
  }
  if (!hit) {
    if (!to_hit_) {
      return false;
    }
    const RacketState now = at(now_s);
    to_hit_.reset();
    go_home(now, now_s);
    return true;
  }
  const bool same_ball = last_hit_s_ && hit->time_s - *last_hit_s_ < kSameBallS;
  if (hit->time_s - now_s < kTooLateS || same_ball) {
    return false;
  }
  // At the hit, the racket neither turns nor changes its speed.
  const RacketState goal{
    {hit->place, hit->velocity, kZero},
    {smallest_turn(home_facing_, hit->facing), kZero, kZero}};
  to_hit_ = way(at(now_s), now_s, goal, hit->time_s);
  go_home(goal, hit->time_s);
  return true;
}

RacketState RacketPathPlanner::at(double time_s) const
{
  if (to_hit_ && time_s < to_hit_->end_s) {
    return to_hit_->at(time_s);
  }
  return to_home_ ? to_home_->at(time_s) : home_;
}

double RacketPathPlanner::home_from_s() const
{
  return to_home_ ? to_home_->end_s : -std::numeric_limits<double>::infinity();
}

RacketPathPlanner::Way RacketPathPlanner::way(
  const RacketState & start, double start_s, const RacketState & goal, double end_s) const
{
  return {start_s, end_s, RacketPath(start, goal, end_s - start_s)};
}

void RacketPathPlanner::go_home(const RacketState & start, double start_s)
{
  to_home_ = way(start, start_s, home_, start_s + kWayHomeS);
}

}  // namespace racket_path
