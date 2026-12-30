#include "racket_path/racket_path_planner.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>

namespace racket_path
{

namespace
{
constexpr double kShortestMoveS = 0.1;
// The ball has to fly to the opponent and back before it can be hit again.
constexpr double kSameBallS = 0.3;
constexpr double kWayHomeS = 0.5;
const Eigen::Vector3d kZero = Eigen::Vector3d::Zero();
}  // namespace

RacketPathPlanner::RacketPathPlanner(
  const Eigen::Vector3d & home, const Eigen::Vector3d & home_facing)
: home_facing_(home_facing), home_{{home, kZero, kZero}, {kZero, kZero, kZero}},
  home_by_s_(-std::numeric_limits<double>::infinity())
{
  if (!home.allFinite() || !home_facing.allFinite() || home_facing.isZero()) {
    throw std::invalid_argument("home needs a finite place and a facing");
  }
}

bool RacketPathPlanner::replan(
  const std::optional<Hit> & newest, double start_s, const std::optional<RacketState> & racket)
{
  if (goal_ && goal_->time_s <= start_s) {
    last_hit_s_ = goal_->time_s;
    home_by_s_ = goal_->time_s + kWayHomeS;
    goal_.reset();
  }
  if (goal_ && goal_->time_s - start_s < kShortestMoveS) {
    return false;
  }
  const bool goal_changed = choose_goal(newest, start_s);
  if (!racket && !goal_changed) {
    return false;
  }
  RacketState start = at(start_s);
  if (racket) {
    start.place.value = racket->place.value;
    start.place.velocity = racket->place.velocity;
    start.turn.value = racket->turn.value;
    start.turn.velocity = racket->turn.velocity;
  }
  if (goal_) {
    const RacketState hit = state_at(*goal_);
    to_hit_ = way(start, start_s, hit, goal_->time_s);
    to_home_ = way(hit, goal_->time_s, home_, goal_->time_s + kWayHomeS);
  } else {
    to_hit_.reset();
    to_home_ = way(start, start_s, home_, std::max(home_by_s_, start_s + kShortestMoveS));
  }
  return true;
}

bool RacketPathPlanner::choose_goal(const std::optional<Hit> & newest, double now_s)
{
  if (!newest) {
    if (!goal_) {
      return false;
    }
    goal_.reset();
    home_by_s_ = now_s + kWayHomeS;
    return true;
  }
  const bool same_ball = last_hit_s_ && newest->time_s - *last_hit_s_ < kSameBallS;
  if (newest->time_s - now_s < kShortestMoveS || same_ball || newest == goal_) {
    return false;
  }
  goal_ = newest;
  return true;
}

RacketState RacketPathPlanner::state_at(const Hit & hit) const
{
  // At the hit, the racket neither turns nor changes its speed.
  return {
    {hit.place, hit.velocity, kZero},
    {smallest_turn(home_facing_, hit.facing), kZero, kZero}};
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
  const RacketState & start, double start_s, const RacketState & goal, double end_s)
{
  return {start_s, end_s, RacketPath(start, goal, end_s - start_s)};
}

}  // namespace racket_path
