#include "ball_physics/path_prediction.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace ball_physics
{

namespace
{
constexpr double kHalfTableLength = 1.37;
constexpr double kHalfTableWidth = 0.7625;
const Eigen::Vector3d kUp = Eigen::Vector3d::UnitZ();
// Look this often whether the ball has reached the table.
constexpr double kLookEveryS = 0.01;

bool is_over_table(const Eigen::Vector3d & position)
{
  return std::abs(position.x()) <= kHalfTableLength && std::abs(position.y()) <= kHalfTableWidth;
}

/// The last moment at which `is_before` holds, if it holds now and no longer after `seconds`.
template<typename Condition>
double time_of_change(double seconds, const Condition & is_before)
{
  double before = 0, after = seconds;
  // Halve the possible time again and again. Thirty times leaves far less than a nanosecond.
  for (int i = 0; i < 30; ++i) {
    const double middle = (before + after) / 2;
    (is_before(middle) ? before : after) = middle;
  }
  return before;
}
}  // namespace

PathPrediction::PathPrediction(const FlightModel & flight, const ContactModel & table)
: flight_(flight), table_(table)
{
}

Ball PathPrediction::after(const Ball & ball, double seconds) const
{
  return travel(ball, seconds).ball;
}

Travel PathPrediction::travel(Ball ball, double seconds) const
{
  if (!is_finite_and_not_negative(seconds)) {
    throw std::invalid_argument("can only predict a finite time ahead");
  }
  int bounces_on_our_side = 0;
  while (seconds > 0) {
    const double length = std::min(seconds, kLookEveryS);
    seconds -= length;
    const Ball next = flight_.after(ball, length);
    // Strong spin can lift a ball that has just dipped below the table's surface, so look at the
    // lowest point on the way.
    const bool turns_up = ball.velocity.z() < 0 && next.velocity.z() > 0;
    const double lowest = turns_up ? time_to_lowest(ball, length) : length;
    const double lowest_z = turns_up ? flight_.after(ball, lowest).position.z() : next.position.z();
    // The middle of the ball is one radius above the table when they touch.
    const bool reaches_table = ball.position.z() >= kBallRadius && lowest_z < kBallRadius;
    const double fall = reaches_table ? time_to_table(ball, lowest) : 0;
    const Ball touching = reaches_table ? flight_.after(ball, fall) : next;
    if (!reaches_table || !is_over_table(touching.position)) {
      ball = next;
      continue;
    }
    bounces_on_our_side += touching.position.x() < 0;
    ball = flight_.after(table_.after(touching, kUp), length - fall);
    // A ball that hardly bounces any more would sink into the table, so keep it on top.
    ball.position.z() = std::max(ball.position.z(), kBallRadius);
  }
  return {ball, bounces_on_our_side};
}

/// When a ball that falls now and rises after `seconds` stops falling.
double PathPrediction::time_to_lowest(const Ball & ball, double seconds) const
{
  return time_of_change(
    seconds, [&](double time) {return flight_.after(ball, time).velocity.z() < 0;});
}

/// When a ball that is below the table's surface after `seconds` touched it.
double PathPrediction::time_to_table(const Ball & ball, double seconds) const
{
  return time_of_change(
    seconds, [&](double time) {return flight_.after(ball, time).position.z() >= kBallRadius;});
}

}  // namespace ball_physics
