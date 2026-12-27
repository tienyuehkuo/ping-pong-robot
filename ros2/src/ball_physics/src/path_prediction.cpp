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
}  // namespace

PathPrediction::PathPrediction(const FlightModel & flight, const ContactModel & table)
: flight_(flight), table_(table)
{
}

Ball PathPrediction::after(Ball ball, double seconds) const
{
  if (!is_finite_and_not_negative(seconds)) {
    throw std::invalid_argument("can only predict a finite time ahead");
  }
  while (seconds > 0) {
    const double length = std::min(seconds, kLookEveryS);
    seconds -= length;
    const Ball next = flight_.after(ball, length);
    // The middle of the ball is one radius above the table when they touch.
    const bool reaches_table =
      ball.position.z() >= kBallRadius && next.position.z() < kBallRadius;
    const double fall = reaches_table ? time_to_table(ball, length) : 0;
    const Ball touching = reaches_table ? flight_.after(ball, fall) : next;
    if (!reaches_table || !is_over_table(touching.position)) {
      ball = next;
      continue;
    }
    ball = flight_.after(table_.after(touching, kUp), length - fall);
    // A ball that hardly bounces any more would sink into the table, so keep it on top.
    ball.position.z() = std::max(ball.position.z(), kBallRadius);
  }
  return ball;
}

/// When a ball that is below the table's surface after `seconds` touched it.
double PathPrediction::time_to_table(const Ball & ball, double seconds) const
{
  double above = 0, below = seconds;
  // Halve the possible time again and again. Thirty times leaves far less than a nanosecond.
  for (int i = 0; i < 30; ++i) {
    const double middle = (above + below) / 2;
    if (flight_.after(ball, middle).position.z() >= kBallRadius) {
      above = middle;
    } else {
      below = middle;
    }
  }
  return above;
}

}  // namespace ball_physics
