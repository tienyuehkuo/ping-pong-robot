#include "flight_estimator/misses.hpp"

#include <utility>

namespace flight_estimator
{

namespace
{
constexpr double kTypicalSpin = 100;  // radians per second
// Each nudge moves the ball by about a hundredth of a pixel. That is little enough for straight
// responses, and still far more than the rounding errors of the computer.
constexpr double kNudgePosition = 1e-4;  // metres
constexpr double kNudgeVelocity = 1e-4;  // metres per second
constexpr double kNudgeSpin = 1e-2;      // radians per second
}  // namespace

ball_physics::Ball to_ball(const Unknowns & unknowns)
{
  return {unknowns.segment<3>(0), unknowns.segment<3>(3), unknowns.segment<3>(6)};
}

Unknowns to_unknowns(const ball_physics::Ball & ball)
{
  Unknowns unknowns;
  unknowns << ball.position, ball.velocity, ball.spin;
  return unknowns;
}

Misses::Misses(
  const ball_physics::PathPrediction & path, std::vector<Line> lines, double camera_error)
: path_(path), lines_(std::move(lines)), camera_error_(camera_error)
{
}

Eigen::VectorXd Misses::of(const Unknowns & unknowns) const
{
  Eigen::VectorXd misses(3 * lines_.size() + 3);
  ball_physics::Ball ball = to_ball(unknowns);
  Eigen::Index row = 0;
  double now = lines_.empty() ? 0 : lines_.front().time_s;
  // One walk along the path, stopping at the time of each line.
  for (const Line & line : lines_) {
    ball = path_.after(ball, line.time_s - now);
    now = line.time_s;
    const Eigen::Vector3d predicted = (ball.position - line.origin).normalized();
    misses.segment<3>(row) = (predicted - line.direction) / camera_error_;
    row += 3;
  }
  misses.segment<3>(row) = unknowns.segment<3>(6) / kTypicalSpin;
  return misses;
}

Eigen::MatrixXd Misses::responses(const Unknowns & unknowns, double nudge_scale) const
{
  Unknowns nudges;
  nudges << Eigen::Vector3d::Constant(kNudgePosition), Eigen::Vector3d::Constant(kNudgeVelocity),
    Eigen::Vector3d::Constant(kNudgeSpin);
  nudges *= nudge_scale;

  const Eigen::VectorXd misses = of(unknowns);
  Eigen::MatrixXd responses(misses.size(), unknowns.size());
  for (Eigen::Index i = 0; i < unknowns.size(); ++i) {
    Unknowns nudged = unknowns;
    nudged[i] += nudges[i];
    responses.col(i) = (of(nudged) - misses) / nudges[i];
  }
  return responses;
}

}  // namespace flight_estimator
