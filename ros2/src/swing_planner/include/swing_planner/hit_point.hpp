#pragma once

#include <variant>

#include "ball_physics/ball.hpp"
#include "ball_physics/path_prediction.hpp"

namespace swing_planner
{

/// Where the racket meets the ball: a line across the table, or behind it. In the table frame, in
/// metres.
struct HitLine
{
  double x;             // Negative, as it is on our side.
  double lowest_z;      // The middle of the ball must be at least this high.
};

/// When the ball gets to the line, and what it does there.
struct HitPoint
{
  double seconds_ahead;
  ball_physics::Ball ball;
};

/// Why the ball cannot be hit at the line.
enum class NoHit
{
  kNeverThere,    // It does not get to the line, or is already past it.
  kNoBounce,      // It gets there without a bounce on our side.
  kBouncedTwice,  // It bounces on our side a second time before it gets there.
  kTooLow,
};

/// Chooses where and when to hit the ball. For now that is where it crosses one fixed line.
class HitPointChooser
{
public:
  /// Throws std::invalid_argument if the line is not on our side or its numbers are not finite.
  HitPointChooser(const ball_physics::PathPrediction & path, const HitLine & line);

  /// `bounces_so_far` counts the bounces on our side that the ball already had. The path ahead
  /// does not show them.
  std::variant<HitPoint, NoHit> choose(ball_physics::Ball ball, int bounces_so_far) const;

private:
  ball_physics::PathPrediction path_;
  HitLine line_;
};

}  // namespace swing_planner
