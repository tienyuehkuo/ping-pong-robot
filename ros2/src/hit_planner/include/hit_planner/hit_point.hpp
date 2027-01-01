#pragma once

#include <variant>

#include "ball_physics/ball.hpp"
#include "ball_physics/path_prediction.hpp"

namespace hit_planner
{

/// When the ball is at the top of its bounce, and what it does there.
struct HitPoint
{
  double seconds_ahead;
  ball_physics::Ball ball;
};

/// Why the ball cannot be hit at the top of its bounce.
enum class NoHit
{
  kNeverThere,    // It flies away from us, or is already past the top.
  kNoBounce,      // It does not bounce on our side.
  kBouncedTwice,
  kTooLow,
};

/// Chooses where and when to hit the ball: where it stops rising after its bounce on our side.
class HitPointChooser
{
public:
  /// The middle of the ball must be at least `lowest_z` metres above the table. Throws
  /// std::invalid_argument if that is not finite.
  HitPointChooser(const ball_physics::PathPrediction & path, double lowest_z);

  /// `bounces_so_far` counts the bounces on our side that the ball already had. The path ahead
  /// does not show them.
  std::variant<HitPoint, NoHit> choose(ball_physics::Ball ball, int bounces_so_far) const;

private:
  ball_physics::PathPrediction path_;
  double lowest_z_;
};

}  // namespace hit_planner
