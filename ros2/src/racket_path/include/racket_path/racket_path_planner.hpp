#pragma once

#include <optional>

#include <Eigen/Core>

#include "racket_path/racket_path.hpp"

namespace racket_path
{

/// How the racket should meet the ball. In the table frame.
struct Hit
{
  double time_s;
  Eigen::Vector3d place;     // Of the middle of the side that hits the ball.
  Eigen::Vector3d facing;    // Out of that side, with a length of 1.
  Eigen::Vector3d velocity;

  bool operator==(const Hit &) const = default;
};

/// Finds, again and again, the smoothest way from where the racket is to its goal: the newest hit, or
/// home when there is none.
///
/// It never plans a move shorter than 0.1 s, because even a small one would need a large acceleration.
/// So the last path before a hit is simply carried out, and a racket at home is led gently back there.
/// All times are seconds on the same clock, and must not go back.
class RacketPathPlanner
{
public:
  /// Throws std::invalid_argument if a number is not finite, or the facing has no length.
  RacketPathPlanner(const Eigen::Vector3d & home, const Eigen::Vector3d & home_facing);

  /// Plans the path from this start on. The hit is the newest that is known, whether it is new or not.
  /// A measured racket starts the path at the time of the measurement, even though that is already
  /// past. Its acceleration does not count, because no measurement tells it: the last path does.
  ///
  /// Returns whether there is a new path. There is none
  /// - shortly before a hit,
  /// - if the racket was not measured and the goal is the same. It is then taken to be on its path, and
  ///   the smoothest way from there is the rest of that path.
  ///
  /// The goal does not change for a hit that is too close, or that comes so soon after the last one
  /// that it must be the same ball.
  bool replan(
    const std::optional<Hit> & newest, double start_s,
    const std::optional<RacketState> & racket = std::nullopt);

  /// The racket at this time, if the goal does not change again. The past is forgotten: ask only
  /// for times after the last change.
  RacketState at(double time_s) const;

  /// The racket is home from this time on, if the goal does not change again. Minus infinity if it
  /// has never left.
  double home_from_s() const;

private:
  struct Way
  {
    double start_s, end_s;
    RacketPath path;

    RacketState at(double time_s) const {return path.at(time_s - start_s);}
  };

  /// Returns whether the goal has changed.
  bool choose_goal(const std::optional<Hit> & newest, double now_s);
  RacketState state_at(const Hit & hit) const;
  static Way way(
    const RacketState & start, double start_s, const RacketState & goal, double end_s);

  Eigen::Vector3d home_facing_;
  RacketState home_;
  std::optional<Hit> goal_;  // Without one, the goal is home.
  double home_by_s_;
  std::optional<double> last_hit_s_;
  std::optional<Way> to_hit_;   // Only until the hit.
  std::optional<Way> to_home_;  // From the hit on, or from now on if there is none.
};

}  // namespace racket_path
