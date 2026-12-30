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
};

/// Leads the racket to the newest hit, and home when there is none.
///
/// There is always one goal, and one smooth path to it from where the racket is. All times are
/// seconds on the same clock, and must not go back.
class RacketPathPlanner
{
public:
  /// Throws std::invalid_argument if a number is not finite, or the facing has no length.
  RacketPathPlanner(const Eigen::Vector3d & home, const Eigen::Vector3d & home_facing);

  /// Changes the goal from this moment on. Without a hit, the goal is home. Returns whether the
  /// path has changed. It stays the same
  /// - shortly before a hit, when it is too late to change or to begin one,
  /// - for a hit so soon after the last one that it must be the same ball,
  /// - on the way home, as long as there is no new hit.
  bool follow(const std::optional<Hit> & hit, double now_s);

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

  Way way(const RacketState & start, double start_s, const RacketState & goal, double end_s) const;
  void go_home(const RacketState & start, double start_s);

  Eigen::Vector3d home_facing_;
  RacketState home_;
  std::optional<Way> to_hit_;   // Only until the hit.
  std::optional<Way> to_home_;  // From the hit on, or from now on if there is none.
  std::optional<double> last_hit_s_;
};

}  // namespace racket_path
