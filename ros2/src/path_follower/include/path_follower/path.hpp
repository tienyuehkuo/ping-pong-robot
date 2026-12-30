#pragma once

#include <vector>

#include <Eigen/Core>

namespace path_follower
{

/// How the racket moves: metres and radians per second, along the axes of the table.
struct Velocity
{
  Eigen::Vector3d linear;
  Eigen::Vector3d angular;
};

/// How fast the racket should be at every moment of its path.
class Path
{
public:
  struct Point
  {
    double time_s;
    Velocity velocity;
  };

  /// Throws std::invalid_argument if there are no points, or if their times do not rise.
  explicit Path(std::vector<Point> points);

  /// Between two points, the velocity changes evenly. Before the first point it is that of the first,
  /// and after the last one that of the last.
  Velocity velocity_at(double time_s) const;

private:
  std::vector<Point> points_;
};

}  // namespace path_follower
