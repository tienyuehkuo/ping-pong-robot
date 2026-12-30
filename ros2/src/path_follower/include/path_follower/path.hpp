#pragma once

#include <deque>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace path_follower
{

/// Where the racket is and which way it is turned.
struct Pose
{
  Eigen::Vector3d place = Eigen::Vector3d::Zero();
  Eigen::Quaterniond turn = Eigen::Quaterniond::Identity();
};

/// How the racket moves: metres and radians per second, along the axes of the table.
struct Velocity
{
  Eigen::Vector3d linear = Eigen::Vector3d::Zero();
  Eigen::Vector3d angular = Eigen::Vector3d::Zero();
};

struct PathPoint
{
  double time_s;
  Pose pose;
  Velocity velocity;
};

/// Where the racket should be at every moment, filled in smoothly between points.
///
/// Before the first point and after the last one, the racket stands still there.
class Path
{
public:
  /// The points need rising times. Throws std::invalid_argument if they are not, or if there are none.
  explicit Path(std::vector<PathPoint> points);

  double start_s() const {return points_.front().time_s;}
  PathPoint at(double time_s) const;

private:
  std::vector<PathPoint> points_;
};

/// The path that holds now, and newer ones that start a little later.
class Paths
{
public:
  /// From its start on, the new path replaces all others.
  void add(Path path);
  /// Forgets the paths that no longer hold at this time.
  void forget_before(double time_s);

  bool empty() const {return paths_.empty();}
  /// Needs at least one path.
  PathPoint at(double time_s) const;

private:
  std::deque<Path> paths_;
};

}  // namespace path_follower
