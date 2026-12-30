#include "path_follower/path.hpp"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace path_follower
{

namespace
{
/// The curve through both points that also has their velocities.
PathPoint between(const PathPoint & a, const PathPoint & b, double time_s)
{
  const double step_s = b.time_s - a.time_s;
  const double u = (time_s - a.time_s) / step_s;
  const Eigen::Vector3d way = b.pose.place - a.pose.place;
  const Eigen::Vector3d leave = a.velocity.linear * step_s;
  const Eigen::Vector3d arrive = b.velocity.linear * step_s;
  const Eigen::Vector3d square = 3 * way - 2 * leave - arrive;
  const Eigen::Vector3d cube = leave + arrive - 2 * way;

  PathPoint point;
  point.time_s = time_s;
  point.pose.place = a.pose.place + u * (leave + u * (square + u * cube));
  point.velocity.linear = (leave + u * (2 * square + u * 3 * cube)) / step_s;
  point.pose.turn = a.pose.turn.slerp(u, b.pose.turn);
  point.velocity.angular = (1 - u) * a.velocity.angular + u * b.velocity.angular;
  return point;
}

PathPoint standing(const PathPoint & point, double time_s)
{
  return {time_s, point.pose, Velocity{}};
}
}  // namespace

Path::Path(std::vector<PathPoint> points)
: points_(std::move(points))
{
  if (points_.empty()) {
    throw std::invalid_argument("a path needs at least one point");
  }
  const auto not_later = [](const PathPoint & a, const PathPoint & b) {
      return !(b.time_s > a.time_s);
    };
  if (std::adjacent_find(points_.begin(), points_.end(), not_later) != points_.end()) {
    throw std::invalid_argument("the times of a path must rise");
  }
}

PathPoint Path::at(double time_s) const
{
  if (time_s < points_.front().time_s) {
    return standing(points_.front(), time_s);
  }
  if (time_s >= points_.back().time_s) {
    return standing(points_.back(), time_s);
  }
  const auto next = std::upper_bound(
    points_.begin(), points_.end(), time_s,
    [](double time, const PathPoint & point) {return time < point.time_s;});
  return between(*std::prev(next), *next, time_s);
}

void Paths::add(Path path)
{
  while (!paths_.empty() && paths_.back().start_s() >= path.start_s()) {
    paths_.pop_back();
  }
  paths_.push_back(std::move(path));
}

void Paths::forget_before(double time_s)
{
  while (paths_.size() > 1 && paths_[1].start_s() <= time_s) {
    paths_.pop_front();
  }
}

PathPoint Paths::at(double time_s) const
{
  if (paths_.empty()) {
    throw std::logic_error("there is no path yet");
  }
  const auto holds = std::find_if(
    paths_.rbegin(), std::prev(paths_.rend()),
    [time_s](const Path & path) {return path.start_s() <= time_s;});
  return holds->at(time_s);
}

}  // namespace path_follower
