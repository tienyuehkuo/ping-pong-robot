#include "path_follower/path.hpp"

#include <algorithm>
#include <iterator>
#include <stdexcept>
#include <utility>

namespace path_follower
{

Path::Path(std::vector<Point> points)
: points_(std::move(points))
{
  if (points_.empty()) {
    throw std::invalid_argument("a path needs at least one point");
  }
  const auto not_later = [](const Point & a, const Point & b) {return !(b.time_s > a.time_s);};
  if (std::adjacent_find(points_.begin(), points_.end(), not_later) != points_.end()) {
    throw std::invalid_argument("the times of a path must rise");
  }
}

Velocity Path::velocity_at(double time_s) const
{
  const auto next = std::upper_bound(
    points_.begin(), points_.end(), time_s,
    [](double time, const Point & point) {return time < point.time_s;});
  if (next == points_.begin()) {
    return points_.front().velocity;
  }
  if (next == points_.end()) {
    return points_.back().velocity;
  }
  const Point & last = *std::prev(next);
  const double part = (time_s - last.time_s) / (next->time_s - last.time_s);
  return {
    (1 - part) * last.velocity.linear + part * next->velocity.linear,
    (1 - part) * last.velocity.angular + part * next->velocity.angular};
}

}  // namespace path_follower
