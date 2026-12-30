#include "racket_path/smooth_curve.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace racket_path
{

namespace
{
using Eigen::Vector3d;

bool is_finite(const Motion & motion)
{
  return motion.value.allFinite() && motion.velocity.allFinite() &&
         motion.acceleration.allFinite();
}
}  // namespace

SmoothCurve::SmoothCurve(const Motion & start, const Motion & end, double seconds)
: seconds_(seconds)
{
  if (!(seconds > 0) || !std::isfinite(seconds) || !is_finite(start) || !is_finite(end)) {
    throw std::invalid_argument("a curve needs finite ends and a positive time between them");
  }
  // Count time from 0 at the start to 1 at the end. Velocities then grow by the real time, and
  // accelerations by its square. The start gives the first three coefficients directly.
  const double square = seconds * seconds;
  const Vector3d c0 = start.value;
  const Vector3d c1 = start.velocity * seconds;
  const Vector3d c2 = start.acceleration * square / 2;
  // What these three alone would still miss at the end. The other three make up for it.
  const Vector3d value = end.value - (c0 + c1 + c2);
  const Vector3d velocity = end.velocity * seconds - (c1 + 2 * c2);
  const Vector3d acceleration = end.acceleration * square - 2 * c2;
  coefficients_ = {
    c0, c1, c2,
    10 * value - 4 * velocity + acceleration / 2,
    -15 * value + 7 * velocity - acceleration,
    6 * value - 3 * velocity + acceleration / 2};
}

Motion SmoothCurve::at(double seconds) const
{
  const double part = std::clamp(seconds / seconds_, 0., 1.);
  Motion motion{Vector3d::Zero(), Vector3d::Zero(), Vector3d::Zero()};
  // Horner's method: from the highest power down, multiply by the time and add the next one. The
  // same steps, followed one and two derivatives up, give the velocity and half the acceleration.
  for (int i = 5; i >= 0; --i) {
    motion.acceleration = motion.acceleration * part + motion.velocity;
    motion.velocity = motion.velocity * part + motion.value;
    motion.value = motion.value * part + coefficients_[i];
  }
  motion.velocity /= seconds_;
  motion.acceleration *= 2 / (seconds_ * seconds_);
  return motion;
}

}  // namespace racket_path
