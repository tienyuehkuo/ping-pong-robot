#pragma once

#include <array>

#include <Eigen/Core>

namespace racket_path
{

/// Three numbers that change over time, such as a position, and how they change at one moment.
struct Motion
{
  Eigen::Vector3d value;
  Eigen::Vector3d velocity;      // Per second.
  Eigen::Vector3d acceleration;  // Per second, twice.
};

/// The smoothest way from one motion to another in a given time.
///
/// Each of the three numbers follows a polynomial of the fifth degree. That has six coefficients,
/// just enough for value, velocity and acceleration at both ends. Of all curves with these ends,
/// it has the smallest squared jerk, added up over the time.
class SmoothCurve
{
public:
  /// Throws std::invalid_argument if the time is not positive or a number is not finite.
  SmoothCurve(const Motion & start, const Motion & end, double seconds);

  /// The motion this long after the start. Before the start it is the start, and after the end it
  /// is the end.
  Motion at(double seconds) const;

private:
  double seconds_;
  std::array<Eigen::Vector3d, 6> coefficients_;  // Of the part of the time that has passed.
};

}  // namespace racket_path
