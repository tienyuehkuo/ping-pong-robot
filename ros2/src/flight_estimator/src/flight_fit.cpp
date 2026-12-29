#include "flight_estimator/flight_fit.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <Eigen/Cholesky>
#include <Eigen/Geometry>
#include <Eigen/QR>

namespace flight_estimator
{

namespace
{
const Eigen::Vector3d kGravity(0, 0, -9.81);
// A line gives two measurements, so nine unknowns need five lines.
constexpr std::size_t kFewestLines = 5;
// The first guess knows no bounce, so it only looks at the beginning.
constexpr std::size_t kLinesForFirstGuess = 10;
constexpr int kRounds = 5;
constexpr int kSmallerJumps = 3;

/// The best flight with gravity alone, without air or spin.
///
/// Then the position is start + velocity * t + gravity * t^2 / 2. The ball is on a line if the
/// cross product of the line's direction and the way from its origin to the ball is zero. That
/// gives plain linear equations for start and velocity, which can be solved directly.
Unknowns first_guess(const std::vector<Line> & lines)
{
  const std::size_t count = std::min(lines.size(), kLinesForFirstGuess);
  Eigen::MatrixXd equations(3 * count, 6);
  Eigen::VectorXd results(3 * count);
  for (std::size_t i = 0; i < count; ++i) {
    const double t = lines[i].time_s - lines[0].time_s;
    const Eigen::Vector3d & d = lines[i].direction;
    Eigen::Matrix3d cross;  // cross * v is the cross product of d and v.
    cross << 0, -d.z(), d.y(), d.z(), 0, -d.x(), -d.y(), d.x(), 0;
    equations.block<3, 3>(3 * i, 0) = cross;
    equations.block<3, 3>(3 * i, 3) = t * cross;
    results.segment<3>(3 * i) = cross * (lines[i].origin - t * t / 2 * kGravity);
  }
  Unknowns guess = Unknowns::Zero();
  guess.head<6>() = equations.colPivHouseholderQr().solve(results);
  return guess;
}

/// Moves by the whole change, or by a smaller part if that makes the misses worse. Stays if none
/// of them helps.
Unknowns best_jump(const Misses & misses, const Unknowns & from, const Unknowns & change)
{
  const double before = misses.of(from).squaredNorm();
  double part = 1;
  for (int i = 0; i <= kSmallerJumps; ++i) {
    const Unknowns to = from + part * change;
    if (misses.of(to).squaredNorm() < before) {
      return to;
    }
    part /= 2;
  }
  return from;
}
}  // namespace

FlightFit::FlightFit(const ball_physics::PathPrediction & path, double camera_error)
: path_(path), camera_error_(camera_error)
{
  if (!(camera_error > 0) || !std::isfinite(camera_error)) {
    throw std::invalid_argument("the camera error must be positive");
  }
}

/// The Gauss-Newton method. Each round asks: if all misses responded in straight lines, which
/// change of the nine numbers would make the sum of their squares smallest?
std::optional<Fit> FlightFit::fit(
  std::vector<Line> lines, const std::optional<Fit> & earlier) const
{
  if (lines.size() < kFewestLines) {
    return std::nullopt;
  }
  std::ranges::sort(lines, {}, &Line::time_s);
  const Misses misses(path_, lines, camera_error_);

  Unknowns best = earlier ?
    to_unknowns(path_.after(earlier->ball, lines.front().time_s - earlier->time_s)) :
    first_guess(lines);
  Eigen::Matrix<double, 9, 9> covariance;
  for (int round = 0; round < kRounds; ++round) {
    const Eigen::MatrixXd responses = misses.responses(best);
    // However many misses there are, they come down to nine equations.
    const Eigen::LDLT<Eigen::Matrix<double, 9, 9>> equations(
      responses.transpose() * responses);
    // Without a pivot above zero, some change of the ball would not change any miss.
    if (!(equations.vectorD().array() > 0).all()) {
      return std::nullopt;
    }
    const Unknowns change = equations.solve(-responses.transpose() * misses.of(best));
    covariance = equations.solve(Eigen::Matrix<double, 9, 9>::Identity());
    best = best_jump(misses, best, change);
  }
  if (!best.allFinite() || !covariance.allFinite()) {
    return std::nullopt;
  }
  // The last three misses are the pull toward no spin. Each line has three, but the one along the
  // line is always about zero, so it counts as two.
  const Eigen::VectorXd left = misses.of(best);
  const double of_lines = left.head(3 * lines.size()).squaredNorm();
  return Fit{
    lines.front().time_s, to_ball(best), covariance,
    std::sqrt(of_lines / static_cast<double>(2 * lines.size())), left.squaredNorm()};
}

}  // namespace flight_estimator
