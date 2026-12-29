#pragma once

#include <optional>
#include <vector>

#include "ball_physics/ball.hpp"
#include "ball_physics/path_prediction.hpp"
#include "flight_estimator/misses.hpp"

namespace flight_estimator
{

/// The flight that explains a set of sight lines best.
struct Fit
{
  double time_s;             // The time of the first line,
  ball_physics::Ball ball;   // and the ball at that time.
  /// How sure each of the nine numbers is, and how their errors go together: a covariance.
  /// It trusts the physics and the camera error, so a poor fit is less sure than it says.
  Eigen::Matrix<double, 9, 9> covariance;
  /// The usual size of a miss, counted in usual camera errors. Around 1 is a good fit. A much
  /// larger one means that no single flight explains the lines.
  double typical_miss;
  /// All misses squared and added up, with the pull toward no spin: what the fit makes as small as
  /// it can. How much it grows with one more line tells how badly that line fits.
  double squares;
};

/// Finds the ball's position, velocity and spin from sight lines. Assumes that they all belong to
/// one flight, which may bounce on the table.
class FlightFit
{
public:
  /// `camera_error` is the usual error of a sight line, in radians.
  /// Throws std::invalid_argument if it is not positive.
  FlightFit(const ball_physics::PathPrediction & path, double camera_error);

  /// The lines may come in any order. Always takes about the same time for as many lines.
  /// Returns nothing if the lines cannot tell: too few of them, or, for example, all the same line,
  /// which does not show how far away the ball is.
  ///
  /// `earlier` is an earlier answer for the same flight, if there is one: a better place to start
  /// than a guess. It may not begin after the first line.
  std::optional<Fit> fit(
    std::vector<Line> lines, const std::optional<Fit> & earlier = std::nullopt) const;

private:
  ball_physics::PathPrediction path_;
  double camera_error_;
};

}  // namespace flight_estimator
