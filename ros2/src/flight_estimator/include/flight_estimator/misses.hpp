#pragma once

#include <vector>

#include <Eigen/Core>

#include "ball_physics/ball.hpp"
#include "ball_physics/path_prediction.hpp"

namespace flight_estimator
{

/// Where one camera saw the ball: somewhere on this line, in the table frame.
struct Line
{
  double time_s;
  Eigen::Vector3d origin;
  Eigen::Vector3d direction;  // Length 1.
};

/// The nine unknown numbers: position, velocity and spin at the time of the first line.
using Unknowns = Eigen::Matrix<double, 9, 1>;

ball_physics::Ball to_ball(const Unknowns & unknowns);
Unknowns to_unknowns(const ball_physics::Ball & ball);

/// How badly a flight explains the lines. The fit makes these numbers as small as it can.
class Misses
{
public:
  /// The lines must be in order of time. `camera_error` is the usual error of a line, in radians.
  Misses(
    const ball_physics::PathPrediction & path, std::vector<Line> lines, double camera_error);

  /// Three numbers for each line, then three for the spin.
  ///
  /// For a line: the direction from the camera to the predicted ball, less the direction in which
  /// the camera saw it, counted in usual camera errors.
  /// For the spin: how many times a typical spin it is. This pulls gently toward no spin, for as
  /// long as the lines cannot tell.
  Eigen::VectorXd of(const Unknowns & unknowns) const;

  /// How much every miss changes for each of the unknowns: a row per miss, a column per unknown.
  ///
  /// Found by nudging one unknown at a time. `nudge_scale` is only there to test that the size of
  /// the nudges does not matter.
  Eigen::MatrixXd responses(const Unknowns & unknowns, double nudge_scale = 1) const;

private:
  ball_physics::PathPrediction path_;
  std::vector<Line> lines_;
  double camera_error_;
};

}  // namespace flight_estimator
