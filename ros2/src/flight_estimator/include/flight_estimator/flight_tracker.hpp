#pragma once

#include <optional>
#include <vector>

#include "flight_estimator/flight_fit.hpp"

namespace flight_estimator
{

/// Follows the ball from one flight to the next. Decides which sight lines belong to the current
/// flight, and notices when something other than the table has hit the ball.
///
/// A line that the current flight cannot explain becomes a suspect. Either it is a bad line, and
/// later lines fit the flight again. Or the ball was hit, and soon one new flight explains all
/// suspects.
class FlightTracker
{
public:
  /// `camera_error` is the usual error of a sight line, in radians.
  /// Throws std::invalid_argument if it is not positive.
  FlightTracker(const ball_physics::PathPrediction & path, double camera_error);

  /// Lines of different cameras may arrive a little out of order.
  void add(const Line & line);

  /// The current flight. Nothing while it is not known: before there are enough lines, while they
  /// leave the ball's position too unsure, and after several suspects in a row, when the ball was
  /// probably hit.
  std::optional<Fit> flight() const;

private:
  bool join(const Line & line);
  void look_for_new_flight();

  FlightFit fitter_;
  std::optional<Fit> flight_;
  // Both in order of time.
  std::vector<Line> lines_;  // The lines that the current flight explains.
  std::vector<Line> suspects_;
};

}  // namespace flight_estimator
