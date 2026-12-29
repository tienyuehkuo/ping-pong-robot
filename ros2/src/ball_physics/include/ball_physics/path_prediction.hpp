#pragma once

#include "ball_physics/ball.hpp"
#include "ball_physics/contact_model.hpp"
#include "ball_physics/flight_model.hpp"

namespace ball_physics
{

/// Predicts where the ball goes, through bounces on the table. Knows no net and no racket.
class PathPrediction
{
public:
  PathPrediction(const FlightModel & flight, const ContactModel & table);

  /// The ball this many seconds later. Throws std::invalid_argument for a negative time.
  Ball after(Ball ball, double seconds) const;

private:
  double time_to_lowest(const Ball & ball, double seconds) const;
  double time_to_table(const Ball & ball, double seconds) const;

  FlightModel flight_;
  ContactModel table_;
};

}  // namespace ball_physics
