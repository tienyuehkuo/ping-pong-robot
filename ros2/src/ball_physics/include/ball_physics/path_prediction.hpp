#pragma once

#include "ball_physics/ball.hpp"
#include "ball_physics/contact_model.hpp"
#include "ball_physics/flight_model.hpp"

namespace ball_physics
{

/// From the middle of the table to its edges, in metres.
constexpr double kHalfTableLength = 1.37;
constexpr double kHalfTableWidth = 0.7625;

/// Where the ball is after some time, and what happened on the way.
struct Travel
{
  Ball ball;
  int bounces_on_our_side;  // On our half of the table, where x is negative.
};

/// Predicts where the ball goes, through bounces on the table. Knows no net and no racket.
class PathPrediction
{
public:
  PathPrediction(const FlightModel & flight, const ContactModel & table);

  /// The ball this many seconds later. Throws std::invalid_argument for a negative time.
  Ball after(const Ball & ball, double seconds) const;

  /// The same, and how often the ball bounced on our side on the way.
  Travel travel(Ball ball, double seconds) const;

private:
  double time_to_lowest(const Ball & ball, double seconds) const;
  double time_to_table(const Ball & ball, double seconds) const;

  FlightModel flight_;
  ContactModel table_;
};

}  // namespace ball_physics
