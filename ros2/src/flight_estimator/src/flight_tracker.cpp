#include "flight_estimator/flight_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace flight_estimator
{

namespace
{
// Five lines are enough to solve, but then almost any five fit. Eight can disagree.
constexpr std::size_t kLinesForNewFlight = 8;
// Both limits are counted in usual camera errors.
constexpr double kLargestMiss = 10;
constexpr double kLargestTypicalMiss = 3;
constexpr std::size_t kSuspectsForDoubt = 2;
// Metres. With both cameras the position is soon sure to about 2 cm. One camera alone can take many
// more lines, as it hardly sees how far away the ball is.
constexpr double kMostUnsure = 0.1;

void insert_in_order(std::vector<Line> & lines, const Line & line)
{
  lines.insert(std::ranges::upper_bound(lines, line.time_s, {}, &Line::time_s), line);
}

/// How badly the added line misses the flight, where the flight is as unsure as it is. The less
/// sure the flight, the more it can bend toward the line, and the less the misses grow.
double miss_of_added_line(const Fit & without, const Fit & with)
{
  return std::sqrt(std::max(0., with.squares - without.squares));
}

/// The usual error of the ball's position, in metres.
double unsureness(const Fit & fit)
{
  return std::sqrt(fit.covariance.topLeftCorner<3, 3>().trace());
}
}  // namespace

FlightTracker::FlightTracker(const ball_physics::PathPrediction & path, double camera_error)
: fitter_(path, camera_error)
{
}

void FlightTracker::add(const Line & line)
{
  if (flight_ && line.time_s < flight_->time_s) {
    return;  // A late line from before this flight.
  }
  if (flight_ && join(line)) {
    return;
  }
  insert_in_order(suspects_, line);
  look_for_new_flight();
}

std::optional<Fit> FlightTracker::flight() const
{
  if (!flight_ || suspects_.size() >= kSuspectsForDoubt || unsureness(*flight_) > kMostUnsure) {
    return std::nullopt;
  }
  return flight_;
}

/// Adds the line to the current flight if it fits.
bool FlightTracker::join(const Line & line)
{
  std::vector<Line> lines = lines_;
  insert_in_order(lines, line);
  const std::optional<Fit> with = fitter_.fit(lines, flight_);
  if (!with || miss_of_added_line(*flight_, *with) > kLargestMiss) {
    return false;
  }
  lines_ = std::move(lines);
  flight_ = with;
  // The flight goes on after these suspects, so they were only bad lines.
  std::erase_if(suspects_, [&](const Line & suspect) { return suspect.time_s <= line.time_s; });

  if (flight_->typical_miss > kLargestTypicalMiss) {
    // Every line was just acceptable, but together they are not. The flight had a bad start.
    flight_.reset();
    suspects_.assign(lines_.end() - kLinesForNewFlight, lines_.end());
    look_for_new_flight();
  }
  return true;
}

/// Starts a new flight if one explains the suspects. If not, the oldest ones are probably from
/// before the hit.
void FlightTracker::look_for_new_flight()
{
  while (suspects_.size() >= kLinesForNewFlight) {
    const std::optional<Fit> fit = fitter_.fit(suspects_);
    if (fit && fit->typical_miss <= kLargestTypicalMiss) {
      flight_ = fit;
      lines_ = std::exchange(suspects_, {});
      return;
    }
    suspects_.erase(suspects_.begin());
  }
}

}  // namespace flight_estimator
