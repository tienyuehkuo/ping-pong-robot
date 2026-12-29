#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "flight_estimator/flight_tracker.hpp"
#include "made_up_flight.hpp"

using flight_estimator::Fit;
using flight_estimator::FlightTracker;
using flight_estimator::Line;
using flight_estimator::Unknowns;

namespace
{

constexpr double kHitAfterS = 0.35;

/// The ball that our racket plays back.
Unknowns returned_ball()
{
  Unknowns start;
  start << -0.35, 0, 0.6, 5, 0.5, 2, 0, 50, 0;
  return start;
}

/// Adds the lines of another flight that begins `seconds` after the last line.
void then(std::vector<Line> & lines, std::vector<Line> next, double seconds)
{
  const double later = lines.back().time_s + seconds - next.front().time_s;
  for (Line & line : next) {
    line.time_s += later;
    lines.push_back(line);
  }
}

double speed_error(const Fit & fit, const Unknowns & truth, double seconds)
{
  const auto wanted = kPath.after(flight_estimator::to_ball(truth), seconds);
  return (fit.ball.velocity - wanted.velocity).norm();
}

TEST(FlightTracker, FollowsOneFlightThroughABounce)
{
  FlightTracker tracker(kPath, kCameraError);
  int count = 0;
  for (const Line & line : lines_to(incoming_ball(), 0.9, kCameraError)) {
    tracker.add(line);
    ++count;
    const auto flight = tracker.flight();
    ASSERT_EQ(flight.has_value(), count >= 8) << count << " lines";
    if (flight) {
      EXPECT_EQ(flight->time_s, 100);  // Still the flight that began with the first line.
    }
  }
}

TEST(FlightTracker, NoticesAHit)
{
  FlightTracker tracker(kPath, kCameraError);
  auto lines = lines_to(incoming_ball(), kHitAfterS, kCameraError);
  const std::size_t before = lines.size();
  then(lines, lines_to(returned_ball(), 0.3, kCameraError, 2), 1 / 60.);
  for (std::size_t i = 0; i < lines.size(); ++i) {
    SCOPED_TRACE(i);
    tracker.add(lines[i]);
    const auto flight = tracker.flight();
    if (i >= 7 && i < before) {
      ASSERT_TRUE(flight);
      EXPECT_EQ(flight->time_s, 100);
    }
    // At first it cannot know. After two lines it must no longer believe the old flight.
    if (i >= before + 1 && i < before + 7) {
      EXPECT_FALSE(flight);
    }
    if (i >= before + 7) {
      ASSERT_TRUE(flight);
      EXPECT_EQ(flight->time_s, lines[before].time_s);
      EXPECT_LT(speed_error(*flight, returned_ball(), 0), 0.5);
    }
  }
}

TEST(FlightTracker, DoesNotKnowAFlightThatOneCameraHardlyShows)
{
  // The ball flies toward the camera. Its lines all fit, but hardly show how far away it is.
  FlightTracker one_camera(kPath, kCameraError), both(kPath, kCameraError);
  const auto lines = lines_to(incoming_ball(), 0.25, kCameraError);
  for (std::size_t i = 0; i < lines.size(); ++i) {
    both.add(lines[i]);
    if (i % 2 == 0) {
      one_camera.add(lines[i]);
    }
  }
  ASSERT_GE(lines.size(), 16u);  // So the one camera alone has enough lines for a new flight.
  EXPECT_FALSE(one_camera.flight());
  EXPECT_TRUE(both.flight());
}

TEST(FlightTracker, DoesNotKnowABallThatFallsBelowTheCamera)
{
  // Straight down, and at a slant, where rounding errors hide that the lines are all the same.
  for (const Eigen::Vector3d & direction :
    {Eigen::Vector3d(0, 0, -1), Eigen::Vector3d(0.3, 0.2, -0.9).normalized()})
  {
    FlightTracker tracker(kPath, kCameraError);
    for (int i = 0; i < 20; ++i) {
      tracker.add({i / 60., {0, 0, 1}, direction});
      EXPECT_FALSE(tracker.flight()) << i;
    }
  }
}

TEST(FlightTracker, IgnoresASingleBadLine)
{
  FlightTracker tracker(kPath, kCameraError);
  auto lines = lines_to(incoming_ball(), 0.6, kCameraError);
  lines[20].direction = (lines[20].direction + Eigen::Vector3d(0, 0.1, 0)).normalized();
  FlightTracker without_it(kPath, kCameraError);
  for (std::size_t i = 0; i < lines.size(); ++i) {
    tracker.add(lines[i]);
    if (i != 20) {
      without_it.add(lines[i]);
    }
    EXPECT_EQ(tracker.flight().has_value(), i >= 7) << i;
  }
  EXPECT_EQ(tracker.flight()->ball.position, without_it.flight()->ball.position);
}

TEST(FlightTracker, RecoversFromABadStart)
{
  // It begins to watch just before the hit, or sees something else first.
  for (const std::size_t before : {1, 4, 7}) {
    SCOPED_TRACE(before);
    FlightTracker tracker(kPath, kCameraError);
    auto lines = lines_to(incoming_ball(), (before - 1) / 60. + 0.001, kCameraError);
    ASSERT_EQ(lines.size(), before);
    then(lines, lines_to(returned_ball(), 0.4, kCameraError, 2), 1 / 60.);
    for (const Line & line : lines) {
      tracker.add(line);
    }
    const auto flight = tracker.flight();
    ASSERT_TRUE(flight);
    EXPECT_LT(speed_error(*flight, returned_ball(), flight->time_s - lines[before].time_s), 0.5);
  }
}

TEST(FlightTracker, FindsTheNextServeAfterAPause)
{
  FlightTracker tracker(kPath, kCameraError);
  auto lines = lines_to(incoming_ball(), 0.6, kCameraError);
  const std::size_t before = lines.size();
  then(lines, lines_to(incoming_ball(), 0.2, kCameraError, 2), 2.3);
  for (const Line & line : lines) {
    tracker.add(line);
  }
  const auto flight = tracker.flight();
  ASSERT_TRUE(flight);
  EXPECT_EQ(flight->time_s, lines[before].time_s);
}

TEST(FlightTracker, LinesMayArriveALittleOutOfOrder)
{
  FlightTracker tracker(kPath, kCameraError), in_order(kPath, kCameraError);
  auto lines = lines_to(incoming_ball(), kHitAfterS, kCameraError);
  then(lines, lines_to(returned_ball(), 0.3, kCameraError, 2), 1 / 60.);
  for (const Line & line : lines) {
    in_order.add(line);
  }
  // Every line of one camera arrives after a later one of the other.
  for (std::size_t i = 0; i + 1 < lines.size(); i += 2) {
    std::swap(lines[i], lines[i + 1]);
  }
  for (const Line & line : lines) {
    tracker.add(line);
  }
  ASSERT_TRUE(tracker.flight() && in_order.flight());
  EXPECT_LT(
    (tracker.flight()->ball.velocity - in_order.flight()->ball.velocity).norm(), 0.5);
}

TEST(FlightTracker, RejectsAnImpossibleCameraError)
{
  EXPECT_THROW(FlightTracker(kPath, 0), std::invalid_argument);
}

}  // namespace
