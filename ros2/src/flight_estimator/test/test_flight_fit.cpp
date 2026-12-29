#include <algorithm>
#include <cmath>
#include <random>
#include <stdexcept>

#include <gtest/gtest.h>

#include "flight_estimator/flight_fit.hpp"
#include "made_up_flight.hpp"

using flight_estimator::Fit;
using flight_estimator::FlightFit;
using flight_estimator::Line;
using flight_estimator::Unknowns;

namespace
{

Unknowns numbers(const Fit & fit)
{
  Unknowns all;
  all << fit.ball.position, fit.ball.velocity, fit.ball.spin;
  return all;
}

TEST(FlightFit, FindsTheExactFlightFromPerfectLines)
{
  // So exact that the pull toward no spin hardly matters.
  const FlightFit fitter(kPath, 1e-6);
  for (const double seconds : {0.3, 0.8}) {  // Without and with a bounce.
    SCOPED_TRACE(seconds);
    const auto fit = fitter.fit(lines_to(incoming_ball(), seconds));
    ASSERT_TRUE(fit);
    EXPECT_EQ(fit->time_s, 100);
    const Unknowns error = numbers(*fit) - incoming_ball();
    EXPECT_LT(error.head<3>().norm(), 1e-5);
    EXPECT_LT(error.segment<3>(3).norm(), 1e-4);
    EXPECT_LT(error.tail<3>().norm(), 0.1);
    EXPECT_LT(fit->typical_miss, 1);
  }
}

TEST(FlightFit, OrderOfTheLinesDoesNotMatter)
{
  const FlightFit fitter(kPath, kCameraError);
  auto lines = lines_to(incoming_ball(), 0.6, kCameraError);
  const auto in_order = fitter.fit(lines);
  std::ranges::reverse(lines);
  const auto reversed = fitter.fit(lines);
  ASSERT_TRUE(in_order && reversed);
  EXPECT_EQ(numbers(*in_order), numbers(*reversed));
}

TEST(FlightFit, KnowsHowSureItIs)
{
  // Many flights with random spin and random camera errors. Counted in how unsure the fit says it
  // is, the errors should be around 1.
  const FlightFit fitter(kPath, kCameraError);
  std::mt19937 random(7);
  std::normal_distribution<double> spin(0, 100);
  constexpr int kFlights = 200;
  Unknowns squares = Unknowns::Zero();
  double misses = 0;
  for (int i = 0; i < kFlights; ++i) {
    Unknowns start = incoming_ball();
    start.tail<3>() << spin(random), spin(random), spin(random);
    const auto fit = fitter.fit(lines_to(start, 0.4, kCameraError, i));
    ASSERT_TRUE(fit);
    const Unknowns error = numbers(*fit) - start;
    squares += error.cwiseAbs2().cwiseQuotient(fit->covariance.diagonal()) / kFlights;
    misses += fit->typical_miss / kFlights;
  }
  for (int i = 0; i < 9; ++i) {
    EXPECT_NEAR(std::sqrt(squares[i]), 1, 0.2) << "unknown " << i;
  }
  EXPECT_NEAR(misses, 1, 0.15);
}

TEST(FlightFit, LinesOfTwoFlightsDoNotFit)
{
  // The ball is hit back after 0.3 seconds.
  const FlightFit fitter(kPath, kCameraError);
  auto lines = lines_to(incoming_ball(), 0.3, kCameraError);
  const double hit_s = lines.back().time_s + 0.01;
  Unknowns returned;
  returned << -0.2, 0, 0.35, 5, 0.5, 2, 0, 0, 0;
  for (auto line : lines_to(returned, 0.3, kCameraError)) {
    line.time_s += hit_s - 100;
    lines.push_back(line);
  }
  const auto fit = fitter.fit(lines);
  // Finding nothing at all would be fine too.
  EXPECT_TRUE(!fit || fit->typical_miss > 5);
}

TEST(FlightFit, AnEarlierAnswerIsABetterStart)
{
  // Fast enough for the first guess, which knows no air, to bounce at the wrong moment. Going
  // through the lines as they arrive, every answer must fit well.
  const FlightFit fitter(kPath, kCameraError);
  Unknowns start = incoming_ball();
  start.segment<3>(3) << -7.5, -0.3, 1.5;
  const auto lines = lines_to(start, 0.7, kCameraError);
  std::optional<Fit> flight;
  for (std::size_t count = 8; count <= lines.size(); ++count) {
    flight = fitter.fit({lines.begin(), lines.begin() + count}, flight);
    ASSERT_TRUE(flight);
    EXPECT_LT(flight->typical_miss, 1.5) << count << " lines";
  }
}

TEST(FlightFit, AnEarlierAnswerMayBeginEarlier)
{
  const FlightFit fitter(kPath, kCameraError);
  auto lines = lines_to(incoming_ball(), 0.6, kCameraError);
  const auto all = fitter.fit(lines);
  lines.erase(lines.begin(), lines.begin() + 5);
  const auto fresh = fitter.fit(lines);
  const auto continued = fitter.fit(lines, all);
  ASSERT_TRUE(fresh && continued);
  EXPECT_EQ(continued->time_s, lines.front().time_s);
  EXPECT_LT((numbers(*continued) - numbers(*fresh)).norm(), 0.01);
}

TEST(FlightFit, NeedsEnoughLines)
{
  const FlightFit fitter(kPath, kCameraError);
  auto lines = lines_to(incoming_ball(), 1);
  EXPECT_FALSE(fitter.fit({}));
  lines.resize(4);
  EXPECT_FALSE(fitter.fit(lines));
}

TEST(FlightFit, OneLineSeenAgainAndAgainIsNotEnough)
{
  // A ball that falls straight down below the camera. Nothing shows how far away it is.
  std::vector<Line> lines;
  for (int i = 0; i < 20; ++i) {
    lines.push_back({i / 60., {0, 0, 1}, {0, 0, -1}});
  }
  EXPECT_FALSE(FlightFit(kPath, kCameraError).fit(lines));
}

TEST(FlightFit, RejectsAnImpossibleCameraError)
{
  EXPECT_THROW(FlightFit(kPath, 0), std::invalid_argument);
  EXPECT_THROW(FlightFit(kPath, std::nan("")), std::invalid_argument);
}

}  // namespace
