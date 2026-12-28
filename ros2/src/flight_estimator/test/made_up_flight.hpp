#pragma once

#include <random>
#include <vector>

#include "ball_physics/path_prediction.hpp"
#include "flight_estimator/misses.hpp"

constexpr double kCameraError = 0.002;  // radians, about a pixel

inline const ball_physics::PathPrediction kPath(
  ball_physics::FlightModel({.drag = 0.134, .curve = 0.00342}),
  ball_physics::ContactModel({.bounciness = 0.85, .friction = 0.3}));

/// What two cameras behind the robot would see of this ball. They take turns, so no two lines
/// have the same time.
inline std::vector<flight_estimator::Line> lines_to(
  const flight_estimator::Unknowns & start, double seconds, double camera_error = 0,
  unsigned seed = 1)
{
  const Eigen::Vector3d cameras[] = {{-2.25, 0.6, 0.85}, {-2.25, -0.6, 0.85}};
  std::mt19937 random(seed);
  std::normal_distribution<double> error(0, 1);
  std::vector<flight_estimator::Line> lines;
  for (int i = 0; i / 60. <= seconds; ++i) {
    const Eigen::Vector3d & origin = cameras[i % 2];
    const auto ball = kPath.after(flight_estimator::to_ball(start), i / 60.);
    Eigen::Vector3d direction = (ball.position - origin).normalized();
    direction += camera_error * Eigen::Vector3d(error(random), error(random), error(random));
    lines.push_back({100 + i / 60., origin, direction.normalized()});
  }
  return lines;
}

/// A ball from the opponent that bounces on our half after about 0.45 seconds.
inline flight_estimator::Unknowns incoming_ball()
{
  flight_estimator::Unknowns start;
  start << 1.2, 0.1, 0.35, -4.5, -0.3, 1.5, 10, -60, 30;
  return start;
}
