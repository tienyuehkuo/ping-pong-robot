#pragma once

#include <cstddef>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "ball_physics/contact_model.hpp"
#include "ball_physics/flight_model.hpp"

namespace node_tools
{

/// The settings are read once, so refuse later changes instead of ignoring them.
inline rcl_interfaces::msg::ParameterDescriptor fixed_after_start()
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  return descriptor;
}

/// A setting that has no sensible default, such as calibration. Throws std::invalid_argument if it
/// is missing.
template<typename T>
T required(rclcpp::Node & node, const std::string & name)
{
  try {
    return node.declare_parameter<T>(name, fixed_after_start());
  } catch (const rclcpp::exceptions::UninitializedStaticallyTypedParameterException &) {
    throw std::invalid_argument("the setting '" + name + "' is missing");
  }
}

inline std::vector<double> required_numbers(
  rclcpp::Node & node, const std::string & name, std::size_t count)
{
  auto numbers = required<std::vector<double>>(node, name);
  if (numbers.size() != count) {
    throw std::invalid_argument(
            "the setting '" + name + "' needs " + std::to_string(count) + " numbers");
  }
  return numbers;
}

inline ball_physics::FlightModel read_flight_model(rclcpp::Node & node)
{
  return ball_physics::FlightModel(
    {.drag = required<double>(node, "air.drag"), .curve = required<double>(node, "air.curve")});
}

/// What the ball bounces on: "table" or "racket".
inline ball_physics::Material read_material(rclcpp::Node & node, const std::string & what)
{
  return {.bounciness = required<double>(node, what + ".bounciness"),
    .friction = required<double>(node, what + ".friction")};
}

}  // namespace node_tools
