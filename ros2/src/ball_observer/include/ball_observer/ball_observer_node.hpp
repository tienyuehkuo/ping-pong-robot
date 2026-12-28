#pragma once

#include <chrono>
#include <optional>
#include <string>

#include <ping_pong_interfaces/msg/sight_line.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "ball_observer/ball_finder.hpp"
#include "ball_observer/camera_model.hpp"

namespace ball_observer
{

/// Keeps a repeated complaint from flooding the log. ROS has this built in, but there two
/// observers in one process share a timer, and one camera's trouble would hide the other's.
class Reminder
{
public:
  /// True the first time, then at most every few seconds.
  bool due();

private:
  std::optional<std::chrono::steady_clock::time_point> last_;
};

/// Connects the ball finder and the camera model of one camera to ROS topics.
///
/// The setting `camera` says which camera it serves, such as `camera_1`. It listens to
/// `camera_1/image_raw` and answers every picture with one message on `sight_lines`, which all
/// observers share.
/// Throws while starting if the calibration is missing or cannot be right.
class BallObserverNode : public rclcpp::Node
{
public:
  explicit BallObserverNode(const rclcpp::NodeOptions & options);

private:
  using Image = sensor_msgs::msg::Image;
  using SightLine = ping_pong_interfaces::msg::SightLine;

  void on_picture(const Image & image);

  std::string name_;  // The camera's.
  CameraModel camera_;
  BallFinder finder_;
  rclcpp::Duration picture_delay_;
  Reminder unreadable_, late_;
  rclcpp::Publisher<SightLine>::SharedPtr publisher_;
  rclcpp::Subscription<Image>::SharedPtr subscription_;
};

}  // namespace ball_observer
