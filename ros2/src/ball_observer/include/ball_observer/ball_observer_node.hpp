#pragma once

#include <ping_pong_interfaces/msg/sight_line.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "ball_observer/ball_finder.hpp"
#include "ball_observer/camera_model.hpp"

namespace ball_observer
{

/// Connects the ball finder and the camera model of one camera to ROS topics.
///
/// Listens to `image_raw` and answers every picture with one message on `sight_line`.
/// Both names are relative, so the node's namespace says which camera it serves.
/// Throws while starting if the calibration is missing or cannot be right.
class BallObserverNode : public rclcpp::Node
{
public:
  explicit BallObserverNode(const rclcpp::NodeOptions & options);

private:
  using Image = sensor_msgs::msg::Image;
  using SightLine = ping_pong_interfaces::msg::SightLine;

  void on_picture(const Image & image);

  CameraModel camera_;
  BallFinder finder_;
  rclcpp::Duration picture_delay_;
  rclcpp::Publisher<SightLine>::SharedPtr publisher_;
  rclcpp::Subscription<Image>::SharedPtr subscription_;
};

}  // namespace ball_observer
