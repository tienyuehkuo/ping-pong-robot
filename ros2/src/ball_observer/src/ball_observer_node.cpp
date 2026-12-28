#include "ball_observer/ball_observer_node.hpp"

#include <chrono>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/image_encodings.hpp>

namespace ball_observer
{

namespace
{
// An observer that keeps up answers within a few hundredths of a second.
constexpr double kLateS = 0.2;
constexpr std::chrono::seconds kRemindEvery{5};

rcl_interfaces::msg::ParameterDescriptor fixed_after_start()
{
  // The settings are read once, so refuse later changes instead of ignoring them.
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  return descriptor;
}

/// A setting that has no sensible default, such as calibration.
template<typename T>
T required(rclcpp::Node & node, const std::string & name)
{
  try {
    return node.declare_parameter<T>(name, fixed_after_start());
  } catch (const rclcpp::exceptions::UninitializedStaticallyTypedParameterException &) {
    throw std::invalid_argument("the setting '" + name + "' is missing");
  }
}

std::vector<double> required_numbers(
  rclcpp::Node & node, const std::string & name, std::size_t count)
{
  auto numbers = required<std::vector<double>>(node, name);
  if (numbers.size() != count) {
    throw std::invalid_argument(
            "the setting '" + name + "' needs " + std::to_string(count) + " numbers");
  }
  return numbers;
}

Lens read_lens(rclcpp::Node & node)
{
  Lens lens;
  lens.fx = required<double>(node, "lens.fx");
  lens.fy = required<double>(node, "lens.fy");
  lens.cx = required<double>(node, "lens.cx");
  lens.cy = required<double>(node, "lens.cy");
  const auto bend = required_numbers(node, "lens.distortion", 5);
  lens.k1 = bend[0];
  lens.k2 = bend[1];
  lens.p1 = bend[2];
  lens.p2 = bend[3];
  lens.k3 = bend[4];
  return lens;
}

CameraPose read_pose(rclcpp::Node & node)
{
  const auto position = required_numbers(node, "pose.position", 3);
  const auto turn = required_numbers(node, "pose.orientation", 4);
  const Eigen::Quaterniond orientation(turn[3], turn[0], turn[1], turn[2]);
  // Written so that a NaN also fails.
  if (!(std::abs(orientation.norm() - 1) < 1e-3)) {
    throw std::invalid_argument("the setting 'pose.orientation' must have length 1");
  }
  return {
    Eigen::Vector3d(position[0], position[1], position[2]),
    orientation.normalized().toRotationMatrix()};
}

rclcpp::Duration read_picture_delay(rclcpp::Node & node)
{
  const double seconds = required<double>(node, "picture_delay_s");
  if (!std::isfinite(seconds)) {
    throw std::invalid_argument("the setting 'picture_delay_s' must be finite");
  }
  return rclcpp::Duration::from_seconds(seconds);
}

BallLook read_look(rclcpp::Node & node)
{
  BallLook look;
  const auto read = [&node](const std::string & name, auto & value) {
      value = node.declare_parameter("ball." + name, value, fixed_after_start());
    };
  read("min_red", look.min_red);
  read("min_green_of_red", look.min_green_of_red);
  read("max_green_of_red", look.max_green_of_red);
  read("max_blue_of_green", look.max_blue_of_green);
  read("min_pixels", look.min_pixels);
  read("max_stretch", look.max_stretch);
  read("min_box_fill", look.min_box_fill);
  return look;
}

/// Whether the message really holds the picture it describes.
bool is_readable(const sensor_msgs::msg::Image & image)
{
  return image.encoding == sensor_msgs::image_encodings::RGB8 &&
         image.width > 0 && image.height > 0 &&
         image.step >= 3 * std::size_t(image.width) &&
         image.data.size() >= std::size_t(image.step) * image.height;
}

}  // namespace

bool Reminder::due()
{
  const auto now = std::chrono::steady_clock::now();
  if (last_ && now - *last_ < kRemindEvery) {
    return false;
  }
  last_ = now;
  return true;
}

BallObserverNode::BallObserverNode(const rclcpp::NodeOptions & options)
: Node("ball_observer", options),
  name_(required<std::string>(*this, "camera")),
  camera_(read_lens(*this), read_pose(*this)),
  finder_(read_look(*this)),
  picture_delay_(read_picture_delay(*this))
{
  // Pictures wait in line while the node is busy, and none is skipped to catch up: an old
  // picture still tells where the ball was. A node that is always too slow would fill the
  // memory, which is why on_picture() warns about late answers.
  const auto keep_all = rclcpp::QoS(rclcpp::KeepAll()).reliable();
  publisher_ = create_publisher<SightLine>("sight_lines", keep_all);
  subscription_ = create_subscription<Image>(
    name_ + "/image_raw", keep_all,
    [this](const Image::ConstSharedPtr & image) {on_picture(*image);});
}

void BallObserverNode::on_picture(const Image & image)
{
  if (!is_readable(image)) {
    if (unreadable_.due()) {
      RCLCPP_ERROR(
        get_logger(), "Ignoring a picture that is not complete rgb8: %ux%u '%s' with %zu bytes",
        image.width, image.height, image.encoding.c_str(), image.data.size());
    }
    return;
  }
  const auto ball = finder_.find(
    {image.data.data(), int(image.width), int(image.height), image.step});

  SightLine line;
  line.header.stamp = rclcpp::Time(image.header.stamp) - picture_delay_;
  line.header.frame_id = "table";
  line.camera = name_;
  line.origin.x = camera_.position().x();
  line.origin.y = camera_.position().y();
  line.origin.z = camera_.position().z();
  line.status = SightLine::NOT_FOUND;
  if (ball.status == BallStatus::kAmbiguous) {
    line.status = SightLine::AMBIGUOUS;
  } else if (ball.status == BallStatus::kFound) {
    // A spot where the lens cannot be undone gives no line, so it counts as not found.
    if (const auto direction = camera_.direction(ball.centre)) {
      line.status = SightLine::FOUND;
      line.direction.x = direction->x();
      line.direction.y = direction->y();
      line.direction.z = direction->z();
      line.pixel_x = float(ball.centre.x());
      line.pixel_y = float(ball.centre.y());
      line.radius_px = float(ball.radius);
    }
  }
  publisher_->publish(line);

  const double age_s = (now() - image.header.stamp).seconds();
  if (age_s > kLateS && late_.due()) {
    RCLCPP_WARN(
      get_logger(), "Falling behind: just answered a picture taken %.2f s ago", age_s);
  }
}

}  // namespace ball_observer

RCLCPP_COMPONENTS_REGISTER_NODE(ball_observer::BallObserverNode)
