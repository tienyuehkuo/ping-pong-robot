#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <rcutils/logging.h>

#include "ball_observer/ball_observer_node.hpp"

using ball_observer::BallObserverNode;
using ping_pong_interfaces::msg::SightLine;
using sensor_msgs::msg::Image;
using namespace std::chrono_literals;

namespace
{

constexpr int kWidth = 101, kHeight = 81;
const rclcpp::QoS kKeepAll{rclcpp::KeepAll()};

/// A camera 2 m behind the net and 1 m up, looking level toward the opponent.
std::vector<rclcpp::Parameter> level_camera()
{
  return {
    {"camera", "camera_7"},
    {"lens.fx", 100.0}, {"lens.fy", 100.0}, {"lens.cx", 50.0}, {"lens.cy", 40.0},
    {"lens.distortion", std::vector<double>{0, 0, 0, 0, 0}},
    {"pose.position", std::vector<double>{-2, 0, 1}},
    {"pose.orientation", std::vector<double>{-0.5, 0.5, -0.5, 0.5}},
    {"picture_delay_s", 0.010},
    {"ball.min_red", 100}, {"ball.min_green_of_red", 0.20}, {"ball.max_green_of_red", 0.50},
    {"ball.max_blue_of_green", 0.70},
  };
}

std::vector<rclcpp::Parameter> level_camera_with(const rclcpp::Parameter & changed)
{
  auto settings = level_camera();
  for (auto & setting : settings) {
    if (setting.get_name() == changed.get_name()) {
      setting = changed;
      return settings;
    }
  }
  settings.push_back(changed);
  return settings;
}

std::shared_ptr<BallObserverNode> observer(const std::vector<rclcpp::Parameter> & settings)
{
  return std::make_shared<BallObserverNode>(
    rclcpp::NodeOptions().parameter_overrides(settings));
}

Image dark_picture(int seconds)
{
  Image image;
  image.header.stamp.sec = seconds;
  image.encoding = "rgb8";
  image.width = kWidth;
  image.height = kHeight;
  image.step = 3 * kWidth;
  image.data.assign(image.step * kHeight, 40);
  return image;
}

void draw_ball(Image & image, int cx, int cy)
{
  constexpr int kRadius = 5;
  for (int y = cy - kRadius; y <= cy + kRadius; ++y) {
    for (int x = cx - kRadius; x <= cx + kRadius; ++x) {
      if ((x - cx) * (x - cx) + (y - cy) * (y - cy) <= kRadius * kRadius) {
        std::uint8_t * pixel = &image.data[y * image.step + 3 * x];
        pixel[0] = 200;
        pixel[1] = 76;
        pixel[2] = 20;
      }
    }
  }
}

class BallObserverNodeTest : public testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  /// Publishes the pictures all at once and collects what the observer answers.
  /// The observer cannot run until the last one is out, as if it had been stalled.
  std::vector<SightLine> answers(
    const std::vector<Image> & pictures, std::size_t expected,
    const std::vector<rclcpp::Parameter> & settings = level_camera())
  {
    const auto node = observer(settings);
    const auto tester = std::make_shared<rclcpp::Node>("tester");
    std::vector<SightLine> lines;
    const auto publisher = tester->create_publisher<Image>("camera_7/image_raw", kKeepAll);
    const auto subscription = tester->create_subscription<SightLine>(
      "sight_lines", kKeepAll, [&lines](const SightLine & line) {lines.push_back(line);});

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    executor.add_node(tester);
    const auto limit = std::chrono::steady_clock::now() + 10s;
    const auto in_time = [&limit] {return std::chrono::steady_clock::now() < limit;};
    while (in_time() &&
      (publisher->get_subscription_count() < 1 || subscription->get_publisher_count() < 1))
    {
      executor.spin_some(10ms);
    }
    for (const auto & picture : pictures) {
      publisher->publish(picture);
    }
    while (in_time() && lines.size() < expected) {
      executor.spin_some(10ms);
    }
    return lines;
  }
};

TEST_F(BallObserverNodeTest, TurnsAPictureIntoASightLine)
{
  auto picture = dark_picture(7);
  draw_ball(picture, 70, 40);  // 20 pixels right of the middle.
  const auto lines = answers({picture}, 1);
  ASSERT_EQ(lines.size(), 1u);
  const auto & line = lines[0];
  EXPECT_EQ(line.status, SightLine::FOUND);
  EXPECT_EQ(line.header.frame_id, "table");
  EXPECT_EQ(line.camera, "camera_7");
  EXPECT_DOUBLE_EQ(line.origin.x, -2);
  EXPECT_DOUBLE_EQ(line.origin.y, 0);
  EXPECT_DOUBLE_EQ(line.origin.z, 1);
  // Looking along +x, the right of the picture is -y.
  const double length = std::hypot(1.0, 0.2);
  EXPECT_NEAR(line.direction.x, 1 / length, 1e-6);
  EXPECT_NEAR(line.direction.y, -0.2 / length, 1e-6);
  EXPECT_NEAR(line.direction.z, 0, 1e-6);
  EXPECT_NEAR(line.pixel_x, 70, 1e-4);
  EXPECT_NEAR(line.pixel_y, 40, 1e-4);
}

TEST_F(BallObserverNodeTest, StampsTheLineWithWhenThePictureWasTaken)
{
  const auto lines = answers({dark_picture(7)}, 1);
  ASSERT_EQ(lines.size(), 1u);
  // The camera's 10 ms delay is taken off.
  EXPECT_EQ(lines[0].header.stamp.sec, 6);
  EXPECT_EQ(lines[0].header.stamp.nanosec, 990'000'000u);
}

TEST_F(BallObserverNodeTest, AnswersPicturesWithoutOneClearBall)
{
  auto two_balls = dark_picture(2);
  draw_ball(two_balls, 30, 40);
  draw_ball(two_balls, 70, 40);
  const auto lines = answers({dark_picture(1), two_balls}, 2);
  ASSERT_EQ(lines.size(), 2u);
  EXPECT_EQ(lines[0].status, SightLine::NOT_FOUND);
  EXPECT_EQ(lines[1].status, SightLine::AMBIGUOUS);
}

TEST_F(BallObserverNodeTest, AnswersEveryPictureInOrderAfterALongStall)
{
  constexpr int kPictures = 90;  // Three seconds of one camera.
  std::vector<Image> waiting;
  for (int i = 0; i < kPictures; ++i) {
    waiting.push_back(dark_picture(i + 1));
  }
  const auto lines = answers(waiting, waiting.size());
  ASSERT_EQ(lines.size(), waiting.size());
  for (int i = 0; i < kPictures; ++i) {
    EXPECT_EQ(lines[i].header.stamp.sec, i);
  }
}

int warnings_counted = 0;

void count_warnings(
  const rcutils_log_location_t *, int severity, const char *, rcutils_time_point_value_t,
  const char *, va_list *)
{
  warnings_counted += severity == RCUTILS_LOG_SEVERITY_WARN;
}

TEST_F(BallObserverNodeTest, WarnsWhenItsAnswersAreLate)
{
  auto fresh = dark_picture(0);
  fresh.header.stamp = rclcpp::Clock().now();
  auto old = fresh;
  old.header.stamp = rclcpp::Time(fresh.header.stamp) - rclcpp::Duration(1s);

  const auto usual_output = rcutils_logging_get_output_handler();
  rcutils_logging_set_output_handler(count_warnings);
  warnings_counted = 0;
  EXPECT_EQ(answers({fresh}, 1).size(), 1u);
  EXPECT_EQ(warnings_counted, 0);
  // Once for a whole backlog, but each observer speaks for itself.
  EXPECT_EQ(answers({old, old, old}, 3).size(), 3u);
  EXPECT_EQ(warnings_counted, 1);
  EXPECT_EQ(answers({old}, 1).size(), 1u);
  EXPECT_EQ(warnings_counted, 2);
  rcutils_logging_set_output_handler(usual_output);
}

TEST_F(BallObserverNodeTest, IgnoresPicturesItCannotRead)
{
  auto cut_short = dark_picture(1);
  cut_short.data.resize(100);
  auto other_colors = dark_picture(2);
  other_colors.encoding = "bgr8";
  auto short_rows = dark_picture(3);
  short_rows.step = kWidth;
  // The good picture at the end shows that the node is still working.
  const auto lines = answers({cut_short, other_colors, short_rows, dark_picture(4)}, 1);
  ASSERT_EQ(lines.size(), 1u);
  EXPECT_EQ(lines[0].header.stamp.sec, 3);
}

TEST_F(BallObserverNodeTest, UsesTheBallColorsFromTheSettings)
{
  auto picture = dark_picture(1);
  draw_ball(picture, 50, 40);
  const auto lines = answers({picture}, 1, level_camera_with({"ball.min_red", 220}));
  ASSERT_EQ(lines.size(), 1u);
  EXPECT_EQ(lines[0].status, SightLine::NOT_FOUND);
}

TEST_F(BallObserverNodeTest, RefusesToStartWithoutGoodCalibration)
{
  EXPECT_NO_THROW(observer(level_camera()));
  for (std::size_t i = 0; i < level_camera().size(); ++i) {
    auto settings = level_camera();
    const auto name = settings[i].get_name();
    settings.erase(settings.begin() + i);
    try {
      observer(settings);
      ADD_FAILURE() << "started without " << name;
    } catch (const std::invalid_argument & error) {
      EXPECT_NE(std::string(error.what()).find(name), std::string::npos) << error.what();
    }
  }
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double infinity = std::numeric_limits<double>::infinity();
  using Numbers = std::vector<double>;
  EXPECT_THROW(observer(level_camera_with({"lens.fx", 0.0})), std::invalid_argument);
  EXPECT_THROW(
    observer(level_camera_with({"pose.position", Numbers{1, 2}})), std::invalid_argument);
  EXPECT_THROW(
    observer(level_camera_with({"pose.orientation", Numbers{0, 0, 0, 0}})), std::invalid_argument);
  EXPECT_THROW(
    observer(level_camera_with({"pose.orientation", Numbers{0, 0, 0, nan}})),
    std::invalid_argument);
  EXPECT_THROW(observer(level_camera_with({"ball.min_red", 256})), std::invalid_argument);
  for (const double bad : {nan, infinity, -infinity}) {
    SCOPED_TRACE(bad);
    for (const std::string name : {"lens.fx", "lens.fy", "lens.cx", "lens.cy", "picture_delay_s"}) {
      EXPECT_THROW(observer(level_camera_with({name, bad})), std::invalid_argument) << name;
    }
    for (std::size_t i = 0; i < 3; ++i) {
      Numbers position{-2, 0, 1};
      position[i] = bad;
      EXPECT_THROW(
        observer(level_camera_with({"pose.position", position})), std::invalid_argument);
    }
    for (std::size_t i = 0; i < 5; ++i) {
      Numbers distortion(5, 0.0);
      distortion[i] = bad;
      EXPECT_THROW(
        observer(level_camera_with({"lens.distortion", distortion})), std::invalid_argument);
    }
  }
}

}  // namespace
