#include <algorithm>
#include <array>
#include <cstdint>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "ball_observer/ball_finder.hpp"

using ball_observer::BallColor;
using ball_observer::BallFinder;
using ball_observer::BallSighting;
using ball_observer::BallStatus;
using ball_observer::Picture;
using Eigen::Vector2d;

namespace
{

using Color = std::array<std::uint8_t, 3>;
/// The limits for the Gazebo cameras, as in cameras.yaml.
constexpr BallColor kBallColor{
  .min_red = 100, .min_green_of_red = 0.20, .max_green_of_red = 0.50, .max_blue_of_green = 0.70};
constexpr Color kOrange{200, 76, 20};
constexpr Color kDimOrange{110, 42, 11};
constexpr Color kArmYellow{200, 120, 0};
constexpr Color kRacketRed{200, 30, 45};

/// A picture to draw on, starting out dark grey.
struct Canvas
{
  int width, height;
  std::vector<std::uint8_t> bytes;

  Canvas(int w, int h)
  : width(w), height(h), bytes(3 * w * h, 40) {}

  void paint(int x, int y, const Color & color)
  {
    std::copy(color.begin(), color.end(), bytes.begin() + 3 * (y * width + x));
  }

  void rectangle(int left, int top, int w, int h, const Color & color)
  {
    for (int y = top; y < top + h; ++y) {
      for (int x = left; x < left + w; ++x) {
        paint(x, y, color);
      }
    }
  }

  void disc(int cx, int cy, int radius, const Color & color)
  {
    for (int y = std::max(0, cy - radius); y <= std::min(height - 1, cy + radius); ++y) {
      for (int x = std::max(0, cx - radius); x <= std::min(width - 1, cx + radius); ++x) {
        if ((x - cx) * (x - cx) + (y - cy) * (y - cy) <= radius * radius) {
          paint(x, y, color);
        }
      }
    }
  }

  Picture picture() const {return {bytes.data(), width, height, 3 * std::size_t(width)};}
};

/// A close-up cut from a picture taken by one of the Gazebo robots' cameras.
Canvas close_up(const std::string & name)
{
  std::ifstream file(PICTURES + name + ".ppm", std::ios::binary);
  std::string format;
  int width = 0, height = 0, brightest = 0;
  file >> format >> width >> height >> brightest;
  file.get();
  Canvas canvas(width, height);
  file.read(reinterpret_cast<char *>(canvas.bytes.data()), canvas.bytes.size());
  EXPECT_TRUE(file && format == "P6") << "cannot read " << name;
  return canvas;
}

BallStatus status_of(const Canvas & canvas)
{
  return BallFinder(kBallColor).find(canvas.picture()).status;
}

void expect_found(const BallSighting & ball, const Vector2d & centre, double tolerance)
{
  ASSERT_EQ(ball.status, BallStatus::kFound);
  EXPECT_LT((ball.centre - centre).norm(), tolerance) << "found at " << ball.centre.transpose();
}

}  // namespace

TEST(BallFinder, FindsTheCentreAndSizeOfADisc)
{
  Canvas canvas(80, 60);
  canvas.disc(30, 25, 6, kOrange);
  const BallSighting ball = BallFinder(kBallColor).find(canvas.picture());
  expect_found(ball, {30, 25}, 1e-9);
  EXPECT_NEAR(ball.radius, 6, 0.2);
}

TEST(BallFinder, ColorDoesNotDependOnBrightness)
{
  Canvas canvas(80, 60);
  canvas.disc(30, 25, 6, kDimOrange);
  EXPECT_EQ(status_of(canvas), BallStatus::kFound);
}

TEST(BallFinder, IgnoresTheArmAndRacketColors)
{
  Canvas canvas(80, 60);
  EXPECT_EQ(status_of(canvas), BallStatus::kNotFound);
  canvas.disc(20, 25, 6, kArmYellow);
  canvas.disc(50, 25, 6, kRacketRed);
  EXPECT_EQ(status_of(canvas), BallStatus::kNotFound);
}

TEST(BallFinder, IgnoresOrangeThingsThatAreNotRound)
{
  Canvas canvas(80, 60);
  canvas.rectangle(10, 10, 30, 4, kOrange);  // A long strip.
  canvas.rectangle(60, 10, 1, 3, kOrange);   // Too few pixels to have a shape.
  for (int i = 0; i < 20; ++i) {
    canvas.rectangle(20 + i, 30 + i, 2, 1, kOrange);  // A thin diagonal line.
  }
  EXPECT_EQ(status_of(canvas), BallStatus::kNotFound);
  canvas.disc(65, 40, 5, kOrange);
  expect_found(BallFinder(kBallColor).find(canvas.picture()), {65, 40}, 1e-9);
}

TEST(BallFinder, TwoBallsAreAmbiguous)
{
  Canvas canvas(80, 60);
  canvas.disc(20, 25, 6, kOrange);
  canvas.disc(50, 25, 6, kOrange);
  EXPECT_EQ(status_of(canvas), BallStatus::kAmbiguous);
}

TEST(BallFinder, GivesNoAnswerForABallCutOffByTheEdge)
{
  for (const int x : {3, 76}) {
    Canvas canvas(80, 60);
    canvas.disc(x, 25, 6, kOrange);
    EXPECT_EQ(status_of(canvas), BallStatus::kNotFound);
  }
}

TEST(BallFinder, RemembersNothingFromEarlierPictures)
{
  Canvas big(80, 60), small(40, 30), empty(80, 60);
  big.disc(60, 45, 6, kOrange);
  small.disc(10, 12, 4, kOrange);
  BallFinder finder(kBallColor);
  expect_found(finder.find(big.picture()), {60, 45}, 1e-9);
  expect_found(finder.find(small.picture()), {10, 12}, 1e-9);
  EXPECT_EQ(finder.find(empty.picture()).status, BallStatus::kNotFound);
}

TEST(BallFinder, SkipsPaddingAtTheEndOfRows)
{
  Canvas canvas(80, 60);
  canvas.disc(30, 25, 6, kOrange);
  Picture left_part = canvas.picture();
  left_part.width = 50;  // The rest of each row now counts as padding.
  expect_found(BallFinder(kBallColor).find(left_part), {30, 25}, 1e-9);
}

TEST(BallFinder, HandlesAPictureThatIsAllOrange)
{
  Canvas canvas(640, 480);
  canvas.rectangle(0, 0, 640, 480, kOrange);
  EXPECT_EQ(status_of(canvas), BallStatus::kNotFound);
}

TEST(BallFinder, RejectsSomethingThatIsNotAPicture)
{
  Canvas canvas(80, 60);
  Picture broken = canvas.picture();
  broken.bytes_per_row = 80;  // One byte per pixel, so not color.
  EXPECT_THROW(BallFinder(kBallColor).find(broken), std::invalid_argument);
}

TEST(BallFinder, FindsABallOfAnotherColorWithItsOwnLimits)
{
  Canvas canvas(80, 60);
  canvas.disc(20, 25, 6, kArmYellow);
  canvas.disc(50, 25, 6, kOrange);
  const BallColor yellow{
    .min_red = 100, .min_green_of_red = 0.55, .max_green_of_red = 0.65, .max_blue_of_green = 0.1};
  expect_found(BallFinder(yellow).find(canvas.picture()), {20, 25}, 1e-9);
}

TEST(BallFinder, RejectsLimitsThatNoPixelCanMeet)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (const BallColor & color : {
      BallColor{256, 0.2, 0.5, 0.7}, BallColor{0, 0.2, 0.5, 0.7}, BallColor{100, 0.5, 0.2, 0.7},
      BallColor{100, 0.2, 0.5, -0.1}, BallColor{100, nan, 0.5, 0.7}, BallColor{100, 0.2, nan, 0.7},
      BallColor{100, 0.2, 0.5, nan},
      BallColor{100, 3.0, 4.0, 0.7},         // Green would have to be at least 300.
      BallColor{255, 0.5001, 0.5002, 0.7}})  // No whole number lies between 127.53 and 127.55.
  {
    EXPECT_THROW(BallFinder{color}, std::invalid_argument)
      << color.min_red << ", " << color.min_green_of_red << ", " << color.max_green_of_red << ", "
      << color.max_blue_of_green;
  }
  // Only one red and green fit, and that is enough.
  EXPECT_NO_THROW((BallFinder{BallColor{255, 0.5019, 0.5020, 0.7}}));
}

// The true centres come from the simulator, which knows where the ball was.
TEST(BallFinder, FindsTheBallInGazeboPictures)
{
  const std::vector<std::pair<std::string, Vector2d>> true_centres = {
    {"ball_against_arm", {50.32, 44.50}},
    {"ball_by_red_racket", {50.32, 44.24}},
    {"ball_far", {50.69, 44.21}},
    {"ball_near", {50.12, 44.42}},
  };
  for (const auto & [name, centre] : true_centres) {
    SCOPED_TRACE(name);
    expect_found(BallFinder(kBallColor).find(close_up(name).picture()), centre, 0.5);
  }
}

TEST(BallFinder, GivesNoAnswerWhenTheBallIsHiddenOrGone)
{
  EXPECT_EQ(status_of(close_up("arm_only")), BallStatus::kNotFound);
  // The racket's handle covers the middle, so no centre could be trusted.
  EXPECT_EQ(status_of(close_up("ball_half_hidden")), BallStatus::kNotFound);
}
