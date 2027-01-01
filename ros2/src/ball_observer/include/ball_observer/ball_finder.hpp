#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include <Eigen/Core>

namespace ball_observer
{

/// A color picture that belongs to someone else: rows of red, green, blue bytes.
struct Picture
{
  const std::uint8_t * rgb;
  int width, height;
  std::size_t bytes_per_row;
};

/// Which pixels have the ball's color. This depends on the ball, the light and the camera, so
/// there are no usual values.
struct BallColor
{
  int min_red;  // 1 to 255. Darker pixels have no reliable color.
  // Shares of another color stay the same when the light gets brighter or dimmer.
  double min_green_of_red;   // Below this is red, like a racket.
  double max_green_of_red;   // Above this is yellow.
  double max_blue_of_green;  // Above this is pale or grey.
};

/// Which spots of that color have the ball's shape.
struct BallShape
{
  int min_pixels = 4;          // Smaller spots have no measurable shape.
  double max_stretch = 1.8;    // Longest side of the spot's box over its shortest.
  double min_box_fill = 0.45;  // Share of the box that is orange. A full disc has 0.79.
};

enum class BallStatus { kNotFound, kFound, kAmbiguous };

struct BallSighting
{
  BallStatus status = BallStatus::kNotFound;
  // Set only when the ball was found. Whole numbers are pixel centres; (0, 0) is top left.
  Eigen::Vector2d centre = Eigen::Vector2d::Zero();
  double radius = 0;
};

/// Finds the one round orange spot in a picture. Remembers nothing between pictures.
class BallFinder
{
public:
  /// Throws std::invalid_argument if min_red is below 1 or no pixel could ever have this color.
  explicit BallFinder(const BallColor & color, const BallShape & shape = {});

  BallSighting find(const Picture & picture);

private:
  struct Spot
  {
    int pixels = 0;
    int left, right, top, bottom;
    double sum_x = 0, sum_y = 0;
  };

  void mark_orange(const Picture & picture);
  Spot take_spot(int x, int y);
  bool looks_like_ball(const Spot & spot) const;

  BallColor color_;
  BallShape shape_;
  int width_ = 0, height_ = 0;
  // Kept between pictures only to avoid asking for memory each time.
  std::vector<std::uint8_t> orange_;
  std::vector<int> to_visit_;
};

}  // namespace ball_observer
