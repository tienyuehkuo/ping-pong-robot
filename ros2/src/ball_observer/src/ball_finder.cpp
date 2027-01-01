#include "ball_observer/ball_finder.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace ball_observer
{

BallFinder::BallFinder(const BallColor & color, const BallShape & shape)
: color_(color), shape_(shape)
{
  // Written so that a NaN also fails.
  const bool possible =
    color.min_red >= 0 && color.min_red <= 255 &&
    color.min_green_of_red >= 0 && color.min_green_of_red < color.max_green_of_red &&
    color.max_blue_of_green > 0;
  if (!possible) {
    throw std::invalid_argument("no pixel can have the ball's color with these limits");
  }
}

BallSighting BallFinder::find(const Picture & picture)
{
  if (!picture.rgb || picture.width <= 0 || picture.height <= 0 ||
    picture.bytes_per_row < 3 * static_cast<std::size_t>(picture.width))
  {
    throw std::invalid_argument("not a color picture");
  }
  mark_orange(picture);

  BallSighting sighting;
  for (int y = 0; y < height_; ++y) {
    for (int x = 0; x < width_; ++x) {
      if (!orange_[y * width_ + x]) {
        continue;
      }
      const Spot spot = take_spot(x, y);
      if (!looks_like_ball(spot)) {
        continue;
      }
      if (sighting.status == BallStatus::kFound) {
        return {BallStatus::kAmbiguous};
      }
      sighting.status = BallStatus::kFound;
      sighting.centre = {spot.sum_x / spot.pixels, spot.sum_y / spot.pixels};
      // The radius of a disc with this many pixels.
      sighting.radius = std::sqrt(spot.pixels / std::numbers::pi);
    }
  }
  return sighting;
}

void BallFinder::mark_orange(const Picture & picture)
{
  width_ = picture.width;
  height_ = picture.height;
  orange_.resize(static_cast<std::size_t>(width_) * height_);
  for (int y = 0; y < height_; ++y) {
    const std::uint8_t * pixel = picture.rgb + y * picture.bytes_per_row;
    for (int x = 0; x < width_; ++x, pixel += 3) {
      const int red = pixel[0], green = pixel[1], blue = pixel[2];
      orange_[y * width_ + x] =
        red >= color_.min_red &&
        green >= color_.min_green_of_red * red &&
        green <= color_.max_green_of_red * red &&
        blue <= color_.max_blue_of_green * green;
    }
  }
}

/// Collects all orange pixels that touch this one, directly or through others.
BallFinder::Spot BallFinder::take_spot(int x, int y)
{
  Spot spot;
  spot.left = spot.right = x;
  spot.top = spot.bottom = y;

  // A pixel is unmarked as it is listed, so each is visited once and this always ends.
  orange_[y * width_ + x] = 0;
  to_visit_.assign(1, y * width_ + x);
  while (!to_visit_.empty()) {
    const int px = to_visit_.back() % width_, py = to_visit_.back() / width_;
    to_visit_.pop_back();

    ++spot.pixels;
    spot.sum_x += px;
    spot.sum_y += py;
    spot.left = std::min(spot.left, px);
    spot.right = std::max(spot.right, px);
    spot.top = std::min(spot.top, py);
    spot.bottom = std::max(spot.bottom, py);

    for (int ny = std::max(py - 1, 0); ny <= std::min(py + 1, height_ - 1); ++ny) {
      for (int nx = std::max(px - 1, 0); nx <= std::min(px + 1, width_ - 1); ++nx) {
        const int neighbour = ny * width_ + nx;
        if (orange_[neighbour]) {
          orange_[neighbour] = 0;
          to_visit_.push_back(neighbour);
        }
      }
    }
  }
  return spot;
}

bool BallFinder::looks_like_ball(const Spot & spot) const
{
  const int wide = spot.right - spot.left + 1, high = spot.bottom - spot.top + 1;
  // A ball cut off by the picture's edge would seem to have its centre in the wrong place.
  const bool whole =
    spot.left > 0 && spot.top > 0 && spot.right < width_ - 1 && spot.bottom < height_ - 1;
  return whole &&
         spot.pixels >= shape_.min_pixels &&
         std::max(wide, high) <= shape_.max_stretch * std::min(wide, high) &&
         spot.pixels >= shape_.min_box_fill * wide * high;
}

}  // namespace ball_observer
