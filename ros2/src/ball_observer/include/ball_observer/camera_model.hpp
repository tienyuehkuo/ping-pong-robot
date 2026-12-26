#pragma once

#include <optional>

#include <Eigen/Core>

namespace ball_observer
{

/// How a lens maps directions to pixels, found by calibrating with a checkerboard.
struct Lens
{
  // Zoom and picture centre, in pixels.
  double fx, fy;
  double cx, cy;
  // Distortion, as OpenCV defines it: k bends lines radially, p comes from a tilted lens.
  double k1 = 0, k2 = 0, p1 = 0, p2 = 0, k3 = 0;
};

/// Where a camera is and which way it looks, in the table frame.
struct CameraPose
{
  Eigen::Vector3d position;  // metres
  // The columns are the camera's right, down and forward directions.
  Eigen::Matrix3d rotation;
};

/// Turns a pixel into the direction the camera saw it in. Knows nothing about balls or ROS.
class CameraModel
{
public:
  /// Throws std::invalid_argument if the calibration cannot be right.
  CameraModel(const Lens & lens, const CameraPose & pose);

  /// Where every sight line of this camera starts, in the table frame.
  const Eigen::Vector3d & position() const {return pose_.position;}

  /// The direction from the camera through a pixel: table frame, length 1.
  /// Empty if the lens distortion cannot be undone at this pixel.
  std::optional<Eigen::Vector3d> direction(const Eigen::Vector2d & pixel) const;

private:
  std::optional<Eigen::Vector2d> undistort(const Eigen::Vector2d & distorted) const;

  Lens lens_;
  CameraPose pose_;
};

}  // namespace ball_observer
