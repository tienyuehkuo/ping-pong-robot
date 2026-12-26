#include "ball_observer/camera_model.hpp"

#include <cmath>
#include <stdexcept>

#include <Eigen/LU>

namespace ball_observer
{

namespace
{
constexpr int kMaxCorrections = 50;
// In units of the picture plane one metre ahead; far smaller than a pixel.
constexpr double kCloseEnough = 1e-10;
constexpr double kRotationTolerance = 1e-6;
}  // namespace

CameraModel::CameraModel(const Lens & lens, const CameraPose & pose)
: lens_(lens), pose_(pose)
{
  const Eigen::Array<double, 9, 1> lens_numbers{
    lens.fx, lens.fy, lens.cx, lens.cy, lens.k1, lens.k2, lens.p1, lens.p2, lens.k3};
  if (!lens_numbers.isFinite().all()) {
    throw std::invalid_argument("the lens calibration has a number that is not finite");
  }
  if (!pose.position.allFinite()) {
    throw std::invalid_argument("the camera position has a number that is not finite");
  }
  if (!(lens.fx > 0 && lens.fy > 0)) {
    throw std::invalid_argument("the lens zoom must be positive");
  }
  // Written so that a NaN also fails.
  const Eigen::Matrix3d & r = pose.rotation;
  const bool right_angles =
    (r.transpose() * r - Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff() < kRotationTolerance;
  // A determinant of -1 would be a mirror image, which no real camera pose is.
  if (!right_angles || r.determinant() < 0) {
    throw std::invalid_argument("the camera rotation is not a rotation matrix");
  }
}

std::optional<Eigen::Vector3d> CameraModel::direction(const Eigen::Vector2d & pixel) const
{
  // 1. Pixel to a point on the picture plane, one metre ahead of the camera.
  const Eigen::Vector2d distorted(
    (pixel.x() - lens_.cx) / lens_.fx,
    (pixel.y() - lens_.cy) / lens_.fy);

  // 2. Undo the lens distortion.
  const auto ideal = undistort(distorted);
  if (!ideal) {
    return std::nullopt;
  }

  // 3. Camera direction (right, down, forward) to table direction.
  const Eigen::Vector3d in_camera(ideal->x(), ideal->y(), 1.0);
  return (pose_.rotation * in_camera).normalized();
}

std::optional<Eigen::Vector2d> CameraModel::undistort(const Eigen::Vector2d & distorted) const
{
  // Only adding distortion has a direct formula. So guess the ideal point, work out the
  // distortion there, remove that much, and repeat until the guess stops moving.
  Eigen::Vector2d guess = distorted;
  for (int i = 0; i < kMaxCorrections; ++i) {
    const double x = guess.x(), y = guess.y();
    const double r2 = x * x + y * y;
    const double stretch = 1 + r2 * (lens_.k1 + r2 * (lens_.k2 + r2 * lens_.k3));
    const Eigen::Vector2d shift(
      2 * lens_.p1 * x * y + lens_.p2 * (r2 + 2 * x * x),
      lens_.p1 * (r2 + 2 * y * y) + 2 * lens_.p2 * x * y);

    const Eigen::Vector2d better = (distorted - shift) / stretch;
    const double moved = (better - guess).norm();
    guess = better;
    if (!std::isfinite(moved)) {
      return std::nullopt;
    }
    if (moved < kCloseEnough) {
      // The formula can also have a false solution that flips the point to the other side.
      return stretch > 0 ? std::optional(guess) : std::nullopt;
    }
  }
  return std::nullopt;
}

}  // namespace ball_observer
