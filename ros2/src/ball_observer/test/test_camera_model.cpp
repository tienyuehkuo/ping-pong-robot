#include <cmath>
#include <limits>
#include <stdexcept>

#include <gtest/gtest.h>
#include <Eigen/Geometry>

#include "ball_observer/camera_model.hpp"

using ball_observer::CameraModel;
using ball_observer::CameraPose;
using ball_observer::Lens;
using Eigen::Vector2d;
using Eigen::Vector3d;

namespace
{

const Lens kPlainLens{600, 600, 320, 240};
const Lens kBentLens{600, 610, 322, 238, -0.25, 0.08, 0.001, -0.002, 0.0};

/// Behind the robot's end of the table, level, looking straight at the opponent.
CameraPose level_pose()
{
  CameraPose pose;
  pose.position = Vector3d(-2.25, 0.6, 0.85);
  pose.rotation.col(0) = Vector3d(0, -1, 0);  // The camera's right is the table's -y.
  pose.rotation.col(1) = Vector3d(0, 0, -1);  // Its down is the table's -z.
  pose.rotation.col(2) = Vector3d(1, 0, 0);   // Its forward is the table's x.
  return pose;
}

/// The same camera turned and tipped down toward the table.
CameraPose tilted_pose()
{
  CameraPose pose = level_pose();
  pose.rotation = Eigen::AngleAxisd(-0.25, Vector3d::UnitZ()) *
    Eigen::AngleAxisd(0.25, Vector3d::UnitY()) * pose.rotation;
  return pose;
}

/// Where a point in the table frame appears in the picture: the camera model run forward.
Vector2d pixel_of(const Vector3d & point, const Lens & lens, const CameraPose & pose)
{
  const Vector3d seen = pose.rotation.transpose() * (point - pose.position);
  const double x = seen.x() / seen.z(), y = seen.y() / seen.z();
  const double r2 = x * x + y * y;
  const double radial = 1 + lens.k1 * r2 + lens.k2 * r2 * r2 + lens.k3 * r2 * r2 * r2;
  return {
    lens.fx * (x * radial + 2 * lens.p1 * x * y + lens.p2 * (r2 + 2 * x * x)) + lens.cx,
    lens.fy * (y * radial + lens.p1 * (r2 + 2 * y * y) + 2 * lens.p2 * x * y) + lens.cy};
}

void expect_near(const Vector3d & actual, const Vector3d & expected, double tolerance = 1e-9)
{
  EXPECT_LT((actual - expected).norm(), tolerance)
    << "got " << actual.transpose() << ", expected " << expected.transpose();
}

}  // namespace

TEST(CameraModel, CentrePixelPointsWhereTheCameraPoints)
{
  const CameraModel camera(kPlainLens, level_pose());
  expect_near(camera.position(), {-2.25, 0.6, 0.85});
  expect_near(camera.direction({320, 240}).value(), {1, 0, 0});
}

TEST(CameraModel, PixelsRightAndDownPointRightAndDown)
{
  const CameraModel camera(kPlainLens, level_pose());
  // 60 pixels at a zoom of 600 is 0.1 m sideways for every metre ahead.
  expect_near(camera.direction({380, 240}).value(), Vector3d(1, -0.1, 0).normalized());
  expect_near(camera.direction({320, 300}).value(), Vector3d(1, 0, -0.1).normalized());
}

TEST(CameraModel, SightLinePassesThroughThePointThatWasSeen)
{
  for (const Lens & lens : {kPlainLens, kBentLens}) {
    const CameraModel camera(lens, tilted_pose());
    for (const double x : {-1.2, 0.0, 1.3}) {
      for (const double y : {-0.4, 0.2}) {
        for (const double z : {0.02, 0.5}) {
          const Vector3d ball(x, y, z);
          const auto direction = camera.direction(pixel_of(ball, lens, tilted_pose()));
          ASSERT_TRUE(direction.has_value());
          EXPECT_NEAR(direction->norm(), 1.0, 1e-12);
          expect_near(*direction, (ball - camera.position()).normalized());
        }
      }
    }
  }
}

TEST(CameraModel, GivesNoDirectionWhereDistortionCannotBeUndone)
{
  Lens lens = kPlainLens;
  lens.k1 = -0.5;  // Bends so strongly that nothing real can land far from the centre.
  const CameraModel camera(lens, level_pose());
  EXPECT_TRUE(camera.direction({330, 250}).has_value());
  EXPECT_FALSE(camera.direction({1500, 240}).has_value());
  EXPECT_FALSE(camera.direction({std::nan(""), 240}).has_value());
}

TEST(CameraModel, NeverAnswersWithTheOppositeSideOfThePicture)
{
  // This formula also has a solution at x = -2, where the lens would flip the picture over.
  Lens lens = kPlainLens;
  lens.k1 = -0.5;
  const CameraModel camera(lens, level_pose());
  EXPECT_FALSE(camera.direction({320 + 600 * 2.0, 240}).has_value());
  for (int i = 0; i < 100000; ++i) {
    ASSERT_FALSE(camera.direction({1500 + i * 1e-3, 240}).has_value()) << "at step " << i;
  }
}

TEST(CameraModel, RejectsCalibrationsThatCannotBeRight)
{
  Lens no_zoom = kPlainLens;
  no_zoom.fx = 0;
  EXPECT_THROW(CameraModel(no_zoom, level_pose()), std::invalid_argument);

  CameraPose stretched = level_pose();
  stretched.rotation *= 1.1;
  EXPECT_THROW(CameraModel(kPlainLens, stretched), std::invalid_argument);

  CameraPose mirrored = level_pose();
  mirrored.rotation.col(0) *= -1;
  EXPECT_THROW(CameraModel(kPlainLens, mirrored), std::invalid_argument);
}

TEST(CameraModel, RejectsNumbersThatAreNotFinite)
{
  constexpr double kInfinity = std::numeric_limits<double>::infinity();
  for (const double bad : {std::numeric_limits<double>::quiet_NaN(), kInfinity, -kInfinity}) {
    SCOPED_TRACE(bad);
    for (const auto field : {
        &Lens::fx, &Lens::fy, &Lens::cx, &Lens::cy,
        &Lens::k1, &Lens::k2, &Lens::p1, &Lens::p2, &Lens::k3})
    {
      Lens lens = kPlainLens;
      lens.*field = bad;
      EXPECT_THROW(CameraModel(lens, level_pose()), std::invalid_argument);
    }
    for (int axis = 0; axis < 3; ++axis) {
      CameraPose lost = level_pose();
      lost.position[axis] = bad;
      EXPECT_THROW(CameraModel(kPlainLens, lost), std::invalid_argument);
    }
  }
}
