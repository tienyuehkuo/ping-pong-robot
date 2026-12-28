#pragma once

#include <gtest/gtest.h>
#include <Eigen/Core>

inline void expect_near(
  const Eigen::Vector3d & actual, const Eigen::Vector3d & expected, double tolerance = 1e-9)
{
  EXPECT_LT((actual - expected).norm(), tolerance)
    << "actual " << actual.transpose() << ", expected " << expected.transpose();
}
