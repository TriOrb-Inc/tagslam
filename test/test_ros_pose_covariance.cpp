// Copyright 2026 TriOrb Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gtest/gtest.h>

#include <limits>

#include "ros_pose_covariance.hpp"

namespace
{
using Matrix6d = Eigen::Matrix<double, 6, 6>;
using tagslam::ros_pose_covariance;

TEST(RosPoseCovariance, RotatesAndReordersAllAxesIncludingCrossTerms)
{
  Matrix6d marginal = Matrix6d::Zero();
  marginal.diagonal() << 1, 2, 3, 4, 5, 6;
  marginal(2, 3) = marginal(3, 2) = 0.5;
  marginal(2, 4) = marginal(4, 2) = -0.25;
  marginal(3, 4) = marginal(4, 3) = 0.4;
  Eigen::Matrix3d rotation;
  rotation << 0, -1, 0, 1, 0, 0, 0, 0, 1;
  const auto covariance = ros_pose_covariance(rotation, marginal);

  Eigen::Matrix<double, 6, 1> expected_variances;
  expected_variances << 5, 4, 6, 2, 1, 3;
  EXPECT_EQ(covariance.diagonal(), expected_variances);
  EXPECT_DOUBLE_EQ(covariance(0, 1), -0.4);
  EXPECT_DOUBLE_EQ(covariance(0, 5), 0.25);
  EXPECT_DOUBLE_EQ(covariance(1, 5), 0.5);
  EXPECT_EQ(covariance, covariance.transpose());
  EXPECT_DOUBLE_EQ(covariance.data()[11], 0.5);
}

TEST(RosPoseCovariance, TransformsLocalPitchUncertaintyIntoMapYawForTiltedBody)
{
  Matrix6d marginal = Matrix6d::Identity();
  marginal(1, 1) = 2;
  marginal(2, 2) = 4;
  marginal(1, 3) = marginal(3, 1) = 0.25;
  Eigen::Matrix3d rotation;
  rotation << 1, 0, 0, 0, 0, -1, 0, 1, 0;
  const auto covariance = ros_pose_covariance(rotation, marginal);

  EXPECT_DOUBLE_EQ(covariance(5, 5), 2.0);
  EXPECT_DOUBLE_EQ(covariance(4, 4), 4.0);
  EXPECT_DOUBLE_EQ(covariance(0, 5), 0.25);
}

TEST(RosPoseCovariance, UsesFiniteFallbackForMissingOrInvalidMarginal)
{
  const auto fallback = ros_pose_covariance(Eigen::Matrix3d::Identity(), std::nullopt);
  EXPECT_DOUBLE_EQ(fallback(0, 0), 0.25);
  EXPECT_DOUBLE_EQ(fallback(1, 1), 0.25);
  EXPECT_NEAR(fallback(5, 5), 0.2741556778, 1.0e-10);
  EXPECT_GT(fallback(2, 2), 1.0e5);
  EXPECT_TRUE(fallback.allFinite());

  Matrix6d marginal = Matrix6d::Identity();
  marginal(3, 4) = marginal(4, 3) = 2;
  EXPECT_EQ(ros_pose_covariance(Eigen::Matrix3d::Identity(), marginal), fallback);
  marginal(0, 0) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(ros_pose_covariance(Eigen::Matrix3d::Identity(), marginal), fallback);
}
}  // namespace
