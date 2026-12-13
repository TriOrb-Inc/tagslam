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

#ifndef ROS_POSE_COVARIANCE_HPP_
#define ROS_POSE_COVARIANCE_HPP_

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <optional>

namespace tagslam
{

using PoseCovariance = Eigen::Matrix<double, 6, 6, Eigen::RowMajor>;

inline PoseCovariance ros_pose_covariance(
  const Eigen::Matrix3d & map_from_body,
  const std::optional<Eigen::Matrix<double, 6, 6>> & marginal)
{
  if (marginal && marginal->allFinite()) {
    // Pose3 uses right-local [rotation, translation] increments. At the
    // reported body origin both increments rotate into the map axes.
    PoseCovariance jacobian = PoseCovariance::Zero();
    jacobian.topRightCorner<3, 3>() = map_from_body;
    jacobian.bottomLeftCorner<3, 3>() = map_from_body;
    const PoseCovariance transformed = jacobian * *marginal * jacobian.transpose();
    const PoseCovariance covariance = 0.5 * transformed + 0.5 * transformed.transpose();
    if (covariance.allFinite() && Eigen::LLT<PoseCovariance>(covariance).info() == Eigen::Success) {
      return covariance;
    }
  }
  // Provisional x/y σ = 0.5 m and yaw σ = 30°. The other axes are unestimated.
  constexpr double yaw_sigma_rad = 0.5235987755982988;
  PoseCovariance fallback = PoseCovariance::Zero();
  fallback.diagonal() << 0.25, 0.25, 1.0e6, 1.0e6, 1.0e6, yaw_sigma_rad * yaw_sigma_rad;
  return fallback;
}

}  // namespace tagslam

#endif  // ROS_POSE_COVARIANCE_HPP_
