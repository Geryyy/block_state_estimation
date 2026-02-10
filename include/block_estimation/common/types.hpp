#pragma once

#include <Eigen/Dense>

namespace block_estimation
{

using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;

/**
 * @brief Rigid body pose (SE(3))
 */
struct Pose
{
  Vec3 position = Vec3::Zero();
  Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
};

/**
 * @brief Pose with associated covariance (6x6, xyz + rpy)
 */
struct PoseWithCovariance
{
  Pose mean;
  Eigen::Matrix<double, 6, 6> covariance =
    Eigen::Matrix<double, 6, 6>::Identity();
};

} // namespace block_estimation
