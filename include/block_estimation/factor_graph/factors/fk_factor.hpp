#pragma once

#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/linear/NoiseModel.h>

#include "block_estimation/common/math.hpp"

namespace block_estimation
{

/**
 * @brief Forward-kinematics constraint factor
 *
 * Enforces:
 *   X ≈ T_base_ee ∘ T_ee_block
 */
inline gtsam::NonlinearFactor::shared_ptr
makeFKFactor(
  gtsam::Key key,
  const Pose & ee_pose,
  const Pose & ee_to_block,
  const Eigen::Matrix<double,6,6> & cov)
{
  // Compose FK measurement
  Pose block_pose = compose(ee_pose, ee_to_block);
  gtsam::Pose3 z = toGtsam(block_pose);

  // Noise model
  auto noise =
    gtsam::noiseModel::Gaussian::Covariance(cov);

  return gtsam::PriorFactor<gtsam::Pose3>::shared_ptr(
    new gtsam::PriorFactor<gtsam::Pose3>(
      key, z, noise));
}

} // namespace block_estimation
