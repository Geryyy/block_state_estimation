#pragma once

#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/linear/NoiseModel.h>

#include "block_estimation/common/math.hpp"

namespace block_estimation
{

/**
 * @brief Vision-based pose measurement factor
 *
 * Models:
 *   X ≈ Z_vision
 */
inline gtsam::NonlinearFactor::shared_ptr
makeVisionFactor(
  gtsam::Key key,
  const Pose & meas,
  const Eigen::Matrix<double,6,6> & cov)
{
  // Convert measurement
  gtsam::Pose3 z = toGtsam(meas);

  // Noise model from covariance
  auto noise =
    gtsam::noiseModel::Gaussian::Covariance(cov);

  return gtsam::PriorFactor<gtsam::Pose3>::shared_ptr(
    new gtsam::PriorFactor<gtsam::Pose3>(
      key, z, noise));
}

} // namespace block_estimation
