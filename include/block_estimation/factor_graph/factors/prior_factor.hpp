#pragma once

#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/linear/NoiseModel.h>

#include "block_estimation/common/math.hpp"

namespace block_estimation
{

/**
 * @brief Weak prior factor to anchor the graph
 *
 * Typically used only for initial guesses / gauge fixing.
 */
inline gtsam::NonlinearFactor::shared_ptr
makePriorFactor(
  gtsam::Key key,
  const Pose & pose,
  double sigma)
{
  gtsam::Pose3 z = toGtsam(pose);

  // Isotropic noise in tangent space
  auto noise =
    gtsam::noiseModel::Isotropic::Sigma(6, sigma);

  return gtsam::PriorFactor<gtsam::Pose3>::shared_ptr(
    new gtsam::PriorFactor<gtsam::Pose3>(
      key, z, noise));
}

} // namespace block_estimation
