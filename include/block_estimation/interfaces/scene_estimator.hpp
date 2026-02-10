#pragma once

#include "block_estimation/common/types.hpp"
#include "block_estimation/common/time.hpp"

namespace block_estimation
{

/**
 * @brief Interface for scene-level block pose estimation
 *
 * Used when blocks are static or quasi-static in the scene.
 * Typical implementation: Kalman Filter.
 */
class SceneEstimator
{
public:
  virtual ~SceneEstimator() = default;

  /**
   * @brief Reset estimator with an initial pose
   */
  virtual void reset(
    Timestamp t0,
    const Pose & initial_pose) = 0;

  /**
   * @brief Predict state forward to time t
   */
  virtual void predict(Timestamp t) = 0;

  /**
   * @brief Update estimator with a vision measurement
   *
   * @param t     Measurement timestamp
   * @param meas  Measured block pose
   * @param R     Measurement covariance (6x6)
   */
  virtual void updateVision(
    Timestamp t,
    const Pose & meas,
    const Eigen::Matrix<double,6,6> & R) = 0;

  /**
   * @brief Get current estimate
   */
  virtual PoseWithCovariance estimate() const = 0;

  /**
   * @brief Check if estimator has been initialized
   */
  virtual bool isInitialized() const = 0;
};

} // namespace block_estimation
