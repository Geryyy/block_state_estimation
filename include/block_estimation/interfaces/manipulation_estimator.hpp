#pragma once

#include "block_estimation/common/types.hpp"
#include "block_estimation/common/time.hpp"

namespace block_estimation
{

/**
 * @brief Interface for manipulation-time block pose estimation
 *
 * Used when the block is being manipulated and kinematic
 * constraints dominate.
 *
 * Typical implementation: Factor graph (GTSAM).
 */
class ManipulationEstimator
{
public:
  virtual ~ManipulationEstimator() = default;

  /**
   * @brief Reset internal state / graph
   */
  virtual void reset() = 0;

  /**
   * @brief Add a vision-based block pose measurement
   *
   * @param t     Measurement timestamp
   * @param pose  Measured block pose
   * @param cov   Measurement covariance (6x6)
   */
  virtual void addVisionMeasurement(
    Timestamp t,
    const Pose & pose,
    const Eigen::Matrix<double,6,6> & cov) = 0;

  /**
   * @brief Add a kinematic constraint via FK
   *
   * The constraint enforces:
   *   T_base_block ≈ T_base_ee ∘ T_ee_block
   *
   * @param t             Timestamp
   * @param ee_pose       End-effector pose in base frame
   * @param ee_to_block   Fixed transform from EE to block
   * @param cov           Constraint covariance (6x6)
   */
  virtual void addKinematicMeasurement(
    Timestamp t,
    const Pose & ee_pose,
    const Pose & ee_to_block,
    const Eigen::Matrix<double,6,6> & cov) = 0;

  /**
   * @brief Solve the estimation problem and return best estimate
   */
  virtual Pose estimate() = 0;

  /**
   * @brief Check if graph contains enough information
   */
  virtual bool isReady() const = 0;
};

} // namespace block_estimation
