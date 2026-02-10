#pragma once

#include <Eigen/Dense>

namespace block_estimation
{

// State dimension
static constexpr int STATE_DIM = 8;

/**
 * @brief Constant-velocity motion model for block pose
 *
 * State:
 *   [x y z yaw vx vy vz yaw_rate]
 */
struct ConstantVelocityModel
{
  using StateVec = Eigen::Matrix<double, STATE_DIM, 1>;
  using StateMat = Eigen::Matrix<double, STATE_DIM, STATE_DIM>;

  /**
   * @brief Propagate state forward by dt
   */
  static StateVec predict(
    const StateVec & x,
    double dt)
  {
    StateVec xp = x;

    // position
    xp(0) += x(4) * dt;
    xp(1) += x(5) * dt;
    xp(2) += x(6) * dt;

    // yaw
    xp(3) += x(7) * dt;

    // velocities unchanged
    return xp;
  }

  /**
   * @brief State transition Jacobian
   */
  static StateMat jacobian(double dt)
  {
    StateMat F = StateMat::Identity();

    F(0, 4) = dt;
    F(1, 5) = dt;
    F(2, 6) = dt;
    F(3, 7) = dt;

    return F;
  }

  /**
   * @brief Process noise covariance
   *
   * @param q_pos  Position noise
   * @param q_yaw  Yaw noise
   */
  static StateMat processNoise(
    double q_pos,
    double q_yaw)
  {
    StateMat Q = StateMat::Zero();

    Q(0, 0) = q_pos;
    Q(1, 1) = q_pos;
    Q(2, 2) = q_pos;
    Q(3, 3) = q_yaw;

    Q(4, 4) = q_pos;
    Q(5, 5) = q_pos;
    Q(6, 6) = q_pos;
    Q(7, 7) = q_yaw;

    return Q;
  }
};

} // namespace block_estimation
