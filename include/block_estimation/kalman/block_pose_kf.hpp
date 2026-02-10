#pragma once

#include <Eigen/Dense>

#include "block_estimation/interfaces/scene_estimator.hpp"
#include "block_estimation/kalman/motion_models.hpp"
#include "block_estimation/common/math.hpp"
#include "block_estimation/common/time.hpp"

namespace block_estimation
{

/**
 * @brief Kalman filter for scene-level block pose estimation
 */
class BlockPoseKalmanFilter : public SceneEstimator
{
public:
  using Model = ConstantVelocityModel;
  using StateVec = Model::StateVec;
  using StateMat = Model::StateMat;

  BlockPoseKalmanFilter()
  {
    resetInternal();
  }

  // ----------------------------------------------------------
  // SceneEstimator interface
  // ----------------------------------------------------------

  void reset(
    Timestamp t0,
    const Pose & initial_pose) override
  {
    resetInternal();

    x_.setZero();
    x_(0) = initial_pose.position.x();
    x_(1) = initial_pose.position.y();
    x_(2) = initial_pose.position.z();
    x_(3) = yawFromPose(initial_pose);

    P_.setIdentity();
    P_ *= 1e-3;  // small initial uncertainty

    last_time_ = t0;
    initialized_ = true;
  }

  void predict(Timestamp t) override
  {
    if (!initialized_) {
      return;
    }

    double dt = deltaTime(last_time_, t);
    dt = clampDeltaTime(dt);

    // State prediction
    x_ = Model::predict(x_, dt);

    // Covariance prediction
    StateMat F = Model::jacobian(dt);
    StateMat Q = Model::processNoise(q_pos_, q_yaw_);

    P_ = F * P_ * F.transpose() + Q;

    last_time_ = t;
  }

  void updateVision(
    Timestamp t,
    const Pose & meas,
    const Eigen::Matrix<double,6,6> & R) override
  {
    if (!initialized_) {
      reset(t, meas);
      return;
    }

    predict(t);

    // Measurement vector z = [x y z yaw]
    Eigen::Matrix<double, 4, 1> z;
    z(0) = meas.position.x();
    z(1) = meas.position.y();
    z(2) = meas.position.z();
    z(3) = yawFromPose(meas);

    // Measurement model H
    Eigen::Matrix<double, 4, STATE_DIM> H =
      Eigen::Matrix<double, 4, STATE_DIM>::Zero();
    H(0, 0) = 1.0;
    H(1, 1) = 1.0;
    H(2, 2) = 1.0;
    H(3, 3) = 1.0;

    // Measurement noise (use xyz + yaw only)
    Eigen::Matrix4d Rm = Eigen::Matrix4d::Zero();
    Rm.block<3,3>(0,0) = R.block<3,3>(0,0);
    Rm(3,3) = R(5,5);

    // Innovation
    Eigen::Matrix<double, 4, 1> y = z - H * x_;

    // Innovation covariance
    Eigen::Matrix4d S = H * P_ * H.transpose() + Rm;

    // Kalman gain
    Eigen::Matrix<double, STATE_DIM, 4> K =
      P_ * H.transpose() * S.inverse();

    // State update
    x_ = x_ + K * y;

    // Covariance update
    P_ = (StateMat::Identity() - K * H) * P_;
  }

  PoseWithCovariance estimate() const override
  {
    PoseWithCovariance out;

    out.mean.position =
      Vec3(x_(0), x_(1), x_(2));
    out.mean.orientation =
      Eigen::AngleAxisd(
        x_(3), Eigen::Vector3d::UnitZ());

    // Output covariance (xyz + yaw)
    out.covariance.setZero();
    out.covariance.block<3,3>(0,0) =
      P_.block<3,3>(0,0);
    out.covariance(5,5) = P_(3,3);

    return out;
  }

  bool isInitialized() const override
  {
    return initialized_;
  }

  // ----------------------------------------------------------
  // Tuning
  // ----------------------------------------------------------

  void setProcessNoise(double q_pos, double q_yaw)
  {
    q_pos_ = q_pos;
    q_yaw_ = q_yaw;
  }

private:
  void resetInternal()
  {
    x_.setZero();
    P_.setIdentity();
    initialized_ = false;
    last_time_ = 0.0;
  }

  // Filter state
  StateVec x_;
  StateMat P_;

  // Timing
  Timestamp last_time_{0.0};
  bool initialized_{false};

  // Noise parameters
  double q_pos_{1e-4};
  double q_yaw_{1e-4};
};

} // namespace block_estimation
