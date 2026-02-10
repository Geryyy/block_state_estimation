#include <iostream>
#include <random>

#include "block_estimation/kalman/block_pose_kf.hpp"
#include "block_estimation/common/math.hpp"

using namespace block_estimation;

int main()
{
  std::cout << "[EXAMPLE] scene tracking (Kalman filter)\n";

  BlockPoseKalmanFilter kf;

  // ----------------------------------------------------------
  // Initial pose
  // ----------------------------------------------------------
  Pose init;
  init.position = Eigen::Vector3d(0.0, 0.0, 0.0);
  init.orientation =
    Eigen::AngleAxisd(0.0, Eigen::Vector3d::UnitZ());

  kf.reset(0.0, init);

  // Measurement covariance (vision)
  Eigen::Matrix<double,6,6> R =
    Eigen::Matrix<double,6,6>::Identity() * 5e-3;

  // Random noise
  std::default_random_engine rng(42);
  std::normal_distribution<double> noise(0.0, 0.05);

  // ----------------------------------------------------------
  // Simulated loop
  // ----------------------------------------------------------
  for (int i = 1; i <= 20; ++i) {

    double t = static_cast<double>(i);

    // Ground truth motion: constant velocity
    Pose gt;
    gt.position =
      Eigen::Vector3d(0.2 * t, 0.0, 0.0);
    gt.orientation =
      Eigen::AngleAxisd(
        0.1, Eigen::Vector3d::UnitZ());

    // Simulated vision measurement
    Pose meas = gt;
    meas.position.x() += noise(rng);
    meas.position.y() += noise(rng);

    // Drop vision every 5th frame
    if (i % 5 != 0) {
      kf.updateVision(t, meas, R);
      std::cout << "t=" << t << " vision update\n";
    } else {
      kf.predict(t);
      std::cout << "t=" << t << " prediction only\n";
    }

    auto est = kf.estimate();

    std::cout
      << "  est pos = "
      << est.mean.position.transpose()
      << "  yaw = "
      << yawFromPose(est.mean)
      << "\n";
  }

  std::cout << "[EXAMPLE] done\n";
  return 0;
}
