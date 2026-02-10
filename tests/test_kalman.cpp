#include <iostream>
#include <cassert>

#include "block_estimation/kalman/block_pose_kf.hpp"
#include "block_estimation/common/math.hpp"

using namespace block_estimation;

static bool near(double a, double b, double eps = 1e-4)
{
  return std::abs(a - b) < eps;
}

static bool near(
  const Eigen::Vector3d & a,
  const Eigen::Vector3d & b,
  double eps = 1e-4)
{
  return (a - b).norm() < eps;
}

int main()
{
  std::cout << "[TEST] kalman filter\n";

  BlockPoseKalmanFilter kf;

  // ----------------------------------------------------------
  // Initial pose
  // ----------------------------------------------------------
  Pose p0;
  p0.position = Eigen::Vector3d(0.0, 0.0, 0.0);
  p0.orientation =
    Eigen::AngleAxisd(
      0.0, Eigen::Vector3d::UnitZ());

  kf.reset(0.0, p0);
  assert(kf.isInitialized());

  auto est0 = kf.estimate();
  assert(near(est0.mean.position, p0.position));
  assert(near(yawFromPose(est0.mean), 0.0));

  std::cout << "  ✔ initialization\n";

  // ----------------------------------------------------------
  // Vision update (static block)
  // ----------------------------------------------------------
  Pose meas = p0;
  meas.position = Eigen::Vector3d(1.0, 0.5, 0.0);
  meas.orientation =
    Eigen::AngleAxisd(
      0.2, Eigen::Vector3d::UnitZ());

  Eigen::Matrix<double,6,6> R =
    Eigen::Matrix<double,6,6>::Identity() * 1e-3;

  kf.updateVision(1.0, meas, R);

  auto est1 = kf.estimate();
  assert(near(est1.mean.position, meas.position, 1e-3));
  assert(near(yawFromPose(est1.mean), 0.2, 1e-3));

  std::cout << "  ✔ vision update\n";

  // ----------------------------------------------------------
  // Prediction without update (dropout)
  // ----------------------------------------------------------
  kf.predict(2.0);
  auto est2 = kf.estimate();

  // Should stay close (zero velocity initially)
  assert(near(est2.mean.position, est1.mean.position, 1e-3));
  assert(near(yawFromPose(est2.mean), yawFromPose(est1.mean), 1e-3));

  std::cout << "  ✔ prediction without update\n";

  // ----------------------------------------------------------
  // Moving block test
  // ----------------------------------------------------------
  kf.reset(0.0, p0);

  // Simulate motion: +1 m/s in x
  for (int i = 1; i <= 5; ++i) {
    Pose m;
    m.position = Eigen::Vector3d(
      static_cast<double>(i), 0.0, 0.0);
    m.orientation =
      Eigen::AngleAxisd(
        0.0, Eigen::Vector3d::UnitZ());

    kf.updateVision(
      static_cast<double>(i),
      m,
      R);
  }

  auto est_final = kf.estimate();

  assert(near(est_final.mean.position.x(), 5.0, 1e-2));
  assert(near(est_final.mean.position.y(), 0.0, 1e-2));
  assert(near(yawFromPose(est_final.mean), 0.0, 1e-3));

  std::cout << "  ✔ constant-velocity tracking\n";

  // ----------------------------------------------------------
  // Covariance sanity
  // ----------------------------------------------------------
  assert(est_final.covariance(0,0) > 0.0);
  assert(est_final.covariance(5,5) > 0.0);

  std::cout << "  ✔ covariance valid\n";

  std::cout << "[TEST] PASSED\n";
  return 0;
}
