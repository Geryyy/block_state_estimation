#include <iostream>

#include "block_estimation/factor_graph/block_factor_graph.hpp"
#include "block_estimation/common/math.hpp"

using namespace block_estimation;

int main()
{
  std::cout << "[EXAMPLE] manipulation tracking (factor graph)\n";

  BlockFactorGraph graph;

  // ----------------------------------------------------------
  // Ground truth
  // ----------------------------------------------------------
  Pose gt_block;
  gt_block.position = Eigen::Vector3d(1.0, 0.5, 0.2);
  gt_block.orientation =
    Eigen::AngleAxisd(
      0.4, Eigen::Vector3d::UnitZ());

  // End-effector pose (from FK)
  Pose ee_pose;
  ee_pose.position = Eigen::Vector3d(0.8, 0.5, 0.2);
  ee_pose.orientation =
    Eigen::AngleAxisd(
      0.4, Eigen::Vector3d::UnitZ());

  // Fixed grasp offset
  Pose ee_to_block;
  ee_to_block.position = Eigen::Vector3d(0.2, 0.0, 0.0);
  ee_to_block.orientation =
    Eigen::Quaterniond::Identity();

  // Covariances
  Eigen::Matrix<double,6,6> cov_fk =
    Eigen::Matrix<double,6,6>::Identity() * 1e-4;

  Eigen::Matrix<double,6,6> cov_vision =
    Eigen::Matrix<double,6,6>::Identity() * 1e-2;

  // ----------------------------------------------------------
  // Add measurements
  // ----------------------------------------------------------
  double t = 0.0;

  // Noisy vision
  Pose vision_meas = gt_block;
  vision_meas.position +=
    Eigen::Vector3d(0.05, -0.03, 0.0);

  graph.addVisionMeasurement(
    t, vision_meas, cov_vision);

  // Strong FK constraint
  graph.addKinematicMeasurement(
    t, ee_pose, ee_to_block, cov_fk);

  // ----------------------------------------------------------
  // Solve
  // ----------------------------------------------------------
  if (!graph.isReady()) {
    std::cerr << "graph not ready\n";
    return 1;
  }

  Pose est = graph.estimate();

  std::cout
    << "estimated position = "
    << est.position.transpose() << "\n";

  std::cout
    << "estimated yaw = "
    << yawFromPose(est) << "\n";

  std::cout << "[EXAMPLE] done\n";
  return 0;
}
