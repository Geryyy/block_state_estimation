#include <iostream>
#include <cassert>

#include "block_estimation/factor_graph/block_factor_graph.hpp"
#include "block_estimation/common/math.hpp"

using namespace block_estimation;

static bool near(
  const Eigen::Vector3d & a,
  const Eigen::Vector3d & b,
  double eps = 1e-4)
{
  return (a - b).norm() < eps;
}

int main()
{
  std::cout << "[TEST] factor graph\n";

  BlockFactorGraph graph;

  // ----------------------------------------------------------
  // Ground truth
  // ----------------------------------------------------------
  Pose gt;
  gt.position = Eigen::Vector3d(1.0, 2.0, 0.5);
  gt.orientation =
    Eigen::AngleAxisd(
      0.3, Eigen::Vector3d::UnitZ());

  Eigen::Matrix<double,6,6> cov =
    Eigen::Matrix<double,6,6>::Identity() * 1e-4;

  // ----------------------------------------------------------
  // Test 1: vision-only
  // ----------------------------------------------------------
  graph.reset();
  graph.addVisionMeasurement(0.0, gt, cov);

  Pose est1 = graph.estimate();

  assert(near(est1.position, gt.position));
  assert(std::abs(
    yawFromPose(est1) - yawFromPose(gt)) < 1e-4);

  std::cout << "  ✔ vision-only\n";

  // ----------------------------------------------------------
  // Test 2: FK-only
  // ----------------------------------------------------------
  graph.reset();

  Pose ee_pose;
  ee_pose.position = Eigen::Vector3d(0.8, 2.0, 0.5);
  ee_pose.orientation =
    Eigen::AngleAxisd(
      0.3, Eigen::Vector3d::UnitZ());

  Pose ee_to_block;
  ee_to_block.position = Eigen::Vector3d(0.2, 0.0, 0.0);
  ee_to_block.orientation =
    Eigen::Quaterniond::Identity();

  graph.addKinematicMeasurement(
    0.0,
    ee_pose,
    ee_to_block,
    cov);

  Pose est2 = graph.estimate();

  assert(near(est2.position, gt.position));
  assert(std::abs(
    yawFromPose(est2) - yawFromPose(gt)) < 1e-4);

  std::cout << "  ✔ fk-only\n";

  // ----------------------------------------------------------
  // Test 3: vision + FK fusion
  // ----------------------------------------------------------
  graph.reset();

  Pose noisy_vision = gt;
  noisy_vision.position +=
    Eigen::Vector3d(0.05, -0.02, 0.0);

  Eigen::Matrix<double,6,6> loose_cov =
    Eigen::Matrix<double,6,6>::Identity() * 1e-2;

  graph.addVisionMeasurement(
    0.0,
    noisy_vision,
    loose_cov);

  graph.addKinematicMeasurement(
    0.0,
    ee_pose,
    ee_to_block,
    cov);   // strong FK

  Pose est3 = graph.estimate();

  assert(near(est3.position, gt.position, 1e-3));
  assert(std::abs(
    yawFromPose(est3) - yawFromPose(gt)) < 1e-3);

  std::cout << "  ✔ vision + fk fusion\n";

  std::cout << "[TEST] PASSED\n";
  return 0;
}
