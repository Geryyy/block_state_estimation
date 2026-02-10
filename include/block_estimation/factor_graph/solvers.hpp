#pragma once

#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/Values.h>

namespace block_estimation
{

/**
 * @brief Solve a nonlinear factor graph using Levenberg–Marquardt
 *
 * @param graph   Factor graph
 * @param initial Initial values
 * @return Optimized values
 */
inline gtsam::Values solveGraph(
  const gtsam::NonlinearFactorGraph & graph,
  const gtsam::Values & initial)
{
  gtsam::LevenbergMarquardtParams params;

  params.setVerbosityLM("ERROR");
  params.setMaxIterations(50);
  params.setAbsoluteErrorTol(1e-9);
  params.setRelativeErrorTol(1e-9);

  gtsam::LevenbergMarquardtOptimizer optimizer(
    graph, initial, params);

  return optimizer.optimize();
}

} // namespace block_estimation
