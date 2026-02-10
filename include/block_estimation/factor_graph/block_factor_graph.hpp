#pragma once

#include <map>

#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/inference/Symbol.h>

#include "block_estimation/interfaces/manipulation_estimator.hpp"
#include "block_estimation/common/math.hpp"
#include "block_estimation/factor_graph/solvers.hpp"

// Factors (declared later)
#include "block_estimation/factor_graph/factors/vision_factor.hpp"
#include "block_estimation/factor_graph/factors/fk_factor.hpp"
#include "block_estimation/factor_graph/factors/prior_factor.hpp"

namespace block_estimation
{

/**
 * @brief GTSAM-based factor graph for block pose estimation during manipulation
 */
class BlockFactorGraph : public ManipulationEstimator
{
public:
  BlockFactorGraph()
  {
    reset();
  }

  // ----------------------------------------------------------
  // ManipulationEstimator interface
  // ----------------------------------------------------------

  void reset() override
  {
    graph_.resize(0);
    values_.clear();
    time_to_key_.clear();
    next_key_ = 0;
  }

  void addVisionMeasurement(
    Timestamp t,
    const Pose & pose,
    const Eigen::Matrix<double,6,6> & cov) override
  {
    gtsam::Key key = keyForTime(t);

    // Initial guess if first time we see this variable
    maybeAddInitialGuess(key, pose);

    graph_.add(
      makeVisionFactor(
        key,
        pose,
        cov));
  }

  void addKinematicMeasurement(
    Timestamp t,
    const Pose & ee_pose,
    const Pose & ee_to_block,
    const Eigen::Matrix<double,6,6> & cov) override
  {
    gtsam::Key key = keyForTime(t);

    // Initial guess if needed
    Pose guess =
      compose(ee_pose, ee_to_block);
    maybeAddInitialGuess(key, guess);

    graph_.add(
      makeFKFactor(
        key,
        ee_pose,
        ee_to_block,
        cov));
  }

  Pose estimate() override
  {
    if (!isReady()) {
      return Pose{};
    }

    gtsam::Values result =
      solveGraph(graph_, values_);

    // Return last state
    auto last_it = time_to_key_.rbegin();
    gtsam::Key last_key = last_it->second;

    gtsam::Pose3 p =
      result.at<gtsam::Pose3>(last_key);

    return fromGtsam(p);
  }

  bool isReady() const override
  {
    return values_.size() > 0 && graph_.size() > 0;
  }

private:
  // ----------------------------------------------------------
  // Internal helpers
  // ----------------------------------------------------------

  gtsam::Key keyForTime(Timestamp t)
  {
    auto it = time_to_key_.find(t);
    if (it != time_to_key_.end()) {
      return it->second;
    }

    gtsam::Key key =
      gtsam::Symbol('X', next_key_++);

    time_to_key_[t] = key;
    return key;
  }

  void maybeAddInitialGuess(
    gtsam::Key key,
    const Pose & pose)
  {
    if (values_.exists(key)) {
      return;
    }

    values_.insert(
      key,
      toGtsam(pose));

    // Add a weak prior to anchor the graph
    graph_.add(
      makePriorFactor(
        key,
        pose,
        /* sigma = */ 1.0));
  }

private:
  // Factor graph
  gtsam::NonlinearFactorGraph graph_;
  gtsam::Values values_;

  // Time → key mapping
  std::map<Timestamp, gtsam::Key> time_to_key_;
  size_t next_key_{0};
};

} // namespace block_estimation
