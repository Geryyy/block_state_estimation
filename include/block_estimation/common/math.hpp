#pragma once

#include <Eigen/Dense>

#include "block_estimation/common/types.hpp"

// GTSAM only appears in common/math
#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Rot3.h>

namespace block_estimation
{

// ============================================================
// Pose conversions
// ============================================================

/**
 * @brief Convert internal Pose → gtsam::Pose3
 */
inline gtsam::Pose3 toGtsam(const Pose & p)
{
  const Eigen::Quaterniond & q = p.orientation;
  gtsam::Rot3 R(
    q.w(), q.x(), q.y(), q.z());

  return gtsam::Pose3(
    R,
    gtsam::Point3(
      p.position.x(),
      p.position.y(),
      p.position.z()));
}

/**
 * @brief Convert gtsam::Pose3 → internal Pose
 */
inline Pose fromGtsam(const gtsam::Pose3 & p)
{
  Pose out;

  const auto & t = p.translation();
  out.position = Vec3(t.x(), t.y(), t.z());

  Eigen::Matrix3d R = p.rotation().matrix();
  out.orientation = Eigen::Quaterniond(R);

  return out;
}

// ============================================================
// SE(3) helpers
// ============================================================

/**
 * @brief Compose two poses: a ∘ b
 */
inline Pose compose(const Pose & a, const Pose & b)
{
  Pose out;
  out.orientation = a.orientation * b.orientation;
  out.position =
    a.position + a.orientation * b.position;
  return out;
}

/**
 * @brief Invert pose
 */
inline Pose inverse(const Pose & p)
{
  Pose out;
  out.orientation = p.orientation.conjugate();
  out.position =
    -(out.orientation * p.position);
  return out;
}

// ============================================================
// Yaw utilities (Z-up convention)
// ============================================================

/**
 * @brief Extract yaw angle (rad) from pose
 *
 * Assumes Z-up frame.
 */
inline double yawFromPose(const Pose & p)
{
  Eigen::Vector3d euler =
    p.orientation.toRotationMatrix()
      .eulerAngles(2, 1, 0);  // Z Y X
  return euler[0];
}

/**
 * @brief Construct pose from position + yaw
 */
inline Pose poseFromXYYaw(
  const Vec3 & pos,
  double yaw)
{
  Pose p;
  p.position = pos;
  p.orientation =
    Eigen::AngleAxisd(
      yaw, Eigen::Vector3d::UnitZ());
  return p;
}

// ============================================================
// Covariance helpers
// ============================================================

/**
 * @brief Create diagonal covariance
 */
inline Eigen::Matrix<double, 6, 6>
diagCov(double p_var, double yaw_var)
{
  Eigen::Matrix<double, 6, 6> C =
    Eigen::Matrix<double, 6, 6>::Zero();

  C(0, 0) = p_var;
  C(1, 1) = p_var;
  C(2, 2) = p_var;
  C(5, 5) = yaw_var;

  return C;
}

} // namespace block_estimation
