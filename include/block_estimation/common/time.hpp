#pragma once

#include <cmath>

namespace block_estimation
{

using Timestamp = double;

/**
 * @brief Check if timestamp is valid
 */
inline bool validTime(Timestamp t)
{
  return std::isfinite(t);
}

/**
 * @brief Compute delta time (seconds)
 *
 * Returns 0 if timestamps are invalid or non-increasing.
 */
inline double deltaTime(Timestamp t_prev, Timestamp t_curr)
{
  if (!validTime(t_prev) || !validTime(t_curr)) {
    return 0.0;
  }

  double dt = t_curr - t_prev;
  return (dt > 0.0) ? dt : 0.0;
}

/**
 * @brief Clamp delta time to avoid filter explosions
 */
inline double clampDeltaTime(
  double dt,
  double dt_min = 1e-3,
  double dt_max = 0.1)
{
  if (dt < dt_min) return dt_min;
  if (dt > dt_max) return dt_max;
  return dt;
}

} // namespace block_estimation
