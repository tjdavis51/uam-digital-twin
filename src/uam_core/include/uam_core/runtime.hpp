#pragma once

// Small, ROS-free checks shared by the runtime nodes. Keeping these here allows for
// testing command limits and frame-independent safety rules on any device
#include "uam_core/core.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace uam_core {
inline bool finite_vector(const Vec3 &v) {
  for (double x : v)
    if (!std::isfinite(x))
      return false;
  return true;
}
inline double magnitude(const Vec3 &v) { return std::hypot(v[0], v[1], v[2]); }
inline bool inside_box(const Vec3 &p, const Vec3 &lower, const Vec3 &upper) {
  if (!finite_vector(p))
    return false;
  for (unsigned i = 0; i < 3; ++i)
    if (p[i] < lower[i] || p[i] > upper[i])
      return false;
  return true;
}
inline Vec3 limit_acceleration(Vec3 acceleration, double horizontal,
                               double vertical) {
  if (!finite_vector(acceleration) || !std::isfinite(horizontal) ||
      horizontal <= 0 || !std::isfinite(vertical) || vertical <= 0)
    throw std::invalid_argument("Invalid acceleration limits");
  // Scale X/Y together so we preserve the requested horizontal direction.
  const double length = std::hypot(acceleration[0], acceleration[1]);
  if (length > horizontal) {
    acceleration[0] *= horizontal / length;
    acceleration[1] *= horizontal / length;
  }
  acceleration[2] = std::clamp(acceleration[2], -vertical, vertical);
  return acceleration;
}
inline bool sample_is_fresh(double now_s, double sample_s, double timeout_s) {
  // No silent conversion between boot time and epoch time. A small future
  // allowance covers clock synchronization jitter, not an arbitrary offset.
  const double age = now_s - sample_s;
  return std::isfinite(age) && sample_s > 0 && age >= -0.02 && age <= timeout_s;
}
inline bool command_is_current(double now_s, double generated_s,
                               double expires_s, double timeout_s) {
  return sample_is_fresh(now_s, generated_s, timeout_s) &&
         std::isfinite(expires_s) && expires_s > now_s &&
         expires_s > generated_s && expires_s - generated_s <= timeout_s + 1e-6;
}
} // namespace uam_core
