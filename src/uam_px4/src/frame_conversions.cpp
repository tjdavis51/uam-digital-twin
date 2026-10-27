// these helpers change coordinate conventions, not the physical motion
// keeping the math separate from ROS lets us test it without a simulator
#include "uam_px4/frame_conversions.hpp"

#include <cmath>
#include <stdexcept>

namespace uam_px4 {
namespace {

// multiply two Hamilton quaternions stored as w,x,y,z
// composition applies the right-hand rotation first, then the left-hand one
// quaternion multiplication is not commutative, so the order matters here
Quaternion multiply(const Quaternion &a, const Quaternion &b) {
  return {a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
          a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
          a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
          a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]};
}

} // namespace


// ned means north, east, down and ENU means east, north, up
// for example, NED {1, 2, 3} becomes ENU {2, 1, -3}
// applying this same operation twice returns the original vector
// that is why the command adapter can also use it to go from ENU back to NED
Vector ned_to_enu(const Vector &v) { return {v[1], v[0], -v[2]}; }


// frd means forward, right, down and FLU means forward, left, up
// the forward component stays the same, while right and down change sign
// these are body axes, so do not swap forward and right like the world axes
Vector frd_to_flu(const Vector &v) { return {v[0], -v[1], -v[2]}; }


// px4 supplies an orientation mapping body FRD vectors into the NED world
// we want an orientation mapping body FLU vectors into the ENU world
Quaternion ned_frd_to_enu_flu(const Quaternion &q) {

  // a rotation quaternion should have unit length
  // reject nonfinite values or a large norm error instead of hiding bad input
  double squared_norm = 0;
  for (double x : q) {
    if (!std::isfinite(x))
      throw std::invalid_argument("Nonfinite quaternion");
    squared_norm += x * x;
  }

  const double norm = std::sqrt(squared_norm);
  if (std::abs(norm - 1.0) > 0.05)
    throw std::invalid_argument("Quaternion is not unit length");

  // small rounding errors are okay, normalize those back to unit length
  Quaternion normalized = q;
  for (double &x : normalized)
    x /= norm;

  // follow a body FLU vector through the entire chain
  // flu -> FRD -> NED -> ENU
  // the original quaternion supplies the middle step
  // the two fixed rotations supply the body and world convention changes
  const double half_root = std::sqrt(0.5);
  const Quaternion world_ned_to_enu{0, half_root, half_root, 0};
  const Quaternion body_flu_to_frd{0, 1, 0, 0};

  // this is world_change * original_orientation * body_change
  // a level north-facing aircraft has identity orientation in NED/FRD
  // in ENU/FLU that same aircraft has a yaw of +pi/2, not zero
  const Quaternion orientation_in_enu = multiply(world_ned_to_enu, normalized);
  return multiply(orientation_in_enu, body_flu_to_frd);
}


// extract heading from a unit quaternion without needing roll and pitch
// atan2 keeps the signs of both terms so the correct heading quadrant is used
// as with any Euler yaw, heading is ambiguous at the pitch singularity
// this interface is intended for the near-level flight used by our experiments
double yaw_from_quaternion(const Quaternion &q) {
  return std::atan2(2 * (q[0] * q[3] + q[1] * q[2]),
                    1 - 2 * (q[2] * q[2] + q[3] * q[3]));
}


// enu yaw zero points east, NED yaw zero points north
// an east-facing ENU yaw of 0 therefore becomes a NED yaw of pi/2
// their positive rotation directions are opposite, giving pi/2 - yaw
// remainder wraps the equivalent angle to within plus or minus pi
double enu_yaw_to_ned(double yaw) {
  const double pi = std::acos(-1.0);
  return std::remainder(pi / 2 - yaw, 2 * pi);
}

} // namespace uam_px4
