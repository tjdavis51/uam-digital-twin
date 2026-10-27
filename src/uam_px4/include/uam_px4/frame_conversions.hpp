#pragma once

#include <array>

namespace uam_px4 {

// a vector holds three components, with its frame determined by the caller
using Vector = std::array<double, 3>;

// these helpers always use Hamilton w,x,y,z ordering
// ros quaternion fields are named x,y,z,w, so copy them by name at the boundary
using Quaternion = std::array<double, 4>;

// world vectors swap north/east and reverse the vertical direction
Vector ned_to_enu(const Vector &v);

// body vectors keep forward and reverse the right/down directions
Vector frd_to_flu(const Vector &v);

// convert both the world and body bases of a body-to-world orientation
// throws invalid_argument for nonfinite or substantially non-unit quaternions
Quaternion ned_frd_to_enu_flu(const Quaternion &q);

// extract heading in radians from a unit quaternion
double yaw_from_quaternion(const Quaternion &q);

// map an ENU heading to the equivalent NED heading in radians
double enu_yaw_to_ned(double yaw);

} // namespace uam_px4
