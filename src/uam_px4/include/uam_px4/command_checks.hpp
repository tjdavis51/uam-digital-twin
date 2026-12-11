#pragma once

#include "uam_px4/frame_conversions.hpp"
#include <uam_core/runtime.hpp>

namespace uam_px4 {

// these ROS-free checks let us exercise the aircraft boundary on the Mac
// accept a reference as a whole instead of clipping its derivatives separately
inline bool reference_within_limits(const Vector &position, const Vector &velocity,
                                    const Vector &acceleration, double yaw, double yaw_rate,
                                    const Vector &lower, const Vector &upper,
                                    double speed, double horizontal, double vertical,
                                    double yaw_rate_limit) {
  return uam_core::inside_box(position, lower, upper) &&
         uam_core::finite_vector(velocity) && uam_core::magnitude(velocity) <= speed &&
         uam_core::finite_vector(acceleration) &&
         std::hypot(acceleration[0], acceleration[1]) <= horizontal + 1e-6 &&
         std::abs(acceleration[2]) <= vertical + 1e-6 &&
         std::isfinite(yaw) && std::isfinite(yaw_rate) &&
         std::abs(yaw_rate) <= yaw_rate_limit;
}

// an unknown charge estimate is not evidence that the pack is ready
// zero is the no-warning value in PX4 BatteryStatus
inline bool battery_values_healthy(bool connected, unsigned warning, unsigned faults,
                                   bool powering_off, double voltage, double remaining,
                                   double minimum_remaining, bool abort_on_low_warning = true,
                                   bool abort_on_charge_warning = true,
                                   bool master_low_battery_abort = true) {
  // The master switch covers charge warnings and the threshold, while charge must be valid.
  const bool warning_ok = warning == 0 || (warning == 1 && !abort_on_low_warning) ||
                          (warning >= 1 && warning <= 3 &&
                           (!master_low_battery_abort || !abort_on_charge_warning));
  return connected && warning_ok && faults == 0 && !powering_off &&
         std::isfinite(voltage) && voltage > 0 && std::isfinite(remaining) &&
         remaining >= 0.0 && remaining <= 1.0 &&
         (!master_low_battery_abort || remaining >= minimum_remaining);
}

} // namespace uam_px4
