#include <iostream>
#include <limits>
#include <stdexcept>
#include <uam_core/runtime.hpp>
#include <uam_px4/command_checks.hpp>
#include <uam_px4/frame_conversions.hpp>


// throw on failure so this test still checks conditions in release builds
void check(bool condition) {
  if (!condition)
    throw std::runtime_error("Runtime check failed");
}

// compare floating-point results with a small numerical tolerance
void near(double a, double b) { check(std::abs(a - b) < 1e-9); }

// test the real conversion helpers and runtime rules without needing ROS
int main() {
  using namespace uam_px4;

  // check a world-frame conversion and then its inverse
  const auto v = ned_to_enu({1, 2, 3});
  near(v[0], 2);
  near(v[1], 1);
  near(v[2], -3);
  const auto back = ned_to_enu(v);
  near(back[0], 1);
  near(back[1], 2);
  near(back[2], 3);

  // body-frame conversion must preserve forward while flipping right and down
  const auto body = frd_to_flu({1, 2, 3});
  near(body[0], 1);
  near(body[1], -2);
  near(body[2], -3);

  // check north-facing and east-facing orientations before the general rotation case
  const double pi = std::acos(-1.0);
  auto q = ned_frd_to_enu_flu({1, 0, 0, 0});
  near(yaw_from_quaternion(q), pi / 2);
  q = ned_frd_to_enu_flu({std::sqrt(0.5), 0, 0, std::sqrt(0.5)});
  near(yaw_from_quaternion(q), 0);
  near(enu_yaw_to_ned(0), pi / 2);
  near(enu_yaw_to_ned(pi / 2), 0);

  // a zero quaternion is not an orientation and must be rejected
  bool rejected = false;
  try {
    ned_frd_to_enu_flu({0, 0, 0, 0});
  } catch (const std::invalid_argument &) {
    rejected = true;
  }
  check(rejected);
  // test a general orientation by checking the transformed rotation on each
  // basis vector. This catches quaternion order/body-world errors yaw tests
  // miss
  Quaternion input{0.8, 0.2, -0.4, 0.4};
  double norm = 0;
  for (double x : input)
    norm += x * x;
  for (double &x : input)
    x /= std::sqrt(norm);
  const auto converted = ned_frd_to_enu_flu(input);

  // rotate a vector using the quaternion cross-product identity
  // this provides an independent way to check the composed frame conversion
  auto rotate = [](const Quaternion &a, const Vector &x) {
    Vector t{2 * (a[2] * x[2] - a[3] * x[1]), 2 * (a[3] * x[0] - a[1] * x[2]),
             2 * (a[1] * x[1] - a[2] * x[0])};
    return Vector{x[0] + a[0] * t[0] + a[2] * t[2] - a[3] * t[1],
                  x[1] + a[0] * t[1] + a[3] * t[0] - a[1] * t[2],
                  x[2] + a[0] * t[2] + a[1] * t[1] - a[2] * t[0]};
  };

  // check all three basis directions so a yaw-only test cannot hide a roll/pitch mistake
  for (unsigned i = 0; i < 3; ++i) {
    Vector basis{};
    basis[i] = 1;
    auto expected = ned_to_enu(rotate(input, frd_to_flu(basis)));
    auto actual = rotate(converted, basis);
    for (unsigned j = 0; j < 3; ++j)
      near(expected[j], actual[j]);
  }
  // trajectory limits check the vector norm, not each axis independently
  const Vector lower{-1, -1, -1}, upper{1, 1, 1};
  auto valid = [&](Vector p, Vector v, Vector a, double yaw = 0, double rate = 0) {
    return reference_within_limits(p, v, a, yaw, rate, lower, upper, 1, 1, 1, .5);
  };
  check(valid({.2,.3,.4}, {.2,-.3,.4}, {.2,.3,-.4}));
  check(!valid({1.1,0,0}, {}, {}));
  check(!valid({}, {.8,.8,0}, {}));
  check(!valid({}, {}, {.8,.8,0}));
  check(!valid({}, {}, {0,0,-1.1}));
  const double nan = std::numeric_limits<double>::quiet_NaN();
  check(!valid({}, {nan,0,0}, {}));
  check(!valid({}, {}, {nan,0,0}));
  check(!valid({}, {}, {}, nan));
  check(!valid({}, {}, {}, 0, .6));
  for (unsigned warning : {1u, 2u, 3u}) {
    check(battery_values_healthy(true, warning, 0, false, 16, .2, .15, true, false));
    check(!battery_values_healthy(true, warning, 0, false, 16, .14, .15, true, false));
    check(!battery_values_healthy(true, warning, 1, false, 16, .2, .15, true, false));
  }
  for (unsigned warning : {4u, 6u, 7u, 255u})
    check(!battery_values_healthy(true, warning, 0, false, 16, .2, .15, true, false));
  check(battery_values_healthy(true, 0, 0, false, 16, .8, .25));
  check(!battery_values_healthy(true, 1, 0, false, 16, .8, .15));
  check(battery_values_healthy(true, 1, 0, false, 16, .15, .15, false));
  check(!battery_values_healthy(true, 1, 0, false, 16, .149, .15, false));
  for (unsigned warning : {2u, 3u, 4u, 6u, 7u, 255u})
    check(!battery_values_healthy(true, warning, 0, false, 16, .8, .15, false));
  check(!battery_values_healthy(true, 1, 1, false, 16, .8, .15, false));
  check(!battery_values_healthy(false, 1, 0, false, 16, .8, .15, false));
  check(!battery_values_healthy(true, 3, 0, false, 14, .8, .25));
  check(!battery_values_healthy(true, 0, 0, false, 16, -.1, .25));
  check(!battery_values_healthy(true, 0, 0, false, 16, nan, .25));
  check(!battery_values_healthy(true, 0, 1, false, 16, .8, .25));
  check(!battery_values_healthy(false, 0, 0, false, 16, .8, .25));
  check(!battery_values_healthy(true, 0, 0, true, 16, .8, .25));
  using namespace uam_core;

  // the horizontal vector {3,4} has length 5, so a limit of 2 scales it by 2/5
  auto limited = limit_acceleration({3, 4, 5}, 2, 1);
  near(limited[0], 1.2);
  near(limited[1], 1.6);
  near(limited[2], 1);

  // check workspace membership, including a clearly out-of-bounds position
  check(inside_box({0, 0, 0}, {-1, -1, -1}, {1, 1, 1}));
  check(!inside_box({2, 0, 0}, {-1, -1, -1}, {1, 1, 1}));

  // exercise fresh, old, and future timestamps
  check(sample_is_fresh(100, 99.9, 0.25));
  check(!sample_is_fresh(100, 99, 0.25));
  check(!sample_is_fresh(100, 101, 0.25));

  // a command needs both a recent generation time and a reasonable future expiry
  check(command_is_current(100, 99.95, 100.05, 0.15));
  check(!command_is_current(100, 99.95, 99.99, 0.15));
  check(!command_is_current(100, 99.95, 110, 0.15));
  check(!command_is_current(100, 99.95,
                            std::numeric_limits<double>::quiet_NaN(), 0.15));
  std::cout << "Frame, limiter, freshness and expiry checks passed\n";
}
