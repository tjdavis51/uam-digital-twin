#include "uam_core/core.hpp"
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
using namespace uam_core;

void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

void near(double a, double b, double tolerance = 1e-9) {
  require(std::isfinite(a) && std::abs(a - b) <= tolerance, "numerical mismatch");
}

void near(const Vec3& a, const Vec3& b, double tolerance = 1e-9) {
  for (unsigned i = 0; i < 3; ++i) near(a[i], b[i], tolerance);
}

struct Unimplemented {};

template <typename T> T value(const Result<T>& r) {
  if (r.status == Status::not_implemented) {
    require(!r.value, "unfinished algorithm exposed output");
    throw Unimplemented{};
  }

  require(r.status == Status::ok && r.value.has_value(), "expected valid result");
  return *r.value;
}

void contract() {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();

  require(valid(PdConfig{}), "zero gains allowed for isolated tests");
  require(!valid(PdConfig{{-1, 0, 0}, {}}), "negative gain rejected");
  require(!valid(PdConfig{{}, {0, inf, 0}}), "infinite gain rejected");
  require(!valid(HoldConfig{{nan, 0, 0}, 0}), "invalid hold rejected");
  require(!valid(SmoothAxisConfig{{}, 3, 1, 1, 0}), "invalid axis rejected");
  require(!valid(SmoothAxisConfig{{}, 0, 1, 0, 0}), "zero duration rejected");

  bool threw = false;
  try { PdController bad({{-1, 0, 0}, {}}); } catch (const std::invalid_argument&) { threw = true; }
  require(threw, "invalid configuration must not construct");
  PdController controller({{2, 3, 4}, {.5, 1, 1.5}});
  auto invalid = controller.compute({{nan, 0, 0}, {}}, {});
  require(invalid.status == Status::invalid_input && !invalid.value, "bad state fails closed");
  TrajectorySample reference;
  reference.yaw_rate = inf;
  invalid = controller.compute({}, reference);
  require(invalid.status == Status::invalid_input && !invalid.value, "bad reference fails closed");
  HoldTrajectory hold({});
  SmoothAxisTrajectory smooth({});

  for (double t : {-1.0, nan, inf}) {
    require(hold.sample(t).status == Status::invalid_input && !hold.sample(t).value, "bad hold time");
    require(smooth.sample(t).status == Status::invalid_input && !smooth.sample(t).value, "bad smooth time");
  }

  const auto result = controller.compute({}, {});
  require((result.status == Status::not_implemented && !result.value)
       || (result.status == Status::ok && result.value), "result contract");
}

void pd() {
  PdController c({{2, 3, 4}, {.5, 1, 1.5}});
  TrajectorySample r{{1, -2, .5}, {-.4, .2, 0}, {.1, 0, -.3}, .7, -.2};
  auto out = value(c.compute({}, r));
  near(out.position_error, r.position); near(out.velocity_error, r.velocity);
  near(out.feedforward, r.acceleration); near(out.proportional, {2, -6, 2});
  near(out.velocity_feedback, {-.2, .2, 0}); near(out.acceleration, {1.9, -5.8, 1.7});
  near(out.yaw, .7); near(out.yaw_rate, -.2);
  out = value(c.compute({r.position, r.velocity}, r));
  near(out.acceleration, r.acceleration);
  near(value(c.compute({}, {})).acceleration, {0, 0, 0});
  for (unsigned axis = 0; axis < 3; ++axis) {
    TrajectorySample one; one.position[axis] = 1;
    auto isolated = value(c.compute({}, one));
    for (unsigned i = 0; i < 3; ++i) near(isolated.acceleration[i], i == axis ? 2.0 + axis : 0.0);
  }
}

void hold() {
  HoldTrajectory h({{1, -2, 3}, .4});
  for (double t : {0.0, 1.0, 100.0}) {
    auto r = value(h.sample(t));
    near(r.position, {1, -2, 3}); near(r.velocity, {}); near(r.acceleration, {});
    near(r.yaw, .4); near(r.yaw_rate, 0);
  }
}

void smooth() {
  for (unsigned axis = 0; axis < 3; ++axis) {
    for (double displacement : {-2.0, 0.0, 2.0}) {
      SmoothAxisTrajectory trajectory({{1, 2, 3}, axis, displacement, 4, .3});
      auto start = value(trajectory.sample(0));
      near(start.position, {1, 2, 3}); near(start.velocity, {}); near(start.acceleration, {});
      Vec3 endpoint{1, 2, 3}; endpoint[axis] += displacement;
      for (double t : {4.0, 5.0}) {
        auto end = value(trajectory.sample(t));
        near(end.position, endpoint); near(end.velocity, {}); near(end.acceleration, {});
      }

      auto middle = value(trajectory.sample(2));
      Vec3 midpoint{1, 2, 3}; midpoint[axis] += displacement / 2;
      Vec3 speed{}; speed[axis] = 1.875 * displacement / 4;
      near(middle.position, midpoint); near(middle.velocity, speed); near(middle.acceleration, {});
      near(middle.yaw, .3); near(middle.yaw_rate, 0);
      // Finite differences only cross-check the analytic implementation in this test.
      
      const double dt = 1e-4;

      for (double t : {.4, 1.3, 3.7}) {
        auto a = value(trajectory.sample(t - dt));
        auto b = value(trajectory.sample(t));
        auto c = value(trajectory.sample(t + dt));
        for (unsigned i = 0; i < 3; ++i) {
          near((c.position[i] - a.position[i]) / (2 * dt), b.velocity[i], 1e-6);
          near((c.velocity[i] - a.velocity[i]) / (2 * dt), b.acceleration[i], 1e-6);
        }
      }
    }
  }
}

// test through the common interface just as the future ROS node will use it
void translation_contract() {
  HoldTrajectory hold_path({{1, 2, 3}, .2, 4});
  const Trajectory& hold_base = hold_path;
  near(hold_base.duration_s(), 4);
  near(value(hold_base.sample(10)).position, {1, 2, 3});
  SmoothTranslationTrajectory path({{1, 2, 3}, {3, -2, 3}, 4, .3});
  const Trajectory& base = path;
  near(base.duration_s(), 4);
  for (double t : {-1.0, std::numeric_limits<double>::infinity(),
                   std::numeric_limits<double>::quiet_NaN()}) {
    auto r = base.sample(t);
    require(r.status == Status::invalid_input && !r.value, "invalid time rejected");
  }
  require(!valid(SmoothTranslationConfig{{}, {}, 0, 0}), "zero duration rejected");
  require(!valid(HoldConfig{{}, 0, -1}), "negative hold duration rejected");
  bool threw = false;
  try { SmoothTranslationTrajectory bad({{}, {}, -1, 0}); }
  catch (const std::invalid_argument&) { threw = true; }
  require(threw, "invalid configuration throws");
}

// unfinished mathematics is reported as skipped, never as a successful calculation
void translation() {
  SmoothTranslationTrajectory path({{1, 2, 3}, {3, -2, 3}, 4, .3});
  auto start = value(path.sample(0));
  near(start.position, {1, 2, 3}); near(start.velocity, {}); near(start.acceleration, {});
  auto middle = value(path.sample(2));
  near(middle.position, {2, 0, 3}); near(middle.velocity, {.9375, -1.875, 0});
  near(middle.acceleration, {});
  for (double t : {4.0, 20.0}) {
    auto end = value(path.sample(t));
    near(end.position, {3, -2, 3}); near(end.velocity, {}); near(end.acceleration, {});
    near(end.yaw, .3); near(end.yaw_rate, 0);
  }
  const double dt = 1e-4;
  for (double t : {.4, 1.3, 3.7}) {
    auto a = value(path.sample(t - dt));
    auto b = value(path.sample(t));
    auto c = value(path.sample(t + dt));
    for (unsigned i = 0; i < 3; i++) {
      near((c.position[i] - a.position[i]) / (2 * dt), b.velocity[i], 1e-6);
      near((c.velocity[i] - a.velocity[i]) / (2 * dt), b.acceleration[i], 1e-6);
    }
  }
  SmoothTranslationTrajectory stationary({{1, 2, 3}, {1, 2, 3}, 2, 0});
  auto still = value(stationary.sample(1));
  near(still.position, {1, 2, 3}); near(still.velocity, {}); near(still.acceleration, {});

  ApproachRetreatTrajectory round_trip({1, 2, 3}, {2, 2, 3}, 2, 3, .3);
  near(round_trip.duration_s(), 5);
  auto turnaround = value(round_trip.sample(2));
  near(turnaround.position, {2, 2, 3}); near(turnaround.velocity, {}); near(turnaround.acceleration, {});
  require(value(round_trip.sample(1.99)).velocity[0] > 0, "approach reaches the join");
  require(value(round_trip.sample(2.01)).velocity[0] < 0, "retreat starts without a hold");
  auto returned = value(round_trip.sample(5));
  near(returned.position, {1, 2, 3}); near(returned.velocity, {}); near(returned.acceleration, {});

  // An accepted trigger preserves the reference at the join, then brakes before
  // the nominal turnaround. A late or infeasible trigger keeps the schedule.
  ApproachRetreatTrajectory triggered({0, 0, 0}, {.15, 0, 0}, 7, 7, .3);
  require(!triggered.request_early_retreat(6.98, 1, 1), "too little time keeps the nominal turnaround");
  require(!triggered.request_early_retreat(7, 1, 1), "already retreating keeps the nominal turnaround");
  require(!triggered.request_early_retreat(4, .01, 1), "acceleration limit rejects the splice");
  near(triggered.duration_s(), 14);
  auto before = value(triggered.sample(4));
  require(triggered.request_early_retreat(4, 1, 1), "early trigger accepted");
  require(!triggered.request_early_retreat(4.1, 1, 1), "repeat trigger ignored");
  auto join = value(triggered.sample(4));
  near(join.position, before.position); near(join.velocity, before.velocity);
  near(join.acceleration, before.acceleration);
  auto stopped = value(triggered.sample(4.4));
  require(stopped.position[0] > before.position[0] && stopped.position[0] < .15,
          "braking stays within the approach path");
  near(stopped.velocity, {}); near(stopped.acceleration, {});
  require(value(triggered.sample(4.5)).velocity[0] < 0, "retreat follows braking");
  near(triggered.duration_s(), 11.4);
  near(value(triggered.sample(11.4)).position, {});

  // Replay the timing of the recent crossing that missed the 0.4 s window.
  ApproachRetreatTrajectory late({0, 0, 0}, {.15, .03, .01}, 7, 7, .3);
  const auto late_join = value(late.sample(6.66));
  require(late.request_early_retreat(6.66, 1, 1), "late crossing can use a shorter brake");
  near(late.brake_duration_s(), .34);
  const auto late_start = value(late.sample(6.66));
  near(late_start.position, late_join.position);
  near(late_start.velocity, late_join.velocity);
  near(late_start.acceleration, late_join.acceleration);
  for (double t = 6.66; t < 7; t += .001) {
    const auto sample = value(late.sample(t));
    require(sample.position[0] <= .15 && sample.velocity[0] >= 0 &&
            std::hypot(sample.acceleration[0], sample.acceleration[1]) < 1 &&
            std::abs(sample.acceleration[2]) < 1, "short brake stays within path and acceleration limits");
  }
  const auto late_stop = value(late.sample(7));
  require(late_stop.position[0] < .15, "short brake stops short of the scheduled turnaround");
  near(late_stop.velocity, {}); near(late_stop.acceleration, {});
  require(value(late.sample(7.1)).velocity[0] < 0, "short brake continues into retreat");
}

int main(int argc, char** argv) {
  try {
    require(argc == 2, "expected test name");
    std::string test = argv[1];
    if (test == "contract") contract();
    else if (test == "translation_contract") translation_contract();
    else if (test == "translation") translation();
    else if (test == "pd") pd();
    else if (test == "hold") hold();
    else if (test == "smooth") smooth();
    else throw std::runtime_error("unknown test");
    std::cout << "PASS: " << test << '\n'; return 0;
  } catch (const Unimplemented&) {
    std::cout << "NOT IMPLEMENTED: user algorithm has no valid output yet\n"; return 77;
  } catch (const std::exception& e) {
    std::cerr << "FAIL: " << e.what() << '\n'; return 1;
  }
}
