// this node translates PX4 estimates into our project's ENU/FLU state
// it never commands the aircraft. Invalid inputs stay invalid in the output
#include "uam_px4/frame_conversions.hpp"
#include <chrono>
#include <cmath>
#include <memory>
#include <px4_msgs/msg/failsafe_flags.hpp>
#include <px4_msgs/msg/timesync_status.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <stdexcept>
#include <uam_core/runtime.hpp>
#include <uam_interfaces/msg/estimated_state.hpp>

namespace uam_px4 {

// this node converts telemetry only, it never sends flight commands
class StateAdapterNode : public rclcpp::Node {

  // short names for the incoming PX4 messages and our outgoing normalized state
  using Odometry = px4_msgs::msg::VehicleOdometry;
  using Local = px4_msgs::msg::VehicleLocalPosition;
  using Health = px4_msgs::msg::FailsafeFlags;
  using Sync = px4_msgs::msg::TimesyncStatus;
  using State = uam_interfaces::msg::EstimatedState;
  using Clock = std::chrono::steady_clock;

public:
  StateAdapterNode() : Node("state_adapter") {
    if (get_parameter("use_sim_time").as_bool())
      throw std::invalid_argument("v1 requires system ROS time");

    // read the fast measurement timeout separately from the slower health timeout
    // the launch YAML supplies the tested values for the simulation
    timeout_ = declare_parameter("state_timeout_s", 0.25);
    health_timeout_ = declare_parameter("health_timeout_s", 1.0);
    skew_ = declare_parameter("maximum_stream_skew_s", 0.1);
    for (double x : {timeout_, health_timeout_, skew_})
      if (!std::isfinite(x) || x <= 0)
        throw std::invalid_argument("Timeouts must be positive");
    // a fresh adapter session must not accidentally reuse an old reference
    // epoch
    epoch_ = static_cast<uint32_t>(now().nanoseconds());
    output_ = create_publisher<State>("/uam/state", 10);

    // px4 publishes best-effort telemetry, so use compatible sensor-data QoS
    const auto qos = rclcpp::SensorDataQoS();

    // local position supplies validity flags and estimator reset counters
    // when a reset occurs, old references must not silently continue in the new frame
    local_sub_ = create_subscription<Local>(
        "/fmu/out/vehicle_local_position_v1", qos,
        [this](Local::ConstSharedPtr m) {
          if (local_ &&
              (m->xy_reset_counter != local_->xy_reset_counter ||
               m->z_reset_counter != local_->z_reset_counter ||
               m->vxy_reset_counter != local_->vxy_reset_counter ||
               m->vz_reset_counter != local_->vz_reset_counter ||
               m->heading_reset_counter != local_->heading_reset_counter ||
               m->timestamp_sample < local_->timestamp_sample))
            reset();
          local_ = m;
          local_received_ = Clock::now();
        });

    // cache health evidence until the next odometry sample arrives
    health_sub_ = create_subscription<Health>("/fmu/out/failsafe_flags", qos,
                                              [this](Health::ConstSharedPtr m) {
                                                health_ = m;
                                                health_received_ = Clock::now();
                                              });

    // cache the clock synchronization report independently of the position estimate
    sync_sub_ = create_subscription<Sync>("/fmu/out/timesync_status", qos,
                                          [this](Sync::ConstSharedPtr m) {
                                            sync_ = m;
                                            sync_received_ = Clock::now();
                                          });

    // odometry is the trigger for publishing normalized state
    // there is no timer inventing new state samples when PX4 stops sending data
    odom_sub_ = create_subscription<Odometry>(
        "/fmu/out/vehicle_odometry", qos,
        [this](Odometry::ConstSharedPtr m) { on_odometry(m); });
    RCLCPP_INFO(get_logger(), "State adapter ready; only declared NED "
                              "pose/velocity are supported in v1");
  }

private:
  // advance the frame identifier so downstream nodes can reject old references
  void reset() {
    ++epoch_;
    RCLCPP_WARN(
        get_logger(),
        "Estimator reset: frame epoch changed; active experiments must abort");
    // reports from two topics may increment twice. This is intentional and
    // conservative: epochs identify continuity, not a count of physical events
  }

  // px4 timestamps arrive in microseconds, so multiply by 1e-6 for seconds
  // check measurement age and receipt age because they describe different delays
  bool fresh(uint64_t stamp, Clock::time_point received, double limit) {
    return uam_core::sample_is_fresh(now().seconds(), stamp * 1e-6, limit) &&
           std::chrono::duration<double>(Clock::now() - received).count() <=
               limit;
  }

  // assemble one normalized state from the new odometry and cached metadata
  void on_odometry(Odometry::ConstSharedPtr m) {
    const auto received = now();
    const auto steady = Clock::now();
    if (last_stamp_ &&
        (m->reset_counter != last_reset_ || m->timestamp_sample < last_stamp_))
      reset();
    // repeated samples must not make an old state appear fresh downstream
    if (m->timestamp_sample == last_stamp_)
      return;
    last_stamp_ = m->timestamp_sample;
    last_reset_ = m->reset_counter;

    // value initialization starts the validity flags as false
    // we only mark individual quantities valid after their checks pass
    State state{};
    state.header.frame_id = "odom";
    state.child_frame_id = "base_link";
    state.received_at = received;
    state.sequence_id = ++sequence_;
    state.frame_epoch = epoch_;
    state.odometry_reset_counter = m->reset_counter;
    // in this pinned DDS setup PX4 timestamps are translated into agent/system
    // time. We VERIFY that numerically; boot-relative timestamps fail closed
    const bool odom_time = fresh(m->timestamp_sample, steady, timeout_);
    if (odom_time) {
      state.header.stamp =
          rclcpp::Time(static_cast<int64_t>(m->timestamp_sample) * 1000);
      state.attitude_sample_time = state.header.stamp;
      state.angular_velocity_sample_time = state.header.stamp;
    }

    // require the cached local-position sample to be close in time to this odometry
    // for example, a fresh position with much older validity evidence is not enough
    const bool local_time =
        local_ && fresh(local_->timestamp_sample, local_received_, timeout_) &&
        std::abs(static_cast<double>(m->timestamp_sample) * 1e-6 -
                 local_->timestamp_sample * 1e-6) <= skew_;
    const bool health_time =
        health_ && fresh(health_->timestamp, health_received_, health_timeout_);

    // accept only DDS synchronization reports with a round trip below 50 ms
    // this is supporting evidence, the actual sample timestamps are checked too
    const bool sync_time =
        sync_ && sync_->source_protocol == Sync::SOURCE_PROTOCOL_DDS &&
        fresh(sync_->timestamp, sync_received_, health_timeout_) &&
        sync_->round_trip_time < 50000;
    state.time_sync_valid = odom_time && local_time && health_time && sync_time;

    // copy reset counters even if the estimate cannot currently be used
    if (local_) {
      state.position_xy_reset_counter = local_->xy_reset_counter;
      state.position_z_reset_counter = local_->z_reset_counter;
      state.velocity_xy_reset_counter = local_->vxy_reset_counter;
      state.velocity_z_reset_counter = local_->vz_reset_counter;
      state.heading_reset_counter = local_->heading_reset_counter;
      if (local_time)
        state.validity_sample_time =
            rclcpp::Time(static_cast<int64_t>(local_->timestamp_sample) * 1000);
    }

    // this version supports only explicitly labeled NED pose and NED velocity
    // unknown or unsupported frames remain invalid rather than being guessed
    const bool frames_ok = m->pose_frame == Odometry::POSE_FRAME_NED &&
                           m->velocity_frame == Odometry::VELOCITY_FRAME_NED;
    Vector p{m->position[0], m->position[1], m->position[2]};
    Vector v{m->velocity[0], m->velocity[1], m->velocity[2]};
    Vector w{m->angular_velocity[0], m->angular_velocity[1],
             m->angular_velocity[2]};

    // position and velocity are world-frame vectors, angular velocity is body-frame
    // ned to ENU swaps north/east and flips down, FRD to FLU flips right/down
    if (frames_ok) {
      p = ned_to_enu(p);
      v = ned_to_enu(v);
      w = frd_to_flu(w);
      state.position.x = p[0];
      state.position.y = p[1];
      state.position.z = p[2];
      state.velocity.x = v[0];
      state.velocity.y = v[1];
      state.velocity.z = v[2];
      state.angular_velocity.x = w[0];
      state.angular_velocity.y = w[1];
      state.angular_velocity.z = w[2];

      // the helper expects quaternion order w,x,y,z, matching PX4
      // assign ROS fields by name so its x,y,z,w storage convention is not confused
      try {
        const auto q = ned_frd_to_enu_flu({m->q[0], m->q[1], m->q[2], m->q[3]});
        state.orientation.w = q[0];
        state.orientation.x = q[1];
        state.orientation.y = q[2];
        state.orientation.z = q[3];
        state.attitude_valid =
            state.time_sync_valid && !health_->attitude_invalid;
      } catch (const std::invalid_argument &) { /* leave attitude invalid */
      }
    }

    // a finite number is not automatically a trustworthy estimate
    // require the corresponding PX4 validity and health flags as well
    if (state.time_sync_valid && frames_ok) {
      state.position_xy_valid = uam_core::finite_vector(p) &&
                                local_->xy_valid &&
                                !health_->local_position_invalid;
      state.position_z_valid = uam_core::finite_vector(p) && local_->z_valid &&
                               !health_->local_altitude_invalid;
      state.velocity_xy_valid = uam_core::finite_vector(v) &&
                                local_->v_xy_valid &&
                                !health_->local_velocity_invalid;
      state.velocity_z_valid = uam_core::finite_vector(v) &&
                               local_->v_z_valid &&
                               !health_->local_velocity_invalid;
      state.angular_velocity_valid =
          uam_core::finite_vector(w) && !health_->angular_velocity_invalid;
    }
    // even invalid messages carry reset metadata. Consumers must check flags
    output_->publish(state);
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 3000,
                         "Normalized state: time=%d attitude=%d position=%d "
                         "velocity=%d epoch=%u",
                         state.time_sync_valid, state.attitude_valid,
                         state.position_xy_valid && state.position_z_valid,
                         state.velocity_xy_valid && state.velocity_z_valid,
                         state.frame_epoch);
  }

  // configuration and continuity metadata retained between callbacks
  double timeout_, health_timeout_, skew_;
  uint32_t epoch_{};
  uint64_t sequence_{}, last_stamp_{};
  uint8_t last_reset_{};

  // cached messages and their monotonic arrival times
  Local::ConstSharedPtr local_;
  Health::ConstSharedPtr health_;
  Sync::ConstSharedPtr sync_;
  Clock::time_point local_received_{}, health_received_{}, sync_received_{};

  // own the ROS handles so subscriptions and the publisher stay active
  rclcpp::Subscription<Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<Local>::SharedPtr local_sub_;
  rclcpp::Subscription<Health>::SharedPtr health_sub_;
  rclcpp::Subscription<Sync>::SharedPtr sync_sub_;
  rclcpp::Publisher<State>::SharedPtr output_;
};
} // namespace uam_px4

// start ROS and dispatch callbacks until shutdown is requested
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<uam_px4::StateAdapterNode>());
  } catch (const std::exception &e) {
    RCLCPP_FATAL(rclcpp::get_logger("state_adapter"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
