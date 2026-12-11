// this is the only project node allowed to publish PX4 inputs
// services request phase changes; telemetry confirms what PX4 actually did
#include "uam_px4/frame_conversions.hpp"
#include "uam_px4/command_checks.hpp"
#include <px4_msgs/msg/battery_status.hpp>
#include <uam_interfaces/msg/trajectory_reference.hpp>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <uam_core/runtime.hpp>
#include <uam_interfaces/msg/acceleration_yaw_command.hpp>
#include <uam_interfaces/msg/estimated_state.hpp>
#include <vector>

namespace uam_px4 {

// this node is the final gate between normalized commands and PX4 inputs
class CommandAdapterNode : public rclcpp::Node {
  using State = uam_interfaces::msg::EstimatedState;
  using Reference = uam_interfaces::msg::TrajectoryReference;
  using Battery = px4_msgs::msg::BatteryStatus;
  using Acceleration = uam_interfaces::msg::AccelerationYawCommand;
  using Status = px4_msgs::msg::VehicleStatus;
  using Land = px4_msgs::msg::VehicleLandDetected;
  using VehicleCommand = px4_msgs::msg::VehicleCommand;
  using Ack = px4_msgs::msg::VehicleCommandAck;
  using Trigger = std_srvs::srv::Trigger;
  using Clock = std::chrono::steady_clock;

  // a phase describes which actions and setpoints are currently allowed
  // position is the takeoff target, tracking follows references with PX4 feedback
  // acceleration uses external PD, and idle never streams flight setpoints
  enum class Phase { idle, position, acceleration, tracking, landing, fault };

public:
  CommandAdapterNode() : Node("command_adapter") {
    if (get_parameter("use_sim_time").as_bool())
      throw std::invalid_argument("v1 uses system time");
    enabled_ = declare_parameter("enable_flight", false);
    backend_ = declare_parameter<std::string>("backend", "sitl");
    // hardware has its own executable and requires a reviewed commissioning profile
    // the simulator executable still cannot enable a hardware backend
#ifdef UAM_HARDWARE_ADAPTER
    const bool commissioned = declare_parameter("commissioning_complete", false);
    if (backend_ != "hardware" || (enabled_ && !commissioned))
      throw std::invalid_argument("Hardware output requires hardware profile and commissioning_complete");
#else
    if (enabled_ && backend_ != "sitl")
      throw std::invalid_argument("Flight enabled only for reviewed SITL profile");
#endif

    // mode is immutable for the lifetime of this process
    // the runner verifies it agrees with the trajectory producer before takeoff
    rcl_interfaces::msg::ParameterDescriptor mode_description;
    mode_description.read_only = true;
    tracking_mode_ = declare_parameter<std::string>(
        "tracking_mode", "external_pd", mode_description);
    if (tracking_mode_ != "external_pd" && tracking_mode_ != "px4_tracking")
      throw std::invalid_argument("Unknown tracking_mode");
    battery_timeout_ = positive("battery_timeout_s", 2.0);
    minimum_battery_ = positive("minimum_battery_remaining", 0.25);
    master_low_battery_abort_ = declare_parameter<bool>(
        "master_low_battery_abort", true, mode_description);
    // charge warnings can be advisory while the numerical threshold and battery faults remain
    abort_on_battery_charge_warning_ = declare_parameter<bool>(
        "abort_on_battery_charge_warning", true, mode_description);
    abort_on_low_battery_warning_ = declare_parameter<bool>(
        "abort_on_low_battery_warning", true, mode_description);
    const int battery_id = declare_parameter("battery_id", 1);
    if (minimum_battery_ > 1.0 || battery_id < 1 || battery_id > 255)
      throw std::invalid_argument("Invalid battery threshold or id");
    battery_id_ = static_cast<uint8_t>(battery_id);

    // load the same motion limits used by the controller, then check them again here
    // a command being published does not by itself make it safe to forward
    height_ = positive("takeoff_height_m", 1.0);
    timeout_ = positive("state_timeout_s", 0.25);
    command_timeout_ = positive("command_timeout_s", 0.15);
    lease_timeout_ = positive("lease_timeout_s", 1.0);
    horizontal_ = positive("horizontal_acceleration_m_s2", 1.0);
    vertical_ = positive("vertical_acceleration_m_s2", 1.0);
    speed_ = positive("maximum_speed_m_s", 2.0);
    yaw_rate_limit_ = positive("maximum_yaw_rate_rad_s", 0.5);
    lower_ = vector_parameter("minimum_position_m", {-5, -5, -0.5});
    upper_ = vector_parameter("maximum_position_m", {5, 5, 5});
    for (unsigned i = 0; i < 3; ++i)
      if (lower_[i] >= upper_[i])
        throw std::invalid_argument("Invalid bounds");

    // target_system identifies the PX4 vehicle we intend to command
    const int target = declare_parameter("target_system", 1);
    if (target < 1 || target > 255)
      throw std::invalid_argument("Invalid PX4 system ID");
    target_ = static_cast<uint8_t>(target);
    // px4 telemetry is best effort. Matching that QoS lets us receive it
    // without asking the publisher for reliability it does not provide
    auto qos = rclcpp::SensorDataQoS();

    // cache normalized state for independent validity, bounds, and reset checks
    state_sub_ = create_subscription<State>("/uam/state", 10,
                                            [this](State::ConstSharedPtr s) {
                                              state_ = s;
                                              state_received_ = Clock::now();
                                            });

    // keep the most recent limited command and its receipt time
    acceleration_sub_ = create_subscription<Acceleration>(
        "/uam/command/limited", 10, [this](Acceleration::ConstSharedPtr c) {
          if (tracking_mode_ != "external_pd")
            return;
          // repeated commands never renew the receive watchdog
          if (acceleration_ && c->sequence_id == acceleration_->sequence_id &&
              c->header.stamp == acceleration_->header.stamp)
            return;
          acceleration_ = c;
          command_received_ = Clock::now();
        });

    // a separate reference input keeps PD requests out of PX4 tracking mode
    reference_sub_ = create_subscription<Reference>(
        "/uam/reference", 10, [this](Reference::ConstSharedPtr reference) {
          if (tracking_mode_ != "px4_tracking")
            return;
          if (reference_ && reference->sequence_id == reference_->sequence_id &&
              reference->header.stamp == reference_->header.stamp)
            return;
          reference_ = reference;
          reference_received_ = Clock::now();
        });

    // hardware requires fresh information from the configured primary battery
    // SITL keeps the same parameters but does not pretend its battery is a real pack
    battery_sub_ = create_subscription<Battery>(
        backend_ == "hardware" ? "/fmu/out/battery_status" : "/fmu/out/battery_status_v1", qos, [this](Battery::ConstSharedPtr battery) {
          if (battery->id != battery_id_)
            return;
          battery_ = battery;
          battery_received_ = Clock::now();
        });

    // px4 status confirms arming and mode changes, landing state confirms touchdown
    status_sub_ = create_subscription<Status>("/fmu/out/vehicle_status_v1", qos,
                                              [this](Status::ConstSharedPtr s) {
                                                status_ = s;
                                                status_received_ = Clock::now();
                                              });
    land_sub_ = create_subscription<Land>("/fmu/out/vehicle_land_detected", qos,
                                          [this](Land::ConstSharedPtr s) {
                                            land_ = s;
                                            land_received_ = Clock::now();
                                          });

    // acknowledgments say PX4 processed a request
    // we still use vehicle telemetry to confirm the requested state was reached
    ack_sub_ = create_subscription<Ack>(
        "/fmu/out/vehicle_command_ack", qos, [this](Ack::ConstSharedPtr ack) {
          RCLCPP_INFO(get_logger(),
                      "PX4 acknowledgment command=%u result=%u (status still "
                      "confirms completion)",
                      static_cast<unsigned>(ack->command),
                      static_cast<unsigned>(ack->result));
        });

    // these publishers are the only project path that writes PX4 flight inputs
    heartbeat_ = create_publisher<px4_msgs::msg::OffboardControlMode>(
        "/fmu/in/offboard_control_mode", 10);
    setpoint_ = create_publisher<px4_msgs::msg::TrajectorySetpoint>(
        "/fmu/in/trajectory_setpoint", 10);
    command_ = create_publisher<VehicleCommand>("/fmu/in/vehicle_command", 10);
    phase_pub_ =
        create_publisher<std_msgs::msg::String>("/uam/adapter/status", 10);

    // create one Trigger service per action using the same request handler
    // capture action by value so each callback remembers its own service name
    for (const auto &action :
         {"prepare", "offboard", "arm", "acceleration", "track", "land", "lease"}) {
      services_.push_back(create_service<Trigger>(
          std::string("/uam/adapter/") + action,
          [this, action](const std::shared_ptr<Trigger::Request>,
                         std::shared_ptr<Trigger::Response> response) {
            response->success = request(action, response->message);
          }));
    }

    // run the watchdog and setpoint publisher every 20 ms, or 50 Hz
    last_ros_ = now().seconds();
    last_tick_ = Clock::now();
    timer_ =
        create_wall_timer(std::chrono::milliseconds(20), [this] { tick(); });
    RCLCPP_WARN(get_logger(), "Flight output %s",
                enabled_ ? backend_.c_str() : "DISABLED");
  }

private:
  // small startup helpers reject malformed configuration before any flight begins
  double positive(const std::string &name, double value) {
    value = declare_parameter(name, value);
    if (!std::isfinite(value) || value <= 0)
      throw std::invalid_argument(name + " must be positive");
    return value;
  }

  // ros parameters use variable-length arrays, our vectors always have three values
  Vector vector_parameter(const std::string &name, std::vector<double> value) {
    value = declare_parameter(name, value);
    if (value.size() != 3)
      throw std::invalid_argument(name + " needs 3 values");
    Vector v{value[0], value[1], value[2]};
    if (!uam_core::finite_vector(v))
      throw std::invalid_argument(name + " must be finite");
    return v;
  }

  // steady_clock measures elapsed time without following wall-clock corrections
  double age(Clock::time_point time) const {
    return std::chrono::duration<double>(Clock::now() - time).count();
  }

  // confirm this status belongs to the configured vehicle and is still recent
  bool status_ok() {
    return status_ && status_->system_id == target_ &&
           age(status_received_) < 1.0 &&
           uam_core::sample_is_fresh(now().seconds(), status_->timestamp * 1e-6,
                                     1.0);
  }

  // check frame names, estimate validity, freshness, position bounds, and speed
  bool state_ok() {
    if (!state_ || age(state_received_) > timeout_)
      return false;
    Vector p{state_->position.x, state_->position.y, state_->position.z};
    Vector v{state_->velocity.x, state_->velocity.y, state_->velocity.z};
    return state_->header.frame_id == "odom" &&
           state_->child_frame_id == "base_link" && state_->time_sync_valid &&
           state_->attitude_valid && state_->position_xy_valid &&
           state_->position_z_valid && state_->velocity_xy_valid &&
           state_->velocity_z_valid &&
           uam_core::sample_is_fresh(
               now().seconds(), rclcpp::Time(state_->header.stamp).seconds(),
               timeout_) &&
           uam_core::inside_box(p, lower_, upper_) &&
           uam_core::finite_vector(v) && uam_core::magnitude(v) <= speed_;
  }
  // receiving a message is not enough: it must belong to this frame epoch,
  // still be within its lifetime, and respect the adapter limits
  bool command_ok() {
    if (!acceleration_ || !state_ || age(command_received_) > command_timeout_)
      return false;
    const auto &c = *acceleration_;
    const Vector a{c.acceleration.x, c.acceleration.y, c.acceleration.z};
    return c.header.frame_id == "odom" && c.frame_epoch == epoch_ &&
           uam_core::command_is_current(
               now().seconds(), rclcpp::Time(c.header.stamp).seconds(),
               rclcpp::Time(c.valid_until).seconds(), command_timeout_) &&
           uam_core::finite_vector(a) &&
           std::hypot(a[0], a[1]) <= horizontal_ + 1e-6 &&
           std::abs(a[2]) <= vertical_ + 1e-6 && std::isfinite(c.yaw) &&
           std::isfinite(c.yaw_rate) && std::abs(c.yaw_rate) <= yaw_rate_limit_;
  }

  bool reference_ok() {
    if (!reference_ || !state_ || age(reference_received_) > command_timeout_)
      return false;
    const auto &r = *reference_;
    return r.tracking_mode == "px4_tracking" && r.header.frame_id == "odom" &&
           r.frame_epoch == epoch_ && !r.segment_id.empty() &&
           uam_core::command_is_current(
               now().seconds(), rclcpp::Time(r.header.stamp).seconds(),
               rclcpp::Time(r.valid_until).seconds(), command_timeout_) &&
           reference_within_limits(
               {r.position.x, r.position.y, r.position.z},
               {r.velocity.x, r.velocity.y, r.velocity.z},
               {r.acceleration.x, r.acceleration.y, r.acceleration.z},
               r.yaw, r.yaw_rate, lower_, upper_, speed_, horizontal_, vertical_, yaw_rate_limit_);
  }

  bool battery_ok() {
    if (backend_ != "hardware")
      return true;
    return battery_ && age(battery_received_) <= battery_timeout_ &&
           uam_core::sample_is_fresh(now().seconds(), battery_->timestamp * 1e-6,
                                     battery_timeout_) &&
           battery_values_healthy(battery_->connected, battery_->warning, battery_->faults,
                                  battery_->is_powering_off, battery_->voltage_v,
                                  battery_->remaining, minimum_battery_, abort_on_low_battery_warning_,
                                  abort_on_battery_charge_warning_, master_low_battery_abort_);
  }

  bool forwarding() const {
    return phase_ == Phase::position || phase_ == Phase::acceleration || phase_ == Phase::tracking;
  }

  // construct a PX4 command request with explicit source and destination IDs
  // timestamps are ROS/system time in microseconds for the pinned DDS setup
  void send_command(uint16_t code, float p1 = 0, float p2 = 0) {
    if (!enabled_)
      return;
    VehicleCommand c{};
    c.timestamp = static_cast<uint64_t>(now().nanoseconds() / 1000);
    c.command = code;
    c.param1 = p1;
    c.param2 = p2;
    c.target_system = target_;
    c.target_component = 1;
    c.source_system = 255;
    c.source_component = 190;
    c.from_external = true;
    command_->publish(c);
  }

  void land(const std::string &reason) {
    // landing uses PX4's auto-land mode. We stop offboard heartbeats
    // immediately. Never force-disarm an airborne aircraft
    if (status_ok() && (status_->failsafe ||
        (seen_offboard_ && status_->nav_state != Status::NAVIGATION_STATE_OFFBOARD))) {
      phase_ = Phase::fault;
      reason_ = "PX4/operator already left offboard; no landing override";
      return;
    }
    phase_ = Phase::landing;
    reason_ = reason;
    landing_started_ = Clock::now();
    last_land_request_ = Clock::time_point{};
    RCLCPP_WARN(get_logger(), "Requesting landing: %s", reason.c_str());
  }

  // service callbacks arrive here and ask for a phase transition
  // returning true means the request was issued, not that PX4 has completed it
  bool request(const std::string &action, std::string &message) {
    if (!enabled_) {
      message = "Flight output disabled";
      return false;
    }

    // the Python supervisor renews this lease periodically
    // if it disappears, the timer will stop offboard output and request landing
    if (action == "lease") {
      lease_ = Clock::now();
      message = "Supervisor lease renewed";
      return true;
    }
    if (action == "land") {
      if (forwarding()) {
        land("Supervisor requested landing");
        message = "Landing requested";
        return true;
      }
      message = "No active flight owned by adapter";
      return phase_ == Phase::landing;
    }
    if (!status_ok() || !state_ok() || age(lease_) > lease_timeout_) {
      message = "Fresh state/status and supervisor lease required";
      return false;
    }
    if (!battery_ok()) {
      message = "Fresh healthy battery required (charge, warning, faults, connection)";
      return false;
    }
    if (status_->failsafe) {
      message = "PX4 reports failsafe";
      return false;
    }

    // begin only on a landed, disarmed aircraft
    // the takeoff target keeps current x/y and adds height in the ENU up direction
    if (action == "prepare") {
      if (phase_ != Phase::idle ||
          status_->arming_state != Status::ARMING_STATE_DISARMED || !land_ ||
          age(land_received_) > 2.0 || !land_->landed) {
        message = "Prepare requires idle, disarmed, landed aircraft";
        return false;
      }
      target_position_ = {state_->position.x, state_->position.y,
                          state_->position.z + height_};
      if (!uam_core::inside_box(target_position_, lower_, upper_)) {
        message = "Takeoff target outside bounds";
        return false;
      }
      const auto &q = state_->orientation;
      yaw_ = yaw_from_quaternion({q.w, q.x, q.y, q.z});
      epoch_ = state_->frame_epoch;
      phase_ = Phase::position;
      prepared_ = Clock::now();
      seen_offboard_ = false;
      message = "Position setpoint stream started";
      return true;
    }

    // px4 must receive a setpoint stream before we ask it to enter offboard mode
    if (action == "offboard" && phase_ == Phase::position &&
        age(prepared_) >= 1.2) {
      send_command(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1, 6);
      message = "Offboard requested; wait for telemetry";
      return true;
    }

    // use normal arming only after PX4 confirms offboard mode and preflight readiness
    if (action == "arm" && phase_ == Phase::position &&
        status_->nav_state == Status::NAVIGATION_STATE_OFFBOARD &&
        status_->pre_flight_checks_pass) {
      send_command(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1);
      message = "Arm requested; wait for telemetry";
      return true;
    }

    // switch control level only after we have a fresh command from our controller
    if (action == "track" && tracking_mode_ == "px4_tracking" &&
        phase_ == Phase::position && reference_ok() &&
        status_->arming_state == Status::ARMING_STATE_ARMED &&
        status_->nav_state == Status::NAVIGATION_STATE_OFFBOARD) {
      // the controller captured its initial hold from the current estimate
      // reject an unexpected jump at this first handover, even if inside the workspace
      const Vector error{reference_->position.x - state_->position.x,
                         reference_->position.y - state_->position.y,
                         reference_->position.z - state_->position.z};
      if (uam_core::magnitude(error) >= 0.15) {
        message = "Initial reference must be near the current estimate";
        return false;
      }
      phase_ = Phase::tracking;
      message = "PX4 trajectory tracking enabled";
      return true;
    }
    if (action == "acceleration" && tracking_mode_ == "external_pd" && phase_ == Phase::position &&
        status_->arming_state == Status::ARMING_STATE_ARMED &&
        status_->nav_state == Status::NAVIGATION_STATE_OFFBOARD &&
        command_ok()) {
      phase_ = Phase::acceleration;
      message = "Acceleration forwarding enabled";
      return true;
    }
    message = "Phase or readiness condition not satisfied";
    return false;
  }

  // first check whether it is still appropriate to control, then decide what to publish
  void tick() {
    const double ros = now().seconds();
    const auto steady = Clock::now();
    const bool jumped =
        std::abs((ros - last_ros_) -
                 std::chrono::duration<double>(steady - last_tick_).count()) >
        0.1;
    last_ros_ = ros;
    last_tick_ = steady;
    if (forwarding()) {
      // if PX4/operator selects another mode, relinquish rather than fight it
      if (status_ok() &&
          status_->nav_state == Status::NAVIGATION_STATE_OFFBOARD)
        seen_offboard_ = true;
      if (seen_offboard_ && status_ok() &&
          status_->nav_state != Status::NAVIGATION_STATE_OFFBOARD) {
        phase_ = Phase::fault;
        reason_ = "PX4 left offboard; authority relinquished";
      } else if (!battery_ok()) {
        land("Battery missing, stale, low, or reporting a warning/fault");
      } else if (jumped || !status_ok() || !state_ok() ||
                 state_->frame_epoch != epoch_ ||
                 age(lease_) > lease_timeout_ ||
                 (phase_ == Phase::acceleration && !command_ok()) ||
                 (phase_ == Phase::tracking && !reference_ok())) {
        land("State/command/lease expired, reset, or clock changed");
      } else if (status_->failsafe) {
        phase_ = Phase::fault;
        reason_ = "PX4 failsafe; authority relinquished";
      }
    }

    // landing is a separate phase with no offboard setpoint stream
    // retry the land request for a bounded interval until PX4 confirms auto-land
    if (phase_ == Phase::landing) {
      if (status_ok() && land_ && age(land_received_) < 2.0 && land_->landed &&
          status_->arming_state == Status::ARMING_STATE_DISARMED) {
        phase_ = Phase::idle;
        reason_ = "Landed and disarmed";
      } else if (status_ok() &&
                 status_->nav_state == Status::NAVIGATION_STATE_AUTO_LAND) {
        // px4 accepted landing. Do not keep overriding mode commands
      } else if (status_ok() && (status_->failsafe ||
                 status_->nav_state != Status::NAVIGATION_STATE_OFFBOARD)) {
        phase_ = Phase::fault;
        reason_ = "Pilot/PX4 selected another mode during landing handover";
      } else if (age(landing_started_) > 5.0) {
        phase_ = Phase::fault;
        reason_ = "Landing mode not confirmed; check PX4 failsafe/operator";
      } else if (age(last_land_request_) > 0.5) {
        send_command(VehicleCommand::VEHICLE_CMD_NAV_LAND);
        last_land_request_ = steady;
      }
    }
    if (enabled_ && forwarding())
      publish_setpoint();

    // publish a human-readable phase for the supervisor and the experiment log
    std_msgs::msg::String status;
    switch (phase_) {
    case Phase::idle:
      status.data = "idle";
      break;
    case Phase::position:
      status.data = "position";
      break;
    case Phase::acceleration:
      status.data = "acceleration";
      break;
    case Phase::tracking:
      status.data = "tracking";
      break;
    case Phase::landing:
      status.data = "landing";
      break;
    case Phase::fault:
      status.data = "fault: " + reason_;
      break;
    }
    phase_pub_->publish(status);
  }

  // position mode uses PX4 position control for takeoff
  // acceleration mode leaves position and velocity unset so our PD closes those loops
  void publish_setpoint() {
    const uint64_t timestamp =
        static_cast<uint64_t>(now().nanoseconds() / 1000);
    px4_msgs::msg::OffboardControlMode mode{};
    mode.timestamp = timestamp;

    // these flags tell PX4 which control level the accompanying setpoint uses
    mode.position = phase_ == Phase::position || phase_ == Phase::tracking;
    mode.acceleration = phase_ == Phase::acceleration;
    px4_msgs::msg::TrajectorySetpoint setpoint{};
    setpoint.timestamp = timestamp;
    // zero would be a real setpoint. NaN tells PX4 that we are deliberately
    // not commanding that quantity, so its higher-level loop is bypassed
    const float unused = std::numeric_limits<float>::quiet_NaN();
    setpoint.position.fill(unused);
    setpoint.velocity.fill(unused);
    setpoint.acceleration.fill(unused);
    setpoint.jerk.fill(unused);
    if (phase_ == Phase::position) {
      const auto ned =
          ned_to_enu(target_position_); // this transform is its own inverse
      for (unsigned i = 0; i < 3; ++i)
        setpoint.position[i] = static_cast<float>(ned[i]);
      setpoint.yaw = static_cast<float>(enu_yaw_to_ned(yaw_));
      setpoint.yawspeed = 0;
    } else if (phase_ == Phase::tracking) {
      const auto &r = *reference_;
      // ENU x/east becomes NED y/east, ENU y/north becomes NED x/north
      // up becomes down, and the same world-frame mapping applies to p, v, and a
      const auto p = ned_to_enu({r.position.x, r.position.y, r.position.z});
      const auto v = ned_to_enu({r.velocity.x, r.velocity.y, r.velocity.z});
      const auto a = ned_to_enu({r.acceleration.x, r.acceleration.y, r.acceleration.z});
      for (unsigned i = 0; i < 3; ++i) {
        setpoint.position[i] = static_cast<float>(p[i]);
        setpoint.velocity[i] = static_cast<float>(v[i]);
        // future bounded learned compensation belongs before validation here
        // today this is only the analytic trajectory feedforward, with no PD added
        setpoint.acceleration[i] = static_cast<float>(a[i]);
      }
      setpoint.yaw = static_cast<float>(enu_yaw_to_ned(r.yaw));
      setpoint.yawspeed = static_cast<float>(-r.yaw_rate);
    } else {
      const auto &c = *acceleration_;
      const auto ned =
          ned_to_enu({c.acceleration.x, c.acceleration.y, c.acceleration.z});
      for (unsigned i = 0; i < 3; ++i)
        setpoint.acceleration[i] = static_cast<float>(ned[i]);
      setpoint.yaw = static_cast<float>(enu_yaw_to_ned(c.yaw));

      // heading increases in opposite directions in ENU and NED, so yaw rate changes sign
      setpoint.yawspeed = static_cast<float>(-c.yaw_rate);
      // do not add gravity. PX4 supplies hover compensation internally
    }
    setpoint_->publish(setpoint);
    heartbeat_->publish(mode);
  }

  // configuration, phase, cached inputs, and watchdog timestamps persist between callbacks
  bool enabled_, seen_offboard_{false};
  std::string backend_, reason_, tracking_mode_;
  double battery_timeout_, minimum_battery_;
  bool master_low_battery_abort_;
  bool abort_on_low_battery_warning_;
  bool abort_on_battery_charge_warning_;
  uint8_t battery_id_{};
  uint8_t target_{};
  uint32_t epoch_{};
  double height_, timeout_, command_timeout_, lease_timeout_, horizontal_,
      vertical_, speed_, yaw_rate_limit_, yaw_{}, last_ros_{};
  Vector lower_, upper_, target_position_{};
  Phase phase_{Phase::idle};
  State::ConstSharedPtr state_;
  Status::ConstSharedPtr status_;
  Land::ConstSharedPtr land_;
  Acceleration::ConstSharedPtr acceleration_;
  Reference::ConstSharedPtr reference_;
  Battery::ConstSharedPtr battery_;
  Clock::time_point reference_received_{}, battery_received_{};
  Clock::time_point state_received_{}, status_received_{}, land_received_{},
      command_received_{}, lease_{}, prepared_{}, last_tick_{},
      landing_started_{}, last_land_request_{};

  // ros handles must remain owned by the node to keep communication active
  rclcpp::Subscription<State>::SharedPtr state_sub_;
  rclcpp::Subscription<Reference>::SharedPtr reference_sub_;
  rclcpp::Subscription<Battery>::SharedPtr battery_sub_;
  rclcpp::Subscription<Status>::SharedPtr status_sub_;
  rclcpp::Subscription<Land>::SharedPtr land_sub_;
  rclcpp::Subscription<Ack>::SharedPtr ack_sub_;
  rclcpp::Subscription<Acceleration>::SharedPtr acceleration_sub_;
  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr heartbeat_;
  rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr setpoint_;
  rclcpp::Publisher<VehicleCommand>::SharedPtr command_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr phase_pub_;
  std::vector<rclcpp::Service<Trigger>::SharedPtr> services_;
  rclcpp::TimerBase::SharedPtr timer_;
};
} // namespace uam_px4

// construct the adapter and let ROS process its subscriptions, services, and timer
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<uam_px4::CommandAdapterNode>());
  } catch (const std::exception &e) {
    RCLCPP_FATAL(rclcpp::get_logger("command_adapter"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
