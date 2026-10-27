// this is the ROS wrapper around TJ's controller. The equations stay in
// uam_core. We sample a reference, calculate a request, then limit it before
// publishing
#include <chrono>
#include <cmath>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <uam_core/core.hpp>
#include <uam_core/runtime.hpp>
#include <uam_interfaces/msg/acceleration_yaw_command.hpp>
#include <uam_interfaces/msg/controller_diagnostics.hpp>
#include <uam_interfaces/msg/estimated_state.hpp>
#include <uam_interfaces/msg/trajectory_reference.hpp>
#include <vector>

namespace uam_control {

// this class owns the ROS connections and the numerical controller objects
// ros invokes the callbacks for us while main is spinning
class ControllerNode : public rclcpp::Node {

  // these aliases save us from repeating the full ROS message names
  using State = uam_interfaces::msg::EstimatedState;
  using Command = uam_interfaces::msg::AccelerationYawCommand;
  using Reference = uam_interfaces::msg::TrajectoryReference;
  using Diagnostics = uam_interfaces::msg::ControllerDiagnostics;
  using Trigger = std_srvs::srv::Trigger;
  using Clock = std::chrono::steady_clock;

public:
  ControllerNode() : Node("controller") {
    if (get_parameter("use_sim_time").as_bool())
      throw std::invalid_argument("v1 uses system time");

    // read the configuration once at startup and construct the PD controller
    // each gain vector has one value for x, y, and z
    const auto kp = vector_parameter("kp", {1.0, 1.0, 1.0});
    const auto kv = vector_parameter("kv", {1.5, 1.5, 1.5});
    controller_ =
        std::make_unique<uam_core::PdController>(uam_core::PdConfig{kp, kv});

    // these bounds describe the allowed workspace in the normalized ENU frame
    lower_ = vector_parameter("minimum_position_m", {-5, -5, -0.5});
    upper_ = vector_parameter("maximum_position_m", {5, 5, 5});
    for (unsigned i = 0; i < 3; ++i)
      if (lower_[i] >= upper_[i])
        throw std::invalid_argument("Invalid bounds");
    horizontal_ = positive("horizontal_acceleration_m_s2", 1.0);
    vertical_ = positive("vertical_acceleration_m_s2", 1.0);
    speed_ = positive("maximum_speed_m_s", 2.0);
    timeout_ = positive("state_timeout_s", 0.25);
    ttl_ = positive("command_timeout_s", 0.15);

    // the trajectory is configured here, but it does not start until the run service is called
    duration_ = positive("duration_s", 6.0);
    displacement_ = declare_parameter("displacement_m", 0.5);
    axis_ = declare_parameter("axis", 0);
    if (axis_ < 0 || axis_ > 2 || !std::isfinite(displacement_))
      throw std::invalid_argument("Invalid trajectory");
    // the quintic's maximum speed is 1.875 * distance / duration
    if (1.875 * std::abs(displacement_) / duration_ > speed_)
      throw std::invalid_argument("Reference exceeds speed limit");

    // save the newest estimate whenever a message arrives
    // [this] lets the lambda access this object, much like a normal member method
    // we also save monotonic receipt time so a stalled stream cannot look healthy
    state_sub_ = create_subscription<State>("/uam/state", 10,
                                            [this](State::ConstSharedPtr s) {
                                              state_ = s;
                                              received_ = Clock::now();
                                            });

    // publish the desired motion separately from the acceleration command
    // this makes it possible to inspect what we wanted and what we actually requested
    reference_pub_ = create_publisher<Reference>("/uam/reference", 10);
    requested_pub_ = create_publisher<Command>("/uam/command/requested", 10);
    limited_pub_ = create_publisher<Command>("/uam/command/limited", 10);
    diagnostics_pub_ =
        create_publisher<Diagnostics>("/uam/controller/diagnostics", 10);
    status_pub_ =
        create_publisher<std_msgs::msg::String>("/uam/controller/status", 10);

    // the hold service captures the current position and heading as a fixed target
    // the request has no fields because all it asks us to do is start holding here
    hold_service_ = create_service<Trigger>(
        "/uam/controller/hold", [this](const std::shared_ptr<Trigger::Request>,
                                       std::shared_ptr<Trigger::Response> r) {
          if (!state_ok()) {
            r->message = "Fresh valid state required";
            return;
          }
          start_ = {state_->position.x, state_->position.y, state_->position.z};
          if (!uam_core::inside_box(start_, lower_, upper_)) {
            r->message = "Start outside bounds";
            return;
          }

          // extract heading from the normalized body-to-world quaternion
          // roll and pitch are not trajectory targets here, PX4 handles those downstream
          const auto &q = state_->orientation;
          yaw_ = std::atan2(2 * (q.w * q.z + q.x * q.y),
                            1 - 2 * (q.y * q.y + q.z * q.z));

          // remember which continuous estimator frame this target belongs to
          // a later reset means we can no longer assume the old target has the same meaning
          epoch_ = state_->frame_epoch;
          hold_ = std::make_unique<uam_core::HoldTrajectory>(
              uam_core::HoldConfig{start_, yaw_});
          active_ = true;
          moving_ = false;
          fault_.clear();
          r->success = true;
          r->message = "Hold initialized from current estimate";
        });

    // only start a move from an already initialized hold
    // check the endpoint before allocating the trajectory and starting its clock
    run_service_ = create_service<Trigger>(
        "/uam/controller/run", [this](const std::shared_ptr<Trigger::Request>,
                                      std::shared_ptr<Trigger::Response> r) {
          if (!active_ || moving_ || !state_ok() ||
              state_->frame_epoch != epoch_) {
            r->message = "Initialize a healthy hold before starting";
            return;
          }
          auto end = start_;
          end[axis_] += displacement_;
          if (!uam_core::inside_box(end, lower_, upper_)) {
            r->message = "Endpoint outside bounds";
            return;
          }
          // start from the existing hold reference, not a new moving estimate
          trajectory_ = std::make_unique<uam_core::SmoothAxisTrajectory>(
              uam_core::SmoothAxisConfig{start_, static_cast<unsigned>(axis_),
                                         displacement_, duration_, yaw_});
          started_ = Clock::now();
          moving_ = true;
          r->success = true;
          r->message = "Trajectory started";
        });

    // stopping means no more controller commands, not a zero acceleration command
    // the supervisor requests landing separately through the PX4 adapter
    stop_service_ = create_service<Trigger>(
        "/uam/controller/stop", [this](const std::shared_ptr<Trigger::Request>,
                                       std::shared_ptr<Trigger::Response> r) {
          active_ = false;
          moving_ = false;
          r->success = true;
          r->message = "Controller output stopped";
        });

    // use a 20 ms timer for a 50 Hz update rate
    // we keep both clocks so a system-time jump can be detected
    last_ros_ = now().seconds();
    last_tick_ = Clock::now();
    timer_ =
        create_wall_timer(std::chrono::milliseconds(20), [this] { tick(); });
  }

private:
  // turn a variable-length ROS parameter array into our fixed three-element vector
  uam_core::Vec3 vector_parameter(const std::string &name,
                                  std::vector<double> initial) {
    auto v = declare_parameter<std::vector<double>>(name, initial);
    if (v.size() != 3)
      throw std::invalid_argument(name + " must have three elements");
    uam_core::Vec3 result{v[0], v[1], v[2]};
    if (!uam_core::finite_vector(result))
      throw std::invalid_argument(name + " must be finite");
    return result;
  }

  // reject invalid scalar settings at startup rather than discovering them in flight
  double positive(const std::string &name, double initial) {
    double v = declare_parameter(name, initial);
    if (!std::isfinite(v) || v <= 0)
      throw std::invalid_argument(name + " must be positive");
    return v;
  }

  // both the measurement timestamp and the local receipt time must be recent
  // short-circuit evaluation means state_ is checked before we dereference it
  bool state_ok() {
    return state_ && state_->header.frame_id == "odom" &&
           state_->child_frame_id == "base_link" && state_->time_sync_valid &&
           state_->attitude_valid && state_->position_xy_valid &&
           state_->position_z_valid && state_->velocity_xy_valid &&
           state_->velocity_z_valid &&
           uam_core::sample_is_fresh(
               now().seconds(), rclcpp::Time(state_->header.stamp).seconds(),
               timeout_) &&
           std::chrono::duration<double>(Clock::now() - received_).count() <=
               timeout_;
  }

  // latch the controller inactive and publish why it stopped
  // a new hold request is needed to explicitly initialize control again
  void fail(const std::string &reason) {
    active_ = false;
    moving_ = false;
    fault_ = reason;

    // a rejected update still gets a diagnostic message, but never a usable command
    Diagnostics d;
    d.header.stamp = now();
    d.command_valid = false;
    d.rejection_reason = reason;
    diagnostics_pub_->publish(d);
    RCLCPP_ERROR(get_logger(), "Controller stopped: %s", reason.c_str());
  }

  // copy a numerical vector into the named fields of a ROS message
  static geometry_msgs::msg::Vector3 vector_message(const uam_core::Vec3 &v) {
    geometry_msgs::msg::Vector3 m;
    m.x = v[0];
    m.y = v[1];
    m.z = v[2];
    return m;
  }

  // this is one complete controller update
  // check input, sample the trajectory, calculate PD, limit, then publish
  void tick() {
    const auto steady = Clock::now();
    const double ros = now().seconds();
    const double steady_dt =
        std::chrono::duration<double>(steady - last_tick_).count();
    if (active_ && std::abs((ros - last_ros_) - steady_dt) > 0.1)
      fail("System clock jumped");
    last_ros_ = ros;
    last_tick_ = steady;

    // report the current phase even when no control command is being produced
    std_msgs::msg::String status;
    status.data = active_ ? (moving_ ? "trajectory" : "hold")
                          : (fault_.empty() ? "idle" : "fault: " + fault_);
    status_pub_->publish(status);
    if (!active_)
      return;
    if (!state_ok() || state_->frame_epoch != epoch_) {
      fail("State invalid, stale, or reset");
      return;
    }
    // pull just position and velocity out of the ROS message. The numerical
    // controller does not need to know anything about ROS or PX4
    uam_core::TranslationalState actual{
        {state_->position.x, state_->position.y, state_->position.z},
        {state_->velocity.x, state_->velocity.y, state_->velocity.z}};
    if (!uam_core::inside_box(actual.position, lower_, upper_) ||
        !uam_core::finite_vector(actual.velocity) ||
        uam_core::magnitude(actual.velocity) > speed_) {
      fail("Measured state exceeded bounds/speed");
      return;
    }
    // time tells the trajectory where we WANT to be. Measured state tells
    // the PD controller how far we are from that moving target
    const double elapsed =
        moving_ ? std::chrono::duration<double>(steady - started_).count() : 0;
    auto sampled =
        moving_ ? trajectory_->sample(elapsed) : hold_->sample(elapsed);
    if (sampled.status != uam_core::Status::ok || !sampled.value) {
      fail("Trajectory calculation failed");
      return;
    }
    const auto &sample = *sampled.value;
    auto computed = controller_->compute(actual, sample);
    if (computed.status != uam_core::Status::ok || !computed.value) {
      fail("PD calculation failed");
      return;
    }
    const auto &output = *computed.value;
    // keep both versions: the math result is useful for analysis, while only
    // the bounded command is offered to the aircraft adapter
    const auto bounded = uam_core::limit_acceleration(output.acceleration,
                                                      horizontal_, vertical_);
    const auto stamp = now();
    const auto expiry = stamp + rclcpp::Duration::from_seconds(ttl_);
    // ids let us match a command to the exact state and reference later
    // expiry prevents an old command from being reused indefinitely
    Reference ref;
    ref.header.stamp = stamp;
    ref.header.frame_id = "odom";
    ref.sequence_id = ++sequence_;
    ref.frame_epoch = epoch_;
    ref.trajectory_time_s = elapsed;
    ref.valid_until = expiry;
    ref.position.x = sample.position[0];
    ref.position.y = sample.position[1];
    ref.position.z = sample.position[2];
    ref.velocity = vector_message(sample.velocity);
    ref.acceleration = vector_message(sample.acceleration);
    ref.yaw = sample.yaw;
    ref.yaw_rate = sample.yaw_rate;
    reference_pub_->publish(ref);
    Command command;
    command.header = ref.header;
    command.valid_until = expiry;
    command.sequence_id = sequence_;
    command.state_sequence_id = state_->sequence_id;
    command.reference_sequence_id = ref.sequence_id;
    command.frame_epoch = epoch_;
    command.acceleration = vector_message(output.acceleration);
    command.yaw = output.yaw;
    command.yaw_rate = output.yaw_rate;
    requested_pub_->publish(command);
    command.acceleration = vector_message(bounded);
    limited_pub_->publish(command);
    Diagnostics d;
    d.header = ref.header;

    // include the individual PD terms so plots can explain where a command came from
    d.command_sequence_id = sequence_;
    d.state_sequence_id = state_->sequence_id;
    d.reference_sequence_id = ref.sequence_id;
    d.position_error = vector_message(output.position_error);
    d.velocity_error = vector_message(output.velocity_error);
    d.feedforward = vector_message(output.feedforward);
    d.proportional = vector_message(output.proportional);
    d.velocity_feedback = vector_message(output.velocity_feedback);
    d.requested_acceleration = vector_message(output.acceleration);
    d.limited_acceleration = vector_message(bounded);
    d.horizontal_acceleration_limited = bounded[0] != output.acceleration[0] ||
                                        bounded[1] != output.acceleration[1];
    d.vertical_acceleration_limited = bounded[2] != output.acceleration[2];
    d.command_valid = true;
    d.state_age_s = ros - rclcpp::Time(state_->header.stamp).seconds();
    d.reference_age_s = 0;
    diagnostics_pub_->publish(d);
  }

  // these smart pointers own the numerical objects and clean them up automatically
  // the trajectory objects are constructed when their services are called
  std::unique_ptr<uam_core::PdController> controller_;
  std::unique_ptr<uam_core::HoldTrajectory> hold_;
  std::unique_ptr<uam_core::SmoothAxisTrajectory> trajectory_;
  uam_core::Vec3 lower_, upper_, start_{};
  double horizontal_, vertical_, speed_, timeout_, ttl_, duration_,
      displacement_, yaw_{}, last_ros_{};
  int axis_;
  bool active_{false}, moving_{false};
  std::string fault_;
  uint32_t epoch_{};
  uint64_t sequence_{};

  // keep the latest immutable state message and the times needed by the watchdog
  State::ConstSharedPtr state_;
  Clock::time_point received_{}, started_{}, last_tick_{};

  // keep ROS handles alive for as long as this node exists
  rclcpp::Subscription<State>::SharedPtr state_sub_;
  rclcpp::Publisher<Reference>::SharedPtr reference_pub_;
  rclcpp::Publisher<Command>::SharedPtr requested_pub_, limited_pub_;
  rclcpp::Publisher<Diagnostics>::SharedPtr diagnostics_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Service<Trigger>::SharedPtr hold_service_, run_service_,
      stop_service_;
  rclcpp::TimerBase::SharedPtr timer_;
};
} // namespace uam_control

// initialize ROS, construct one node, and let ROS dispatch its callbacks
// startup errors are logged and returned as a failing process exit code
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<uam_control::ControllerNode>());
  } catch (const std::exception &e) {
    RCLCPP_FATAL(rclcpp::get_logger("controller"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
