// this node owns trajectory timing and selects who closes the feedback loop
// PX4 tracking publishes references, while external PD also publishes acceleration commands
// the numerical trajectory and PD equations stay in uam_core
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <uam_core/core.hpp>
#include <uam_core/runtime.hpp>
#include <uam_interfaces/msg/acceleration_yaw_command.hpp>
#include <uam_interfaces/msg/controller_diagnostics.hpp>
#include <uam_interfaces/msg/estimated_state.hpp>
#include <uam_interfaces/msg/trajectory_reference.hpp>
#include <vector>
#include <uam_interfaces/srv/start_segment.hpp>
#include <uam_interfaces/srv/retreat_early.hpp>

namespace uam_control {

// this class owns the ROS connections and the numerical controller objects
// ros invokes the callbacks for us while main is spinning
class ControllerNode : public rclcpp::Node {

  // these aliases save us from repeating the full ROS message names
  using State = uam_interfaces::msg::EstimatedState;
  using Command = uam_interfaces::msg::AccelerationYawCommand;
  using Reference = uam_interfaces::msg::TrajectoryReference;
  using Diagnostics = uam_interfaces::msg::ControllerDiagnostics;
  using StartSegment = uam_interfaces::srv::StartSegment;
  using RetreatEarly = uam_interfaces::srv::RetreatEarly;
  using Trigger = std_srvs::srv::Trigger;
  using Clock = std::chrono::steady_clock;

public:
  ControllerNode() : Node("controller") {
    if (get_parameter("use_sim_time").as_bool())
      throw std::invalid_argument("v1 uses system time");

    // keep the old mode available for direct node users and explicit comparisons
    // experiment profiles select px4_tracking through the shared launch file
    rcl_interfaces::msg::ParameterDescriptor mode_description;
    mode_description.read_only = true;
    tracking_mode_ = declare_parameter<std::string>(
        "tracking_mode", "external_pd", mode_description);
    if (tracking_mode_ != "external_pd" && tracking_mode_ != "px4_tracking")
      throw std::invalid_argument("Unknown tracking_mode");

    // read the configuration once at startup and construct the PD controller
    // each gain vector has one value for x, y, and z
    const auto kp = vector_parameter("kp", {1.0, 1.0, 1.0});
    const auto kv = vector_parameter("kv", {1.5, 1.5, 1.5});
    if (tracking_mode_ == "external_pd")
      controller_ = std::make_unique<uam_core::PdController>(uam_core::PdConfig{kp, kv});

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
          if (active_) {
            r->message = "Stop the controller before capturing a new initial hold";
            return;
          }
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
          trajectory_ = std::make_unique<uam_core::HoldTrajectory>(
              uam_core::HoldConfig{start_, yaw_});
          active_ = true;
          started_ = Clock::now();
          segment_id_ = "initial_hold";
          trajectory_type_ = "hold";
          endpoint_ = start_;
          fault_.clear();
          r->success = true;
          r->message = "Hold initialized from current estimate";
        });

    // segment requests contain intent, while this node owns the 50 Hz trajectory clock
    segment_service_ = create_service<StartSegment>(
        "/uam/controller/start_segment",
        [this](const std::shared_ptr<StartSegment::Request> request,
               std::shared_ptr<StartSegment::Response> response) {
          start_segment(*request, *response);
        });
    retreat_service_ = create_service<RetreatEarly>(
        "/uam/controller/retreat_early",
        [this](const std::shared_ptr<RetreatEarly::Request> request,
               std::shared_ptr<RetreatEarly::Response> response) {
          auto *path = dynamic_cast<uam_core::ApproachRetreatTrajectory *>(trajectory_.get());
          const auto now_ns = now().nanoseconds();
          if (!active_ || !path || !state_ok() || state_->frame_epoch != epoch_ ||
              request->frame_epoch != epoch_ || request->segment_id != segment_id_ ||
              request->valid_until_ns <= now_ns || request->valid_until_ns > now_ns + 100000000) {
            response->message = "Expected a fresh request for the active approach segment";
            return;
          }
          const double elapsed = std::chrono::duration<double>(Clock::now() - started_).count();
          response->success = path->request_early_retreat(elapsed, horizontal_, vertical_);
          response->message = response->success
              ? "Early retreat accepted; braking duration " + std::to_string(path->brake_duration_s()) + " s"
              : "Continuing scheduled trajectory";
        });

    // stopping means no more controller commands, not a zero acceleration command
    // the supervisor requests landing separately through the PX4 adapter
    stop_service_ = create_service<Trigger>(
        "/uam/controller/stop", [this](const std::shared_ptr<Trigger::Request>,
                                       std::shared_ptr<Trigger::Response> r) {
          active_ = false;
          trajectory_.reset();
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
  // reject a request without interrupting the reference that is already running
  void start_segment(const StartSegment::Request &request, StartSegment::Response &response) {
    if (!active_ || !state_ok() || request.frame_epoch != epoch_ || state_->frame_epoch != epoch_) {
      response.message = "Initialize a healthy hold in the current frame first";
      return;
    }
    const double elapsed = std::chrono::duration<double>(Clock::now() - started_).count();
    if (elapsed < trajectory_->duration_s()) {
      response.message = "Previous segment has not finished";
      return;
    }
    if (request.segment_id.empty() || request.segment_id == segment_id_ ||
        !std::isfinite(request.duration_s) || request.duration_s <= 0) {
      response.message = "New segment id and positive finite duration required";
      return;
    }
    uam_core::Vec3 end{request.endpoint.x, request.endpoint.y, request.endpoint.z};
    if (!uam_core::finite_vector(end) || !uam_core::inside_box(end, lower_, upper_)) {
      response.message = "Endpoint is invalid or outside bounds";
      return;
    }
    const uam_core::Vec3 position{state_->position.x, state_->position.y, state_->position.z};
    const uam_core::Vec3 velocity{state_->velocity.x, state_->velocity.y, state_->velocity.z};
    uam_core::Vec3 error{}, displacement{};
    for (unsigned i = 0; i < 3; i++) {
      error[i] = position[i] - endpoint_[i];
      displacement[i] = end[i] - endpoint_[i];
    }
    if (!uam_core::finite_vector(position) || !uam_core::finite_vector(velocity) ||
        uam_core::magnitude(error) >= 0.15 ||
        uam_core::magnitude(velocity) >= 0.2) {
      response.message = "Settle at the previous endpoint before starting another segment";
      return;
    }
    const auto motion_within_limits = [this](const uam_core::Vec3 &delta, double duration) {
      const double peak_speed = 1.875 * uam_core::magnitude(delta) / duration;
      const double factor = (10 * std::sqrt(3.0) / 3) / duration / duration;
      return std::isfinite(factor) && std::isfinite(peak_speed) && peak_speed <= speed_ &&
             factor * std::hypot(delta[0], delta[1]) < horizontal_ &&
             factor * std::abs(delta[2]) < vertical_;
    };
    std::unique_ptr<uam_core::Trajectory> next;
    try {
      if (request.trajectory_type == "hold") {
        if (uam_core::magnitude(displacement) > 1e-9) {
          response.message = "Hold must retain the previous endpoint";
          return;
        }
        next = std::make_unique<uam_core::HoldTrajectory>(
            uam_core::HoldConfig{endpoint_, yaw_, request.duration_s});
      } else if (request.trajectory_type == "smooth_move") {
        if (!motion_within_limits(displacement, request.duration_s)) {
          response.message = "Reference exceeds speed or acceleration limits";
          return;
        }
        next = std::make_unique<uam_core::SmoothTranslationTrajectory>(
            uam_core::SmoothTranslationConfig{endpoint_, end, request.duration_s, yaw_});
      } else if (request.trajectory_type == "approach_retreat") {
        const uam_core::Vec3 turnaround{request.turnaround.x, request.turnaround.y, request.turnaround.z};
        if (end != endpoint_ || turnaround == endpoint_ || !uam_core::finite_vector(turnaround) ||
            !uam_core::inside_box(turnaround, lower_, upper_) ||
            !std::isfinite(request.retreat_duration_s) || request.retreat_duration_s <= 0) {
          response.message = "Approach and retreat require a bounded turnaround and return to the start";
          return;
        }
        const uam_core::Vec3 approach{turnaround[0] - end[0], turnaround[1] - end[1],
                                      turnaround[2] - end[2]};
        // both legs travel the same distance, so check the shorter leg's peaks
        if (!motion_within_limits(approach, std::min(request.duration_s, request.retreat_duration_s))) {
          response.message = "Reference exceeds speed or acceleration limits";
          return;
        }
        next = std::make_unique<uam_core::ApproachRetreatTrajectory>(
            end, turnaround, request.duration_s, request.retreat_duration_s, yaw_);
      } else {
        response.message = "Unknown trajectory type";
        return;
      }
    } catch (const std::exception &error) {
      response.message = error.what();
      return;
    }
    trajectory_ = std::move(next);
    endpoint_ = end;
    segment_id_ = request.segment_id;
    trajectory_type_ = request.trajectory_type;
    started_ = Clock::now();
    response.success = true;
    response.message = "Segment accepted";
  }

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
    trajectory_.reset();
    fault_ = reason;

    // a rejected update still gets a diagnostic message, but never a usable command
    Diagnostics d;
    d.header.stamp = now();
    d.tracking_mode = tracking_mode_;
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
    status.data = active_ ? trajectory_type_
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
    const double elapsed = std::chrono::duration<double>(steady - started_).count();
    auto sampled = trajectory_->sample(elapsed);
    if (sampled.status != uam_core::Status::ok || !sampled.value) {
      fail("Trajectory calculation failed");
      return;
    }
    const auto &sample = *sampled.value;
    // the trajectory must remain internally consistent, so reject an invalid
    // sample rather than clipping position, velocity, and acceleration separately
    if (!uam_core::inside_box(sample.position, lower_, upper_) ||
        uam_core::magnitude(sample.velocity) > speed_ ||
        std::hypot(sample.acceleration[0], sample.acceleration[1]) > horizontal_ + 1e-6 ||
        std::abs(sample.acceleration[2]) > vertical_ + 1e-6) {
      fail("Reference exceeded bounds/speed/acceleration");
      return;
    }
    uam_core::PdOutput output{};
    if (tracking_mode_ == "external_pd") {
      auto computed = controller_->compute(actual, sample);
      if (computed.status != uam_core::Status::ok || !computed.value) {
        fail("PD calculation failed");
        return;
      }
      output = *computed.value;
    } else {
      // PX4 owns feedback in this mode, so these are reference diagnostics
      // no external proportional or derivative term is added to the feedforward
      for (unsigned i = 0; i < 3; ++i) {
        output.position_error[i] = sample.position[i] - actual.position[i];
        output.velocity_error[i] = sample.velocity[i] - actual.velocity[i];
      }
      output.feedforward = sample.acceleration;
      output.acceleration = sample.acceleration;
      output.yaw = sample.yaw;
      output.yaw_rate = sample.yaw_rate;
    }
    // keep both versions: the math result is useful for analysis, while only
    // the bounded command is offered to the aircraft adapter
    const auto bounded = tracking_mode_ == "external_pd"
        ? uam_core::limit_acceleration(output.acceleration, horizontal_, vertical_)
        : sample.acceleration;
    const auto stamp = now();
    const auto expiry = stamp + rclcpp::Duration::from_seconds(ttl_);
    // ids let us match a command to the exact state and reference later
    // expiry prevents an old command from being reused indefinitely
    Reference ref;
    ref.tracking_mode = tracking_mode_;
    ref.header.stamp = stamp;
    ref.header.frame_id = "odom";
    ref.sequence_id = ++sequence_;
    ref.frame_epoch = epoch_;
    ref.trajectory_time_s = elapsed;
    ref.segment_id = segment_id_;
    ref.trajectory_type = trajectory_type_;
    ref.duration_s = trajectory_->duration_s();
    ref.segment_complete = elapsed >= trajectory_->duration_s();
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
    if (tracking_mode_ == "external_pd")
      requested_pub_->publish(command);
    command.acceleration = vector_message(bounded);
    if (tracking_mode_ == "external_pd")
      limited_pub_->publish(command);
    Diagnostics d;
    d.header = ref.header;
    d.tracking_mode = tracking_mode_;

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
  std::unique_ptr<uam_core::Trajectory> trajectory_;
  uam_core::Vec3 lower_, upper_, start_{}, endpoint_{};
  double horizontal_, vertical_, speed_, timeout_, ttl_, yaw_{}, last_ros_{};
  bool active_{false};
  std::string segment_id_, trajectory_type_, tracking_mode_;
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
  rclcpp::Service<Trigger>::SharedPtr hold_service_, stop_service_;
  rclcpp::Service<StartSegment>::SharedPtr segment_service_;
  rclcpp::Service<RetreatEarly>::SharedPtr retreat_service_;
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
