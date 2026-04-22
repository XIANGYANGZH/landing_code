#include "autonomy_state_machine.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

namespace det_maker {

namespace {

constexpr double kRadToDeg = 57.2957795130823208768;

double DegToRad(double deg) {
    constexpr double kPi = 3.14159265358979323846;
    return deg * kPi / 180.0;
}

double WrapAngleRad(double angle_rad) {
    constexpr double kPi = 3.14159265358979323846;
    while (angle_rad > kPi) {
        angle_rad -= 2.0 * kPi;
    }
    while (angle_rad < -kPi) {
        angle_rad += 2.0 * kPi;
    }
    return angle_rad;
}

double GetYawFromQuaternion(const geometry_msgs::Quaternion& quat_msg) {
    tf2::Quaternion quat;
    tf2::fromMsg(quat_msg, quat);
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    tf2::Matrix3x3(quat).getRPY(roll, pitch, yaw);
    return yaw;
}

geometry_msgs::Quaternion QuaternionFromYaw(double yaw_rad) {
    tf2::Quaternion quat;
    quat.setRPY(0.0, 0.0, yaw_rad);
    quat.normalize();
    return tf2::toMsg(quat);
}

geometry_msgs::Point RotateBodyToLocal(const geometry_msgs::Point& point_body,
                                       const geometry_msgs::Quaternion& orientation_local_from_body) {
    tf2::Quaternion quat;
    tf2::fromMsg(orientation_local_from_body, quat);
    const tf2::Matrix3x3 rotation_local_from_body(quat);
    const tf2::Vector3 body_vector(point_body.x, point_body.y, point_body.z);
    const tf2::Vector3 local_vector = rotation_local_from_body * body_vector;

    geometry_msgs::Point result;
    result.x = local_vector.x();
    result.y = local_vector.y();
    result.z = local_vector.z();
    return result;
}

geometry_msgs::Point ClampHorizontalStep(const geometry_msgs::Point& local_offset, double max_step_m) {
    geometry_msgs::Point clamped = local_offset;
    const double horizontal = std::sqrt(local_offset.x * local_offset.x + local_offset.y * local_offset.y);
    if (horizontal > max_step_m && horizontal > 1e-6) {
        const double scale = max_step_m / horizontal;
        clamped.x *= scale;
        clamped.y *= scale;
    }
    return clamped;
}

double ComputeCorrectedLidarHeightMeters(const geometry_msgs::Quaternion& orientation_local_from_body,
                                         double range_m,
                                         double mount_roll_deg,
                                         double mount_pitch_deg,
                                         double mount_yaw_deg) {
    tf2::Quaternion body_quat;
    tf2::fromMsg(orientation_local_from_body, body_quat);
    const tf2::Matrix3x3 rotation_local_from_body(body_quat);

    tf2::Quaternion mount_quat;
    mount_quat.setRPY(DegToRad(mount_roll_deg), DegToRad(mount_pitch_deg), DegToRad(mount_yaw_deg));
    mount_quat.normalize();
    const tf2::Matrix3x3 rotation_body_from_lidar_mount(mount_quat);

    const tf2::Vector3 default_beam_body(0.0, 0.0, -1.0);
    const tf2::Vector3 beam_body = rotation_body_from_lidar_mount * default_beam_body;
    const tf2::Vector3 beam_local = rotation_local_from_body * beam_body;

    const double vertical_alignment = std::clamp(-beam_local.z(), 0.0, 1.0);
    return range_m * vertical_alignment;
}

}  // namespace

void AutonomyStateMachine::SetParameters(const AutonomyParameters& params) {
    params_ = params;
    small_marker_phase_sm_.SetParameters(params_.small_marker_phase);
    small_marker_phase_sm_.Reset();
    ResetSearchPatternState(search_pattern_state_);
}

const AutonomyParameters& AutonomyStateMachine::Parameters() const {
    return params_;
}

void AutonomyStateMachine::SetDockTarget(const DockTarget& dock_target) {
    dock_target_ = dock_target;
    dock_target_source_ = dock_target.valid ? "configured" : "none";
}

DockTarget AutonomyStateMachine::GetDockTarget() const {
    return dock_target_;
}

void AutonomyStateMachine::SetState(AutonomyState state) {
    state_ = state;
    if (state == AutonomyState::IDLE) {
        // External reset to IDLE (e.g. keyboard R/L) should be treated as a
        // fresh request window in the next Step cycle.
        last_return_home_requested_input_ = false;
    }
}

AutonomyState AutonomyStateMachine::GetState() const {
    return state_;
}

bool AutonomyStateMachine::RequestFlightMode(ros::ServiceClient& mode_client, const std::string& mode_name) {
    const ros::Time now = ros::Time::now();
    if (mode_name == last_mode_request_name_ &&
        !last_mode_request_time_.isZero() &&
        (now - last_mode_request_time_).toSec() < params_.mode_request_retry_interval_s) {
        return false;
    }
    last_mode_request_time_ = now;
    last_mode_request_name_ = mode_name;

    mavros_msgs::SetMode mode_cmd;
    mode_cmd.request.base_mode = 0;
    mode_cmd.request.custom_mode = mode_name;
    if (mode_client.call(mode_cmd) && mode_cmd.response.mode_sent) {
        ROS_INFO("Flight mode request sent: %s", mode_name.c_str());
        return true;
    }
    ROS_WARN_THROTTLE(1.0, "Failed to send flight mode request: %s", mode_name.c_str());
    return false;
}

void AutonomyStateMachine::UpdateDockTargetFromGps(const sensor_msgs::NavSatFix& gps) {
    if (dock_target_.valid || !IsGpsFixUsable(gps)) {
        return;
    }

    dock_target_.lat = gps.latitude;
    dock_target_.lon = gps.longitude;
    dock_target_.alt = gps.altitude;
    dock_target_.valid = true;
    dock_target_.auto_captured = true;
    dock_target_source_ = "gps_auto";
    ROS_INFO("Dock GPS auto-captured: lat=%.8f lon=%.8f alt=%.2f",
             dock_target_.lat, dock_target_.lon, dock_target_.alt);
}

void AutonomyStateMachine::UpdateDockTargetFromHomePosition(const mavros_msgs::HomePosition& home_position) {
    if (dock_target_.valid && !dock_target_.auto_captured) {
        return;
    }

    if (!std::isfinite(home_position.geo.latitude) || !std::isfinite(home_position.geo.longitude)) {
        return;
    }

    const bool refreshing_existing_auto_target = dock_target_.valid;
    dock_target_.lat = home_position.geo.latitude;
    dock_target_.lon = home_position.geo.longitude;
    dock_target_.alt = home_position.geo.altitude;
    dock_target_.valid = true;
    dock_target_.auto_captured = true;
    dock_target_source_ = "home_position";
    ROS_INFO("%s home_position: lat=%.8f lon=%.8f alt=%.2f",
             refreshing_existing_auto_target ? "Dock GPS refreshed from" : "Dock GPS adopted from",
             dock_target_.lat,
             dock_target_.lon,
             dock_target_.alt);
}

bool AutonomyStateMachine::HasFreshPose(const StateMachineInput& input) const {
    return input.pose_received && input.pose_fresh && std::isfinite(input.pose_age_s);
}

bool AutonomyStateMachine::HasFreshVelocity(const StateMachineInput& input) const {
    return input.velocity_received && input.velocity_fresh && std::isfinite(input.velocity_age_s);
}

bool AutonomyStateMachine::HasFreshGps(const StateMachineInput& input) const {
    return input.gps_received && input.gps_fresh && std::isfinite(input.gps_age_s);
}

bool AutonomyStateMachine::HasFreshHomePosition(const StateMachineInput& input) const {
    return input.home_position_received && input.home_position_fresh && std::isfinite(input.home_position_age_s);
}

bool AutonomyStateMachine::HasFreshMissionWaypoints(const StateMachineInput& input) const {
    return input.mission_waypoints_received &&
           input.mission_waypoints_fresh &&
           std::isfinite(input.mission_waypoints_age_s);
}

bool AutonomyStateMachine::HasFreshLidar(const StateMachineInput& input) const {
    return input.lidar_received && input.lidar_fresh && std::isfinite(input.lidar_age_s);
}

bool AutonomyStateMachine::HasFreshRcInput(const StateMachineInput& input) const {
    return input.rc_received && input.rc_fresh && std::isfinite(input.rc_age_s);
}

bool AutonomyStateMachine::HasFreshState(const StateMachineInput& input) const {
    return input.state_received && input.state_fresh && std::isfinite(input.state_age_s);
}

bool AutonomyStateMachine::HasFreshExtendedState(const StateMachineInput& input) const {
    return input.ext_state_received && input.ext_state_fresh && std::isfinite(input.ext_state_age_s);
}

bool AutonomyStateMachine::HasFreshTargetPose(const StateMachineInput& input) const {
    return input.target.pose_valid &&
           input.target.fresh &&
           std::isfinite(input.target.age_s) &&
           input.target.age_s <= params_.max_target_age_s;
}

bool AutonomyStateMachine::HasFreshTargetYawLocal(const StateMachineInput& input) const {
    return input.target.local_yaw_valid &&
           input.target.fresh &&
           std::isfinite(input.target.age_s) &&
           input.target.age_s <= params_.max_target_age_s;
}

bool AutonomyStateMachine::HasFreshTargetYawBody(const StateMachineInput& input) const {
    return input.target.body_yaw_valid &&
           input.target.fresh &&
           std::isfinite(input.target.age_s) &&
           input.target.age_s <= params_.max_target_age_s;
}

bool AutonomyStateMachine::UseVelocityControl() const {
    return params_.control_mode == ControlMode::VELOCITY;
}

bool AutonomyStateMachine::IsModeAllowedForOffboardEntry(const StateMachineInput& input) const {
    if (!HasFreshState(input)) {
        return false;
    }

    return input.current_state.mode == "ALTCTL" ||
           input.current_state.mode == "POSCTL" ||
           input.current_state.mode == "OFFBOARD";
}

bool AutonomyStateMachine::IsFlightModeConfirmed(const StateMachineInput& input, const std::string& mode_name) const {
    return HasFreshState(input) && input.current_state.mode == mode_name;
}

bool AutonomyStateMachine::IsMissionNearCompletion(const StateMachineInput& input) const {
    if (!HasFreshMissionWaypoints(input)) {
        return false;
    }
    const auto& waypoint_list = input.current_waypoints;
    if (waypoint_list.waypoints.empty()) {
        return false;
    }

    const int last_index = static_cast<int>(waypoint_list.waypoints.size()) - 1;
    const int current_index = static_cast<int>(waypoint_list.current_seq);
    const int margin = std::max(0, params_.mission_handoff_waypoint_margin);
    return current_index >= std::max(0, last_index - margin);
}

bool AutonomyStateMachine::HasReachedFinalMissionWaypoint(const StateMachineInput& input) const {
    if (!HasFreshMissionWaypoints(input)) {
        return false;
    }
    const auto& waypoint_list = input.current_waypoints;
    if (waypoint_list.waypoints.empty()) {
        return false;
    }

    const int last_index = static_cast<int>(waypoint_list.waypoints.size()) - 1;
    const int current_index = static_cast<int>(waypoint_list.current_seq);
    return current_index >= last_index;
}

bool AutonomyStateMachine::TryGetMissionFinalWaypointDistanceToDockMeters(const StateMachineInput& input,
                                                                          double& distance_m) const {
    distance_m = std::numeric_limits<double>::infinity();
    if (!dock_target_.valid || !HasFreshMissionWaypoints(input) || input.current_waypoints.waypoints.empty()) {
        return false;
    }

    const auto& final_waypoint = input.current_waypoints.waypoints.back();
    const double waypoint_lat = final_waypoint.x_lat;
    const double waypoint_lon = final_waypoint.y_long;
    if (!std::isfinite(waypoint_lat) ||
        !std::isfinite(waypoint_lon) ||
        std::abs(waypoint_lat) > 90.0 ||
        std::abs(waypoint_lon) > 180.0) {
        return false;
    }

    distance_m = ComputeGpsDistanceMeters(waypoint_lat, waypoint_lon, dock_target_.lat, dock_target_.lon);
    return std::isfinite(distance_m);
}

bool AutonomyStateMachine::TryGetCurrentHeightMeters(const StateMachineInput& input,
                                                    double& height_m,
                                                    bool require_lidar) const {
    if (HasFreshLidar(input) &&
        std::isfinite(input.current_lidar.range) &&
        input.current_lidar.range >= 0.05 &&
        input.current_lidar.range <= input.current_lidar.max_range) {
        if (input.pose_received) {
            if (!input.pose_fresh) {
                ROS_WARN_THROTTLE(1.0, "Using pose-corrected lidar height with stale pose orientation");
            }
            height_m = ComputeCorrectedLidarHeightMeters(input.current_pose.pose.orientation,
                                                         input.current_lidar.range,
                                                         params_.lidar_mount_roll_deg,
                                                         params_.lidar_mount_pitch_deg,
                                                         params_.lidar_mount_yaw_deg);
        } else {
            ROS_WARN_THROTTLE(1.0, "Pose unavailable, falling back to uncorrected lidar height");
            height_m = input.current_lidar.range;
        }
        return true;
    }

    if (require_lidar) {
        return false;
    }

    if (HasFreshTargetPose(input) && std::isfinite(input.target.relative_body.z)) {
        height_m = std::max(0.0, -input.target.relative_body.z);
        return true;
    }

    if (HasFreshPose(input)) {
        height_m = std::max(0.0, static_cast<double>(input.current_pose.pose.position.z));
        return true;
    }

    return false;
}

void AutonomyStateMachine::ResetVelocityPidStates() {
    xy_velocity_x_pid_state_ = PidState();
    xy_velocity_y_pid_state_ = PidState();
    search_height_pid_state_ = PidState();
    descent_height_pid_state_ = PidState();
}

double AutonomyStateMachine::ComputeSymmetricPidCommand(double error,
                                                        double kp,
                                                        double ki,
                                                        double kd,
                                                        double max_abs_output,
                                                        const ros::Time& now,
                                                        PidState& pid_state) {
    if (!std::isfinite(error) ||
        !std::isfinite(kp) ||
        !std::isfinite(ki) ||
        !std::isfinite(kd) ||
        !std::isfinite(max_abs_output)) {
        return 0.0;
    }

    const double output_limit = std::max(0.0, max_abs_output);
    if (output_limit <= 1e-6) {
        return 0.0;
    }

    double derivative = 0.0;
    if (pid_state.initialized && !pid_state.previous_time.isZero()) {
        const double dt = std::clamp((now - pid_state.previous_time).toSec(), 1e-3, 0.5);
        pid_state.integral += error * dt;
        derivative = (error - pid_state.previous_error) / dt;
    } else {
        pid_state.integral = 0.0;
    }

    pid_state.previous_error = error;
    pid_state.previous_time = now;
    pid_state.initialized = true;

    const double output = kp * error + ki * pid_state.integral + kd * derivative;
    return std::clamp(output, -output_limit, output_limit);
}

double AutonomyStateMachine::ComputeDescendingPidCommand(double current_height_m,
                                                         double target_height_m,
                                                         double kp,
                                                         double ki,
                                                         double kd,
                                                         double max_descent_speed_mps,
                                                         const ros::Time& now,
                                                         PidState& pid_state) {
    if (!std::isfinite(current_height_m) ||
        !std::isfinite(target_height_m) ||
        !std::isfinite(kp) ||
        !std::isfinite(ki) ||
        !std::isfinite(kd) ||
        !std::isfinite(max_descent_speed_mps)) {
        return 0.0;
    }

    const double height_error_m = current_height_m - target_height_m;
    if (height_error_m <= 0.0) {
        pid_state = PidState();
        return 0.0;
    }

    const double magnitude = ComputeSymmetricPidCommand(height_error_m,
                                                        std::max(0.0, kp),
                                                        std::max(0.0, ki),
                                                        std::max(0.0, kd),
                                                        std::max(0.0, max_descent_speed_mps),
                                                        now,
                                                        pid_state);
    return -std::max(0.0, magnitude);
}

void AutonomyStateMachine::ResetRcOverrideTracking() {
    rc_override_baseline_channels_.clear();
    rc_override_baseline_valid_ = false;
    rc_override_since_ = ros::Time(0);
}

bool AutonomyStateMachine::DetectRcManualTakeover(const StateMachineInput& input, int& max_delta_pwm) {
    max_delta_pwm = 0;
    if (!params_.rc_manual_takeover_enabled || !HasFreshRcInput(input)) {
        rc_override_since_ = ros::Time(0);
        return false;
    }

    const auto& channels = input.current_rc_in.channels;
    if (channels.size() < 4) {
        rc_override_since_ = ros::Time(0);
        return false;
    }

    if (!rc_override_baseline_valid_) {
        rc_override_baseline_channels_.assign(channels.begin(), channels.begin() + 4);
        rc_override_baseline_valid_ = true;
        rc_override_since_ = ros::Time(0);
        return false;
    }

    for (size_t i = 0; i < 4; ++i) {
        const int delta = std::abs(static_cast<int>(channels[i]) -
                                   static_cast<int>(rc_override_baseline_channels_[i]));
        max_delta_pwm = std::max(max_delta_pwm, delta);
    }

    if (max_delta_pwm < std::max(0, params_.rc_override_threshold_pwm)) {
        rc_override_since_ = ros::Time(0);
        return false;
    }

    const ros::Time now = ros::Time::now();
    if (rc_override_since_.isZero()) {
        rc_override_since_ = now;
        return false;
    }

    return (now - rc_override_since_).toSec() >= std::max(0.0, params_.rc_override_hold_time_s);
}

mavros_msgs::PositionTarget AutonomyStateMachine::MakeVelocityCommand(
    const geometry_msgs::Vector3& linear_body_flu,
    double yaw_rate_body_rad_s) const {
    mavros_msgs::PositionTarget velocity_cmd;
    velocity_cmd.header.stamp = ros::Time::now();
    velocity_cmd.coordinate_frame = mavros_msgs::PositionTarget::FRAME_BODY_NED;
    velocity_cmd.type_mask =
        mavros_msgs::PositionTarget::IGNORE_PX |
        mavros_msgs::PositionTarget::IGNORE_PY |
        mavros_msgs::PositionTarget::IGNORE_PZ |
        mavros_msgs::PositionTarget::IGNORE_AFX |
        mavros_msgs::PositionTarget::IGNORE_AFY |
        mavros_msgs::PositionTarget::IGNORE_AFZ |
        mavros_msgs::PositionTarget::IGNORE_YAW;

    // MAVROS converts ROS base_link (FLU) body-frame vectors to aircraft/PX4 body frame.
    velocity_cmd.velocity = linear_body_flu;
    velocity_cmd.yaw_rate = yaw_rate_body_rad_s;
    return velocity_cmd;
}

mavros_msgs::PositionTarget AutonomyStateMachine::MakeLocalVelocityCommand(
    const geometry_msgs::Vector3& linear_local_enu,
    double yaw_rate_rad_s) const {
    mavros_msgs::PositionTarget velocity_cmd;
    velocity_cmd.header.stamp = ros::Time::now();
    velocity_cmd.coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED;
    velocity_cmd.type_mask =
        mavros_msgs::PositionTarget::IGNORE_PX |
        mavros_msgs::PositionTarget::IGNORE_PY |
        mavros_msgs::PositionTarget::IGNORE_PZ |
        mavros_msgs::PositionTarget::IGNORE_AFX |
        mavros_msgs::PositionTarget::IGNORE_AFY |
        mavros_msgs::PositionTarget::IGNORE_AFZ |
        mavros_msgs::PositionTarget::IGNORE_YAW;

    // For local frames, MAVROS converts ROS local ENU velocity vectors to PX4 local NED.
    velocity_cmd.velocity = linear_local_enu;
    velocity_cmd.yaw_rate = yaw_rate_rad_s;
    return velocity_cmd;
}

void AutonomyStateMachine::RecordVelocityCommand(const mavros_msgs::PositionTarget& velocity_target) {
    last_command_velocity_target_ = velocity_target;
    last_command_valid_ = true;
    last_command_type_ = LastCommandType::VELOCITY;
}

void AutonomyStateMachine::RecordPositionCommand(const geometry_msgs::PoseStamped& position_target) {
    last_command_pose_ = position_target;
    last_command_valid_ = true;
    last_command_type_ = LastCommandType::POSITION;
}

void AutonomyStateMachine::PublishHoldSetpoint(const StateMachineInput& input,
                                               ros::Publisher& position_pub,
                                               ros::Publisher& velocity_pub,
                                               StateMachineOutput& output) {
    if (UseVelocityControl()) {
        geometry_msgs::Vector3 zero_linear;
        zero_linear.x = 0.0;
        zero_linear.y = 0.0;
        zero_linear.z = 0.0;
        const mavros_msgs::PositionTarget hold_target = MakeVelocityCommand(zero_linear, 0.0);
        velocity_pub.publish(hold_target);
        RecordVelocityCommand(hold_target);
        output.published_command = true;
        return;
    }

    geometry_msgs::PoseStamped hold_pose = input.current_pose;
    hold_pose.header.stamp = ros::Time::now();
    hold_pose.header.frame_id = "map";
    position_pub.publish(hold_pose);
    RecordPositionCommand(hold_pose);
    output.published_command = true;
}

StateMachineOutput AutonomyStateMachine::Step(const StateMachineInput& input,
                                             ros::ServiceClient& mode_client,
                                             ros::Publisher& position_pub,
                                             ros::Publisher& velocity_pub) {
    StateMachineOutput output;
    const std::string configured_return_mode = params_.return_flight_mode.empty() ? "AUTO.RTL" : params_.return_flight_mode;
    const std::string return_mode = active_return_mode_.empty() ? configured_return_mode : active_return_mode_;
    const bool return_mode_uses_mission_waypoints = (return_mode == "AUTO.MISSION");
    const bool return_mode_prefers_home_position = (return_mode == "AUTO.RTL");
    const auto is_offboard_reentry_inhibited = [this]() {
        return offboard_entry_inhibited_ &&
               !params_.allow_offboard_reentry_after_manual_takeover;
    };
    output.return_home_requested = input.return_home_requested;
    output.precision_landing_requested = input.precision_landing_requested;
    output.state = state_;
    output.dock_target = dock_target_;
    output.dock_source = dock_target_source_;
    output.active_return_mode = return_mode;
    output.return_mode_switch_pending = return_mode_switch_pending_;
    output.mission_final_waypoint_ready_for_handoff = mission_final_waypoint_ready_for_handoff_;
    output.offboard_entry_inhibited = is_offboard_reentry_inhibited();
    output.preoffboard_mode_request_pending = preoffboard_mode_request_pending_;
    output.last_position_command_valid =
        last_command_valid_ && last_command_type_ == LastCommandType::POSITION;
    output.last_position_command = last_command_pose_;
    output.last_velocity_command_valid =
        last_command_valid_ && last_command_type_ == LastCommandType::VELOCITY;
    output.last_velocity_command = last_command_velocity_target_;
    output.stable_marker_frames = stable_marker_frames_;
    output.descent_recovery_attempts = descent_recovery_attempts_;
    output.yaw_gate_ready = yaw_control_active_;
    output.yaw_gate_hold_s = 0.0;
    output.search_pattern_status_text = "idle";
    output.recovery_decision_pending = false;
    output.recovery_prompt_text.clear();
    output.recovery_status_text = "idle";
    output.land_commit_gate_text = "Land gate: idle";

    if (HasFreshLidar(input) &&
        std::isfinite(input.current_lidar.range) &&
        input.current_lidar.range >= 0.05 &&
        input.current_lidar.range <= input.current_lidar.max_range) {
        if (input.pose_received) {
            output.lidar_corrected_m = ComputeCorrectedLidarHeightMeters(input.current_pose.pose.orientation,
                                                                         input.current_lidar.range,
                                                                         params_.lidar_mount_roll_deg,
                                                                         params_.lidar_mount_pitch_deg,
                                                                         params_.lidar_mount_yaw_deg);
        } else {
            output.lidar_corrected_m = input.current_lidar.range;
        }
        output.lidar_corrected_valid = std::isfinite(output.lidar_corrected_m);
        output.current_height_valid = output.lidar_corrected_valid;
        output.current_height_m = output.lidar_corrected_m;
        output.current_height_source = "lidar";
    } else if (!params_.require_lidar_for_descent &&
               HasFreshTargetPose(input) &&
               std::isfinite(input.target.relative_body.z)) {
        output.current_height_valid = true;
        output.current_height_m = std::max(0.0, -input.target.relative_body.z);
        output.current_height_source = "vision";
    } else if (HasFreshPose(input)) {
        output.current_height_valid = true;
        output.current_height_m = std::max(0.0, static_cast<double>(input.current_pose.pose.position.z));
        output.current_height_source = "local_pose";
    }

    if (HasFreshState(input) && !input.current_state.armed) {
        manual_takeover_request_active_ = false;
        active_return_mode_.clear();
        return_mode_switch_pending_ = false;
        mission_final_waypoint_ready_for_handoff_ = false;
        offboard_entry_inhibited_ = false;
        preoffboard_mode_request_pending_ = false;
        landing_transition_pending_ = false;
        resumable_return_mode_valid_ = false;
        resumable_return_mode_.clear();
        descent_recovery_attempts_ = 0;
        land_commit_conditions_since_ = ros::Time(0);
        land_commit_height_violation_since_ = ros::Time(0);
        land_commit_convergence_since_ = ros::Time(0);
        land_commit_prev_xy_error_ = std::numeric_limits<double>::infinity();
        land_commit_prev_yaw_error_deg_ = std::numeric_limits<double>::infinity();
        land_commit_convergence_worsen_frames_ = 0;
        precommit_geometry_since_ = ros::Time(0);
    }

    if (manual_takeover_request_active_) {
        if (HasFreshState(input) && input.current_state.mode != "OFFBOARD") {
            manual_takeover_request_active_ = false;
        } else {
            RequestFlightMode(mode_client, params_.manual_takeover_mode);
        }
    }

    if (!input.publishing_enabled) {
        last_return_home_requested_input_ = input.return_home_requested;
        return output;
    }

    const bool return_home_request_rising_edge =
        input.return_home_requested && !last_return_home_requested_input_;
    last_return_home_requested_input_ = input.return_home_requested;
    if (return_home_request_rising_edge) {
        // Start each R-key return request with a fresh return-mode decision.
        active_return_mode_.clear();
        return_mode_switch_pending_ = false;
        mission_final_waypoint_ready_for_handoff_ = false;
        preoffboard_mode_request_pending_ = false;
    }

    if (state_ == AutonomyState::IDLE) {
        if (input.return_home_requested) {
            // Keep previously selected mode while waiting for the mode switch ack.
            // Select a new return mode only when this return flow just started.
            if (active_return_mode_.empty()) {
                const bool force_immediate_rtl_from_mission =
                    (configured_return_mode == "AUTO.MISSION") &&
                    HasFreshState(input) &&
                    (input.current_state.mode == "AUTO.MISSION");
                const bool use_resumable_return_mode =
                    !force_immediate_rtl_from_mission &&
                    (configured_return_mode == "AUTO.MISSION") &&
                    resumable_return_mode_valid_ &&
                    !resumable_return_mode_.empty();
                if (force_immediate_rtl_from_mission) {
                    active_return_mode_ = "AUTO.RTL";
                    resumable_return_mode_valid_ = false;
                    resumable_return_mode_.clear();
                    ROS_INFO_THROTTLE(1.0,
                                      "R pressed while in AUTO.MISSION, escalating return priority to AUTO.RTL");
                } else {
                    active_return_mode_ = use_resumable_return_mode
                        ? resumable_return_mode_
                        : configured_return_mode;
                    if (use_resumable_return_mode) {
                        ROS_INFO_THROTTLE(1.0,
                                          "Resuming interrupted return flow with mode=%s after manual takeover",
                                          active_return_mode_.c_str());
                    }
                }
            }
            return_mode_switch_pending_ = false;
            mission_final_waypoint_ready_for_handoff_ = false;
            preoffboard_mode_request_pending_ = false;
            const std::string& requested_return_mode = active_return_mode_;

            if ((!dock_target_.valid || dock_target_.auto_captured) &&
                HasFreshHomePosition(input) &&
                (params_.allow_home_position_as_dock || requested_return_mode == "AUTO.RTL")) {
                UpdateDockTargetFromHomePosition(input.current_home_position);
            }
            if (!dock_target_.valid &&
                requested_return_mode != "AUTO.RTL" &&
                params_.allow_auto_capture_dock_from_gps &&
                HasFreshGps(input)) {
                UpdateDockTargetFromGps(input.current_gps);
            }

            if (!dock_target_.valid) {
                if (requested_return_mode == "AUTO.RTL") {
                    ROS_WARN_THROTTLE(1.0,
                                      "Return flow requires a dock target; configure dock_lat/lon/alt or wait for a fresh home_position for %s",
                                      requested_return_mode.c_str());
                } else {
                    ROS_WARN_THROTTLE(1.0,
                                      "Return flow requires configured dock GPS; set dock_lat/lon/alt or enable home_position/dock auto capture");
                }
                output.state = state_;
                output.dock_target = dock_target_;
                output.stable_marker_frames = stable_marker_frames_;
                output.yaw_gate_ready = yaw_control_active_;
                return output;
            }

            if (IsFlightModeConfirmed(input, active_return_mode_)) {
                state_ = AutonomyState::RETURN_BY_MISSION;
                resumable_return_mode_valid_ = false;
                resumable_return_mode_.clear();
            } else {
                RequestFlightMode(mode_client, active_return_mode_);
            }
            output.state = state_;
            output.dock_target = dock_target_;
            output.stable_marker_frames = stable_marker_frames_;
            output.yaw_gate_ready = yaw_control_active_;
            return output;
        }

        if (input.precision_landing_requested) {
            if (is_offboard_reentry_inhibited()) {
                ROS_WARN_THROTTLE(1.0,
                                  "Precision landing blocked: OFFBOARD re-entry is inhibited after manual takeover in landing flow");
                output.precision_landing_requested = false;
                state_ = AutonomyState::ABORTED;
            } else {
                state_ = AutonomyState::PREPARE_OFFBOARD;
            }
        } else {
            return output;
        }
    }

    if (state_ != last_state_) {
        ROS_INFO("Autonomy state -> %s", AutonomyStateToString(state_).c_str());
        if (state_ == AutonomyState::SEARCH_MARKER) {
            search_anchor_valid_ = false;
            search_anchor_height_m_ = 0.0;
            search_anchor_height_valid_ = false;
            stable_marker_frames_ = 0;
            last_command_valid_ = false;
            last_command_type_ = LastCommandType::NONE;
            ResetVelocityPidStates();
            ResetSearchPatternState(search_pattern_state_);
            land_commit_conditions_since_ = ros::Time(0);
            land_commit_height_violation_since_ = ros::Time(0);
            land_commit_convergence_since_ = ros::Time(0);
            land_commit_prev_xy_error_ = std::numeric_limits<double>::infinity();
            land_commit_prev_yaw_error_deg_ = std::numeric_limits<double>::infinity();
            land_commit_convergence_worsen_frames_ = 0;
            precommit_geometry_since_ = ros::Time(0);
            yaw_stable_since_ = ros::Time(0);
            last_yaw_measurement_time_ = ros::Time(0);
            yaw_control_active_ = false;
            mission_handoff_since_ = ros::Time(0);
            offboard_prepare_started_ = ros::Time(0);
            landing_transition_pending_ = false;
            small_marker_phase_sm_.Reset();
            recovery_reacquire_gate_since_ = ros::Time(0);
            recovery_reacquire_gate_active_ = false;
            search_to_descent_gate_since_ = ros::Time(0);
            ResetRcOverrideTracking();
        }
        if (state_ == AutonomyState::VISUAL_DESCENT) {
            stable_marker_frames_ = 0;
            ResetVelocityPidStates();
            ResetSearchPatternState(search_pattern_state_);
            land_commit_conditions_since_ = ros::Time(0);
            land_commit_height_violation_since_ = ros::Time(0);
            land_commit_convergence_since_ = ros::Time(0);
            land_commit_prev_xy_error_ = std::numeric_limits<double>::infinity();
            land_commit_prev_yaw_error_deg_ = std::numeric_limits<double>::infinity();
            land_commit_convergence_worsen_frames_ = 0;
            precommit_geometry_since_ = ros::Time(0);
            yaw_stable_since_ = ros::Time(0);
            last_yaw_measurement_time_ = ros::Time(0);
            yaw_control_active_ = false;
            mission_handoff_since_ = ros::Time(0);
            landing_transition_pending_ = false;
            small_marker_phase_sm_.Reset();
            recovery_reacquire_gate_since_ = ros::Time(0);
            recovery_reacquire_gate_active_ = (descent_recovery_attempts_ > 0);
            search_to_descent_gate_since_ = ros::Time(0);
        }
        if (state_ == AutonomyState::PREPARE_OFFBOARD) {
            descent_recovery_attempts_ = 0;
            output.recovery_status_text = "recovery_reset";
            resumable_return_mode_valid_ = false;
            resumable_return_mode_.clear();
        }
        if (state_ == AutonomyState::LAND_COMMIT) {
            land_commit_convergence_since_ = ros::Time(0);
            land_commit_prev_xy_error_ = std::numeric_limits<double>::infinity();
            land_commit_prev_yaw_error_deg_ = std::numeric_limits<double>::infinity();
            land_commit_convergence_worsen_frames_ = 0;
            small_marker_phase_sm_.Reset();
            recovery_reacquire_gate_since_ = ros::Time(0);
            recovery_reacquire_gate_active_ = false;
            search_to_descent_gate_since_ = ros::Time(0);
        }
        if (state_ == AutonomyState::IDLE || state_ == AutonomyState::LANDED || state_ == AutonomyState::ABORTED) {
            search_anchor_valid_ = false;
            search_anchor_height_m_ = 0.0;
            search_anchor_height_valid_ = false;
            enforce_search_height_before_detection_ = false;
            last_command_valid_ = false;
            last_command_type_ = LastCommandType::NONE;
            ResetVelocityPidStates();
            ResetSearchPatternState(search_pattern_state_);
            land_commit_conditions_since_ = ros::Time(0);
            land_commit_height_violation_since_ = ros::Time(0);
            land_commit_convergence_since_ = ros::Time(0);
            land_commit_prev_xy_error_ = std::numeric_limits<double>::infinity();
            land_commit_prev_yaw_error_deg_ = std::numeric_limits<double>::infinity();
            land_commit_convergence_worsen_frames_ = 0;
            precommit_geometry_since_ = ros::Time(0);
            yaw_stable_since_ = ros::Time(0);
            last_yaw_measurement_time_ = ros::Time(0);
            yaw_control_active_ = false;
            mission_handoff_since_ = ros::Time(0);
            offboard_prepare_started_ = ros::Time(0);
            active_return_mode_.clear();
            return_mode_switch_pending_ = false;
            mission_final_waypoint_ready_for_handoff_ = false;
            preoffboard_mode_request_pending_ = false;
            landing_transition_pending_ = false;
            descent_recovery_attempts_ = 0;
            small_marker_phase_sm_.Reset();
            recovery_reacquire_gate_since_ = ros::Time(0);
            recovery_reacquire_gate_active_ = false;
            search_to_descent_gate_since_ = ros::Time(0);
            ResetRcOverrideTracking();
        }
        last_state_ = state_;
    }

    switch (state_) {
        case AutonomyState::RETURN_BY_MISSION: {
            if (!HasFreshGps(input) || !IsGpsFixUsable(input.current_gps)) {
                ROS_WARN_THROTTLE(1.0, "Waiting for usable GPS fix before return handoff");
                mission_handoff_since_ = ros::Time(0);
                break;
            }
            if (!HasFreshState(input)) {
                ROS_WARN_THROTTLE(1.0, "Waiting for fresh flight mode/state during return flow");
                mission_handoff_since_ = ros::Time(0);
                break;
            }

            if ((!dock_target_.valid || dock_target_.auto_captured) &&
                return_mode_prefers_home_position &&
                HasFreshHomePosition(input)) {
                UpdateDockTargetFromHomePosition(input.current_home_position);
            }
            if (!dock_target_.valid) {
                ROS_WARN_THROTTLE(1.0,
                                  "Dock GPS is not configured; unable to hand off return mode %s",
                                  return_mode.c_str());
                mission_handoff_since_ = ros::Time(0);
                break;
            }

            if (return_mode_switch_pending_) {
                if (IsFlightModeConfirmed(input, return_mode)) {
                    return_mode_switch_pending_ = false;
                } else if (return_mode == "AUTO.RTL" && input.current_state.mode == "AUTO.MISSION") {
                    ROS_INFO_THROTTLE(1.0, "Mission completed far from dock, waiting for AUTO.RTL confirmation");
                    mission_handoff_since_ = ros::Time(0);
                    RequestFlightMode(mode_client, return_mode);
                    break;
                } else {
                    if (params_.return_flight_mode == "AUTO.MISSION" &&
                        !return_mode.empty()) {
                        resumable_return_mode_valid_ = true;
                        resumable_return_mode_ = return_mode;
                    }
                    ROS_WARN_THROTTLE(1.0,
                                      "Return mode switch to %s was interrupted (current mode=%s), handing control back to pilot",
                                      return_mode.c_str(),
                                      input.current_state.mode.c_str());
                    output.return_home_requested = false;
                    output.precision_landing_requested = false;
                    manual_takeover_request_active_ = false;
                    active_return_mode_.clear();
                    return_mode_switch_pending_ = false;
                    mission_final_waypoint_ready_for_handoff_ = false;
                    mission_handoff_since_ = ros::Time(0);
                    // During return flight (not search/descent), manual takeover should
                    // hand control back cleanly without latching ABORT protection.
                    state_ = AutonomyState::IDLE;
                    break;
                }
            }

            if (!IsFlightModeConfirmed(input, return_mode)) {
                if (params_.return_flight_mode == "AUTO.MISSION" &&
                    !return_mode.empty()) {
                    resumable_return_mode_valid_ = true;
                    resumable_return_mode_ = return_mode;
                }
                ROS_WARN_THROTTLE(1.0,
                                  "Return mode %s exited during autonomous return (current mode=%s), handing control back to pilot",
                                  return_mode.c_str(),
                                  input.current_state.mode.c_str());
                mission_handoff_since_ = ros::Time(0);
                output.return_home_requested = false;
                output.precision_landing_requested = false;
                manual_takeover_request_active_ = false;
                active_return_mode_.clear();
                return_mode_switch_pending_ = false;
                mission_final_waypoint_ready_for_handoff_ = false;
                // During return flight (not search/descent), manual takeover should
                // hand control back cleanly without latching ABORT protection.
                state_ = AutonomyState::IDLE;
                break;
            }

            if (return_mode_uses_mission_waypoints &&
                params_.require_mission_waypoint_context_for_handoff) {
                if (!HasFreshMissionWaypoints(input)) {
                    mission_handoff_since_ = ros::Time(0);
                    mission_final_waypoint_ready_for_handoff_ = false;
                    ROS_WARN_THROTTLE(1.0, "Waiting for fresh mission waypoint list/current_seq before mission completion check");
                    break;
                }
                if (!HasReachedFinalMissionWaypoint(input)) {
                    mission_handoff_since_ = ros::Time(0);
                    mission_final_waypoint_ready_for_handoff_ = false;
                    ROS_INFO_THROTTLE(1.0,
                                      "Mission return active but final waypoint is not reached yet (current_seq=%u last_seq=%zu)",
                                      input.current_waypoints.current_seq,
                                      input.current_waypoints.waypoints.empty()
                                          ? 0u
                                          : static_cast<size_t>(input.current_waypoints.waypoints.size() - 1));
                    break;
                }

                double final_waypoint_distance_to_dock_m = std::numeric_limits<double>::infinity();
                const bool has_final_waypoint_distance =
                    TryGetMissionFinalWaypointDistanceToDockMeters(input, final_waypoint_distance_to_dock_m);
                output.final_waypoint_distance_valid = has_final_waypoint_distance;
                output.final_waypoint_distance_to_dock_m = final_waypoint_distance_to_dock_m;
                if (!has_final_waypoint_distance) {
                    ROS_WARN_THROTTLE(1.0,
                                      "Unable to evaluate final mission waypoint distance to dock, falling back to AUTO.RTL");
                    active_return_mode_ = "AUTO.RTL";
                    return_mode_switch_pending_ = true;
                    mission_final_waypoint_ready_for_handoff_ = false;
                    mission_handoff_since_ = ros::Time(0);
                    RequestFlightMode(mode_client, active_return_mode_);
                    break;
                }

                if (final_waypoint_distance_to_dock_m >
                    params_.mission_final_waypoint_max_distance_to_dock_m) {
                    ROS_INFO_THROTTLE(1.0,
                                      "Final mission waypoint is %.2fm from dock (> %.2fm), switching to AUTO.RTL",
                                      final_waypoint_distance_to_dock_m,
                                      params_.mission_final_waypoint_max_distance_to_dock_m);
                    active_return_mode_ = "AUTO.RTL";
                    return_mode_switch_pending_ = true;
                    mission_final_waypoint_ready_for_handoff_ = false;
                    mission_handoff_since_ = ros::Time(0);
                    RequestFlightMode(mode_client, active_return_mode_);
                    break;
                } else {
                    ROS_INFO_THROTTLE(1.0,
                                      "Final mission waypoint is %.2fm from dock, proceeding to visual handoff",
                                      final_waypoint_distance_to_dock_m);
                }

                mission_final_waypoint_ready_for_handoff_ = true;
            }

            const double distance_to_dock = ComputeGpsDistanceMeters(
                input.current_gps.latitude, input.current_gps.longitude, dock_target_.lat, dock_target_.lon);
            const ros::Time now = ros::Time::now();
            if (distance_to_dock <= params_.mission_handoff_radius_m) {
                if (mission_handoff_since_.isZero()) {
                    mission_handoff_since_ = now;
                }
            } else {
                mission_handoff_since_ = ros::Time(0);
            }
            const double handoff_hold_s = mission_handoff_since_.isZero() ? 0.0 : (now - mission_handoff_since_).toSec();
            output.return_distance_valid = std::isfinite(distance_to_dock);
            output.return_distance_to_dock_m = distance_to_dock;
            output.return_handoff_hold_s = handoff_hold_s;
            ROS_INFO_THROTTLE(1.0,
                              "Return mode %s active: distance to dock = %.2fm handoff_hold=%.2fs/%.2fs",
                              return_mode.c_str(),
                              distance_to_dock,
                              handoff_hold_s,
                              params_.mission_handoff_hold_time_s);
            if (distance_to_dock <= params_.mission_handoff_radius_m) {
                if (handoff_hold_s >= params_.mission_handoff_hold_time_s) {
                    if (is_offboard_reentry_inhibited()) {
                        ROS_WARN_THROTTLE(1.0,
                                          "Visual landing handoff blocked: OFFBOARD re-entry is inhibited after manual takeover in landing flow");
                        output.return_home_requested = false;
                        output.precision_landing_requested = false;
                        state_ = AutonomyState::ABORTED;
                    } else if (IsModeAllowedForOffboardEntry(input)) {
                        // We may already be in ALTCTL/POSCTL when mission handoff triggers.
                        // Mark pre-offboard as pending to avoid false "manual takeover" abort
                        // on the first PREPARE_OFFBOARD cycle.
                        preoffboard_mode_request_pending_ = true;
                        state_ = AutonomyState::PREPARE_OFFBOARD;
                    } else {
                        preoffboard_mode_request_pending_ = true;
                        state_ = AutonomyState::PREPARE_OFFBOARD;
                    }
                }
            }
            break;
        }

        case AutonomyState::PREPARE_OFFBOARD: {
            if (is_offboard_reentry_inhibited()) {
                ROS_WARN_THROTTLE(1.0,
                                  "PREPARE_OFFBOARD blocked: OFFBOARD re-entry is inhibited after manual takeover in landing flow");
                output.return_home_requested = false;
                output.precision_landing_requested = false;
                state_ = AutonomyState::ABORTED;
                break;
            }
            if (!UseVelocityControl() && !HasFreshPose(input)) {
                ROS_WARN_THROTTLE(1.0, "Cannot prepare OFFBOARD: local pose is stale or unavailable");
                break;
            }
            if (!HasFreshState(input)) {
                ROS_WARN_THROTTLE(1.0, "Cannot prepare OFFBOARD: flight mode/state is stale or unavailable");
                break;
            }
            if (!input.current_state.armed) {
                ROS_WARN_THROTTLE(1.0, "Cannot prepare OFFBOARD: vehicle is disarmed");
                break;
            }
            if (!IsFlightModeConfirmed(input, "OFFBOARD")) {
                if (!IsModeAllowedForOffboardEntry(input)) {
                    if (!active_return_mode_.empty() && !preoffboard_mode_request_pending_) {
                        ROS_WARN_THROTTLE(1.0,
                                          "Landing flow manually taken over before OFFBOARD (mode=%s), inhibiting further OFFBOARD entry",
                                          input.current_state.mode.c_str());
                        if (!params_.allow_offboard_reentry_after_manual_takeover) {
                            offboard_entry_inhibited_ = true;
                        }
                        output.return_home_requested = false;
                        output.precision_landing_requested = false;
                        state_ = AutonomyState::ABORTED;
                        break;
                    }
                    ROS_INFO_THROTTLE(1.0,
                                      "Preparing visual landing, requesting %s before OFFBOARD (current mode=%s)",
                                      params_.manual_takeover_mode.c_str(),
                                      input.current_state.mode.c_str());
                    preoffboard_mode_request_pending_ = true;
                    RequestFlightMode(mode_client, params_.manual_takeover_mode);
                    break;
                }

                if (IsModeAllowedForOffboardEntry(input)) {
                    const bool expected_preoffboard_mode =
                        (input.current_state.mode == params_.manual_takeover_mode) ||
                        (input.current_state.mode == "OFFBOARD");
                    if (!active_return_mode_.empty() &&
                        !preoffboard_mode_request_pending_ &&
                        !expected_preoffboard_mode) {
                        ROS_WARN_THROTTLE(1.0,
                                          "Landing flow manually taken over before OFFBOARD (mode=%s), inhibiting further OFFBOARD entry",
                                          input.current_state.mode.c_str());
                        if (!params_.allow_offboard_reentry_after_manual_takeover) {
                            offboard_entry_inhibited_ = true;
                        }
                        output.return_home_requested = false;
                        output.precision_landing_requested = false;
                        state_ = AutonomyState::ABORTED;
                        break;
                    }
                    preoffboard_mode_request_pending_ = false;
                }
            }

            PublishHoldSetpoint(input, position_pub, velocity_pub, output);

            if (offboard_prepare_started_.isZero()) {
                offboard_prepare_started_ = ros::Time::now();
            }

            if (IsFlightModeConfirmed(input, "OFFBOARD")) {
                preoffboard_mode_request_pending_ = false;
                offboard_prepare_started_ = ros::Time(0);
                // In return-flow handoff, force SEARCH_MARKER to first reach configured
                // search height before accepting marker detections.
                enforce_search_height_before_detection_ = !active_return_mode_.empty();
                state_ = AutonomyState::SEARCH_MARKER;
            } else if ((ros::Time::now() - offboard_prepare_started_).toSec() >= 1.0) {
                RequestFlightMode(mode_client, "OFFBOARD");
            }
            break;
        }

        case AutonomyState::SEARCH_MARKER: {
            if (!HasFreshState(input)) {
                output.search_pattern_status_text = "waiting_flight_state";
                ROS_WARN_THROTTLE(1.0, "SEARCH_MARKER waiting for fresh flight mode/state");
                PublishHoldSetpoint(input, position_pub, velocity_pub, output);
                break;
            }
            if (!input.current_state.armed) {
                output.search_pattern_status_text = "waiting_armed";
                ROS_WARN_THROTTLE(1.0, "SEARCH_MARKER waiting for vehicle to be armed");
                PublishHoldSetpoint(input, position_pub, velocity_pub, output);
                break;
            }
            if (HasFreshState(input) && !IsFlightModeConfirmed(input, "OFFBOARD")) {
                ROS_WARN_THROTTLE(1.0,
                                  "OFFBOARD exited during SEARCH_MARKER (mode=%s), aborting autonomy",
                                  input.current_state.mode.c_str());
                if (!params_.allow_offboard_reentry_after_manual_takeover) {
                    offboard_entry_inhibited_ = true;
                }
                output.return_home_requested = false;
                output.precision_landing_requested = false;
                manual_takeover_request_active_ = false;
                state_ = AutonomyState::ABORTED;
                break;
            }
            int rc_override_delta_pwm = 0;
            if (DetectRcManualTakeover(input, rc_override_delta_pwm)) {
                ROS_WARN("RC override detected during SEARCH_MARKER (max delta=%d pwm), requesting %s",
                         rc_override_delta_pwm,
                         params_.manual_takeover_mode.c_str());
                if (!params_.allow_offboard_reentry_after_manual_takeover) {
                    offboard_entry_inhibited_ = true;
                }
                manual_takeover_request_active_ = true;
                RequestFlightMode(mode_client, params_.manual_takeover_mode);
                output.return_home_requested = false;
                output.precision_landing_requested = false;
                state_ = AutonomyState::ABORTED;
                break;
            }
            if (!HasFreshPose(input)) {
                ROS_WARN_THROTTLE(1.0, "SEARCH_MARKER waiting for fresh local pose");
                PublishHoldSetpoint(input, position_pub, velocity_pub, output);
                break;
            }

            double current_height = 0.0;
            const bool height_available = TryGetCurrentHeightMeters(input,
                                                                   current_height,
                                                                   false);
            const ros::Time now = ros::Time::now();
            bool target_visible = HasFreshTargetPose(input);
            if (!search_anchor_valid_) {
                search_anchor_pose_ = input.current_pose;
                search_anchor_valid_ = true;
                search_anchor_height_m_ = height_available
                    ? current_height
                    : std::max(0.0, static_cast<double>(input.current_pose.pose.position.z));
                search_anchor_height_valid_ = height_available;
            }

            geometry_msgs::PoseStamped desired_pose = input.current_pose;
            desired_pose.header.stamp = now;
            desired_pose.header.frame_id = "map";

            if (!height_available) {
                search_height_pid_state_ = PidState();
                output.search_pattern_status_text = "waiting_height_source";
                ROS_WARN_THROTTLE(1.0, "SEARCH_MARKER waiting for fresh height source");
            } else {
                if (!search_pattern_state_.initialized) {
                    InitializeSearchPatternState(params_.search_pattern,
                                                 now,
                                                 current_height,
                                                 params_.search_height_m,
                                                 search_pattern_state_);
                }

                if (enforce_search_height_before_detection_) {
                    const double search_height_target_m = std::max(0.0, params_.search_height_m);
                    const double search_height_tol_m =
                        std::max(0.0, params_.search_pattern.height_reached_tolerance_m);
                    const bool search_height_reached =
                        std::abs(current_height - search_height_target_m) <= search_height_tol_m;
                    if (!search_height_reached) {
                        target_visible = false;
                        ROS_INFO_THROTTLE(1.0,
                                          "SEARCH_MARKER enforcing pre-search height: current=%.2fm target=%.2fm tol=%.2fm",
                                          current_height,
                                          search_height_target_m,
                                          search_height_tol_m);
                    } else {
                        enforce_search_height_before_detection_ = false;
                        ROS_INFO("SEARCH_MARKER reached configured search height %.2fm, enabling marker detection",
                                 search_height_target_m);
                    }
                }

                const bool search_pattern_was_initialized = search_pattern_state_.initialized;
                const SearchPatternPhase previous_search_phase = search_pattern_state_.phase;
                const SearchPatternCommand pattern_command =
                    StepSearchPattern(params_.search_pattern,
                                      now,
                                      current_height,
                                      true,
                                      params_.search_height_m,
                                      search_pattern_state_);
                const double search_hold_height_target_m = pattern_command.hold_height_target_m;
                output.search_pattern_status_text = pattern_command.status_text;

                // Keep SEARCH_MARKER motion behavior (figure-8 / staged search) even when
                // target is visible. State transition to VISUAL_DESCENT is handled by a
                // separate gate (distance + hold time), not by freezing SEARCH motion.
                desired_pose.pose.position.x = search_anchor_pose_.pose.position.x + pattern_command.local_offset.x;
                desired_pose.pose.position.y = search_anchor_pose_.pose.position.y + pattern_command.local_offset.y;
                desired_pose.pose.orientation = search_anchor_pose_.pose.orientation;

                const bool phase_changed =
                    !search_pattern_was_initialized ||
                    pattern_command.phase != previous_search_phase;
                if (phase_changed) {
                    if (pattern_command.timeout_hover) {
                        ROS_WARN("SEARCH_MARKER timed out after staged figure-8 search, hovering and waiting for target");
                    } else if (pattern_command.phase == SearchPatternPhase::ASCEND_TO_SAFE_HEIGHT) {
                        ROS_INFO("SEARCH_MARKER moving to fixed search height %.2fm before figure-8 search",
                                 pattern_command.hold_height_target_m);
                    } else if (pattern_command.reclimb_active) {
                        if (params_.search_pattern.reclimb_step_m <= 1e-3) {
                            ROS_INFO("SEARCH_MARKER repeating stage-3 figure-8 search (%d/%d) at %.2fm",
                                     pattern_command.stage3_retries_completed,
                                     std::max(0, params_.search_pattern.reclimb_repeats_max),
                                     pattern_command.hold_height_target_m);
                        } else {
                            ROS_INFO("SEARCH_MARKER reclimbing to %.2fm before repeating stage-3 figure-8 search (%d/%d)",
                                     pattern_command.hold_height_target_m,
                                     pattern_command.stage3_retries_completed,
                                     std::max(0, params_.search_pattern.reclimb_repeats_max));
                        }
                    } else {
                        ROS_INFO("SEARCH_MARKER entering %s", pattern_command.status_text.c_str());
                    }
                }

                if (search_anchor_height_valid_) {
                    const double search_height_delta_m = search_hold_height_target_m - search_anchor_height_m_;
                    desired_pose.pose.position.z =
                        std::max(0.1, search_anchor_pose_.pose.position.z + search_height_delta_m);
                } else {
                    desired_pose.pose.position.z = std::max(0.1, input.current_pose.pose.position.z);
                }

                ROS_DEBUG_THROTTLE(1.0,
                                   "SEARCH_MARKER %s: height=%.2fm target=%.2fm cmd_pose_map=(%.2f, %.2f, %.2f) mode=%s armed=%s",
                                   output.search_pattern_status_text.c_str(),
                                   current_height,
                                   search_hold_height_target_m,
                                   desired_pose.pose.position.x,
                                   desired_pose.pose.position.y,
                                   desired_pose.pose.position.z,
                                   input.current_state.mode.c_str(),
                                   input.current_state.armed ? "true" : "false");
            }

            position_pub.publish(desired_pose);
            output.published_command = true;
            RecordPositionCommand(desired_pose);

            if (target_visible) {
                last_marker_seen_ = now;
                stable_marker_frames_++;
                const double search_xy_err = std::sqrt(
                    input.target.relative_local.x * input.target.relative_local.x +
                    input.target.relative_local.y * input.target.relative_local.y);
                const bool search_xy_align_ok =
                    std::isfinite(search_xy_err) &&
                    search_xy_err <= std::max(0.0, params_.search_to_descent_xy_threshold_m);
                if (search_xy_align_ok) {
                    if (search_to_descent_gate_since_.isZero()) {
                        search_to_descent_gate_since_ = now;
                    }
                } else {
                    search_to_descent_gate_since_ = ros::Time(0);
                }
                const double search_hold_time_s = search_to_descent_gate_since_.isZero()
                    ? 0.0
                    : std::max(0.0, (now - search_to_descent_gate_since_).toSec());
                const bool search_hold_ok =
                    params_.search_to_descent_hold_time_s <= 1e-3 ||
                    search_hold_time_s >= params_.search_to_descent_hold_time_s;
                if (stable_marker_frames_ >= params_.search_stable_detection_frames &&
                    search_xy_align_ok &&
                    search_hold_ok) {
                    state_ = AutonomyState::VISUAL_DESCENT;
                }
                if (state_ == AutonomyState::SEARCH_MARKER) {
                    std::ostringstream oss;
                    oss << std::fixed << std::setprecision(2)
                        << "target_detected_gate xy=" << search_xy_err
                        << "m<=" << params_.search_to_descent_xy_threshold_m
                        << "m hold=" << search_hold_time_s
                        << "/" << params_.search_to_descent_hold_time_s << "s";
                    output.search_pattern_status_text = oss.str();
                }
            } else {
                stable_marker_frames_ = 0;
                search_to_descent_gate_since_ = ros::Time(0);
            }
            break;
        }

        case AutonomyState::VISUAL_DESCENT: {
            if (HasFreshState(input) && !IsFlightModeConfirmed(input, "OFFBOARD")) {
                if (landing_transition_pending_ && IsFlightModeConfirmed(input, "AUTO.LAND")) {
                    landing_transition_pending_ = false;
                    output.land_commit_gate_text = "Land gate: auto-land accepted";
                    state_ = AutonomyState::LAND_COMMIT;
                    break;
                }
                ROS_WARN_THROTTLE(1.0,
                                  "OFFBOARD exited during VISUAL_DESCENT (mode=%s), aborting autonomy",
                                  input.current_state.mode.c_str());
                landing_transition_pending_ = false;
                if (!params_.allow_offboard_reentry_after_manual_takeover) {
                    offboard_entry_inhibited_ = true;
                }
                output.return_home_requested = false;
                output.precision_landing_requested = false;
                manual_takeover_request_active_ = false;
                state_ = AutonomyState::ABORTED;
                break;
            }
            if (!HasFreshState(input)) {
                ROS_WARN_THROTTLE(1.0,
                                  "VISUAL_DESCENT waiting for fresh flight mode/state, freezing descent");
                PublishHoldSetpoint(input, position_pub, velocity_pub, output);
                output.land_commit_gate_text = "Land gate: blocked waiting state";
                break;
            }
            int rc_override_delta_pwm = 0;
            if (DetectRcManualTakeover(input, rc_override_delta_pwm)) {
                ROS_WARN("RC override detected during VISUAL_DESCENT (max delta=%d pwm), requesting %s",
                         rc_override_delta_pwm,
                         params_.manual_takeover_mode.c_str());
                if (!params_.allow_offboard_reentry_after_manual_takeover) {
                    offboard_entry_inhibited_ = true;
                }
                manual_takeover_request_active_ = true;
                RequestFlightMode(mode_client, params_.manual_takeover_mode);
                output.return_home_requested = false;
                output.precision_landing_requested = false;
                state_ = AutonomyState::ABORTED;
                break;
            }
            if (HasFreshTargetPose(input) && HasFreshPose(input)) {
                last_marker_seen_ = ros::Time::now();
                const int stable_frame_cap =
                    std::max(params_.search_stable_detection_frames,
                             params_.land_commit_stable_detection_frames) * 4;
                stable_marker_frames_ = std::min(stable_marker_frames_ + 1, std::max(4, stable_frame_cap));

                const double horizontal_error = std::sqrt(
                    input.target.relative_local.x * input.target.relative_local.x +
                    input.target.relative_local.y * input.target.relative_local.y);
                const ros::Time now = ros::Time::now();
                const double land_commit_accept_xy_m =
                    (params_.land_commit_accept_xy_m > 1e-6)
                        ? params_.land_commit_accept_xy_m
                        : params_.xy_align_land_threshold_m;
                const double land_commit_accept_yaw_deg =
                    (params_.land_commit_accept_yaw_deg > 1e-6)
                        ? params_.land_commit_accept_yaw_deg
                        : params_.yaw_align_land_threshold_deg;
                double current_height = 0.0;
                const bool height_available = TryGetCurrentHeightMeters(input,
                                                                       current_height,
                                                                       params_.require_lidar_for_descent);

                geometry_msgs::Point local_error = input.target.relative_local;
                local_error.z = 0.0;

                geometry_msgs::Point local_step = local_error;
                local_step.x *= params_.xy_position_gain;
                local_step.y *= params_.xy_position_gain;
                local_step = ClampHorizontalStep(local_step, params_.max_xy_step_m);

                const bool target_yaw_valid = HasFreshTargetYawLocal(input) && HasFreshPose(input);
                const double target_yaw_measurement_rad = input.target.marker_yaw_local_rad;
                const double target_yaw_error_rad = input.target.yaw_error_rad;

                bool yaw_gate_ready = false;
                double yaw_gate_hold_s = 0.0;
                if (params_.yaw_control_enabled &&
                    target_yaw_valid) {
                    const double stable_delta_rad = DegToRad(params_.yaw_control_stable_delta_deg);
                    const double jump_reject_delta_rad = DegToRad(45.0);
                    const bool yaw_measurement_continuous =
                        !last_yaw_measurement_time_.isZero() &&
                        (now - last_yaw_measurement_time_).toSec() <=
                            std::max(0.2, 2.0 / std::max(input.publish_rate, 1.0));
                    if (!yaw_measurement_continuous) {
                        // Fresh stream start/restart: re-arm stability timer instead of
                        // accepting yaw control immediately.
                        yaw_stable_since_ = now;
                        yaw_control_active_ = false;
                    } else {
                        const double yaw_delta_abs =
                            std::abs(WrapAngleRad(target_yaw_measurement_rad - last_yaw_measurement_rad_));
                        if (yaw_delta_abs > jump_reject_delta_rad) {
                            // Reject abrupt yaw jumps from vision branch flips/noise.
                            yaw_stable_since_ = ros::Time(0);
                            yaw_control_active_ = false;
                        } else if (yaw_delta_abs <= stable_delta_rad) {
                            if (yaw_stable_since_.isZero()) {
                                yaw_stable_since_ = now;
                            }
                        } else {
                            yaw_stable_since_ = now;
                            yaw_control_active_ = false;
                        }
                    }

                    last_yaw_measurement_rad_ = target_yaw_measurement_rad;
                    last_yaw_measurement_time_ = now;

                    if (!yaw_stable_since_.isZero() &&
                        (now - yaw_stable_since_).toSec() >= params_.yaw_control_stable_hold_time_s) {
                        yaw_control_active_ = true;
                    }

                    yaw_gate_ready = yaw_control_active_;
                    if (!yaw_stable_since_.isZero()) {
                        yaw_gate_hold_s = std::max(0.0, (now - yaw_stable_since_).toSec());
                    }
                } else {
                    yaw_stable_since_ = ros::Time(0);
                    last_yaw_measurement_time_ = ros::Time(0);
                    yaw_control_active_ = false;
                }
                output.yaw_gate_ready = yaw_gate_ready;
                output.yaw_gate_hold_s = yaw_gate_hold_s;

                const double descent_rate = horizontal_error <= params_.xy_align_descent_threshold_m
                    ? params_.aligned_descent_rate_mps
                    : params_.unaligned_descent_rate_mps;
                double descent_rate_limited = descent_rate;
                const double land_commit_height_target = std::max(0.0, params_.land_commit_height_m);
                if (height_available &&
                    params_.low_altitude_descent_start_height_m > 0.0 &&
                    params_.low_altitude_descent_rate_mps >= 0.0) {
                    const double low_altitude_gate_m = std::max(
                        land_commit_height_target,
                        params_.low_altitude_descent_start_height_m);
                    if (current_height <= low_altitude_gate_m) {
                        descent_rate_limited = std::min(descent_rate_limited,
                                                        params_.low_altitude_descent_rate_mps);
                    }
                }
                const bool small_marker_target =
                    std::isfinite(input.target.marker_size_m) &&
                    input.target.marker_size_m > 1e-6 &&
                    input.target.marker_size_m < (0.5 * std::max(1e-6, params_.marker_size_m));
                if (small_marker_target &&
                    horizontal_error > params_.xy_align_descent_threshold_m &&
                    params_.small_marker_unaligned_descent_rate_mps >= 0.0) {
                    descent_rate_limited = std::min(descent_rate_limited, params_.small_marker_unaligned_descent_rate_mps);
                }

                if (recovery_reacquire_gate_active_) {
                    if (recovery_reacquire_gate_since_.isZero()) {
                        recovery_reacquire_gate_since_ = now;
                    }
                    const double freeze_elapsed_s =
                        std::max(0.0, (now - recovery_reacquire_gate_since_).toSec());
                    const double freeze_time_s = std::max(0.0, params_.recovery_reacquire_freeze_time_s);
                    const double release_xy_threshold_m = std::max(
                        0.0,
                        params_.recovery_reacquire_release_xy_threshold_m > 1e-6
                            ? params_.recovery_reacquire_release_xy_threshold_m
                            : params_.xy_align_descent_threshold_m);
                    const int release_stable_frames =
                        std::max(1, params_.recovery_reacquire_release_stable_frames);
                    const bool reacquire_alignment_ready =
                        (stable_marker_frames_ >= release_stable_frames) &&
                        (horizontal_error <= release_xy_threshold_m);
                    if (freeze_elapsed_s < freeze_time_s || !reacquire_alignment_ready) {
                        descent_rate_limited = 0.0;
                        std::ostringstream gate_oss;
                        gate_oss << std::fixed << std::setprecision(2)
                                 << "Reacquire hold: t=" << freeze_elapsed_s << "/" << freeze_time_s
                                 << "s stable=" << stable_marker_frames_ << "/" << release_stable_frames
                                 << " err=" << horizontal_error << "m<=" << release_xy_threshold_m << "m";
                        output.small_marker_phase_text = gate_oss.str();
                    } else {
                        recovery_reacquire_gate_active_ = false;
                        recovery_reacquire_gate_since_ = ros::Time(0);
                    }
                }

                SmallMarkerPhaseInput small_phase_input;
                small_phase_input.now = now;
                small_phase_input.in_visual_descent = true;
                small_phase_input.height_available = height_available;
                small_phase_input.current_height_m = current_height;
                small_phase_input.target_fresh = HasFreshTargetPose(input);
                small_phase_input.small_marker_target = small_marker_target;
                const SmallMarkerPhaseOutput small_phase_output = small_marker_phase_sm_.Step(small_phase_input);
                output.small_marker_phase_text = small_phase_output.status;
                if (small_phase_output.phase_active) {
                    if (std::isfinite(small_phase_output.descent_rate_cap_mps)) {
                        descent_rate_limited = std::min(descent_rate_limited,
                                                        std::max(0.0, small_phase_output.descent_rate_cap_mps));
                    }
                    if (!small_phase_output.descent_allowed) {
                        descent_rate_limited = 0.0;
                    }
                }
                const bool yaw_aligned_for_descent =
                    (!params_.yaw_control_enabled) ||
                    (yaw_gate_ready &&
                     target_yaw_valid &&
                     std::abs(target_yaw_error_rad) <= DegToRad(land_commit_accept_yaw_deg));
                bool precommit_hold_active = false;
                if (height_available) {
                    const double precommit_guard_start_height_m = std::max(
                        land_commit_height_target,
                        params_.precommit_geometry_guard_start_height_m);
                    const bool in_precommit_guard_window =
                        params_.precommit_geometry_hold_time_s > 0.0 &&
                        precommit_guard_start_height_m > land_commit_height_target + 1e-3 &&
                        current_height <= precommit_guard_start_height_m &&
                        current_height > land_commit_height_target;
                    if (in_precommit_guard_window) {
                        const bool precommit_geometry_ready =
                            stable_marker_frames_ >= params_.land_commit_stable_detection_frames &&
                            horizontal_error <= land_commit_accept_xy_m &&
                            yaw_aligned_for_descent;
                        if (precommit_geometry_ready) {
                            if (precommit_geometry_since_.isZero()) {
                                precommit_geometry_since_ = now;
                            }
                            const double precommit_hold_time_s =
                                std::max(0.0, (now - precommit_geometry_since_).toSec());
                            if (precommit_hold_time_s < params_.precommit_geometry_hold_time_s) {
                                descent_rate_limited = 0.0;
                                precommit_hold_active = true;
                            }
                        } else {
                            precommit_geometry_since_ = ros::Time(0);
                            descent_rate_limited = 0.0;
                            precommit_hold_active = true;
                        }
                    } else {
                        precommit_geometry_since_ = ros::Time(0);
                    }
                } else {
                    precommit_geometry_since_ = ros::Time(0);
                }
                if (UseVelocityControl()) {
                    geometry_msgs::Vector3 linear_cmd;
                    linear_cmd.x = ComputeSymmetricPidCommand(local_error.x,
                                                             params_.xy_velocity_p_gain,
                                                             params_.xy_velocity_i_gain,
                                                             params_.xy_velocity_d_gain,
                                                             params_.max_xy_velocity_mps,
                                                             now,
                                                             xy_velocity_x_pid_state_);
                    linear_cmd.y = ComputeSymmetricPidCommand(local_error.y,
                                                              params_.xy_velocity_p_gain,
                                                              params_.xy_velocity_i_gain,
                                                              params_.xy_velocity_d_gain,
                                                              params_.max_xy_velocity_mps,
                                                              now,
                                                              xy_velocity_y_pid_state_);
                    linear_cmd.z = 0.0;
                    if (height_available) {
                        if (current_height > land_commit_height_target) {
                            // Approach the AUTO.LAND handoff height, then hold there while
                            // land-commit conditions are evaluated. Continuing to drive to 0 m
                            // lets the vehicle sink past the handoff gate and can push the tag
                            // out of view before AUTO.LAND is accepted.
                            linear_cmd.z = ComputeDescendingPidCommand(current_height,
                                                                       land_commit_height_target,
                                                                       params_.descent_height_p_gain,
                                                                       params_.descent_height_i_gain,
                                                                       params_.descent_height_d_gain,
                                                                       descent_rate_limited,
                                                                       now,
                                                                       descent_height_pid_state_);
                            const double min_commit_approach_speed_mps = std::min(descent_rate_limited, 0.05);
                            linear_cmd.z = std::min(linear_cmd.z, -min_commit_approach_speed_mps);
                        } else {
                            linear_cmd.z = 0.0;
                            descent_height_pid_state_ = PidState();
                        }
                    } else {
                        descent_height_pid_state_ = PidState();
                        ROS_WARN_THROTTLE(1.0, "VISUAL_DESCENT waiting for fresh height source, freezing descent");
                    }

                    double yaw_rate_cmd = 0.0;
                    if (yaw_gate_ready) {
                        const double yaw_rate_limit = DegToRad(params_.max_yaw_step_deg);
                        yaw_rate_cmd = std::clamp(
                            target_yaw_error_rad * params_.yaw_control_gain,
                            -yaw_rate_limit,
                            yaw_rate_limit);
                    }

                    const mavros_msgs::PositionTarget velocity_target = MakeLocalVelocityCommand(linear_cmd, yaw_rate_cmd);
                    velocity_pub.publish(velocity_target);
                    output.published_command = true;
                    RecordVelocityCommand(velocity_target);
                } else {
                    geometry_msgs::PoseStamped desired_pose = input.current_pose;
                    desired_pose.header.stamp = now;
                    desired_pose.header.frame_id = "map";
                    desired_pose.pose.position.x += local_step.x;
                    desired_pose.pose.position.y += local_step.y;

                    if (height_available) {
                        if (current_height > land_commit_height_target) {
                            desired_pose.pose.position.z = std::max(
                                land_commit_height_target,
                                desired_pose.pose.position.z - descent_rate_limited / input.publish_rate);
                        } else {
                            desired_pose.pose.position.z = input.current_pose.pose.position.z;
                        }
                    } else {
                        ROS_WARN_THROTTLE(1.0, "VISUAL_DESCENT waiting for fresh height source, freezing descent");
                    }
                    desired_pose.pose.position.z = std::max(0.1, desired_pose.pose.position.z);
                    desired_pose.pose.orientation = input.current_pose.pose.orientation;
                    if (yaw_gate_ready) {
                        const double current_yaw = GetYawFromQuaternion(input.current_pose.pose.orientation);
                        const double yaw_step_limit = DegToRad(params_.max_yaw_step_deg);
                        const double yaw_step = std::clamp(
                            input.target.yaw_error_rad * params_.yaw_control_gain,
                            -yaw_step_limit,
                            yaw_step_limit);
                        desired_pose.pose.orientation = QuaternionFromYaw(current_yaw + yaw_step);
                    }

                    position_pub.publish(desired_pose);
                    output.published_command = true;
                    RecordPositionCommand(desired_pose);
                }

                ROS_INFO_THROTTLE(0.5,
                    "Visual descent: body err=(%.2f, %.2f, %.2f)m local err=(%.2f, %.2f, %.2f)m height=%.2fm reproj=%.2f age=%.3fs yaw_gate=%s",
                    input.target.relative_body.x,
                    input.target.relative_body.y,
                    input.target.relative_body.z,
                    input.target.relative_local.x,
                    input.target.relative_local.y,
                    input.target.relative_local.z,
                    current_height,
                    input.target.reprojection_error,
                    input.target.age_s,
                    yaw_gate_ready ? "ready" : "hold");

                const double yaw_error_abs_deg =
                    target_yaw_valid ? (std::abs(target_yaw_error_rad) * kRadToDeg)
                                     : std::numeric_limits<double>::infinity();
                const bool yaw_aligned =
                    (!params_.yaw_control_enabled ||
                     !yaw_gate_ready ||
                     !target_yaw_valid ||
                     yaw_error_abs_deg <= params_.yaw_align_land_threshold_deg);
                bool velocity_stable = false;
                double horizontal_speed = std::numeric_limits<double>::infinity();
                double vertical_speed = std::numeric_limits<double>::infinity();
                double yaw_rate_abs = std::numeric_limits<double>::infinity();
                std::string velocity_gate_source = "none";
                if (HasFreshVelocity(input)) {
                    const double vx = input.current_velocity.twist.linear.x;
                    const double vy = input.current_velocity.twist.linear.y;
                    const double vz = input.current_velocity.twist.linear.z;
                    const double yaw_rate = input.current_velocity.twist.angular.z;
                    horizontal_speed = std::sqrt(vx * vx + vy * vy);
                    vertical_speed = std::abs(vz);
                    yaw_rate_abs = std::abs(yaw_rate);
                    velocity_stable =
                        std::isfinite(horizontal_speed) &&
                        std::isfinite(vertical_speed) &&
                        std::isfinite(yaw_rate_abs) &&
                        horizontal_speed <= params_.land_commit_max_horizontal_speed_mps &&
                        vertical_speed <= params_.land_commit_max_vertical_speed_mps &&
                        yaw_rate_abs <= DegToRad(params_.land_commit_max_yaw_rate_deg_s);
                    velocity_gate_source = "mavros_velocity";
                } else if (UseVelocityControl() &&
                           last_command_valid_ &&
                           last_command_type_ == LastCommandType::VELOCITY &&
                           !last_command_velocity_target_.header.stamp.isZero() &&
                           (now - last_command_velocity_target_.header.stamp).toSec() <=
                               std::max(0.2, 2.0 * params_.max_velocity_age_s)) {
                    const double vx = last_command_velocity_target_.velocity.x;
                    const double vy = last_command_velocity_target_.velocity.y;
                    const double vz = last_command_velocity_target_.velocity.z;
                    const double yaw_rate = last_command_velocity_target_.yaw_rate;
                    horizontal_speed = std::sqrt(vx * vx + vy * vy);
                    vertical_speed = std::abs(vz);
                    yaw_rate_abs = std::abs(yaw_rate);
                    velocity_stable =
                        std::isfinite(horizontal_speed) &&
                        std::isfinite(vertical_speed) &&
                        std::isfinite(yaw_rate_abs) &&
                        horizontal_speed <= params_.land_commit_max_horizontal_speed_mps &&
                        vertical_speed <= params_.land_commit_max_vertical_speed_mps &&
                        yaw_rate_abs <= DegToRad(params_.land_commit_max_yaw_rate_deg_s);
                    velocity_gate_source = "cmd_fallback";
                }
                // LAND_COMMIT gate:
                // Entry uses strict height <= land_commit_height_m.
                // Once hold timing has started, allow a small rebound (height hysteresis)
                // to avoid timer reset due to contact/estimation jitter.
                const double land_commit_height_entry_m = std::max(0.0, params_.land_commit_height_m);
                const double land_commit_height_hold_tolerance_m =
                    std::max(0.0, params_.land_commit_height_hold_tolerance_m);
                const bool land_commit_hold_started = !land_commit_conditions_since_.isZero();
                const double land_commit_height_limit_m = land_commit_height_entry_m +
                    (land_commit_hold_started ? land_commit_height_hold_tolerance_m : 0.0);
                const bool land_commit_height_ok =
                    height_available && current_height <= land_commit_height_limit_m;
                const bool yaw_aligned_accept =
                    (!params_.yaw_control_enabled) ||
                    (yaw_gate_ready &&
                     target_yaw_valid &&
                     yaw_error_abs_deg <= land_commit_accept_yaw_deg);
                const bool land_commit_geometry_base_ok =
                    stable_marker_frames_ >= params_.land_commit_stable_detection_frames &&
                    horizontal_error <= land_commit_accept_xy_m &&
                    yaw_aligned_accept;
                bool convergence_ok = true;
                if (land_commit_geometry_base_ok) {
                    const double worsen_xy_m = std::max(0.0, params_.land_commit_convergence_worsen_xy_m);
                    const double worsen_yaw_deg = std::max(0.0, params_.land_commit_convergence_worsen_yaw_deg);
                    if (std::isfinite(land_commit_prev_xy_error_) &&
                        std::isfinite(horizontal_error) &&
                        horizontal_error > land_commit_prev_xy_error_ + worsen_xy_m) {
                        ++land_commit_convergence_worsen_frames_;
                    } else if (std::isfinite(land_commit_prev_yaw_error_deg_) &&
                               std::isfinite(yaw_error_abs_deg) &&
                               yaw_error_abs_deg > land_commit_prev_yaw_error_deg_ + worsen_yaw_deg) {
                        ++land_commit_convergence_worsen_frames_;
                    } else {
                        land_commit_convergence_worsen_frames_ =
                            std::max(0, land_commit_convergence_worsen_frames_ - 1);
                    }
                    land_commit_prev_xy_error_ = horizontal_error;
                    land_commit_prev_yaw_error_deg_ = yaw_error_abs_deg;
                    if (land_commit_convergence_worsen_frames_ >
                        std::max(0, params_.land_commit_convergence_max_worsen_frames)) {
                        land_commit_convergence_since_ = ros::Time(0);
                    }
                    if (land_commit_convergence_since_.isZero()) {
                        land_commit_convergence_since_ = now;
                    }
                    const double convergence_hold_time_s =
                        std::max(0.0, params_.land_commit_convergence_hold_time_s);
                    const double convergence_elapsed_s =
                        std::max(0.0, (now - land_commit_convergence_since_).toSec());
                    convergence_ok = convergence_elapsed_s >= convergence_hold_time_s;
                } else {
                    land_commit_convergence_since_ = ros::Time(0);
                    land_commit_prev_xy_error_ = std::numeric_limits<double>::infinity();
                    land_commit_prev_yaw_error_deg_ = std::numeric_limits<double>::infinity();
                    land_commit_convergence_worsen_frames_ = 0;
                    convergence_ok = false;
                }
                const bool land_commit_non_height_ok =
                    land_commit_geometry_base_ok &&
                    convergence_ok &&
                    velocity_stable;
                bool land_commit_height_temporarily_tolerated = false;
                if (!land_commit_height_ok &&
                    land_commit_hold_started &&
                    land_commit_non_height_ok &&
                    params_.land_commit_height_violation_grace_s > 1e-3) {
                    if (land_commit_height_violation_since_.isZero()) {
                        land_commit_height_violation_since_ = now;
                    }
                    const double violation_age_s =
                        std::max(0.0, (now - land_commit_height_violation_since_).toSec());
                    if (violation_age_s <= params_.land_commit_height_violation_grace_s) {
                        land_commit_height_temporarily_tolerated = true;
                    }
                } else if (land_commit_height_ok) {
                    land_commit_height_violation_since_ = ros::Time(0);
                }
                const bool land_commit_window_ok =
                    (land_commit_height_ok || land_commit_height_temporarily_tolerated) &&
                    land_commit_non_height_ok;
                if (land_commit_window_ok) {
                    if (land_commit_conditions_since_.isZero()) {
                        land_commit_conditions_since_ = ros::Time::now();
                    }
                    const double hold_time = (ros::Time::now() - land_commit_conditions_since_).toSec();
                    if (IsFlightModeConfirmed(input, "AUTO.LAND")) {
                        landing_transition_pending_ = false;
                        output.land_commit_gate_text = "Land gate: ready";
                        state_ = AutonomyState::LAND_COMMIT;
                    } else if (hold_time >= params_.land_commit_hold_time_s) {
                        output.land_commit_gate_text = "Land gate: ready";
                    } else {
                        std::ostringstream oss;
                        oss << std::fixed << std::setprecision(2)
                            << "Land gate: hold " << hold_time << "/" << params_.land_commit_hold_time_s << "s";
                        output.land_commit_gate_text = oss.str();
                    }
                    ROS_INFO_THROTTLE(0.5,
                        "Land commit window active: err=%.3fm h=%.3fm vxy=%.3fm/s vz=%.3fm/s yaw_rate=%.2fdeg/s hold=%.2fs/%.2fs",
                        horizontal_error,
                        current_height,
                        horizontal_speed,
                        vertical_speed,
                        yaw_rate_abs * kRadToDeg,
                        hold_time,
                        params_.land_commit_hold_time_s);
                    if (!IsFlightModeConfirmed(input, "AUTO.LAND") &&
                        hold_time >= params_.land_commit_hold_time_s) {
                        const bool mode_request_sent = RequestFlightMode(mode_client, "AUTO.LAND");
                        if (mode_request_sent) {
                            landing_transition_pending_ = true;
                        }
                    }
                } else {
                    if (!height_available) {
                        output.land_commit_gate_text = "Land gate: blocked waiting lidar";
                    } else if (precommit_hold_active) {
                        std::ostringstream oss;
                        const double precommit_hold_time_s = precommit_geometry_since_.isZero()
                            ? 0.0
                            : std::max(0.0, (now - precommit_geometry_since_).toSec());
                        oss << std::fixed << std::setprecision(2)
                            << "Precommit hold: "
                            << precommit_hold_time_s << "/" << params_.precommit_geometry_hold_time_s
                            << "s";
                        output.land_commit_gate_text = oss.str();
                    } else if (current_height > land_commit_height_limit_m) {
                        std::ostringstream oss;
                        oss << std::fixed << std::setprecision(2)
                            << "Land gate: waiting height <= " << land_commit_height_limit_m << "m";
                        output.land_commit_gate_text = oss.str();
                    } else if (stable_marker_frames_ < params_.land_commit_stable_detection_frames) {
                        std::ostringstream oss;
                        oss << "Land gate: waiting stable target "
                            << stable_marker_frames_ << "/" << params_.land_commit_stable_detection_frames;
                        output.land_commit_gate_text = oss.str();
                    } else if (horizontal_error > land_commit_accept_xy_m) {
                        std::ostringstream oss;
                        oss << std::fixed << std::setprecision(2)
                            << "Land gate: waiting XY align err=" << horizontal_error
                            << "m <= " << land_commit_accept_xy_m << "m";
                        output.land_commit_gate_text = oss.str();
                    } else if (!yaw_aligned_accept) {
                        std::ostringstream oss;
                        oss << std::fixed << std::setprecision(1)
                            << "Land gate: waiting yaw align err="
                            << yaw_error_abs_deg
                            << "deg <= " << land_commit_accept_yaw_deg << "deg";
                        output.land_commit_gate_text = oss.str();
                    } else if (!convergence_ok) {
                        const double convergence_elapsed_s = land_commit_convergence_since_.isZero()
                            ? 0.0
                            : std::max(0.0, (now - land_commit_convergence_since_).toSec());
                        std::ostringstream oss;
                        oss << std::fixed << std::setprecision(2)
                            << "Land gate: waiting convergence "
                            << convergence_elapsed_s << "/" << params_.land_commit_convergence_hold_time_s
                            << "s worsen=" << land_commit_convergence_worsen_frames_ << "/"
                            << params_.land_commit_convergence_max_worsen_frames;
                        output.land_commit_gate_text = oss.str();
                    } else if (!velocity_stable) {
                        std::ostringstream oss;
                        oss << std::fixed << std::setprecision(2)
                            << "Land gate: waiting velocity stable(" << velocity_gate_source << ") vxy=" << horizontal_speed
                            << "m/s vz=" << vertical_speed
                            << "m/s yaw_rate=" << yaw_rate_abs * kRadToDeg
                            << "deg/s";
                        output.land_commit_gate_text = oss.str();
                    }
                    land_commit_conditions_since_ = ros::Time(0);
                    land_commit_height_violation_since_ = ros::Time(0);
                    if (!land_commit_geometry_base_ok) {
                        land_commit_convergence_since_ = ros::Time(0);
                        land_commit_prev_xy_error_ = std::numeric_limits<double>::infinity();
                        land_commit_prev_yaw_error_deg_ = std::numeric_limits<double>::infinity();
                        land_commit_convergence_worsen_frames_ = 0;
                    }
                }
            } else if (last_command_valid_ &&
                       (ros::Time::now() - last_marker_seen_).toSec() <= params_.marker_lost_timeout_s) {
                // Treat short target dropouts as transient flicker instead of a full reset.
                // This prevents LAND_COMMIT gating from being starved by single-frame misses.
                stable_marker_frames_ = std::max(0, stable_marker_frames_ - 1);
                ResetVelocityPidStates();
                land_commit_conditions_since_ = ros::Time(0);
                land_commit_height_violation_since_ = ros::Time(0);
                land_commit_convergence_since_ = ros::Time(0);
                land_commit_prev_xy_error_ = std::numeric_limits<double>::infinity();
                land_commit_prev_yaw_error_deg_ = std::numeric_limits<double>::infinity();
                land_commit_convergence_worsen_frames_ = 0;
                precommit_geometry_since_ = ros::Time(0);
                yaw_stable_since_ = ros::Time(0);
                last_yaw_measurement_time_ = ros::Time(0);
                yaw_control_active_ = false;
                if (UseVelocityControl()) {
                    geometry_msgs::Vector3 zero_linear;
                    zero_linear.x = 0.0;
                    zero_linear.y = 0.0;
                    zero_linear.z = 0.0;
                    const mavros_msgs::PositionTarget velocity_target = MakeVelocityCommand(zero_linear, 0.0);
                    velocity_pub.publish(velocity_target);
                    output.published_command = true;
                    RecordVelocityCommand(velocity_target);
                } else {
                    geometry_msgs::PoseStamped hold_pose = last_command_pose_;
                    hold_pose.header.stamp = ros::Time::now();
                    if (HasFreshPose(input)) {
                        hold_pose.pose.position.z = std::max(0.1, input.current_pose.pose.position.z);
                    }
                    position_pub.publish(hold_pose);
                    output.published_command = true;
                    RecordPositionCommand(hold_pose);
                }
            } else {
                stable_marker_frames_ = 0;
                ResetVelocityPidStates();
                land_commit_conditions_since_ = ros::Time(0);
                land_commit_height_violation_since_ = ros::Time(0);
                land_commit_convergence_since_ = ros::Time(0);
                land_commit_prev_xy_error_ = std::numeric_limits<double>::infinity();
                land_commit_prev_yaw_error_deg_ = std::numeric_limits<double>::infinity();
                land_commit_convergence_worsen_frames_ = 0;
                precommit_geometry_since_ = ros::Time(0);
                yaw_stable_since_ = ros::Time(0);
                last_yaw_measurement_time_ = ros::Time(0);
                yaw_control_active_ = false;
                search_anchor_valid_ = false;
                if (!params_.descent_recovery_enabled) {
                    output.recovery_status_text = "recovery_disabled_direct_search";
                    output.search_pattern_status_text = "reenter_search_after_descent_loss";
                    ROS_WARN_THROTTLE(1.0,
                                      "Marker lost for too long during descent, returning directly to SEARCH_MARKER because descent recovery is disabled");
                    enforce_search_height_before_detection_ = false;
                    state_ = AutonomyState::SEARCH_MARKER;
                } else if (descent_recovery_attempts_ <
                           std::max(0, params_.descent_recovery_attempts_max)) {
                    ++descent_recovery_attempts_;
                    output.descent_recovery_attempts = descent_recovery_attempts_;
                    std::ostringstream oss;
                    oss << "recovery_research_attempt_" << descent_recovery_attempts_;
                    output.recovery_status_text = oss.str();
                    output.search_pattern_status_text = "reenter_search_after_descent_loss";
                    ROS_WARN_THROTTLE(1.0,
                                      "Marker lost for too long during descent, recovery attempt %d/%d: returning to SEARCH_MARKER at safe search height",
                                      descent_recovery_attempts_,
                                      std::max(0, params_.descent_recovery_attempts_max));
                    enforce_search_height_before_detection_ = false;
                    recovery_reacquire_gate_since_ = ros::Time(0);
                    recovery_reacquire_gate_active_ = true;
                    state_ = AutonomyState::SEARCH_MARKER;
                } else {
                    output.recovery_decision_pending = true;
                    output.recovery_prompt_text =
                        "Descent recovery failed twice. Press 1 to hover in place, 2 to climb to safe height and hover.";
                    output.recovery_status_text = "awaiting_operator_decision";
                    ROS_WARN_THROTTLE(1.0,
                                      "Marker lost for too long during descent and recovery limit reached, waiting for operator decision");
                    state_ = AutonomyState::RECOVERY_DECISION;
                }
            }
            break;
        }

        case AutonomyState::RECOVERY_DECISION: {
            PublishHoldSetpoint(input, position_pub, velocity_pub, output);
            output.recovery_decision_pending = true;
            output.recovery_prompt_text =
                "Descent recovery failed twice. Press 1 to hover in place, 2 to climb to safe height and hover.";
            output.recovery_status_text = "awaiting_operator_decision";

            if (input.recovery_operator_decision == RecoveryOperatorDecision::HOVER_IN_PLACE) {
                ROS_WARN("Operator selected recovery action: hover in place");
                state_ = AutonomyState::RECOVERY_HOVER;
            } else if (input.recovery_operator_decision == RecoveryOperatorDecision::CLIMB_AND_HOVER) {
                ROS_WARN("Operator selected recovery action: climb to safe height and hover");
                ResetVelocityPidStates();
                state_ = AutonomyState::RECOVERY_SAFE_HOVER;
            }
            break;
        }

        case AutonomyState::RECOVERY_HOVER: {
            PublishHoldSetpoint(input, position_pub, velocity_pub, output);
            output.recovery_status_text = "hover_in_place";
            break;
        }

        case AutonomyState::RECOVERY_SAFE_HOVER: {
            output.recovery_status_text = "climb_to_safe_hover";
            double current_height = 0.0;
            const bool height_available = TryGetCurrentHeightMeters(input,
                                                                   current_height,
                                                                   false);
            const double safe_hover_height_target =
                std::max(current_height, std::max(params_.search_height_m, params_.descent_recovery_safe_hover_height_m));

            if (!height_available) {
                PublishHoldSetpoint(input, position_pub, velocity_pub, output);
                output.recovery_status_text = "waiting_height_for_safe_hover";
                ROS_WARN_THROTTLE(1.0, "RECOVERY_SAFE_HOVER waiting for fresh height source");
                break;
            }

            if (UseVelocityControl()) {
                geometry_msgs::Vector3 linear_cmd;
                linear_cmd.x = 0.0;
                linear_cmd.y = 0.0;
                linear_cmd.z = ComputeSymmetricPidCommand(safe_hover_height_target - current_height,
                                                          params_.search_height_p_gain,
                                                          params_.search_height_i_gain,
                                                          params_.search_height_d_gain,
                                                          params_.search_descent_rate_mps,
                                                          ros::Time::now(),
                                                          search_height_pid_state_);
                if (std::abs(safe_hover_height_target - current_height) <=
                    std::max(0.0, params_.descent_recovery_height_tolerance_m)) {
                    linear_cmd.z = 0.0;
                    output.recovery_status_text = "safe_hover_reached";
                }
                const mavros_msgs::PositionTarget velocity_target = MakeVelocityCommand(linear_cmd, 0.0);
                velocity_pub.publish(velocity_target);
                RecordVelocityCommand(velocity_target);
                output.published_command = true;
            } else {
                if (!HasFreshPose(input)) {
                    ROS_WARN_THROTTLE(1.0, "RECOVERY_SAFE_HOVER waiting for fresh pose");
                    break;
                }
                geometry_msgs::PoseStamped desired_pose = input.current_pose;
                desired_pose.header.stamp = ros::Time::now();
                desired_pose.header.frame_id = "map";
                desired_pose.pose.position.z = std::max(desired_pose.pose.position.z, safe_hover_height_target);
                position_pub.publish(desired_pose);
                RecordPositionCommand(desired_pose);
                output.published_command = true;
                if (std::abs(safe_hover_height_target - current_height) <=
                    std::max(0.0, params_.descent_recovery_height_tolerance_m)) {
                    output.recovery_status_text = "safe_hover_reached";
                }
            }
            break;
        }

        case AutonomyState::LAND_COMMIT: {
            const bool landed = HasFreshExtendedState(input) &&
                (input.ext_state.landed_state == mavros_msgs::ExtendedState::LANDED_STATE_ON_GROUND);
            const bool disarmed = HasFreshState(input) && !input.current_state.armed;
            if (disarmed || landed) {
                output.return_home_requested = false;
                output.precision_landing_requested = false;
                state_ = AutonomyState::LANDED;
            }
            break;
        }

        case AutonomyState::LANDED:
        case AutonomyState::ABORTED: {
            output.return_home_requested = false;
            output.precision_landing_requested = false;
            break;
        }

        case AutonomyState::IDLE:
            break;
    }

    output.state = state_;
    output.dock_target = dock_target_;
    output.dock_source = dock_target_source_;
    output.active_return_mode = active_return_mode_.empty() ? configured_return_mode : active_return_mode_;
    output.return_mode_switch_pending = return_mode_switch_pending_;
    output.mission_final_waypoint_ready_for_handoff = mission_final_waypoint_ready_for_handoff_;
    output.offboard_entry_inhibited = is_offboard_reentry_inhibited();
    output.preoffboard_mode_request_pending = preoffboard_mode_request_pending_;
    output.last_position_command_valid =
        last_command_valid_ && last_command_type_ == LastCommandType::POSITION;
    output.last_position_command = last_command_pose_;
    output.last_velocity_command_valid =
        last_command_valid_ && last_command_type_ == LastCommandType::VELOCITY;
    output.last_velocity_command = last_command_velocity_target_;
    output.stable_marker_frames = stable_marker_frames_;
    output.descent_recovery_attempts = descent_recovery_attempts_;
    output.yaw_gate_ready = yaw_control_active_;
    return output;
}

std::string AutonomyStateToString(AutonomyState state) {
    switch (state) {
        case AutonomyState::IDLE: return "Idle";
        case AutonomyState::RETURN_BY_MISSION: return "ReturnFlight";
        case AutonomyState::PREPARE_OFFBOARD: return "PrepareOffboard";
        case AutonomyState::SEARCH_MARKER: return "SearchMarker";
        case AutonomyState::VISUAL_DESCENT: return "VisualDescent";
        case AutonomyState::RECOVERY_DECISION: return "RecoveryDecision";
        case AutonomyState::RECOVERY_HOVER: return "RecoveryHover";
        case AutonomyState::RECOVERY_SAFE_HOVER: return "RecoverySafeHover";
        case AutonomyState::LAND_COMMIT: return "LandCommit";
        case AutonomyState::LANDED: return "Landed";
        case AutonomyState::ABORTED: return "Aborted";
    }
    return "Unknown";
}

std::string ControlModeToString(ControlMode mode) {
    switch (mode) {
        case ControlMode::POSITION:
            return "Position";
        case ControlMode::VELOCITY:
            return "Velocity";
    }
    return "Unknown";
}

bool IsGpsFixUsable(const sensor_msgs::NavSatFix& msg) {
    return std::isfinite(msg.latitude) &&
           std::isfinite(msg.longitude) &&
           msg.status.status >= sensor_msgs::NavSatStatus::STATUS_FIX;
}

double ComputeGpsDistanceMeters(double lat1, double lon1, double lat2, double lon2) {
    constexpr double kEarthRadiusMeters = 6371000.0;
    const double lat1_rad = DegToRad(lat1);
    const double lat2_rad = DegToRad(lat2);
    const double dlat = lat2_rad - lat1_rad;
    const double dlon = DegToRad(lon2 - lon1);

    const double a = std::sin(dlat / 2.0) * std::sin(dlat / 2.0) +
                     std::cos(lat1_rad) * std::cos(lat2_rad) *
                     std::sin(dlon / 2.0) * std::sin(dlon / 2.0);
    const double c = 2.0 * std::atan2(std::sqrt(a), std::sqrt(std::max(1e-12, 1.0 - a)));
    return kEarthRadiusMeters * c;
}

}  // namespace det_maker
