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

}  // namespace

void AutonomyStateMachine::SetParameters(const AutonomyParameters& params) {
    params_ = params;
}

const AutonomyParameters& AutonomyStateMachine::Parameters() const {
    return params_;
}

void AutonomyStateMachine::SetDockTarget(const DockTarget& dock_target) {
    dock_target_ = dock_target;
}

DockTarget AutonomyStateMachine::GetDockTarget() const {
    return dock_target_;
}

void AutonomyStateMachine::SetState(AutonomyState state) {
    state_ = state;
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
    ROS_INFO("Dock GPS auto-captured: lat=%.8f lon=%.8f alt=%.2f",
             dock_target_.lat, dock_target_.lon, dock_target_.alt);
}

void AutonomyStateMachine::UpdateDockTargetFromHomePosition(const mavros_msgs::HomePosition& home_position) {
    if (dock_target_.valid) {
        return;
    }

    if (!std::isfinite(home_position.geo.latitude) || !std::isfinite(home_position.geo.longitude)) {
        return;
    }

    dock_target_.lat = home_position.geo.latitude;
    dock_target_.lon = home_position.geo.longitude;
    dock_target_.alt = home_position.geo.altitude;
    dock_target_.valid = true;
    dock_target_.auto_captured = true;
    ROS_INFO("Dock GPS adopted from home_position: lat=%.8f lon=%.8f alt=%.2f",
             dock_target_.lat, dock_target_.lon, dock_target_.alt);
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

bool AutonomyStateMachine::HasFreshTargetYaw(const StateMachineInput& input) const {
    return input.target.yaw_valid &&
           input.target.fresh &&
           std::isfinite(input.target.age_s) &&
           input.target.age_s <= params_.max_target_age_s;
}

bool AutonomyStateMachine::UseVelocityControl() const {
    return params_.control_mode == ControlMode::VELOCITY;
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

bool AutonomyStateMachine::TryGetCurrentHeightMeters(const StateMachineInput& input, double& height_m) const {
    if (HasFreshLidar(input) &&
        std::isfinite(input.current_lidar.range) &&
        input.current_lidar.range >= 0.15 &&
        input.current_lidar.range <= input.current_lidar.max_range) {
        height_m = input.current_lidar.range;
        return true;
    }

    if (params_.require_lidar_for_descent) {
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

geometry_msgs::TwistStamped AutonomyStateMachine::MakeVelocityCommand(const geometry_msgs::Vector3& linear,
                                                                      double yaw_rate_rad_s) const {
    geometry_msgs::TwistStamped velocity_cmd;
    velocity_cmd.header.stamp = ros::Time::now();
    velocity_cmd.header.frame_id = "map";
    velocity_cmd.twist.linear = linear;
    velocity_cmd.twist.angular.x = 0.0;
    velocity_cmd.twist.angular.y = 0.0;
    velocity_cmd.twist.angular.z = yaw_rate_rad_s;
    return velocity_cmd;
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
        last_command_twist_ = MakeVelocityCommand(zero_linear, 0.0);
        velocity_pub.publish(last_command_twist_);
        last_command_valid_ = true;
        output.published_command = true;
        return;
    }

    geometry_msgs::PoseStamped hold_pose = input.current_pose;
    hold_pose.header.stamp = ros::Time::now();
    hold_pose.header.frame_id = "map";
    position_pub.publish(hold_pose);
    last_command_pose_ = hold_pose;
    last_command_valid_ = true;
    output.published_command = true;
}

StateMachineOutput AutonomyStateMachine::Step(const StateMachineInput& input,
                                              ros::ServiceClient& mode_client,
                                              ros::Publisher& position_pub,
                                              ros::Publisher& velocity_pub) {
    StateMachineOutput output;
    output.return_home_requested = input.return_home_requested;
    output.precision_landing_requested = input.precision_landing_requested;
    output.state = state_;
    output.dock_target = dock_target_;
    output.stable_marker_frames = stable_marker_frames_;
    output.yaw_gate_ready = yaw_control_active_;
    output.yaw_gate_hold_s = 0.0;
    output.land_commit_gate_text = "Land gate: idle";

    if (!input.publishing_enabled) {
        return output;
    }

    if (state_ == AutonomyState::IDLE) {
        if (input.return_home_requested) {
            if (!dock_target_.valid && params_.allow_auto_capture_dock_from_gps && HasFreshGps(input)) {
                UpdateDockTargetFromGps(input.current_gps);
            }
            if (!dock_target_.valid && params_.allow_home_position_as_dock && HasFreshHomePosition(input)) {
                UpdateDockTargetFromHomePosition(input.current_home_position);
            }

            if (!dock_target_.valid) {
                ROS_WARN_THROTTLE(1.0, "Return-to-dock requires configured dock GPS; set dock_lat/lon/alt or enable home_position/dock auto capture");
                output.state = state_;
                output.dock_target = dock_target_;
                output.stable_marker_frames = stable_marker_frames_;
                output.yaw_gate_ready = yaw_control_active_;
                return output;
            }

            if (IsFlightModeConfirmed(input, "AUTO.MISSION")) {
                state_ = AutonomyState::RETURN_BY_MISSION;
            } else {
                RequestFlightMode(mode_client, "AUTO.MISSION");
            }
            output.state = state_;
            output.dock_target = dock_target_;
            output.stable_marker_frames = stable_marker_frames_;
            output.yaw_gate_ready = yaw_control_active_;
            return output;
        }

        if (input.precision_landing_requested) {
            state_ = AutonomyState::PREPARE_OFFBOARD;
        } else {
            return output;
        }
    }

    if (state_ != last_state_) {
        ROS_INFO("Autonomy state -> %s", AutonomyStateToString(state_).c_str());
        if (state_ == AutonomyState::SEARCH_MARKER) {
            search_anchor_valid_ = false;
            stable_marker_frames_ = 0;
            last_command_valid_ = false;
            land_commit_conditions_since_ = ros::Time(0);
            yaw_stable_since_ = ros::Time(0);
            last_yaw_measurement_time_ = ros::Time(0);
            yaw_control_active_ = false;
            mission_handoff_since_ = ros::Time(0);
            offboard_prepare_started_ = ros::Time(0);
        }
        if (state_ == AutonomyState::VISUAL_DESCENT) {
            stable_marker_frames_ = 0;
            land_commit_conditions_since_ = ros::Time(0);
            yaw_stable_since_ = ros::Time(0);
            last_yaw_measurement_time_ = ros::Time(0);
            yaw_control_active_ = false;
            mission_handoff_since_ = ros::Time(0);
        }
        if (state_ == AutonomyState::IDLE || state_ == AutonomyState::LANDED || state_ == AutonomyState::ABORTED) {
            search_anchor_valid_ = false;
            last_command_valid_ = false;
            land_commit_conditions_since_ = ros::Time(0);
            yaw_stable_since_ = ros::Time(0);
            last_yaw_measurement_time_ = ros::Time(0);
            yaw_control_active_ = false;
            mission_handoff_since_ = ros::Time(0);
            offboard_prepare_started_ = ros::Time(0);
        }
        last_state_ = state_;
    }

    switch (state_) {
        case AutonomyState::RETURN_BY_MISSION: {
            if (!HasFreshGps(input) || !IsGpsFixUsable(input.current_gps)) {
                ROS_WARN_THROTTLE(1.0, "Waiting for usable GPS fix before mission handoff");
                mission_handoff_since_ = ros::Time(0);
                break;
            }

            if (!dock_target_.valid) {
                ROS_WARN_THROTTLE(1.0, "Dock GPS is not configured; unable to hand off mission return");
                mission_handoff_since_ = ros::Time(0);
                break;
            }

            if (!IsFlightModeConfirmed(input, "AUTO.MISSION")) {
                ROS_WARN_THROTTLE(1.0, "Waiting for AUTO.MISSION mode confirmation before mission handoff");
                mission_handoff_since_ = ros::Time(0);
                RequestFlightMode(mode_client, "AUTO.MISSION");
                break;
            }

            if (params_.require_mission_waypoint_context_for_handoff && !IsMissionNearCompletion(input)) {
                mission_handoff_since_ = ros::Time(0);
                if (!HasFreshMissionWaypoints(input)) {
                    ROS_WARN_THROTTLE(1.0, "Waiting for fresh mission waypoint list/current_seq before mission handoff");
                } else {
                    ROS_INFO_THROTTLE(1.0,
                                      "Mission return active but current_seq=%u is not near final waypoint yet",
                                      input.current_waypoints.current_seq);
                }
                break;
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
            ROS_INFO_THROTTLE(1.0,
                              "Mission return active: distance to dock = %.2fm handoff_hold=%.2fs/%.2fs",
                              distance_to_dock,
                              handoff_hold_s,
                              params_.mission_handoff_hold_time_s);
            if (distance_to_dock <= params_.mission_handoff_radius_m) {
                if (handoff_hold_s >= params_.mission_handoff_hold_time_s) {
                    state_ = AutonomyState::PREPARE_OFFBOARD;
                }
            }
            break;
        }

        case AutonomyState::PREPARE_OFFBOARD: {
            if (!UseVelocityControl() && !HasFreshPose(input)) {
                ROS_WARN_THROTTLE(1.0, "Cannot prepare OFFBOARD: local pose is stale or unavailable");
                break;
            }

            PublishHoldSetpoint(input, position_pub, velocity_pub, output);

            if (offboard_prepare_started_.isZero()) {
                offboard_prepare_started_ = ros::Time::now();
            }

            if (IsFlightModeConfirmed(input, "OFFBOARD")) {
                offboard_prepare_started_ = ros::Time(0);
                state_ = AutonomyState::SEARCH_MARKER;
            } else if ((ros::Time::now() - offboard_prepare_started_).toSec() >= 1.0) {
                RequestFlightMode(mode_client, "OFFBOARD");
            }
            break;
        }

        case AutonomyState::SEARCH_MARKER: {
            if (!UseVelocityControl() && !HasFreshPose(input)) {
                ROS_WARN_THROTTLE(1.0, "SEARCH_MARKER waiting for fresh local pose");
                break;
            }
            if (!UseVelocityControl() && !search_anchor_valid_) {
                search_anchor_pose_ = input.current_pose;
                search_anchor_valid_ = true;
            }

            double current_height = 0.0;
            const bool height_available = TryGetCurrentHeightMeters(input, current_height);
            if (UseVelocityControl()) {
                geometry_msgs::Vector3 linear_cmd;
                linear_cmd.x = 0.0;
                linear_cmd.y = 0.0;
                linear_cmd.z = 0.0;
                if (!height_available) {
                    ROS_WARN_THROTTLE(1.0, "SEARCH_MARKER waiting for fresh height source");
                } else if (current_height > params_.search_height_m) {
                    linear_cmd.z = -params_.search_descent_rate_mps;
                }

                last_command_twist_ = MakeVelocityCommand(linear_cmd, 0.0);
                velocity_pub.publish(last_command_twist_);
                output.published_command = true;
                last_command_valid_ = true;
            } else {
                geometry_msgs::PoseStamped desired_pose = input.current_pose;
                desired_pose.header.stamp = ros::Time::now();
                desired_pose.header.frame_id = "map";
                desired_pose.pose.position.x = search_anchor_pose_.pose.position.x;
                desired_pose.pose.position.y = search_anchor_pose_.pose.position.y;
                if (!height_available) {
                    ROS_WARN_THROTTLE(1.0, "SEARCH_MARKER waiting for fresh height source");
                } else if (current_height > params_.search_height_m) {
                    desired_pose.pose.position.z -= params_.search_descent_rate_mps / input.publish_rate;
                }
                desired_pose.pose.position.z = std::max(0.1, desired_pose.pose.position.z);

                position_pub.publish(desired_pose);
                output.published_command = true;
                last_command_pose_ = desired_pose;
                last_command_valid_ = true;
            }

            if (HasFreshTargetPose(input)) {
                last_marker_seen_ = ros::Time::now();
                stable_marker_frames_++;
                if (stable_marker_frames_ >= params_.stable_detection_frames) {
                    state_ = AutonomyState::VISUAL_DESCENT;
                }
            } else {
                stable_marker_frames_ = 0;
            }
            break;
        }

        case AutonomyState::VISUAL_DESCENT: {
            if (HasFreshTargetPose(input) && (UseVelocityControl() || HasFreshPose(input))) {
                last_marker_seen_ = ros::Time::now();
                stable_marker_frames_ = std::min(stable_marker_frames_ + 1, params_.stable_detection_frames * 4);

                const double horizontal_error = std::sqrt(
                    input.target.relative_body.x * input.target.relative_body.x +
                    input.target.relative_body.y * input.target.relative_body.y);
                const ros::Time now = ros::Time::now();
                double current_height = 0.0;
                const bool height_available = TryGetCurrentHeightMeters(input, current_height);

                geometry_msgs::Point local_step = input.target.relative_local;
                local_step.x *= params_.xy_position_gain;
                local_step.y *= params_.xy_position_gain;
                local_step.z = 0.0;
                local_step = ClampHorizontalStep(local_step, params_.max_xy_step_m);

                bool yaw_gate_ready = false;
                double yaw_gate_hold_s = 0.0;
                if (params_.yaw_control_enabled &&
                    HasFreshTargetYaw(input) &&
                    HasFreshPose(input) &&
                    horizontal_error <= params_.yaw_control_engage_xy_threshold_m) {
                    const double stable_delta_rad = DegToRad(params_.yaw_control_stable_delta_deg);
                    const bool yaw_measurement_continuous =
                        !last_yaw_measurement_time_.isZero() &&
                        (now - last_yaw_measurement_time_).toSec() <=
                            std::max(0.2, 2.0 / std::max(input.publish_rate, 1.0));
                    const bool yaw_delta_stable =
                        !yaw_measurement_continuous ||
                        std::abs(WrapAngleRad(input.target.marker_yaw_local_rad - last_yaw_measurement_rad_)) <=
                            stable_delta_rad;

                    if (yaw_delta_stable) {
                        if (yaw_stable_since_.isZero()) {
                            yaw_stable_since_ = now;
                        }
                    } else {
                        yaw_stable_since_ = now;
                        yaw_control_active_ = false;
                    }

                    last_yaw_measurement_rad_ = input.target.marker_yaw_local_rad;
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
                if (UseVelocityControl()) {
                    geometry_msgs::Vector3 linear_cmd;
                    linear_cmd.x = std::clamp(local_step.x * params_.xy_velocity_gain,
                                              -params_.max_xy_velocity_mps,
                                              params_.max_xy_velocity_mps);
                    linear_cmd.y = std::clamp(local_step.y * params_.xy_velocity_gain,
                                              -params_.max_xy_velocity_mps,
                                              params_.max_xy_velocity_mps);
                    linear_cmd.z = 0.0;
                    if (height_available) {
                        linear_cmd.z = -descent_rate;
                    } else {
                        ROS_WARN_THROTTLE(1.0, "VISUAL_DESCENT waiting for fresh height source, freezing descent");
                    }

                    double yaw_rate_cmd = 0.0;
                    if (yaw_gate_ready) {
                        const double yaw_rate_limit = DegToRad(params_.max_yaw_step_deg);
                        yaw_rate_cmd = std::clamp(
                            input.target.yaw_error_rad * params_.yaw_control_gain,
                            -yaw_rate_limit,
                            yaw_rate_limit);
                    }

                    last_command_twist_ = MakeVelocityCommand(linear_cmd, yaw_rate_cmd);
                    velocity_pub.publish(last_command_twist_);
                    output.published_command = true;
                    last_command_valid_ = true;
                } else {
                    geometry_msgs::PoseStamped desired_pose = input.current_pose;
                    desired_pose.header.stamp = now;
                    desired_pose.header.frame_id = "map";
                    desired_pose.pose.position.x += local_step.x;
                    desired_pose.pose.position.y += local_step.y;

                    if (height_available) {
                        desired_pose.pose.position.z -= descent_rate / input.publish_rate;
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
                    last_command_pose_ = desired_pose;
                    last_command_valid_ = true;
                }

                ROS_INFO_THROTTLE(0.5,
                    "Visual descent: body err=(%.2f, %.2f, %.2f)m height=%.2fm reproj=%.2f age=%.3fs yaw_gate=%s",
                    input.target.relative_body.x,
                    input.target.relative_body.y,
                    input.target.relative_body.z,
                    current_height,
                    input.target.reprojection_error,
                    input.target.age_s,
                    yaw_gate_ready ? "ready" : "hold");

                const bool yaw_aligned =
                    (!params_.yaw_control_enabled ||
                     !yaw_gate_ready ||
                     !HasFreshTargetYaw(input) ||
                     std::abs(input.target.yaw_error_rad) <= DegToRad(params_.yaw_align_land_threshold_deg));
                bool velocity_stable = false;
                double horizontal_speed = std::numeric_limits<double>::infinity();
                double vertical_speed = std::numeric_limits<double>::infinity();
                double yaw_rate_abs = std::numeric_limits<double>::infinity();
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
                }
                // Relaxed LAND_COMMIT gate for indoor bring-up:
                // only require fresh height and stable visual detection.
                //
                // Keep the stricter XY / yaw / velocity checks below as comments,
                // so we can restore the full gate later if needed.
                const bool land_commit_window_ok =
                    height_available &&
                    current_height <= params_.land_commit_height_m &&
                    stable_marker_frames_ >= params_.stable_detection_frames;
                    // horizontal_error <= params_.xy_align_land_threshold_m &&
                    // yaw_aligned &&
                    // velocity_stable;
                const bool land_commit_geometry_ready =
                    height_available;
                    // current_height <= params_.land_commit_height_m &&
                    // stable_marker_frames_ >= params_.stable_detection_frames &&
                    // horizontal_error <= params_.xy_align_land_threshold_m &&
                    // yaw_aligned;
                if (land_commit_window_ok) {
                    if (land_commit_conditions_since_.isZero()) {
                        land_commit_conditions_since_ = ros::Time::now();
                    }
                    const double hold_time = (ros::Time::now() - land_commit_conditions_since_).toSec();
                    if (IsFlightModeConfirmed(input, "AUTO.LAND")) {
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
                        RequestFlightMode(mode_client, "AUTO.LAND");
                    }
                } else {
                    if (land_commit_geometry_ready) {
                        output.land_commit_gate_text = "Land gate: waiting stable target / height";
                    } else if (!height_available) {
                        output.land_commit_gate_text = "Land gate: blocked waiting lidar";
                    }
                    land_commit_conditions_since_ = ros::Time(0);
                }
            } else if (last_command_valid_ &&
                       (ros::Time::now() - last_marker_seen_).toSec() <= params_.marker_lost_timeout_s) {
                stable_marker_frames_ = 0;
                land_commit_conditions_since_ = ros::Time(0);
                yaw_stable_since_ = ros::Time(0);
                last_yaw_measurement_time_ = ros::Time(0);
                yaw_control_active_ = false;
                if (UseVelocityControl()) {
                    geometry_msgs::Vector3 zero_linear;
                    zero_linear.x = 0.0;
                    zero_linear.y = 0.0;
                    zero_linear.z = 0.0;
                    last_command_twist_ = MakeVelocityCommand(zero_linear, 0.0);
                    velocity_pub.publish(last_command_twist_);
                    output.published_command = true;
                } else {
                    geometry_msgs::PoseStamped hold_pose = last_command_pose_;
                    hold_pose.header.stamp = ros::Time::now();
                    if (HasFreshPose(input)) {
                        hold_pose.pose.position.z = std::max(0.1, input.current_pose.pose.position.z);
                    }
                    position_pub.publish(hold_pose);
                    output.published_command = true;
                }
            } else {
                stable_marker_frames_ = 0;
                land_commit_conditions_since_ = ros::Time(0);
                yaw_stable_since_ = ros::Time(0);
                last_yaw_measurement_time_ = ros::Time(0);
                yaw_control_active_ = false;
                ROS_WARN_THROTTLE(1.0, "Marker lost for too long, returning to search mode");
                search_anchor_valid_ = false;
                state_ = AutonomyState::SEARCH_MARKER;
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
    output.stable_marker_frames = stable_marker_frames_;
    output.yaw_gate_ready = yaw_control_active_;
    return output;
}

std::string AutonomyStateToString(AutonomyState state) {
    switch (state) {
        case AutonomyState::IDLE: return "Idle";
        case AutonomyState::RETURN_BY_MISSION: return "ReturnMission";
        case AutonomyState::PREPARE_OFFBOARD: return "PrepareOffboard";
        case AutonomyState::SEARCH_MARKER: return "SearchMarker";
        case AutonomyState::VISUAL_DESCENT: return "VisualDescent";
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
