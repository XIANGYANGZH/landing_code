#ifndef DET_MAKER_AUTONOMY_STATE_MACHINE_H
#define DET_MAKER_AUTONOMY_STATE_MACHINE_H

#include <limits>
#include <string>
#include <vector>

#include <geometry_msgs/Point.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <mavros_msgs/ExtendedState.h>
#include <mavros_msgs/HomePosition.h>
#include <mavros_msgs/PositionTarget.h>
#include <mavros_msgs/RCIn.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/WaypointList.h>
#include <ros/ros.h>
#include <sensor_msgs/NavSatFix.h>
#include <sensor_msgs/Range.h>

#include "search_pattern.h"
#include "small_marker_descent_state_machine.h"

namespace det_maker {

enum class AutonomyState {
    IDLE = 0,
    RETURN_BY_MISSION,
    PREPARE_OFFBOARD,
    SEARCH_MARKER,
    VISUAL_DESCENT,
    RECOVERY_DECISION,
    RECOVERY_HOVER,
    RECOVERY_SAFE_HOVER,
    LAND_COMMIT,
    LANDED,
    ABORTED
};

enum class ControlMode {
    POSITION = 0,
    VELOCITY
};

enum class RecoveryOperatorDecision {
    NONE = 0,
    HOVER_IN_PLACE = 1,
    CLIMB_AND_HOVER = 2
};

struct MarkerLayoutEntry {
    int id = -1;
    double size_m = 0.18;
    // Offset from this marker center to the common landing target center,
    // expressed in this marker's in-plane frame (x right on marker, y up on marker before camera/body transforms).
    double target_offset_x_m = 0.0;
    double target_offset_y_m = 0.0;
    double target_offset_z_m = 0.0;
    // Additional yaw correction from this marker's x-axis to the board/target x-axis.
    double target_yaw_offset_deg = 0.0;
};

struct AutonomyParameters {
    ControlMode control_mode = ControlMode::POSITION;
    double marker_size_m = 0.18;
    double max_reprojection_error_px = 8.0;
    double min_pnp_depth_m = 0.05;
    double position_filter_alpha = 0.35;
    double yaw_filter_alpha = 0.25;
    double filter_reset_timeout_s = 0.5;
    double max_pose_age_s = 0.2;
    double max_velocity_age_s = 0.2;
    double max_lidar_age_s = 0.2;
    double max_rc_age_s = 0.2;
    double max_state_age_s = 0.5;
    double max_ext_state_age_s = 0.5;
    double max_gps_age_s = 1.0;
    double max_home_position_age_s = 2.0;
    double max_mission_waypoints_age_s = 1.0;
    double mode_request_retry_interval_s = 0.5;
    double mission_handoff_hold_time_s = 1.0;
    double mission_final_waypoint_max_distance_to_dock_m = 5.0;
    std::string return_flight_mode = "AUTO.RTL";
    double camera_fx = 600.0;
    double camera_fy = 600.0;
    double camera_cx = -1.0;
    double camera_cy = -1.0;
    double camera_k1 = 0.0;
    double camera_k2 = 0.0;
    double camera_p1 = 0.0;
    double camera_p2 = 0.0;
    double camera_k3 = 0.0;
    double camera_offset_x_m = 0.0;
    double camera_offset_y_m = 0.0;
    double camera_offset_z_m = -0.08;
    double camera_mount_roll_deg = 0.0;
    double camera_mount_pitch_deg = 0.0;
    double camera_mount_yaw_deg = 0.0;
    double lidar_mount_roll_deg = 0.0;
    double lidar_mount_pitch_deg = 0.0;
    double lidar_mount_yaw_deg = 0.0;
    double dock_lat = 0.0;
    double dock_lon = 0.0;
    double dock_alt = 0.0;
    bool dock_valid = false;
    double mission_handoff_radius_m = 3.0;
    double search_height_m = 4.0;
    double xy_align_descent_threshold_m = 0.35;
    double xy_align_land_threshold_m = 0.12;
    double land_commit_height_m = 0.8;
    double search_height_p_gain = 0.8;
    double search_height_i_gain = 0.0;
    double search_height_d_gain = 0.0;
    double descent_height_p_gain = 0.8;
    double descent_height_i_gain = 0.0;
    double descent_height_d_gain = 0.0;
    double search_descent_rate_mps = 0.35;
    double aligned_descent_rate_mps = 0.25;
    double unaligned_descent_rate_mps = 0.08;
    // Low-altitude descent limiter:
    // when current height is below this threshold, cap descent speed globally.
    // Set <= 0 to disable.
    double low_altitude_descent_start_height_m = 0.35;
    double low_altitude_descent_rate_mps = 0.05;
    double xy_position_gain = 0.75;
    double max_xy_step_m = 0.25;
    double xy_velocity_p_gain = 0.75;
    double xy_velocity_i_gain = 0.0;
    double xy_velocity_d_gain = 0.0;
    double max_xy_velocity_mps = 0.4;
    SearchPatternConfig search_pattern;
    bool yaw_control_enabled = true;
    double marker_yaw_offset_deg = 0.0;
    double yaw_control_gain = 0.7;
    double max_yaw_step_deg = 6.0;
    double yaw_control_engage_xy_threshold_m = 0.20;
    double yaw_control_stable_delta_deg = 5.0;
    double yaw_control_stable_hold_time_s = 0.3;
    double yaw_align_land_threshold_deg = 15.0;
    // Soft acceptance window for LAND_COMMIT geometry gate.
    // Set <= 0 to fall back to strict xy_align_land_threshold_m / yaw_align_land_threshold_deg.
    double land_commit_accept_xy_m = 0.0;
    double land_commit_accept_yaw_deg = 0.0;
    // Convergence guard before LAND_COMMIT hold timer starts:
    // while inside acceptance window, require non-diverging trend for this duration.
    double land_commit_convergence_hold_time_s = 0.5;
    // Number of consecutive worsening samples allowed before convergence timer resets.
    int land_commit_convergence_max_worsen_frames = 3;
    // Worsening deltas used by convergence guard.
    double land_commit_convergence_worsen_xy_m = 0.01;
    double land_commit_convergence_worsen_yaw_deg = 2.0;
    double land_commit_max_horizontal_speed_mps = 0.15;
    double land_commit_max_vertical_speed_mps = 0.10;
    double land_commit_max_yaw_rate_deg_s = 10.0;
    double land_commit_hold_time_s = 0.5;
    // Height hysteresis used after LAND_COMMIT hold timer starts.
    // Entry still requires height <= land_commit_height_m.
    double land_commit_height_hold_tolerance_m = 0.01;
    // Keep LAND_COMMIT hold timer for a short grace interval when height
    // temporarily rebounds above hold tolerance.
    double land_commit_height_violation_grace_s = 0.25;
    // Pre-commit guard:
    // In low altitude, before descending to land_commit_height_m, require
    // geometry alignment to remain stable for this hold time.
    double precommit_geometry_hold_time_s = 0.35;
    // Enable precommit geometry hold only below this height.
    // Set <= land_commit_height_m to disable.
    double precommit_geometry_guard_start_height_m = 0.35;
    double max_target_age_s = 0.25;
    double marker_lost_timeout_s = 0.8;
    // Minimum consecutive valid marker frames required to leave SEARCH_MARKER.
    int search_stable_detection_frames = 5;
    // Additional gate before entering VISUAL_DESCENT:
    // target must stay within this XY error threshold for hold_time_s.
    double search_to_descent_xy_threshold_m = 0.10;
    double search_to_descent_hold_time_s = 0.35;
    // Minimum consecutive valid marker frames required by LAND_COMMIT gate.
    int land_commit_stable_detection_frames = 5;
    // Legacy fallback parameter. Kept for backward-compatible loading only.
    int stable_detection_frames = 5;
    bool descent_recovery_enabled = true;
    int descent_recovery_attempts_max = 2;
    double descent_recovery_safe_hover_height_m = 4.0;
    double descent_recovery_height_tolerance_m = 0.05;
    // After long-loss recovery re-enters VISUAL_DESCENT, freeze descent for a short
    // period and require alignment before releasing descent.
    double recovery_reacquire_freeze_time_s = 1.0;
    double recovery_reacquire_release_xy_threshold_m = 0.08;
    int recovery_reacquire_release_stable_frames = 3;
    bool require_lidar_for_descent = true;
    bool allow_auto_capture_dock_from_gps = false;
    bool allow_home_position_as_dock = false;
    bool require_mission_waypoint_context_for_handoff = true;
    int mission_handoff_waypoint_margin = 1;
    std::string gps_topic = "mavros/global_position/global";
    std::string lidar_topic = "/mavros/distance_sensor/hrlv_ez4_pub";
    std::string rc_topic = "mavros/rc/in";
    std::string velocity_topic = "mavros/local_position/velocity_local";
    std::string home_position_topic = "mavros/home_position/home";
    std::string mission_waypoints_topic = "mavros/mission/waypoints";
    bool rc_manual_takeover_enabled = true;
    int rc_override_threshold_pwm = 80;
    double rc_override_hold_time_s = 0.15;
    std::string manual_takeover_mode = "ALTCTL";
    // When true, manual takeover during landing flow will not latch
    // OFFBOARD re-entry inhibition. This allows triggering landing flow
    // again without requiring disarm first.
    bool allow_offboard_reentry_after_manual_takeover = false;
    // Marker selection priority:
    // when enabled and multiple allowed markers are stably visible,
    // prefer the physically smaller marker for final alignment.
    bool prefer_smaller_marker_when_stable = true;
    // Enable small-marker priority only when estimated target height is below this threshold.
    // Set <= 0 to disable the height gate.
    double prefer_smaller_marker_below_height_m = 0.6;
    int marker_priority_stable_frames = 3;
    int marker_priority_release_missing_frames = 3;
    double marker_priority_min_area_ratio = 0.04;
    double marker_priority_min_area_px = 25.0;
    // Extra safety for small-marker phase: when unaligned, limit descent speed.
    // Set < 0 to disable special limit.
    double small_marker_unaligned_descent_rate_mps = 0.0;
    SmallMarkerPhaseParameters small_marker_phase;
    std::vector<MarkerLayoutEntry> marker_layout;
};

struct DockTarget {
    double lat = 0.0;
    double lon = 0.0;
    double alt = 0.0;
    bool valid = false;
    bool auto_captured = false;
};

struct LandingTargetObservation {
    int marker_id = -1;
    double marker_size_m = 0.0;
    bool pose_valid = false;
    bool yaw_valid = false;
    bool local_yaw_valid = false;
    bool body_yaw_valid = false;
    bool fresh = false;
    geometry_msgs::Point raw_relative_body;
    geometry_msgs::Point relative_body;
    geometry_msgs::Point relative_local;
    double reprojection_error = 0.0;
    double marker_yaw_local_rad = 0.0;
    double marker_yaw_body_rad = 0.0;
    double yaw_error_rad = 0.0;
    double yaw_error_body_rad = 0.0;
    ros::Time timestamp = ros::Time(0);
    double age_s = std::numeric_limits<double>::infinity();
};

struct StateMachineInput {
    double publish_rate = 30.0;
    bool publishing_enabled = false;
    bool return_home_requested = false;
    bool precision_landing_requested = false;
    RecoveryOperatorDecision recovery_operator_decision = RecoveryOperatorDecision::NONE;

    bool pose_received = false;
    bool pose_fresh = false;
    geometry_msgs::PoseStamped current_pose;
    double pose_age_s = std::numeric_limits<double>::infinity();

    bool velocity_received = false;
    bool velocity_fresh = false;
    geometry_msgs::TwistStamped current_velocity;
    double velocity_age_s = std::numeric_limits<double>::infinity();

    bool gps_received = false;
    bool gps_fresh = false;
    sensor_msgs::NavSatFix current_gps;
    double gps_age_s = std::numeric_limits<double>::infinity();

    bool home_position_received = false;
    bool home_position_fresh = false;
    mavros_msgs::HomePosition current_home_position;
    double home_position_age_s = std::numeric_limits<double>::infinity();

    bool mission_waypoints_received = false;
    bool mission_waypoints_fresh = false;
    mavros_msgs::WaypointList current_waypoints;
    double mission_waypoints_age_s = std::numeric_limits<double>::infinity();

    bool lidar_received = false;
    bool lidar_fresh = false;
    sensor_msgs::Range current_lidar;
    double lidar_age_s = std::numeric_limits<double>::infinity();

    bool state_received = false;
    bool state_fresh = false;
    mavros_msgs::State current_state;
    double state_age_s = std::numeric_limits<double>::infinity();
    bool rc_received = false;
    bool rc_fresh = false;
    mavros_msgs::RCIn current_rc_in;
    double rc_age_s = std::numeric_limits<double>::infinity();
    bool ext_state_received = false;
    bool ext_state_fresh = false;
    mavros_msgs::ExtendedState ext_state;
    double ext_state_age_s = std::numeric_limits<double>::infinity();

    LandingTargetObservation target;
};

struct StateMachineOutput {
    bool published_command = false;
    bool return_home_requested = false;
    bool precision_landing_requested = false;
    AutonomyState state = AutonomyState::IDLE;
    DockTarget dock_target;
    std::string dock_source = "none";
    std::string active_return_mode;
    bool return_mode_switch_pending = false;
    bool mission_final_waypoint_ready_for_handoff = false;
    bool offboard_entry_inhibited = false;
    bool preoffboard_mode_request_pending = false;
    bool return_distance_valid = false;
    double return_distance_to_dock_m = std::numeric_limits<double>::infinity();
    double return_handoff_hold_s = 0.0;
    bool final_waypoint_distance_valid = false;
    double final_waypoint_distance_to_dock_m = std::numeric_limits<double>::infinity();
    bool current_height_valid = false;
    double current_height_m = std::numeric_limits<double>::infinity();
    std::string current_height_source = "none";
    bool lidar_corrected_valid = false;
    double lidar_corrected_m = std::numeric_limits<double>::infinity();
    bool last_position_command_valid = false;
    geometry_msgs::PoseStamped last_position_command;
    bool last_velocity_command_valid = false;
    mavros_msgs::PositionTarget last_velocity_command;
    int stable_marker_frames = 0;
    int descent_recovery_attempts = 0;
    bool yaw_gate_ready = false;
    double yaw_gate_hold_s = 0.0;
    std::string search_pattern_status_text = "idle";
    bool recovery_decision_pending = false;
    std::string recovery_prompt_text;
    std::string recovery_status_text = "idle";
    std::string land_commit_gate_text = "Land gate: idle";
    std::string small_marker_phase_text = "inactive";
};

class AutonomyStateMachine {
public:
    AutonomyStateMachine() = default;

    void SetParameters(const AutonomyParameters& params);
    const AutonomyParameters& Parameters() const;

    void SetDockTarget(const DockTarget& dock_target);
    DockTarget GetDockTarget() const;

    void SetState(AutonomyState state);
    AutonomyState GetState() const;

    StateMachineOutput Step(const StateMachineInput& input,
                            ros::ServiceClient& mode_client,
                            ros::Publisher& position_pub,
                            ros::Publisher& velocity_pub);

private:
    enum class LastCommandType {
        NONE = 0,
        POSITION,
        VELOCITY
    };

    struct PidState {
        double integral = 0.0;
        double previous_error = 0.0;
        ros::Time previous_time;
        bool initialized = false;
    };

    bool RequestFlightMode(ros::ServiceClient& mode_client, const std::string& mode_name);
    void UpdateDockTargetFromGps(const sensor_msgs::NavSatFix& gps);
    void UpdateDockTargetFromHomePosition(const mavros_msgs::HomePosition& home_position);
    bool HasFreshPose(const StateMachineInput& input) const;
    bool HasFreshVelocity(const StateMachineInput& input) const;
    bool HasFreshGps(const StateMachineInput& input) const;
    bool HasFreshHomePosition(const StateMachineInput& input) const;
    bool HasFreshMissionWaypoints(const StateMachineInput& input) const;
    bool HasFreshLidar(const StateMachineInput& input) const;
    bool HasFreshRcInput(const StateMachineInput& input) const;
    bool HasFreshState(const StateMachineInput& input) const;
    bool HasFreshExtendedState(const StateMachineInput& input) const;
    bool HasFreshTargetPose(const StateMachineInput& input) const;
    bool HasFreshTargetYawLocal(const StateMachineInput& input) const;
    bool HasFreshTargetYawBody(const StateMachineInput& input) const;
    bool UseVelocityControl() const;
    bool IsModeAllowedForOffboardEntry(const StateMachineInput& input) const;
    bool IsFlightModeConfirmed(const StateMachineInput& input, const std::string& mode_name) const;
    bool IsMissionNearCompletion(const StateMachineInput& input) const;
    bool HasReachedFinalMissionWaypoint(const StateMachineInput& input) const;
    bool TryGetMissionFinalWaypointDistanceToDockMeters(const StateMachineInput& input, double& distance_m) const;
    bool TryGetCurrentHeightMeters(const StateMachineInput& input,
                                   double& height_m,
                                   bool require_lidar) const;
    void ResetVelocityPidStates();
    double ComputeSymmetricPidCommand(double error,
                                      double kp,
                                      double ki,
                                      double kd,
                                      double max_abs_output,
                                      const ros::Time& now,
                                      PidState& pid_state);
    double ComputeDescendingPidCommand(double current_height_m,
                                      double target_height_m,
                                      double kp,
                                      double ki,
                                      double kd,
                                      double max_descent_speed_mps,
                                      const ros::Time& now,
                                      PidState& pid_state);
    void ResetRcOverrideTracking();
    bool DetectRcManualTakeover(const StateMachineInput& input, int& max_delta_pwm);
    mavros_msgs::PositionTarget MakeVelocityCommand(const geometry_msgs::Vector3& linear_body_flu,
                                                    double yaw_rate_body_rad_s) const;
    mavros_msgs::PositionTarget MakeLocalVelocityCommand(const geometry_msgs::Vector3& linear_local_enu,
                                                         double yaw_rate_rad_s) const;
    void RecordVelocityCommand(const mavros_msgs::PositionTarget& velocity_target);
    void RecordPositionCommand(const geometry_msgs::PoseStamped& position_target);
    void PublishHoldSetpoint(const StateMachineInput& input,
                             ros::Publisher& position_pub,
                             ros::Publisher& velocity_pub,
                             StateMachineOutput& output);

    AutonomyParameters params_;
    DockTarget dock_target_;
    AutonomyState state_ = AutonomyState::IDLE;
    AutonomyState last_state_ = AutonomyState::IDLE;
    ros::Time last_marker_seen_;
    int stable_marker_frames_ = 0;
    geometry_msgs::PoseStamped search_anchor_pose_;
    bool search_anchor_valid_ = false;
    double search_anchor_height_m_ = 0.0;
    bool search_anchor_height_valid_ = false;
    geometry_msgs::PoseStamped last_command_pose_;
    mavros_msgs::PositionTarget last_command_velocity_target_;
    bool last_command_valid_ = false;
    LastCommandType last_command_type_ = LastCommandType::NONE;
    ros::Time land_commit_conditions_since_;
    ros::Time land_commit_height_violation_since_;
    ros::Time land_commit_convergence_since_;
    double land_commit_prev_xy_error_ = std::numeric_limits<double>::infinity();
    double land_commit_prev_yaw_error_deg_ = std::numeric_limits<double>::infinity();
    int land_commit_convergence_worsen_frames_ = 0;
    ros::Time precommit_geometry_since_;
    ros::Time yaw_stable_since_;
    ros::Time last_yaw_measurement_time_;
    double last_yaw_measurement_rad_ = 0.0;
    bool yaw_control_active_ = false;
    ros::Time last_mode_request_time_;
    std::string last_mode_request_name_;
    ros::Time mission_handoff_since_;
    ros::Time offboard_prepare_started_;
    PidState xy_velocity_x_pid_state_;
    PidState xy_velocity_y_pid_state_;
    PidState search_height_pid_state_;
    PidState descent_height_pid_state_;
    SearchPatternState search_pattern_state_;
    int descent_recovery_attempts_ = 0;
    std::vector<uint16_t> rc_override_baseline_channels_;
    bool rc_override_baseline_valid_ = false;
    ros::Time rc_override_since_;
    bool manual_takeover_request_active_ = false;
    std::string active_return_mode_;
    bool return_mode_switch_pending_ = false;
    bool mission_final_waypoint_ready_for_handoff_ = false;
    bool offboard_entry_inhibited_ = false;
    bool preoffboard_mode_request_pending_ = false;
    bool landing_transition_pending_ = false;
    bool enforce_search_height_before_detection_ = false;
    bool resumable_return_mode_valid_ = false;
    std::string resumable_return_mode_;
    bool last_return_home_requested_input_ = false;
    std::string dock_target_source_ = "none";
    SmallMarkerDescentStateMachine small_marker_phase_sm_;
    ros::Time recovery_reacquire_gate_since_;
    bool recovery_reacquire_gate_active_ = false;
    ros::Time search_to_descent_gate_since_;
};

std::string AutonomyStateToString(AutonomyState state);
std::string ControlModeToString(ControlMode mode);
bool IsGpsFixUsable(const sensor_msgs::NavSatFix& msg);
double ComputeGpsDistanceMeters(double lat1, double lon1, double lat2, double lon2);

}  // namespace det_maker

#endif  // DET_MAKER_AUTONOMY_STATE_MACHINE_H
