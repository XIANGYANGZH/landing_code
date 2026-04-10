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
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/WaypointList.h>
#include <ros/ros.h>
#include <sensor_msgs/NavSatFix.h>
#include <sensor_msgs/Range.h>

namespace det_maker {

enum class AutonomyState {
    IDLE = 0,
    RETURN_BY_MISSION,
    PREPARE_OFFBOARD,
    SEARCH_MARKER,
    VISUAL_DESCENT,
    LAND_COMMIT,
    LANDED,
    ABORTED
};

enum class ControlMode {
    POSITION = 0,
    VELOCITY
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
    double max_state_age_s = 0.5;
    double max_ext_state_age_s = 0.5;
    double max_gps_age_s = 1.0;
    double max_home_position_age_s = 2.0;
    double max_mission_waypoints_age_s = 1.0;
    double mode_request_retry_interval_s = 0.5;
    double mission_handoff_hold_time_s = 1.0;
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
    double dock_lat = 0.0;
    double dock_lon = 0.0;
    double dock_alt = 0.0;
    bool dock_valid = false;
    double mission_handoff_radius_m = 3.0;
    double search_height_m = 4.0;
    double xy_align_descent_threshold_m = 0.35;
    double xy_align_land_threshold_m = 0.12;
    double land_commit_height_m = 0.8;
    double search_descent_rate_mps = 0.35;
    double aligned_descent_rate_mps = 0.25;
    double unaligned_descent_rate_mps = 0.08;
    double xy_position_gain = 0.75;
    double max_xy_step_m = 0.25;
    double xy_velocity_gain = 0.75;
    double max_xy_velocity_mps = 0.4;
    bool yaw_control_enabled = true;
    double marker_yaw_offset_deg = 0.0;
    double yaw_control_gain = 0.7;
    double max_yaw_step_deg = 6.0;
    double yaw_control_engage_xy_threshold_m = 0.20;
    double yaw_control_stable_delta_deg = 5.0;
    double yaw_control_stable_hold_time_s = 0.3;
    double yaw_align_land_threshold_deg = 15.0;
    double land_commit_max_horizontal_speed_mps = 0.15;
    double land_commit_max_vertical_speed_mps = 0.10;
    double land_commit_max_yaw_rate_deg_s = 10.0;
    double land_commit_hold_time_s = 0.5;
    double max_target_age_s = 0.25;
    double marker_lost_timeout_s = 0.8;
    int stable_detection_frames = 5;
    bool require_lidar_for_descent = true;
    bool allow_auto_capture_dock_from_gps = false;
    bool allow_home_position_as_dock = false;
    bool require_mission_waypoint_context_for_handoff = true;
    int mission_handoff_waypoint_margin = 1;
    std::string gps_topic = "mavros/global_position/global";
    std::string lidar_topic = "/mavros/distance_sensor/hrlv_ez4_pub";
    std::string velocity_topic = "mavros/local_position/velocity_local";
    std::string home_position_topic = "mavros/home_position/home";
    std::string mission_waypoints_topic = "mavros/mission/waypoints";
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
    bool pose_valid = false;
    bool yaw_valid = false;
    bool fresh = false;
    geometry_msgs::Point relative_body;
    geometry_msgs::Point relative_local;
    double reprojection_error = 0.0;
    double marker_yaw_local_rad = 0.0;
    double yaw_error_rad = 0.0;
    ros::Time timestamp = ros::Time(0);
    double age_s = std::numeric_limits<double>::infinity();
};

struct StateMachineInput {
    double publish_rate = 30.0;
    bool publishing_enabled = false;
    bool return_home_requested = false;
    bool precision_landing_requested = false;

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
    int stable_marker_frames = 0;
    bool yaw_gate_ready = false;
    double yaw_gate_hold_s = 0.0;
    std::string land_commit_gate_text = "Land gate: idle";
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
    bool RequestFlightMode(ros::ServiceClient& mode_client, const std::string& mode_name);
    void UpdateDockTargetFromGps(const sensor_msgs::NavSatFix& gps);
    void UpdateDockTargetFromHomePosition(const mavros_msgs::HomePosition& home_position);
    bool HasFreshPose(const StateMachineInput& input) const;
    bool HasFreshVelocity(const StateMachineInput& input) const;
    bool HasFreshGps(const StateMachineInput& input) const;
    bool HasFreshHomePosition(const StateMachineInput& input) const;
    bool HasFreshMissionWaypoints(const StateMachineInput& input) const;
    bool HasFreshLidar(const StateMachineInput& input) const;
    bool HasFreshState(const StateMachineInput& input) const;
    bool HasFreshExtendedState(const StateMachineInput& input) const;
    bool HasFreshTargetPose(const StateMachineInput& input) const;
    bool HasFreshTargetYaw(const StateMachineInput& input) const;
    bool UseVelocityControl() const;
    bool IsFlightModeConfirmed(const StateMachineInput& input, const std::string& mode_name) const;
    bool IsMissionNearCompletion(const StateMachineInput& input) const;
    bool TryGetCurrentHeightMeters(const StateMachineInput& input, double& height_m) const;
    geometry_msgs::TwistStamped MakeVelocityCommand(const geometry_msgs::Vector3& linear,
                                                    double yaw_rate_rad_s) const;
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
    geometry_msgs::PoseStamped last_command_pose_;
    geometry_msgs::TwistStamped last_command_twist_;
    bool last_command_valid_ = false;
    ros::Time land_commit_conditions_since_;
    ros::Time yaw_stable_since_;
    ros::Time last_yaw_measurement_time_;
    double last_yaw_measurement_rad_ = 0.0;
    bool yaw_control_active_ = false;
    ros::Time last_mode_request_time_;
    std::string last_mode_request_name_;
    ros::Time mission_handoff_since_;
    ros::Time offboard_prepare_started_;
};

std::string AutonomyStateToString(AutonomyState state);
std::string ControlModeToString(ControlMode mode);
bool IsGpsFixUsable(const sensor_msgs::NavSatFix& msg);
double ComputeGpsDistanceMeters(double lat1, double lon1, double lat2, double lon2);

}  // namespace det_maker

#endif  // DET_MAKER_AUTONOMY_STATE_MACHINE_H
