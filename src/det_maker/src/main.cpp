#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <mutex>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>
#include <xmlrpcpp/XmlRpcValue.h>

#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <mavros_msgs/ExtendedState.h>
#include <mavros_msgs/HomePosition.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/WaypointList.h>
#include <opencv2/opencv.hpp>
#include <ros/ros.h>
#include <sensor_msgs/NavSatFix.h>
#include <sensor_msgs/Range.h>

#include "BYTETracker.h"
#include "aruco.h"
#include "autonomy_state_machine.h"
#include "camera.h"
#include "landing_vision_pipeline.h"

namespace {

int g_dictionary_id = 16;

ros::Publisher g_position_pub;
ros::Publisher g_velocity_pub;

geometry_msgs::PoseStamped g_current_pose;
std::mutex g_pose_mutex;
bool g_pose_received = false;
ros::Time g_pose_received_time;

mavros_msgs::State g_current_state;
std::mutex g_state_mutex;
bool g_state_received = false;
ros::Time g_state_received_time;

mavros_msgs::ExtendedState g_ext_state;
std::mutex g_ext_state_mutex;
bool g_ext_state_received = false;
ros::Time g_ext_state_received_time;

sensor_msgs::NavSatFix g_current_gps;
std::mutex g_gps_mutex;
bool g_gps_received = false;
ros::Time g_gps_received_time;

mavros_msgs::HomePosition g_current_home_position;
std::mutex g_home_position_mutex;
bool g_home_position_received = false;
ros::Time g_home_position_received_time;

mavros_msgs::WaypointList g_current_waypoints;
std::mutex g_waypoints_mutex;
bool g_waypoints_received = false;
ros::Time g_waypoints_received_time;

sensor_msgs::Range g_current_lidar;
std::mutex g_lidar_mutex;
bool g_lidar_received = false;
ros::Time g_lidar_received_time;

geometry_msgs::TwistStamped g_current_velocity;
std::mutex g_velocity_mutex;
bool g_velocity_received = false;
ros::Time g_velocity_received_time;

std::atomic<bool> g_publishing_enabled{true};
std::atomic<bool> g_running{true};

std::mutex g_target_mutex;
det_maker::TargetInfo g_latest_target_info;

det_maker::AutonomyStateMachine g_autonomy_sm;
std::mutex g_autonomy_sm_mutex;
det_maker::AutonomyParameters g_autonomy_params;
std::atomic<det_maker::AutonomyState> g_autonomy_state{det_maker::AutonomyState::IDLE};
std::atomic<bool> g_return_home_requested{false};
std::atomic<bool> g_precision_landing_requested{false};
std::atomic<bool> g_target_fresh{false};
std::atomic<double> g_target_age_s{std::numeric_limits<double>::infinity()};
std::atomic<int> g_stable_marker_frames{0};
std::atomic<bool> g_yaw_gate_ready{false};
std::atomic<double> g_yaw_gate_hold_s{0.0};
std::mutex g_land_commit_gate_mutex;
std::string g_land_commit_gate_text = "Land gate: idle";

det_maker::LandingVisionPipeline g_vision_pipeline;

void InvalidateLatestTarget() {
    std::lock_guard<std::mutex> lock(g_target_mutex);
    g_latest_target_info = det_maker::TargetInfo();
}

void ResetAutonomyStateMachine() {
    std::lock_guard<std::mutex> lock(g_autonomy_sm_mutex);
    g_autonomy_sm.SetState(det_maker::AutonomyState::IDLE);
    g_autonomy_state = det_maker::AutonomyState::IDLE;
}

det_maker::VisionUiState BuildVisionUiState() {
    det_maker::VisionUiState ui_state;
    ui_state.publishing_enabled = g_publishing_enabled.load();
    ui_state.autonomy_state = g_autonomy_state.load();
    ui_state.control_mode_text = det_maker::ControlModeToString(g_autonomy_params.control_mode);
    ui_state.target_fresh = g_target_fresh.load();
    ui_state.target_age_s = g_target_age_s.load();
    ui_state.stable_marker_frames = g_stable_marker_frames.load();
    ui_state.stable_detection_frames_required = g_autonomy_params.stable_detection_frames;
    ui_state.yaw_gate_ready = g_yaw_gate_ready.load();
    ui_state.yaw_gate_hold_s = g_yaw_gate_hold_s.load();
    {
        std::lock_guard<std::mutex> lock(g_land_commit_gate_mutex);
        ui_state.land_commit_gate_text = g_land_commit_gate_text;
    }

    std::lock_guard<std::mutex> lock(g_pose_mutex);
    ui_state.pose_received = g_pose_received;
    ui_state.current_pose = g_current_pose;
    return ui_state;
}

void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(g_pose_mutex);
    g_current_pose = *msg;
    g_pose_received = true;
    g_pose_received_time = ros::Time::now();
}

void stateCallback(const mavros_msgs::State::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(g_state_mutex);
    g_current_state = *msg;
    g_state_received = true;
    g_state_received_time = ros::Time::now();
}

void extendedStateCallback(const mavros_msgs::ExtendedState::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(g_ext_state_mutex);
    g_ext_state = *msg;
    g_ext_state_received = true;
    g_ext_state_received_time = ros::Time::now();
}

void gpsCallback(const sensor_msgs::NavSatFix::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(g_gps_mutex);
    g_current_gps = *msg;
    g_gps_received = true;
    g_gps_received_time = ros::Time::now();
}

void homePositionCallback(const mavros_msgs::HomePosition::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(g_home_position_mutex);
    g_current_home_position = *msg;
    g_home_position_received = true;
    g_home_position_received_time = ros::Time::now();
}

void missionWaypointsCallback(const mavros_msgs::WaypointList::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(g_waypoints_mutex);
    g_current_waypoints = *msg;
    g_waypoints_received = true;
    g_waypoints_received_time = ros::Time::now();
}

void lidarCallback(const sensor_msgs::Range::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(g_lidar_mutex);
    g_current_lidar = *msg;
    g_lidar_received = true;
    g_lidar_received_time = ros::Time::now();
}

void velocityCallback(const geometry_msgs::TwistStamped::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(g_velocity_mutex);
    g_current_velocity = *msg;
    g_velocity_received = true;
    g_velocity_received_time = ros::Time::now();
}

bool XmlRpcToDouble(const XmlRpc::XmlRpcValue& value, double& output) {
    if (value.getType() == XmlRpc::XmlRpcValue::TypeDouble) {
        output = static_cast<double>(value);
        return true;
    }
    if (value.getType() == XmlRpc::XmlRpcValue::TypeInt) {
        output = static_cast<int>(value);
        return true;
    }
    return false;
}

bool XmlRpcToInt(const XmlRpc::XmlRpcValue& value, int& output) {
    if (value.getType() == XmlRpc::XmlRpcValue::TypeInt) {
        output = static_cast<int>(value);
        return true;
    }
    if (value.getType() == XmlRpc::XmlRpcValue::TypeDouble) {
        output = static_cast<int>(static_cast<double>(value));
        return true;
    }
    return false;
}

double ComputeMessageAgeSeconds(const ros::Time& now, const ros::Time& stamp) {
    if (stamp.isZero()) {
        return std::numeric_limits<double>::infinity();
    }
    return std::max(0.0, (now - stamp).toSec());
}

bool IsMessageFresh(const ros::Time& now, const ros::Time& stamp, double max_age_s) {
    return std::isfinite(max_age_s) &&
           max_age_s >= 0.0 &&
           !stamp.isZero() &&
           ComputeMessageAgeSeconds(now, stamp) <= max_age_s;
}

bool LoadMarkerLayout(ros::NodeHandle& nh, det_maker::AutonomyParameters& params) {
    params.marker_layout.clear();

    XmlRpc::XmlRpcValue layout_param;
    if (!nh.getParam("parameters/marker_layout", layout_param)) {
        return true;
    }

    if (layout_param.getType() != XmlRpc::XmlRpcValue::TypeArray) {
        ROS_ERROR("parameters/marker_layout must be a YAML array");
        return false;
    }

    for (int i = 0; i < layout_param.size(); ++i) {
        XmlRpc::XmlRpcValue& entry = layout_param[i];
        if (entry.getType() != XmlRpc::XmlRpcValue::TypeStruct) {
            ROS_ERROR("parameters/marker_layout[%d] must be a YAML map", i);
            return false;
        }

        det_maker::MarkerLayoutEntry marker_entry;
        marker_entry.size_m = params.marker_size_m;

        if (!entry.hasMember("id") || !XmlRpcToInt(entry["id"], marker_entry.id)) {
            ROS_ERROR("parameters/marker_layout[%d].id must be an integer", i);
            return false;
        }
        if (entry.hasMember("size_m") && !XmlRpcToDouble(entry["size_m"], marker_entry.size_m)) {
            ROS_ERROR("parameters/marker_layout[%d].size_m must be numeric", i);
            return false;
        }
        if (entry.hasMember("target_offset_x_m") &&
            !XmlRpcToDouble(entry["target_offset_x_m"], marker_entry.target_offset_x_m)) {
            ROS_ERROR("parameters/marker_layout[%d].target_offset_x_m must be numeric", i);
            return false;
        }
        if (entry.hasMember("target_offset_y_m") &&
            !XmlRpcToDouble(entry["target_offset_y_m"], marker_entry.target_offset_y_m)) {
            ROS_ERROR("parameters/marker_layout[%d].target_offset_y_m must be numeric", i);
            return false;
        }
        if (entry.hasMember("target_offset_z_m") &&
            !XmlRpcToDouble(entry["target_offset_z_m"], marker_entry.target_offset_z_m)) {
            ROS_ERROR("parameters/marker_layout[%d].target_offset_z_m must be numeric", i);
            return false;
        }
        if (entry.hasMember("target_yaw_offset_deg") &&
            !XmlRpcToDouble(entry["target_yaw_offset_deg"], marker_entry.target_yaw_offset_deg)) {
            ROS_ERROR("parameters/marker_layout[%d].target_yaw_offset_deg must be numeric", i);
            return false;
        }

        params.marker_layout.push_back(marker_entry);
    }

    return true;
}

bool loadParameters(ros::NodeHandle& nh,
                    std::string& camera_source,
                    int& width,
                    int& height,
                    int& fps,
                    int& dictionary_id) {
    std::string control_mode_text = "position";
    nh.param<std::string>("parameters/camera_source", camera_source, "6");
    nh.param<std::string>("parameters/control_mode", control_mode_text, "position");
    nh.param<int>("parameters/width", width, 640);
    nh.param<int>("parameters/height", height, 480);
    nh.param<int>("parameters/fps", fps, 30);
    nh.param<int>("parameters/dictionary_id", dictionary_id, 16);

    std::transform(control_mode_text.begin(),
                   control_mode_text.end(),
                   control_mode_text.begin(),
                   [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
    if (control_mode_text == "position") {
        g_autonomy_params.control_mode = det_maker::ControlMode::POSITION;
    } else if (control_mode_text == "velocity") {
        g_autonomy_params.control_mode = det_maker::ControlMode::VELOCITY;
    } else {
        ROS_ERROR("parameters/control_mode must be 'position' or 'velocity', got: %s", control_mode_text.c_str());
        return false;
    }

    nh.param<double>("parameters/marker_size_m", g_autonomy_params.marker_size_m, 0.18);
    nh.param<double>("parameters/max_reprojection_error_px", g_autonomy_params.max_reprojection_error_px, 8.0);
    nh.param<double>("parameters/min_pnp_depth_m", g_autonomy_params.min_pnp_depth_m, 0.05);
    nh.param<double>("parameters/position_filter_alpha", g_autonomy_params.position_filter_alpha, 0.35);
    nh.param<double>("parameters/yaw_filter_alpha", g_autonomy_params.yaw_filter_alpha, 0.25);
    nh.param<double>("parameters/filter_reset_timeout_s", g_autonomy_params.filter_reset_timeout_s, 0.5);
    nh.param<double>("parameters/max_pose_age_s", g_autonomy_params.max_pose_age_s, 0.2);
    nh.param<double>("parameters/max_velocity_age_s", g_autonomy_params.max_velocity_age_s, 0.2);
    nh.param<double>("parameters/max_lidar_age_s", g_autonomy_params.max_lidar_age_s, 0.2);
    nh.param<double>("parameters/max_state_age_s", g_autonomy_params.max_state_age_s, 0.5);
    nh.param<double>("parameters/max_ext_state_age_s", g_autonomy_params.max_ext_state_age_s, 0.5);
    nh.param<double>("parameters/max_gps_age_s", g_autonomy_params.max_gps_age_s, 1.0);
    nh.param<double>("parameters/max_home_position_age_s", g_autonomy_params.max_home_position_age_s, 2.0);
    nh.param<double>("parameters/max_mission_waypoints_age_s", g_autonomy_params.max_mission_waypoints_age_s, 1.0);
    nh.param<double>("parameters/mode_request_retry_interval_s",
                     g_autonomy_params.mode_request_retry_interval_s,
                     0.5);
    nh.param<double>("parameters/mission_handoff_hold_time_s",
                     g_autonomy_params.mission_handoff_hold_time_s,
                     1.0);
    nh.param<double>("parameters/camera_fx", g_autonomy_params.camera_fx, 600.0);
    nh.param<double>("parameters/camera_fy", g_autonomy_params.camera_fy, 600.0);
    nh.param<double>("parameters/camera_cx", g_autonomy_params.camera_cx, -1.0);
    nh.param<double>("parameters/camera_cy", g_autonomy_params.camera_cy, -1.0);
    nh.param<double>("parameters/camera_k1", g_autonomy_params.camera_k1, 0.0);
    nh.param<double>("parameters/camera_k2", g_autonomy_params.camera_k2, 0.0);
    nh.param<double>("parameters/camera_p1", g_autonomy_params.camera_p1, 0.0);
    nh.param<double>("parameters/camera_p2", g_autonomy_params.camera_p2, 0.0);
    nh.param<double>("parameters/camera_k3", g_autonomy_params.camera_k3, 0.0);
    nh.param<double>("parameters/camera_offset_x_m", g_autonomy_params.camera_offset_x_m, 0.0);
    nh.param<double>("parameters/camera_offset_y_m", g_autonomy_params.camera_offset_y_m, 0.0);
    nh.param<double>("parameters/camera_offset_z_m", g_autonomy_params.camera_offset_z_m, -0.08);
    nh.param<double>("parameters/camera_mount_roll_deg", g_autonomy_params.camera_mount_roll_deg, 0.0);
    nh.param<double>("parameters/camera_mount_pitch_deg", g_autonomy_params.camera_mount_pitch_deg, 0.0);
    nh.param<double>("parameters/camera_mount_yaw_deg", g_autonomy_params.camera_mount_yaw_deg, 0.0);
    nh.param<double>("parameters/dock_lat", g_autonomy_params.dock_lat, std::numeric_limits<double>::quiet_NaN());
    nh.param<double>("parameters/dock_lon", g_autonomy_params.dock_lon, std::numeric_limits<double>::quiet_NaN());
    nh.param<double>("parameters/dock_alt", g_autonomy_params.dock_alt, std::numeric_limits<double>::quiet_NaN());
    nh.param<double>("parameters/mission_handoff_radius_m", g_autonomy_params.mission_handoff_radius_m, 3.0);
    nh.param<double>("parameters/search_height_m", g_autonomy_params.search_height_m, 4.0);
    nh.param<double>("parameters/xy_align_descent_threshold_m", g_autonomy_params.xy_align_descent_threshold_m, 0.35);
    nh.param<double>("parameters/xy_align_land_threshold_m", g_autonomy_params.xy_align_land_threshold_m, 0.12);
    nh.param<double>("parameters/land_commit_height_m", g_autonomy_params.land_commit_height_m, 0.8);
    nh.param<double>("parameters/search_descent_rate_mps", g_autonomy_params.search_descent_rate_mps, 0.35);
    nh.param<double>("parameters/aligned_descent_rate_mps", g_autonomy_params.aligned_descent_rate_mps, 0.25);
    nh.param<double>("parameters/unaligned_descent_rate_mps", g_autonomy_params.unaligned_descent_rate_mps, 0.08);
    nh.param<double>("parameters/xy_position_gain", g_autonomy_params.xy_position_gain, 0.75);
    nh.param<double>("parameters/max_xy_step_m", g_autonomy_params.max_xy_step_m, 0.25);
    nh.param<double>("parameters/xy_velocity_gain", g_autonomy_params.xy_velocity_gain, 0.75);
    nh.param<double>("parameters/max_xy_velocity_mps", g_autonomy_params.max_xy_velocity_mps, 0.4);
    nh.param<bool>("parameters/yaw_control_enabled", g_autonomy_params.yaw_control_enabled, true);
    nh.param<double>("parameters/marker_yaw_offset_deg", g_autonomy_params.marker_yaw_offset_deg, 0.0);
    nh.param<double>("parameters/yaw_control_gain", g_autonomy_params.yaw_control_gain, 0.7);
    nh.param<double>("parameters/max_yaw_step_deg", g_autonomy_params.max_yaw_step_deg, 6.0);
    nh.param<double>("parameters/yaw_control_engage_xy_threshold_m",
                     g_autonomy_params.yaw_control_engage_xy_threshold_m,
                     0.20);
    nh.param<double>("parameters/yaw_control_stable_delta_deg",
                     g_autonomy_params.yaw_control_stable_delta_deg,
                     5.0);
    nh.param<double>("parameters/yaw_control_stable_hold_time_s",
                     g_autonomy_params.yaw_control_stable_hold_time_s,
                     0.3);
    nh.param<double>("parameters/yaw_align_land_threshold_deg", g_autonomy_params.yaw_align_land_threshold_deg, 15.0);
    nh.param<double>("parameters/land_commit_max_horizontal_speed_mps",
                     g_autonomy_params.land_commit_max_horizontal_speed_mps,
                     0.15);
    nh.param<double>("parameters/land_commit_max_vertical_speed_mps",
                     g_autonomy_params.land_commit_max_vertical_speed_mps,
                     0.10);
    nh.param<double>("parameters/land_commit_max_yaw_rate_deg_s",
                     g_autonomy_params.land_commit_max_yaw_rate_deg_s,
                     10.0);
    nh.param<double>("parameters/land_commit_hold_time_s",
                     g_autonomy_params.land_commit_hold_time_s,
                     0.5);
    nh.param<double>("parameters/max_target_age_s", g_autonomy_params.max_target_age_s, 0.25);
    nh.param<double>("parameters/marker_lost_timeout_s", g_autonomy_params.marker_lost_timeout_s, 0.8);
    nh.param<int>("parameters/stable_detection_frames", g_autonomy_params.stable_detection_frames, 5);
    nh.param<bool>("parameters/require_lidar_for_descent",
                   g_autonomy_params.require_lidar_for_descent,
                   true);
    nh.param<bool>("parameters/allow_auto_capture_dock_from_gps",
                   g_autonomy_params.allow_auto_capture_dock_from_gps,
                   false);
    nh.param<bool>("parameters/allow_home_position_as_dock",
                   g_autonomy_params.allow_home_position_as_dock,
                   false);
    nh.param<bool>("parameters/require_mission_waypoint_context_for_handoff",
                   g_autonomy_params.require_mission_waypoint_context_for_handoff,
                   true);
    nh.param<int>("parameters/mission_handoff_waypoint_margin",
                  g_autonomy_params.mission_handoff_waypoint_margin,
                  1);
    nh.param<std::string>("parameters/gps_topic", g_autonomy_params.gps_topic, "mavros/global_position/global");
    nh.param<std::string>("parameters/lidar_topic", g_autonomy_params.lidar_topic, "/mavros/distance_sensor/hrlv_ez4_pub");
    nh.param<std::string>("parameters/velocity_topic",
                          g_autonomy_params.velocity_topic,
                          "mavros/local_position/velocity_local");
    nh.param<std::string>("parameters/home_position_topic",
                          g_autonomy_params.home_position_topic,
                          "mavros/home_position/home");
    nh.param<std::string>("parameters/mission_waypoints_topic",
                          g_autonomy_params.mission_waypoints_topic,
                          "mavros/mission/waypoints");
    if (!LoadMarkerLayout(nh, g_autonomy_params)) {
        return false;
    }

    std::string legacy_camera_type;
    std::string legacy_camera_source;
    if (nh.getParam("parameters/camera_type", legacy_camera_type) &&
        nh.getParam("parameters/camera_source", legacy_camera_source)) {
        ROS_WARN("Legacy parameters detected: camera_type and camera_source. Please migrate to camera_source only.");
        if (legacy_camera_type == "realsense") {
            camera_source = "realsense";
        } else {
            camera_source = legacy_camera_source;
        }
        ROS_WARN("Converted legacy camera settings to camera_source=%s", camera_source.c_str());
    }

    auto [camera_type, device_id] = parseCameraSource(camera_source);
    const std::string type_str = (camera_type == CameraType::REALSENSE) ? "RealSense" : "USB";

    if (std::isfinite(g_autonomy_params.dock_lat) && std::isfinite(g_autonomy_params.dock_lon)) {
        g_autonomy_params.dock_valid = true;
    } else {
        g_autonomy_params.dock_valid = false;
    }

    ROS_INFO("Parameters loaded successfully");
    ROS_INFO("Camera config: source=%s type=%s resolution=%dx%d fps=%d",
             camera_source.c_str(), type_str.c_str(), width, height, fps);
    if (camera_type == CameraType::USB && device_id >= 0) {
        ROS_INFO("USB device ID: %d (/dev/video%d)", device_id, device_id);
    }
    ROS_INFO("ArUco dictionary ID: %d", dictionary_id);
    ROS_INFO("Marker size=%.3fm fx=%.1f fy=%.1f lidar_topic=%s",
             g_autonomy_params.marker_size_m,
             g_autonomy_params.camera_fx,
             g_autonomy_params.camera_fy,
             g_autonomy_params.lidar_topic.c_str());
    ROS_INFO("PnP validation: max reprojection=%.2fpx min depth=%.2fm filter alpha=%.2f yaw alpha=%.2f filter reset timeout=%.2fs",
             g_autonomy_params.max_reprojection_error_px,
             g_autonomy_params.min_pnp_depth_m,
             g_autonomy_params.position_filter_alpha,
             g_autonomy_params.yaw_filter_alpha,
             g_autonomy_params.filter_reset_timeout_s);
    ROS_INFO("Message freshness: pose<=%.2fs vel<=%.2fs lidar<=%.2fs state<=%.2fs ext<=%.2fs gps<=%.2fs home<=%.2fs wp<=%.2fs",
             g_autonomy_params.max_pose_age_s,
             g_autonomy_params.max_velocity_age_s,
             g_autonomy_params.max_lidar_age_s,
             g_autonomy_params.max_state_age_s,
             g_autonomy_params.max_ext_state_age_s,
             g_autonomy_params.max_gps_age_s,
             g_autonomy_params.max_home_position_age_s,
             g_autonomy_params.max_mission_waypoints_age_s);
    ROS_INFO("Dock handoff radius=%.2fm search height=%.2fm land commit height=%.2fm",
             g_autonomy_params.mission_handoff_radius_m,
             g_autonomy_params.search_height_m,
             g_autonomy_params.land_commit_height_m);
    ROS_INFO("Control mode: %s xy_position_gain=%.2f max_xy_step=%.2fm xy_velocity_gain=%.2f max_xy_velocity=%.2fm/s",
             det_maker::ControlModeToString(g_autonomy_params.control_mode).c_str(),
             g_autonomy_params.xy_position_gain,
             g_autonomy_params.max_xy_step_m,
             g_autonomy_params.xy_velocity_gain,
             g_autonomy_params.max_xy_velocity_mps);
    ROS_INFO("Yaw control: enabled=%s offset=%.1fdeg gain=%.2f max step=%.1fdeg engage_xy<=%.2fm stable_delta<=%.1fdeg hold>=%.2fs land threshold=%.1fdeg",
             g_autonomy_params.yaw_control_enabled ? "true" : "false",
             g_autonomy_params.marker_yaw_offset_deg,
             g_autonomy_params.yaw_control_gain,
             g_autonomy_params.max_yaw_step_deg,
             g_autonomy_params.yaw_control_engage_xy_threshold_m,
             g_autonomy_params.yaw_control_stable_delta_deg,
             g_autonomy_params.yaw_control_stable_hold_time_s,
             g_autonomy_params.yaw_align_land_threshold_deg);
    ROS_INFO("Land commit gate: vxy<=%.2fm/s vz<=%.2fm/s yaw_rate<=%.1fdeg/s hold>=%.2fs velocity_topic=%s",
             g_autonomy_params.land_commit_max_horizontal_speed_mps,
             g_autonomy_params.land_commit_max_vertical_speed_mps,
             g_autonomy_params.land_commit_max_yaw_rate_deg_s,
             g_autonomy_params.land_commit_hold_time_s,
             g_autonomy_params.velocity_topic.c_str());
    ROS_INFO("Target freshness: max age=%.3fs lost timeout=%.3fs",
             g_autonomy_params.max_target_age_s,
             g_autonomy_params.marker_lost_timeout_s);
    ROS_INFO("Safety gates: require_lidar=%s auto_capture_gps=%s auto_capture_home=%s require_mission_wp=%s wp_margin=%d mode_retry=%.2fs handoff_hold=%.2fs",
             g_autonomy_params.require_lidar_for_descent ? "true" : "false",
             g_autonomy_params.allow_auto_capture_dock_from_gps ? "true" : "false",
             g_autonomy_params.allow_home_position_as_dock ? "true" : "false",
             g_autonomy_params.require_mission_waypoint_context_for_handoff ? "true" : "false",
             g_autonomy_params.mission_handoff_waypoint_margin,
             g_autonomy_params.mode_request_retry_interval_s,
             g_autonomy_params.mission_handoff_hold_time_s);
    ROS_INFO("Marker layout entries: %zu", g_autonomy_params.marker_layout.size());
    for (const auto& entry : g_autonomy_params.marker_layout) {
        ROS_INFO("  Marker %d size=%.3fm target_offset=(%.3f, %.3f, %.3f)m yaw_offset=%.1fdeg",
                 entry.id,
                 entry.size_m,
                 entry.target_offset_x_m,
                 entry.target_offset_y_m,
                 entry.target_offset_z_m,
                 entry.target_yaw_offset_deg);
    }
    if (g_autonomy_params.dock_valid) {
        ROS_INFO("Configured dock GPS: lat=%.8f lon=%.8f alt=%.2f",
                 g_autonomy_params.dock_lat,
                 g_autonomy_params.dock_lon,
                 g_autonomy_params.dock_alt);
    }

    return true;
}

bool processKeyInput(int key, det_maker::LandingVisionPipeline& vision_pipeline) {
    if (key == 27) {
        return false;
    }

    if (key == 'm' || key == 'M') {
        vision_pipeline.ToggleMouseSelection();
        std::cout << (vision_pipeline.MouseSelectionEnabled() ? "Enable" : "Disable")
                  << " mouse selection mode" << std::endl;
    } else if (key == 'c' || key == 'C') {
        vision_pipeline.ClearSelection();
        std::cout << "Clear selected targets" << std::endl;
    } else if (key == 'p' || key == 'P') {
        const bool new_state = !g_publishing_enabled.load();
        g_publishing_enabled = new_state;
        std::cout << (new_state ? "Enable" : "Disable")
                  << " publish target ROS information" << std::endl;
        if (!new_state) {
            g_return_home_requested = false;
            g_precision_landing_requested = false;
            ResetAutonomyStateMachine();
        }
    } else if (key == 'r' || key == 'R') {
        g_publishing_enabled = true;
        g_return_home_requested = true;
        g_precision_landing_requested = false;
        ResetAutonomyStateMachine();
        std::cout << "Start one-key return: PX4 mission return + visual dock landing" << std::endl;
    } else if (key == 'l' || key == 'L') {
        g_publishing_enabled = true;
        g_precision_landing_requested = true;
        g_return_home_requested = false;
        ResetAutonomyStateMachine();
        std::cout << "Start direct visual precision landing from current position" << std::endl;
    }

    return true;
}

void publishThread(double publish_rate, ros::ServiceClient& mode_client) {
    if (!ros::Time::isValid()) {
        ros::Time::init();
    }

    ROS_INFO("Publishing thread start, frequency: %.1f Hz", publish_rate);
    ros::Rate rate(publish_rate);

    while (g_running.load() && ros::ok()) {
        const ros::Time now = ros::Time::now();
        det_maker::TargetInfo current_target;
        {
            std::lock_guard<std::mutex> lock(g_target_mutex);
            current_target = g_latest_target_info;
        }

        det_maker::StateMachineInput sm_input;
        sm_input.publish_rate = publish_rate;
        sm_input.publishing_enabled = g_publishing_enabled.load();
        sm_input.return_home_requested = g_return_home_requested.load();
        sm_input.precision_landing_requested = g_precision_landing_requested.load();

        {
            std::lock_guard<std::mutex> lock(g_pose_mutex);
            sm_input.pose_received = g_pose_received;
            sm_input.pose_age_s = ComputeMessageAgeSeconds(now, g_pose_received_time);
            sm_input.pose_fresh = g_pose_received &&
                                  IsMessageFresh(now, g_pose_received_time, g_autonomy_params.max_pose_age_s);
            sm_input.current_pose = g_current_pose;
        }
        {
            std::lock_guard<std::mutex> lock(g_state_mutex);
            sm_input.state_received = g_state_received;
            sm_input.state_age_s = ComputeMessageAgeSeconds(now, g_state_received_time);
            sm_input.state_fresh = g_state_received &&
                                   IsMessageFresh(now, g_state_received_time, g_autonomy_params.max_state_age_s);
            sm_input.current_state = g_current_state;
        }
        {
            std::lock_guard<std::mutex> lock(g_velocity_mutex);
            sm_input.velocity_received = g_velocity_received;
            sm_input.velocity_age_s = ComputeMessageAgeSeconds(now, g_velocity_received_time);
            sm_input.velocity_fresh = g_velocity_received &&
                                      IsMessageFresh(now, g_velocity_received_time, g_autonomy_params.max_velocity_age_s);
            sm_input.current_velocity = g_current_velocity;
        }
        {
            std::lock_guard<std::mutex> lock(g_gps_mutex);
            sm_input.gps_received = g_gps_received;
            sm_input.gps_age_s = ComputeMessageAgeSeconds(now, g_gps_received_time);
            sm_input.gps_fresh = g_gps_received &&
                                 IsMessageFresh(now, g_gps_received_time, g_autonomy_params.max_gps_age_s);
            sm_input.current_gps = g_current_gps;
        }
        {
            std::lock_guard<std::mutex> lock(g_home_position_mutex);
            sm_input.home_position_received = g_home_position_received;
            sm_input.home_position_age_s = ComputeMessageAgeSeconds(now, g_home_position_received_time);
            sm_input.home_position_fresh =
                g_home_position_received &&
                IsMessageFresh(now,
                               g_home_position_received_time,
                               g_autonomy_params.max_home_position_age_s);
            sm_input.current_home_position = g_current_home_position;
        }
        {
            std::lock_guard<std::mutex> lock(g_waypoints_mutex);
            sm_input.mission_waypoints_received = g_waypoints_received;
            sm_input.mission_waypoints_age_s = ComputeMessageAgeSeconds(now, g_waypoints_received_time);
            sm_input.mission_waypoints_fresh =
                g_waypoints_received &&
                IsMessageFresh(now,
                               g_waypoints_received_time,
                               g_autonomy_params.max_mission_waypoints_age_s);
            sm_input.current_waypoints = g_current_waypoints;
        }
        {
            std::lock_guard<std::mutex> lock(g_lidar_mutex);
            sm_input.lidar_received = g_lidar_received;
            sm_input.lidar_age_s = ComputeMessageAgeSeconds(now, g_lidar_received_time);
            sm_input.lidar_fresh = g_lidar_received &&
                                   IsMessageFresh(now, g_lidar_received_time, g_autonomy_params.max_lidar_age_s);
            sm_input.current_lidar = g_current_lidar;
        }
        {
            std::lock_guard<std::mutex> lock(g_ext_state_mutex);
            sm_input.ext_state_received = g_ext_state_received;
            sm_input.ext_state_age_s = ComputeMessageAgeSeconds(now, g_ext_state_received_time);
            sm_input.ext_state_fresh = g_ext_state_received &&
                                       IsMessageFresh(now, g_ext_state_received_time, g_autonomy_params.max_ext_state_age_s);
            sm_input.ext_state = g_ext_state;
        }

        sm_input.target.pose_valid = current_target.pose_valid;
        sm_input.target.yaw_valid = current_target.yaw_valid;
        sm_input.target.timestamp = current_target.timestamp;
        sm_input.target.relative_body = current_target.relative_body;
        sm_input.target.relative_local = current_target.relative_local;
        sm_input.target.reprojection_error = current_target.reprojection_error;
        sm_input.target.marker_yaw_local_rad = current_target.marker_yaw_local_rad;
        sm_input.target.yaw_error_rad = current_target.yaw_error_rad;
        if (!current_target.timestamp.isZero()) {
            sm_input.target.age_s = std::max(0.0, (now - current_target.timestamp).toSec());
            sm_input.target.fresh = std::isfinite(sm_input.target.age_s) &&
                                    sm_input.target.age_s <= g_autonomy_params.max_target_age_s;
        } else {
            sm_input.target.age_s = std::numeric_limits<double>::infinity();
            sm_input.target.fresh = false;
        }

        det_maker::StateMachineOutput sm_output;
        {
            std::lock_guard<std::mutex> lock(g_autonomy_sm_mutex);
            sm_output = g_autonomy_sm.Step(sm_input, mode_client, g_position_pub, g_velocity_pub);
        }

        g_return_home_requested = sm_output.return_home_requested;
        g_precision_landing_requested = sm_output.precision_landing_requested;
        g_autonomy_state = sm_output.state;
        g_target_fresh = sm_input.target.fresh;
        g_target_age_s = sm_input.target.age_s;
        g_stable_marker_frames = sm_output.stable_marker_frames;
        g_yaw_gate_ready = sm_output.yaw_gate_ready;
        g_yaw_gate_hold_s = sm_output.yaw_gate_hold_s;
        {
            std::lock_guard<std::mutex> lock(g_land_commit_gate_mutex);
            g_land_commit_gate_text = sm_output.land_commit_gate_text;
        }

        rate.sleep();
    }

    ROS_INFO("Exit the publishing thread");
}

int run(int argc, char** argv) {
    ros::init(argc, argv, "aruco_tracker_node");
    if (!ros::Time::isValid()) {
        ros::Time::init();
    }

    g_running = true;
    g_publishing_enabled = true;

    ros::NodeHandle nh;

    std::string camera_source;
    int width = 0;
    int height = 0;
    int fps = 0;
    if (!loadParameters(nh, camera_source, width, height, fps, g_dictionary_id)) {
        return -1;
    }

    {
        std::lock_guard<std::mutex> lock(g_autonomy_sm_mutex);
        g_autonomy_sm.SetParameters(g_autonomy_params);
        if (g_autonomy_params.dock_valid) {
            det_maker::DockTarget dock_target;
            dock_target.lat = g_autonomy_params.dock_lat;
            dock_target.lon = g_autonomy_params.dock_lon;
            dock_target.alt = g_autonomy_params.dock_alt;
            dock_target.valid = true;
            dock_target.auto_captured = false;
            g_autonomy_sm.SetDockTarget(dock_target);
        }
        g_autonomy_state = g_autonomy_sm.GetState();
    }

    g_vision_pipeline.SetParameters(g_autonomy_params);
    g_vision_pipeline.BuildCameraModel(width, height);

    ArucoDetector aruco_detector(g_dictionary_id);
    if (!aruco_detector.initialize()) {
        ROS_ERROR("ArUco detector initialization failed");
        return -1;
    }
    ROS_INFO("ArUco dictionary initialized successfully, dictionary ID: %d", g_dictionary_id);

    ros::ServiceClient set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");
    ros::Subscriber pose_sub = nh.subscribe("mavros/local_position/pose", 10, poseCallback);
    ros::Subscriber state_sub = nh.subscribe("mavros/state", 10, stateCallback);
    ros::Subscriber ext_state_sub = nh.subscribe("/mavros/extended_state", 10, extendedStateCallback);
    ros::Subscriber velocity_sub = nh.subscribe(g_autonomy_params.velocity_topic, 10, velocityCallback);
    ros::Subscriber gps_sub = nh.subscribe(g_autonomy_params.gps_topic, 10, gpsCallback);
    ros::Subscriber home_position_sub = nh.subscribe(g_autonomy_params.home_position_topic, 10, homePositionCallback);
    ros::Subscriber mission_waypoints_sub =
        nh.subscribe(g_autonomy_params.mission_waypoints_topic, 10, missionWaypointsCallback);
    ros::Subscriber lidar_sub = nh.subscribe(g_autonomy_params.lidar_topic, 10, lidarCallback);
    g_position_pub = nh.advertise<geometry_msgs::PoseStamped>("mavros/setpoint_position/local", 10);
    g_velocity_pub = nh.advertise<geometry_msgs::TwistStamped>("mavros/setpoint_velocity/cmd_vel", 10);
    ros::AsyncSpinner spinner(2);
    spinner.start();

    auto camera = createCamera(camera_source, width, height, fps);
    if (!camera->open()) {
        ROS_ERROR("Failed to open camera");
        return -1;
    }
    ROS_INFO("Camera info: %s", camera->getInfo().c_str());

    const double publish_rate = 30.0;
    const ros::Time wait_start = ros::Time::now();
    while (ros::ok()) {
        bool pose_ready = false;
        {
            std::lock_guard<std::mutex> lock(g_pose_mutex);
            pose_ready = g_pose_received;
        }
        if (pose_ready) {
            break;
        }
        usleep(100000);
        if ((ros::Time::now() - wait_start).toSec() > 10.0) {
            ROS_WARN("No pose data received within 10 seconds. Continuing, but orientation/local-frame features may be degraded.");
            break;
        }
    }

    std::thread pub_thread;
    try {
        BYTETracker tracker(fps, 90);
        pub_thread = std::thread(publishThread, publish_rate, std::ref(set_mode_client));

        cv::Mat image;
        int frame_count = 0;
        long long total_time_ms = 0;
        const float publish_fps = static_cast<float>(publish_rate);

        cv::namedWindow("ArUco Track", cv::WINDOW_NORMAL);
        cv::resizeWindow("ArUco Track", width, height);
        cv::setWindowProperty("ArUco Track", cv::WND_PROP_ASPECT_RATIO, cv::WINDOW_KEEPRATIO);
        cv::setMouseCallback("ArUco Track",
                             det_maker::LandingVisionPipeline::MouseCallbackBridge,
                             &g_vision_pipeline);

        ROS_INFO("Keyboard control:\n ESC - Exit\n R - One-key return (AUTO.MISSION -> visual landing)\n L - Direct visual precision landing\n P - Enable/disable command publishing\n M - Toggle mouse mode\n C - Clear target");

        if (!camera->read(image)) {
            ROS_WARN("Failed to read the first frame");
            InvalidateLatestTarget();
        } else {
            if (image.cols != width || image.rows != height) {
                width = image.cols;
                height = image.rows;
                ROS_INFO("Actual image size: %dx%d", width, height);
                g_vision_pipeline.BuildCameraModel(width, height);
            }
            cv::resizeWindow("ArUco Track", width, height);
            cv::imshow("ArUco Track", image);
            cv::waitKey(30);
        }

        while (ros::ok()) {
            const auto frame_start = std::chrono::high_resolution_clock::now();
            if (!camera->read(image)) {
                ROS_WARN("Failed to read image or image is empty");
                InvalidateLatestTarget();
                usleep(33333);
                continue;
            }

            if (image.cols != width || image.rows != height) {
                width = image.cols;
                height = image.rows;
                ROS_INFO("Image size changed: %dx%d", width, height);
                cv::resizeWindow("ArUco Track", width, height);
                g_vision_pipeline.BuildCameraModel(width, height);
            }

            ++frame_count;

            const std::vector<ArucoDetection> aruco_detections = aruco_detector.detectMarkers(image);
            std::vector<Object> objects;
            objects.reserve(aruco_detections.size());
            for (const auto& detection : aruco_detections) {
                objects.push_back(ArucoDetector::arucoToObject(detection));
            }

            const std::vector<STrack> tracks = tracker.update(objects);
            g_vision_pipeline.UpdateTracks(tracks);

            const auto frame_end = std::chrono::high_resolution_clock::now();
            const auto frame_ms = std::chrono::duration_cast<std::chrono::milliseconds>(frame_end - frame_start).count();
            total_time_ms += frame_ms;
            const float current_fps = 1000.0f / std::max<long long>(frame_ms, 1);

            geometry_msgs::PoseStamped current_pose_snapshot;
            {
                std::lock_guard<std::mutex> lock(g_pose_mutex);
                current_pose_snapshot = g_current_pose;
            }
            const det_maker::TargetInfo info = g_vision_pipeline.BuildTargetInfo(aruco_detections, current_pose_snapshot);

            {
                std::lock_guard<std::mutex> lock(g_target_mutex);
                g_latest_target_info = info;
            }

            cv::Mat display = image.clone();
            ArucoDetector::drawDetections(display, aruco_detections, info.valid ? info.marker_id : -1);
            display = g_vision_pipeline.DrawUI(display,
                                               info,
                                               frame_count,
                                               current_fps,
                                               publish_fps,
                                               BuildVisionUiState());

            if (!display.empty()) {
                cv::imshow("ArUco Track", display);
            }

            if (!processKeyInput(cv::waitKey(1), g_vision_pipeline)) {
                break;
            }
        }

        g_running = false;
        if (pub_thread.joinable()) {
            pub_thread.join();
        }

        if (frame_count > 0 && total_time_ms > 0) {
            std::cout << "Average FPS: " << 1000.0 * frame_count / total_time_ms << std::endl;
        }
    } catch (const std::exception& e) {
        g_running = false;
        if (pub_thread.joinable()) {
            pub_thread.join();
        }
        ROS_ERROR_STREAM("Runtime exception: " << e.what());
        cv::destroyAllWindows();
        return -1;
    } catch (...) {
        g_running = false;
        if (pub_thread.joinable()) {
            pub_thread.join();
        }
        ROS_ERROR("Unknown runtime exception");
        cv::destroyAllWindows();
        return -1;
    }

    cv::destroyAllWindows();
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        return run(argc, argv);
    } catch (const std::exception& e) {
        std::cerr << "Unhandled exception: " << e.what() << std::endl;
        return -1;
    } catch (...) {
        std::cerr << "Unhandled exception" << std::endl;
        return -1;
    }
}
