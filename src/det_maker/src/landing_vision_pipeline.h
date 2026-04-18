#ifndef DET_MAKER_LANDING_VISION_PIPELINE_H
#define DET_MAKER_LANDING_VISION_PIPELINE_H

#include <limits>
#include <string>
#include <unordered_map>
#include <vector>

#include <geometry_msgs/Point.h>
#include <geometry_msgs/PoseStamped.h>
#include <opencv2/opencv.hpp>
#include <ros/ros.h>

#include "BYTETracker.h"
#include "aruco.h"
#include "autonomy_state_machine.h"

namespace det_maker {

struct TargetInfo {
    int track_id;
    cv::Rect_<float> bbox;
    bool valid;
    bool pose_valid;
    bool yaw_valid;
    bool local_yaw_valid;
    bool body_yaw_valid;
    int marker_id;
    double marker_size_m;
    float dx;
    float dy;
    float dz;
    double reprojection_error;
    double marker_area;
    double marker_yaw_local_rad;
    double marker_yaw_body_rad;
    double yaw_error_rad;
    double yaw_error_body_rad;
    geometry_msgs::Point raw_relative_body;
    geometry_msgs::Point relative_body;
    geometry_msgs::Point relative_local;
    ros::Time timestamp;

    TargetInfo()
        : track_id(-1),
          bbox(),
          valid(false),
          pose_valid(false),
          yaw_valid(false),
          local_yaw_valid(false),
          body_yaw_valid(false),
          marker_id(-1),
          marker_size_m(0.0),
          dx(0.0f),
          dy(0.0f),
          dz(0.0f),
          reprojection_error(std::numeric_limits<double>::infinity()),
          marker_area(0.0),
          marker_yaw_local_rad(0.0),
          marker_yaw_body_rad(0.0),
          yaw_error_rad(0.0),
          yaw_error_body_rad(0.0) {
        raw_relative_body.x = 0.0;
        raw_relative_body.y = 0.0;
        raw_relative_body.z = 0.0;
        relative_body.x = 0.0;
        relative_body.y = 0.0;
        relative_body.z = 0.0;
        relative_local.x = 0.0;
        relative_local.y = 0.0;
        relative_local.z = 0.0;
        timestamp = ros::Time(0);
    }

    TargetInfo(int id, const cv::Rect_<float>& box)
        : track_id(id),
          bbox(box),
          valid(true),
          pose_valid(false),
          yaw_valid(false),
          local_yaw_valid(false),
          body_yaw_valid(false),
          marker_id(id),
          marker_size_m(0.0),
          dx(0.0f),
          dy(0.0f),
          dz(0.0f),
          reprojection_error(std::numeric_limits<double>::infinity()),
          marker_area(0.0),
          marker_yaw_local_rad(0.0),
          marker_yaw_body_rad(0.0),
          yaw_error_rad(0.0),
          yaw_error_body_rad(0.0) {
        raw_relative_body.x = 0.0;
        raw_relative_body.y = 0.0;
        raw_relative_body.z = 0.0;
        relative_body.x = 0.0;
        relative_body.y = 0.0;
        relative_body.z = 0.0;
        relative_local.x = 0.0;
        relative_local.y = 0.0;
        relative_local.z = 0.0;
        timestamp = ros::Time(0);
    }

    void UpdateTimestamp() {
        timestamp = ros::Time::now();
    }
};

struct VisionUiState {
    bool publishing_enabled = false;
    AutonomyState autonomy_state = AutonomyState::IDLE;
    std::string control_mode_text = "Position";
    bool pose_received = false;
    geometry_msgs::PoseStamped current_pose;
    bool target_fresh = false;
    double target_age_s = std::numeric_limits<double>::infinity();
    int stable_marker_frames = 0;
    int stable_detection_frames_required = 0;
    int descent_recovery_attempts = 0;
    bool yaw_gate_ready = false;
    double yaw_gate_hold_s = 0.0;
    std::string land_commit_gate_text = "Land gate: idle";
    bool recovery_decision_pending = false;
    std::string recovery_prompt_text;
    std::string recovery_status_text = "idle";
};

class LandingVisionPipeline {
public:
    LandingVisionPipeline() = default;

    void SetParameters(const AutonomyParameters& params);
    void BuildCameraModel(int width, int height);

    void UpdateTracks(const std::vector<STrack>& tracks);
    void ToggleMouseSelection();
    void ClearSelection();
    bool MouseSelectionEnabled() const;
    int SelectedTrackId() const;

    TargetInfo BuildTargetInfo(const std::vector<ArucoDetection>& detections,
                               const geometry_msgs::PoseStamped& current_pose,
                               bool pose_available);

    cv::Mat DrawUI(const cv::Mat& image,
                   const TargetInfo& info,
                   int frame,
                   float fps,
                   float publish_fps,
                   const VisionUiState& ui_state) const;

    void HandleMouse(int event, int x, int y);
    static void MouseCallbackBridge(int event, int x, int y, int flags, void* userdata);

private:
    static double DegToRad(double deg);
    static double WrapAngleRad(double angle_rad);
    static double GetYawFromQuaternion(const geometry_msgs::Quaternion& orientation);
    static bool IsQuaternionUsable(const geometry_msgs::Quaternion& orientation);
    static bool IsPointInRect(int x, int y, float rx, float ry, float rw, float rh);
    static geometry_msgs::Point RotateBodyToLocal(
        const geometry_msgs::Point& point_body,
        const geometry_msgs::Quaternion& orientation_local_from_body);
    static cv::Matx33d CreateDownwardCameraRotation();
    static cv::Rect_<float> BuildBoundingBox(const ArucoDetection& detection);
    static double ComputeIoU(const cv::Rect2f& a, const cv::Rect2f& b);

    cv::Matx33d BuildBodyFromCameraRotation() const;
    const MarkerLayoutEntry* FindMarkerLayout(int marker_id) const;
    bool IsMarkerAllowed(int marker_id) const;
    double GetMarkerSizeMeters(int marker_id) const;
    double GetMarkerTargetOffsetNormMeters(int marker_id) const;
    void UpdateMarkerStreaks(const std::vector<ArucoDetection>& detections);
    int FindControlledDetectionIndex(const std::vector<ArucoDetection>& detections);
    void ResetFilterState();
    geometry_msgs::Point FilterPoint(const geometry_msgs::Point& raw_point);
    double FilterAngle(double raw_angle_rad, double& filtered_angle_rad);
    bool EstimateMarkerRelativePose(const ArucoDetection& detection,
                                    const geometry_msgs::PoseStamped& current_pose,
                                    bool pose_available,
                                    TargetInfo& info);

    AutonomyParameters params_;
    cv::Mat camera_matrix_;
    cv::Mat dist_coeffs_;
    cv::Matx33d body_from_camera_ = cv::Matx33d::eye();
    bool use_mouse_selection_ = false;
    int selected_track_id_ = -1;
    std::vector<STrack> current_tracks_;
    std::unordered_map<int, int> marker_streak_frames_;
    bool last_vehicle_height_valid_ = false;
    double last_vehicle_height_m_ = std::numeric_limits<double>::infinity();
    ros::Time last_vehicle_height_update_time_ = ros::Time(0);
    int locked_priority_marker_id_ = -1;
    int locked_priority_marker_missing_frames_ = 0;
    bool filter_initialized_ = false;
    int filtered_marker_id_ = -1;
    geometry_msgs::Point filtered_relative_body_;
    double filtered_marker_yaw_local_rad_ = 0.0;
    double filtered_marker_yaw_body_rad_ = 0.0;
    bool pnp_guess_valid_ = false;
    int pnp_guess_marker_id_ = -1;
    cv::Vec3d pnp_guess_rvec_ = cv::Vec3d(0.0, 0.0, 0.0);
    cv::Vec3d pnp_guess_tvec_ = cv::Vec3d(0.0, 0.0, 0.0);
    ros::Time last_filter_update_time_ = ros::Time(0);
};

}  // namespace det_maker

#endif  // DET_MAKER_LANDING_VISION_PIPELINE_H
