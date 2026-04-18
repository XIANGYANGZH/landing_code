#include "landing_vision_pipeline.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <string>
#include <unordered_set>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

namespace det_maker {

void LandingVisionPipeline::SetParameters(const AutonomyParameters& params) {
    params_ = params;
    ResetFilterState();
}

void LandingVisionPipeline::BuildCameraModel(int width, int height) {
    const double cx = params_.camera_cx >= 0.0 ? params_.camera_cx : width / 2.0;
    const double cy = params_.camera_cy >= 0.0 ? params_.camera_cy : height / 2.0;

    camera_matrix_ = (cv::Mat_<double>(3, 3) <<
        params_.camera_fx, 0.0, cx,
        0.0, params_.camera_fy, cy,
        0.0, 0.0, 1.0);
    dist_coeffs_ = (cv::Mat_<double>(1, 5) <<
        params_.camera_k1,
        params_.camera_k2,
        params_.camera_p1,
        params_.camera_p2,
        params_.camera_k3);
    body_from_camera_ = BuildBodyFromCameraRotation();
    ResetFilterState();
}

void LandingVisionPipeline::UpdateTracks(const std::vector<STrack>& tracks) {
    current_tracks_ = tracks;
}

void LandingVisionPipeline::ToggleMouseSelection() {
    use_mouse_selection_ = !use_mouse_selection_;
    ResetFilterState();
}

void LandingVisionPipeline::ClearSelection() {
    selected_track_id_ = -1;
    ResetFilterState();
}

bool LandingVisionPipeline::MouseSelectionEnabled() const {
    return use_mouse_selection_;
}

int LandingVisionPipeline::SelectedTrackId() const {
    return selected_track_id_;
}

TargetInfo LandingVisionPipeline::BuildTargetInfo(
    const std::vector<ArucoDetection>& detections,
    const geometry_msgs::PoseStamped& current_pose,
    bool pose_available) {
    TargetInfo info;
    if (pose_available) {
        last_vehicle_height_m_ = std::max(0.0, static_cast<double>(current_pose.pose.position.z));
        last_vehicle_height_valid_ = std::isfinite(last_vehicle_height_m_);
        last_vehicle_height_update_time_ = ros::Time::now();
    }
    UpdateMarkerStreaks(detections);
    if (detections.empty()) {
        return info;
    }

    const int detection_index = FindControlledDetectionIndex(detections);
    if (detection_index < 0) {
        return info;
    }

    const auto& detection = detections[detection_index];
    info = TargetInfo(detection.id, BuildBoundingBox(detection));
    if (use_mouse_selection_ && selected_track_id_ >= 0) {
        info.track_id = selected_track_id_;
    }
    info.marker_area = detection.area;
    EstimateMarkerRelativePose(detection, current_pose, pose_available, info);
    info.UpdateTimestamp();
    return info;
}

cv::Mat LandingVisionPipeline::DrawUI(const cv::Mat& image,
                                      const TargetInfo& info,
                                      int frame,
                                      float fps,
                                      float publish_fps,
                                      const VisionUiState& ui_state) const {
    cv::Mat display = image.clone();

    for (const auto& track : current_tracks_) {
        if (track.tlwh[2] * track.tlwh[3] <= 20.0f) {
            continue;
        }

        const cv::Scalar color = (track.track_id == selected_track_id_)
            ? cv::Scalar(0, 255, 255)
            : cv::Scalar(255, 0, 0);
        cv::rectangle(display,
                      cv::Rect(static_cast<int>(track.tlwh[0]),
                               static_cast<int>(track.tlwh[1]),
                               static_cast<int>(track.tlwh[2]),
                               static_cast<int>(track.tlwh[3])),
                      color,
                      2);
        cv::putText(display,
                    std::to_string(track.track_id),
                    cv::Point(track.tlwh[0], track.tlwh[1] - 5),
                    cv::FONT_HERSHEY_SIMPLEX,
                    0.5,
                    cv::Scalar(0, 0, 255),
                    1);
    }

    if (info.valid) {
        cv::rectangle(display,
                      cv::Rect(static_cast<int>(info.bbox.x),
                               static_cast<int>(info.bbox.y),
                               static_cast<int>(info.bbox.width),
                               static_cast<int>(info.bbox.height)),
                      cv::Scalar(0, 255, 255),
                      3);
        cv::putText(display,
                    cv::format("Target ID: %d Marker: %d", info.track_id, info.marker_id),
                    cv::Point(10, 40),
                    cv::FONT_HERSHEY_SIMPLEX,
                    0.5,
                    cv::Scalar(255, 255, 0),
                    1);
    } else {
        cv::putText(display,
                    "No Target",
                    cv::Point(10, 40),
                    cv::FONT_HERSHEY_SIMPLEX,
                    0.5,
                    cv::Scalar(0, 0, 255),
                    1);
    }

    cv::putText(display,
                cv::format("Frame: %d FPS: %.1f Pub: %.1f", frame, fps, publish_fps),
                cv::Point(10, 20),
                cv::FONT_HERSHEY_SIMPLEX,
                0.5,
                cv::Scalar(0, 255, 0),
                1);

    const std::string autonomy_text = "Autonomy: " + AutonomyStateToString(ui_state.autonomy_state);
    cv::putText(display,
                autonomy_text,
                cv::Point(10, 80),
                cv::FONT_HERSHEY_SIMPLEX,
                0.5,
                cv::Scalar(255, 255, 0),
                1);

    const std::string publishing_text = ui_state.publishing_enabled
        ? "Publishing: Enabled"
        : "Publishing: Disabled";
    cv::putText(display,
                publishing_text,
                cv::Point(10, 100),
                cv::FONT_HERSHEY_SIMPLEX,
                0.5,
                ui_state.publishing_enabled ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255),
                1);

    cv::putText(display,
                "Control: " + ui_state.control_mode_text,
                cv::Point(10, 115),
                cv::FONT_HERSHEY_SIMPLEX,
                0.5,
                cv::Scalar(200, 255, 200),
                1);

    const std::string selection_text = use_mouse_selection_
        ? (selected_track_id_ >= 0
            ? cv::format("Selection: Mouse Track %d", selected_track_id_)
            : "Selection: Mouse Track (pending click)")
        : "Selection: Largest Marker";
    cv::putText(display,
                selection_text,
                cv::Point(10, 135),
                cv::FONT_HERSHEY_SIMPLEX,
                0.5,
                cv::Scalar(255, 255, 255),
                1);

    if (ui_state.pose_received) {
        cv::putText(display,
                    cv::format("UAV Pos: (%.3f, %.3f, %.3f)",
                               ui_state.current_pose.pose.position.x,
                               ui_state.current_pose.pose.position.y,
                               ui_state.current_pose.pose.position.z),
                    cv::Point(10, 60),
                    cv::FONT_HERSHEY_SIMPLEX,
                    0.5,
                    cv::Scalar(0, 255, 0),
                    1);
    }

    if (info.pose_valid) {
        cv::putText(display,
                    cv::format("Body err: (%.2f, %.2f, %.2f)m reproj=%.2fpx",
                               info.relative_body.x,
                               info.relative_body.y,
                               info.relative_body.z,
                               info.reprojection_error),
                    cv::Point(10, 155),
                    cv::FONT_HERSHEY_SIMPLEX,
                    0.5,
                    cv::Scalar(0, 255, 255),
                    1);
    }

    if (info.yaw_valid) {
        cv::putText(display,
                    cv::format("Yaw err: %.1f deg  Marker yaw: %.1f deg",
                               info.yaw_error_rad * 180.0 / CV_PI,
                               info.marker_yaw_local_rad * 180.0 / CV_PI),
                    cv::Point(10, 175),
                    cv::FONT_HERSHEY_SIMPLEX,
                    0.5,
                    cv::Scalar(255, 255, 0),
                    1);
    }

    if (!params_.marker_layout.empty()) {
        std::string board_text = "Board center: waiting marker";
        if (info.valid) {
            const MarkerLayoutEntry* layout = FindMarkerLayout(info.marker_id);
            if (layout != nullptr) {
                board_text = cv::format("Board center via marker %d (%.0fmm)",
                                        info.marker_id,
                                        layout->size_m * 1000.0);
            } else {
                board_text = cv::format("Board center via marker %d", info.marker_id);
            }
        }
        cv::putText(display,
                    board_text,
                    cv::Point(10, 195),
                    cv::FONT_HERSHEY_SIMPLEX,
                    0.5,
                    cv::Scalar(0, 200, 255),
                    1);
    }

    const std::string freshness_text = std::isfinite(ui_state.target_age_s)
        ? cv::format("Target freshness: %s age=%.3fs",
                     ui_state.target_fresh ? "fresh" : "stale",
                     ui_state.target_age_s)
        : "Target freshness: stale age=n/a";
    cv::putText(display,
                freshness_text,
                cv::Point(10, params_.marker_layout.empty() ? 195 : 215),
                cv::FONT_HERSHEY_SIMPLEX,
                0.5,
                ui_state.target_fresh ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 165, 255),
                1);

    const int stable_required = std::max(ui_state.stable_detection_frames_required, 0);
    const std::string stable_text = cv::format("Stable frames: %d / %d",
                                               ui_state.stable_marker_frames,
                                               stable_required);
    cv::putText(display,
                stable_text,
                cv::Point(10, params_.marker_layout.empty() ? 215 : 235),
                cv::FONT_HERSHEY_SIMPLEX,
                0.5,
                ui_state.target_fresh ? cv::Scalar(255, 255, 255) : cv::Scalar(180, 180, 180),
                1);

    if (params_.yaw_control_enabled) {
        const std::string yaw_gate_text = cv::format("Yaw gate: %s hold=%.2fs",
                                                     ui_state.yaw_gate_ready ? "ready" : "hold",
                                                     ui_state.yaw_gate_hold_s);
        cv::putText(display,
                    yaw_gate_text,
                    cv::Point(10, params_.marker_layout.empty() ? 235 : 255),
                    cv::FONT_HERSHEY_SIMPLEX,
                    0.5,
                    ui_state.yaw_gate_ready ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 200, 255),
                    1);
    }

    cv::putText(display,
                ui_state.land_commit_gate_text,
                cv::Point(10, params_.marker_layout.empty() ? 255 : 275),
                cv::FONT_HERSHEY_SIMPLEX,
                0.5,
                ui_state.land_commit_gate_text.find("ready") != std::string::npos
                    ? cv::Scalar(0, 255, 0)
                    : (ui_state.land_commit_gate_text.find("blocked") != std::string::npos
                        ? cv::Scalar(0, 165, 255)
                        : cv::Scalar(220, 220, 220)),
                1);

    const int recovery_text_y = params_.marker_layout.empty() ? 275 : 295;
    const std::string recovery_text = cv::format("Recovery: %s  attempts=%d",
                                                 ui_state.recovery_status_text.c_str(),
                                                 ui_state.descent_recovery_attempts);
    cv::putText(display,
                recovery_text,
                cv::Point(10, recovery_text_y),
                cv::FONT_HERSHEY_SIMPLEX,
                0.5,
                ui_state.recovery_decision_pending ? cv::Scalar(0, 165, 255) : cv::Scalar(180, 220, 255),
                1);

    if (ui_state.recovery_decision_pending) {
        const int box_width = std::min(display.cols - 40, 520);
        const int box_height = 78;
        const int box_x = std::max(20, display.cols - box_width - 20);
        const int box_y = 20;

        cv::rectangle(display,
                      cv::Rect(box_x, box_y, box_width, box_height),
                      cv::Scalar(0, 165, 255),
                      2);

        cv::putText(display,
                    "Recovery Decision Required",
                    cv::Point(box_x + 12, box_y + 24),
                    cv::FONT_HERSHEY_SIMPLEX,
                    0.6,
                    cv::Scalar(0, 200, 255),
                    2);

        const std::string prompt_line = ui_state.recovery_prompt_text.empty()
            ? "Press 1 to hover, 2 to climb and hover."
            : ui_state.recovery_prompt_text;
        cv::putText(display,
                    prompt_line,
                    cv::Point(box_x + 12, box_y + 48),
                    cv::FONT_HERSHEY_SIMPLEX,
                    0.45,
                    cv::Scalar(255, 255, 255),
                    1);
        cv::putText(display,
                    "[1] Hover   [2] Climb + Hover",
                    cv::Point(box_x + 12, box_y + 68),
                    cv::FONT_HERSHEY_SIMPLEX,
                    0.5,
                    cv::Scalar(0, 255, 255),
                    1);
    }

    return display;
}

void LandingVisionPipeline::HandleMouse(int event, int x, int y) {
    if (!use_mouse_selection_ || event != cv::EVENT_LBUTTONDOWN) {
        return;
    }

    for (const auto& track : current_tracks_) {
        if (track.tlwh[2] * track.tlwh[3] <= 20.0f) {
            continue;
        }

        if (IsPointInRect(x, y, track.tlwh[0], track.tlwh[1], track.tlwh[2], track.tlwh[3])) {
            if (selected_track_id_ != track.track_id) {
                ResetFilterState();
            }
            selected_track_id_ = track.track_id;
            std::cout << "Select target track ID: " << selected_track_id_ << std::endl;
            return;
        }
    }

    selected_track_id_ = -1;
    ResetFilterState();
    std::cout << "No target selected" << std::endl;
}

void LandingVisionPipeline::MouseCallbackBridge(int event, int x, int y, int flags, void* userdata) {
    (void)flags;
    if (userdata == nullptr) {
        return;
    }

    auto* pipeline = static_cast<LandingVisionPipeline*>(userdata);
    pipeline->HandleMouse(event, x, y);
}

double LandingVisionPipeline::DegToRad(double deg) {
    return deg * CV_PI / 180.0;
}

double LandingVisionPipeline::WrapAngleRad(double angle_rad) {
    while (angle_rad > CV_PI) {
        angle_rad -= 2.0 * CV_PI;
    }
    while (angle_rad < -CV_PI) {
        angle_rad += 2.0 * CV_PI;
    }
    return angle_rad;
}

double LandingVisionPipeline::GetYawFromQuaternion(const geometry_msgs::Quaternion& orientation) {
    tf2::Quaternion quaternion;
    tf2::fromMsg(orientation, quaternion);
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    tf2::Matrix3x3(quaternion).getRPY(roll, pitch, yaw);
    return yaw;
}

bool LandingVisionPipeline::IsQuaternionUsable(const geometry_msgs::Quaternion& orientation) {
    if (!std::isfinite(orientation.x) ||
        !std::isfinite(orientation.y) ||
        !std::isfinite(orientation.z) ||
        !std::isfinite(orientation.w)) {
        return false;
    }

    const double norm = std::sqrt(orientation.x * orientation.x +
                                  orientation.y * orientation.y +
                                  orientation.z * orientation.z +
                                  orientation.w * orientation.w);
    return norm > 1e-6;
}

bool LandingVisionPipeline::IsPointInRect(int x, int y, float rx, float ry, float rw, float rh) {
    return x >= rx && x <= rx + rw && y >= ry && y <= ry + rh;
}

geometry_msgs::Point LandingVisionPipeline::RotateBodyToLocal(
    const geometry_msgs::Point& point_body,
    const geometry_msgs::Quaternion& orientation_local_from_body) {
    tf2::Quaternion quaternion;
    tf2::fromMsg(orientation_local_from_body, quaternion);
    const tf2::Matrix3x3 rotation_local_from_body(quaternion);
    const tf2::Vector3 body_vector(point_body.x, point_body.y, point_body.z);
    const tf2::Vector3 local_vector = rotation_local_from_body * body_vector;

    geometry_msgs::Point result;
    result.x = local_vector.x();
    result.y = local_vector.y();
    result.z = local_vector.z();
    return result;
}

cv::Matx33d LandingVisionPipeline::CreateDownwardCameraRotation() {
    return cv::Matx33d(
        0.0, -1.0,  0.0,
       -1.0,  0.0,  0.0,
        0.0,  0.0, -1.0);
}

cv::Rect_<float> LandingVisionPipeline::BuildBoundingBox(const ArucoDetection& detection) {
    float min_x = detection.corners[0].x;
    float max_x = detection.corners[0].x;
    float min_y = detection.corners[0].y;
    float max_y = detection.corners[0].y;

    for (const auto& corner : detection.corners) {
        min_x = std::min(min_x, corner.x);
        max_x = std::max(max_x, corner.x);
        min_y = std::min(min_y, corner.y);
        max_y = std::max(max_y, corner.y);
    }

    return cv::Rect_<float>(min_x, min_y, max_x - min_x, max_y - min_y);
}

double LandingVisionPipeline::ComputeIoU(const cv::Rect2f& a, const cv::Rect2f& b) {
    const float intersection_x1 = std::max(a.x, b.x);
    const float intersection_y1 = std::max(a.y, b.y);
    const float intersection_x2 = std::min(a.x + a.width, b.x + b.width);
    const float intersection_y2 = std::min(a.y + a.height, b.y + b.height);

    const float intersection_w = std::max(0.0f, intersection_x2 - intersection_x1);
    const float intersection_h = std::max(0.0f, intersection_y2 - intersection_y1);
    const float intersection_area = intersection_w * intersection_h;
    const float union_area = a.area() + b.area() - intersection_area;
    if (union_area <= 1e-6f) {
        return 0.0;
    }

    return intersection_area / union_area;
}

cv::Matx33d LandingVisionPipeline::BuildBodyFromCameraRotation() const {
    const cv::Matx33d default_rotation = CreateDownwardCameraRotation();

    tf2::Quaternion correction_q;
    correction_q.setRPY(
        DegToRad(params_.camera_mount_roll_deg),
        DegToRad(params_.camera_mount_pitch_deg),
        DegToRad(params_.camera_mount_yaw_deg));
    const tf2::Matrix3x3 correction_tf(correction_q);

    const cv::Matx33d correction(
        correction_tf[0][0], correction_tf[0][1], correction_tf[0][2],
        correction_tf[1][0], correction_tf[1][1], correction_tf[1][2],
        correction_tf[2][0], correction_tf[2][1], correction_tf[2][2]);

    return correction * default_rotation;
}

const MarkerLayoutEntry* LandingVisionPipeline::FindMarkerLayout(int marker_id) const {
    for (const auto& entry : params_.marker_layout) {
        if (entry.id == marker_id) {
            return &entry;
        }
    }
    return nullptr;
}

bool LandingVisionPipeline::IsMarkerAllowed(int marker_id) const {
    return params_.marker_layout.empty() || FindMarkerLayout(marker_id) != nullptr;
}

double LandingVisionPipeline::GetMarkerSizeMeters(int marker_id) const {
    const MarkerLayoutEntry* layout = FindMarkerLayout(marker_id);
    if (layout != nullptr && layout->size_m > 1e-6) {
        return layout->size_m;
    }
    return params_.marker_size_m;
}

double LandingVisionPipeline::GetMarkerTargetOffsetNormMeters(int marker_id) const {
    const MarkerLayoutEntry* layout = FindMarkerLayout(marker_id);
    if (layout == nullptr) {
        return std::numeric_limits<double>::infinity();
    }

    return std::sqrt(layout->target_offset_x_m * layout->target_offset_x_m +
                     layout->target_offset_y_m * layout->target_offset_y_m +
                     layout->target_offset_z_m * layout->target_offset_z_m);
}

void LandingVisionPipeline::UpdateMarkerStreaks(const std::vector<ArucoDetection>& detections) {
    std::unordered_set<int> seen_ids;
    seen_ids.reserve(detections.size());

    for (const auto& detection : detections) {
        if (!IsMarkerAllowed(detection.id)) {
            continue;
        }
        seen_ids.insert(detection.id);
        const int previous = marker_streak_frames_.count(detection.id) ? marker_streak_frames_[detection.id] : 0;
        marker_streak_frames_[detection.id] = std::min(1000, previous + 1);
    }

    for (auto it = marker_streak_frames_.begin(); it != marker_streak_frames_.end();) {
        if (seen_ids.find(it->first) == seen_ids.end()) {
            it->second = std::max(0, it->second - 1);
            if (it->second == 0) {
                it = marker_streak_frames_.erase(it);
                continue;
            }
        }
        ++it;
    }
}

int LandingVisionPipeline::FindControlledDetectionIndex(const std::vector<ArucoDetection>& detections) {
    if (!use_mouse_selection_) {
        double max_area = 0.0;
        int max_index = -1;
        for (size_t i = 0; i < detections.size(); ++i) {
            if (!IsMarkerAllowed(detections[i].id)) {
                continue;
            }
            if (detections[i].area > max_area) {
                max_area = detections[i].area;
                max_index = static_cast<int>(i);
            }
        }

        if (max_index < 0 || params_.marker_layout.empty()) {
            return max_index;
        }

        bool small_marker_priority_enabled = params_.prefer_smaller_marker_when_stable;
        const double height_gate_m = params_.prefer_smaller_marker_below_height_m;
        if (small_marker_priority_enabled && height_gate_m > 0.0) {
            const bool height_fresh = last_vehicle_height_valid_ &&
                                      !last_vehicle_height_update_time_.isZero() &&
                                      (ros::Time::now() - last_vehicle_height_update_time_).toSec() <= 0.6;
            small_marker_priority_enabled = height_fresh && (last_vehicle_height_m_ <= height_gate_m);
        }

        if (small_marker_priority_enabled) {
            const int stable_frames_required = std::max(1, params_.marker_priority_stable_frames);
            const double min_area_ratio = std::clamp(params_.marker_priority_min_area_ratio, 0.0, 1.0);
            const double min_priority_area =
                std::max(std::max(1.0, params_.marker_priority_min_area_px), max_area * min_area_ratio);

            int priority_index = -1;
            double priority_marker_size_m = std::numeric_limits<double>::infinity();
            double priority_area = 0.0;

            for (size_t i = 0; i < detections.size(); ++i) {
                if (!IsMarkerAllowed(detections[i].id) || detections[i].area < min_priority_area) {
                    continue;
                }
                auto it = marker_streak_frames_.find(detections[i].id);
                const int streak_frames = (it == marker_streak_frames_.end()) ? 0 : it->second;
                if (streak_frames < stable_frames_required) {
                    continue;
                }

                const double marker_size_m = GetMarkerSizeMeters(detections[i].id);
                if (priority_index < 0 ||
                    marker_size_m < priority_marker_size_m - 1e-6 ||
                    (std::abs(marker_size_m - priority_marker_size_m) <= 1e-6 &&
                     detections[i].area > priority_area)) {
                    priority_index = static_cast<int>(i);
                    priority_marker_size_m = marker_size_m;
                    priority_area = detections[i].area;
                }
            }

            int locked_detection_index = -1;
            double locked_marker_size_m = std::numeric_limits<double>::infinity();
            if (locked_priority_marker_id_ >= 0) {
                for (size_t i = 0; i < detections.size(); ++i) {
                    if (detections[i].id == locked_priority_marker_id_ &&
                        IsMarkerAllowed(detections[i].id) &&
                        detections[i].area >= std::max(1.0, params_.marker_priority_min_area_px * 0.5)) {
                        locked_detection_index = static_cast<int>(i);
                        locked_marker_size_m = GetMarkerSizeMeters(detections[i].id);
                        break;
                    }
                }
            }

            if (priority_index >= 0) {
                const int priority_marker_id = detections[priority_index].id;
                const double priority_marker_size_m = GetMarkerSizeMeters(priority_marker_id);
                if (locked_detection_index >= 0) {
                    const bool priority_is_strictly_smaller =
                        std::isfinite(priority_marker_size_m) &&
                        std::isfinite(locked_marker_size_m) &&
                        (priority_marker_size_m < locked_marker_size_m - 1e-6);
                    if (priority_is_strictly_smaller &&
                        priority_marker_id != locked_priority_marker_id_) {
                        // Low-altitude handoff rule:
                        // once a stable smaller marker is available, immediately
                        // switch control to it and ignore the larger locked marker.
                        locked_priority_marker_id_ = priority_marker_id;
                        locked_priority_marker_missing_frames_ = 0;
                        return priority_index;
                    }
                    locked_priority_marker_missing_frames_ = 0;
                    return locked_detection_index;
                }
                locked_priority_marker_id_ = priority_marker_id;
                locked_priority_marker_missing_frames_ = 0;
                return priority_index;
            }

            if (locked_detection_index >= 0) {
                locked_priority_marker_missing_frames_ = 0;
                return locked_detection_index;
            }
            if (locked_priority_marker_id_ >= 0) {
                locked_priority_marker_missing_frames_++;
                if (locked_priority_marker_missing_frames_ >=
                    std::max(1, params_.marker_priority_release_missing_frames)) {
                    locked_priority_marker_id_ = -1;
                    locked_priority_marker_missing_frames_ = 0;
                }
            }
        }
        if (!small_marker_priority_enabled) {
            locked_priority_marker_id_ = -1;
            locked_priority_marker_missing_frames_ = 0;
        }

        const double min_preferred_area = std::max(40.0, max_area * 0.20);
        double best_offset_norm = std::numeric_limits<double>::infinity();
        double best_area = 0.0;
        int preferred_index = -1;

        for (size_t i = 0; i < detections.size(); ++i) {
            if (!IsMarkerAllowed(detections[i].id) || detections[i].area < min_preferred_area) {
                continue;
            }

            const double offset_norm = GetMarkerTargetOffsetNormMeters(detections[i].id);
            if (!std::isfinite(offset_norm)) {
                continue;
            }

            if (preferred_index < 0 ||
                offset_norm < best_offset_norm - 1e-6 ||
                (std::abs(offset_norm - best_offset_norm) <= 1e-6 && detections[i].area > best_area)) {
                preferred_index = static_cast<int>(i);
                best_offset_norm = offset_norm;
                best_area = detections[i].area;
            }
        }

        if (preferred_index >= 0) {
            return preferred_index;
        }

        return max_index;
    }
    if (selected_track_id_ < 0) {
        return -1;
    }

    const STrack* selected_track = nullptr;
    for (const auto& track : current_tracks_) {
        if (track.track_id == selected_track_id_ && track.tlwh[2] * track.tlwh[3] > 20.0f) {
            selected_track = &track;
            break;
        }
    }
    if (selected_track == nullptr) {
        return -1;
    }

    const cv::Rect2f track_box(selected_track->tlwh[0],
                               selected_track->tlwh[1],
                               selected_track->tlwh[2],
                               selected_track->tlwh[3]);

    int best_index = -1;
    double best_iou = 0.0;
    for (size_t i = 0; i < detections.size(); ++i) {
        if (!IsMarkerAllowed(detections[i].id)) {
            continue;
        }
        const cv::Rect2f detection_box = BuildBoundingBox(detections[i]);
        const double iou = ComputeIoU(track_box, detection_box);
        if (iou > best_iou) {
            best_iou = iou;
            best_index = static_cast<int>(i);
        }
    }

    if (best_index >= 0 && best_iou > 0.05) {
        return best_index;
    }

    for (size_t i = 0; i < detections.size(); ++i) {
        if (!IsMarkerAllowed(detections[i].id)) {
            continue;
        }
        if (IsPointInRect(static_cast<int>(detections[i].center.x),
                          static_cast<int>(detections[i].center.y),
                          track_box.x,
                          track_box.y,
                          track_box.width,
                          track_box.height)) {
            return static_cast<int>(i);
        }
    }

    return -1;
}

void LandingVisionPipeline::ResetFilterState() {
    filter_initialized_ = false;
    filtered_marker_id_ = -1;
    filtered_relative_body_.x = 0.0;
    filtered_relative_body_.y = 0.0;
    filtered_relative_body_.z = 0.0;
    filtered_marker_yaw_local_rad_ = 0.0;
    filtered_marker_yaw_body_rad_ = 0.0;
    pnp_guess_valid_ = false;
    pnp_guess_marker_id_ = -1;
    pnp_guess_rvec_ = cv::Vec3d(0.0, 0.0, 0.0);
    pnp_guess_tvec_ = cv::Vec3d(0.0, 0.0, 0.0);
    last_filter_update_time_ = ros::Time(0);
    last_vehicle_height_valid_ = false;
    last_vehicle_height_m_ = std::numeric_limits<double>::infinity();
    last_vehicle_height_update_time_ = ros::Time(0);
    locked_priority_marker_id_ = -1;
    locked_priority_marker_missing_frames_ = 0;
}

geometry_msgs::Point LandingVisionPipeline::FilterPoint(const geometry_msgs::Point& raw_point) {
    const double alpha = std::clamp(params_.position_filter_alpha, 0.0, 1.0);
    filtered_relative_body_.x = alpha * raw_point.x + (1.0 - alpha) * filtered_relative_body_.x;
    filtered_relative_body_.y = alpha * raw_point.y + (1.0 - alpha) * filtered_relative_body_.y;
    filtered_relative_body_.z = alpha * raw_point.z + (1.0 - alpha) * filtered_relative_body_.z;
    return filtered_relative_body_;
}

double LandingVisionPipeline::FilterAngle(double raw_angle_rad, double& filtered_angle_rad) {
    const double alpha = std::clamp(params_.yaw_filter_alpha, 0.0, 1.0);
    filtered_angle_rad = WrapAngleRad(
        filtered_angle_rad + alpha * WrapAngleRad(raw_angle_rad - filtered_angle_rad));
    return filtered_angle_rad;
}

bool LandingVisionPipeline::EstimateMarkerRelativePose(const ArucoDetection& detection,
                                                       const geometry_msgs::PoseStamped& current_pose,
                                                       bool pose_available,
                                                       TargetInfo& info) {
    if (camera_matrix_.empty() || dist_coeffs_.empty() || detection.corners.size() != 4) {
        return false;
    }

    const double marker_size_m = GetMarkerSizeMeters(detection.id);
    if (marker_size_m <= 1e-6) {
        return false;
    }

    const double half_size = marker_size_m / 2.0;
    const std::vector<cv::Point3f> object_points = {
        cv::Point3f(-half_size,  half_size, 0.0f),
        cv::Point3f( half_size,  half_size, 0.0f),
        cv::Point3f( half_size, -half_size, 0.0f),
        cv::Point3f(-half_size, -half_size, 0.0f)
    };

    const ros::Time now = ros::Time::now();
    cv::Vec3d rvec;
    cv::Vec3d tvec;
    bool ok = false;

    const bool guess_marker_match = pnp_guess_valid_ && pnp_guess_marker_id_ == detection.id;
    const bool guess_fresh = !last_filter_update_time_.isZero() &&
                             (now - last_filter_update_time_).toSec() <=
                                 std::max(0.3, std::max(0.0, params_.filter_reset_timeout_s));
    if (guess_marker_match && guess_fresh) {
        rvec = pnp_guess_rvec_;
        tvec = pnp_guess_tvec_;
        ok = cv::solvePnP(object_points,
                          detection.corners,
                          camera_matrix_,
                          dist_coeffs_,
                          rvec,
                          tvec,
                          true,
                          cv::SOLVEPNP_ITERATIVE);
    }
    if (!ok) {
        ok = cv::solvePnP(object_points,
                          detection.corners,
                          camera_matrix_,
                          dist_coeffs_,
                          rvec,
                          tvec,
                          false,
                          cv::SOLVEPNP_IPPE_SQUARE);
    }
    if (!ok) {
        ok = cv::solvePnP(object_points,
                          detection.corners,
                          camera_matrix_,
                          dist_coeffs_,
                          rvec,
                          tvec,
                          false,
                          cv::SOLVEPNP_ITERATIVE);
    }
    if (!ok || !std::isfinite(tvec[0]) || !std::isfinite(tvec[1]) || !std::isfinite(tvec[2])) {
        return false;
    }

    std::vector<cv::Point2f> reprojected_points;
    cv::projectPoints(object_points, rvec, tvec, camera_matrix_, dist_coeffs_, reprojected_points);

    double reprojection_error = 0.0;
    for (size_t i = 0; i < detection.corners.size(); ++i) {
        const cv::Point2f diff = reprojected_points[i] - detection.corners[i];
        reprojection_error += std::sqrt(diff.x * diff.x + diff.y * diff.y);
    }
    reprojection_error /= static_cast<double>(detection.corners.size());

    cv::Mat rotation_camera_marker_mat;
    cv::Rodrigues(rvec, rotation_camera_marker_mat);
    const cv::Matx33d rotation_camera_marker(
        rotation_camera_marker_mat.at<double>(0, 0), rotation_camera_marker_mat.at<double>(0, 1), rotation_camera_marker_mat.at<double>(0, 2),
        rotation_camera_marker_mat.at<double>(1, 0), rotation_camera_marker_mat.at<double>(1, 1), rotation_camera_marker_mat.at<double>(1, 2),
        rotation_camera_marker_mat.at<double>(2, 0), rotation_camera_marker_mat.at<double>(2, 1), rotation_camera_marker_mat.at<double>(2, 2));
    const cv::Matx33d rotation_body_marker = body_from_camera_ * rotation_camera_marker;

    const cv::Vec3d offset_camera(tvec[0], tvec[1], tvec[2]);
    cv::Vec3d offset_body = body_from_camera_ * offset_camera;
    offset_body += cv::Vec3d(
        params_.camera_offset_x_m,
        params_.camera_offset_y_m,
        params_.camera_offset_z_m);

    const MarkerLayoutEntry* layout = FindMarkerLayout(detection.id);
    if (layout != nullptr) {
        const cv::Vec3d target_offset_marker(
            layout->target_offset_x_m,
            layout->target_offset_y_m,
            layout->target_offset_z_m);
        offset_body += rotation_body_marker * target_offset_marker;
    }

    const bool raw_pose_valid = std::isfinite(reprojection_error) &&
                                reprojection_error < params_.max_reprojection_error_px &&
                                tvec[2] > params_.min_pnp_depth_m;

    info.marker_id = detection.id;
    info.marker_size_m = marker_size_m;
    info.marker_area = detection.area;
    info.reprojection_error = reprojection_error;
    info.pose_valid = raw_pose_valid;
    if (!raw_pose_valid) {
        info.yaw_valid = false;
        return false;
    }
    pnp_guess_valid_ = true;
    pnp_guess_marker_id_ = detection.id;
    pnp_guess_rvec_ = rvec;
    pnp_guess_tvec_ = tvec;

    const bool filter_timed_out =
        filter_initialized_ &&
        params_.filter_reset_timeout_s > 0.0 &&
        !last_filter_update_time_.isZero() &&
        (now - last_filter_update_time_).toSec() > params_.filter_reset_timeout_s;

    const bool marker_switched = filter_initialized_ && (filtered_marker_id_ != detection.id);
    if (!filter_initialized_ || filter_timed_out || marker_switched) {
        ResetFilterState();
        filtered_marker_id_ = detection.id;
        filtered_relative_body_.x = offset_body[0];
        filtered_relative_body_.y = offset_body[1];
        filtered_relative_body_.z = offset_body[2];
        const cv::Matx33d rotation_body_marker_init = body_from_camera_ * rotation_camera_marker;
        geometry_msgs::Point marker_x_axis_body_init;
        marker_x_axis_body_init.x = rotation_body_marker_init(0, 0);
        marker_x_axis_body_init.y = rotation_body_marker_init(1, 0);
        marker_x_axis_body_init.z = rotation_body_marker_init(2, 0);
        const double init_horizontal_norm_body = std::sqrt(
            marker_x_axis_body_init.x * marker_x_axis_body_init.x +
            marker_x_axis_body_init.y * marker_x_axis_body_init.y);
        if (init_horizontal_norm_body > 1e-6) {
            const double per_marker_yaw_offset_deg = (layout != nullptr) ? layout->target_yaw_offset_deg : 0.0;
            filtered_marker_yaw_body_rad_ = WrapAngleRad(
                std::atan2(marker_x_axis_body_init.y, marker_x_axis_body_init.x) +
                DegToRad(params_.marker_yaw_offset_deg + per_marker_yaw_offset_deg));
        }
        if (pose_available && IsQuaternionUsable(current_pose.pose.orientation)) {
            const geometry_msgs::Point marker_x_axis_local_init =
                RotateBodyToLocal(marker_x_axis_body_init, current_pose.pose.orientation);
            const double init_horizontal_norm = std::sqrt(
                marker_x_axis_local_init.x * marker_x_axis_local_init.x +
                marker_x_axis_local_init.y * marker_x_axis_local_init.y);
            if (init_horizontal_norm > 1e-6) {
                const double per_marker_yaw_offset_deg = (layout != nullptr) ? layout->target_yaw_offset_deg : 0.0;
                filtered_marker_yaw_local_rad_ = WrapAngleRad(
                    std::atan2(marker_x_axis_local_init.y, marker_x_axis_local_init.x) +
                    DegToRad(params_.marker_yaw_offset_deg + per_marker_yaw_offset_deg));
            }
        }
        filter_initialized_ = true;
        if (marker_switched) {
            // Hard reset on marker handoff (large->small / small->large) to avoid
            // carrying stale filter state between different marker scales.
            pnp_guess_valid_ = false;
            pnp_guess_marker_id_ = -1;
        }
    }

    geometry_msgs::Point raw_body;
    raw_body.x = offset_body[0];
    raw_body.y = offset_body[1];
    raw_body.z = offset_body[2];
    info.raw_relative_body = raw_body;
    const geometry_msgs::Point filtered_body = FilterPoint(raw_body);

    geometry_msgs::Point marker_x_axis_body;
    marker_x_axis_body.x = rotation_body_marker(0, 0);
    marker_x_axis_body.y = rotation_body_marker(1, 0);
    marker_x_axis_body.z = rotation_body_marker(2, 0);
    const double horizontal_norm_body = std::sqrt(marker_x_axis_body.x * marker_x_axis_body.x +
                                                  marker_x_axis_body.y * marker_x_axis_body.y);
    const bool body_yaw_valid = horizontal_norm_body > 1e-6;
    double filtered_marker_yaw_body = filtered_marker_yaw_body_rad_;
    if (body_yaw_valid) {
        const double per_marker_yaw_offset_deg = (layout != nullptr) ? layout->target_yaw_offset_deg : 0.0;
        const double raw_marker_yaw_body = WrapAngleRad(
            std::atan2(marker_x_axis_body.y, marker_x_axis_body.x) +
            DegToRad(params_.marker_yaw_offset_deg + per_marker_yaw_offset_deg));
        filtered_marker_yaw_body = FilterAngle(raw_marker_yaw_body, filtered_marker_yaw_body_rad_);
    }

    info.relative_body = filtered_body;
    info.relative_local = filtered_body;
    info.dx = static_cast<float>(info.relative_body.x);
    info.dy = static_cast<float>(info.relative_body.y);
    info.dz = static_cast<float>(info.relative_body.z);
    info.body_yaw_valid = body_yaw_valid;
    if (body_yaw_valid) {
        info.marker_yaw_body_rad = filtered_marker_yaw_body;
        info.yaw_error_body_rad = filtered_marker_yaw_body;
    }

    info.local_yaw_valid = false;
    info.yaw_valid = false;
    if (pose_available && IsQuaternionUsable(current_pose.pose.orientation)) {
        info.relative_local = RotateBodyToLocal(filtered_body, current_pose.pose.orientation);
        const geometry_msgs::Point marker_x_axis_local =
            RotateBodyToLocal(marker_x_axis_body, current_pose.pose.orientation);
        const double horizontal_norm_local = std::sqrt(marker_x_axis_local.x * marker_x_axis_local.x +
                                                       marker_x_axis_local.y * marker_x_axis_local.y);
        if (horizontal_norm_local > 1e-6) {
            const double per_marker_yaw_offset_deg = (layout != nullptr) ? layout->target_yaw_offset_deg : 0.0;
            const double raw_marker_yaw_local = WrapAngleRad(
                std::atan2(marker_x_axis_local.y, marker_x_axis_local.x) +
                DegToRad(params_.marker_yaw_offset_deg + per_marker_yaw_offset_deg));
            const double filtered_marker_yaw_local =
                FilterAngle(raw_marker_yaw_local, filtered_marker_yaw_local_rad_);
            info.local_yaw_valid = true;
            info.yaw_valid = true;
            info.marker_yaw_local_rad = filtered_marker_yaw_local;
            const double current_yaw = GetYawFromQuaternion(current_pose.pose.orientation);
            info.yaw_error_rad = WrapAngleRad(filtered_marker_yaw_local - current_yaw);
        }
    }

    last_filter_update_time_ = now;
    return true;
}

}  // namespace det_maker
