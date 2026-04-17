#include "aruco.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace {

std::vector<cv::Point2f> orderQuadCorners(const std::vector<cv::Point2f>& corners) {
    if (corners.size() != 4) {
        return corners;
    }

    std::vector<cv::Point2f> ordered(4);
    std::array<float, 4> sums{};
    std::array<float, 4> diffs{};
    for (size_t i = 0; i < corners.size(); ++i) {
        sums[i] = corners[i].x + corners[i].y;
        diffs[i] = corners[i].y - corners[i].x;
    }

    auto min_sum = std::min_element(sums.begin(), sums.end()) - sums.begin();
    auto max_sum = std::max_element(sums.begin(), sums.end()) - sums.begin();
    auto min_diff = std::min_element(diffs.begin(), diffs.end()) - diffs.begin();
    auto max_diff = std::max_element(diffs.begin(), diffs.end()) - diffs.begin();

    ordered[0] = corners[min_sum];
    ordered[1] = corners[min_diff];
    ordered[2] = corners[max_sum];
    ordered[3] = corners[max_diff];
    return ordered;
}

}  // namespace

// ArucoDetection实现
ArucoDetection::ArucoDetection() : id(-1), rotation_angle(0), area(0) {}

ArucoDetection::ArucoDetection(int marker_id, const std::vector<cv::Point2f>& marker_corners) 
    : id(marker_id), corners(marker_corners) {
    calculateProperties();
}

void ArucoDetection::calculateProperties() {
    // 计算中心点
    center = cv::Point2f(0, 0);
    for (const auto& corner : corners) {
        center += corner;
    }
    center.x /= corners.size();
    center.y /= corners.size();
    
    // 计算面积（使用Shoelace公式）
    area = 0.0;
    int n = corners.size();
    for (int i = 0; i < n; i++) {
        int j = (i + 1) % n;
        area += corners[i].x * corners[j].y;
        area -= corners[j].x * corners[i].y;
    }
    area = std::abs(area) / 2.0;
    
    // 计算旋转角度（从左上角到右上角的向量）
    if (corners.size() >= 2) {
        cv::Point2f horizontal_vector = corners[1] - corners[0];
        double angle_rad = std::atan2(horizontal_vector.y, horizontal_vector.x);
        rotation_angle = angle_rad * 180.0 / CV_PI;
        
        // 标准化角度到 [-180, 180] 范围
        while (rotation_angle > 180.0) rotation_angle -= 360.0;
        while (rotation_angle < -180.0) rotation_angle += 360.0;
    }
}

// ArucoDetector实现
ArucoDetector::ArucoDetector(int dict_id) : dictionary_id(dict_id) {}

bool ArucoDetector::IsAprilTagDictionary(int dict_id) {
    return dict_id == cv::aruco::DICT_APRILTAG_16h5 ||
           dict_id == cv::aruco::DICT_APRILTAG_25h9 ||
           dict_id == cv::aruco::DICT_APRILTAG_36h10 ||
           dict_id == cv::aruco::DICT_APRILTAG_36h11;
}

bool ArucoDetector::initialize() {
    try {
        dictionary = cv::aruco::getPredefinedDictionary(
            cv::aruco::PREDEFINED_DICTIONARY_NAME(dictionary_id));
        
        if (dictionary.empty()) {
            ROS_ERROR("Unable to create ArUco dictionary, ID: %d", dictionary_id);
            return false;
        }

        detector_params = cv::aruco::DetectorParameters::create();
        detector_params->cornerRefinementMethod = IsAprilTagDictionary(dictionary_id)
            ? cv::aruco::CORNER_REFINE_APRILTAG
            : cv::aruco::CORNER_REFINE_SUBPIX;
        detector_params->cornerRefinementWinSize = 7;
        detector_params->cornerRefinementMaxIterations = 30;
        detector_params->cornerRefinementMinAccuracy = 0.01;
        detector_params->adaptiveThreshWinSizeMin = 5;
        detector_params->adaptiveThreshWinSizeMax = 31;
        detector_params->adaptiveThreshWinSizeStep = 4;
        detector_params->adaptiveThreshConstant = 7.0;
        detector_params->minMarkerPerimeterRate = 0.02;
        detector_params->maxMarkerPerimeterRate = 4.0;
        detector_params->polygonalApproxAccuracyRate = 0.03;
        detector_params->minCornerDistanceRate = 0.02;
        detector_params->minDistanceToBorder = 3;
        detector_params->minOtsuStdDev = 5.0;
        if (IsAprilTagDictionary(dictionary_id)) {
            detector_params->aprilTagQuadDecimate = 1.0f;
            detector_params->aprilTagQuadSigma = 0.0f;
            detector_params->aprilTagMinClusterPixels = 5;
            detector_params->aprilTagMaxNmaxima = 10;
            detector_params->aprilTagCriticalRad = 10.0f * static_cast<float>(CV_PI) / 180.0f;
            detector_params->aprilTagMaxLineFitMse = 10.0f;
            detector_params->aprilTagMinWhiteBlackDiff = 5;
            detector_params->aprilTagDeglitch = 0;
        }

        const char* dictionary_type = IsAprilTagDictionary(dictionary_id) ? "AprilTag family" : "ArUco dictionary";
        ROS_INFO("%s dictionary initialization successful, dictionary ID: %d",
                 dictionary_type,
                 dictionary_id);
        return true;
        
    } catch (const std::exception& e) {
        ROS_ERROR("ArUco dictionary initialization exception: %s", e.what());
        return false;
    }
}

std::vector<ArucoDetection> ArucoDetector::detectMarkers(const cv::Mat& img) {
    std::vector<ArucoDetection> detections;
    
    if (img.empty()) {
        ROS_WARN("Input image is empty, skip ArUco detection");
        return detections;
    }
    
    if (dictionary.empty()) {
        ROS_WARN("ArUco dictionary not initialized, skip detection");
        return detections;
    }
    
    std::vector<int> ids;
    std::vector<std::vector<cv::Point2f>> corners;
    std::vector<std::vector<cv::Point2f>> rejected;
    
    try {
        cv::aruco::detectMarkers(img, dictionary, corners, ids, detector_params, rejected);
        
        if (!ids.empty() && ids.size() == corners.size()) {
            for (size_t i = 0; i < ids.size(); i++) {
                // Use detector-provided corner order directly.
                // Reordering by image geometry can break ID-consistent corner semantics
                // and cause pose/yaw branch jumps in PnP.
                ArucoDetection detection(ids[i], corners[i]);
                detections.push_back(detection);
                
                ROS_DEBUG("ArUco mark detected: ID=%d, center point=(%.1f,%.1f), angle=%.1f, area=%.1f",
                     detection.id, detection.center.x, detection.center.y, 
                     detection.rotation_angle, detection.area);
            }
        }
    } catch (const std::exception& e) {
        ROS_WARN("Abnormalities occurred during ArUco detection process: %s", e.what());
    }
    
    return detections;
}

int ArucoDetector::findLargestArucoMarker(const std::vector<ArucoDetection>& detections) {
    if (detections.empty()) return -1;
    
    double max_area = 0.0;
    int max_index = -1;
    
    for (size_t i = 0; i < detections.size(); i++) {
        if (detections[i].area > max_area) {
            max_area = detections[i].area;
            max_index = static_cast<int>(i);
        }
    }
    
    return max_index;
}

Object ArucoDetector::arucoToObject(const ArucoDetection& detection) {
    float min_x = std::numeric_limits<float>::max();
    float max_x = std::numeric_limits<float>::lowest();
    float min_y = std::numeric_limits<float>::max();
    float max_y = std::numeric_limits<float>::lowest();

    for (const auto& corner : detection.corners) {
        min_x = std::min(min_x, corner.x);
        max_x = std::max(max_x, corner.x);
        min_y = std::min(min_y, corner.y);
        max_y = std::max(max_y, corner.y);
    }
    
    Rect_<float> bbox(min_x, min_y, max_x - min_x, max_y - min_y);

    return Object{bbox, detection.id, 1.0f};
}

void ArucoDetector::drawDetections(cv::Mat& img, const std::vector<ArucoDetection>& detections, int selected_id) {
    for (const auto& detection : detections) {
        // 选择颜色：选中的目标为黄色，其他为蓝色
        cv::Scalar color = (detection.id == selected_id) ? cv::Scalar(0, 255, 255) : cv::Scalar(255, 0, 0);
        
        // 绘制ArUco标记边框
        std::vector<std::vector<cv::Point2f>> corners_vec = {detection.corners};
        std::vector<int> ids_vec = {detection.id};
        cv::aruco::drawDetectedMarkers(img, corners_vec, ids_vec, color);
        
        // 绘制中心点
        cv::circle(img, detection.center, 5, cv::Scalar(0, 255, 0), -1);
        
        // 绘制旋转方向指示线
        cv::Point2f direction_end = detection.center + cv::Point2f(
            30 * cos(detection.rotation_angle * CV_PI / 180.0), 
            30 * sin(detection.rotation_angle * CV_PI / 180.0)
        );
        cv::arrowedLine(img, detection.center, direction_end, cv::Scalar(255, 0, 255), 2);
        
        // 显示信息文本
        std::string info_text = "ID:" + std::to_string(detection.id) + 
                               " A:" + std::to_string(static_cast<int>(detection.rotation_angle)) + "deg";
        cv::Point text_pos(detection.center.x - 30, detection.center.y - 40);
        cv::putText(img, info_text, text_pos, cv::FONT_HERSHEY_SIMPLEX, 0.5, color, 1);
    }
}
