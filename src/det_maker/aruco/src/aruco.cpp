#include "aruco.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <thread>

extern "C" {
#include <apriltag/tag16h5.h>
#include <apriltag/tag25h9.h>
#include <apriltag/tag36h11.h>
}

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

std::vector<cv::Point2f> RotateCorners(const std::vector<cv::Point2f>& corners, int shift) {
    std::vector<cv::Point2f> out(4);
    for (int i = 0; i < 4; ++i) {
        out[i] = corners[(i + shift) % 4];
    }
    return out;
}

std::vector<cv::Point2f> ReverseCorners(const std::vector<cv::Point2f>& corners) {
    return {corners[0], corners[3], corners[2], corners[1]};
}

double CornerSequenceDistance(const std::vector<cv::Point2f>& a,
                              const std::vector<cv::Point2f>& b) {
    if (a.size() != 4 || b.size() != 4) {
        return std::numeric_limits<double>::infinity();
    }
    double s = 0.0;
    for (int i = 0; i < 4; ++i) {
        const cv::Point2f d = a[i] - b[i];
        s += std::sqrt(d.x * d.x + d.y * d.y);
    }
    return s;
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
ArucoDetector::ArucoDetector(int dict_id)
    : dictionary_id(dict_id),
      backend_(Backend::OPENCV_ARUCO),
      apriltag_detector_(nullptr),
      apriltag_family_(nullptr),
      apriltag_family_destroy_(nullptr),
      has_global_corner_heading_(false),
      global_corner_heading_rad_(0.0) {}

ArucoDetector::~ArucoDetector() {
    cleanupAprilTag3Backend();
}

bool ArucoDetector::IsAprilTagDictionary(int dict_id) {
    return dict_id == cv::aruco::DICT_APRILTAG_16h5 ||
           dict_id == cv::aruco::DICT_APRILTAG_25h9 ||
           dict_id == cv::aruco::DICT_APRILTAG_36h10 ||
           dict_id == cv::aruco::DICT_APRILTAG_36h11;
}

bool ArucoDetector::initializeOpenCvBackend() {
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

        const char* dictionary_type = IsAprilTagDictionary(dictionary_id) ? "AprilTag family (OpenCV backend)" : "ArUco dictionary";
        ROS_INFO("%s initialization successful, dictionary ID: %d",
                 dictionary_type,
                 dictionary_id);
        return true;
        
    } catch (const std::exception& e) {
        ROS_ERROR("ArUco dictionary initialization exception: %s", e.what());
        return false;
    }
}

bool ArucoDetector::initializeAprilTag3Backend() {
    cleanupAprilTag3Backend();

    switch (dictionary_id) {
        case cv::aruco::DICT_APRILTAG_16h5:
            apriltag_family_ = tag16h5_create();
            apriltag_family_destroy_ = tag16h5_destroy;
            break;
        case cv::aruco::DICT_APRILTAG_25h9:
            apriltag_family_ = tag25h9_create();
            apriltag_family_destroy_ = tag25h9_destroy;
            break;
        case cv::aruco::DICT_APRILTAG_36h11:
            apriltag_family_ = tag36h11_create();
            apriltag_family_destroy_ = tag36h11_destroy;
            break;
        default:
            ROS_WARN("AprilTag3 backend does not support dictionary ID=%d, fallback to OpenCV backend", dictionary_id);
            return false;
    }

    if (apriltag_family_ == nullptr || apriltag_family_destroy_ == nullptr) {
        ROS_ERROR("Failed to create AprilTag3 family for dictionary ID=%d", dictionary_id);
        cleanupAprilTag3Backend();
        return false;
    }

    apriltag_detector_ = apriltag_detector_create();
    if (apriltag_detector_ == nullptr) {
        ROS_ERROR("Failed to create AprilTag3 detector");
        cleanupAprilTag3Backend();
        return false;
    }

    const unsigned int hw_threads = std::max(1u, std::thread::hardware_concurrency());
    apriltag_detector_->nthreads = static_cast<int>(std::min(4u, hw_threads));
    apriltag_detector_->quad_decimate = 1.0f;
    apriltag_detector_->quad_sigma = 0.0f;
    apriltag_detector_->refine_edges = 1;
    apriltag_detector_->decode_sharpening = 0.25;
    apriltag_detector_->debug = 0;
    apriltag_detector_->qtp.min_cluster_pixels = 5;
    apriltag_detector_->qtp.max_nmaxima = 10;
    apriltag_detector_->qtp.critical_rad = 10.0f * static_cast<float>(CV_PI) / 180.0f;
    apriltag_detector_->qtp.cos_critical_rad = std::cos(apriltag_detector_->qtp.critical_rad);
    apriltag_detector_->qtp.max_line_fit_mse = 10.0f;
    apriltag_detector_->qtp.min_white_black_diff = 5;
    apriltag_detector_->qtp.deglitch = 0;

    apriltag_detector_add_family(apriltag_detector_, apriltag_family_);
    backend_ = Backend::APRILTAG3;
    ROS_INFO("AprilTag3 backend initialized successfully, dictionary ID: %d, nthreads=%d",
             dictionary_id,
             apriltag_detector_->nthreads);
    return true;
}

void ArucoDetector::cleanupAprilTag3Backend() {
    if (apriltag_detector_ != nullptr) {
        apriltag_detector_destroy(apriltag_detector_);
        apriltag_detector_ = nullptr;
    }
    if (apriltag_family_ != nullptr && apriltag_family_destroy_ != nullptr) {
        apriltag_family_destroy_(apriltag_family_);
    }
    apriltag_family_ = nullptr;
    apriltag_family_destroy_ = nullptr;
}

std::vector<cv::Point2f> ArucoDetector::NormalizeAprilTagCorners(
    int marker_id,
    const std::vector<cv::Point2f>& corners) {
    if (corners.size() != 4) {
        return corners;
    }

    std::vector<std::vector<cv::Point2f>> candidates;
    candidates.reserve(8);
    for (int s = 0; s < 4; ++s) {
        candidates.push_back(RotateCorners(corners, s));
    }
    const auto reversed = ReverseCorners(corners);
    for (int s = 0; s < 4; ++s) {
        candidates.push_back(RotateCorners(reversed, s));
    }

    auto edge_heading = [](const std::vector<cv::Point2f>& c) -> double {
        if (c.size() != 4) {
            return 0.0;
        }
        const cv::Point2f e = c[1] - c[0];
        return std::atan2(static_cast<double>(e.y), static_cast<double>(e.x));
    };
    auto angle_diff = [](double a, double b) -> double {
        return std::abs(std::atan2(std::sin(a - b), std::cos(a - b)));
    };

    std::vector<cv::Point2f> selected;
    auto it_prev = prev_apriltag_corners_.find(marker_id);
    if (it_prev != prev_apriltag_corners_.end()) {
        const auto& prev = it_prev->second;
        double best_score = std::numeric_limits<double>::infinity();
        for (const auto& c : candidates) {
            const double score = CornerSequenceDistance(c, prev);
            if (score < best_score) {
                best_score = score;
                selected = c;
            }
        }
    } else {
        // First sighting of this marker ID:
        // choose candidate that keeps edge heading consistent with the last
        // globally selected marker, so large->small handoff does not flip yaw phase.
        if (has_global_corner_heading_) {
            double best_heading_score = std::numeric_limits<double>::infinity();
            for (const auto& c : candidates) {
                const double score = angle_diff(edge_heading(c), global_corner_heading_rad_);
                if (score < best_heading_score) {
                    best_heading_score = score;
                    selected = c;
                }
            }
        }
        if (selected.empty()) {
            // Fallback bootstrap when no global reference is available yet.
            selected = orderQuadCorners(corners);
        }
    }

    prev_apriltag_corners_[marker_id] = selected;
    global_corner_heading_rad_ = edge_heading(selected);
    has_global_corner_heading_ = true;
    return selected;
}

bool ArucoDetector::initialize() {
    backend_ = Backend::OPENCV_ARUCO;
    prev_apriltag_corners_.clear();
    has_global_corner_heading_ = false;
    global_corner_heading_rad_ = 0.0;
    if (IsAprilTagDictionary(dictionary_id) && initializeAprilTag3Backend()) {
        return true;
    }
    return initializeOpenCvBackend();
}

std::vector<ArucoDetection> ArucoDetector::detectMarkers(const cv::Mat& img) {
    std::vector<ArucoDetection> detections;
    
    if (img.empty()) {
        ROS_WARN("Input image is empty, skip ArUco detection");
        return detections;
    }
    
    try {
        if (backend_ == Backend::APRILTAG3) {
            if (apriltag_detector_ == nullptr) {
                ROS_WARN("AprilTag3 detector not initialized, skip detection");
                return detections;
            }

            cv::Mat gray;
            if (img.channels() == 1) {
                gray = img;
            } else {
                cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
            }

            image_u8_t im{gray.cols, gray.rows, static_cast<int>(gray.step), gray.data};

            zarray_t* raw_detections = apriltag_detector_detect(apriltag_detector_, &im);
            if (raw_detections != nullptr) {
                const int count = zarray_size(raw_detections);
                detections.reserve(static_cast<size_t>(count));
                for (int i = 0; i < count; ++i) {
                    apriltag_detection_t* det = nullptr;
                    zarray_get(raw_detections, i, &det);
                    if (det == nullptr) {
                        continue;
                    }
                    std::vector<cv::Point2f> corners(4);
                    for (int k = 0; k < 4; ++k) {
                        corners[k] = cv::Point2f(static_cast<float>(det->p[k][0]),
                                                 static_cast<float>(det->p[k][1]));
                    }
                    // Normalize to a temporally continuous corner order to avoid
                    // PnP branch flips and yaw jumps across frames.
                    const std::vector<cv::Point2f> pnp_corners =
                        NormalizeAprilTagCorners(det->id, corners);
                    ArucoDetection detection(det->id, pnp_corners);
                    detections.push_back(detection);
                    ROS_DEBUG("AprilTag3 detected: ID=%d, center=(%.1f,%.1f), angle=%.1f, area=%.1f",
                              detection.id,
                              detection.center.x,
                              detection.center.y,
                              detection.rotation_angle,
                              detection.area);
                }
                apriltag_detections_destroy(raw_detections);
            }
        } else {
            if (dictionary.empty()) {
                ROS_WARN("ArUco dictionary not initialized, skip detection");
                return detections;
            }

            std::vector<int> ids;
            std::vector<std::vector<cv::Point2f>> corners;
            std::vector<std::vector<cv::Point2f>> rejected;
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
        }
    } catch (const std::exception& e) {
        ROS_WARN("Abnormalities occurred during marker detection process: %s", e.what());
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
