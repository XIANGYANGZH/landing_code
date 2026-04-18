#ifndef ARUCO_H
#define ARUCO_H

#include <opencv2/opencv.hpp>
#include <opencv2/aruco.hpp>
#include <unordered_map>
#include <vector>
#include <ros/ros.h>
#include "BYTETracker.h"  // 引入Object结构体定义

extern "C" {
#include <apriltag/apriltag.h>
}

/**
 * @brief ArUco检测结果结构体
 */
struct ArucoDetection {
    int id;                           // ArUco码ID
    cv::Point2f center;              // 中心点
    double rotation_angle;           // 旋转角度
    double area;                     // 面积
    std::vector<cv::Point2f> corners; // 四个角点
    
    ArucoDetection();
    ArucoDetection(int marker_id, const std::vector<cv::Point2f>& marker_corners);
    
private:
    void calculateProperties();
};

/**
 * @brief ArUco检测器类
 */
class ArucoDetector {
private:
    enum class Backend {
        OPENCV_ARUCO,
        APRILTAG3
    };

    cv::Ptr<cv::aruco::Dictionary> dictionary;
    cv::Ptr<cv::aruco::DetectorParameters> detector_params;
    int dictionary_id;
    Backend backend_;

    apriltag_detector_t* apriltag_detector_;
    apriltag_family_t* apriltag_family_;
    void (*apriltag_family_destroy_)(apriltag_family_t*);
    std::unordered_map<int, std::vector<cv::Point2f>> prev_apriltag_corners_;
    bool has_global_corner_heading_;
    double global_corner_heading_rad_;

    bool initializeOpenCvBackend();
    bool initializeAprilTag3Backend();
    void cleanupAprilTag3Backend();
    std::vector<cv::Point2f> NormalizeAprilTagCorners(
        int marker_id,
        const std::vector<cv::Point2f>& corners);
    
public:
    /**
     * @brief 构造函数
     * @param dict_id ArUco字典ID
     */
    explicit ArucoDetector(int dict_id = 16);
    
    /**
     * @brief 析构函数
     */
    ~ArucoDetector();
    
    /**
     * @brief 初始化ArUco字典
     * @return 初始化是否成功
     */
    bool initialize();
    
    /**
     * @brief ArUco码检测函数
     * @param img 输入图像
     * @return ArUco检测结果向量
     */
    std::vector<ArucoDetection> detectMarkers(const cv::Mat& img);
    static bool IsAprilTagDictionary(int dict_id);
    
    /**
     * @brief 找到面积最大的ArUco标记
     * @param detections ArUco检测结果
     * @return 最大标记的索引，如果没有检测到则返回-1
     */
    static int findLargestArucoMarker(const std::vector<ArucoDetection>& detections);
    
    /**
     * @brief 将ArUco检测结果转换为Object结构
     * @param detection ArUco检测结果
     * @return Object结构
     */
    static Object arucoToObject(const ArucoDetection& detection);
    
    /**
     * @brief 绘制ArUco检测结果
     * @param img 输入图像
     * @param detections ArUco检测结果
     * @param selected_id 选中的目标ID
     */
    static void drawDetections(cv::Mat& img, const std::vector<ArucoDetection>& detections, int selected_id = -1);
    
    /**
     * @brief 获取字典ID
     * @return 字典ID
     */
    int getDictionaryId() const { return dictionary_id; }
    
    /**
     * @brief 检查是否已初始化
     * @return 是否已初始化
     */
    bool isInitialized() const { return !dictionary.empty(); }
};

#endif // ARUCO_H
