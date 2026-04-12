#pragma once

#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <opencv2/opencv.hpp>

enum class CameraType {
    USB,
    REALSENSE,
    ROS_TOPIC
};

class Camera {
public:
    virtual ~Camera() = default;

    virtual bool open() = 0;
    virtual bool read(cv::Mat& frame) = 0;
    virtual void close() = 0;

    virtual void getResolution(int& out_width, int& out_height) const {
        out_width = 0;
        out_height = 0;
    }

    virtual std::string getInfo() const {
        return "Unknown Camera";
    }

    virtual CameraType getType() const = 0;
};

std::vector<int> getAvailableCameraDevices();
std::pair<CameraType, int> parseCameraSource(const std::string& source);
int parseDeviceSource(const std::string& source);

std::unique_ptr<Camera> createCamera(const std::string& camera_source,
                                     int width,
                                     int height,
                                     int fps);

std::unique_ptr<Camera> createCamera(const std::string& camera_type,
                                     const std::string& source,
                                     int width,
                                     int height,
                                     int fps);
