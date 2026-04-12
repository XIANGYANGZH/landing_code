#include "camera.h"

#include <algorithm>
#include <cctype>
#include <condition_variable>
#include <mutex>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>
#include <opencv2/opencv.hpp>
#include <ros/ros.h>
#include <sensor_msgs/image_encodings.h>
#include <unistd.h>

#ifdef HAVE_REALSENSE2
#include <librealsense2/rs.hpp>
#endif

namespace {

std::string ToLowerCopy(const std::string& text) {
    std::string lower = text;
    std::transform(lower.begin(), lower.end(), lower.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return lower;
}

std::string ParseRosTopicFromSource(const std::string& source) {
    const std::string lower_source = ToLowerCopy(source);
    if (lower_source == "ros" || lower_source == "topic") {
        return "";
    }

    const std::string ros_prefix = "ros:";
    if (lower_source.rfind(ros_prefix, 0) == 0) {
        return source.substr(ros_prefix.size());
    }

    const std::string topic_prefix = "topic:";
    if (lower_source.rfind(topic_prefix, 0) == 0) {
        return source.substr(topic_prefix.size());
    }

    return "";
}

class USBCamera : public Camera {
public:
    USBCamera(const std::string& source, int width, int height, int fps)
        : source_(source), width_(width), height_(height), fps_(fps), device_id_(parseDeviceSource(source)) {}

    ~USBCamera() override {
        close();
    }

    CameraType getType() const override {
        return CameraType::USB;
    }

    bool open() override {
        if (device_id_ < 0) {
            ROS_ERROR("Invalid USB camera source: %s", source_.c_str());
            return false;
        }

        const std::string device_path = "/dev/video" + std::to_string(device_id_);
        if (access(device_path.c_str(), F_OK) != 0) {
            ROS_ERROR("Camera device does not exist: %s", device_path.c_str());
            return false;
        }
        if (access(device_path.c_str(), R_OK | W_OK) != 0) {
            ROS_ERROR("Insufficient permission for camera device: %s", device_path.c_str());
            return false;
        }

        const std::vector<std::pair<int, std::string>> backends = {
            {cv::CAP_V4L2, "V4L2"},
            {cv::CAP_GSTREAMER, "GStreamer"},
            {cv::CAP_ANY, "Default"}
        };

        for (const auto& backend : backends) {
            ROS_INFO("Trying to open %s with %s backend", device_path.c_str(), backend.second.c_str());
            if (cap_.isOpened()) {
                cap_.release();
            }

            try {
                if (!cap_.open(device_id_, backend.first)) {
                    continue;
                }
                cv::Mat test_frame;
                if (!cap_.read(test_frame) || test_frame.empty()) {
                    cap_.release();
                    continue;
                }
                backend_name_ = backend.second;
                return setupCameraParameters();
            } catch (const std::exception& e) {
                ROS_WARN("Exception while opening USB camera with %s: %s",
                         backend.second.c_str(), e.what());
            }
        }

        ROS_ERROR("Failed to open USB camera /dev/video%d", device_id_);
        return false;
    }

    bool read(cv::Mat& frame) override {
        if (!cap_.isOpened()) {
            ROS_ERROR_THROTTLE(1.0, "USB camera is not opened");
            return false;
        }

        if (!cap_.read(frame) || frame.empty()) {
            ROS_WARN_THROTTLE(2.0, "Failed to read frame from USB camera");
            return false;
        }

        if (frame.cols != width_ || frame.rows != height_) {
            ROS_WARN_ONCE("Actual USB frame size differs from configured size: %dx%d -> %dx%d",
                          width_, height_, frame.cols, frame.rows);
            width_ = frame.cols;
            height_ = frame.rows;
        }
        return true;
    }

    void close() override {
        if (cap_.isOpened()) {
            cap_.release();
            ROS_INFO("USB camera closed");
        }
    }

    void getResolution(int& out_width, int& out_height) const override {
        out_width = width_;
        out_height = height_;
    }

    std::string getInfo() const override {
        std::stringstream ss;
        ss << "USB Camera /dev/video" << device_id_
           << " (" << width_ << "x" << height_ << "@" << fps_ << "fps";
        if (!backend_name_.empty()) {
            ss << ", backend=" << backend_name_;
        }
        ss << ")";
        return ss.str();
    }

private:
    bool setupCameraParameters() {
        if (!cap_.isOpened()) {
            return false;
        }

        cap_.set(cv::CAP_PROP_BUFFERSIZE, 1);
        if (!cap_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'))) {
            cap_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('Y', 'U', 'Y', 'V'));
        }
        cap_.set(cv::CAP_PROP_FRAME_WIDTH, width_);
        cap_.set(cv::CAP_PROP_FRAME_HEIGHT, height_);
        cap_.set(cv::CAP_PROP_FPS, fps_);

        usleep(500000);
        cv::Mat warmup;
        for (int i = 0; i < 5; ++i) {
            cap_ >> warmup;
            usleep(50000);
        }

        const int actual_width = static_cast<int>(cap_.get(cv::CAP_PROP_FRAME_WIDTH));
        const int actual_height = static_cast<int>(cap_.get(cv::CAP_PROP_FRAME_HEIGHT));
        const double actual_fps = cap_.get(cv::CAP_PROP_FPS);
        if (actual_width <= 0 || actual_height <= 0) {
            ROS_ERROR("Failed to obtain valid USB camera resolution");
            return false;
        }

        width_ = actual_width;
        height_ = actual_height;
        ROS_INFO("USB camera configured: %dx%d @ %.1f fps", width_, height_, actual_fps);
        return true;
    }

    cv::VideoCapture cap_;
    std::string source_;
    int width_ = 0;
    int height_ = 0;
    int fps_ = 0;
    int device_id_ = -1;
    std::string backend_name_;
};

class RosTopicCamera : public Camera {
public:
    RosTopicCamera(const std::string& source, int width, int height, int fps)
        : requested_source_(source),
          topic_(ParseRosTopicFromSource(source)),
          width_(width),
          height_(height),
          fps_(fps),
          nh_(),
          image_transport_(nh_) {}

    CameraType getType() const override {
        return CameraType::ROS_TOPIC;
    }

    bool open() override {
        if (topic_.empty()) {
            if (private_nh_.getParam("parameters/camera_topic", topic_)) {
                ROS_INFO("Loaded ROS camera topic from private parameter: %s", topic_.c_str());
            } else if (nh_.getParam("parameters/camera_topic", topic_)) {
                ROS_INFO("Loaded ROS camera topic from global parameter: %s", topic_.c_str());
            } else if (private_nh_.getParam("camera_topic", topic_)) {
                ROS_INFO("Loaded ROS camera topic from private camera_topic parameter: %s", topic_.c_str());
            } else if (nh_.getParam("camera_topic", topic_)) {
                ROS_INFO("Loaded ROS camera topic from global camera_topic parameter: %s", topic_.c_str());
            } else {
                topic_ = "/camera/image_raw";
                ROS_WARN("ROS camera topic parameter not found, falling back to default topic: %s",
                         topic_.c_str());
            }
        }
        if (topic_.empty()) {
            ROS_ERROR("ROS camera topic is empty");
            return false;
        }

        ROS_INFO("Subscribing to ROS image topic: %s", topic_.c_str());
        subscriber_ = image_transport_.subscribe(topic_, 1, &RosTopicCamera::ImageCallback, this);

        const ros::Time start = ros::Time::now();
        std::unique_lock<std::mutex> lock(frame_mutex_);
        const auto wait_timeout = std::chrono::milliseconds(3000);
        const bool got_frame = frame_ready_cv_.wait_for(
            lock,
            wait_timeout,
            [this]() { return frame_ready_; });
        if (!got_frame) {
            ROS_WARN("No image received from ROS topic %s within 3 seconds; continuing and retrying on read()", topic_.c_str());
        }
        return true;
    }

    bool read(cv::Mat& frame) override {
        std::lock_guard<std::mutex> lock(frame_mutex_);
        if (!frame_ready_ || latest_frame_.empty()) {
            ROS_WARN_THROTTLE(2.0, "No frame available yet from ROS topic %s", topic_.c_str());
            return false;
        }

        latest_frame_.copyTo(frame);
        return !frame.empty();
    }

    void close() override {
        subscriber_.shutdown();
        std::lock_guard<std::mutex> lock(frame_mutex_);
        latest_frame_.release();
        frame_ready_ = false;
    }

    void getResolution(int& out_width, int& out_height) const override {
        std::lock_guard<std::mutex> lock(frame_mutex_);
        out_width = width_;
        out_height = height_;
    }

    std::string getInfo() const override {
        std::stringstream ss;
        ss << "ROS Topic Camera (" << topic_ << ", "
           << width_ << "x" << height_ << "@" << fps_ << "fps requested)";
        return ss.str();
    }

private:
    void ImageCallback(const sensor_msgs::ImageConstPtr& msg) {
        cv::Mat converted_frame;
        try {
            const cv_bridge::CvImageConstPtr cv_ptr =
                cv_bridge::toCvShare(msg, msg->encoding);
            if (cv_ptr->image.empty()) {
                return;
            }

            if (msg->encoding == sensor_msgs::image_encodings::BGR8) {
                converted_frame = cv_ptr->image;
            } else if (msg->encoding == sensor_msgs::image_encodings::RGB8) {
                cv::cvtColor(cv_ptr->image, converted_frame, cv::COLOR_RGB2BGR);
            } else if (msg->encoding == sensor_msgs::image_encodings::BGRA8) {
                cv::cvtColor(cv_ptr->image, converted_frame, cv::COLOR_BGRA2BGR);
            } else if (msg->encoding == sensor_msgs::image_encodings::RGBA8) {
                cv::cvtColor(cv_ptr->image, converted_frame, cv::COLOR_RGBA2BGR);
            } else if (msg->encoding == sensor_msgs::image_encodings::MONO8) {
                cv::cvtColor(cv_ptr->image, converted_frame, cv::COLOR_GRAY2BGR);
            } else {
                const cv_bridge::CvImageConstPtr bgr_ptr =
                    cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::BGR8);
                converted_frame = bgr_ptr->image;
            }
        } catch (const cv_bridge::Exception& e) {
            ROS_ERROR_THROTTLE(1.0, "Failed to convert ROS image on %s: %s", topic_.c_str(), e.what());
            return;
        }

        {
            std::lock_guard<std::mutex> lock(frame_mutex_);
            converted_frame.copyTo(latest_frame_);
            width_ = latest_frame_.cols;
            height_ = latest_frame_.rows;
            frame_ready_ = !latest_frame_.empty();
        }
        frame_ready_cv_.notify_all();
    }

    std::string requested_source_;
    std::string topic_;
    mutable std::mutex frame_mutex_;
    std::condition_variable frame_ready_cv_;
    cv::Mat latest_frame_;
    int width_ = 0;
    int height_ = 0;
    int fps_ = 0;
    bool frame_ready_ = false;
    ros::NodeHandle nh_;
    ros::NodeHandle private_nh_{"~"};
    image_transport::ImageTransport image_transport_;
    image_transport::Subscriber subscriber_;
};

class UnavailableRealSenseCamera : public Camera {
public:
    CameraType getType() const override {
        return CameraType::REALSENSE;
    }

    bool open() override {
        ROS_ERROR("RealSense support was not built. Install librealsense2 and rebuild, or use a USB camera source.");
        return false;
    }

    bool read(cv::Mat& frame) override {
        frame.release();
        return false;
    }

    void close() override {}

    std::string getInfo() const override {
        return "RealSense unavailable (SDK not found at build time)";
    }
};

#ifdef HAVE_REALSENSE2
class RealSenseCamera : public Camera {
public:
    RealSenseCamera(int width, int height, int fps)
        : width_(width), height_(height), fps_(fps) {}

    ~RealSenseCamera() override {
        close();
    }

    CameraType getType() const override {
        return CameraType::REALSENSE;
    }

    bool open() override {
        try {
            config_.enable_stream(RS2_STREAM_COLOR, width_, height_, RS2_FORMAT_BGR8, fps_);
            try {
                pipeline_.stop();
            } catch (...) {
            }

            const rs2::pipeline_profile profile = pipeline_.start(config_);
            for (auto&& stream : profile.get_streams()) {
                if (!stream.is<rs2::video_stream_profile>()) {
                    continue;
                }
                const auto video_stream = stream.as<rs2::video_stream_profile>();
                if (video_stream.format() == RS2_FORMAT_BGR8) {
                    width_ = video_stream.width();
                    height_ = video_stream.height();
                    break;
                }
            }

            for (int i = 0; i < 5; ++i) {
                pipeline_.wait_for_frames();
            }

            initialized_ = true;
            ROS_INFO("RealSense camera initialized: %dx%d @ %d fps", width_, height_, fps_);
            return true;
        } catch (const rs2::error& e) {
            ROS_ERROR("RealSense error: %s", e.what());
            return false;
        } catch (const std::exception& e) {
            ROS_ERROR("Failed to open RealSense camera: %s", e.what());
            return false;
        }
    }

    bool read(cv::Mat& frame) override {
        if (!initialized_) {
            ROS_ERROR_THROTTLE(1.0, "RealSense camera is not initialized");
            return false;
        }

        try {
            const rs2::frameset frameset = pipeline_.wait_for_frames();
            const rs2::video_frame color_frame = frameset.get_color_frame();
            if (!color_frame) {
                ROS_WARN_THROTTLE(1.0, "Failed to get RealSense color frame");
                return false;
            }

            const int frame_width = color_frame.get_width();
            const int frame_height = color_frame.get_height();
            if (frame_width != width_ || frame_height != height_) {
                ROS_WARN_ONCE("Actual RealSense frame size differs from configured size: %dx%d -> %dx%d",
                              width_, height_, frame_width, frame_height);
                width_ = frame_width;
                height_ = frame_height;
            }

            cv::Mat temp(cv::Size(frame_width, frame_height), CV_8UC3,
                         const_cast<void*>(color_frame.get_data()), cv::Mat::AUTO_STEP);
            temp.copyTo(frame);
            return !frame.empty();
        } catch (const rs2::error& e) {
            ROS_ERROR_THROTTLE(1.0, "RealSense read error: %s", e.what());
            return false;
        } catch (const std::exception& e) {
            ROS_ERROR_THROTTLE(1.0, "RealSense exception while reading frame: %s", e.what());
            return false;
        }
    }

    void close() override {
        if (!initialized_) {
            return;
        }
        try {
            pipeline_.stop();
        } catch (const rs2::error& e) {
            ROS_ERROR("Error while closing RealSense camera: %s", e.what());
        }
        initialized_ = false;
    }

    void getResolution(int& out_width, int& out_height) const override {
        out_width = width_;
        out_height = height_;
    }

    std::string getInfo() const override {
        std::stringstream ss;
        ss << "RealSense Camera (" << width_ << "x" << height_ << "@" << fps_ << "fps)";
        return ss.str();
    }

private:
    rs2::pipeline pipeline_;
    rs2::config config_;
    int width_ = 0;
    int height_ = 0;
    int fps_ = 0;
    bool initialized_ = false;
};
#endif

std::unique_ptr<Camera> CreateRealSenseCamera(int width, int height, int fps) {
#ifdef HAVE_REALSENSE2
    ROS_INFO("Creating RealSense camera instance. Requested resolution: %dx%d", width, height);
    return std::make_unique<RealSenseCamera>(width, height, fps);
#else
    (void)width;
    (void)height;
    (void)fps;
    ROS_WARN("RealSense SDK was not found during build. Falling back to an unavailable RealSense stub.");
    return std::make_unique<UnavailableRealSenseCamera>();
#endif
}

}  // namespace

std::vector<int> getAvailableCameraDevices() {
    std::vector<int> available_devices;
    for (int i = 0; i < 10; ++i) {
        const std::string device_path = "/dev/video" + std::to_string(i);
        if (access(device_path.c_str(), F_OK) != 0) {
            continue;
        }

        cv::VideoCapture probe;
        if (probe.open(i, cv::CAP_V4L2) || probe.open(i, cv::CAP_ANY)) {
            available_devices.push_back(i);
            probe.release();
        }
    }
    return available_devices;
}

std::pair<CameraType, int> parseCameraSource(const std::string& source) {
    const std::string lower_source = ToLowerCopy(source);

    if (lower_source == "realsense" || lower_source == "rs" || lower_source == "intel") {
        return std::make_pair(CameraType::REALSENSE, -1);
    }
    if (lower_source == "ros" ||
        lower_source == "topic" ||
        lower_source.rfind("ros:", 0) == 0 ||
        lower_source.rfind("topic:", 0) == 0) {
        return std::make_pair(CameraType::ROS_TOPIC, -1);
    }

    const int device_id = parseDeviceSource(source);
    if (device_id >= 0) {
        return std::make_pair(CameraType::USB, device_id);
    }

    ROS_WARN("Failed to parse camera source '%s', defaulting to USB device 0", source.c_str());
    return std::make_pair(CameraType::USB, 0);
}

int parseDeviceSource(const std::string& source) {
    try {
        if (source.find_first_not_of("0123456789") == std::string::npos) {
            return std::stoi(source);
        }
        if (source.rfind("/dev/video", 0) == 0) {
            const std::string suffix = source.substr(10);
            if (!suffix.empty() && suffix.find_first_not_of("0123456789") == std::string::npos) {
                return std::stoi(suffix);
            }
        }

        const size_t pos = source.find_last_not_of("0123456789");
        if (pos != std::string::npos && pos < source.length() - 1) {
            return std::stoi(source.substr(pos + 1));
        }
    } catch (const std::exception& e) {
        ROS_ERROR("Failed to parse camera source '%s': %s", source.c_str(), e.what());
    }
    return -1;
}

std::unique_ptr<Camera> createCamera(const std::string& camera_source,
                                     int width,
                                     int height,
                                     int fps) {
    const auto [camera_type, device_id] = parseCameraSource(camera_source);
    (void)device_id;

    if (camera_type == CameraType::REALSENSE) {
        return CreateRealSenseCamera(width, height, fps);
    }
    if (camera_type == CameraType::ROS_TOPIC) {
        ROS_INFO("Creating ROS topic camera instance. Source: %s", camera_source.c_str());
        return std::make_unique<RosTopicCamera>(camera_source, width, height, fps);
    }

    ROS_INFO("Creating USB camera instance. Source: %s, requested resolution: %dx%d",
             camera_source.c_str(), width, height);
    return std::make_unique<USBCamera>(camera_source, width, height, fps);
}

std::unique_ptr<Camera> createCamera(const std::string& camera_type,
                                     const std::string& source,
                                     int width,
                                     int height,
                                     int fps) {
    std::string lower_type = camera_type;
    std::transform(lower_type.begin(), lower_type.end(), lower_type.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

    if (lower_type == "realsense") {
        return CreateRealSenseCamera(width, height, fps);
    }
    if (lower_type == "ros" || lower_type == "topic") {
        return std::make_unique<RosTopicCamera>(source.empty() ? lower_type : source, width, height, fps);
    }
    return std::make_unique<USBCamera>(source, width, height, fps);
}
