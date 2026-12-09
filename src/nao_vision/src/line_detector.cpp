#include <cmath>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Vector3.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "opencv2/opencv.hpp"

class LineDetector : public rclcpp::Node {
public:
    LineDetector() : Node("line_detector") {
        RCLCPP_INFO(this->get_logger(), "Line detector Node has been started.");

        this->declare_parameter<std::string>("ground_frame", "ground");
        this->declare_parameter<double>("max_distance", 10.8);
        this->declare_parameter<bool>("show_ui", false);
        ground_frame_ = this->get_parameter("ground_frame").as_string();
        max_distance_ = this->get_parameter("max_distance").as_double();
        show_ui_ = this->get_parameter("show_ui").as_bool();

        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        cloud_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/vision/lines", 10);

        camera_bottom_subscriber_ = this->create_subscription<sensor_msgs::msg::CompressedImage>(
            "/camera/bottom/image_raw/compressed", rclcpp::SensorDataQoS(),
            [this](sensor_msgs::msg::CompressedImage::ConstSharedPtr msg) {
                imageCallback(msg, "bottom");
            });
        camera_bottom_info_subscriber_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
            "/camera/bottom/camera_info", rclcpp::SensorDataQoS(),
            [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
                cameraInfoCallback(msg, "bottom");
            });

        camera_top_subscriber_ = this->create_subscription<sensor_msgs::msg::CompressedImage>(
            "/camera/top/image_raw/compressed", rclcpp::SensorDataQoS(),
            [this](sensor_msgs::msg::CompressedImage::ConstSharedPtr msg) {
                imageCallback(msg, "top");
            });
        camera_top_info_subscriber_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
            "/camera/top/camera_info", rclcpp::SensorDataQoS(),
            [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
                cameraInfoCallback(msg, "top");
            });

        if (show_ui_) setupCalibrationUI();
    }

private:
    int h_min_ = 54, h_max_ = 66;
    int s_min_ = 102, s_max_ = 255;
    int v_min_ = 0, v_max_ = 255;
    int min_contrast_ = 32;
    int width_scale_ = 100;

    std::string ground_frame_;
    double max_distance_;
    bool show_ui_;

    cv::Mat last_hsv_;
    const std::string CALIB_WIN = "Calibracion";

    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    void setupCalibrationUI() {
        cv::namedWindow(CALIB_WIN, cv::WINDOW_NORMAL);
        cv::resizeWindow(CALIB_WIN, 500, 400);

        cv::createTrackbar("H min", CALIB_WIN, &h_min_, 179);
        cv::createTrackbar("H max", CALIB_WIN, &h_max_, 179);
        cv::createTrackbar("S min", CALIB_WIN, &s_min_, 255);
        cv::createTrackbar("S max", CALIB_WIN, &s_max_, 255);
        cv::createTrackbar("V min", CALIB_WIN, &v_min_, 255);
        cv::createTrackbar("V max", CALIB_WIN, &v_max_, 255);
        cv::createTrackbar("Contraste", CALIB_WIN, &min_contrast_, 100);
        cv::createTrackbar("Ancho %", CALIB_WIN, &width_scale_, 300);
    }

    static void onMouse(int event, int x, int y, int, void* userdata) {
        if (event != cv::EVENT_LBUTTONDOWN) return;
        auto* self = static_cast<LineDetector*>(userdata);
        if (self->last_hsv_.empty()) return;
        if (x < 0 || y < 0 || x >= self->last_hsv_.cols || y >= self->last_hsv_.rows) return;
        cv::Vec3b p = self->last_hsv_.at<cv::Vec3b>(y, x);
        RCLCPP_INFO(self->get_logger(), "Pixel (%d,%d) HSV = H:%d S:%d V:%d", x, y, p[0], p[1], p[2]);
    }

    void printParams() {
        RCLCPP_INFO(get_logger(),
            "cv::inRange(hsv, cv::Scalar(%d, %d, %d), cv::Scalar(%d, %d, %d), green);  contraste=%d ancho=%d%%",
            h_min_, s_min_, v_min_, h_max_, s_max_, v_max_, min_contrast_, width_scale_);
    }

    int maxWidthAt(int y, int rows) {
        return 4 + static_cast<int>(18.0 * y / rows);
    }

    int minWidthAt(int y, int rows) {
        return std::max(1, static_cast<int>(1 + 3.0 * y / rows));
    }

    cv::Mat getGreenMask(const cv::Mat& image) {
        cv::Mat hsv, green;
        cv::cvtColor(image, hsv, cv::COLOR_BGR2HSV);
        last_hsv_ = hsv;
        cv::inRange(hsv, cv::Scalar(h_min_, s_min_, v_min_),
                    cv::Scalar(h_max_, s_max_, v_max_), green);
        return green;
    }

    void scanDirection(const cv::Mat& green, const cv::Mat& gray, bool transposed,
                       int imageRows, int step, std::vector<cv::Point2f>& out) {
        const int margin = 3;
        const int minContrast = min_contrast_;
        const double scale = width_scale_ / 100.0;

        for (int j = 0; j < green.cols; j += step) {
            int start = -1;
            for (int i = 1; i < green.rows; ++i) {
                bool prevGreen = green.at<uchar>(i - 1, j) > 0;
                bool isGreen = green.at<uchar>(i, j) > 0;

                if (prevGreen && !isGreen) {
                    start = i;
                } else if (!prevGreen && isGreen && start >= 0) {
                    int width = i - start;
                    int imgY = transposed ? j : (start + i) / 2;

                    double minW = minWidthAt(imgY, imageRows) * scale;
                    double maxW = maxWidthAt(imgY, imageRows) * scale;

                    if (width >= minW && width <= maxW) {
                        double inside = 0, outside = 0;
                        int nOut = 0;
                        for (int k = start; k < i; ++k) inside += gray.at<uchar>(k, j);
                        inside /= width;
                        for (int k = 1; k <= margin; ++k) {
                            if (start - k >= 0) {
                                outside += gray.at<uchar>(start - k, j);
                                ++nOut;
                            }
                            if (i + k - 1 < gray.rows) {
                                outside += gray.at<uchar>(i + k - 1, j);
                                ++nOut;
                            }
                        }
                        if (nOut > 0) outside /= nOut;

                        if (inside - outside >= minContrast) {
                            float c = (start + i - 1) / 2.0f;
                            out.emplace_back(transposed ? c : static_cast<float>(j),
                                             transposed ? static_cast<float>(j) : c);
                        }
                    }
                    start = -1;
                }
            }
        }
    }

    std::vector<cv::Point2f> scanLines(const cv::Mat& green, const cv::Mat& gray) {
        std::vector<cv::Point2f> points;
        const int step = 4;

        scanDirection(green, gray, false, green.rows, step, points);

        cv::Mat greenT, grayT;
        cv::transpose(green, greenT);
        cv::transpose(gray, grayT);
        scanDirection(greenT, grayT, true, green.rows, step, points);

        return points;
    }

    bool lookupCameraToGround(const std::string& optical_frame, const rclcpp::Time& stamp,
                              geometry_msgs::msg::TransformStamped& T) {
        try {
            T = tf_buffer_->lookupTransform(ground_frame_, optical_frame, stamp,
                                            rclcpp::Duration::from_seconds(0.05));
            return true;
        } catch (const tf2::TransformException&) {
        }
        try {
            T = tf_buffer_->lookupTransform(ground_frame_, optical_frame, tf2::TimePointZero);
            return true;
        } catch (const tf2::TransformException& e) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "TF %s -> %s: %s",
                                 optical_frame.c_str(), ground_frame_.c_str(), e.what());
            return false;
        }
    }

    std::vector<cv::Point2f> projectToGround(const std::vector<cv::Point2f>& pixels,
                                             const sensor_msgs::msg::CameraInfo& info,
                                             const geometry_msgs::msg::TransformStamped& T) {
        std::vector<cv::Point2f> ground;
        ground.reserve(pixels.size());

        const double fx = info.k[0], cx = info.k[2], fy = info.k[4], cy = info.k[5];
        if (fx <= 0.0 || fy <= 0.0) return ground;

        tf2::Quaternion q;
        tf2::fromMsg(T.transform.rotation, q);
        const tf2::Vector3 origin(T.transform.translation.x,
                                  T.transform.translation.y,
                                  T.transform.translation.z);
        if (origin.z() <= 0.0) return ground;

        for (const auto& p : pixels) {
            tf2::Vector3 d_cam((p.x - cx) / fx, (p.y - cy) / fy, 1.0);
            tf2::Vector3 d = tf2::quatRotate(q, d_cam);
            if (d.z() >= -1e-6) continue;

            double t = -origin.z() / d.z();
            double x = origin.x() + t * d.x();
            double y = origin.y() + t * d.y();

            if (std::hypot(x - origin.x(), y - origin.y()) > max_distance_) continue;

            ground.emplace_back(static_cast<float>(x), static_cast<float>(y));
        }
        return ground;
    }

    void publishCloud(const std::vector<cv::Point2f>& pts, const rclcpp::Time& stamp) {
        sensor_msgs::msg::PointCloud2 cloud;
        cloud.header.stamp = stamp;
        cloud.header.frame_id = ground_frame_;

        sensor_msgs::PointCloud2Modifier modifier(cloud);
        modifier.setPointCloud2FieldsByString(1, "xyz");
        modifier.resize(pts.size());

        sensor_msgs::PointCloud2Iterator<float> it_x(cloud, "x");
        sensor_msgs::PointCloud2Iterator<float> it_y(cloud, "y");
        sensor_msgs::PointCloud2Iterator<float> it_z(cloud, "z");
        for (const auto& p : pts) {
            *it_x = p.x;
            *it_y = p.y;
            *it_z = 0.0f;
            ++it_x;
            ++it_y;
            ++it_z;
        }

        cloud_publisher_->publish(cloud);
    }

    void imageCallback(const sensor_msgs::msg::CompressedImage::ConstSharedPtr msg, const std::string& camera) {
        cv::Mat image = cv::imdecode(cv::Mat(msg->data), cv::IMREAD_COLOR);
        if (image.empty()) return;

        cv::Mat blurred, gray;
        cv::GaussianBlur(image, blurred, cv::Size(3, 3), 0);
        cv::cvtColor(blurred, gray, cv::COLOR_BGR2GRAY);

        cv::Mat green = getGreenMask(blurred);
        cv::Mat k = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(3, 3));
        cv::morphologyEx(green, green, cv::MORPH_CLOSE, k);

        std::vector<cv::Point2f> points = scanLines(green, gray);

        const auto info = (camera == "bottom") ? camera_bottom_info_ : camera_top_info_;
        const std::string optical_frame = (camera == "bottom") ? "CameraBottom_optical_frame"
                                                                : "CameraTop_optical_frame";
        if (info) {
            geometry_msgs::msg::TransformStamped T;
            if (lookupCameraToGround(optical_frame, rclcpp::Time(msg->header.stamp), T)) {
                std::vector<cv::Point2f> ground = projectToGround(points, *info, T);
                publishCloud(ground, rclcpp::Time(msg->header.stamp));
            }
        }

        if (show_ui_) {
            cv::Mat debug = image.clone();
            cv::Mat overlay(image.size(), CV_8UC3, cv::Scalar(0, 255, 0));
            overlay.copyTo(debug, green);
            cv::addWeighted(debug, 0.4, image, 0.6, 0, debug);
            for (const auto& p : points) cv::circle(debug, p, 1, cv::Scalar(0, 0, 255), -1);

            std::string win = "Debug " + camera;
            cv::imshow(win, debug);
            cv::setMouseCallback(win, &LineDetector::onMouse, this);
            cv::imshow("Verde " + camera, green);

            int key = cv::waitKey(1);
            if (key == 'p') printParams();
        }
    }

    void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg, const std::string& camera) {
        if (camera == "bottom") {
            camera_bottom_info_ = msg;
        } else if (camera == "top") {
            camera_top_info_ = msg;
        }
    }

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_publisher_;
    rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr camera_bottom_subscriber_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_bottom_info_subscriber_;
    rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr camera_top_subscriber_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_top_info_subscriber_;
    sensor_msgs::msg::CameraInfo::ConstSharedPtr camera_bottom_info_;
    sensor_msgs::msg::CameraInfo::ConstSharedPtr camera_top_info_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LineDetector>());
    rclcpp::shutdown();
    return 0;
}