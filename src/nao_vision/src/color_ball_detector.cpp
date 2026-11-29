#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <opencv2/opencv.hpp>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

using CompressedImage = sensor_msgs::msg::CompressedImage;
using PointStamped = geometry_msgs::msg::PointStamped;

class BallDetectorNode : public rclcpp::Node
{
public:
  BallDetectorNode() : Node("ball_detector_node")
  {
    fov_rad_       = declare_parameter<double>("fov_deg", 56.3) * M_PI / 180.0;
    ball_diameter_ = declare_parameter<double>("ball_diameter", 0.065);
    target_frame_  = declare_parameter<std::string>("target_frame", "base_link");
    sigma_a_       = declare_parameter<double>("process_accel_sigma", 2.0);
    sigma_base_    = declare_parameter<double>("meas_sigma_base", 0.01);
    sigma_dist_    = declare_parameter<double>("meas_sigma_per_m2", 0.02);
    lost_timeout_  = declare_parameter<double>("lost_timeout", 1.0);

    tf_buffer_top_      = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_top_    = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_top_);
    tf_buffer_bottom_   = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_bottom_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_bottom_);

    pub_top_      = create_publisher<PointStamped>("/vision/ball/position/top", 10);
    pub_bottom_   = create_publisher<PointStamped>("/vision/ball/position/bottom", 10);
    pub_filtered_ = create_publisher<PointStamped>("/vision/ball/position/filtered", 10);

    debug_top_ = create_publisher<CompressedImage>(
      "/vision/top/debug/compressed", rclcpp::SensorDataQoS());
    debug_bottom_ = create_publisher<CompressedImage>(
      "/vision/bottom/debug/compressed", rclcpp::SensorDataQoS());

    sub_top_ = create_subscription<CompressedImage>(
      "/camera/top/image_raw/compressed", rclcpp::SensorDataQoS(),
      [this](CompressedImage::ConstSharedPtr msg) { on_image(msg, 't'); });

    sub_bottom_ = create_subscription<CompressedImage>(
      "/camera/bottom/image_raw/compressed", rclcpp::SensorDataQoS(),
      [this](CompressedImage::ConstSharedPtr msg) { on_image(msg, 'b'); });

    RCLCPP_INFO(get_logger(), "Detector listo, leyendo imagenes comprimidas");
  }

private:
  void kf_reset(const geometry_msgs::msg::Point & p, const rclcpp::Time & t)
  {
    kf_ = cv::KalmanFilter(6, 3, 0, CV_64F);
    cv::setIdentity(kf_.transitionMatrix);

    kf_.measurementMatrix = cv::Mat::zeros(3, 6, CV_64F);
    for (int i = 0; i < 3; ++i) {
      kf_.measurementMatrix.at<double>(i, i) = 1.0;
    }

    kf_.statePost = (cv::Mat_<double>(6, 1) << p.x, p.y, p.z, 0, 0, 0);

    kf_.errorCovPost = cv::Mat::zeros(6, 6, CV_64F);
    for (int i = 0; i < 3; ++i) {
      kf_.errorCovPost.at<double>(i, i)         = 0.05 * 0.05;
      kf_.errorCovPost.at<double>(i + 3, i + 3) = 1.0;
    }

    last_t_  = t;
    kf_init_ = true;
  }

  bool kf_update(const geometry_msgs::msg::Point & p, const rclcpp::Time & t, double Z)
  {
    if (!kf_init_ || (t - last_t_).seconds() > lost_timeout_) {
      kf_reset(p, t);
      return true;
    }

    double dt = std::max(0.0, (t - last_t_).seconds());

    if (dt > 0.0) {
      for (int i = 0; i < 3; ++i) {
        kf_.transitionMatrix.at<double>(i, i + 3) = dt;
      }

      double q = sigma_a_ * sigma_a_;
      kf_.processNoiseCov = cv::Mat::zeros(6, 6, CV_64F);
      for (int i = 0; i < 3; ++i) {
        kf_.processNoiseCov.at<double>(i, i)         = q * std::pow(dt, 4) / 4.0;
        kf_.processNoiseCov.at<double>(i, i + 3)     = q * std::pow(dt, 3) / 2.0;
        kf_.processNoiseCov.at<double>(i + 3, i)     = q * std::pow(dt, 3) / 2.0;
        kf_.processNoiseCov.at<double>(i + 3, i + 3) = q * dt * dt;
      }
      kf_.predict();
      last_t_ = t;
    }

    double sigma = sigma_base_ + sigma_dist_ * Z * Z;
    cv::setIdentity(kf_.measurementNoiseCov, cv::Scalar::all(sigma * sigma));

    cv::Mat z = (cv::Mat_<double>(3, 1) << p.x, p.y, p.z);
    kf_.correct(z);
    return true;
  }

  void on_image(CompressedImage::ConstSharedPtr msg, char camera)
  {
    cv::Mat buf(1, static_cast<int>(msg->data.size()), CV_8UC1,
                const_cast<uchar *>(msg->data.data()));
    cv::Mat frame = cv::imdecode(buf, cv::IMREAD_COLOR);
    if (frame.empty()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "No pude decodificar el JPEG");
      return;
    }

    cv::Mat mask;
    cv::Vec3i det;
    bool found = detect_ball(frame, det, mask);

    if (found) {
      int w = frame.cols, h = frame.rows;
      int x = det[0] - w / 2;
      int y = det[1] - h / 2;
      int r = det[2];

      if (std::abs(x) + r < w / 2.0 && std::abs(y) + r < h / 2.0) {
        double f = (w / 2.0) / std::tan(fov_rad_ / 2.0);
        double Z = f * ball_diameter_ / (2.0 * r);
        double X = x * Z / f;
        double Y = y * Z / f;

        PointStamped p_cam;
        p_cam.header.frame_id = msg->header.frame_id;
        p_cam.header.stamp = builtin_interfaces::msg::Time();
        p_cam.point.x = X;
        p_cam.point.y = Y;
        p_cam.point.z = Z;

        auto & buffer = (camera == 'b') ? *tf_buffer_bottom_ : *tf_buffer_top_;
        auto & pub    = (camera == 'b') ? pub_bottom_ : pub_top_;

        try {
          auto p_robot = buffer.transform(p_cam, target_frame_);
          p_robot.header.stamp = msg->header.stamp;
          p_robot.header.frame_id = target_frame_;
          pub->publish(p_robot);

          rclcpp::Time t(msg->header.stamp);
          kf_update(p_robot.point, t, Z);

          PointStamped out;
          out.header.stamp    = msg->header.stamp;
          out.header.frame_id = target_frame_;
          out.point.x = kf_.statePost.at<double>(0);
          out.point.y = kf_.statePost.at<double>(1);
          out.point.z = kf_.statePost.at<double>(2);
          pub_filtered_->publish(out);
        } catch (const tf2::TransformException & ex) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "TF fallo: %s", ex.what());
        }
      }
    }

    auto & dbg = (camera == 'b') ? debug_bottom_ : debug_top_;
    if (dbg->get_subscription_count() > 0) {
      cv::Mat shown = frame.clone();
      if (found) {
        cv::circle(shown, cv::Point(det[0], det[1]), det[2], cv::Scalar(0, 255, 0), 2);
        cv::circle(shown, cv::Point(det[0], det[1]), 5, cv::Scalar(0, 0, 255), -1);
      }
      std::vector<uchar> out_buf;
      cv::imencode(".jpg", shown, out_buf, {cv::IMWRITE_JPEG_QUALITY, 70});
      CompressedImage dbg_msg;
      dbg_msg.header = msg->header;
      dbg_msg.format = "jpeg";
      dbg_msg.data = std::move(out_buf);
      dbg->publish(dbg_msg);
    }
  }

  bool detect_ball(const cv::Mat & frame, cv::Vec3i & out, cv::Mat & mask)
  {
    cv::Mat blur, hsv, m1, m2;
    cv::GaussianBlur(frame, blur, cv::Size(9, 9), 0);
    cv::cvtColor(blur, hsv, cv::COLOR_BGR2HSV);

    cv::inRange(hsv, cv::Scalar(170, 100, 90), cv::Scalar(179, 255, 255), m1);
    cv::inRange(hsv, cv::Scalar(0, 90, 90),    cv::Scalar(5, 255, 255),   m2);
    cv::bitwise_or(m1, m2, mask);

    cv::erode(mask, mask, cv::Mat(), cv::Point(-1, -1), 2);
    cv::dilate(mask, mask, cv::Mat(), cv::Point(-1, -1), 2);

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    if (contours.empty()) {
      return false;
    }

    auto biggest = std::max_element(
      contours.begin(), contours.end(),
      [](const auto & a, const auto & b) { return cv::contourArea(a) < cv::contourArea(b); });

    cv::Point2f center;
    float radius;
    cv::minEnclosingCircle(*biggest, center, radius);

    if (radius < 5.0f) {
      return false;
    }

    out = cv::Vec3i(static_cast<int>(center.x), static_cast<int>(center.y),
                    static_cast<int>(radius));
    return true;
  }

  double fov_rad_, ball_diameter_;
  std::string target_frame_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_top_, tf_buffer_bottom_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_top_, tf_listener_bottom_;

  rclcpp::Publisher<PointStamped>::SharedPtr pub_top_, pub_bottom_, pub_filtered_;
  rclcpp::Publisher<CompressedImage>::SharedPtr debug_top_, debug_bottom_;
  rclcpp::Subscription<CompressedImage>::SharedPtr sub_top_, sub_bottom_;

  cv::KalmanFilter kf_;
  bool kf_init_{false};
  rclcpp::Time last_t_{0, 0, RCL_ROS_TIME};
  double sigma_a_, sigma_base_, sigma_dist_, lost_timeout_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BallDetectorNode>());
  rclcpp::shutdown();
  return 0;
}