#include <atomic>
#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>

#include <opencv2/opencv.hpp>

using Image = sensor_msgs::msg::Image;
using CompressedImage = sensor_msgs::msg::CompressedImage;
using CameraInfo = sensor_msgs::msg::CameraInfo;

class CameraTopNode : public rclcpp::Node
{
public:
    CameraTopNode() : Node("camera_top_node")
    {
        auto device = declare_parameter<std::string>("device", "/dev/video-top");
        auto width  = declare_parameter<int>("width", 640);
        auto height = declare_parameter<int>("height", 480);
        auto fps    = declare_parameter<double>("fps", 30.0);
        auto fourcc = declare_parameter<std::string>("fourcc", "");

        frame_id_ = declare_parameter<std::string>(
            "frame_id", "CameraTop_optical_frame");

        publish_raw_ = declare_parameter<bool>("publish_raw", false);
        publish_compressed_ = declare_parameter<bool>("publish_compressed", true);

        jpeg_quality_ = declare_parameter<int>("jpeg_quality", 80);
        rotate_180_ = declare_parameter<bool>("rotate_180", true);

        fx_ = declare_parameter<double>("camera.fx", 500.0);
        fy_ = declare_parameter<double>("camera.fy", 500.0);
        cx_ = declare_parameter<double>("camera.cx", width / 2.0);
        cy_ = declare_parameter<double>("camera.cy", height / 2.0);

        distortion_ = declare_parameter<std::vector<double>>(
            "camera.distortion", {0.0, 0.0, 0.0, 0.0, 0.0});

        cap_.open(device, cv::CAP_V4L2);

        if (!cap_.isOpened()) {
            RCLCPP_FATAL(get_logger(), "No pude abrir %s", device.c_str());
            throw std::runtime_error("camera open failed");
        }

        if (fourcc.size() == 4) {
            cap_.set(cv::CAP_PROP_FOURCC,
                cv::VideoWriter::fourcc(
                    fourcc[0], fourcc[1], fourcc[2], fourcc[3]));
        }

        cap_.set(cv::CAP_PROP_FRAME_WIDTH, width);
        cap_.set(cv::CAP_PROP_FRAME_HEIGHT, height);
        cap_.set(cv::CAP_PROP_FPS, fps);
        cap_.set(cv::CAP_PROP_BUFFERSIZE, 1);

        RCLCPP_INFO(
            get_logger(),
            "Camara superior: %s, %.0fx%.0f @ %.1f fps",
            device.c_str(),
            cap_.get(cv::CAP_PROP_FRAME_WIDTH),
            cap_.get(cv::CAP_PROP_FRAME_HEIGHT),
            cap_.get(cv::CAP_PROP_FPS));

        auto qos = rclcpp::QoS(rclcpp::KeepLast(5)).reliable();

        if (publish_raw_) {
            raw_pub_ = create_publisher<Image>(
                "/camera/top/image_raw", qos);
        }

        if (publish_compressed_) {
            comp_pub_ = create_publisher<CompressedImage>(
                "/camera/top/image_raw/compressed", qos);
        }

        info_pub_ = create_publisher<CameraInfo>(
            "/camera/top/camera_info", qos);

        running_ = true;
        thread_ = std::thread(&CameraTopNode::capture_loop, this);
    }

    ~CameraTopNode() override
    {
        running_ = false;

        if (thread_.joinable()) {
            thread_.join();
        }

        cap_.release();
    }

private:

    CameraInfo make_camera_info(
        const rclcpp::Time& stamp,
        int width,
        int height)
    {
        CameraInfo info;

        info.header.stamp = stamp;
        info.header.frame_id = frame_id_;

        info.width = width;
        info.height = height;

        info.distortion_model = "plumb_bob";
        info.d = distortion_;

        info.k = {
            fx_, 0.0, cx_,
            0.0, fy_, cy_,
            0.0, 0.0, 1.0
        };

        info.r = {
            1.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            0.0, 0.0, 1.0
        };

        info.p = {
            fx_, 0.0, cx_, 0.0,
            0.0, fy_, cy_, 0.0,
            0.0, 0.0, 1.0, 0.0
        };

        return info;
    }

    void capture_loop()
    {
        cv::Mat frame;
        std::vector<uchar> buffer;

        const std::vector<int> jpeg_params = {
            cv::IMWRITE_JPEG_QUALITY,
            jpeg_quality_
        };

        while (running_ && rclcpp::ok()) {

            if (!cap_.read(frame) || frame.empty()) {

                RCLCPP_WARN_THROTTLE(
                    get_logger(), *get_clock(), 2000,
                    "No llegan frames de la camara");

                std::this_thread::sleep_for(
                    std::chrono::milliseconds(50));

                continue;
            }

            // Rotar imagen 180 grados.
            if (rotate_180_) {
                cv::rotate(frame, frame, cv::ROTATE_180);
            }

            const auto stamp = now();

            // CameraInfo.
            if (info_pub_) {
                auto info = make_camera_info(
                    stamp, frame.cols, frame.rows);

                info_pub_->publish(std::move(info));
            }

            // RAW.
            if (raw_pub_ && raw_pub_->get_subscription_count() > 0) {

                auto msg = std::make_unique<Image>();

                msg->header.stamp = stamp;
                msg->header.frame_id = frame_id_;

                msg->height = frame.rows;
                msg->width = frame.cols;

                msg->encoding = "bgr8";
                msg->is_bigendian = false;
                msg->step = frame.cols * frame.elemSize();

                if (frame.isContinuous()) {
                    msg->data.assign(
                        frame.data,
                        frame.data + msg->step * frame.rows);
                } else {
                    cv::Mat contiguous = frame.clone();

                    msg->data.assign(
                        contiguous.data,
                        contiguous.data + msg->step * frame.rows);
                }

                raw_pub_->publish(std::move(msg));
            }

            // JPEG comprimido.
            if (comp_pub_ &&
                comp_pub_->get_subscription_count() > 0) {

                if (cv::imencode(".jpg", frame, buffer, jpeg_params)) {

                    auto msg = std::make_unique<CompressedImage>();

                    msg->header.stamp = stamp;
                    msg->header.frame_id = frame_id_;

                    msg->format = "jpeg";
                    msg->data = buffer;

                    comp_pub_->publish(std::move(msg));
                }
            }
        }
    }

    cv::VideoCapture cap_;

    std::string frame_id_;

    bool publish_raw_{false};
    bool publish_compressed_{true};
    bool rotate_180_{true};

    int jpeg_quality_{80};

    double fx_{0.0};
    double fy_{0.0};
    double cx_{320.0};
    double cy_{240.0};

    std::vector<double> distortion_;

    rclcpp::Publisher<Image>::SharedPtr raw_pub_;
    rclcpp::Publisher<CompressedImage>::SharedPtr comp_pub_;
    rclcpp::Publisher<CameraInfo>::SharedPtr info_pub_;

    std::thread thread_;
    std::atomic<bool> running_{false};
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    rclcpp::spin(std::make_shared<CameraTopNode>());

    rclcpp::shutdown();

    return 0;
}