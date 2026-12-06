#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <UnitreeCameraSDK.hpp>

class SideCamera : public rclcpp::Node
{
public:
  SideCamera() : Node("go1_side_camera")
  {
    const auto side = declare_parameter<std::string>("side", "left");
    const auto device = declare_parameter<int>("device_index", 0);
    const auto width = declare_parameter<int>("output_width", 928);
    const auto fps = declare_parameter<int>("publish_fps", 12);
    const auto quality = declare_parameter<int>("jpeg_quality", 78);
    if ((side != "left" && side != "right") || device < 0 ||
      width <= 0 || fps < 1 || fps > 30 || quality < 1 || quality > 100)
    {
      throw std::invalid_argument("Invalid side camera parameters");
    }
    frame_id_ = side + "_camera_optical_frame";
    publisher_ = create_publisher<sensor_msgs::msg::CompressedImage>(
      "/" + side + "_camera/image/compressed", rclcpp::SensorDataQoS());
    camera_ = std::make_unique<UnitreeCamera>(device);
    if (!camera_->isOpened()) {
      throw std::runtime_error("Unitree camera did not open");
    }
    camera_->setRawFrameSize(cv::Size(1856, 800));
    camera_->setRawFrameRate(30);
    camera_->startCapture();
    timer_ = create_wall_timer(
      std::chrono::milliseconds(1000 / fps), [this, width, quality]() {publish(width, quality);});
  }

  ~SideCamera() override
  {
    if (camera_) {
      camera_->stopCapture();
    }
  }

private:
  void publish(int width, int quality)
  {
    cv::Mat frame;
    std::chrono::microseconds camera_time;
    if (!camera_->getRawFrame(frame, camera_time) || frame.empty()) {
      return;
    }
    sensor_msgs::msg::CompressedImage message;
    message.header.stamp = now();
    message.header.frame_id = frame_id_;
    message.format = "bgr8; jpeg compressed bgr8";
    if (frame.cols > width) {
      const auto height = frame.rows * width / frame.cols;
      cv::resize(frame, frame, cv::Size(width, height), 0.0, 0.0, cv::INTER_AREA);
    }
    if (cv::imencode(".jpg", frame, message.data, {cv::IMWRITE_JPEG_QUALITY, quality})) {
      publisher_->publish(message);
    }
  }

  std::unique_ptr<UnitreeCamera> camera_;
  std::string frame_id_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<SideCamera>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("go1_side_camera"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
