#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <yolo_msgs/msg/detection_array.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>

#include <vector>

class MaskPublisher : public rclcpp::Node
{
public:
  MaskPublisher() : Node("mask_publisher")
  {
    sub_ = this->create_subscription<yolo_msgs::msg::DetectionArray>(
      "/yolo/detections",
      rclcpp::QoS(1),
      std::bind(&MaskPublisher::detectionsCb, this, std::placeholders::_1));

    pub_ = this->create_publisher<sensor_msgs::msg::Image>(
      "/yolo/mask_image", rclcpp::QoS(1));

    RCLCPP_INFO(this->get_logger(), "Mask publisher node started");
  }

private:
  void detectionsCb(const yolo_msgs::msg::DetectionArray::SharedPtr msg)
  {
    if (msg->detections.empty()) {
      return;
    }

    // Use first detection's mask metadata for dimensions
    const auto & first_mask = msg->detections[0].mask;
    int h = first_mask.height;  // 540
    int w = first_mask.width;   // 960

    // Accumulate mask across all detections
    cv::Mat combined = cv::Mat::zeros(h, w, CV_8UC1);

    for (const auto & det : msg->detections) {
      const auto & points = det.mask.data;
      if (points.empty()) {
        continue;
      }

      std::vector<cv::Point> contour;
      contour.reserve(points.size());
      for (const auto & p : points) {
        contour.emplace_back(static_cast<int>(p.x), static_cast<int>(p.y));
      }

      std::vector<std::vector<cv::Point>> contours{contour};
      cv::fillPoly(combined, contours, cv::Scalar(255));
    }

    auto img_msg = cv_bridge::CvImage(
      msg->header, "mono8", combined).toImageMsg();

    pub_->publish(*img_msg);
  }

  rclcpp::Subscription<yolo_msgs::msg::DetectionArray>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MaskPublisher>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
