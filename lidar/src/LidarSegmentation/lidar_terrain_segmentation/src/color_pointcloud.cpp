#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>

#include <cv_bridge/cv_bridge.h>
#include <image_geometry/pinhole_camera_model.h>

#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl_conversions/pcl_conversions.h>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>

#include <opencv2/opencv.hpp>

class ColorizePointCloudNode : public rclcpp::Node
{
public:
  ColorizePointCloudNode()
  : Node("color_pointcloud_node")
  {
    declare_parameter("input_pointcloud_topic", "/velodyne_points");
    declare_parameter("input_image_topic", "/zed/zed_node/rgb/color/rect/image");
    declare_parameter("input_camera_info_topic", "/zed/zed_node/rgb/color/rect/camera_info");
    declare_parameter("output_pointcloud_topic", "/colored_points");

    input_pointcloud_topic_ = get_parameter("input_pointcloud_topic").as_string();
    input_image_topic_ = get_parameter("input_image_topic").as_string();
    input_camera_info_topic_ = get_parameter("input_camera_info_topic").as_string();
    output_pointcloud_topic_ = get_parameter("output_pointcloud_topic").as_string();

    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_pointcloud_topic_, 10,
      std::bind(&ColorizePointCloudNode::cloudCallback, this, std::placeholders::_1));

    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      input_image_topic_, 10,
      std::bind(&ColorizePointCloudNode::imageCallback, this, std::placeholders::_1));

    cam_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      input_camera_info_topic_, 10,
      std::bind(&ColorizePointCloudNode::cameraInfoCallback, this, std::placeholders::_1));

    cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      output_pointcloud_topic_, 10);

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  }

private:
  void imageCallback(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    try {
      // Normalize ALL images to BGR, 3-channel
      if (msg->encoding == "bgra8") {
        auto cv_ptr = cv_bridge::toCvCopy(msg, "bgra8");
        cv::cvtColor(cv_ptr->image, latest_image_, cv::COLOR_BGRA2BGR);
      } else {
        latest_image_ = cv_bridge::toCvCopy(msg, "bgr8")->image;
      }
    }
    catch (const cv_bridge::Exception &e) {
      RCLCPP_ERROR(get_logger(), "cv_bridge error: %s", e.what());
    }
  }

  void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
  {
    cam_model_.fromCameraInfo(*msg);
    camera_frame_ = msg->header.frame_id;
    has_camera_info_ = true;
  }

  void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    if (!has_camera_info_ || latest_image_.empty()) {
      return;
    }

    sensor_msgs::msg::PointCloud2 cloud_cam;

    try {
      auto transform = tf_buffer_->lookupTransform(
        camera_frame_,
        msg->header.frame_id,
        msg->header.stamp,
        rclcpp::Duration::from_seconds(0.1));

      tf2::doTransform(*msg, cloud_cam, transform);
    }
    catch (const tf2::TransformException &ex) {
      RCLCPP_WARN(get_logger(), "TF failed: %s", ex.what());
      return;
    }

    pcl::PointCloud<pcl::PointXYZ> input_cloud;
    pcl::fromROSMsg(cloud_cam, input_cloud);

    pcl::PointCloud<pcl::PointXYZRGB> colored_cloud;
    colored_cloud.header = input_cloud.header;

    for (const auto &pt : input_cloud.points) {
      if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
        continue;
      }

      pcl::PointXYZRGB cpt;
      cpt.x = pt.x;
      cpt.y = pt.y;
      cpt.z = pt.z;

      bool has_color = false;

      if (pt.z > 0.0) {
        cv::Point3d xyz(pt.x, pt.y, pt.z);
        cv::Point2d uv = cam_model_.project3dToPixel(xyz);

        int u = static_cast<int>(uv.x);
        int v = static_cast<int>(uv.y);

        if (u >= 0 && v >= 0 &&
            u < latest_image_.cols &&
            v < latest_image_.rows) {

          cv::Vec3b color = latest_image_.at<cv::Vec3b>(v, u);

          // Explicit RGB packing (THIS fixes red/blue swap)
          uint32_t rgb =
            (static_cast<uint32_t>(color[2]) << 16) |  // R
            (static_cast<uint32_t>(color[1]) << 8)  |  // G
            (static_cast<uint32_t>(color[0]));         // B

          cpt.rgb = *reinterpret_cast<float*>(&rgb);
          has_color = true;
        }
      }

      if (!has_color) {
        uint32_t rgb = (255 << 16);  // fallback red
        cpt.rgb = *reinterpret_cast<float*>(&rgb);
      }

      colored_cloud.points.push_back(cpt);
    }

    sensor_msgs::msg::PointCloud2 output;
    pcl::toROSMsg(colored_cloud, output);
    output.header.stamp = msg->header.stamp;
    output.header.frame_id = camera_frame_;

    cloud_pub_->publish(output);
  }

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr cam_info_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  image_geometry::PinholeCameraModel cam_model_;
  cv::Mat latest_image_;
  std::string camera_frame_;
  bool has_camera_info_{false};

  std::string input_pointcloud_topic_ , output_pointcloud_topic_ , input_image_topic_ , input_camera_info_topic_ ;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ColorizePointCloudNode>());
  rclcpp::shutdown();
  return 0;
}
