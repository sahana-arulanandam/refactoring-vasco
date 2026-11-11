#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/crop_box.h>
#include <pcl/PCLPointCloud2.h>

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>

class PCLCropBoxNode : public rclcpp::Node
{
public:
  PCLCropBoxNode() : Node("pcl_cropbox_filter_node")
  {
    this->declare_parameter<std::string>("input_pointcloud_topic", "/lidar/points");
    this->declare_parameter<std::string>("output_pointcloud_topic", "/lidar/points_filtered");
    this->declare_parameter<std::string>("target_frame", "base_link");
    this->declare_parameter<double>("min_x", -1.0);
    this->declare_parameter<double>("max_x", 1.0);
    this->declare_parameter<double>("min_y", -1.0);
    this->declare_parameter<double>("max_y", 1.0);
    this->declare_parameter<double>("min_z", -1.0);
    this->declare_parameter<double>("max_z", 1.0);
    this->declare_parameter<bool>("negative", false);

    input_pointcloud_topic_ = this->get_parameter("input_pointcloud_topic").as_string();
    output_pointcloud_topic_ = this->get_parameter("output_pointcloud_topic").as_string();
    target_frame_ = this->get_parameter("target_frame").as_string();
    min_x_ = this->get_parameter("min_x").as_double();
    max_x_ = this->get_parameter("max_x").as_double();
    min_y_ = this->get_parameter("min_y").as_double();
    max_y_ = this->get_parameter("max_y").as_double();
    min_z_ = this->get_parameter("min_z").as_double();
    max_z_ = this->get_parameter("max_z").as_double();
    negative_ = this->get_parameter("negative").as_bool();

    sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      input_pointcloud_topic_, 10,
      std::bind(&PCLCropBoxNode::cloud_callback, this, std::placeholders::_1));

    pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(output_pointcloud_topic_, 10);

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    RCLCPP_INFO(this->get_logger(), "PCL CropBox Filter Node started. Publishing %s", output_pointcloud_topic_.c_str());
  }

private:
  void cloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {

    sensor_msgs::msg::PointCloud2 cloud_transformed;
    if (target_frame_ != msg->header.frame_id)
    {
      try
      {
        auto transform = tf_buffer_->lookupTransform(
          target_frame_,
          msg->header.frame_id,
          msg->header.stamp,
          rclcpp::Duration::from_seconds(0.1));

        tf2::doTransform(*msg, cloud_transformed, transform);
      }
      catch (const tf2::TransformException &ex)
      {
        RCLCPP_WARN(this->get_logger(), "TF transform failed: %s", ex.what());
        return;
      }
    }
    else
      cloud_transformed = *msg;

    pcl::PCLPointCloud2::Ptr cloud(new pcl::PCLPointCloud2());
    pcl::PCLPointCloud2::Ptr cloud_filtered(new pcl::PCLPointCloud2());

    // Convert from ROS2 msg to PCL
    pcl_conversions::toPCL(cloud_transformed, *cloud);

    pcl::CropBox<pcl::PCLPointCloud2> crop;
    crop.setInputCloud(cloud);
    crop.setMin(Eigen::Vector4f(min_x_, min_y_, min_z_, 1.0));
    crop.setMax(Eigen::Vector4f(max_x_, max_y_, max_z_, 1.0));
    crop.setNegative(negative_);
    crop.filter(*cloud_filtered);

    // Convert back to ROS2 msg
    sensor_msgs::msg::PointCloud2 output;
    pcl_conversions::fromPCL(*cloud_filtered, output);
    output.header = cloud_transformed.header;

    pub_->publish(output);
  }

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  std::string input_pointcloud_topic_, output_pointcloud_topic_, target_frame_;
  double min_x_, max_x_, min_y_, max_y_, min_z_, max_z_;
  bool negative_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PCLCropBoxNode>());
  rclcpp::shutdown();
  return 0;
}
