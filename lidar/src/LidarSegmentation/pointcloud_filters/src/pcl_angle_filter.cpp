#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/PCLPointCloud2.h>
#include <pcl/point_cloud.h>
#include <pcl/common/io.h>
#include <cmath>

class PCLAngleFilterNode : public rclcpp::Node
{
public:
  PCLAngleFilterNode() : Node("pcl_angle_filter_node")
  {
    this->declare_parameter<std::string>("input_pointcloud_topic", "/lidar/points");
    this->declare_parameter<std::string>("output_pointcloud_topic", "/lidar/points_filtered");
    this->declare_parameter<double>("min_angle", -2.3);
    this->declare_parameter<double>("max_angle", 2.3);
    this->declare_parameter<bool>("negative", false);

    input_pointcloud_topic_ = this->get_parameter("input_pointcloud_topic").as_string();
    output_pointcloud_topic_ = this->get_parameter("output_pointcloud_topic").as_string();
    min_angle_ = this->get_parameter("min_angle").as_double();
    max_angle_ = this->get_parameter("max_angle").as_double();
    negative_ = this->get_parameter("negative").as_bool();

    sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      input_pointcloud_topic_, 10,
      std::bind(&PCLAngleFilterNode::cloud_callback, this, std::placeholders::_1));

    pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(output_pointcloud_topic_, 10);

    RCLCPP_INFO(this->get_logger(), 
                "Angle-based filter started: keeping points between %.2f and %.2f radians",
                min_angle_, max_angle_);
  }

private:
  void cloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    pcl::PCLPointCloud2::Ptr cloud_in(new pcl::PCLPointCloud2());

    // Convert ROS2 msg -> PCL
    pcl_conversions::toPCL(*msg, *cloud_in);

    // Convert to templated cloud for angle computation
    pcl::PointCloud<pcl::PointXYZ>::Ptr xyz_cloud(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::fromPCLPointCloud2(*cloud_in, *xyz_cloud);

    std::vector<int> indices_to_keep;
    indices_to_keep.reserve(xyz_cloud->points.size());

    for (size_t i = 0; i < xyz_cloud->points.size(); ++i)
    {
      const auto &pt = xyz_cloud->points[i];
      double angle = std::atan2(pt.y, pt.x);

      bool in_range = (angle >= min_angle_ && angle <= max_angle_);
      if (negative_)
        in_range = !in_range;

      if (in_range)
        indices_to_keep.push_back(static_cast<int>(i));
    }

    // Use pcl::copyPointCloud to keep all fields and metadata
    pcl::PCLPointCloud2::Ptr temp_filtered(new pcl::PCLPointCloud2());
    pcl::copyPointCloud(*cloud_in, indices_to_keep, *temp_filtered);

    // Convert back to ROS2
    sensor_msgs::msg::PointCloud2 output;
    pcl_conversions::fromPCL(*temp_filtered, output);
    output.header = msg->header;

    pub_->publish(output);
  }

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  std::string input_pointcloud_topic_, output_pointcloud_topic_;
  double min_angle_, max_angle_;
  bool negative_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PCLAngleFilterNode>());
  rclcpp::shutdown();
  return 0;
}

