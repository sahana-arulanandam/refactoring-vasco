#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/passthrough.h>
#include <pcl/io/pcd_io.h>
#include <pcl/PCLPointCloud2.h>


class PCLFilterNode : public rclcpp::Node
{
public:
  PCLFilterNode() : Node("pcl_passthrough_filter_node")
  {

    this->declare_parameter<std::string>("input_pointcloud_topic", "/lidar/points");
    this->declare_parameter<std::string>("output_pointcloud_topic", "/lidar/points_filtered");
    this->declare_parameter<std::string>("field_name", "z");
    this->declare_parameter<double>("min", 0.0);
    this->declare_parameter<double>("max", 1.0);
    this->declare_parameter<bool>("negative", false);
    this->declare_parameter<bool>("save_pcd", false);

    input_pointcloud_topic_ = this->get_parameter("input_pointcloud_topic").as_string();
    output_pointcloud_topic_ = this->get_parameter("output_pointcloud_topic").as_string();
    field_name_ = this->get_parameter("field_name").as_string();
    min_ = this->get_parameter("min").as_double();
    max_ = this->get_parameter("max").as_double();
    negative_ = this->get_parameter("negative").as_bool();
    save_pcd_ = this->get_parameter("save_pcd").as_bool();


    sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      input_pointcloud_topic_, 10,
      std::bind(&PCLFilterNode::cloud_callback, this, std::placeholders::_1));


    pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(output_pointcloud_topic_, 10);

    RCLCPP_INFO(this->get_logger(), "PCL Filter Node started.");
    saved_ = false;
  }

private:
  void cloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    pcl::PCLPointCloud2::Ptr cloud(new pcl::PCLPointCloud2());
    pcl::PCLPointCloud2::Ptr cloud_filtered(new pcl::PCLPointCloud2());

    // Convert from ROS2 msg to PCL
    pcl_conversions::toPCL(*msg, *cloud);

    // Create the PassThrough filter object
    pcl::PassThrough<pcl::PCLPointCloud2> pass;
    pass.setInputCloud(cloud);
    pass.setFilterFieldName(field_name_);
    pass.setFilterLimits(min_, max_);
    pass.setNegative(negative_);
    pass.filter(*cloud_filtered);

    if(save_pcd_)
    {
      if (!saved_)
      {
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_xyz(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::fromPCLPointCloud2(*cloud_filtered, *cloud_xyz);
        
        std::string filename = "filtered_cloud.pcd";
        pcl::io::savePCDFileBinary(filename, *cloud_xyz);
        RCLCPP_INFO(this->get_logger(), "Saved filtered point cloud to %s", filename.c_str());
        saved_ = true;
      }
    }

    

    // Convert back to ROS2 msg
    sensor_msgs::msg::PointCloud2 output;
    pcl_conversions::fromPCL(*cloud_filtered, output);
    output.header = msg->header;

    pub_->publish(output);
  }

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  std::string input_pointcloud_topic_ , output_pointcloud_topic_ , field_name_;
  double min_ , max_ ;
  bool negative_ , save_pcd_ , saved_ ;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PCLFilterNode>());
  rclcpp::shutdown();
  return 0;
}