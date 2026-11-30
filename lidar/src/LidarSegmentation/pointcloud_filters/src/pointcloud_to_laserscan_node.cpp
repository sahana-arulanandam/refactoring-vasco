#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <cmath>
#include <limits>

class PointCloudToLaserScanNode : public rclcpp::Node
{
public:
  PointCloudToLaserScanNode() 
  : Node("pointcloud_to_laserscan")
  {
    declare_parameter("z_min", -0.9);
    declare_parameter("z_max", 0.2);
    declare_parameter("angle_min", -2.3);
    declare_parameter("angle_max", 2.3);
    declare_parameter("angle_increment", M_PI / 180.0);  // 1 degree
    declare_parameter("range_min", 0.05);
    declare_parameter("range_max", 20.0);

    z_min_ = get_parameter("z_min").as_double();
    z_max_ = get_parameter("z_max").as_double();
    angle_min_ = get_parameter("angle_min").as_double();
    angle_max_ = get_parameter("angle_max").as_double();
    angle_increment_ = get_parameter("angle_increment").as_double();
    range_min_ = get_parameter("range_min").as_double();
    range_max_ = get_parameter("range_max").as_double();

    scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>("scan", 10);
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "velodyne_points", rclcpp::SensorDataQoS(),
      std::bind(&PointCloudToLaserScanNode::cloudCallback, this, std::placeholders::_1));
  }

private:
  void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr cloud)
  {
    auto scan = std::make_shared<sensor_msgs::msg::LaserScan>();
    scan->header = cloud->header;
    scan->angle_min = angle_min_;
    scan->angle_max = angle_max_;
    scan->angle_increment = angle_increment_;
    scan->time_increment = 0.0;
    scan->scan_time = 0.0;
    scan->range_min = range_min_;
    scan->range_max = range_max_;

    int num_readings = std::ceil((angle_max_ - angle_min_) / angle_increment_);
    scan->ranges.assign(num_readings, std::numeric_limits<float>::infinity());

    sensor_msgs::PointCloud2ConstIterator<float> iter_x(*cloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(*cloud, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iter_z(*cloud, "z");

    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z)
    {
      float x = *iter_x;
      float y = *iter_y;
      float z = *iter_z;

      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
        continue;

      if (z < z_min_ || z > z_max_)
        continue;

      float range = std::sqrt(x * x + y * y);
      if (range < range_min_ || range > range_max_)
        continue;

      float angle = std::atan2(y, x);
      if (angle < angle_min_ || angle > angle_max_)
        continue;

      int index = static_cast<int>((angle - angle_min_) / angle_increment_);
      if (index >= 0 && index < num_readings)
      {
        if (range < scan->ranges[index])
          scan->ranges[index] = range;
      }
    }

    scan_pub_->publish(*scan);
  }

  double z_min_, z_max_;
  double angle_min_, angle_max_, angle_increment_;
  double range_min_, range_max_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PointCloudToLaserScanNode>());
  rclcpp::shutdown();
  return 0;
}
