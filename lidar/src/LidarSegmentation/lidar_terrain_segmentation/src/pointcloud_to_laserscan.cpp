#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <cmath>
#include <limits>

class CloudToScanNode : public rclcpp::Node
{
public:
  CloudToScanNode()
  : Node("cloud_to_scan")
  {
    cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/terrain/non_ground_points",
      rclcpp::SensorDataQoS(),
      std::bind(&CloudToScanNode::cloudCallback, this, std::placeholders::_1));

    rclcpp::QoS qos(rclcpp::KeepLast(10));
    qos.reliable();
    qos.durability_volatile();

    scan_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>(
    "/scan",
    qos);


    // Parameters (hard-coded for clarity)
    angle_min_ = -M_PI;
    angle_max_ =  M_PI;
    angle_increment_ = 0.003;  // 0.25 deg
    range_min_ = 0.0;
    range_max_ = std::numeric_limits<float>::infinity();

    z_min_ = -10.0;  // height filter
    z_max_ =  10.0;
  }

private:
  void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    const size_t beam_count =
      static_cast<size_t>((angle_max_ - angle_min_) / angle_increment_);

    sensor_msgs::msg::LaserScan scan;
    scan.header = msg->header;
    scan.angle_min = angle_min_;
    scan.angle_max = angle_max_;
    scan.angle_increment = angle_increment_;
    scan.range_min = range_min_;
    scan.range_max = range_max_;
    scan.ranges.assign(beam_count, std::numeric_limits<float>::infinity());

    sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");

    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z)
    {
      const float x = *iter_x;
      const float y = *iter_y;
      const float z = *iter_z;

      if (z < z_min_ || z > z_max_) {
        continue;
      }

      const float range = std::hypot(x, y);
      if (range < range_min_ || range > range_max_) {
        continue;
      }

      const float angle = std::atan2(y, x);
      if (angle < angle_min_ || angle > angle_max_) {
        continue;
      }

      const size_t index =
        static_cast<size_t>((angle - angle_min_) / angle_increment_);

      if (range < scan.ranges[index]) {
        scan.ranges[index] = range;
      }
    }

    scan_pub_->publish(scan);
  }

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;

  double angle_min_;
  double angle_max_;
  double angle_increment_;
  double range_min_;
  double range_max_;
  double z_min_;
  double z_max_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CloudToScanNode>());
  rclcpp::shutdown();
  return 0;
}
