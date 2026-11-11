#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

class CloudNaNFilter : public rclcpp::Node
{
public:
  CloudNaNFilter()
  : Node("cloud_nan_filter")
  {
    rclcpp::QoS qos(rclcpp::KeepLast(10));
    qos.reliable();
    qos.durability_volatile();

    sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      "ouster/points",
      qos,
      std::bind(&CloudNaNFilter::cloudCallback, this, std::placeholders::_1)
    );

    pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      "points_raw",
      qos
    );

    RCLCPP_INFO(this->get_logger(), "Velodyne NaN filter started (Reliable + Volatile QoS)");
  }

private:
  void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    // Prepare output cloud
    sensor_msgs::msg::PointCloud2 out;
    out.header = msg->header;
    out.height = 1;
    out.is_bigendian = msg->is_bigendian;
    out.fields = msg->fields;
    out.point_step = msg->point_step;
    out.is_dense = true;

    out.data.reserve(msg->data.size());

    sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");

    const uint8_t* src_ptr = msg->data.data();
    const size_t step = msg->point_step;

    size_t valid_points = 0;

    for (size_t i = 0; i < msg->width * msg->height; ++i,
         ++iter_x, ++iter_y, ++iter_z, src_ptr += step)
    {
      if (std::isfinite(*iter_x) &&
          std::isfinite(*iter_y) &&
          std::isfinite(*iter_z))
      {
        out.data.insert(out.data.end(), src_ptr, src_ptr + step);
        ++valid_points;
      }
    }

    out.width = valid_points;
    out.row_step = out.width * out.point_step;

    pub_->publish(out);
  }

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CloudNaNFilter>());
  rclcpp::shutdown();
  return 0;
}
