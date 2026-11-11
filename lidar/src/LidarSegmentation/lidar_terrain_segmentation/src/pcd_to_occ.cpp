#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

class PointCloudToGrid : public rclcpp::Node
{
public:
  PointCloudToGrid()
  : Node("pointcloud_to_grid")
  {
    resolution_ = 0.2;   // meters per cell
    width_ = 100;        // cells
    height_ = 60;
    origin_x_ = -4.0;
    origin_y_ = -6.0;

    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "/terrain/non_ground_points",
      10,
      std::bind(&PointCloudToGrid::cloudCallback, this, std::placeholders::_1)
    );

    pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      "/camera_occupancy",
      1
    );
  }

private:
  void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    nav_msgs::msg::OccupancyGrid grid;
    grid.header = msg->header;
    grid.info.resolution = resolution_;
    grid.info.width = width_;
    grid.info.height = height_;
    grid.info.origin.position.x = origin_x_;
    grid.info.origin.position.y = origin_y_;
    grid.info.origin.orientation.w = 1.0;

    grid.data.assign(width_ * height_, -1);  // unknown

    sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");

    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y)
    {
      int gx = static_cast<int>(((*iter_x) - origin_x_) / resolution_);
      int gy = static_cast<int>(((*iter_y) - origin_y_) / resolution_);

      if (gx >= 0 && gx < static_cast<int>(width_) &&
          gy >= 0 && gy < static_cast<int>(height_))
      {
        grid.data[gy * width_ + gx] = 100;  // occupied
      }
    }

    pub_->publish(grid);
  }

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_;

  double resolution_;
  unsigned int width_, height_;
  double origin_x_, origin_y_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PointCloudToGrid>());
  rclcpp::shutdown();
  return 0;
}
