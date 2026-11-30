#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>

#include <unordered_map>
#include <vector>
#include <cmath>
#include <limits>

struct CellData
{
  float min_z = std::numeric_limits<float>::max();
  std::vector<size_t> indices;
};

class GroundSegmenter : public rclcpp::Node
{
public:
  GroundSegmenter()
  : Node("lidar_ground_segmentation_node"),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_)
  {
    declare_parameter("input_pointcloud_topic", "/velodyne_points/cropped");
    declare_parameter("output_ground_pointcloud_topic", "/terrain/ground_points");
    declare_parameter("output_non_ground_pointcloud_topic", "/terrain/non_ground_points");
    declare_parameter("target_frame", "base_link");
    declare_parameter("resolution", 0.2);
    declare_parameter("ground_threshold", 0.05);
    declare_parameter("max_neighbour_diff", 0.15);
    declare_parameter("min_points_per_cell", 0);

    input_pointcloud_topic_ = get_parameter("input_pointcloud_topic").as_string();
    output_ground_pointcloud_topic_ = get_parameter("output_ground_pointcloud_topic").as_string();
    output_non_ground_pointcloud_topic_ = get_parameter("output_non_ground_pointcloud_topic").as_string();
    target_frame_ = get_parameter("target_frame").as_string();
    resolution_ = get_parameter("resolution").as_double();
    ground_threshold_ = get_parameter("ground_threshold").as_double();
    max_neighbour_diff_ = get_parameter("max_neighbour_diff").as_double();
    min_points_per_cell_ = get_parameter("min_points_per_cell").as_int();


    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_pointcloud_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&GroundSegmenter::cloudCallback, this, std::placeholders::_1)
    );

    pub_ground_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      output_ground_pointcloud_topic_, 10);

    pub_nonground_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      output_non_ground_pointcloud_topic_, 10);

    RCLCPP_INFO(get_logger(), "Lidar Ground segmentation initialized");
  }

private:
  void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    sensor_msgs::msg::PointCloud2 cloud;

    // --- TF: Velodyne -> base_link (gravity-aligned assumption) ---
    try
    {
      auto tf = tf_buffer_.lookupTransform(
        target_frame_,
        msg->header.frame_id,
        msg->header.stamp);

      tf2::doTransform(*msg, cloud, tf);
      cloud.header.stamp = msg->header.stamp;
    }
    catch (tf2::TransformException &ex)
    {
      RCLCPP_WARN(get_logger(), "TF failed: %s", ex.what());
      return;
    }

    std::vector<float> xs, ys, zs;

    sensor_msgs::PointCloud2ConstIterator<float> it_x(cloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> it_y(cloud, "y");
    sensor_msgs::PointCloud2ConstIterator<float> it_z(cloud, "z");

    for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z)
    {
      xs.push_back(*it_x);
      ys.push_back(*it_y);
      zs.push_back(*it_z);
    }

    if (xs.empty()) return;


    std::unordered_map<int64_t, CellData> grid;

    auto key = [&](int ix, int iy)
    {
      return (static_cast<int64_t>(ix) << 32) | (iy & 0xffffffff);
    };

    // --- Build grid ---
    for (size_t i = 0; i < xs.size(); ++i)
    {
      int ix = static_cast<int>(std::floor(xs[i] / resolution_));
      int iy = static_cast<int>(std::floor(ys[i] / resolution_));

      auto &cell = grid[key(ix, iy)];
      cell.min_z = std::min(cell.min_z, zs[i]);
      cell.indices.push_back(i);
    }

    std::vector<float> gx, gy, gz;
    std::vector<float> ngx, ngy, ngz;

    // --- Classify cells ---
    for (const auto &kv : grid)
    {
      int ix = static_cast<int>(kv.first >> 32);
      int iy = static_cast<int>(kv.first & 0xffffffff);
      const auto &cell = kv.second;

      // Not enough support → reject
      if (cell.indices.size() < min_points_per_cell_)
      {
        for (auto idx : cell.indices)
        {
          ngx.push_back(xs[idx]);
          ngy.push_back(ys[idx]);
          ngz.push_back(zs[idx]);
        }
        continue;
      }

      // Neighbor slope consistency
      bool valid_ground = true;

      for (int dx = -1; dx <= 1 && valid_ground; ++dx)
      {
        for (int dy = -1; dy <= 1 && valid_ground; ++dy)
        {
          if (dx == 0 && dy == 0) continue;

          auto it = grid.find(key(ix + dx, iy + dy));
          if (it == grid.end()) continue;

          if (std::abs(cell.min_z - it->second.min_z) > max_neighbour_diff_)
          {
            valid_ground = false;
          }
        }
      }

      for (auto idx : cell.indices)
      {
        if (valid_ground &&
            std::abs(zs[idx] - cell.min_z) < ground_threshold_)
        {
          gx.push_back(xs[idx]);
          gy.push_back(ys[idx]);
          gz.push_back(zs[idx]);
        }
        else
        {
          ngx.push_back(xs[idx]);
          ngy.push_back(ys[idx]);
          ngz.push_back(zs[idx]);
        }
      }
    }

    publishCloud(gx, gy, gz, cloud.header, pub_ground_);
    publishCloud(ngx, ngy, ngz, cloud.header, pub_nonground_);
  }

  void publishCloud(const std::vector<float>& x,
                    const std::vector<float>& y,
                    const std::vector<float>& z,
                    const std_msgs::msg::Header& header,
                    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub)
  {
    sensor_msgs::msg::PointCloud2 out;
    out.header = header;
    out.height = 1;
    out.width = x.size();
    out.is_dense = false;

    sensor_msgs::PointCloud2Modifier mod(out);
    mod.setPointCloud2FieldsByString(1, "xyz");
    mod.resize(x.size());

    sensor_msgs::PointCloud2Iterator<float> ox(out, "x");
    sensor_msgs::PointCloud2Iterator<float> oy(out, "y");
    sensor_msgs::PointCloud2Iterator<float> oz(out, "z");

    for (size_t i = 0; i < x.size(); ++i, ++ox, ++oy, ++oz)
    {
      *ox = x[i];
      *oy = y[i];
      *oz = z[i];
    }

    pub->publish(out);
  }

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_ground_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_nonground_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  std::string input_pointcloud_topic_ , output_ground_pointcloud_topic_ , output_non_ground_pointcloud_topic_ , target_frame_ ;
  double resolution_ , ground_threshold_ , max_neighbour_diff_ ;
  unsigned int min_points_per_cell_ ;
};


int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GroundSegmenter>());
  rclcpp::shutdown();
  return 0;
}
