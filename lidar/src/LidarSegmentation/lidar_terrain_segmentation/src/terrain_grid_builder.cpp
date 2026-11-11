#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>

#include <unordered_map>
#include <vector>
#include <cmath>
#include <limits>

struct CellStats
{
  double sum_z = 0.0;
  double sum_z2 = 0.0;
  int count = 0;
  double mean_z = std::numeric_limits<double>::quiet_NaN();
  double var_z  = std::numeric_limits<double>::quiet_NaN();
};

class TerrainGridBuilder : public rclcpp::Node
{
public:
  TerrainGridBuilder()
  : Node("terrain_grid_builder_node")
  {
    declare_parameter("input_pointcloud_topic", "/terrain/ground_points");
    declare_parameter("output_height_map_topic", "/terrain/height_map");
    declare_parameter("output_slope_map_topic", "/terrain/slope_map");
    declare_parameter("output_roughness_map_topic", "/terrain/roughness_map");
    declare_parameter("resolution", 0.2);
    declare_parameter("grid_radius_cells", 50);

    input_pointcloud_topic_ = get_parameter("input_pointcloud_topic").as_string();
    output_height_map_topic_ = get_parameter("output_height_map_topic").as_string();
    output_slope_map_topic_ = get_parameter("output_slope_map_topic").as_string();
    output_roughness_map_topic_ = get_parameter("output_roughness_map_topic").as_string();
    resolution_ = get_parameter("resolution").as_double();
    grid_radius_cells_ = get_parameter("grid_radius_cells").as_int();


    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_pointcloud_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&TerrainGridBuilder::cloudCallback, this, std::placeholders::_1)
    );

    pub_height_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      output_height_map_topic_, 1);

    pub_slope_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      output_slope_map_topic_, 1);

    pub_rough_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      output_roughness_map_topic_, 1);

    RCLCPP_INFO(get_logger(), "Terrain grid builder initialized");
  }

private:
  void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    std::unordered_map<int64_t, CellStats> grid;

    auto key = [&](int ix, int iy)
    {
      return (static_cast<int64_t>(ix) << 32) | (iy & 0xffffffff);
    };

    // --- Accumulate statistics ---
    sensor_msgs::PointCloud2ConstIterator<float> it_x(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> it_y(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> it_z(*msg, "z");

    for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z)
    {
      int ix = static_cast<int>(std::floor(*it_x / resolution_));
      int iy = static_cast<int>(std::floor(*it_y / resolution_));

      auto &cell = grid[key(ix, iy)];
      cell.sum_z += *it_z;
      cell.sum_z2 += (*it_z) * (*it_z);
      cell.count++;
    }

    // --- Compute mean & variance ---
    for (auto &kv : grid)
    {
      auto &c = kv.second;
      if (c.count > 0)
      {
        c.mean_z = c.sum_z / c.count;
        c.var_z  = (c.sum_z2 / c.count) - (c.mean_z * c.mean_z);
      }
    }

    // --- Build OccupancyGrids ---
    nav_msgs::msg::OccupancyGrid height_map, slope_map, rough_map;

    initGrid(height_map, resolution_, grid_radius_cells_);
    initGrid(slope_map, resolution_, grid_radius_cells_);
    initGrid(rough_map, resolution_, grid_radius_cells_);

    for (int iy = -grid_radius_cells_; iy < grid_radius_cells_; ++iy)
    {
      for (int ix = -grid_radius_cells_; ix < grid_radius_cells_; ++ix)
      {
        int idx = (iy + grid_radius_cells_) * (2 * grid_radius_cells_)
                + (ix + grid_radius_cells_);

        auto it = grid.find(key(ix, iy));
        if (it == grid.end())
        {
          height_map.data[idx] = -1;
          slope_map.data[idx]  = -1;
          rough_map.data[idx]  = -1;
          continue;
        }

        const auto &c = it->second;

        // Height encoding (scaled)
        height_map.data[idx] =
          static_cast<int8_t>(std::clamp(c.mean_z * 10.0, -100.0, 100.0));

        // Roughness encoding
        rough_map.data[idx] =
          static_cast<int8_t>(std::clamp(std::sqrt(c.var_z) * 50.0, 0.0, 100.0));

        // --- Slope via finite differences ---
        double dzdx = 0.0, dzdy = 0.0;
        int n = 0;

        for (auto [dx, dy] : std::vector<std::pair<int,int>>{{1,0},{-1,0},{0,1},{0,-1}})
        {
          auto nit = grid.find(key(ix + dx, iy + dy));
          if (nit != grid.end())
          {
            dzdx += (dx != 0) ? (nit->second.mean_z - c.mean_z) / resolution_ : 0.0;
            dzdy += (dy != 0) ? (nit->second.mean_z - c.mean_z) / resolution_ : 0.0;
            n++;
          }
        }

        if (n > 0)
        {
          double slope = std::sqrt(dzdx*dzdx + dzdy*dzdy);
          slope_map.data[idx] =
            static_cast<int8_t>(std::clamp(slope * 50.0, 0.0, 100.0));
        }
        else
        {
          slope_map.data[idx] = -1;
        }
      }
    }

    height_map.header = msg->header;
    slope_map.header  = msg->header;
    rough_map.header  = msg->header;

    pub_height_->publish(height_map);
    pub_slope_->publish(slope_map);
    pub_rough_->publish(rough_map);
  }

  void initGrid(nav_msgs::msg::OccupancyGrid &grid,
                double res, int radius)
  {
    grid.info.resolution = res;
    grid.info.width  = 2 * radius;
    grid.info.height = 2 * radius;
    grid.info.origin.position.x = -radius * res;
    grid.info.origin.position.y = -radius * res;
    grid.info.origin.position.z = 0.0;
    grid.data.resize(grid.info.width * grid.info.height, -1);
  }

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_height_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_slope_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_rough_;

  std::string input_pointcloud_topic_ , output_height_map_topic_ , output_slope_map_topic_ , output_roughness_map_topic_ ;
  double resolution_ ;
  int grid_radius_cells_ ;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TerrainGridBuilder>());
  rclcpp::shutdown();
  return 0;
}
