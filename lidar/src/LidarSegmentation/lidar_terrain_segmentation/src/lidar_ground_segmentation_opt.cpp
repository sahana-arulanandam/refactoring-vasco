#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>

#include <vector>
#include <cmath>
#include <limits>

struct CellData
{
  float min_z;
  std::vector<size_t> indices;
  bool occupied;

  void reset()
  {
    min_z = std::numeric_limits<float>::max();
    indices.clear();
    occupied = false;
  }
};

class GroundSegmenter : public rclcpp::Node
{
public:
  GroundSegmenter()
  : Node("lidar_ground_segmentation_node"),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_)
  {
    declare_parameter("resolution", 0.2);
    declare_parameter("ground_threshold", 0.05);
    declare_parameter("max_neighbour_diff", 0.15);
    declare_parameter("min_points_per_cell", 0);

    resolution_ = get_parameter("resolution").as_double();
    ground_threshold_ = get_parameter("ground_threshold").as_double();
    max_neighbour_diff_ = get_parameter("max_neighbour_diff").as_double();
    min_points_per_cell_ = get_parameter("min_points_per_cell").as_int();

    // --- FIXED GRID BOUNDS (tune later) ---
    x_min_ = -4.0;
    x_max_ = 14.0;
    y_min_ = -9.5;
    y_max_ = 9.5;

    grid_width_  = static_cast<int>((x_max_ - x_min_) / resolution_);
    grid_height_ = static_cast<int>((y_max_ - y_min_) / resolution_);
    grid_size_   = grid_width_ * grid_height_;

    grid_.resize(grid_size_);
    for (auto &c : grid_) c.reset();

    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "/velodyne_points/cropped",
      rclcpp::SensorDataQoS(),
      std::bind(&GroundSegmenter::cloudCallback, this, std::placeholders::_1)
    );

    pub_ground_ = create_publisher<sensor_msgs::msg::PointCloud2>("/terrain/ground_points", 10);
    pub_nonground_ = create_publisher<sensor_msgs::msg::PointCloud2>("/terrain/non_ground_points", 10);
  }

private:
  inline bool pointToCell(float x, float y, int &ix, int &iy, int &idx) const
  {
    ix = static_cast<int>((x - x_min_) / resolution_);
    iy = static_cast<int>((y - y_min_) / resolution_);
    if (ix < 0 || iy < 0 || ix >= grid_width_ || iy >= grid_height_) return false;
    idx = ix + iy * grid_width_;
    return true;
  }

  void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    sensor_msgs::msg::PointCloud2 cloud;
    try
    {
      auto tf = tf_buffer_.lookupTransform("base_link", msg->header.frame_id, msg->header.stamp);
      tf2::doTransform(*msg, cloud, tf);
    }
    catch (...) { return; }

    std::vector<float> xs, ys, zs;
    xs.reserve(cloud.width);
    ys.reserve(cloud.width);
    zs.reserve(cloud.width);

    sensor_msgs::PointCloud2ConstIterator<float> it_x(cloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> it_y(cloud, "y");
    sensor_msgs::PointCloud2ConstIterator<float> it_z(cloud, "z");

    for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z)
    {
      xs.push_back(*it_x);
      ys.push_back(*it_y);
      zs.push_back(*it_z);
    }

    // --- Reset only active cells ---
    for (int idx : active_cells_) grid_[idx].reset();
    active_cells_.clear();

    // --- Build grid ---
    for (size_t i = 0; i < xs.size(); ++i)
    {
      int ix, iy, idx;
      if (!pointToCell(xs[i], ys[i], ix, iy, idx)) continue;

      auto &cell = grid_[idx];
      if (!cell.occupied)
      {
        cell.occupied = true;
        active_cells_.push_back(idx);
      }
      cell.min_z = std::min(cell.min_z, zs[i]);
      cell.indices.push_back(i);
    }

    std::vector<float> gx, gy, gz, ngx, ngy, ngz;

    // --- Classify ---
    for (int idx : active_cells_)
    {
      int ix = idx % grid_width_;
      int iy = idx / grid_width_;
      auto &cell = grid_[idx];

      bool valid_ground = cell.indices.size() >= min_points_per_cell_;

      for (int dx = -1; dx <= 1 && valid_ground; ++dx)
      {
        for (int dy = -1; dy <= 1 && valid_ground; ++dy)
        {
          if (dx == 0 && dy == 0) continue;
          int nx = ix + dx;
          int ny = iy + dy;
          if (nx < 0 || ny < 0 || nx >= grid_width_ || ny >= grid_height_) continue;

          auto &ncell = grid_[nx + ny * grid_width_];
          if (!ncell.occupied) continue;

          if (std::abs(cell.min_z - ncell.min_z) > max_neighbour_diff_)
            valid_ground = false;
        }
      }

      for (auto p : cell.indices)
      {
        if (valid_ground && std::abs(zs[p] - cell.min_z) < ground_threshold_)
        {
          gx.push_back(xs[p]); gy.push_back(ys[p]); gz.push_back(zs[p]);
        }
        else
        {
          ngx.push_back(xs[p]); ngy.push_back(ys[p]); ngz.push_back(zs[p]);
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

    sensor_msgs::PointCloud2Modifier mod(out);
    mod.setPointCloud2FieldsByString(1, "xyz");
    mod.resize(x.size());

    sensor_msgs::PointCloud2Iterator<float> ox(out, "x");
    sensor_msgs::PointCloud2Iterator<float> oy(out, "y");
    sensor_msgs::PointCloud2Iterator<float> oz(out, "z");

    for (size_t i = 0; i < x.size(); ++i, ++ox, ++oy, ++oz)
    {
      *ox = x[i]; *oy = y[i]; *oz = z[i];
    }
    pub->publish(out);
  }

  // --- Members ---
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_ground_, pub_nonground_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  double resolution_, ground_threshold_, max_neighbour_diff_;
  unsigned int min_points_per_cell_;

  double x_min_, x_max_, y_min_, y_max_;
  int grid_width_, grid_height_, grid_size_;

  std::vector<CellData> grid_;
  std::vector<int> active_cells_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GroundSegmenter>());
  rclcpp::shutdown();
  return 0;
}
