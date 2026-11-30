#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>

#include <cmath>
#include <vector>

class TraversabilityGrid : public rclcpp::Node
{
public:
  TraversabilityGrid()
  : Node("traversability_grid_builder_node")
  {
    declare_parameter("input_height_map_topic", "/terrain/height_map");
    declare_parameter("input_slope_map_topic", "/terrain/slope_map");
    declare_parameter("input_roughness_map_topic", "/terrain/roughness_map");
    declare_parameter("output_traversability_map_topic", "/terrain/traversability");
    declare_parameter("max_slope", 15.0);
    declare_parameter("max_roughness", 0.05);
    declare_parameter("max_step", 0.1);
    declare_parameter("footprint_radius", 0.05);
    declare_parameter("use_heightmap", true);
    declare_parameter("use_slopemap", true);
    declare_parameter("use_roughnessmap", true);

    input_height_map_topic_ = get_parameter("input_height_map_topic").as_string();
    input_slope_map_topic_ = get_parameter("input_slope_map_topic").as_string();
    input_roughness_map_topic_ = get_parameter("input_roughness_map_topic").as_string();
    output_traversability_map_topic_ = get_parameter("output_traversability_map_topic").as_string();
    max_slope_ = get_parameter("max_slope").as_double();
    max_roughness_ = get_parameter("max_roughness").as_double();
    max_step_ = get_parameter("max_step").as_double();
    footprint_radius_ = get_parameter("footprint_radius").as_double();
    use_height_ = get_parameter("use_heightmap").as_bool();
    use_slope_  = get_parameter("use_slopemap").as_bool();
    use_rough_  = get_parameter("use_roughnessmap").as_bool();

    max_slope_tan_ = std::tan(max_slope_ * M_PI / 180.0);
    
    if (use_height_) {
      sub_height_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        input_height_map_topic_, 1,
        std::bind(&TraversabilityGrid::heightCb, this, std::placeholders::_1));
    }

    if (use_slope_) {
      sub_slope_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        input_slope_map_topic_, 1,
        std::bind(&TraversabilityGrid::slopeCb, this, std::placeholders::_1));
    }

    if (use_rough_) {
      sub_rough_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        input_roughness_map_topic_, 1,
        std::bind(&TraversabilityGrid::roughCb, this, std::placeholders::_1));
    }

    have_height_ = !use_height_;
    have_slope_  = !use_slope_;
    have_rough_  = !use_rough_;


    pub_trav_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      output_traversability_map_topic_, 1);

    RCLCPP_INFO(get_logger(), "Traversability grid node started");
  }

private:
  nav_msgs::msg::OccupancyGrid height_, slope_, rough_;
  bool have_height_ = false, have_slope_ = false, have_rough_ = false;

  void heightCb(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  { height_ = *msg; have_height_ = true; tryBuild(); }

  void slopeCb(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  { slope_ = *msg; have_slope_ = true; tryBuild(); }

  void roughCb(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  { rough_ = *msg; have_rough_ = true; tryBuild(); }

  void tryBuild()
  {
    if (!(have_height_ && have_slope_ && have_rough_))
      return;

    const auto& ref = referenceGrid();
    auto trav = ref;  // clone geometry + header
    trav.data.assign(trav.data.size(), -1);


    const int w = trav.info.width;
    const int h = trav.info.height;
    const double res = trav.info.resolution;
    const int r_cells = static_cast<int>(std::ceil(footprint_radius_ / res));

    auto idx = [&](int x, int y)
    { return y * w + x; };

    for (int y = 0; y < h; ++y)
    {
      for (int x = 0; x < w; ++x)
      {
        int i = idx(x, y);

        if ((use_height_ && height_.data[i] < 0) ||
            (use_slope_  && slope_.data[i]  < 0) ||
            (use_rough_  && rough_.data[i]  < 0))
        {
          trav.data[i] = 0;
          continue;
        }

        if (use_slope_) {
          double slope_val = slope_.data[i] / 50.0;
          if (slope_val > max_slope_) {
            trav.data[i] = 100;
            continue;
          }
        }

        if (use_rough_) {
          double rough_val = rough_.data[i] / 50.0;
          if (rough_val > max_roughness_) {
            trav.data[i] = 100;
            continue;
          }
        }

        bool ok = true;

        if (use_height_) {
          double z0 = height_.data[i] / 10.0;

          for (int dy = -r_cells; dy <= r_cells && ok; ++dy) {
            for (int dx = -r_cells; dx <= r_cells; ++dx) {
              int nx = x + dx;
              int ny = y + dy;

              if (nx < 0 || ny < 0 || nx >= w || ny >= h) {
                ok = false;
                break;
              }

              int ni = idx(nx, ny);
              if (height_.data[ni] < 0) {
                ok = false;
                break;
              }

              double zn = height_.data[ni] / 10.0;
              if (std::fabs(zn - z0) > max_step_) {
                ok = false;
                break;
              }
            }
          }
        }

        trav.data[i] = ok ? 0 : 100;
      }
    }

    trav.header.stamp = now();
    pub_trav_->publish(trav);
  }

  const nav_msgs::msg::OccupancyGrid& referenceGrid() const
  {
    if (use_height_) return height_;
    if (use_slope_)  return slope_;
    return rough_;
  }


  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_height_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_slope_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_rough_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_trav_;

  std::string input_height_map_topic_ , input_slope_map_topic_ , input_roughness_map_topic_ , output_traversability_map_topic_ ;
  double max_slope_ , max_roughness_ , max_step_ , footprint_radius_ , max_slope_tan_;
  bool use_height_, use_slope_, use_rough_;


};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TraversabilityGrid>());
  rclcpp::shutdown();
  return 0;
}
