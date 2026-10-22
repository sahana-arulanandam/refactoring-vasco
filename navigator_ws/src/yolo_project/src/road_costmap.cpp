#include <rclcpp/rclcpp.hpp>

#include <nav_msgs/msg/occupancy_grid.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <string>
#include <utility>
#include <vector>

class RoadCostmap : public rclcpp::Node
{
public:
  RoadCostmap()
  : Node("road_costmap")
  {
    declare_parameter("input_topic", std::string("/road_mask/occupancy_grid"));
    declare_parameter("output_topic", std::string("/road_mask/costmap"));
    declare_parameter("visual_topic", std::string("/road_mask/costmap_visual"));
    declare_parameter("boundary_band_m", 0.50);
    declare_parameter("boundary_max_cost", 100);
    declare_parameter("minimum_road_axis_ratio", 1.25);
    declare_parameter("side_wall_width_m", 0.15);

    const auto input_topic = get_parameter("input_topic").as_string();
    const auto output_topic = get_parameter("output_topic").as_string();
    const auto visual_topic = get_parameter("visual_topic").as_string();
    boundary_band_m_ = get_parameter("boundary_band_m").as_double();
    boundary_max_cost_ = clampCost(
      static_cast<int>(get_parameter("boundary_max_cost").as_int()));
    minimum_road_axis_ratio_ = get_parameter("minimum_road_axis_ratio").as_double();
    side_wall_width_m_ = get_parameter("side_wall_width_m").as_double();

    if (!std::isfinite(boundary_band_m_) || boundary_band_m_ <= 0.0) {
      RCLCPP_WARN(get_logger(), "Invalid boundary_band_m; using 0.50 m");
      boundary_band_m_ = 0.50;
    }
    if (!std::isfinite(minimum_road_axis_ratio_) || minimum_road_axis_ratio_ < 1.0) {
      RCLCPP_WARN(get_logger(), "Invalid minimum_road_axis_ratio; using 1.25");
      minimum_road_axis_ratio_ = 1.25;
    }
    if (!std::isfinite(side_wall_width_m_) || side_wall_width_m_ <= 0.0) {
      RCLCPP_WARN(get_logger(), "Invalid side_wall_width_m; using 0.15 m");
      side_wall_width_m_ = 0.15;
    }

    sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      input_topic, rclcpp::QoS(1),
      std::bind(&RoadCostmap::gridCb, this, std::placeholders::_1));
    costmap_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      output_topic, rclcpp::QoS(1));
    visual_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      visual_topic, rclcpp::QoS(1));

    RCLCPP_INFO(get_logger(), "RoadCostmap node started: %s -> %s, %s",
      input_topic.c_str(), output_topic.c_str(), visual_topic.c_str());
    RCLCPP_INFO(get_logger(),
      "Side-only road band %.2f m; side wall %.2f m; max cost %d; axis ratio %.2f",
      boundary_band_m_, side_wall_width_m_, boundary_max_cost_, minimum_road_axis_ratio_);
  }

private:
  struct RoadAxis
  {
    double mean_x{0.0};
    double mean_y{0.0};
    double major_x{1.0};
    double major_y{0.0};
    double normal_x{0.0};
    double normal_y{1.0};
    double angle_rad{0.0};
    double axis_ratio{0.0};
    bool valid{false};
  };

  struct SideSlice
  {
    double min_t{std::numeric_limits<double>::infinity()};
    double max_t{-std::numeric_limits<double>::infinity()};
    bool valid{false};
  };

  static int clampCost(const int cost)
  {
    return std::max(0, std::min(100, cost));
  }

  static double clampUnit(const double value)
  {
    return std::max(0.0, std::min(1.0, value));
  }

  int costFromDistance(const double distance_m) const
  {
    if (!std::isfinite(distance_m) || distance_m >= boundary_band_m_) {
      return 0;
    }
    const double remaining = clampUnit(1.0 - std::max(0.0, distance_m) / boundary_band_m_);
    return clampCost(static_cast<int>(std::lround(
      static_cast<double>(boundary_max_cost_) * remaining * remaining)));
  }

  RoadAxis estimateRoadAxis(const std::vector<std::pair<int, int>> & road_cells) const
  {
    RoadAxis axis;
    if (road_cells.size() < 3U) {
      return axis;
    }

    for (const auto & cell : road_cells) {
      axis.mean_x += static_cast<double>(cell.first);
      axis.mean_y += static_cast<double>(cell.second);
    }
    axis.mean_x /= static_cast<double>(road_cells.size());
    axis.mean_y /= static_cast<double>(road_cells.size());

    double var_x = 0.0;
    double var_y = 0.0;
    double cov_xy = 0.0;
    for (const auto & cell : road_cells) {
      const double dx = static_cast<double>(cell.first) - axis.mean_x;
      const double dy = static_cast<double>(cell.second) - axis.mean_y;
      var_x += dx * dx;
      var_y += dy * dy;
      cov_xy += dx * dy;
    }
    const double n = static_cast<double>(road_cells.size());
    var_x /= n;
    var_y /= n;
    cov_xy /= n;

    const double trace = var_x + var_y;
    const double discriminant = std::sqrt(std::max(
      0.0, (var_x - var_y) * (var_x - var_y) + 4.0 * cov_xy * cov_xy));
    const double lambda_major = 0.5 * (trace + discriminant);
    const double lambda_minor = std::max(0.0, 0.5 * (trace - discriminant));
    axis.axis_ratio = lambda_major / std::max(lambda_minor, 1e-9);

    if (!std::isfinite(lambda_major) || lambda_major <= 1e-6 ||
      axis.axis_ratio < minimum_road_axis_ratio_)
    {
      return axis;
    }

    axis.angle_rad = 0.5 * std::atan2(2.0 * cov_xy, var_x - var_y);
    axis.major_x = std::cos(axis.angle_rad);
    axis.major_y = std::sin(axis.angle_rad);
    axis.normal_x = -axis.major_y;
    axis.normal_y = axis.major_x;
    axis.valid = true;
    return axis;
  }

  static double majorCoord(const RoadAxis & a, const double x, const double y)
  {
    return (x - a.mean_x) * a.major_x + (y - a.mean_y) * a.major_y;
  }

  static double lateralCoord(const RoadAxis & a, const double x, const double y)
  {
    return (x - a.mean_x) * a.normal_x + (y - a.mean_y) * a.normal_y;
  }

  static int sliceFor(
    const double s, const double min_s, const double max_s,
    const double bin_width, const int n)
  {
    // The road's longitudinal endpoints are deliberately open: cells past
    // the observed road span must never be classified as side walls.
    if (s < min_s - 1e-6 || s > max_s + 1e-6 || n <= 0) {
      return -1;
    }
    const int bin = static_cast<int>(std::floor((s - min_s) / bin_width));
    return (bin >= 0 && bin < n) ? bin : -1;
  }

  void gridCb(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    const int width = static_cast<int>(msg->info.width);
    const int height = static_cast<int>(msg->info.height);
    const double resolution = static_cast<double>(msg->info.resolution);
    const std::size_t expected_size = static_cast<std::size_t>(width) *
      static_cast<std::size_t>(height);

    if (width <= 0 || height <= 0 || !std::isfinite(resolution) || resolution <= 0.0 ||
      msg->data.size() != expected_size)
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "Invalid occupancy grid: width=%d height=%d data=%zu",
        width, height, msg->data.size());
      return;
    }

    std::vector<std::pair<int, int>> road_cells;
    road_cells.reserve(expected_size / 4U);
    for (int y = 0; y < height; ++y) {
      const std::size_t row = static_cast<std::size_t>(y) * width;
      for (int x = 0; x < width; ++x) {
        if (msg->data[row + static_cast<std::size_t>(x)] == 0) {
          road_cells.emplace_back(x, y);
        }
      }
    }

    // All cells start unknown. Known road cells receive a graded side cost;
    // only the immediate lateral side strip receives lethal cost 100 in this
    // output grid. There are intentionally no longitudinal end-cap obstacles.
    nav_msgs::msg::OccupancyGrid out = *msg;
    out.data.assign(expected_size, -1);

    const RoadAxis axis = estimateRoadAxis(road_cells);
    if (!axis.valid) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "Road axis ambiguous; side costs/walls skipped rather than adding end-cap costs");
      for (const auto & cell : road_cells) {
        const std::size_t idx = static_cast<std::size_t>(cell.second) * width + cell.first;
        out.data[idx] = 0;
      }
      costmap_pub_->publish(out);
      visual_pub_->publish(out);
      return;
    }

    double min_s = std::numeric_limits<double>::infinity();
    double max_s = -std::numeric_limits<double>::infinity();
    for (const auto & cell : road_cells) {
      const double s = majorCoord(axis, cell.first, cell.second);
      min_s = std::min(min_s, s);
      max_s = std::max(max_s, s);
    }

    // Use short longitudinal cross-sections (about 0.25 m) to estimate the
    // road's lateral edges. A 3-slice envelope smooths rasterization gaps.
    const double bin_width_cells = std::max(2.0, 0.25 / resolution);
    const int bin_count = std::max(1, static_cast<int>(
      std::ceil((max_s - min_s) / bin_width_cells)) + 1);
    std::vector<SideSlice> slices(static_cast<std::size_t>(bin_count));

    for (const auto & cell : road_cells) {
      const double s = majorCoord(axis, cell.first, cell.second);
      const double t = lateralCoord(axis, cell.first, cell.second);
      const int b = sliceFor(s, min_s, max_s, bin_width_cells, bin_count);
      if (b < 0) {
        continue;
      }
      auto & slice = slices[static_cast<std::size_t>(b)];
      slice.min_t = std::min(slice.min_t, t);
      slice.max_t = std::max(slice.max_t, t);
      slice.valid = true;
    }

    // Smooth only across neighboring longitudinal bins; do not compute any
    // distance from road ends, so front/rear cut-offs cannot create a band.
    std::vector<SideSlice> smooth_slices = slices;
    for (int b = 0; b < bin_count; ++b) {
      SideSlice merged;
      for (int n = std::max(0, b - 1); n <= std::min(bin_count - 1, b + 1); ++n) {
        const auto & src = slices[static_cast<std::size_t>(n)];
        if (src.valid) {
          merged.min_t = std::min(merged.min_t, src.min_t);
          merged.max_t = std::max(merged.max_t, src.max_t);
          merged.valid = true;
        }
      }
      if (merged.valid) {
        smooth_slices[static_cast<std::size_t>(b)] = merged;
      }
    }

    const double wall_width_cells = side_wall_width_m_ / resolution;
    int min_cost = std::numeric_limits<int>::max();
    int max_cost = std::numeric_limits<int>::min();
    long long total_cost = 0;
    int known_cost_cells = 0;
    int unknown_cells = 0;
    std::array<int, 5> histogram{{0, 0, 0, 0, 0}};

    for (int y = 0; y < height; ++y) {
      const std::size_t row = static_cast<std::size_t>(y) * width;
      for (int x = 0; x < width; ++x) {
        const std::size_t idx = row + static_cast<std::size_t>(x);
        const int occupancy_value = static_cast<int>(msg->data[idx]);
        const double s = majorCoord(axis, x, y);
        const double t = lateralCoord(axis, x, y);
        const int b = sliceFor(s, min_s, max_s, bin_width_cells, bin_count);
        if (b < 0 || !smooth_slices[static_cast<std::size_t>(b)].valid) {
          if (occupancy_value == 0) {
            out.data[idx] = 0;
            ++known_cost_cells;
          } else {
            ++unknown_cells;
          }
          continue;
        }

        const auto & side = smooth_slices[static_cast<std::size_t>(b)];
        if (occupancy_value == 0) {
          // Cost depends only on distance to the two lateral side envelopes.
          // No distance along the principal/longitudinal axis is used.
          const double left_dist_m = std::max(0.0, (t - side.min_t) * resolution);
          const double right_dist_m = std::max(0.0, (side.max_t - t) * resolution);
          const double lateral_dist_m = std::min(left_dist_m, right_dist_m);
          const int cost = costFromDistance(lateral_dist_m);
          out.data[idx] = static_cast<int8_t>(cost);
          min_cost = std::min(min_cost, cost);
          max_cost = std::max(max_cost, cost);
          total_cost += cost;
          ++known_cost_cells;
          if (cost <= 20) ++histogram[0];
          else if (cost <= 40) ++histogram[1];
          else if (cost <= 60) ++histogram[2];
          else if (cost <= 80) ++histogram[3];
          else ++histogram[4];
          continue;
        }

        // For non-road / unknown input cells, only cells immediately outside
        // the lateral road envelope and within its observed longitudinal span
        // become side walls. The longitudinal ends are deliberately open.
        double outside_dist_cells = std::numeric_limits<double>::infinity();
        if (t < side.min_t) {
          outside_dist_cells = side.min_t - t;
        } else if (t > side.max_t) {
          outside_dist_cells = t - side.max_t;
        }
        if (outside_dist_cells >= 0.0 && outside_dist_cells <= wall_width_cells) {
          out.data[idx] = 100;
          min_cost = std::min(min_cost, 100);
          max_cost = std::max(max_cost, 100);
          total_cost += 100;
          ++known_cost_cells;
          ++histogram[4];
        } else {
          ++unknown_cells;
        }
      }
    }

    if (known_cost_cells == 0) {
      min_cost = 0;
      max_cost = 0;
    }
    const double mean_cost = known_cost_cells > 0 ?
      static_cast<double>(total_cost) / static_cast<double>(known_cost_cells) : 0.0;
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
      "Side-only output: axis %.1f deg, ratio %.2f, road cells %zu, side wall %.2f m; "
      "cost range %d..%d, unknown %d",
      axis.angle_rad * 180.0 / 3.14159265358979323846,
      axis.axis_ratio, road_cells.size(), side_wall_width_m_, min_cost, max_cost, unknown_cells);
    logStats(min_cost, max_cost, mean_cost, histogram, unknown_cells);

    costmap_pub_->publish(out);
    visual_pub_->publish(out);
  }

  void logStats(const int min_cost, const int max_cost, const double mean_cost,
    const std::array<int, 5> & histogram, const int unknown_cells)
  {
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
      "Min cost: %d Max cost: %d Mean cost: %.2f | 0-20:%d 21-40:%d "
      "41-60:%d 61-80:%d 81-100:%d Unknown:%d",
      min_cost, max_cost, mean_cost, histogram[0], histogram[1], histogram[2],
      histogram[3], histogram[4], unknown_cells);
  }

  double boundary_band_m_{0.50};
  int boundary_max_cost_{100};
  double minimum_road_axis_ratio_{1.25};
  double side_wall_width_m_{0.15};
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr visual_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RoadCostmap>());
  rclcpp::shutdown();
  return 0;
}
