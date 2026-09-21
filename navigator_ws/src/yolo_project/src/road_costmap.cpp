#include <rclcpp/rclcpp.hpp>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <opencv2/opencv.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

class RoadCostmap : public rclcpp::Node
{
public:
  RoadCostmap()
  : Node("road_costmap")
  {
    this->declare_parameter("input_topic", std::string("/road_mask/occupancy_grid"));
    this->declare_parameter("output_topic", std::string("/road_mask/costmap"));
    this->declare_parameter("visual_topic", std::string("/road_mask/costmap_visual"));

    const auto input_topic = this->get_parameter("input_topic").as_string();
    const auto output_topic = this->get_parameter("output_topic").as_string();
    const auto visual_topic = this->get_parameter("visual_topic").as_string();

    sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
      input_topic,
      10,
      std::bind(&RoadCostmap::gridCb, this, std::placeholders::_1));

    costmap_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(output_topic, 10);
    visual_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(visual_topic, 10);

    RCLCPP_INFO(
      this->get_logger(),
      "RoadCostmap node started: %s -> %s, %s",
      input_topic.c_str(),
      output_topic.c_str(),
      visual_topic.c_str());
  }

private:
  static int clampCost(const int cost)
  {
    return std::max(0, std::min(100, cost));
  }

  static double clampUnit(const double value)
  {
    return std::max(0.0, std::min(1.0, value));
  }

  static cv::Mat paddedDistanceTransform(const cv::Mat & mask)
  {
    cv::Mat padded_mask;
    cv::copyMakeBorder(
      mask,
      padded_mask,
      1,
      1,
      1,
      1,
      cv::BORDER_CONSTANT,
      cv::Scalar(0));

    cv::Mat padded_distance;
    cv::distanceTransform(padded_mask, padded_distance, cv::DIST_L2, 3);

    const cv::Rect original_grid_roi(1, 1, mask.cols, mask.rows);
    return padded_distance(original_grid_roi).clone();
  }

  void logStats(
    const int min_cost,
    const int max_cost,
    const double mean_cost,
    const std::array<int, 5> & histogram,
    const int unknown_cells)
  {
    RCLCPP_INFO_THROTTLE(
      this->get_logger(),
      *this->get_clock(),
      5000,
      "Min cost: %d  Max cost: %d  Mean cost: %.2f\n"
      "0-20    : %d cells\n"
      "21-40   : %d cells\n"
      "41-60   : %d cells\n"
      "61-80   : %d cells\n"
      "81-100  : %d cells\n"
      "Unknown : %d cells",
      min_cost,
      max_cost,
      mean_cost,
      histogram[0],
      histogram[1],
      histogram[2],
      histogram[3],
      histogram[4],
      unknown_cells);
  }

  void gridCb(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    const int width = static_cast<int>(msg->info.width);
    const int height = static_cast<int>(msg->info.height);
    const std::size_t expected_size = static_cast<std::size_t>(width) *
      static_cast<std::size_t>(height);

    if (width <= 0 || height <= 0 || msg->data.size() != expected_size) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        2000,
        "Invalid occupancy grid: width=%d height=%d data=%zu",
        width,
        height,
        msg->data.size());
      return;
    }

    if (!printed_grid_info_) {
      RCLCPP_INFO(this->get_logger(), "Width: %d", width);
      RCLCPP_INFO(this->get_logger(), "Height: %d", height);
      RCLCPP_INFO(this->get_logger(), "Resolution: %.3f", msg->info.resolution);
      printed_grid_info_ = true;
    }

    cv::Mat road_mask(height, width, CV_8UC1, cv::Scalar(0));

    for (int y = 0; y < height; ++y) {
      auto * road_row = road_mask.ptr<uint8_t>(y);
      const std::size_t row_offset = static_cast<std::size_t>(y) *
        static_cast<std::size_t>(width);
      for (int x = 0; x < width; ++x) {
        const bool is_road = msg->data[row_offset + static_cast<std::size_t>(x)] == 0;
        road_row[x] = is_road ? 255 : 0;
      }
    }

    const cv::Mat inside_distance = paddedDistanceTransform(road_mask);

    double max_inside_distance = 0.0;
    cv::minMaxLoc(inside_distance, nullptr, &max_inside_distance, nullptr, nullptr, road_mask);

    nav_msgs::msg::OccupancyGrid costmap = *msg;
    costmap.data.assign(expected_size, -1);

    int min_cost = std::numeric_limits<int>::max();
    int max_cost = std::numeric_limits<int>::min();
    long long total_cost = 0;
    int known_cost_cells = 0;
    int unknown_cells = 0;
    std::array<int, 5> histogram{{0, 0, 0, 0, 0}};

    for (int y = 0; y < height; ++y) {
      const auto * road_row = road_mask.ptr<uint8_t>(y);
      const auto * inside_row = inside_distance.ptr<float>(y);
      const std::size_t row_offset = static_cast<std::size_t>(y) *
        static_cast<std::size_t>(width);

      for (int x = 0; x < width; ++x) {
        const std::size_t idx = row_offset + static_cast<std::size_t>(x);
        const int occupancy_value = static_cast<int>(msg->data[idx]);

        if (road_row[x] != 0) {
          double inside_norm = 0.0;
          if (max_inside_distance > 1e-6) {
            inside_norm = static_cast<double>(inside_row[x]) / max_inside_distance;
          }
          inside_norm = clampUnit(inside_norm);
          const int cost = clampCost(
            static_cast<int>(std::lround(50.0 * std::pow(1.0 - inside_norm, 2.0))));
          costmap.data[idx] = static_cast<int8_t>(cost);
          min_cost = std::min(min_cost, cost);
          max_cost = std::max(max_cost, cost);
          total_cost += cost;
          ++known_cost_cells;

          if (cost <= 20) {
            ++histogram[0];
          } else if (cost <= 40) {
            ++histogram[1];
          } else if (cost <= 60) {
            ++histogram[2];
          } else if (cost <= 80) {
            ++histogram[3];
          } else {
            ++histogram[4];
          }
        } else if (occupancy_value > 0) {
          costmap.data[idx] = 100;
          min_cost = std::min(min_cost, 100);
          max_cost = std::max(max_cost, 100);
          total_cost += 100;
          ++known_cost_cells;
          ++histogram[4];
        } else {
          costmap.data[idx] = -1;
          ++unknown_cells;
        }
      }
    }

    if (known_cost_cells == 0) {
      min_cost = 0;
      max_cost = 0;
    }

    const double mean_cost = known_cost_cells > 0 ?
      static_cast<double>(total_cost) / static_cast<double>(known_cost_cells) :
      0.0;
    logStats(min_cost, max_cost, mean_cost, histogram, unknown_cells);

    costmap_pub_->publish(costmap);
    visual_pub_->publish(costmap);
  }

  bool printed_grid_info_{false};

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
