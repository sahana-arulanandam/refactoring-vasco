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
    const std::array<int, 5> & histogram)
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
      "81-100  : %d cells",
      min_cost,
      max_cost,
      mean_cost,
      histogram[0],
      histogram[1],
      histogram[2],
      histogram[3],
      histogram[4]);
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
    cv::Mat inverse_mask(height, width, CV_8UC1, cv::Scalar(0));

    for (int y = 0; y < height; ++y) {
      auto * road_row = road_mask.ptr<uint8_t>(y);
      auto * inverse_row = inverse_mask.ptr<uint8_t>(y);
      const std::size_t row_offset = static_cast<std::size_t>(y) *
        static_cast<std::size_t>(width);
      for (int x = 0; x < width; ++x) {
        const bool is_road = msg->data[row_offset + static_cast<std::size_t>(x)] == 0;
        road_row[x] = is_road ? 255 : 0;
        inverse_row[x] = is_road ? 0 : 255;
      }
    }

    const cv::Mat inside_distance = paddedDistanceTransform(road_mask);
    const cv::Mat outside_distance = paddedDistanceTransform(inverse_mask);

    double max_inside_distance = 0.0;
    double max_outside_distance = 0.0;
    cv::minMaxLoc(inside_distance, nullptr, &max_inside_distance, nullptr, nullptr, road_mask);
    cv::minMaxLoc(outside_distance, nullptr, &max_outside_distance, nullptr, nullptr, inverse_mask);

    nav_msgs::msg::OccupancyGrid costmap = *msg;
    costmap.data.assign(expected_size, 100);

    int min_cost = std::numeric_limits<int>::max();
    int max_cost = std::numeric_limits<int>::min();
    long long total_cost = 0;
    std::array<int, 5> histogram{{0, 0, 0, 0, 0}};

    for (int y = 0; y < height; ++y) {
      const auto * road_row = road_mask.ptr<uint8_t>(y);
      const auto * inside_row = inside_distance.ptr<float>(y);
      const auto * outside_row = outside_distance.ptr<float>(y);
      const std::size_t row_offset = static_cast<std::size_t>(y) *
        static_cast<std::size_t>(width);

      for (int x = 0; x < width; ++x) {
        const std::size_t idx = row_offset + static_cast<std::size_t>(x);
        int cost = 100;

        if (road_row[x] != 0) {
          double inside_norm = 0.0;
          if (max_inside_distance > 1e-6) {
            inside_norm = static_cast<double>(inside_row[x]) / max_inside_distance;
          }
          inside_norm = clampUnit(inside_norm);
          cost = static_cast<int>(std::lround(50.0 * std::pow(1.0 - inside_norm, 2.0)));
        } else {
          double outside_norm = 1.0;
          if (max_outside_distance > 1e-6) {
            outside_norm = static_cast<double>(outside_row[x]) / max_outside_distance;
          }
          outside_norm = clampUnit(outside_norm);
          cost = static_cast<int>(std::lround(50.0 + 50.0 * (1.0 - std::exp(-3.0 * outside_norm))));
          if (outside_norm >= 0.999) {
            cost = 100;
          }
        }

        cost = clampCost(cost);
        costmap.data[idx] = static_cast<int8_t>(cost);
        min_cost = std::min(min_cost, cost);
        max_cost = std::max(max_cost, cost);
        total_cost += cost;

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
      }
    }

    const double mean_cost = static_cast<double>(total_cost) /
      static_cast<double>(expected_size);
    logStats(min_cost, max_cost, mean_cost, histogram);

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
