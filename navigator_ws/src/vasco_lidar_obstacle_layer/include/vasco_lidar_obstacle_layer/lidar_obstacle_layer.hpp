#ifndef VASCO_LIDAR_OBSTACLE_LAYER__LIDAR_OBSTACLE_LAYER_HPP_
#define VASCO_LIDAR_OBSTACLE_LAYER__LIDAR_OBSTACLE_LAYER_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace vasco_lidar_obstacle_layer
{

class LidarObstacleLayer : public nav2_costmap_2d::Layer
{
public:
  LidarObstacleLayer();

  void onInitialize() override;

  void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y, double * max_x, double * max_y) override;

  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid,
    int min_i, int min_j, int max_i, int max_j) override;

  void reset() override;
  bool isClearable() override;
  void activate() override;
  void deactivate() override;

private:
  struct ObstaclePoint
  {
    double x{0.0};
    double y{0.0};
  };

  void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void roadMaskCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);

  static int compareStamps(
    const builtin_interfaces::msg::Time & a,
    const builtin_interfaces::msg::Time & b);

  bool isRoadPoint(
    const nav_msgs::msg::OccupancyGrid & road_mask,
    const geometry_msgs::msg::TransformStamped & global_to_road,
    bool road_frame_is_global,
    double global_x, double global_y) const;

  unsigned char inflationCost(double distance_m) const;

  std::string pointcloud_topic_;
  std::string road_mask_topic_;
  std::string global_frame_;

  double observation_timeout_{0.50};
  double inflation_radius_{0.35};
  int inflation_max_cost_{89};
  double inflation_decay_{3.0};
  double min_obstacle_height_{-0.10};
  double max_obstacle_height_{2.0};
  double tf_lookup_timeout_{0.10};

  rclcpp::Clock::SharedPtr clock_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr road_mask_sub_;

  sensor_msgs::msg::PointCloud2::SharedPtr latest_cloud_;
  nav_msgs::msg::OccupancyGrid::SharedPtr latest_road_mask_;
  rclcpp::Time last_cloud_received_{0, 0, RCL_ROS_TIME};

  // Per-update snapshot shared between updateBounds() and updateCosts().
  std::vector<ObstaclePoint> cycle_obstacles_;
  nav_msgs::msg::OccupancyGrid::SharedPtr cycle_road_mask_;
  geometry_msgs::msg::TransformStamped cycle_global_to_road_;
  bool cycle_road_frame_is_global_{false};
  bool cycle_valid_{false};

  // Last successfully transformed point cloud. A brief TF lookup failure does
  // not erase currently marked obstacles; the cache expires with the cloud timeout.
  std::vector<ObstaclePoint> cached_obstacles_;
  nav_msgs::msg::OccupancyGrid::SharedPtr cached_road_mask_;
  geometry_msgs::msg::TransformStamped cached_global_to_road_;
  bool cached_road_frame_is_global_{false};
  bool have_cached_cycle_{false};
  rclcpp::Time last_successful_cycle_time_{0, 0, RCL_ROS_TIME};

  // Previous obstacle bounds are included for one cycle to clear disappeared
  // obstacle marks from the rolling master costmap.
  bool have_previous_bounds_{false};
  double previous_min_x_{0.0};
  double previous_min_y_{0.0};
  double previous_max_x_{0.0};
  double previous_max_y_{0.0};

  std::mutex data_mutex_;
};

}  // namespace vasco_lidar_obstacle_layer

#endif  // VASCO_LIDAR_OBSTACLE_LAYER__LIDAR_OBSTACLE_LAYER_HPP_
