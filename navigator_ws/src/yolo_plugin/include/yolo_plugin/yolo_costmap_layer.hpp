#ifndef YOLO_PLUGIN__YOLO_COSTMAP_LAYER_HPP_
#define YOLO_PLUGIN__YOLO_COSTMAP_LAYER_HPP_

#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"

namespace yolo_plugin
{

class YoloCostmapLayer : public nav2_costmap_2d::Layer
{
public:
  YoloCostmapLayer();
  ~YoloCostmapLayer() override;

  void onInitialize() override;

  void updateBounds(
    double robot_x,
    double robot_y,
    double robot_yaw,
    double * min_x,
    double * min_y,
    double * max_x,
    double * max_y) override;

  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid,
    int min_i,
    int min_j,
    int max_i,
    int max_j) override;

  void reset() override;

  bool isClearable() override;

  void activate() override;
  void deactivate() override;

private:
  void occupancyCallback(
    const nav_msgs::msg::OccupancyGrid::SharedPtr msg);

  void costmapCallback(
    const nav_msgs::msg::OccupancyGrid::SharedPtr msg);

  void transformWorker();

  bool sourceDataValid(
    const nav_msgs::msg::OccupancyGrid & occupancy,
    const nav_msgs::msg::OccupancyGrid & costmap) const;

  // Pair input grids by their shared source timestamp. Call with data_mutex_ held.
  void trySynchronizePendingLocked();

  static double yawFromQuaternion(
    const geometry_msgs::msg::Quaternion & q);

  static void gridCellToWorld(
    const nav_msgs::msg::OccupancyGrid & grid,
    int mx,
    int my,
    double & wx,
    double & wy);

  static bool worldToGridCell(
    const nav_msgs::msg::OccupancyGrid & grid,
    double wx,
    double wy,
    int & mx,
    int & my);

  static void expandBoundsWithGrid(
    const nav_msgs::msg::OccupancyGrid & grid,
    double * min_x,
    double * min_y,
    double * max_x,
    double * max_y);

  std::string occupancy_topic_;
  std::string costmap_topic_;

  // <= 0 latches the newest matched road result; a positive value expires it.
  double observation_timeout_{0.0};

  std::string global_frame_;

  rclcpp::Clock::SharedPtr clock_;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr
    occupancy_sub_;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr
    costmap_sub_;

  std::condition_variable transform_condition_;
  std::thread transform_worker_;
  bool stop_transform_worker_{false};
  std::uint64_t latest_pair_generation_{0};
  std::uint64_t transform_request_generation_{0};
  std::uint64_t transform_cache_generation_{0};
  bool have_cached_transform_{false};
  geometry_msgs::msg::TransformStamped cached_source_to_global_;
  nav_msgs::msg::OccupancyGrid::SharedPtr applied_occupancy_;
  nav_msgs::msg::OccupancyGrid::SharedPtr applied_costmap_;
  geometry_msgs::msg::TransformStamped applied_source_to_global_;
  rclcpp::Time applied_pair_time_;

  // Latest atomically matched source-grid pair.
  nav_msgs::msg::OccupancyGrid::SharedPtr latest_occupancy_;
  nav_msgs::msg::OccupancyGrid::SharedPtr latest_costmap_;

  // Pending inputs are not consumed until their header stamps match exactly.
  nav_msgs::msg::OccupancyGrid::SharedPtr pending_occupancy_;
  nav_msgs::msg::OccupancyGrid::SharedPtr pending_costmap_;

  // A fixed pair is latched in updateBounds() and reused in updateCosts()
  // so one Nav2 update cycle cannot mix different camera frames.
  nav_msgs::msg::OccupancyGrid::SharedPtr cycle_occupancy_;
  nav_msgs::msg::OccupancyGrid::SharedPtr cycle_costmap_;
  // Timestamp carried by the matched source grids (the camera acquisition
  // time), rather than the wall/ROS time at which the pair reached this layer.
  rclcpp::Time last_pair_time_;
  rclcpp::Time cycle_pair_time_;

  // Keep old world-space grid bounds for one update after the source grid moves,
  // so cells that leave the rolling source grid are reset and reinflated cleanly.
  bool have_previous_bounds_{false};
  double previous_min_x_{0.0};
  double previous_min_y_{0.0};
  double previous_max_x_{0.0};
  double previous_max_y_{0.0};

  mutable std::mutex data_mutex_;
};

}  // namespace yolo_plugin

#endif  // YOLO_PLUGIN__YOLO_COSTMAP_LAYER_HPP_
