#ifndef YOLO_PLUGIN__YOLO_COSTMAP_LAYER_HPP_
#define YOLO_PLUGIN__YOLO_COSTMAP_LAYER_HPP_

#include <memory>
#include <mutex>
#include <string>

#include "nav2_costmap_2d/layer.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"

namespace yolo_plugin
{

class YoloCostmapLayer : public nav2_costmap_2d::Layer
{
public:
  YoloCostmapLayer();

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

  bool sourceDataValid(
    const nav_msgs::msg::OccupancyGrid & occupancy,
    const nav_msgs::msg::OccupancyGrid & costmap) const;

  bool isFresh() const;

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

  double observation_timeout_{0.75};

  std::string global_frame_;

  rclcpp::Clock::SharedPtr clock_;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr
    occupancy_sub_;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr
    costmap_sub_;

  nav_msgs::msg::OccupancyGrid::SharedPtr latest_occupancy_;
  nav_msgs::msg::OccupancyGrid::SharedPtr latest_costmap_;

  rclcpp::Time last_occupancy_time_;
  rclcpp::Time last_costmap_time_;

  mutable std::mutex data_mutex_;
};

}  // namespace yolo_plugin

#endif  // YOLO_PLUGIN__YOLO_COSTMAP_LAYER_HPP_
