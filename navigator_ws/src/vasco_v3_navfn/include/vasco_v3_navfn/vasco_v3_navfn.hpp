#ifndef VASCO_V3_NAVFN__VASCO_V3_NAVFN_HPP_
#define VASCO_V3_NAVFN__VASCO_V3_NAVFN_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_navfn_planner/navfn.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"
#include "vasco_msgs/msg/route.hpp"

namespace vasco_v3_navfn
{

class VascoV3Navfn : public nav2_core::GlobalPlanner
{
public:
  VascoV3Navfn() = default;
  ~VascoV3Navfn() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) override;

private:
  void routeCallback(
    const vasco_msgs::msg::Route::SharedPtr msg);

  void graphPathCallback(
    const nav_msgs::msg::Path::SharedPtr msg);

  void matchedPoseCallback(
    const geometry_msgs::msg::PoseStamped::SharedPtr msg);

  void buildOsmCostField();

  std::string name_;

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;

  nav2_costmap_2d::Costmap2D * costmap_{nullptr};

  std::string global_frame_;

  std::unique_ptr<nav2_navfn_planner::NavFn> navfn_;

  // ------------------------------------------------------------
  // OSM preference
  // ------------------------------------------------------------

  rclcpp::Subscription<vasco_msgs::msg::Route>::SharedPtr route_sub_;

  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr graph_path_sub_;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr matched_pose_sub_;

  nav_msgs::msg::Path latest_graph_path_;

  vasco_msgs::msg::Route latest_route_;

  geometry_msgs::msg::PoseStamped latest_matched_pose_;

  uint32_t latest_route_id_{0};

  bool have_route_{false};
  bool have_graph_path_{false};

  bool have_matched_pose_{false};

  std::mutex route_mutex_;

  // Cached OSM preference field.
  //
  // One byte per costmap cell. This contains ONLY the additional
  // OSM preference cost. The live Nav2 costmap is still copied
  // fresh on every planning cycle.
  std::vector<unsigned char> osm_cost_penalty_;

  unsigned int osm_field_size_x_{0};
  unsigned int osm_field_size_y_{0};

  bool osm_field_valid_{false};

  double osm_route_weight_{40.0};

  double osm_route_sigma_{2.5};

  double osm_corridor_width_{10.0};

  double route_lookahead_m_{100.0};

  double matched_pose_tolerance_m_{2.0};

  double route_off_corridor_penalty_{180.0};

  bool osm_preference_enabled_{true};
};

}  // namespace vasco_v3_navfn

#endif  // VASCO_V3_NAVFN__VASCO_V3_NAVFN_HPP_
