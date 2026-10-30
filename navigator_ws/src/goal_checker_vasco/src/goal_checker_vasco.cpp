#include "goal_checker_vasco/goal_checker_vasco.hpp"

#include "pluginlib/class_list_macros.hpp"

#include <cstdint>
#include <functional>
#include <mutex>
#include <string>

namespace goal_checker_vasco
{

void GoalCheckerVasco::initialize(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  const std::string & plugin_name,
  const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;
  plugin_name_ = plugin_name;

  // Preserve standard Nav2 goal-checker initialization,
  // including XY/yaw tolerances and parameter handling.
  nav2_controller::SimpleGoalChecker::initialize(
    parent,
    plugin_name,
    costmap_ros);

  auto node = parent.lock();

  if (!node) {
    return;
  }

  // Match the planner publisher's QoS.
  // TRANSIENT_LOCAL allows late subscribers to receive the latest status.
  route_status_sub_ =
    node->create_subscription<vasco_msgs::msg::VascoRouteStatus>(
      "/vasco_route_status",
      rclcpp::QoS(1).reliable().transient_local(),
      std::bind(
        &GoalCheckerVasco::routeStatusCallback,
        this,
        std::placeholders::_1));

  RCLCPP_INFO(
    node->get_logger(),
    "GoalCheckerVasco (%s): subscribed to /vasco_route_status",
    plugin_name_.c_str());
}


void GoalCheckerVasco::reset()
{
  // Reset the standard Nav2 goal-checker state.
  // The cached VASCO route status is intentionally preserved.
  nav2_controller::SimpleGoalChecker::reset();
}


void GoalCheckerVasco::routeStatusCallback(
  const vasco_msgs::msg::VascoRouteStatus::SharedPtr msg)
{
  if (!msg) {
    return;
  }

  {
    std::lock_guard<std::mutex> lock(route_status_mutex_);

    route_status_route_id_ = msg->route_id;
    route_status_active_ = msg->active;
    route_status_consumed_ = msg->consumed;
    have_route_status_ = true;
  }

  auto node = node_.lock();

  if (node) {
    RCLCPP_DEBUG(
      node->get_logger(),
      "GoalCheckerVasco (%s): route_id=%u, active=%s, consumed=%s",
      plugin_name_.c_str(),
      static_cast<unsigned int>(msg->route_id),
      msg->active ? "true" : "false",
      msg->consumed ? "true" : "false");
  }
}


bool GoalCheckerVasco::isGoalReached(
  const geometry_msgs::msg::Pose & query_pose,
  const geometry_msgs::msg::Pose & goal_pose,
  const geometry_msgs::msg::Twist & velocity)
{
  bool have_status = false;
  bool route_active = false;
  bool route_consumed = false;
  uint32_t route_id = 0;

  {
    std::lock_guard<std::mutex> lock(route_status_mutex_);

    have_status = have_route_status_;
    route_active = route_status_active_;
    route_consumed = route_status_consumed_;
    route_id = route_status_route_id_;
  }

  // ------------------------------------------------------------
  // VASCO route-aware goal completion
  //
  // Active + not consumed:
  //   The ordered VASCO route still has progress remaining.
  //   Do not report the navigation goal as reached.
  //
  // Active + consumed:
  //   The planner has declared the route complete using its
  //   matched-pose progress logic.
  //   Accept completion without requiring the robot to reach
  //   the exact OSM endpoint coordinate.
  //
  // No status or inactive route:
  //   Preserve standard Nav2 SimpleGoalChecker behavior.
  // ------------------------------------------------------------

  if (have_status && route_active) {
    if (!route_consumed) {
      auto node = node_.lock();

      if (node) {
        RCLCPP_DEBUG(
          node->get_logger(),
          "GoalCheckerVasco (%s): route_id=%u is active and not "
          "consumed; blocking goal completion",
          plugin_name_.c_str(),
          static_cast<unsigned int>(route_id));
      }

      return false;
    }

    // The VASCO planner has consumed the active route.
    // Do not delegate to SimpleGoalChecker: its exact goal-pose
    // tolerance check could keep the robot pursuing an off-road
    // OSM endpoint.
    auto node = node_.lock();

    if (node) {
      RCLCPP_INFO(
        node->get_logger(),
        "GoalCheckerVasco (%s): VASCO route_id=%u consumed; "
        "accepting navigation goal completion",
        plugin_name_.c_str(),
        static_cast<unsigned int>(route_id));
    }

    return true;
  }

  // No active VASCO route is reported.
  // Use the standard Nav2 behavior.
  return nav2_controller::SimpleGoalChecker::isGoalReached(
    query_pose,
    goal_pose,
    velocity);
}


bool GoalCheckerVasco::getTolerances(
  geometry_msgs::msg::Pose & pose_tolerance,
  geometry_msgs::msg::Twist & vel_tolerance)
{
  return nav2_controller::SimpleGoalChecker::getTolerances(
    pose_tolerance,
    vel_tolerance);
}

}  // namespace goal_checker_vasco

PLUGINLIB_EXPORT_CLASS(
  goal_checker_vasco::GoalCheckerVasco,
  nav2_core::GoalChecker)
