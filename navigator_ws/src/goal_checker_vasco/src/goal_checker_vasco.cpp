#include "goal_checker_vasco/goal_checker_vasco.hpp"

#include "pluginlib/class_list_macros.hpp"

namespace goal_checker_vasco
{

void GoalCheckerVasco::initialize(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  const std::string & plugin_name,
  const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;
  plugin_name_ = plugin_name;

  // Reuse all of Nav2 SimpleGoalChecker's normal parameters,
  // tolerance handling, and dynamic parameter behavior.
  nav2_controller::SimpleGoalChecker::initialize(
    parent,
    plugin_name,
    costmap_ros);

  auto node = parent.lock();

  if (!node) {
    return;
  }

  // Same QoS as VascoV3Navfn's publisher: reliable + transient_local
  // so a goal checker created/subscribed after the planner has
  // already published a status still receives the latest one (rather
  // than being stuck with have_route_status_=false indefinitely).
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
    "GoalCheckerVasco (%s) subscribed to /vasco_route_status",
    plugin_name_.c_str());
}

void GoalCheckerVasco::reset()
{
  // Only SimpleGoalChecker's own XY/yaw-check state is reset here.
  // The cached VASCO route status is planner route-execution state,
  // not controller-check state, and must survive a controller reset
  // unchanged -- in particular, a reset() must never be able to erase
  // a previously-confirmed consumed=true.
  nav2_controller::SimpleGoalChecker::reset();
}

void GoalCheckerVasco::routeStatusCallback(
  const vasco_msgs::msg::VascoRouteStatus::SharedPtr msg)
{
  if (!msg) {
    return;
  }

  std::lock_guard<std::mutex> lock(route_status_mutex_);

  route_status_route_id_ = msg->route_id;
  route_status_active_ = msg->active;
  route_status_consumed_ = msg->consumed;
  have_route_status_ = true;
}

bool GoalCheckerVasco::isGoalReached(
  const geometry_msgs::msg::Pose & query_pose,
  const geometry_msgs::msg::Pose & goal_pose,
  const geometry_msgs::msg::Twist & velocity)
{
  // ------------------------------------------------------------
  // Central behavior:
  //
  //   if we have a route status AND route is active AND route is NOT
  //   consumed:
  //       return false
  //   otherwise:
  //       return SimpleGoalChecker::isGoalReached(...)
  //
  // This never compares query_pose/goal_pose against OSM segment
  // geometry -- that decision belongs entirely to VascoV3Navfn. It
  // also never blocks indefinitely: with no status yet received
  // (have_route_status_=false) or with active=false, this falls
  // straight through to normal SimpleGoalChecker behavior.
  // ------------------------------------------------------------

  bool block_intermediate_success = false;

  {
    std::lock_guard<std::mutex> lock(route_status_mutex_);

    block_intermediate_success =
      have_route_status_ && route_status_active_ && !route_status_consumed_;
  }

  if (block_intermediate_success) {
    auto node = node_.lock();

    if (node) {
      RCLCPP_DEBUG(
        node->get_logger(),
        "GoalCheckerVasco (%s): blocking goal-reached -- VASCO route "
        "is active and not yet consumed",
        plugin_name_.c_str());
    }

    return false;
  }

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
