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
}

void GoalCheckerVasco::reset()
{
  nav2_controller::SimpleGoalChecker::reset();
}

bool GoalCheckerVasco::isGoalReached(
  const geometry_msgs::msg::Pose & query_pose,
  const geometry_msgs::msg::Pose & goal_pose,
  const geometry_msgs::msg::Twist & velocity)
{
  // Temporary behavior:
  // behave exactly like Nav2 SimpleGoalChecker.
  //
  // We will replace this with VASCO route-consumed logic next.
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
