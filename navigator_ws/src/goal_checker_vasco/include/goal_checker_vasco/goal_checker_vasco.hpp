#ifndef GOAL_CHECKER_VASCO__GOAL_CHECKER_VASCO_HPP_
#define GOAL_CHECKER_VASCO__GOAL_CHECKER_VASCO_HPP_

#include <memory>
#include <string>

#include "nav2_controller/plugins/simple_goal_checker.hpp"
#include "rclcpp/rclcpp.hpp"

namespace goal_checker_vasco
{

class GoalCheckerVasco : public nav2_controller::SimpleGoalChecker
{
public:
  GoalCheckerVasco() = default;
  ~GoalCheckerVasco() override = default;

  void initialize(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    const std::string & plugin_name,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void reset() override;

  bool isGoalReached(
    const geometry_msgs::msg::Pose & query_pose,
    const geometry_msgs::msg::Pose & goal_pose,
    const geometry_msgs::msg::Twist & velocity) override;

  bool getTolerances(
    geometry_msgs::msg::Pose & pose_tolerance,
    geometry_msgs::msg::Twist & vel_tolerance) override;

private:
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::string plugin_name_;
};

}  // namespace goal_checker_vasco

#endif  // GOAL_CHECKER_VASCO__GOAL_CHECKER_VASCO_HPP_
