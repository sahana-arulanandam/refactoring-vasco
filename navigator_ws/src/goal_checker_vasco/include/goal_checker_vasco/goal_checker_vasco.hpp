#ifndef GOAL_CHECKER_VASCO__GOAL_CHECKER_VASCO_HPP_
#define GOAL_CHECKER_VASCO__GOAL_CHECKER_VASCO_HPP_

#include <chrono>
#include <memory>
#include <mutex>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_controller/plugins/simple_goal_checker.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"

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
  void matchedPoseCallback(
    const geometry_msgs::msg::PoseStamped::SharedPtr msg);

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::string plugin_name_;
  std::string global_frame_;
  double matched_pose_timeout_{1.0};
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr
    matched_pose_sub_;

  std::mutex matched_pose_mutex_;
  geometry_msgs::msg::PoseStamped matched_pose_;
  std::chrono::steady_clock::time_point matched_pose_received_at_{};
  bool have_matched_pose_{false};
};

}  // namespace goal_checker_vasco

#endif  // GOAL_CHECKER_VASCO__GOAL_CHECKER_VASCO_HPP_
