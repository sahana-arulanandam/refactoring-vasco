#include "goal_checker_vasco/goal_checker_vasco.hpp"

#include <cmath>
#include <functional>
#include <stdexcept>

#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/exceptions.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace goal_checker_vasco
{

void GoalCheckerVasco::initialize(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  const std::string & plugin_name,
  const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;
  plugin_name_ = plugin_name;

  nav2_controller::SimpleGoalChecker::initialize(
    parent,
    plugin_name,
    costmap_ros);

  auto node = parent.lock();
  if (!node) {
    throw std::runtime_error(
            "GoalCheckerVasco: failed to lock lifecycle node");
  }
  if (!costmap_ros) {
    throw std::runtime_error(
            "GoalCheckerVasco: costmap is required to determine the map frame");
  }

  global_frame_ = costmap_ros->getGlobalFrameID();
  tf_buffer_ = costmap_ros->getTfBuffer();
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".matched_pose_timeout", rclcpp::ParameterValue(1.0));
  node->get_parameter(
    plugin_name_ + ".matched_pose_timeout", matched_pose_timeout_);
  if (!std::isfinite(matched_pose_timeout_) || matched_pose_timeout_ <= 0.0) {
    throw std::runtime_error(
            "GoalCheckerVasco matched_pose_timeout must be finite and positive");
  }

  matched_pose_sub_ =
    node->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/matched_pose",
    rclcpp::QoS(10),
    std::bind(
      &GoalCheckerVasco::matchedPoseCallback,
      this,
      std::placeholders::_1));

  RCLCPP_INFO(
    node->get_logger(),
    "GoalCheckerVasco (%s): using fresh /matched_pose in frame '%s' "
    "with timeout %.2f s",
    plugin_name_.c_str(), global_frame_.c_str(), matched_pose_timeout_);
}

void GoalCheckerVasco::reset()
{
  nav2_controller::SimpleGoalChecker::reset();
}

void GoalCheckerVasco::matchedPoseCallback(
  const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  if (!msg) {
    return;
  }

  if (msg->header.frame_id.empty()) {
    return;
  }

  const auto & pose = msg->pose;
  if (!std::isfinite(pose.position.x) || !std::isfinite(pose.position.y) ||
    !std::isfinite(pose.position.z) || !std::isfinite(pose.orientation.x) ||
    !std::isfinite(pose.orientation.y) || !std::isfinite(pose.orientation.z) ||
    !std::isfinite(pose.orientation.w) ||
    std::hypot(
      std::hypot(pose.orientation.x, pose.orientation.y),
      std::hypot(pose.orientation.z, pose.orientation.w)) <= 1e-12)
  {
    return;
  }

  {
    std::lock_guard<std::mutex> lock(matched_pose_mutex_);
    matched_pose_ = *msg;
    matched_pose_received_at_ = std::chrono::steady_clock::now();
    have_matched_pose_ = true;
  }
}

bool GoalCheckerVasco::isGoalReached(
  const geometry_msgs::msg::Pose & /*query_pose*/,
  const geometry_msgs::msg::Pose & goal_pose,
  const geometry_msgs::msg::Twist & velocity)
{
  geometry_msgs::msg::PoseStamped matched_pose;
  std::chrono::steady_clock::time_point received_at;
  {
    std::lock_guard<std::mutex> lock(matched_pose_mutex_);
    if (!have_matched_pose_) {
      return false;
    }
    matched_pose = matched_pose_;
    received_at = matched_pose_received_at_;
  }

  const auto age = std::chrono::steady_clock::now() - received_at;
  if (age > std::chrono::duration<double>(matched_pose_timeout_)) {
    return false;
  }

  if (!tf_buffer_) {
    return false;
  }

  try {
    const auto matched_pose_in_costmap_frame =
      tf_buffer_->transform(matched_pose, global_frame_, tf2::durationFromSec(0.0));
    return nav2_controller::SimpleGoalChecker::isGoalReached(
      matched_pose_in_costmap_frame.pose,
      goal_pose,
      velocity);
  } catch (const tf2::TransformException & ex) {
    auto node = node_.lock();
    if (node) {
      RCLCPP_WARN_THROTTLE(
        node->get_logger(),
        *node->get_clock(),
        2000,
        "GoalCheckerVasco (%s): cannot transform fresh /matched_pose from '%s' "
        "to '%s': %s",
        plugin_name_.c_str(), matched_pose.header.frame_id.c_str(),
        global_frame_.c_str(), ex.what());
    }
    return false;
  }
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
