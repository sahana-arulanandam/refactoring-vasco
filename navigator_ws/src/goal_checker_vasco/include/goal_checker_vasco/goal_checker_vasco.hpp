#ifndef GOAL_CHECKER_VASCO__GOAL_CHECKER_VASCO_HPP_
#define GOAL_CHECKER_VASCO__GOAL_CHECKER_VASCO_HPP_

#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

#include "nav2_controller/plugins/simple_goal_checker.hpp"
#include "rclcpp/rclcpp.hpp"
#include "vasco_msgs/msg/vasco_route_status.hpp"

namespace goal_checker_vasco
{

// ------------------------------------------------------------
// GoalCheckerVasco
//
// Owns exactly one decision: "should this current controller path be
// considered complete?"
//
// It does this by listening to /vasco_route_status, published by
// VascoV3Navfn, which is the sole authority on ordered OSM route
// progress. GoalCheckerVasco never reconstructs that progress itself
// (no /matched_pose, no /route_segments, no OSM geometry comparisons
// here) -- it only ever reacts to the cached (route_id, active,
// consumed) tuple most recently received.
//
// Semantics of that cached state (see isGoalReached()):
//   active=false                 -> behave exactly like
//                                    SimpleGoalChecker.
//   active=true,  consumed=false -> ordered route still has segments
//                                    remaining; never report the goal
//                                    as reached.
//   active=true,  consumed=true  -> ordered route fully consumed;
//                                    defer to normal SimpleGoalChecker
//                                    XY/yaw tolerance checking against
//                                    the real, final goal.
// ------------------------------------------------------------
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
  void routeStatusCallback(
    const vasco_msgs::msg::VascoRouteStatus::SharedPtr msg);

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::string plugin_name_;

  rclcpp::Subscription<vasco_msgs::msg::VascoRouteStatus>::SharedPtr
    route_status_sub_;

  // ------------------------------------------------------------
  // Cached copy of the most recent /vasco_route_status message.
  //
  // This is planner route-execution state, owned by VascoV3Navfn --
  // GoalCheckerVasco only ever mirrors it. In particular, reset()
  // (SimpleGoalChecker's own XY/yaw-check reset) must never clear
  // this: a controller reset must not be able to erase a
  // previously-confirmed consumed=true.
  // ------------------------------------------------------------
  std::mutex route_status_mutex_;

  uint32_t route_status_route_id_{0};
  bool route_status_active_{false};
  bool route_status_consumed_{false};

  // False until the first /vasco_route_status message has been
  // received. While false, isGoalReached() must fall back to normal
  // SimpleGoalChecker behavior rather than permanently blocking
  // navigation.
  bool have_route_status_{false};
};

}  // namespace goal_checker_vasco

#endif  // GOAL_CHECKER_VASCO__GOAL_CHECKER_VASCO_HPP_
