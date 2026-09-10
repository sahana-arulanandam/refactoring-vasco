#ifndef VASCO_NAV2_PLANNER__VASCO_PLANNER_HPP_
#define VASCO_NAV2_PLANNER__VASCO_PLANNER_HPP_

#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"
#include "vasco_msgs/msg/road_state.hpp"
#include "vasco_msgs/msg/road_state_array.hpp"
#include "vasco_msgs/msg/route.hpp"

namespace vasco_nav2_planner
{

// Simple 2D point used for all internal geometry work. The planner is
// purely planar (x, y); z is always written as 0.0 in the output Path.
struct Point2D
{
  double x{0.0};
  double y{0.0};
};

// One contiguous stretch of the local horizon contributed by a single
// route segment. Used only for diagnostics/logging.
struct SegmentContribution
{
  int segment_id{-1};
  int8_t direction{1};
  uint8_t status_used{0};
  std::size_t point_count{0};
};

class VascoPlanner : public nav2_core::GlobalPlanner
{
public:
  VascoPlanner() = default;
  ~VascoPlanner() override = default;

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
  using LifecycleNode = rclcpp_lifecycle::LifecycleNode;

  // ---- Subscriptions -----------------------------------------------
  void routeCallback(const vasco_msgs::msg::Route::SharedPtr msg);
  void roadStatesCallback(const vasco_msgs::msg::RoadStateArray::SharedPtr msg);
  void matchedPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);

  // ---- Core planning pipeline ---------------------------------------
  // Builds a path from the latest /route + /road_states data that
  // always terminates at the real Nav2 `goal`. The first
  // ~local_horizon_m_ (default 8 m) is trusted RoadState centreline
  // geometry, rebuilt fresh from the current matched pose on every
  // call. Beyond that trusted horizon there is no usable OSM geometry
  // (/route carries topology only -- segment_ids/segment_directions,
  // no coordinates), so the remainder is a single straight-line
  // extension from the end of the trusted horizon to `goal`, unless
  // `goal` already falls within the trusted horizon, in which case the
  // path simply terminates there instead. Returns an empty
  // nav_msgs::msg::Path (with an informative log) whenever the required
  // data is not yet available or is unusable. Never falls back to
  // OSM/RoadGraph geometry.
  //nav_msgs::msg::Path planLocalPath(const geometry_msgs::msg::PoseStamped & goal);
nav_msgs::msg::Path planLocalPath();
  // All of the following operate on an already-captured snapshot of
  // /road_states (see planLocalPath) rather than the live mutex-guarded
  // member, so that one planning pass sees one consistent set of data.

  // Finds the RoadState flagged is_current_segment == true.
  // Returns std::nullopt if none is currently known.
  static std::optional<vasco_msgs::msg::RoadState> findCurrentRoadState(
    const std::unordered_map<int, vasco_msgs::msg::RoadState> & road_states);

  // Finds the index of `segment_id` within route.segment_ids.
  // Returns std::nullopt if not present in the route.
  static std::optional<std::size_t> findRouteIndex(
    const vasco_msgs::msg::Route & route, int segment_id);

  // Looks up the usable RoadState for a segment. road_states_ is built
  // by roadStatesCallback() such that, whenever the array contains more
  // than one entry for a given segment_id, the STATUS_MATCHED entry is
  // kept over STATUS_PARTIAL, and STATUS_PARTIAL is kept over
  // STATUS_NOT_OBSERVED. So here we only need to reject unusable
  // (STATUS_NOT_OBSERVED / missing) entries. Returns std::nullopt if no
  // usable state exists.
  static std::optional<vasco_msgs::msg::RoadState> findUsableRoadState(
    const std::unordered_map<int, vasco_msgs::msg::RoadState> & road_states, int segment_id);

  // Converts a RoadState centreline (geometry_msgs/Pose[]) to Point2D.
  static std::vector<Point2D> centrelineToPoints(const vasco_msgs::msg::RoadState & state);

  // Reverses point order in place when direction == -1; no-op for +1.
  static std::vector<Point2D> applyDirection(std::vector<Point2D> points, int8_t direction);

  // Projects `target` onto the polyline `points`, returning the closest
  // point on any edge (clamped to the edge, matching
  // closest_point_on_polyline in nav.py).
  static Point2D closestPointOnPolyline(const std::vector<Point2D> & points, const Point2D & target);

  // Returns the index of the polyline edge whose projection of `target`
  // is closest (matching project_to_polyline_index in nav.py).
  static std::size_t projectToPolylineIndex(
    const std::vector<Point2D> & points, const Point2D & target);

  static double distance(const Point2D & a, const Point2D & b);

  // Removes consecutive points closer than `threshold` (default 0.05 m).
  static std::vector<Point2D> removeDuplicatePoints(
    const std::vector<Point2D> & points, double threshold);

  // Resamples a polyline to even spacing (default 0.25 m), preserving
  // the first and last points exactly.
  static std::vector<Point2D> resamplePath(const std::vector<Point2D> & points, double spacing);

  // Builds the final nav_msgs::msg::Path with geometry-derived yaw on
  // every pose. Orientation is never copied from start/matched/goal.
  nav_msgs::msg::Path makePath(const std::vector<Point2D> & points) const;

  LifecycleNode::SharedPtr node_;
  std::string name_;
  std::string global_frame_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;

  rclcpp::Subscription<vasco_msgs::msg::Route>::SharedPtr route_sub_;
  rclcpp::Subscription<vasco_msgs::msg::RoadStateArray>::SharedPtr road_states_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr matched_pose_sub_;

  mutable std::mutex route_mutex_;
  vasco_msgs::msg::Route latest_route_{};
  bool has_route_{false};

  mutable std::mutex road_states_mutex_;
  std::unordered_map<int, vasco_msgs::msg::RoadState> road_states_;

  // Stored for completeness/diagnostics only. The geometric planning
  // start is always RoadState.matched_pose from the current segment,
  // never this topic and never Nav2's `start` argument.
  mutable std::mutex matched_pose_mutex_;
  geometry_msgs::msg::PoseStamped latest_matched_pose_{};
  bool has_matched_pose_{false};

  double local_horizon_m_{8.0};
  double duplicate_point_epsilon_m_{0.05};
  double resample_spacing_m_{0.25};
};

}  // namespace vasco_nav2_planner

#endif  // VASCO_NAV2_PLANNER__VASCO_PLANNER_HPP_


