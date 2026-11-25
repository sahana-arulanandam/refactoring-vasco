#ifndef VASCO_V3_NAVFN__VASCO_V3_NAVFN_HPP_
#define VASCO_V3_NAVFN__VASCO_V3_NAVFN_HPP_

#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "vasco_msgs/msg/vasco_route_status.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_navfn_planner/navfn.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"
#include "vasco_msgs/msg/route_segments.hpp"

namespace vasco_v3_navfn
{

// ------------------------------------------------------------
// VASCO v3: COARSE OSM DIRECTIONAL GUIDANCE
// ------------------------------------------------------------
// The ordered OSM route is coarse directional context only. Its coordinates
// are never navigation targets, road centreline constraints, or obstacles.
// Segment boundaries are ordinary polyline vertices; they do not cause a
// stop, target transition, route-recovery manoeuvre, or path replacement.
//
// The planner estimates a smoothed forward tangent on the combined ordered
// route and anchors a rolling guidance target at the robot's ACTUAL pose.
// This target is a direction cue, not a point on the OSM geometry. NavFn
// searches the live costmap snapshot to find the traversable path toward it.
// When route guidance is unavailable or the route has ended, the requested
// Nav2 goal supplies the direction. Final success remains Nav2 goal-checker
// responsibility and is never inferred from OSM route consumption.
// ------------------------------------------------------------

// Directed geometry for one segment in the combined coarse OSM route.
// Segment boundaries are preserved as vertices in the combined polyline;
// they are not individual NavFn targets or stop points.
struct SegmentGeometry
{
  std::vector<std::pair<double, double>> points;
  std::vector<double> cumdist;
  double length{0.0};
  bool valid{false};
};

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
  void routeSegmentsCallback(
    const vasco_msgs::msg::RouteSegments::SharedPtr msg);

  void matchedPoseCallback(
    const geometry_msgs::msg::PoseStamped::SharedPtr msg);

  // Legacy spatial guidance-field builder. Retained in this revision for
  // compatibility with the existing source layout, but not called by createPlan.
  void buildOsmCostField(
    double window_start_s,
    double window_end_s,
    uint32_t route_id,
    size_t segment_index,
    unsigned int size_x,
    unsigned int size_y);

  // Legacy per-segment progression helper. Not called by the updated planner;
  // route guidance now tracks one monotonic station on the combined polyline.
void publishRouteStatus(
  uint32_t route_id,
  bool active,
  bool consumed);

  bool updateRouteProgressLocked();  // Legacy helper; not used for navigation target selection.

  // Resets route progress and legacy segment state when route identity changes.
  // Must be called whenever the route identity changes (new route_id)
  // so that stale progress from a previous, unrelated route can never
  // leak into the new one.
  // Caller must already hold route_mutex_.
  void resetRouteProgressLocked();

  std::string name_;

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;

  nav2_costmap_2d::Costmap2D * costmap_{nullptr};

  std::string global_frame_;

  std::unique_ptr<nav2_navfn_planner::NavFn> navfn_;

  // ------------------------------------------------------------
  // OSM route state (protected by route_mutex_)
  // ------------------------------------------------------------

  rclcpp::Subscription<vasco_msgs::msg::RouteSegments>::SharedPtr route_segments_sub_;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr matched_pose_sub_;

  rclcpp::Publisher<vasco_msgs::msg::VascoRouteStatus>::SharedPtr
    route_status_pub_;

  geometry_msgs::msg::PoseStamped latest_matched_pose_;

  uint32_t latest_route_id_{0};

  bool have_route_{false};

  bool have_matched_pose_{false};

  std::mutex route_mutex_;

  // Original per-segment geometry is retained as received, but createPlan
  // uses only the concatenated route polyline for coarse tangent estimation.

  std::vector<SegmentGeometry> route_segment_geometry_;
  std::vector<double> route_segment_start_s_;
  size_t num_route_segments_{0};

  // True once a fully validated ordered route is available for tangent guidance.
  bool route_geometry_ready_{false};

  // Combined directed polyline used only to estimate coarse forward direction
  // and monotonic progress. It is never used as a physical path or target.

  std::vector<std::pair<double, double>> route_points_cache_;
  std::vector<double> route_cumdist_cache_;
  double route_total_length_cache_{0.0};

  // ------------------------------------------------------------
  // Legacy segment progression state is no longer used for target selection.

  // Monotonic station along the complete ordered OSM polyline. Segment boundaries
  // are ordinary vertices and never trigger a planner target transition.
  double combined_route_progress_s_{0.0};

  // Prevent repeated "route consumed" status publication while the robot
  // continues toward the real Nav2 goal. Reset whenever route identity changes.
  bool route_completion_published_{false};

  size_t current_segment_index_{0};
  double current_segment_progress_s_{0.0};
  // Vertex-index hint (into the current segment's own points/cumdist)
  // for the forward-restricted projection search -- reset to 0 every
  // time the active segment changes.
  size_t current_segment_search_index_{0};
  bool have_progress_{false};
  // Legacy recovery flag; not used by createPlan.
  bool route_recovery_active_{false};

  // Route identity/segment/progress window the cached OSM guidance
  // field (below) was last built for. Used to decide when a rebuild is
  // actually needed.
  double osm_field_built_window_start_s_{0.0};
  double osm_field_window_end_s_{0.0};
  uint32_t osm_field_route_id_{0};
  size_t osm_field_segment_index_{0};

  // Legacy OSM spatial field (not applied by the coarse-direction planner).
  //
  // Legacy spatial cost field storage; deliberately unused so OSM cannot
  // attract the robot toward the mapped line.
  std::vector<unsigned char> osm_cost_penalty_;

  unsigned int osm_field_size_x_{0};
  unsigned int osm_field_size_y_{0};

  bool osm_field_valid_{false};

  // Bounding box (map cells, inclusive) of the region actually touched
  // by osm_cost_penalty_, so it can be applied cheaply every cycle
  // instead of scanning the whole costmap.
  unsigned int osm_field_min_mx_{0};
  unsigned int osm_field_min_my_{0};
  unsigned int osm_field_max_mx_{0};
  unsigned int osm_field_max_my_{0};

  double osm_route_weight_{40.0};

  double osm_route_sigma_{2.5};

  double osm_corridor_width_{10.0};

  // Dual-purpose tolerance (metres):
  //   - lateral gate: how far off a segment's own directed geometry
  //     /matched_pose may be while still being trusted as "on this
  //     segment" (beyond this, a projection is rejected and progress
  //     is held, not reset -- e.g. mid-obstacle-detour).
  //   - completion gate: how close (in progress along the segment's
  //     own geometry) to that segment's directed end counts as
  //     "reached", used together with the projection itself so that
  //     merely being spatially close to the endpoint from the wrong
  //     side/branch cannot falsely complete the segment.
  double matched_pose_tolerance_m_{2.0};

  double route_off_corridor_penalty_{180.0};

  // Maximum radius for resolving the robot-anchored virtual direction cue
  // onto a known, reachable traversable costmap cell.
  double max_route_deviation_m_{6.0};

  // Mirrors the NavFn/ROS planner parameter. When false, unknown cells are
  // normally impassable. However, if the requested target itself is
  // NO_INFORMATION, VASCO keeps that target rather than relocating it and
  // temporarily allows unknown space for that planning cycle so a
  // forward-facing semantic camera does not force the robot to rotate in
  // place before the planner can move toward an unobserved destination.
  bool allow_unknown_{false};

  bool osm_preference_enabled_{true};

  // Costmap-derived medial-road preference. It is applied only where both
  // road boundaries can be paired consistently; it never moves the target.
  double boundary_centerline_weight_{12.0};
  double boundary_centerline_max_penalty_{32.0};

  // Symmetric clearance preference from all hard camera boundaries and LiDAR
  // obstacle cores. This reinforces existing graded inflation costs while
  // preferring cells with greater clearance from both sides of the road.
  double boundary_clearance_weight_{32.0};
  double boundary_clearance_decay_m_{0.80};
  double boundary_clearance_max_penalty_{38.0};

  // Retained for route-completion compatibility; no segment endpoint capture
  // is used for navigation progress.
  double route_endpoint_capture_radius_m_{1.25};
  double route_recovery_horizon_m_{12.0};
};

}  // namespace vasco_v3_navfn

#endif  // VASCO_V3_NAVFN__VASCO_V3_NAVFN_HPP_
