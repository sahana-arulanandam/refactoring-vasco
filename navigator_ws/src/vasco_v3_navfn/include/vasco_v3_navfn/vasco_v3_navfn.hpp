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
// VASCO v3: ORDERED OSM SEGMENT NAVIGATION
// ------------------------------------------------------------
//
// The OSM route (/route_segments) is a GUIDE, not ground truth. The
// live Nav2 costmap is the sole authority on physical traversability.
// NavFn is the sole search algorithm.
//
// What this planner adds on top of plain NavFn is ORDER: the ordered
// list of OSM route segments published on /route_segments must be
// traversed in order, one at a time, based on the robot's actual
// matched-pose progress ALONG THE REAL GEOMETRY OF THE CURRENTLY
// ACTIVE SEGMENT. NavFn is never simply pointed at the final goal and
// left to find whatever is cheapest -- it is pointed at a rolling target
// sampled ON the current active segment. The active segment is not advanced
// until the matched pose captures its endpoint, so passing a junction on the
// wrong branch triggers recovery back to the required endpoint. Only once the
// ordered route has genuinely been consumed does the real final goal become
// NavFn's target.
//
// Responsibilities:
//   - VASCO (this class): WHICH OSM segment comes next, and whether it
//                          has actually been completed.
//   - /route_segments:     the actual, already-directed per-segment
//                          geometry that segment identity/completion
//                          is checked against. Published upstream;
//                          VASCO does not resolve or re-derive it.
//   - Live costmap:        WHERE it is physically safe to drive.
//   - NavFn:                HOW to get through that segment's
//                           traversable space (search + obstacle
//                           avoidance), completely unchanged.
//
// The combined, directed geometry of all ordered segments is cached
// ONLY to shape a soft OSM guidance cost bias -- it is never used to
// manufacture or re-derive segment boundaries. Segment boundaries come
// exclusively from the individual RouteSegment geometry as published.
// ------------------------------------------------------------

// The actual, already-directed point geometry of a single ordered OSM
// route segment, exactly as published on /route_segments.
//
// points.front() is the directed traversal START of this segment,
// points.back() is the directed traversal END. NavFn uses rolling targets
// sampled along this geometry while the segment is active.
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

  // Rebuilds the cached, bounded OSM guidance cost bias for the window
  // [window_start_s, window_end_s] measured along the combined,
  // directed ordered-route polyline (route_points_cache_ /
  // route_cumdist_cache_, built from /route_segments). This is the
  // only expensive (per-cell) calculation, and it is only re-run when
  // route identity, the active segment, or progress within that
  // segment has materially changed -- never unconditionally on every
  // createPlan() call.
  void buildOsmCostField(
    double window_start_s,
    double window_end_s,
    uint32_t route_id,
    size_t segment_index,
    unsigned int size_x,
    unsigned int size_y);

  // Advances ordered-route progress against the latest matched pose:
  // projects latest_matched_pose_ onto the CURRENTLY ACTIVE segment's
  // own directed geometry only (forward-restricted search from
  // current_segment_search_index_), updates current_segment_progress_s_
  // monotonically, and advances by AT MOST ONE segment only when the pose
  // is inside the segment corridor AND has captured the physical endpoint.
  // Otherwise route_recovery_active_ remains set and createPlan() continues
  // targeting the active segment, including behind the robot if necessary.
  //
  // Caller must already hold route_mutex_.

void publishRouteStatus(
  uint32_t route_id,
  bool active,
  bool consumed);

  bool updateRouteProgressLocked();

  // Resets everything that describes "where the robot currently is"
  // along the ordered OSM route, including which segment is active.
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

  // ------------------------------------------------------------
  // Real, per-ordered-segment geometry, exactly as published on
  // /route_segments (already directed -- points.front()/points.back()
  // are the segment's directed start/end).
  //
  // route_segment_geometry_[k] corresponds to the k-th RouteSegment in
  // the most recently received RouteSegments message, in order. This
  // is the sole source of truth for "where does ordered segment k
  // begin and end".
  //
  // route_segment_start_s_[k] is that segment's starting arc-length
  // along the combined ordered-route polyline (route_points_cache_),
  // used only to compute the soft OSM guidance window.
  // ------------------------------------------------------------

  std::vector<SegmentGeometry> route_segment_geometry_;
  std::vector<double> route_segment_start_s_;
  size_t num_route_segments_{0};

  // True only once a fully valid /route_segments message has been
  // received (every segment has >=2 finite points and non-zero
  // length). Ordered segment progression is only ever attempted when
  // this is true; otherwise VASCO behaves as a plain NavFn planner
  // toward the supplied goal (see createPlan()).
  bool route_geometry_ready_{false};

  // ------------------------------------------------------------
  // Cached, combined directed polyline formed by concatenating every
  // ordered segment's own geometry, in order, exactly as received.
  //
  // Used ONLY for the soft OSM guidance cost window (see
  // buildOsmCostField()); NEVER for segment identity or completion.
  // ------------------------------------------------------------

  std::vector<std::pair<double, double>> route_points_cache_;
  std::vector<double> route_cumdist_cache_;
  double route_total_length_cache_{0.0};

  // ------------------------------------------------------------
  // Route progress.
  //
  // This is the single most important piece of state in this planner.
  // current_segment_index_ is the ordered segment NavFn is currently
  // being guided to complete. current_segment_progress_s_ is the
  // robot's progress, in metres, along THAT SEGMENT'S OWN directed
  // geometry (route_segment_geometry_[current_segment_index_]) -- NOT
  // an arc-length along the whole combined route.
  //
  // Both are intentionally persistent and forward-biased: they are NOT
  // recomputed each cycle as "whichever segment/point is globally
  // nearest right now", because that would let a spatially close point
  // behind the robot, on a parallel branch, or more than one segment
  // ahead, hijack route progress. See updateRouteProgressLocked() for
  // exactly how they are advanced (at most one segment per planning
  // cycle, and only when the matched pose's progress along the
  // CURRENT segment's own geometry reaches that segment's directed
  // end).
  // ------------------------------------------------------------

  size_t current_segment_index_{0};
  double current_segment_progress_s_{0.0};
  // Vertex-index hint (into the current segment's own points/cumdist)
  // for the forward-restricted projection search -- reset to 0 every
  // time the active segment changes.
  size_t current_segment_search_index_{0};
  bool have_progress_{false};
  // True while the latest matched pose is outside the active segment capture
  // corridor or has passed its endpoint without actually capturing the turn.
  // In this state the planner targets the active segment itself (including a
  // point behind the robot) and uses the longer recovery horizon.
  bool route_recovery_active_{false};

  // Route identity/segment/progress window the cached OSM guidance
  // field (below) was last built for. Used to decide when a rebuild is
  // actually needed.
  double osm_field_built_window_start_s_{0.0};
  double osm_field_window_end_s_{0.0};
  uint32_t osm_field_route_id_{0};
  size_t osm_field_segment_index_{0};

  // Cached OSM guidance field.
  //
  // One byte per costmap cell. Contains ONLY the additional, bounded
  // OSM guidance cost bias -- never a hard obstacle, never applied to
  // lethal cells. The live Nav2 costmap is still copied fresh on every
  // planning cycle; this field is added on top of that fresh copy.
  // This is a SECONDARY preference (stay near the actual OSM line when
  // there is freedom to do so) -- it does NOT determine which OSM
  // segment is active; that is current_segment_index_'s job, driven
  // entirely by real segment geometry + /matched_pose.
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

  // Radius (metres) searched around an OSM-derived segment-boundary
  // or final goal point for the safest traversable target cell, used when
  // the OSM geometry itself sits on non-traversable space (offset
  // route, obstacle exactly on the route). This is what allows
  // "guided", not "exact-line", OSM following. If no traversable cell
  // exists within this radius, this is treated as a genuine planning
  // failure for this cycle -- it is NOT a trigger to abandon the
  // ordered route and aim at the final goal instead. Target selection itself
  // never changes the active ordered segment.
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

  // The robot must physically recapture the active segment endpoint before
  // the ordered route advances to the next segment. This prevents a robot that
  // drives past a junction from silently consuming the incoming segment.
  double route_endpoint_capture_radius_m_{1.25};
  double route_recovery_horizon_m_{12.0};
};

}  // namespace vasco_v3_navfn

#endif  // VASCO_V3_NAVFN__VASCO_V3_NAVFN_HPP_
