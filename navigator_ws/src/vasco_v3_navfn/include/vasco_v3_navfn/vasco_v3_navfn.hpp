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
// left to find whatever is cheapest -- it is always pointed at a
// temporary target on the CURRENT active OSM segment: the point
// route_lookahead_m_ metres ahead of the matched-pose progress along
// that segment's own geometry, clamped to the segment's directed end.
// The target therefore cannot cut across a junction or shortcut past
// segments the route says must be traversed first, and it moves
// forward as matched-pose progress increases. Reaching that temporary
// target never completes a segment; only matched-pose progress
// reaching the segment's directed end does. Only once the ordered
// route has genuinely been consumed does the real, final goal become
// NavFn's target.
// Both kinds of target (the lookahead point and the final goal) are
// resolved against the live costmap before NavFn runs. The lookahead
// point is moved off cells NavFn cannot route to. The final goal must
// be on the ROAD (known, cost <= goal_road_max_cost_); otherwise it is
// projected onto the middle of the nearest road within
// max_route_deviation_m_, or the cycle is reported as a planning
// failure.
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
// points.back() is the directed traversal END -- the segment
// COMPLETION boundary. While this segment is active, NavFn is
// targeted at a point on this geometry route_lookahead_m_ ahead of
// matched-pose progress (clamped to points.back()), interpolated via
// cumdist.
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
  // current_segment_search_index_), updates
  // current_segment_progress_s_ (monotonically forward only), and, if
  // that progress has genuinely reached the active segment's directed
  // end, advances current_segment_index_ by AT MOST ONE segment.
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

  // Radius (metres) searched outward from the NavFn target for the
  // nearest traversable cell in the live costmap. This applies to
  // BOTH the OSM-derived lookahead target and the real final goal,
  // which may sit on non-traversable space (offset route, OSM point on
  // grass, obstacle exactly on the route). This is what allows
  // "guided", not "exact-line", OSM following. If no traversable cell
  // exists within this radius, this is treated as a genuine planning
  // failure for this cycle -- NavFn is never asked to reach the
  // non-traversable cell, and a failed lookahead target is NOT a
  // trigger to abandon the ordered route and aim at the final goal
  // instead.
  double max_route_deviation_m_{6.0};

  // Highest costmap cost (0..252) that still counts as "road" when the
  // FINAL GOAL is resolved. A goal cell that is unknown, or costs more
  // than this (e.g. semantically-labelled grass, inflation near an
  // obstacle), is not road: the goal is projected onto the middle of the
  // nearest road cell region within max_route_deviation_m_ instead. This
  // is deliberately stricter than NavFn's own passability, which lets
  // the planner drive over high-cost and unknown cells.
  int goal_road_max_cost_{100};

  // How far (metres) from the nearest non-road cell the final goal is
  // moved when it is projected onto the road: it walks inward from the
  // road edge until it is this far from non-road cells (comfortably
  // inside the road) or reaches the road's centre line, whichever comes
  // first. 0 = stop at the nearest road cell (road edge).
  double goal_road_center_clearance_m_{2.5};

  // Distance (metres) AHEAD of the current matched-pose progress, measured
  // along the ACTIVE segment's own directed geometry, at which the
  // temporary NavFn target is placed:
  //
  //   target_s = min(matched_progress_s + route_lookahead_m_, segment_length)
  //
  // This is ONLY a planning target. It never decides segment completion --
  // that remains exclusively updateRouteProgressLocked()'s job (matched-pose
  // progress reaching the segment's directed end). Must be > 0; configure()
  // resets a non-finite or non-positive value to the 15.0 m default.
  double route_lookahead_m_{15.0};

  bool osm_preference_enabled_{true};
};

}  // namespace vasco_v3_navfn

#endif  // VASCO_V3_NAVFN__VASCO_V3_NAVFN_HPP_
