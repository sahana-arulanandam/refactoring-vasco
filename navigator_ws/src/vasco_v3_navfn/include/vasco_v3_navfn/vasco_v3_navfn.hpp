#ifndef VASCO_V3_NAVFN__VASCO_V3_NAVFN_HPP_
#define VASCO_V3_NAVFN__VASCO_V3_NAVFN_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_navfn_planner/navfn.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"
#include "vasco_msgs/msg/route.hpp"

namespace vasco_v3_navfn
{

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
  void routeCallback(
    const vasco_msgs::msg::Route::SharedPtr msg);

  void graphPathCallback(
    const nav_msgs::msg::Path::SharedPtr msg);

  void matchedPoseCallback(
    const geometry_msgs::msg::PoseStamped::SharedPtr msg);

  // Rebuilds the cached, bounded OSM guidance cost bias for the window
  // of route ahead of `progress_s`. This is the ONLY expensive
  // (per-cell) OSM calculation, and it is only re-run when route
  // identity/geometry or route progress has materially changed -- never
  // unconditionally on every createPlan() call.
  void buildOsmCostField(
    double progress_s,
    uint32_t route_id,
    unsigned int size_x,
    unsigned int size_y);

  // Resets everything that describes "where the robot currently is"
  // along the ordered OSM route. Must be called whenever the route
  // identity changes (new route_id) so that a stale arc-length from a
  // previous, unrelated route can never leak into the new one.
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

  rclcpp::Subscription<vasco_msgs::msg::Route>::SharedPtr route_sub_;

  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr graph_path_sub_;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr matched_pose_sub_;

  nav_msgs::msg::Path latest_graph_path_;

  vasco_msgs::msg::Route latest_route_;

  geometry_msgs::msg::PoseStamped latest_matched_pose_;

  uint32_t latest_route_id_{0};

  bool have_route_{false};
  bool have_graph_path_{false};

  bool have_matched_pose_{false};

  std::mutex route_mutex_;

  // ------------------------------------------------------------
  // Cached, cleaned OSM route geometry.
  //
  // Rebuilt (cheaply, O(N)) whenever a new /graph_path arrives. This is
  // the directed geometry as published -- it is never reversed or
  // re-ordered here. segment_ids / segment_directions from /route
  // remain available (latest_route_) for higher-level route-identity
  // reasoning, but arc-length progress is computed directly from this
  // already-directed polyline.
  // ------------------------------------------------------------

  std::vector<std::pair<double, double>> route_points_cache_;
  std::vector<double> route_cumdist_cache_;
  double route_total_length_cache_{0.0};

  // ------------------------------------------------------------
  // Route progress.
  //
  // This is the single most important piece of state in this planner.
  // It answers "how far along the intended, ordered OSM route has the
  // robot legitimately progressed" as an arc-length in metres from the
  // start of route_points_cache_. It is intentionally persistent and
  // forward-biased: it is NOT recomputed as "whichever route point is
  // globally nearest right now", because that would let a spatially
  // close point behind the robot, or on a later/parallel branch, hijack
  // route progress. See projectOntoPolyline()/createPlan() for how it
  // is advanced.
  // ------------------------------------------------------------

  double last_progress_s_{0.0};
  size_t last_progress_index_{0};
  bool have_progress_{false};

  // Route identity/progress the cached OSM guidance field (below) was
  // last built for. Used to decide when a rebuild is actually needed.
  double osm_field_built_progress_s_{0.0};
  uint32_t osm_field_route_id_{0};

  // Cached OSM guidance field.
  //
  // One byte per costmap cell. Contains ONLY the additional, bounded
  // OSM guidance cost bias -- never a hard obstacle, never applied to
  // lethal cells. The live Nav2 costmap is still copied fresh on every
  // planning cycle; this field is added on top of that fresh copy.
  std::vector<unsigned char> osm_cost_penalty_;

  unsigned int osm_field_size_x_{0};
  unsigned int osm_field_size_y_{0};

  bool osm_field_valid_{false};

  // Bounding box (map cells, inclusive) of the region actually touched
  // by osm_cost_penalty_. Because the field is only ever non-zero near
  // the route-ahead window, applying it can be restricted to this box
  // instead of scanning the whole costmap every cycle.
  unsigned int osm_field_min_mx_{0};
  unsigned int osm_field_min_my_{0};
  unsigned int osm_field_max_mx_{0};
  unsigned int osm_field_max_my_{0};

  double osm_route_weight_{40.0};

  double osm_route_sigma_{2.5};

  double osm_corridor_width_{10.0};

  // Distance ahead of the robot's current route progress, along the
  // route, used both as (a) the arc-length offset for the local NavFn
  // subgoal and (b) the horizon of the OSM guidance cost bias.
  double route_lookahead_m_{100.0};

  double matched_pose_tolerance_m_{2.0};

  double route_off_corridor_penalty_{180.0};

  // Radius (metres) searched outward from an OSM-derived target point
  // for the nearest traversable cell, used when the OSM geometry itself
  // sits on non-traversable space (offset route, obstacle exactly on
  // the route). This is what allows "guided", not "exact-line", OSM
  // following.
  double max_route_deviation_m_{6.0};

  bool osm_preference_enabled_{true};
};

}  // namespace vasco_v3_navfn

#endif  // VASCO_V3_NAVFN__VASCO_V3_NAVFN_HPP_
