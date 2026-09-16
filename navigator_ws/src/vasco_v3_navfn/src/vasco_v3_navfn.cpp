#include "vasco_v3_navfn/vasco_v3_navfn.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace vasco_v3_navfn
{

namespace
{

// ------------------------------------------------------------
// Small geometry helpers.
//
// Everything below operates on the already-directed OSM polyline
// (route_points_cache_) and its cumulative arc-length
// (route_cumdist_cache_). None of it reverses or reinterprets order --
// it only ever measures "how far along this given sequence" a point
// falls.
// ------------------------------------------------------------

double pointSegmentDistanceSquared(
  double px,
  double py,
  double ax,
  double ay,
  double bx,
  double by)
{
  const double abx = bx - ax;
  const double aby = by - ay;

  const double ab2 = abx * abx + aby * aby;

  if (ab2 <= 1e-12) {
    const double dx = px - ax;
    const double dy = py - ay;
    return dx * dx + dy * dy;
  }

  const double apx = px - ax;
  const double apy = py - ay;

  double t = (apx * abx + apy * aby) / ab2;

  t = std::clamp(t, 0.0, 1.0);

  const double qx = ax + t * abx;
  const double qy = ay + t * aby;

  const double dx = px - qx;
  const double dy = py - qy;

  return dx * dx + dy * dy;
}

struct Projection
{
  bool valid{false};
  size_t segment_index{0};
  double x{0.0};
  double y{0.0};
  // Arc-length, in metres, of the projected point along the polyline.
  double s{0.0};
  // Perpendicular distance from the query point to the polyline.
  double lateral_distance{0.0};
};

// Projects (px, py) onto the polyline, but ONLY considering segments
// starting at or after `search_from_index`. This forward-restricted
// search is what prevents a spatially-close point behind the robot, or
// on a nearby later/parallel branch, from being mistaken for the
// robot's true route progress: we deliberately do not do a global
// nearest-point search every cycle.
Projection projectOntoPolyline(
  double px,
  double py,
  const std::vector<std::pair<double, double>> & points,
  const std::vector<double> & cumdist,
  size_t search_from_index)
{
  Projection result;

  if (points.size() < 2 || cumdist.size() != points.size()) {
    return result;
  }

  const size_t start_i = std::min(search_from_index, points.size() - 2);

  double best_d2 = std::numeric_limits<double>::max();

  for (size_t i = start_i; i + 1 < points.size(); ++i) {
    const auto & a = points[i];
    const auto & b = points[i + 1];

    const double abx = b.first - a.first;
    const double aby = b.second - a.second;
    const double ab2 = abx * abx + aby * aby;

    double t = 0.0;
    if (ab2 > 1e-12) {
      t = ((px - a.first) * abx + (py - a.second) * aby) / ab2;
      t = std::clamp(t, 0.0, 1.0);
    }

    const double qx = a.first + t * abx;
    const double qy = a.second + t * aby;
    const double dx = px - qx;
    const double dy = py - qy;
    const double d2 = dx * dx + dy * dy;

    if (d2 < best_d2) {
      best_d2 = d2;
      result.valid = true;
      result.segment_index = i;
      result.x = qx;
      result.y = qy;
      result.s = cumdist[i] + t * (cumdist[i + 1] - cumdist[i]);
      result.lateral_distance = std::sqrt(d2);
    }
  }

  return result;
}

// Returns the polyline vertex index i such that cumdist[i] <= s,
// clamped to a valid segment start. Used to translate "search only
// from arc-length s onward" into a vertex index for
// projectOntoPolyline().
size_t lowerBoundIndexForArcLength(
  const std::vector<double> & cumdist,
  double s)
{
  if (cumdist.size() < 2) {
    return 0;
  }

  auto it = std::lower_bound(cumdist.begin(), cumdist.end(), s);

  if (it == cumdist.begin()) {
    return 0;
  }

  size_t idx = static_cast<size_t>(std::distance(cumdist.begin(), it)) - 1;

  return std::min(idx, cumdist.size() - 2);
}

// Interpolates a world-frame point at arc-length `s` along the
// polyline. `s` is clamped to [0, total length].
bool pointAtArcLength(
  const std::vector<std::pair<double, double>> & points,
  const std::vector<double> & cumdist,
  double s,
  double & out_x,
  double & out_y)
{
  if (points.size() < 2 || cumdist.size() != points.size()) {
    return false;
  }

  s = std::clamp(s, 0.0, cumdist.back());

  auto it = std::lower_bound(cumdist.begin(), cumdist.end(), s);
  size_t idx = static_cast<size_t>(std::distance(cumdist.begin(), it));

  if (idx == 0) {
    idx = 1;
  }
  if (idx >= cumdist.size()) {
    idx = cumdist.size() - 1;
  }

  const size_t i = idx - 1;
  const double seg_len = cumdist[idx] - cumdist[i];
  const double t = (seg_len > 1e-9) ? (s - cumdist[i]) / seg_len : 0.0;

  out_x = points[i].first + t * (points[idx].first - points[i].first);
  out_y = points[i].second + t * (points[idx].second - points[i].second);

  return true;
}

// A cell is treated as traversable for the purposes of nudging an
// OSM-derived target point if it is not (inflated-)lethal. Cells with
// NO_INFORMATION are treated as traversable too, consistent with this
// planner calling NavFn with allow_unknown_space = true.
inline bool isTraversableForTargetSearch(unsigned char cost)
{
  if (cost == nav2_costmap_2d::NO_INFORMATION) {
    return true;
  }
  return cost < nav2_costmap_2d::LETHAL_OBSTACLE;
}

// Spiral/ring search outward from (cx, cy) for the nearest traversable
// cell, up to max_radius_cells away. This is what turns "the OSM line
// says drive through that wall" into "drive along the nearest
// traversable space near that point" -- i.e. guided, not exact-line,
// OSM following.
bool findNearestTraversableCell(
  const std::vector<unsigned char> & costmap_data,
  unsigned int size_x,
  unsigned int size_y,
  unsigned int cx,
  unsigned int cy,
  unsigned int max_radius_cells,
  unsigned int & out_x,
  unsigned int & out_y)
{
  auto is_ok = [&](int x, int y) -> bool {
      if (x < 0 || y < 0 || x >= static_cast<int>(size_x) ||
        y >= static_cast<int>(size_y))
      {
        return false;
      }
      const unsigned char cost =
        costmap_data[static_cast<size_t>(y) * size_x + static_cast<size_t>(x)];
      return isTraversableForTargetSearch(cost);
    };

  if (is_ok(static_cast<int>(cx), static_cast<int>(cy))) {
    out_x = cx;
    out_y = cy;
    return true;
  }

  for (unsigned int r = 1; r <= max_radius_cells; ++r) {
    const int x0 = static_cast<int>(cx) - static_cast<int>(r);
    const int x1 = static_cast<int>(cx) + static_cast<int>(r);
    const int y0 = static_cast<int>(cy) - static_cast<int>(r);
    const int y1 = static_cast<int>(cy) + static_cast<int>(r);

    for (int x = x0; x <= x1; ++x) {
      if (is_ok(x, y0)) {
        out_x = static_cast<unsigned int>(x);
        out_y = static_cast<unsigned int>(y0);
        return true;
      }
      if (is_ok(x, y1)) {
        out_x = static_cast<unsigned int>(x);
        out_y = static_cast<unsigned int>(y1);
        return true;
      }
    }

    for (int y = y0 + 1; y <= y1 - 1; ++y) {
      if (is_ok(x0, y)) {
        out_x = static_cast<unsigned int>(x0);
        out_y = static_cast<unsigned int>(y);
        return true;
      }
      if (is_ok(x1, y)) {
        out_x = static_cast<unsigned int>(x1);
        out_y = static_cast<unsigned int>(y);
        return true;
      }
    }
  }

  return false;
}

}  // namespace

void VascoV3Navfn::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;
  name_ = name;
  tf_ = tf;

  auto node = parent.lock();

  if (!node) {
    return;
  }

  costmap_ = costmap_ros->getCostmap();
  global_frame_ = costmap_ros->getGlobalFrameID();

  /*
   * ------------------------------------------------------------
   * Parameters
   * ------------------------------------------------------------
   */

  osm_preference_enabled_ =
    node->declare_parameter<bool>(
      name_ + ".osm_preference_enabled",
      true);

  osm_route_weight_ =
    node->declare_parameter<double>(
      name_ + ".osm_route_weight",
      40.0);

  osm_route_sigma_ =
    node->declare_parameter<double>(
      name_ + ".osm_route_sigma",
      2.5);

  osm_corridor_width_ =
    node->declare_parameter<double>(
      name_ + ".osm_corridor_width",
      10.0);

  route_lookahead_m_ =
    node->declare_parameter<double>(
      name_ + ".route_lookahead_m",
      100.0);

  matched_pose_tolerance_m_ =
    node->declare_parameter<double>(
      name_ + ".matched_pose_tolerance_m",
      2.0);

  route_off_corridor_penalty_ =
    node->declare_parameter<double>(
      name_ + ".route_off_corridor_penalty",
      180.0);

  max_route_deviation_m_ =
    node->declare_parameter<double>(
      name_ + ".max_route_deviation_m",
      6.0);

  /*
   * ------------------------------------------------------------
   * NavFn
   * ------------------------------------------------------------
   */

  navfn_ = std::make_unique<nav2_navfn_planner::NavFn>(
    costmap_->getSizeInCellsX(),
    costmap_->getSizeInCellsY());

  /*
   * ------------------------------------------------------------
   * OSM route subscriptions
   * ------------------------------------------------------------
   *
   * /route:
   *
   *   segment_ids
   *   segment_directions
   *   route_id
   *
   * /graph_path:
   *
   *   actual directed OSM geometry
   *
   * /matched_pose:
   *
   *   robot position matched onto the OSM road network; used to
   *   determine current progress along /graph_path.
   *
   * We deliberately keep /route unchanged.
   * ------------------------------------------------------------
   */

  route_sub_ =
    node->create_subscription<vasco_msgs::msg::Route>(
      "/route",
      rclcpp::QoS(10),
      std::bind(
        &VascoV3Navfn::routeCallback,
        this,
        std::placeholders::_1));

  graph_path_sub_ =
    node->create_subscription<nav_msgs::msg::Path>(
      "/graph_path",
      rclcpp::QoS(10),
      std::bind(
        &VascoV3Navfn::graphPathCallback,
        this,
        std::placeholders::_1));

  matched_pose_sub_ =
    node->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/matched_pose",
      rclcpp::QoS(10),
      std::bind(
        &VascoV3Navfn::matchedPoseCallback,
        this,
        std::placeholders::_1));

  RCLCPP_INFO(
    node->get_logger(),
    "Configuring VASCO v3 NavFn planner: %s",
    name_.c_str());

  RCLCPP_INFO(
    node->get_logger(),
    "VASCO v3 OSM preference: %s",
    osm_preference_enabled_ ? "enabled" : "disabled");

  RCLCPP_INFO(
    node->get_logger(),
    "VASCO v3 OSM parameters: weight=%.2f sigma=%.2f corridor=%.2f m "
    "lookahead=%.2f m matched_tolerance=%.2f m max_deviation=%.2f m",
    osm_route_weight_,
    osm_route_sigma_,
    osm_corridor_width_,
    route_lookahead_m_,
    matched_pose_tolerance_m_,
    max_route_deviation_m_);
}

void VascoV3Navfn::cleanup()
{
  route_sub_.reset();
  graph_path_sub_.reset();
  matched_pose_sub_.reset();

  {
    std::lock_guard<std::mutex> lock(route_mutex_);

    latest_graph_path_.poses.clear();
    latest_route_.segment_ids.clear();
    latest_route_.segment_directions.clear();

    route_points_cache_.clear();
    route_cumdist_cache_.clear();
    route_total_length_cache_ = 0.0;

    osm_cost_penalty_.clear();

    osm_field_size_x_ = 0;
    osm_field_size_y_ = 0;
    osm_field_valid_ = false;
    osm_field_min_mx_ = 0;
    osm_field_min_my_ = 0;
    osm_field_max_mx_ = 0;
    osm_field_max_my_ = 0;

    latest_route_id_ = 0;
    have_route_ = false;
    have_graph_path_ = false;
    have_matched_pose_ = false;

    resetRouteProgressLocked();
  }

  navfn_.reset();
  costmap_ = nullptr;
}

void VascoV3Navfn::activate()
{
}

void VascoV3Navfn::deactivate()
{
}

void VascoV3Navfn::resetRouteProgressLocked()
{
  // NOTE: caller must already hold route_mutex_.
  last_progress_s_ = 0.0;
  last_progress_index_ = 0;
  have_progress_ = false;

  // Any cached guidance field was built against the previous route's
  // progress and is no longer meaningful.
  osm_field_valid_ = false;
}

void VascoV3Navfn::routeCallback(
  const vasco_msgs::msg::Route::SharedPtr msg)
{
  auto node = node_.lock();

  if (!node || !msg) {
    return;
  }

  std::lock_guard<std::mutex> lock(route_mutex_);

  const bool route_id_changed =
    !have_route_ || (msg->route_id != latest_route_id_);

  /*
   * A route without segment IDs is not useful to V3.
   */
  if (msg->segment_ids.empty()) {
    latest_route_ = *msg;
    latest_route_id_ = msg->route_id;
    have_route_ = false;
    have_graph_path_ = false;
    latest_graph_path_.poses.clear();
    route_points_cache_.clear();
    route_cumdist_cache_.clear();
    route_total_length_cache_ = 0.0;
    resetRouteProgressLocked();

    RCLCPP_WARN(
      node->get_logger(),
      "VASCO v3 received an empty /route");
    return;
  }

  latest_route_ = *msg;
  latest_route_id_ = msg->route_id;
  have_route_ = true;

  // A genuinely new route means any accumulated progress along the
  // OLD route is meaningless for the new one. Reset it explicitly
  // rather than letting a stale arc-length silently carry over.
  if (route_id_changed) {
    resetRouteProgressLocked();
  } else {
    // Same route republished: the cached guidance field may still be
    // reused, but force a re-check against current geometry/progress.
    osm_field_valid_ = false;
  }

  RCLCPP_INFO(
    node->get_logger(),
    "VASCO v3 received OSM route #%u with %zu segments",
    latest_route_id_,
    msg->segment_ids.size());
}

void VascoV3Navfn::graphPathCallback(
  const nav_msgs::msg::Path::SharedPtr msg)
{
  auto node = node_.lock();

  if (!node || !msg) {
    return;
  }

  std::lock_guard<std::mutex> lock(route_mutex_);

  if (msg->poses.size() < 2) {
    have_graph_path_ = false;
    route_points_cache_.clear();
    route_cumdist_cache_.clear();
    route_total_length_cache_ = 0.0;
    osm_field_valid_ = false;

    RCLCPP_WARN(
      node->get_logger(),
      "VASCO v3 received an OSM /graph_path with fewer than 2 poses");

    return;
  }

  latest_graph_path_ = *msg;
  have_graph_path_ = true;

  // ------------------------------------------------------------
  // Rebuild the cleaned polyline + cumulative arc-length cache.
  //
  // This is a cheap O(N) operation (unlike buildOsmCostField(), which
  // is O(cells) and is rebuilt far less often). Doing it here means
  // createPlan() always has an up-to-date polyline to project onto
  // without having to touch the costmap.
  // ------------------------------------------------------------

  route_points_cache_.clear();
  route_points_cache_.reserve(msg->poses.size());

  for (const auto & pose : msg->poses) {
    const double x = pose.pose.position.x;
    const double y = pose.pose.position.y;

    if (!std::isfinite(x) || !std::isfinite(y)) {
      continue;
    }

    if (!route_points_cache_.empty()) {
      const double dx = x - route_points_cache_.back().first;
      const double dy = y - route_points_cache_.back().second;

      if ((dx * dx + dy * dy) < 1e-10) {
        continue;
      }
    }

    route_points_cache_.emplace_back(x, y);
  }

  route_cumdist_cache_.assign(route_points_cache_.size(), 0.0);

  for (size_t i = 1; i < route_points_cache_.size(); ++i) {
    const double dx = route_points_cache_[i].first - route_points_cache_[i - 1].first;
    const double dy = route_points_cache_[i].second - route_points_cache_[i - 1].second;
    route_cumdist_cache_[i] = route_cumdist_cache_[i - 1] + std::hypot(dx, dy);
  }

  route_total_length_cache_ =
    route_cumdist_cache_.empty() ? 0.0 : route_cumdist_cache_.back();

  if (route_points_cache_.size() < 2) {
    have_graph_path_ = false;
    osm_field_valid_ = false;

    RCLCPP_WARN(
      node->get_logger(),
      "VASCO v3 /graph_path collapsed to fewer than 2 distinct points");

    return;
  }

  // The geometry changed, so any cached guidance field must be rebuilt
  // (progress index/arc-length are kept -- only reset on route_id
  // change -- since a small geometry refresh of the same route
  // shouldn't discard genuine progress).
  osm_field_valid_ = false;

  // Keep last_progress_index_ in range for the (possibly different
  // length) new polyline.
  if (last_progress_index_ + 1 >= route_points_cache_.size()) {
    last_progress_index_ =
      route_points_cache_.size() >= 2 ? route_points_cache_.size() - 2 : 0;
  }

  RCLCPP_INFO(
    node->get_logger(),
    "VASCO v3 received OSM graph path with %zu poses (%.1f m)",
    latest_graph_path_.poses.size(),
    route_total_length_cache_);
}

void VascoV3Navfn::matchedPoseCallback(
  const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  if (!msg) {
    return;
  }

  std::lock_guard<std::mutex> lock(route_mutex_);
  latest_matched_pose_ = *msg;
  have_matched_pose_ = true;
}

void VascoV3Navfn::buildOsmCostField(
  double progress_s,
  uint32_t route_id,
  unsigned int size_x,
  unsigned int size_y)
{
  auto node = node_.lock();

  if (!node || !costmap_ || size_x == 0 || size_y == 0) {
    return;
  }

  // ------------------------------------------------------------
  // Copy the geometry we need while holding the mutex; do NOT hold the
  // mutex during the per-cell calculation below.
  // ------------------------------------------------------------

  std::vector<std::pair<double, double>> route_points;
  std::vector<double> route_cumdist;
  double route_total_length = 0.0;

  {
    std::lock_guard<std::mutex> lock(route_mutex_);

    if (!have_route_ || !have_graph_path_ || route_points_cache_.size() < 2) {
      osm_field_valid_ = false;
      return;
    }

    route_points = route_points_cache_;
    route_cumdist = route_cumdist_cache_;
    route_total_length = route_total_length_cache_;
  }

  // ------------------------------------------------------------
  // Build the "preference window": the portion of the route strictly
  // AHEAD of progress_s, out to progress_s + route_lookahead_m_ (or
  // the end of the route, whichever comes first).
  //
  // Route geometry BEHIND progress_s is intentionally excluded: the
  // guidance bias must only pull the search toward where the robot is
  // supposed to go next, never back toward where it has already been.
  // ------------------------------------------------------------

  const double window_start_s = std::clamp(progress_s, 0.0, route_total_length);
  const double window_end_s =
    std::clamp(progress_s + std::max(route_lookahead_m_, 0.0), 0.0, route_total_length);

  std::vector<std::pair<double, double>> preference_points;

  {
    double start_x = 0.0;
    double start_y = 0.0;

    if (!pointAtArcLength(route_points, route_cumdist, window_start_s, start_x, start_y)) {
      osm_field_valid_ = false;
      return;
    }

    preference_points.emplace_back(start_x, start_y);

    const size_t begin_index = lowerBoundIndexForArcLength(route_cumdist, window_start_s) + 1;

    for (size_t i = begin_index; i < route_points.size(); ++i) {
      if (route_cumdist[i] >= window_end_s) {
        break;
      }
      preference_points.push_back(route_points[i]);
    }

    double end_x = 0.0;
    double end_y = 0.0;

    if (pointAtArcLength(route_points, route_cumdist, window_end_s, end_x, end_y)) {
      const auto & last = preference_points.back();
      if (std::hypot(end_x - last.first, end_y - last.second) > 1e-6) {
        preference_points.emplace_back(end_x, end_y);
      }
    }
  }

  if (preference_points.size() < 2) {
    // No usable window ahead (e.g. progress is already at the route's
    // end) -- nothing to bias toward.
    std::lock_guard<std::mutex> lock(route_mutex_);
    osm_cost_penalty_.assign(static_cast<size_t>(size_x) * size_y, 0);
    osm_field_size_x_ = size_x;
    osm_field_size_y_ = size_y;
    osm_field_min_mx_ = 0;
    osm_field_min_my_ = 0;
    osm_field_max_mx_ = 0;
    osm_field_max_my_ = 0;
    osm_field_built_progress_s_ = progress_s;
    osm_field_route_id_ = route_id;
    osm_field_valid_ = (latest_route_id_ == route_id && have_route_ && have_graph_path_);
    return;
  }

  // ------------------------------------------------------------
  // Compute a bounding box (in map cells) around the preference window,
  // expanded to cover both the soft corridor and the (bounded) reach of
  // the off-corridor penalty. This keeps the expensive per-cell loop
  // local instead of scanning the entire costmap.
  // ------------------------------------------------------------

  const double corridor = std::max(osm_corridor_width_, 0.0);
  const double bbox_margin = corridor * 2.0 + 1.0;

  double min_wx = std::numeric_limits<double>::max();
  double max_wx = std::numeric_limits<double>::lowest();
  double min_wy = std::numeric_limits<double>::max();
  double max_wy = std::numeric_limits<double>::lowest();

  for (const auto & p : preference_points) {
    min_wx = std::min(min_wx, p.first);
    max_wx = std::max(max_wx, p.first);
    min_wy = std::min(min_wy, p.second);
    max_wy = std::max(max_wy, p.second);
  }

  min_wx -= bbox_margin;
  max_wx += bbox_margin;
  min_wy -= bbox_margin;
  max_wy += bbox_margin;

  unsigned int min_mx = 0;
  unsigned int min_my = 0;
  unsigned int max_mx = size_x > 0 ? size_x - 1 : 0;
  unsigned int max_my = size_y > 0 ? size_y - 1 : 0;

  {
    unsigned int mx;
    unsigned int my;
    if (costmap_->worldToMap(min_wx, min_wy, mx, my)) {
      min_mx = mx;
      min_my = my;
    }
    if (costmap_->worldToMap(max_wx, max_wy, mx, my)) {
      max_mx = mx;
      max_my = my;
    }
  }

  if (min_mx > max_mx) {
    std::swap(min_mx, max_mx);
  }
  if (min_my > max_my) {
    std::swap(min_my, max_my);
  }

  min_mx = std::min(min_mx, size_x > 0 ? size_x - 1 : 0);
  max_mx = std::min(max_mx, size_x > 0 ? size_x - 1 : 0);
  min_my = std::min(min_my, size_y > 0 ? size_y - 1 : 0);
  max_my = std::min(max_my, size_y > 0 ? size_y - 1 : 0);

  // ------------------------------------------------------------
  // Fill the guidance field.
  //
  // This is a SOFT, BOUNDED bias:
  //   - cells right on the route line get ~0 extra cost
  //   - cells within the corridor width get a small Gaussian cost
  //   - cells beyond the corridor get an additional, but capped,
  //     penalty (route_off_corridor_penalty_), so leaving the
  //     corridor is discouraged, never blocked
  //   - the final clamp keeps the total penalty well below
  //     INSCRIBED_INFLATED_OBSTACLE, so it can NEVER by itself make a
  //     cell effectively lethal, and it is never even applied to
  //     already-lethal cells (see createPlan()).
  // ------------------------------------------------------------

  std::vector<unsigned char> field(static_cast<size_t>(size_x) * size_y, 0);

  const double sigma = std::max(osm_route_sigma_, 0.1);
  const double weight = std::max(osm_route_weight_, 0.0);

  for (unsigned int my = min_my; my <= max_my; ++my) {
    for (unsigned int mx = min_mx; mx <= max_mx; ++mx) {
      const unsigned int index = my * size_x + mx;

      double wx;
      double wy;
      costmap_->mapToWorld(mx, my, wx, wy);

      double min_distance_sq = std::numeric_limits<double>::max();

      for (size_t i = 0; i + 1 < preference_points.size(); ++i) {
        const double d2 = pointSegmentDistanceSquared(
          wx, wy,
          preference_points[i].first, preference_points[i].second,
          preference_points[i + 1].first, preference_points[i + 1].second);

        if (d2 < min_distance_sq) {
          min_distance_sq = d2;
        }
      }

      if (!std::isfinite(min_distance_sq)) {
        continue;
      }

      const double distance = std::sqrt(min_distance_sq);
      const double normalized_distance = distance / sigma;

      double penalty =
        weight * (1.0 - std::exp(-0.5 * normalized_distance * normalized_distance));

      penalty = std::clamp(penalty, 0.0, weight);

      if (corridor > 0.0 && distance <= corridor) {
        const double corridor_factor = distance / corridor;
        penalty *= 0.25 + 0.75 * corridor_factor;
      } else if (corridor > 0.0 && distance > corridor) {
        // Keep the OSM route as guidance rather than an absolute
        // geometric plan: leaving the corridor costs more, but the
        // penalty saturates (min(...,1.0)) so it stays finite and
        // never prevents NavFn from routing through here if that is
        // the only traversable option (case: OSM significantly
        // offset from the real road).
        penalty += route_off_corridor_penalty_ *
          std::min((distance - corridor) / corridor, 1.0);
      }

      field[index] = static_cast<unsigned char>(
        std::clamp(static_cast<int>(std::round(penalty)), 0, 252));
    }
  }

  {
    std::lock_guard<std::mutex> lock(route_mutex_);

    // Only accept this field if the route did not change identity
    // while we were calculating it.
    if (latest_route_id_ == route_id && have_route_ && have_graph_path_) {
      osm_cost_penalty_ = std::move(field);
      osm_field_size_x_ = size_x;
      osm_field_size_y_ = size_y;
      osm_field_min_mx_ = min_mx;
      osm_field_min_my_ = min_my;
      osm_field_max_mx_ = max_mx;
      osm_field_max_my_ = max_my;
      osm_field_built_progress_s_ = progress_s;
      osm_field_route_id_ = route_id;
      osm_field_valid_ = true;
    } else {
      osm_field_valid_ = false;
    }
  }

  RCLCPP_DEBUG(
    node->get_logger(),
    "VASCO v3 rebuilt OSM guidance field for route #%u at progress %.1f m "
    "(window [%.1f, %.1f] m, bbox [%u,%u]-[%u,%u])",
    route_id,
    progress_s,
    window_start_s,
    window_end_s,
    min_mx, min_my, max_mx, max_my);
}

nav_msgs::msg::Path VascoV3Navfn::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  nav_msgs::msg::Path plan;

  auto node = node_.lock();

  if (!node || !costmap_ || !navfn_) {
    return plan;
  }

  plan.header.stamp = node->get_clock()->now();
  plan.header.frame_id = global_frame_;

  /*
   * ------------------------------------------------------------
   * 1. Convert start to map cells.
   *
   * The NavFn target (goal cell) is resolved further down, since it
   * may be a route-progress subgoal rather than the final goal.
   * ------------------------------------------------------------
   */

  unsigned int start_mx;
  unsigned int start_my;

  if (!costmap_->worldToMap(
      start.pose.position.x,
      start.pose.position.y,
      start_mx,
      start_my))
  {
    RCLCPP_WARN(
      node->get_logger(),
      "VASCO v3: start position is outside global costmap");

    return plan;
  }

  const unsigned int size_x = costmap_->getSizeInCellsX();
  const unsigned int size_y = costmap_->getSizeInCellsY();

  /*
   * ------------------------------------------------------------
   * 2. Synchronize NavFn dimensions
   * ------------------------------------------------------------
   */

  navfn_->setNavArr(size_x, size_y);

  /*
   * ------------------------------------------------------------
   * 3. Copy the LIVE costmap.
   *
   * V3 NEVER changes Nav2's actual costmap. The copy is our temporary
   * planning costmap, and it is refreshed on every single call, so
   * dynamic obstacles (including anything the semantic segmentation
   * model has written into the costmap) are always current.
   * ------------------------------------------------------------
   */

  std::vector<unsigned char> planner_costmap(
    costmap_->getCharMap(),
    costmap_->getCharMap() + (static_cast<size_t>(size_x) * size_y));

  /*
   * ------------------------------------------------------------
   * 4. Clear the robot's starting cell in the TEMPORARY map
   * ------------------------------------------------------------
   */

  const unsigned int start_index = start_my * size_x + start_mx;
  planner_costmap[start_index] = nav2_costmap_2d::FREE_SPACE;

  /*
   * ------------------------------------------------------------
   * 5. Determine the NavFn target: either a local route-progress
   *    subgoal, or (once the route has effectively been completed)
   *    the actual final goal.
   *
   * THIS IS THE CENTRAL FIX.
   *
   * The old implementation always searched start -> final goal, and
   * only nudged cell costs toward the OSM route. That means whichever
   * branch is geometrically/cost-cheapest to the final goal always
   * wins once its advantage exceeds the OSM cost bonus -- no matter
   * how large that bonus is. Increasing osm_route_weight only makes
   * this failure mode more stubborn everywhere (including places
   * where stubbornness is actively harmful, like obstacle detours);
   * it does not fix the underlying problem.
   *
   * Instead: seed NavFn's search with a target that is itself walked
   * forward along the intended, ordered OSM route, anchored to the
   * robot's actual progress (via /matched_pose). NavFn then only ever
   * has to solve "shortest safe path to a point a bit further down
   * MY intended road", which cannot be short-circuited by a
   * geometrically closer point on the WRONG branch. The real, distant
   * goal only becomes the NavFn target once the robot has genuinely
   * progressed to within one lookahead of the end of the route.
   * ------------------------------------------------------------
   */

  bool use_route_progress = false;
  double progress_s = 0.0;
  uint32_t route_id_snapshot = 0;

  std::vector<std::pair<double, double>> route_points_snapshot;
  std::vector<double> route_cumdist_snapshot;
  double route_total_length_snapshot = 0.0;

  {
    std::lock_guard<std::mutex> lock(route_mutex_);

    if (osm_preference_enabled_ && have_route_ && have_graph_path_ &&
      route_points_cache_.size() >= 2)
    {
      use_route_progress = true;
      route_id_snapshot = latest_route_id_;
      route_points_snapshot = route_points_cache_;
      route_cumdist_snapshot = route_cumdist_cache_;
      route_total_length_snapshot = route_total_length_cache_;
    }
  }

  bool targeting_final_goal = true;
  geometry_msgs::msg::Pose target_pose = goal.pose;

  if (use_route_progress) {
    // ------------------------------------------------------------
    // 5a. Determine current progress along the route.
    //
    // Prefer /matched_pose (this is exactly what it is for). Fall back
    // to the createPlan() start pose if no matched pose has arrived
    // yet. Either way, only search FORWARD from the last known
    // progress (minus a small back-tolerance for jitter) -- never do
    // a fresh global-nearest search, which is what would let a nearby
    // parallel branch or a point behind the robot hijack progress.
    // ------------------------------------------------------------

    geometry_msgs::msg::PoseStamped pose_for_progress;
    bool have_pose_for_progress = false;

    {
      std::lock_guard<std::mutex> lock(route_mutex_);

      if (have_matched_pose_ &&
        (latest_matched_pose_.header.frame_id.empty() ||
        latest_matched_pose_.header.frame_id == global_frame_))
      {
        pose_for_progress = latest_matched_pose_;
        have_pose_for_progress = true;
      }
    }

    if (!have_pose_for_progress) {
      pose_for_progress = start;
      have_pose_for_progress = true;
    }

    double prior_progress_s = 0.0;
    bool had_prior_progress = false;

    {
      std::lock_guard<std::mutex> lock(route_mutex_);
      had_prior_progress = have_progress_;
      prior_progress_s = last_progress_s_;
    }

    // Small back-tolerance so that ordinary localization jitter can't
    // make progress appear to regress, while still allowing genuine
    // forward-window projection.
    const double back_tolerance_m = std::max(5.0, osm_corridor_width_);

    const size_t search_from_index = had_prior_progress ?
      lowerBoundIndexForArcLength(
      route_cumdist_snapshot,
      std::max(prior_progress_s - back_tolerance_m, 0.0)) :
      0;

    const Projection projection = projectOntoPolyline(
      pose_for_progress.pose.position.x,
      pose_for_progress.pose.position.y,
      route_points_snapshot,
      route_cumdist_snapshot,
      search_from_index);

    if (projection.valid && projection.lateral_distance <= matched_pose_tolerance_m_) {
      // Trustworthy fix on the route: advance progress (monotonically,
      // modulo the small back-tolerance already baked into the search
      // window above).
      progress_s = had_prior_progress ?
        std::max(projection.s, prior_progress_s - back_tolerance_m) :
        projection.s;

      std::lock_guard<std::mutex> lock(route_mutex_);
      last_progress_s_ = progress_s;
      last_progress_index_ = projection.segment_index;
      have_progress_ = true;
    } else if (had_prior_progress) {
      // The current fix is too far off the route to be trusted (e.g.
      // matched_pose is lagging, or the robot is deep in an obstacle
      // detour). Keep using the last known good progress rather than
      // resetting to the start of the route or jumping to a
      // spatially-close-but-wrong point.
      progress_s = prior_progress_s;
    } else {
      // No prior progress and no trustworthy fix yet: start from the
      // beginning of the route.
      progress_s = 0.0;

      std::lock_guard<std::mutex> lock(route_mutex_);
      last_progress_s_ = progress_s;
      last_progress_index_ = 0;
      have_progress_ = true;
    }

    // ------------------------------------------------------------
    // 5b. Decide: local subgoal, or final goal?
    //
    // Once the lookahead window reaches (or passes) the end of the
    // route, the intended OSM route has effectively been consumed and
    // the actual destination takes over. Until then, the target is a
    // point walked `route_lookahead_m_` ahead of current progress --
    // this is what keeps NavFn committed to the correct branch at a
    // junction even when the final goal is geometrically closer via a
    // different branch.
    // ------------------------------------------------------------

    const double target_s = progress_s + std::max(route_lookahead_m_, 0.0);

    if (target_s >= route_total_length_snapshot - 1e-6) {
      targeting_final_goal = true;
      target_pose = goal.pose;
    } else {
      double subgoal_x = 0.0;
      double subgoal_y = 0.0;

      if (pointAtArcLength(
          route_points_snapshot, route_cumdist_snapshot, target_s, subgoal_x, subgoal_y))
      {
        targeting_final_goal = false;
        target_pose.position.x = subgoal_x;
        target_pose.position.y = subgoal_y;
        target_pose.position.z = 0.0;
        target_pose.orientation = goal.pose.orientation;
      } else {
        // Should not normally happen given the checks above, but fail
        // safe toward the actual goal rather than producing no plan.
        targeting_final_goal = true;
        target_pose = goal.pose;
      }
    }
  }

  /*
   * ------------------------------------------------------------
   * 6. Resolve the target to a map cell.
   *
   * If it is a route subgoal and that exact cell is not traversable
   * (e.g. the OSM geometry is offset onto a wall, or an obstacle sits
   * exactly on the route), nudge it sideways to the nearest
   * traversable cell within max_route_deviation_m. This is the
   * mechanism for "guided", not "exact-line", OSM following.
   * ------------------------------------------------------------
   */

  unsigned int target_mx;
  unsigned int target_my;

  if (!costmap_->worldToMap(
      target_pose.position.x,
      target_pose.position.y,
      target_mx,
      target_my))
  {
    if (!targeting_final_goal) {
      // The subgoal fell outside the costmap (e.g. right at its edge)
      // -- fall back to the real goal for this cycle.
      targeting_final_goal = true;
      target_pose = goal.pose;

      if (!costmap_->worldToMap(
          target_pose.position.x, target_pose.position.y, target_mx, target_my))
      {
        RCLCPP_WARN(
          node->get_logger(),
          "VASCO v3: goal position is outside global costmap");
        return plan;
      }
    } else {
      RCLCPP_WARN(
        node->get_logger(),
        "VASCO v3: goal position is outside global costmap");
      return plan;
    }
  }

  if (!targeting_final_goal) {
    const double resolution = costmap_->getResolution();
    const unsigned int max_radius_cells = resolution > 1e-6 ?
      static_cast<unsigned int>(std::ceil(max_route_deviation_m_ / resolution)) :
      0;

    unsigned int nudged_mx = target_mx;
    unsigned int nudged_my = target_my;

    if (findNearestTraversableCell(
        planner_costmap, size_x, size_y, target_mx, target_my,
        max_radius_cells, nudged_mx, nudged_my))
    {
      target_mx = nudged_mx;
      target_my = nudged_my;
    } else {
      // No traversable cell near the intended route point at all
      // within the allowed deviation: rather than fail outright, fall
      // back to targeting the real goal this cycle (per-cycle
      // replanning will re-attempt route guidance as soon as it
      // becomes viable again).
      RCLCPP_WARN(
        node->get_logger(),
        "VASCO v3: no traversable cell found within %.1f m of the route "
        "subgoal; falling back to the final goal for this cycle",
        max_route_deviation_m_);

      targeting_final_goal = true;
      target_pose = goal.pose;

      if (!costmap_->worldToMap(
          target_pose.position.x, target_pose.position.y, target_mx, target_my))
      {
        RCLCPP_WARN(
          node->get_logger(),
          "VASCO v3: goal position is outside global costmap");
        return plan;
      }
    }
  }

  /*
   * ------------------------------------------------------------
   * 7. Apply the cached OSM guidance bias.
   *
   * This is a SECONDARY effect on top of the subgoal placement above:
   * it makes NavFn prefer to hug the actual OSM line (case: road and
   * OSM line coincide) while still letting the live costmap pull the
   * path onto nearby traversable space when the OSM line is offset
   * (case: OSM slightly/significantly offset from the physical road),
   * and it is bounded so it never overrides lethal obstacle costs.
   *
   * The field is only rebuilt when route identity or route progress
   * has materially changed -- not on every call.
   * ------------------------------------------------------------
   */

  if (use_route_progress) {
    bool need_build = false;

    {
      std::lock_guard<std::mutex> lock(route_mutex_);

      const double rebuild_threshold_m = std::max(1.0, osm_corridor_width_ * 0.5);

      if (!osm_field_valid_ ||
        osm_field_route_id_ != route_id_snapshot ||
        osm_field_size_x_ != size_x ||
        osm_field_size_y_ != size_y ||
        std::abs(progress_s - osm_field_built_progress_s_) > rebuild_threshold_m)
      {
        need_build = true;
      }
    }

    if (need_build) {
      buildOsmCostField(progress_s, route_id_snapshot, size_x, size_y);
    }

    std::lock_guard<std::mutex> lock(route_mutex_);

    if (osm_field_valid_ &&
      osm_field_size_x_ == size_x &&
      osm_field_size_y_ == size_y &&
      osm_cost_penalty_.size() == planner_costmap.size())
    {
      for (unsigned int my = osm_field_min_my_; my <= osm_field_max_my_; ++my) {
        for (unsigned int mx = osm_field_min_mx_; mx <= osm_field_max_mx_; ++mx) {
          const size_t i = static_cast<size_t>(my) * size_x + mx;

          const unsigned char live_cost = planner_costmap[i];

          // Lethal cells remain lethal: OSM guidance is never allowed
          // to make an unsafe cell look traversable.
          if (live_cost >= nav2_costmap_2d::LETHAL_OBSTACLE) {
            continue;
          }

          const unsigned char osm_penalty = osm_cost_penalty_[i];

          const int new_cost = static_cast<int>(live_cost) + static_cast<int>(osm_penalty);

          planner_costmap[i] = static_cast<unsigned char>(
            std::clamp(
              new_cost, 0,
              static_cast<int>(nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) - 1));
        }
      }
    }
  }

  /*
   * ------------------------------------------------------------
   * 8. Give the temporary costmap to NavFn
   * ------------------------------------------------------------
   */

  navfn_->setCostmap(
    planner_costmap.data(),
    true,
    true);  // allow_unknown_space

  /*
   * ------------------------------------------------------------
   * 9. Configure NavFn start/goal
   *
   * The "goal" handed to NavFn is either the route-progress subgoal or
   * the real final goal, as resolved above. Either way, NavFn performs
   * the exact same Dijkstra/A* search over the live (OSM-biased)
   * costmap that it always did -- obstacle avoidance and traversal
   * decisions are still 100% NavFn's, over 100% current costmap data.
   * ------------------------------------------------------------
   */

  int map_start[2];
  map_start[0] = static_cast<int>(start_mx);
  map_start[1] = static_cast<int>(start_my);

  int map_goal[2];
  map_goal[0] = static_cast<int>(target_mx);
  map_goal[1] = static_cast<int>(target_my);

  navfn_->setStart(map_start);
  navfn_->setGoal(map_goal);

  /*
   * ------------------------------------------------------------
   * 10. Calculate potential field
   * ------------------------------------------------------------
   */

  if (!navfn_->calcNavFnDijkstra(true)) {
    RCLCPP_WARN(
      node->get_logger(),
      "VASCO v3: NavFn failed to calculate a path");

    return plan;
  }

  /*
   * ------------------------------------------------------------
   * 11. Extract path
   * ------------------------------------------------------------
   */

  const int max_cycles = static_cast<int>(std::max(size_x, size_y) * 4);
  const int path_len = navfn_->calcPath(max_cycles);

  if (path_len <= 0) {
    RCLCPP_WARN(
      node->get_logger(),
      "VASCO v3: NavFn could not extract a path");

    return plan;
  }

  float * path_x = navfn_->getPathX();
  float * path_y = navfn_->getPathY();
  const int actual_path_len = navfn_->getPathLen();

  if (path_x == nullptr || path_y == nullptr || actual_path_len <= 0) {
    RCLCPP_WARN(
      node->get_logger(),
      "VASCO v3: NavFn returned invalid path data");

    return plan;
  }

  /*
   * ------------------------------------------------------------
   * 12. Convert NavFn path into nav_msgs/Path
   * ------------------------------------------------------------
   */

  plan.poses.reserve(static_cast<size_t>(actual_path_len));

  for (int i = 0; i < actual_path_len; ++i) {
    geometry_msgs::msg::PoseStamped pose;

    pose.header = plan.header;

    costmap_->mapToWorld(
      path_x[i],
      path_y[i],
      pose.pose.position.x,
      pose.pose.position.y);

    pose.pose.position.z = 0.0;

    double yaw = 0.0;

    if (i == 0) {
      // NavFn's first segment may point behind the robot. Preserve the
      // actual robot heading at the start so the controller can rotate
      // in place before following the route instead of asking the
      // smoother to invent a cusp.
      pose.pose.orientation = start.pose.orientation;
    } else if (actual_path_len >= 2) {
      if (i < actual_path_len - 1) {
        yaw = std::atan2(
          static_cast<double>(path_y[i + 1]) - path_y[i],
          static_cast<double>(path_x[i + 1]) - path_x[i]);
      } else {
        yaw = std::atan2(
          static_cast<double>(path_y[i]) - path_y[i - 1],
          static_cast<double>(path_x[i]) - path_x[i - 1]);
      }
    }

    if (i != 0) {
      pose.pose.orientation.x = 0.0;
      pose.pose.orientation.y = 0.0;
      pose.pose.orientation.z = std::sin(yaw * 0.5);
      pose.pose.orientation.w = std::cos(yaw * 0.5);
    }

    plan.poses.push_back(pose);
  }

  /*
   * ------------------------------------------------------------
   * 13. Make sure the resolved target is exactly represented.
   *
   * IMPORTANT: this only snaps onto the actual final `goal` when we
   * were genuinely targeting it this cycle. When targeting a route
   * subgoal, appending the real (possibly far away, possibly
   * wrong-branch) goal here would silently reintroduce exactly the
   * "cut straight across to the goal" behavior this rewrite exists to
   * prevent. In that case the path legitimately ends at the subgoal;
   * the next planning cycle will extend it further as the robot's
   * route progress advances.
   * ------------------------------------------------------------
   */

  if (!plan.poses.empty()) {
    const auto & last = plan.poses.back();

    const double dx = target_pose.position.x - last.pose.position.x;
    const double dy = target_pose.position.y - last.pose.position.y;
    const double distance_sq = dx * dx + dy * dy;

    if (distance_sq > 1e-8) {
      geometry_msgs::msg::PoseStamped target_stamped;
      target_stamped.header = plan.header;
      target_stamped.pose = target_pose;
      plan.poses.push_back(target_stamped);
    }
  }

  RCLCPP_INFO(
    node->get_logger(),
    "VASCO v3 generated NavFn path with %zu poses (%s)",
    plan.poses.size(),
    targeting_final_goal ? "targeting final goal" : "targeting route subgoal");

  return plan;
}

}  // namespace vasco_v3_navfn

PLUGINLIB_EXPORT_CLASS(
  vasco_v3_navfn::VascoV3Navfn,
  nav2_core::GlobalPlanner)
