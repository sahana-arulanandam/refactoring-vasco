#include "vasco_v3_navfn/vasco_v3_navfn.hpp"

// Fixed VASCO v3 revision: endpoint-target semantics + safest live-costmap target resolution.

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
// These are all generic: they operate on whatever (points, cumdist)
// polyline pair they are given. They are used both for the per-segment
// real geometry (route progression / completion) and for the combined
// ordered-route polyline (soft guidance window only). None of it
// reverses or reinterprets order -- it only ever measures "how far
// along this given sequence" a point falls, or "what world point lies
// at this arc-length".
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

// Target semantics are deliberately two-tiered:
//
//   1. NO_INFORMATION means "unobserved", not "known bad".
//      An unobserved requested target is accepted as-is; it is NOT nudged
//      toward whatever already-visible cell happens to be nearby.
//
//   2. A known cost >= LETHAL_OBSTACLE means "known bad".
//      Only in this case do we relocate the target, and relocation candidates
//      must themselves be confirmed known traversable cells (never unknown).
//
// This distinction is critical with a forward-facing semantic camera: a valid
// destination is very often outside the current classified area.
inline bool isKnownTraversable(unsigned char cost)
{
  return cost != nav2_costmap_2d::NO_INFORMATION &&
    cost < nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
}

inline bool isKnownBad(unsigned char cost)
{
  return cost != nav2_costmap_2d::NO_INFORMATION &&
    cost >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
}

// Search a bounded disk for a confirmed, known traversable cell. 
// Candidates are ranked by:
//   - a small distance term (stay near the requested point), and
//   - the live cost (prefer road interior / lower obstacle inflation),
// so a target sitting on the road edge is pulled toward safer road
// interior without jumping needlessly far away.
//
// UNKNOWN CELLS ARE NEVER CANDIDATES for this relocation search.
bool findBestKnownTraversableCell(
  const std::vector<unsigned char> & costmap_data,
  unsigned int size_x,
  unsigned int size_y,
  unsigned int cx,
  unsigned int cy,
  unsigned int max_radius_cells,
  double resolution,
  unsigned int & out_x,
  unsigned int & out_y)
{
  if (size_x == 0 || size_y == 0 || cx >= size_x || cy >= size_y) {
    return false;
  }

  constexpr double kDistanceCostWeight = 20.0;  // cost units per metre

  bool found = false;
  double best_score = std::numeric_limits<double>::max();
  double best_distance_sq = std::numeric_limits<double>::max();
  unsigned char best_cost = nav2_costmap_2d::LETHAL_OBSTACLE;
  unsigned int best_x = cx;
  unsigned int best_y = cy;

  const int min_x = std::max(
    0, static_cast<int>(cx) - static_cast<int>(max_radius_cells));
  const int max_x = std::min(
    static_cast<int>(size_x) - 1,
    static_cast<int>(cx) + static_cast<int>(max_radius_cells));
  const int min_y = std::max(
    0, static_cast<int>(cy) - static_cast<int>(max_radius_cells));
  const int max_y = std::min(
    static_cast<int>(size_y) - 1,
    static_cast<int>(cy) + static_cast<int>(max_radius_cells));

  for (int y = min_y; y <= max_y; ++y) {
    for (int x = min_x; x <= max_x; ++x) {
      const int dx_cells = x - static_cast<int>(cx);
      const int dy_cells = y - static_cast<int>(cy);
      const double distance_cells_sq =
        static_cast<double>(dx_cells) * dx_cells +
        static_cast<double>(dy_cells) * dy_cells;

      if (distance_cells_sq >
        static_cast<double>(max_radius_cells) * max_radius_cells)
      {
        continue;
      }

      const unsigned char cost =
        costmap_data[static_cast<size_t>(y) * size_x + static_cast<size_t>(x)];

      if (!isKnownTraversable(cost)) {
        continue;
      }

      // Use cell units here. The absolute scaling is converted to the same
      // ranking regardless of map resolution by keeping the distance term
      // modest relative to the live cost.
      const double distance = std::sqrt(distance_cells_sq);
      const double score = static_cast<double>(cost) +
        kDistanceCostWeight * distance * resolution;

      bool better = false;

      if (!found || score < best_score - 1e-9) {
        better = true;
      } else if (std::abs(score - best_score) <= 1e-9) {
        if (distance_cells_sq < best_distance_sq - 1e-9) {
          better = true;
        } else if (
          std::abs(distance_cells_sq - best_distance_sq) <= 1e-9 &&
          cost < best_cost)
        {
          better = true;
        }
      }

      if (better) {
        found = true;
        best_score = score;
        best_distance_sq = distance_cells_sq;
        best_cost = cost;
        best_x = static_cast<unsigned int>(x);
        best_y = static_cast<unsigned int>(y);
      }
    }
  }

  if (!found) {
    return false;
  }

  out_x = best_x;
  out_y = best_y;
  return true;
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

  allow_unknown_ =
    node->declare_parameter<bool>(
      name_ + ".allow_unknown",
      false);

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
   * /route_segments:
   *
   *   Complete ordered OSM route. Each RouteSegment contains the
   *   actual, already-directed segment geometry (points.front() is
   *   that segment's directed start, points.back() its directed end).
   *
   *   This is the sole and authoritative source for:
   *     - ordered segment progression
   *     - segment boundaries
   *     - OSM soft-guidance geometry
   *
   * /matched_pose:
   *
   *   Robot position matched onto the OSM road network. Used to
   *   determine forward progress along the ACTIVE ordered segment
   *   and whether that segment has been completed.
   *
   * The final clicked Nav2 goal is supplied through createPlan().
   * ------------------------------------------------------------
   */

  route_segments_sub_ =
    node->create_subscription<vasco_msgs::msg::RouteSegments>(
      "/route_segments",
      rclcpp::QoS(10),
      std::bind(
        &VascoV3Navfn::routeSegmentsCallback,
        this,
        std::placeholders::_1));

route_status_pub_ =
  node->create_publisher<vasco_msgs::msg::VascoRouteStatus>(
    "/vasco_route_status",
    rclcpp::QoS(1).reliable().transient_local());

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
    "VASCO v3 parameters: allow_unknown=%s, OSM weight=%.2f sigma=%.2f "
    "corridor=%.2f m matched_tolerance=%.2f m "
    "max_deviation=%.2f m",
    allow_unknown_ ? "true" : "false",
    osm_route_weight_,
    osm_route_sigma_,
    osm_corridor_width_,
    matched_pose_tolerance_m_,
    max_route_deviation_m_);
}

void VascoV3Navfn::cleanup()
{
  route_segments_sub_.reset();
  matched_pose_sub_.reset();

  {
    std::lock_guard<std::mutex> lock(route_mutex_);

    route_segment_geometry_.clear();
    route_segment_start_s_.clear();
    num_route_segments_ = 0;
    route_geometry_ready_ = false;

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
  current_segment_index_ = 0;
  current_segment_progress_s_ = 0.0;
  current_segment_search_index_ = 0;
  have_progress_ = false;

  // Any cached guidance field was built against the previous route's
  // progress/active segment and is no longer meaningful.
  osm_field_valid_ = false;
}

void VascoV3Navfn::routeSegmentsCallback(
  const vasco_msgs::msg::RouteSegments::SharedPtr msg)
{
  auto node = node_.lock();

  if (!node || !msg) {
    return;
  }

  if (msg->segments.empty()) {
    std::lock_guard<std::mutex> lock(route_mutex_);

    latest_route_id_ = msg->route_id;
    have_route_ = false;
    route_geometry_ready_ = false;

    route_segment_geometry_.clear();
    route_segment_start_s_.clear();
    num_route_segments_ = 0;

    route_points_cache_.clear();
    route_cumdist_cache_.clear();
    route_total_length_cache_ = 0.0;

    resetRouteProgressLocked();

publishRouteStatus(
  msg->route_id,
  false,
  false);

    RCLCPP_WARN(
      node->get_logger(),
      "VASCO v3 received an empty /route_segments");

    return;
  }

  // ------------------------------------------------------------
  // Validate/build the incoming route into local containers first.
  // Nothing is committed to class state until the ENTIRE message has
  // been validated, so a malformed route can never partially clobber
  // previously-held, still-valid route state.
  // ------------------------------------------------------------

  std::vector<SegmentGeometry> new_segment_geometry;
  std::vector<double> new_segment_start_s;

  new_segment_geometry.reserve(msg->segments.size());
  new_segment_start_s.reserve(msg->segments.size());

  double route_s = 0.0;
  bool valid = true;

  for (const auto & msg_segment : msg->segments) {
    if (msg_segment.points.size() < 2) {
      RCLCPP_WARN(
        node->get_logger(),
        "VASCO v3: route #%u contains segment %d with fewer than 2 points",
        msg->route_id,
        msg_segment.segment_id);

      valid = false;
      break;
    }

    SegmentGeometry geom;
    geom.points.reserve(msg_segment.points.size());

    bool finite_ok = true;

    for (const auto & point : msg_segment.points) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
        finite_ok = false;
        break;
      }

      geom.points.emplace_back(point.x, point.y);
    }

    if (!finite_ok) {
      RCLCPP_WARN(
        node->get_logger(),
        "VASCO v3: route #%u contains non-finite geometry in segment %d",
        msg->route_id,
        msg_segment.segment_id);

      valid = false;
      break;
    }

    geom.cumdist.assign(geom.points.size(), 0.0);

    for (size_t i = 1; i < geom.points.size(); ++i) {
      const double dx = geom.points[i].first - geom.points[i - 1].first;
      const double dy = geom.points[i].second - geom.points[i - 1].second;

      geom.cumdist[i] = geom.cumdist[i - 1] + std::hypot(dx, dy);
    }

    geom.length = geom.cumdist.back();
    geom.valid = geom.length > 1e-6;

    if (!geom.valid) {
      RCLCPP_WARN(
        node->get_logger(),
        "VASCO v3: route #%u contains degenerate segment %d",
        msg->route_id,
        msg_segment.segment_id);

      valid = false;
      break;
    }

    new_segment_start_s.push_back(route_s);
    route_s += geom.length;

    new_segment_geometry.push_back(std::move(geom));
  }

  if (!valid) {
    // Reject the malformed route in full. Mark geometry not-ready so
    // ordered progression is not attempted against a route whose
    // latest update was rejected, but otherwise leave previously-held
    // state (route_segment_geometry_, current_segment_index_, etc.)
    // untouched.
    std::lock_guard<std::mutex> lock(route_mutex_);
    route_geometry_ready_ = false;

    // A rejected route can never be used for ordered progression, so
    // the goal checker must not be left thinking an old route is
    // still active/usable. Publish this explicitly rather than
    // relying on the last (possibly now-stale) status message.
    publishRouteStatus(msg->route_id, false, false);

    RCLCPP_WARN(
      node->get_logger(),
      "VASCO v3: route #%u rejected as malformed; ordered progression "
      "disabled until a valid /route_segments message is received",
      msg->route_id);

    return;
  }

  // Build the combined directed polyline representing the entire
  // ordered route (soft guidance window use only).
  std::vector<std::pair<double, double>> new_route_points;
  std::vector<double> new_route_cumdist;

  for (const auto & geom : new_segment_geometry) {
    for (const auto & point : geom.points) {
      if (!new_route_points.empty()) {
        const auto & last = new_route_points.back();

        if (std::hypot(
            point.first - last.first,
            point.second - last.second) < 1e-6)
        {
          continue;
        }
      }

      new_route_points.push_back(point);
    }
  }

  new_route_cumdist.assign(new_route_points.size(), 0.0);

  for (size_t i = 1; i < new_route_points.size(); ++i) {
    const double dx = new_route_points[i].first - new_route_points[i - 1].first;
    const double dy = new_route_points[i].second - new_route_points[i - 1].second;

    new_route_cumdist[i] = new_route_cumdist[i - 1] + std::hypot(dx, dy);
  }

  const double new_route_total_length =
    new_route_cumdist.empty() ? 0.0 : new_route_cumdist.back();

  // ------------------------------------------------------------
  // Commit atomically.
  // ------------------------------------------------------------

  std::lock_guard<std::mutex> lock(route_mutex_);

  const bool route_id_changed =
    !have_route_ || (msg->route_id != latest_route_id_);

  latest_route_id_ = msg->route_id;

  route_segment_geometry_ = std::move(new_segment_geometry);
  route_segment_start_s_ = std::move(new_segment_start_s);

  route_points_cache_ = std::move(new_route_points);
  route_cumdist_cache_ = std::move(new_route_cumdist);
  route_total_length_cache_ = new_route_total_length;

  num_route_segments_ = route_segment_geometry_.size();
  route_geometry_ready_ = num_route_segments_ > 0;
  have_route_ = true;

  if (route_id_changed) {
    resetRouteProgressLocked();
  } else {
    osm_field_valid_ = false;
  }

  RCLCPP_INFO(
    node->get_logger(),
    "VASCO route #%u activated (%zu ordered segments)",
    latest_route_id_,
    num_route_segments_);

  publishRouteStatus(
    latest_route_id_,
    true,
    false);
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

bool VascoV3Navfn::updateRouteProgressLocked()
{
  // NOTE: caller must already hold route_mutex_.

  if (!have_route_ || !route_geometry_ready_ || !have_matched_pose_) {
    return false;
  }

  if (current_segment_index_ >= num_route_segments_) {
    // Ordered route already fully consumed; nothing to advance.
    return false;
  }

  const SegmentGeometry & active = route_segment_geometry_[current_segment_index_];

  if (!active.valid) {
    return false;
  }

  const double px = latest_matched_pose_.pose.position.x;
  const double py = latest_matched_pose_.pose.position.y;

  const Projection proj = projectOntoPolyline(
    px, py, active.points, active.cumdist, current_segment_search_index_);

  if (!proj.valid || proj.lateral_distance > matched_pose_tolerance_m_) {
    // Not confidently on the active segment's own geometry right now
    // (e.g. mid-obstacle detour, or the matched pose has not caught
    // up yet). Hold progress -- do not reset it, and do not treat
    // this as completion or as license to jump segments.
    return false;
  }

  // Forward-only progress: a projection landing behind previously
  // confirmed progress can never pull it back.
  current_segment_progress_s_ = std::max(current_segment_progress_s_, proj.s);
  current_segment_search_index_ =
    std::max(current_segment_search_index_, proj.segment_index);

  have_progress_ = true;

  const bool segment_complete =
    current_segment_progress_s_ >= (active.length - matched_pose_tolerance_m_);

  if (segment_complete) {
    // Advance AT MOST ONE ordered segment per call -- never a
    // multi-segment jump in a single planning cycle.
    current_segment_index_ += 1;
    current_segment_progress_s_ = 0.0;
    current_segment_search_index_ = 0;

    // The cached guidance field described the segment we just left.
    osm_field_valid_ = false;

    // Tell the caller whether THIS call is the one that just finished
    // consuming the entire ordered route, so it (and only it) can
    // publish the active=true/consumed=true transition exactly once.
    return current_segment_index_ >= num_route_segments_;
  }

  return false;
}

void VascoV3Navfn::buildOsmCostField(
  double window_start_s,
  double window_end_s,
  uint32_t route_id,
  size_t segment_index,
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

  {
    std::lock_guard<std::mutex> lock(route_mutex_);

    if (!have_route_ || !route_geometry_ready_ ||
      route_points_cache_.size() < 2)
    {
      osm_field_valid_ = false;
      return;
    }

    route_points = route_points_cache_;
    route_cumdist = route_cumdist_cache_;
  }

  // ------------------------------------------------------------
  // Build the preference window from the ordered /route_segments
  // geometry.
  //
  // window_start_s and window_end_s are arc-length positions along
  // the combined ordered-route polyline built from /route_segments.
  // They correspond to the remaining portion of the ACTIVE OSM
  // segment.
  //
  // This is ONLY a soft cost preference. It does not determine which
  // segment is active.
  // ------------------------------------------------------------

  const double clamped_start_s = std::clamp(window_start_s, 0.0, route_cumdist.back());
  const double clamped_end_s = std::clamp(window_end_s, clamped_start_s, route_cumdist.back());

  std::vector<std::pair<double, double>> preference_points;

  {
    double start_x = 0.0;
    double start_y = 0.0;

    if (!pointAtArcLength(route_points, route_cumdist, clamped_start_s, start_x, start_y)) {
      osm_field_valid_ = false;
      return;
    }

    preference_points.emplace_back(start_x, start_y);

    const size_t begin_index = lowerBoundIndexForArcLength(route_cumdist, clamped_start_s) + 1;

    for (size_t i = begin_index; i < route_points.size(); ++i) {
      if (route_cumdist[i] >= clamped_end_s) {
        break;
      }
      preference_points.push_back(route_points[i]);
    }

    double end_x = 0.0;
    double end_y = 0.0;

    if (pointAtArcLength(route_points, route_cumdist, clamped_end_s, end_x, end_y)) {
      const auto & last = preference_points.back();
      if (std::hypot(end_x - last.first, end_y - last.second) > 1e-6) {
        preference_points.emplace_back(end_x, end_y);
      }
    }
  }

  if (preference_points.size() < 2) {
    // No usable preference window, e.g. the remaining portion of the
    // active segment is effectively a single point. In that case,
    // simply run NavFn without an OSM preference field this cycle.
    std::lock_guard<std::mutex> lock(route_mutex_);
    osm_cost_penalty_.assign(static_cast<size_t>(size_x) * size_y, 0);
    osm_field_size_x_ = size_x;
    osm_field_size_y_ = size_y;
    osm_field_min_mx_ = 0;
    osm_field_min_my_ = 0;
    osm_field_max_mx_ = 0;
    osm_field_max_my_ = 0;
    osm_field_built_window_start_s_ = window_start_s;
    osm_field_window_end_s_ = window_end_s;
    osm_field_route_id_ = route_id;
    osm_field_segment_index_ = segment_index;
    osm_field_valid_ = (latest_route_id_ == route_id && have_route_ && route_geometry_ready_);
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
  //     corridor is discouraged, never blocked (e.g. to skirt an
  //     obstacle, or because the real road is offset from the OSM
  //     line)
  //   - the final clamp keeps the total penalty well below
  //     INSCRIBED_INFLATED_OBSTACLE, so it can NEVER by itself make a
  //     cell effectively lethal, and it is never even applied to
  //     already-lethal cells (see createPlan()).
  //
  // NOTE: this bias is a SECONDARY effect. It does not decide which
  // OSM segment is active -- createPlan()'s NavFn target (the end of
  // the current segment, from route_segment_geometry_) does that. This
  // field only shapes NavFn's preference for HOW to traverse the
  // currently active segment.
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
    if (latest_route_id_ == route_id && have_route_ && route_geometry_ready_) {
      osm_cost_penalty_ = std::move(field);
      osm_field_size_x_ = size_x;
      osm_field_size_y_ = size_y;
      osm_field_min_mx_ = min_mx;
      osm_field_min_my_ = min_my;
      osm_field_max_mx_ = max_mx;
      osm_field_max_my_ = max_my;
      osm_field_built_window_start_s_ = window_start_s;
      osm_field_window_end_s_ = window_end_s;
      osm_field_route_id_ = route_id;
      osm_field_segment_index_ = segment_index;
      osm_field_valid_ = true;
    } else {
      osm_field_valid_ = false;
    }
  }

  RCLCPP_DEBUG(
    node->get_logger(),
    "VASCO v3 rebuilt OSM guidance field for route #%u segment %zu, "
    "OSM route window [%.1f, %.1f] m (bbox [%u,%u]-[%u,%u])",
    route_id,
    segment_index,
    clamped_start_s,
    clamped_end_s,
    min_mx, min_my, max_mx, max_my);
}

void VascoV3Navfn::publishRouteStatus(
  uint32_t route_id,
  bool active,
  bool consumed)
{
  if (!route_status_pub_) {
    return;
  }

  vasco_msgs::msg::VascoRouteStatus msg;
  msg.route_id = route_id;
  msg.active = active;
  msg.consumed = consumed;

  route_status_pub_->publish(msg);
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
   * is normally the end of the currently active ordered OSM segment,
   * not the final goal.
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
   * 5. Advance ordered-route progress against the latest matched
   * pose, then snapshot route/segment state.
   *
   * use_route_progression is only ever true once a fully valid
   * /route_segments message has been received (route_geometry_ready_).
   * Otherwise VASCO behaves as a plain NavFn planner toward the
   * supplied goal: no route, an empty route, or a route whose
   * geometry failed validation never fabricates segment boundaries.
   * ------------------------------------------------------------
   */

  bool use_route_progression = false;
  uint32_t route_id_snapshot = 0;
  size_t num_segments_snapshot = 0;

  std::vector<SegmentGeometry> segment_geometry_snapshot;
  std::vector<double> segment_start_s_snapshot;

  size_t active_segment_index = 0;
  double active_segment_progress_s = 0.0;

  // True only on the single createPlan() cycle whose call to
  // updateRouteProgressLocked() is the one that advances
  // current_segment_index_ to num_route_segments_ -- i.e. the exact
  // cycle the ordered route becomes consumed. This is what lets us
  // publish/log the active=true,consumed=true transition exactly
  // once, without introducing any separate "consumed" bit that could
  // diverge from current_segment_index_ >= num_route_segments_.
  bool just_consumed = false;
  uint32_t consumed_route_id = 0;

  {
    std::lock_guard<std::mutex> lock(route_mutex_);

    just_consumed = updateRouteProgressLocked();
    consumed_route_id = latest_route_id_;

    if (have_route_ &&
      route_geometry_ready_ &&
      num_route_segments_ > 0 &&
      route_segment_geometry_.size() == num_route_segments_ &&
      route_segment_start_s_.size() == num_route_segments_)
    {
      use_route_progression = true;
      route_id_snapshot = latest_route_id_;
      num_segments_snapshot = num_route_segments_;
      segment_geometry_snapshot = route_segment_geometry_;
      segment_start_s_snapshot = route_segment_start_s_;

      active_segment_index = current_segment_index_;
      active_segment_progress_s = current_segment_progress_s_;
    }
  }

  if (just_consumed) {
    // The existing matched-pose progression logic (unchanged above)
    // has just confirmed that every ordered RouteSegment has genuinely
    // been traversed. Publish this exactly once, here, so the goal
    // checker's cached state can never diverge from
    // current_segment_index_ >= num_route_segments_.
    publishRouteStatus(consumed_route_id, true, true);

    RCLCPP_INFO(
      node->get_logger(),
      "VASCO route #%u consumed",
      consumed_route_id);
  }

  /*
   * ------------------------------------------------------------
   * 6. TARGET SELECTION.
   *
   * THIS IS THE CENTRAL MECHANISM OF VASCO v3.
   *
   * NavFn's target is NEVER simply the final goal (that would make
   * this an ordinary free-space planner). It is the END OF THE
   * CURRENTLY ACTIVE ORDERED OSM SEGMENT, where the segment's own
   * directed geometry comes straight from /route_segments -- and
   * "currently active" is derived from the robot's actual
   * matched-pose progress ALONG THAT SEGMENT'S OWN GEOMETRY,
   * advancing by AT MOST ONE segment per planning cycle (step 5,
   * above).
   *
   * This guarantees:
   *   - a geometrically closer final goal on a later/wrong branch
   *     cannot pull NavFn off the required segment sequence (it isn't
   *     even NavFn's target until the whole route is consumed).
   *   - a 90-degree turn cannot be cut across, because NavFn is never
   *     asked to reach anything beyond the end of the segment leading
   *     up to that turn.
   *   - the robot cannot be interpreted as having skipped a required
   *     segment, because current_segment_index_ only ever advances by
   *     one ordered step at a time.
   *   - being spatially close to a segment's endpoint from the wrong
   *     side/branch cannot falsely complete it, because completion
   *     requires genuine forward PROGRESS along that segment's own
   *     directed geometry, not just proximity to its endpoint.
   *
   * The final clicked goal is NEVER selected merely because the robot
   * is close to the end of the last segment -- only once
   * current_segment_index_ has actually reached num_segments_snapshot.
   * ------------------------------------------------------------
   */

  bool targeting_final_goal = true;
  geometry_msgs::msg::Pose target_pose = goal.pose;

  if (use_route_progression && active_segment_index < num_segments_snapshot) {
    targeting_final_goal = false;

    const SegmentGeometry & target_geom = segment_geometry_snapshot[active_segment_index];

    if (!target_geom.valid || target_geom.points.size() < 2) {
      RCLCPP_WARN(
        node->get_logger(),
        "VASCO v3: no valid geometry for active OSM segment "
        "%zu/%zu; reporting planning failure",
        active_segment_index + 1,
        num_segments_snapshot);

      return plan;
    }

    target_pose.position.x = target_geom.points.back().first;
    target_pose.position.y = target_geom.points.back().second;
    target_pose.position.z = 0.0;

    // Derive the target orientation from the active segment's own
    // directed geometry -- NEVER from the final clicked goal, which
    // has nothing to do with this intermediate waypoint.
    const auto & p0 = target_geom.points[target_geom.points.size() - 2];
    const auto & p1 = target_geom.points.back();

    const double yaw = std::atan2(p1.second - p0.second, p1.first - p0.first);

    target_pose.orientation.x = 0.0;
    target_pose.orientation.y = 0.0;
    target_pose.orientation.z = std::sin(yaw * 0.5);
    target_pose.orientation.w = std::cos(yaw * 0.5);
  }

  /*
   * ------------------------------------------------------------
   * 7. Resolve the target to a map cell.
   *
   * This applies uniformly whether the target is an intermediate OSM
   * segment boundary or the real final goal.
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
    if (targeting_final_goal) {
      RCLCPP_WARN(
        node->get_logger(),
        "VASCO v3: goal position is outside global costmap");
    } else {
      // The end of the currently active OSM segment falls outside the
      // known costmap. Per the ordered-segment design, this is NOT a
      // reason to fall back to the final goal -- report a planning
      // failure for this cycle instead.
      RCLCPP_WARN(
        node->get_logger(),
        "VASCO v3: end of active OSM segment %zu/%zu is outside global costmap; "
        "reporting planning failure",
        active_segment_index + 1,
        num_segments_snapshot);
    }
    return plan;
  }

  /*
   * ------------------------------------------------------------
   * 7a. Two-tier target semantics.
   *
   * IMPORTANT:
   *
   *   UNKNOWN / NO_INFORMATION:
   *     The requested target is not known to be bad. Keep it EXACTLY as
   *     requested. Do not "helpfully" relocate it onto the nearest visible
   *     road cell. If allow_unknown=false, we make a targeted exception
   *     for this planning cycle and let NavFn traverse unknown space so
   *     the robot can move toward an unobserved destination instead of
   *     being forced to rotate until the camera happens to see it.
   *
   *   KNOWN-BAD:
   *     Only a cell that is explicitly known and lethal is relocated.
   *     The replacement must be another CONFIRMED KNOWN TRAVERSABLE cell;
   *     unknown cells are never acceptable relocation candidates.
   *
   * This is the key fix for the camera-facing regression.
   * ------------------------------------------------------------
   */

  const size_t target_index =
    static_cast<size_t>(target_my) * size_x + target_mx;
  const unsigned char requested_target_cost = planner_costmap[target_index];

  const bool target_is_unknown =
    requested_target_cost == nav2_costmap_2d::NO_INFORMATION;

  const bool target_is_known_bad =
    isKnownBad(requested_target_cost);

  bool planning_allow_unknown = allow_unknown_;

  if (target_is_unknown) {
    // The destination itself has not been observed yet. Accept it as-is.
    // This is intentionally a targeted exception to allow_unknown=false:
    // otherwise a forward-facing semantic camera can make every unseen
    // destination unreachable until the robot rotates toward it.
    planning_allow_unknown = true;

    RCLCPP_DEBUG(
      node->get_logger(),
      "VASCO v3: requested target cell (%u,%u) is NO_INFORMATION; "
      "accepting target unchanged and allowing unknown space for this "
      "planning cycle",
      target_mx, target_my);
  } else if (target_is_known_bad) {
    const double resolution = costmap_->getResolution();

    const unsigned int max_radius_cells = resolution > 1e-6 ?
      static_cast<unsigned int>(
      std::ceil(max_route_deviation_m_ / resolution)) : 0;

    unsigned int resolved_mx = target_mx;
    unsigned int resolved_my = target_my;

    if (!findBestKnownTraversableCell(
        planner_costmap,
        size_x,
        size_y,
        target_mx,
        target_my,
        max_radius_cells,
        resolution,
        resolved_mx,
        resolved_my))
    {
      if (targeting_final_goal) {
        RCLCPP_WARN(
          node->get_logger(),
          "VASCO v3: final goal is known-bad and no confirmed traversable "
          "cell was found within %.1f m; reporting planning failure",
          max_route_deviation_m_);
      } else {
        RCLCPP_WARN(
          node->get_logger(),
          "VASCO v3: active OSM segment endpoint is known-bad and no "
          "confirmed traversable cell was found within %.1f m; reporting "
          "planning failure (NOT falling back to the final goal)",
          max_route_deviation_m_);
      }

      return plan;
    }

    const double dx_cells =
      static_cast<double>(resolved_mx) - static_cast<double>(target_mx);
    const double dy_cells =
      static_cast<double>(resolved_my) - static_cast<double>(target_my);
    const double moved_m =
      resolution * std::hypot(dx_cells, dy_cells);

    target_mx = resolved_mx;
    target_my = resolved_my;

    costmap_->mapToWorld(
      target_mx,
      target_my,
      target_pose.position.x,
      target_pose.position.y);

    RCLCPP_DEBUG(
      node->get_logger(),
      "VASCO v3: known-bad target resolved to confirmed traversable "
      "cell (%u,%u), moved %.2f m",
      target_mx, target_my, moved_m);
  } else {
    // Known traversable target: keep it exactly as requested.
    RCLCPP_DEBUG(
      node->get_logger(),
      "VASCO v3: requested target cell (%u,%u) is already known traversable; "
      "no target relocation",
      target_mx, target_my);
  }

  /*
   * ------------------------------------------------------------
   * 8. Apply the cached OSM guidance bias.
   *
   * This is a SECONDARY effect on top of the segment-target placement
   * above: it makes NavFn prefer to hug the actual OSM line (case:
   * road and OSM line coincide) while still letting the live costmap
   * pull the path onto nearby traversable space when the OSM line is
   * offset, or around an obstacle sitting on the route (cases: OSM
   * offset from the physical road; obstacle on the road; grass beside
   * the road already discouraged by the semantic costmap). It is
   * bounded so it never overrides lethal obstacle costs, and it never
   * decides which segment is active -- only how to traverse it.
   *
   * The guidance window's bounds are computed directly from the
   * ordered-route arc lengths (route_segment_start_s_ +
   * per-segment progress/length) -- never by dividing anything.
   *
   * osm_preference_enabled_ only ever gates this soft bias. It never
   * gates ordered segment progression or target selection above.
   * ------------------------------------------------------------
   */

  if (osm_preference_enabled_ &&
    use_route_progression &&
    active_segment_index < num_segments_snapshot)
  {
    const SegmentGeometry & active_geom = segment_geometry_snapshot[active_segment_index];

    const double window_start_s =
      segment_start_s_snapshot[active_segment_index] + active_segment_progress_s;

    const double window_end_s =
      segment_start_s_snapshot[active_segment_index] + active_geom.length;

    bool need_build = false;

    {
      std::lock_guard<std::mutex> lock(route_mutex_);

      const double rebuild_threshold_m =
        std::max(1.0, osm_corridor_width_ * 0.5);

      if (!osm_field_valid_ ||
        osm_field_route_id_ != route_id_snapshot ||
        osm_field_segment_index_ != active_segment_index ||
        osm_field_size_x_ != size_x ||
        osm_field_size_y_ != size_y ||
        std::abs(window_end_s - osm_field_window_end_s_) > 1e-6 ||
        std::abs(window_start_s - osm_field_built_window_start_s_) >
          rebuild_threshold_m)
      {
        need_build = true;
      }
    }

    if (need_build) {
      buildOsmCostField(
        window_start_s, window_end_s, route_id_snapshot, active_segment_index,
        size_x, size_y);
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

          // Unknown is "unobserved", not an OSM-penalized road class.
          // Preserve NO_INFORMATION exactly; NavFn's allow_unknown setting
          // decides whether unknown is traversable this cycle.
          if (live_cost == nav2_costmap_2d::NO_INFORMATION) {
            continue;
          }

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
   * 9. Give the temporary costmap to NavFn
   * ------------------------------------------------------------
   */

  navfn_->setCostmap(
    planner_costmap.data(),
    planning_allow_unknown,
    true);

  /*
   * ------------------------------------------------------------
   * 10. Configure NavFn start/goal.
   *
   * The "goal" handed to NavFn is either the end of the currently
   * active ordered OSM segment (its real, directed end point as
   * published on /route_segments), or (only once the route is
   * genuinely consumed) the real final goal. Either way, NavFn
   * performs the exact same Dijkstra/A* search over the live
   * (OSM-biased) costmap that it always did -- obstacle avoidance and
   * HOW to traverse the segment are still 100% NavFn's decision, over
   * 100% current costmap data. VASCO only ever decides WHICH segment
   * comes next.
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
   * 11. Calculate potential field
   * ------------------------------------------------------------
   */

  if (!navfn_->calcNavFnDijkstra(true)) {
    RCLCPP_WARN(
      node->get_logger(),
      "VASCO v3: NavFn failed to calculate a path "
      "(allow_unknown=%s, target_unknown=%s, target_known_bad=%s, %s)",
      planning_allow_unknown ? "true" : "false",
      target_is_unknown ? "true" : "false",
      target_is_known_bad ? "true" : "false",
      targeting_final_goal ?
      "targeting final goal" :
      "targeting end of active OSM segment -- NOT falling back to the final goal");

    return plan;
  }

  /*
   * ------------------------------------------------------------
   * 12. Extract path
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
   * 13. Convert NavFn path into nav_msgs/Path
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

if (actual_path_len >= 2) {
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

pose.pose.orientation.x = 0.0;
pose.pose.orientation.y = 0.0;
pose.pose.orientation.z = std::sin(yaw * 0.5);
pose.pose.orientation.w = std::cos(yaw * 0.5);

    plan.poses.push_back(pose);
  }

  /*
   * ------------------------------------------------------------
   * 14. Make sure the resolved target is exactly represented.
   *
   * target_pose already holds the CORRECT target for this cycle --
   * either the (possibly nudged) end of the active OSM segment, or
   * the real final goal -- never the final goal while an intermediate
   * segment is active. Appending it here just guarantees the plan
   * ends exactly there, without silently reintroducing the "cut
   * straight across to the goal" behavior this planner exists to
   * prevent: when targeting an intermediate segment, the path
   * legitimately ends at that segment's real directed endpoint, and
   * the next planning cycle will extend it further once matched-pose
   * progress along that segment's own geometry confirms it is done.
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

  if (targeting_final_goal) {
    RCLCPP_INFO(
      node->get_logger(),
      "VASCO v3 generated NavFn path with %zu poses (targeting resolved final goal, "
      "route consumed)",
      plan.poses.size());
  } else {
    RCLCPP_INFO(
      node->get_logger(),
      "VASCO v3 generated NavFn path with %zu poses (targeting end of ordered "
      "OSM segment %zu/%zu, progress=%.1f/%.1f m along that segment's real geometry)",
      plan.poses.size(),
      active_segment_index + 1,
      num_segments_snapshot,
      active_segment_progress_s,
      segment_geometry_snapshot[active_segment_index].length);
  }

  return plan;
}

}  // namespace vasco_v3_navfn

PLUGINLIB_EXPORT_CLASS(
  vasco_v3_navfn::VascoV3Navfn,
  nav2_core::GlobalPlanner)
