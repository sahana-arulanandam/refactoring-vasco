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

// Estimates the local direction of travel (yaw, radians) of the
// polyline at arc-length `s` by sampling the polyline `half_window`
// metres before and after `s` (each sample clamped to [0, total
// length], so it is safe at the very start/end of the polyline) and
// taking the chord between the two samples. Built on
// pointAtArcLength(). Returns false if the polyline is unusable or the
// sampled chord is degenerate.
bool tangentYawAtArcLength(
  const std::vector<std::pair<double, double>> & points,
  const std::vector<double> & cumdist,
  double s,
  double half_window,
  double & out_yaw)
{
  if (points.size() < 2 || cumdist.size() != points.size()) {
    return false;
  }

  const double total = cumdist.back();
  const double s_before = std::clamp(s - half_window, 0.0, total);
  const double s_after = std::clamp(s + half_window, 0.0, total);

  double bx = 0.0;
  double by = 0.0;
  double ax = 0.0;
  double ay = 0.0;

  if (!pointAtArcLength(points, cumdist, s_before, bx, by) ||
    !pointAtArcLength(points, cumdist, s_after, ax, ay))
  {
    return false;
  }

  const double dx = ax - bx;
  const double dy = ay - by;

  if (std::hypot(dx, dy) < 1e-6) {
    return false;
  }

  out_yaw = std::atan2(dy, dx);
  return true;
}

// A cell is treated as traversable for the purposes of resolving the
// temporary OSM LOOKAHEAD target if NavFn itself can route to it. (The
// final goal uses the stricter, road-aware resolveGoalOntoRoad().)
// NavFn::setCostmap() maps every cost >= 253
// (INSCRIBED_INFLATED_OBSTACLE, i.e. the inflation ring right around
// a lethal obstacle, and LETHAL_OBSTACLE) to its internal obstacle
// cost, so only costs BELOW INSCRIBED_INFLATED_OBSTACLE are usable
// targets. Accepting 253 here would let the search "resolve" a target
// onto an inflation-ring cell that NavFn then cannot plan to.
// NO_INFORMATION is treated as traversable, consistent with this
// planner calling NavFn with allow_unknown_space = true.
inline bool isTraversableForTargetSearch(unsigned char cost)
{
  if (cost == nav2_costmap_2d::NO_INFORMATION) {
    return true;
  }
  return cost < nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
}

// Spiral/ring search outward from (cx, cy) for the nearest traversable
// cell, up to max_radius_cells away. This is what turns "the OSM
// target point says drive through that wall" into "drive toward
// the nearest traversable space near that point" -- i.e. guided, not
// exact-line, OSM following.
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

// Resolves the FINAL GOAL onto the middle of the road, using only the
// live costmap.
//
// A cell counts as "road" only if it is KNOWN (not NO_INFORMATION) and
// its cost is <= max_road_cost. That deliberately excludes:
//   - lethal / inscribed cells,
//   - high-cost but non-lethal cells (e.g. semantically-labelled grass),
//   - unknown space (e.g. grass beyond the range the semantic layer
//     covers), even though NavFn itself is allowed to plan through it.
//
//   1. Goal cell is road                -> keep it as-is.
//   2. Otherwise find the Euclidean-nearest road cell within
//      max_radius_cells of the goal.  (That is the road EDGE.)
//   3. Move inward to the road's centre: walk uphill on the distance-to-
//      non-road ("clearance") field, starting from that edge cell, until
//      clearance stops increasing (the medial axis) OR reaches
//      max_clearance_cells (comfortably inside; there is no point walking
//      into the middle of a huge open area). On a straight road this is
//      the perpendicular projection of the goal onto its centre line.
//
// Returns false if no road cell exists within max_radius_cells (the
// caller then reports a planning failure).
bool resolveGoalOntoRoad(
  const std::vector<unsigned char> & costmap_data,
  unsigned int size_x,
  unsigned int size_y,
  unsigned int goal_mx,
  unsigned int goal_my,
  unsigned int max_radius_cells,
  unsigned int max_clearance_cells,
  unsigned char max_road_cost,
  unsigned int & out_x,
  unsigned int & out_y,
  double & out_clearance_cells,
  double & out_edge_distance_cells)
{
  // NavFn forces the outermost ring of costmap cells to obstacle, so the
  // map border is never road either.
  auto is_road = [&](unsigned int mx, unsigned int my) -> bool {
      if (mx == 0 || my == 0 || mx + 1 >= size_x || my + 1 >= size_y) {
        return false;
      }
      const unsigned char c = costmap_data[static_cast<size_t>(my) * size_x + mx];
      return c != nav2_costmap_2d::NO_INFORMATION && c <= max_road_cost;
    };

  out_x = goal_mx;
  out_y = goal_my;
  out_clearance_cells = 0.0;
  out_edge_distance_cells = 0.0;

  if (is_road(goal_mx, goal_my)) {
    return true;
  }

  // The centre walk only ever needs to reach max_clearance_cells of
  // clearance; bound how far from the edge cell it may wander.
  const long long clearance_cap = static_cast<long long>(max_clearance_cells);
  const long long climb_radius = 2LL * clearance_cap + 4LL;

  // Window: nearest-road search radius + centre-walk radius + margin for
  // the clearance field to see the far edge of the road.
  const long long win = std::min<long long>(
    static_cast<long long>(max_radius_cells) + climb_radius + clearance_cap + 2LL,
    1024LL);

  const int gx = static_cast<int>(goal_mx);
  const int gy = static_cast<int>(goal_my);
  const int x0 = static_cast<int>(std::max<long long>(0LL, gx - win));
  const int y0 = static_cast<int>(std::max<long long>(0LL, gy - win));
  const int x1 = static_cast<int>(
    std::min<long long>(static_cast<long long>(size_x) - 1LL, gx + win));
  const int y1 = static_cast<int>(
    std::min<long long>(static_cast<long long>(size_y) - 1LL, gy + win));
  const int W = x1 - x0 + 1;
  const int H = y1 - y0 + 1;

  // Clearance field: distance (cells) from each road cell to the nearest
  // non-road cell in the window. Non-road cells are 0. Cells outside the
  // window are not seeded, i.e. they do not shrink clearance.
  constexpr float kInf = 1e9f;
  constexpr float kDiag = 1.41421356f;

  std::vector<float> clearance(static_cast<size_t>(W) * H, kInf);

  for (int y = 0; y < H; ++y) {
    for (int x = 0; x < W; ++x) {
      if (!is_road(static_cast<unsigned int>(x0 + x), static_cast<unsigned int>(y0 + y))) {
        clearance[static_cast<size_t>(y) * W + x] = 0.0f;
      }
    }
  }

  for (int y = 0; y < H; ++y) {
    for (int x = 0; x < W; ++x) {
      const size_t i = static_cast<size_t>(y) * W + x;
      float d = clearance[i];
      if (d == 0.0f) {continue;}
      if (x > 0) {d = std::min(d, clearance[i - 1] + 1.0f);}
      if (y > 0) {
        d = std::min(d, clearance[i - W] + 1.0f);
        if (x > 0) {d = std::min(d, clearance[i - W - 1] + kDiag);}
        if (x < W - 1) {d = std::min(d, clearance[i - W + 1] + kDiag);}
      }
      clearance[i] = d;
    }
  }

  for (int y = H - 1; y >= 0; --y) {
    for (int x = W - 1; x >= 0; --x) {
      const size_t i = static_cast<size_t>(y) * W + x;
      float d = clearance[i];
      if (d == 0.0f) {continue;}
      if (x < W - 1) {d = std::min(d, clearance[i + 1] + 1.0f);}
      if (y < H - 1) {
        d = std::min(d, clearance[i + W] + 1.0f);
        if (x < W - 1) {d = std::min(d, clearance[i + W + 1] + kDiag);}
        if (x > 0) {d = std::min(d, clearance[i + W - 1] + kDiag);}
      }
      clearance[i] = d;
    }
  }

  auto clr = [&](int ax, int ay) -> float {
      return clearance[static_cast<size_t>(ay - y0) * W + static_cast<size_t>(ax - x0)];
    };

  // 2. Euclidean-nearest road cell to the goal (the road edge).
  const long long r = static_cast<long long>(max_radius_cells);
  long long best_d2 = std::numeric_limits<long long>::max();
  int ex = 0;
  int ey = 0;

  for (long long dy = -r; dy <= r; ++dy) {
    const int ay = gy + static_cast<int>(dy);
    if (ay < y0 || ay > y1) {continue;}
    for (long long dx = -r; dx <= r; ++dx) {
      const long long d2 = dx * dx + dy * dy;
      if (d2 > r * r || d2 >= best_d2) {continue;}
      const int ax = gx + static_cast<int>(dx);
      if (ax < x0 || ax > x1) {continue;}
      if (clr(ax, ay) > 0.0f) {
        best_d2 = d2;
        ex = ax;
        ey = ay;
      }
    }
  }

  if (best_d2 == std::numeric_limits<long long>::max()) {
    return false;
  }

  // 3. Walk uphill on clearance to the middle of the road.
  int cx = ex;
  int cy = ey;
  const int max_steps = static_cast<int>(climb_radius + 8);

  for (int step = 0; step < max_steps; ++step) {
    if (clr(cx, cy) >= static_cast<float>(max_clearance_cells)) {break;}

    const float here = clr(cx, cy);
    float best = here;
    long long best_goal_d2 = std::numeric_limits<long long>::max();
    int bx = cx;
    int by = cy;

    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        if (dx == 0 && dy == 0) {continue;}
        const int ax = cx + dx;
        const int ay = cy + dy;
        if (ax < x0 || ax > x1 || ay < y0 || ay > y1) {continue;}
        const long long ddx = ax - ex;
        const long long ddy = ay - ey;
        if (ddx * ddx + ddy * ddy > climb_radius * climb_radius) {continue;}
        const float c = clr(ax, ay);
        if (c <= here + 1e-4f) {continue;}

        // Highest clearance wins. Among equal-clearance neighbours (e.g.
        // straight in vs. diagonally in from a straight edge), take the
        // one nearest the requested goal, so the goal is projected
        // straight across the road instead of drifting along it.
        const long long gdx = ax - gx;
        const long long gdy = ay - gy;
        const long long goal_d2 = gdx * gdx + gdy * gdy;

        if (c > best + 1e-4f || (c > best - 1e-4f && goal_d2 < best_goal_d2)) {
          best = std::max(best, c);
          best_goal_d2 = goal_d2;
          bx = ax;
          by = ay;
        }
      }
    }

    if (bx == cx && by == cy) {break;}
    cx = bx;
    cy = by;
  }

  out_x = static_cast<unsigned int>(cx);
  out_y = static_cast<unsigned int>(cy);
  out_clearance_cells = static_cast<double>(clr(cx, cy));
  out_edge_distance_cells = std::sqrt(static_cast<double>(best_d2));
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

  route_lookahead_m_ =
    node->declare_parameter<double>(
      name_ + ".route_lookahead_m",
      15.0);

  goal_road_max_cost_ =
    node->declare_parameter<int>(
      name_ + ".goal_road_max_cost",
      100);

  if (goal_road_max_cost_ < 0 ||
    goal_road_max_cost_ >= static_cast<int>(nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE))
  {
    RCLCPP_WARN(
      node->get_logger(),
      "VASCO v3: %s.goal_road_max_cost=%d is outside [0, %d]; clamping",
      name_.c_str(),
      goal_road_max_cost_,
      static_cast<int>(nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) - 1);

    goal_road_max_cost_ = std::clamp(
      goal_road_max_cost_, 0,
      static_cast<int>(nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) - 1);
  }

  goal_road_center_clearance_m_ =
    node->declare_parameter<double>(
      name_ + ".goal_road_center_clearance_m",
      2.5);

  if (!std::isfinite(goal_road_center_clearance_m_) || goal_road_center_clearance_m_ < 0.0) {
    RCLCPP_WARN(
      node->get_logger(),
      "VASCO v3: %s.goal_road_center_clearance_m=%.2f is not a non-negative "
      "finite distance; using the default of 2.5 m",
      name_.c_str(),
      goal_road_center_clearance_m_);

    goal_road_center_clearance_m_ = 2.5;
  }

  if (!std::isfinite(route_lookahead_m_) || route_lookahead_m_ <= 0.0) {
    RCLCPP_WARN(
      node->get_logger(),
      "VASCO v3: %s.route_lookahead_m=%.2f is not a positive finite "
      "distance; using the default of 15.0 m",
      name_.c_str(),
      route_lookahead_m_);

    route_lookahead_m_ = 15.0;
  }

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
    "VASCO v3 OSM parameters: weight=%.2f sigma=%.2f "
    "corridor=%.2f m matched_tolerance=%.2f m "
    "max_deviation=%.2f m route_lookahead=%.2f m goal_road_max_cost=%d "
    "goal_road_center_clearance=%.2f m",
    osm_route_weight_,
    osm_route_sigma_,
    osm_corridor_width_,
    matched_pose_tolerance_m_,
    max_route_deviation_m_,
    route_lookahead_m_,
    goal_road_max_cost_,
    goal_road_center_clearance_m_);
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
  // OSM segment is active -- current_segment_index_ (driven by
  // matched-pose progress along route_segment_geometry_) does that, and
  // createPlan()'s NavFn target (a lookahead point on the active
  // segment) is derived from it. This field only shapes NavFn's
  // preference for HOW to traverse the currently active segment.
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
   * is normally a lookahead point on the currently active ordered OSM
   * segment, not the final goal.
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
   * this an ordinary free-space planner). While an ordered OSM
   * segment is active it is a TEMPORARY LOOKAHEAD TARGET ON THAT
   * SEGMENT:
   *
   *   matched_s = matched-pose progress along the ACTIVE segment's
   *               own directed geometry (step 5), clamped to
   *               [0, segment length]
   *   target_s  = min(matched_s + route_lookahead_m_, segment length)
   *
   * and the target point/orientation are interpolated from that same
   * segment geometry (points/cumdist, exactly as published on
   * /route_segments) at target_s. As matched-pose progress increases,
   * the target moves forward with it; near the end of the segment it
   * is clamped to the segment's directed end.
   *
   * The temporary target is ONLY a planning target. The segment's
   * directed END remains the COMPLETION boundary, and completion is
   * decided exclusively by updateRouteProgressLocked() (step 5) from
   * matched-pose progress. Nothing here -- including NavFn reaching
   * the temporary target -- ever advances current_segment_index_.
   * "Currently active" is still derived from the robot's actual
   * matched-pose progress ALONG THAT SEGMENT'S OWN GEOMETRY,
   * advancing by AT MOST ONE segment per planning cycle.
   *
   * NOTE: /matched_pose is only used (via step 5) to locate progress
   * along the OSM geometry. The NavFn START is still the physical
   * robot pose passed in as `start`; matched_s is an arc-length
   * along OSM geometry, never a costmap position for the robot.
   *
   * This guarantees:
   *   - a geometrically closer final goal on a later/wrong branch
   *     cannot pull NavFn off the required segment sequence (it isn't
   *     even NavFn's target until the whole route is consumed).
   *   - a sharp bend inside a segment, or a 90-degree turn at its
   *     end, cannot be cut across by optimising toward a distant
   *     point past the bend: NavFn only ever looks a bounded distance
   *     ahead along the segment, and never beyond its end.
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
   *
   * Whichever target is chosen here is only a REQUEST: step 7 resolves
   * it against the live costmap (final goal included) before NavFn runs.
   * ------------------------------------------------------------
   */

  bool targeting_final_goal = true;
  geometry_msgs::msg::Pose target_pose = goal.pose;

  // Arc-length (along the ACTIVE segment) of the temporary NavFn
  // target; only meaningful while !targeting_final_goal. Kept at this
  // scope for the summary log at the end of createPlan().
  double active_target_s = 0.0;

  if (use_route_progression && active_segment_index < num_segments_snapshot) {
    targeting_final_goal = false;

    const SegmentGeometry & target_geom = segment_geometry_snapshot[active_segment_index];

    if (!target_geom.valid || target_geom.points.size() < 2 ||
      target_geom.cumdist.size() != target_geom.points.size())
    {
      RCLCPP_WARN(
        node->get_logger(),
        "VASCO v3: no valid geometry for active OSM segment "
        "%zu/%zu; reporting planning failure",
        active_segment_index + 1,
        num_segments_snapshot);

      return plan;
    }

    // Clamp matched progress into the segment. Progress is normally
    // already within [0, length] (it comes from a projection onto this
    // segment), but never trust it blindly.
    const double matched_s = std::isfinite(active_segment_progress_s) ?
      std::clamp(active_segment_progress_s, 0.0, target_geom.length) :
      0.0;

    // route_lookahead_m_ is guaranteed finite and > 0 by configure().
    active_target_s = std::min(matched_s + route_lookahead_m_, target_geom.length);

    double target_x = 0.0;
    double target_y = 0.0;

    if (!pointAtArcLength(
        target_geom.points, target_geom.cumdist, active_target_s, target_x, target_y) ||
      !std::isfinite(target_x) || !std::isfinite(target_y))
    {
      // Same failure semantics as an invalid active segment: this is
      // NOT a reason to fall back to the final goal.
      RCLCPP_WARN(
        node->get_logger(),
        "VASCO v3: could not interpolate lookahead target at %.1f m along "
        "active OSM segment %zu/%zu; reporting planning failure",
        active_target_s,
        active_segment_index + 1,
        num_segments_snapshot);

      return plan;
    }

    target_pose.position.x = target_x;
    target_pose.position.y = target_y;
    target_pose.position.z = 0.0;

    // Derive the target orientation from the active segment's own
    // directed geometry at the target -- NEVER from the final clicked
    // goal, which has nothing to do with this intermediate waypoint.
    // Sample slightly before/after the target along the segment
    // (clamped at both ends of the segment) and use that chord.
    constexpr double kTangentHalfWindowM = 1.0;

    double yaw = 0.0;

    if (!tangentYawAtArcLength(
        target_geom.points, target_geom.cumdist, active_target_s,
        kTangentHalfWindowM, yaw))
    {
      // Degenerate local chord (e.g. geometry that doubles back on
      // itself right at the target). Fall back to the segment's
      // overall directed heading; if even that is degenerate, keep 0.
      const auto & first = target_geom.points.front();
      const auto & last = target_geom.points.back();

      if (std::hypot(last.first - first.first, last.second - first.second) > 1e-6) {
        yaw = std::atan2(last.second - first.second, last.first - first.first);
      } else {
        yaw = 0.0;
      }
    }

    target_pose.orientation.x = 0.0;
    target_pose.orientation.y = 0.0;
    target_pose.orientation.z = std::sin(yaw * 0.5);
    target_pose.orientation.w = std::cos(yaw * 0.5);
  }

  /*
   * ------------------------------------------------------------
   * 7. Resolve the target to a map cell AGAINST THE LIVE COSTMAP.
   *
   * OSM-derived coordinates (and a clicked goal snapped from OSM) are
   * only a guide: they may sit on grass, beyond the range the semantic
   * layer covers, or under an obstacle, a little off the physical road.
   * NavFn must never be asked to reach such a point literally.
   *
   * (a) FINAL GOAL (once the ordered route is consumed, or when no valid
   *     route is loaded and this is a plain NavFn plan):
   *       - goal cell is ROAD (known, cost <= goal_road_max_cost_)
   *                            -> keep the requested goal as-is.
   *       - otherwise          -> project it onto the MIDDLE of the
   *                               nearest road (resolveGoalOntoRoad()).
   *     High-cost non-lethal cells (grass) and UNKNOWN cells are NOT
   *     road, even though NavFn is allowed to plan through them.
   *
   * (b) Temporary LOOKAHEAD target on the active OSM segment:
   *       - target cell traversable for NavFn -> keep it.
   *       - otherwise          -> nearest such cell (unchanged).
   *
   * In both cases, if nothing suitable exists within
   * max_route_deviation_m_ the cycle is a planning failure. There is NO
   * fallback to the literal (unsafe) coordinate, and while an OSM
   * segment is active there is also NO fallback to the final goal.
   *
   * The search runs on planner_costmap BEFORE the soft OSM bias is
   * added (step 8). Every cell it accepts stays passable for NavFn
   * after the bias, because the bias is clamped to <=
   * INSCRIBED_INFLATED_OBSTACLE - 1 and never touches NO_INFORMATION
   * cells.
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
      // The lookahead target on the currently active OSM segment falls
      // outside the known costmap. Per the ordered-segment design, this
      // is NOT a reason to fall back to the final goal -- report a
      // planning failure for this cycle instead.
      RCLCPP_WARN(
        node->get_logger(),
        "VASCO v3: lookahead target (%.1f m along active OSM segment %zu/%zu) "
        "is outside global costmap; reporting planning failure",
        active_target_s,
        active_segment_index + 1,
        num_segments_snapshot);
    }
    return plan;
  }

  {
    const double resolution = costmap_->getResolution();

    // Guard against a misconfigured (NaN / negative) max_route_deviation_m_:
    // casting such a value to unsigned int is undefined behaviour.
    const double search_radius_m = std::isfinite(max_route_deviation_m_) ?
      std::max(max_route_deviation_m_, 0.0) :
      0.0;

    const unsigned int max_radius_cells = resolution > 1e-6 ?
      static_cast<unsigned int>(std::ceil(search_radius_m / resolution)) :
      0;

    const unsigned int requested_mx = target_mx;
    const unsigned int requested_my = target_my;
    const unsigned char requested_cost =
      planner_costmap[static_cast<size_t>(requested_my) * size_x + requested_mx];

    unsigned int resolved_mx = requested_mx;
    unsigned int resolved_my = requested_my;
    double clearance_m = 0.0;
    double edge_distance_m = 0.0;
    bool found = false;

    if (targeting_final_goal) {
      double clearance_cells = 0.0;
      double edge_distance_cells = 0.0;

      const unsigned int max_clearance_cells = resolution > 1e-6 ?
        static_cast<unsigned int>(std::ceil(goal_road_center_clearance_m_ / resolution)) :
        0;

      found = resolveGoalOntoRoad(
        planner_costmap, size_x, size_y, requested_mx, requested_my,
        max_radius_cells, max_clearance_cells,
        static_cast<unsigned char>(goal_road_max_cost_),
        resolved_mx, resolved_my, clearance_cells, edge_distance_cells);

      clearance_m = clearance_cells * resolution;
      edge_distance_m = edge_distance_cells * resolution;
    } else {
      found = findNearestTraversableCell(
        planner_costmap, size_x, size_y, requested_mx, requested_my,
        max_radius_cells, resolved_mx, resolved_my);
    }

    if (!found) {
      if (targeting_final_goal) {
        RCLCPP_WARN(
          node->get_logger(),
          "VASCO v3: no road cell (known, cost <= %d) found within %.1f m of the "
          "final goal (%.2f, %.2f; cell cost %u); reporting planning failure "
          "(NOT targeting the goal cell)",
          goal_road_max_cost_,
          search_radius_m,
          target_pose.position.x,
          target_pose.position.y,
          static_cast<unsigned int>(requested_cost));
      } else {
        RCLCPP_WARN(
          node->get_logger(),
          "VASCO v3: no traversable cell found within %.1f m of the lookahead "
          "target (%.1f m along active OSM segment %zu/%zu); reporting planning "
          "failure (NOT falling back to the final goal)",
          search_radius_m,
          active_target_s,
          active_segment_index + 1,
          num_segments_snapshot);
      }

      return plan;
    }

    const bool target_moved =
      (resolved_mx != requested_mx) || (resolved_my != requested_my);

    if (targeting_final_goal && target_moved) {
      const unsigned char resolved_cost =
        planner_costmap[static_cast<size_t>(resolved_my) * size_x + resolved_mx];

      RCLCPP_INFO(
        node->get_logger(),
        "VASCO v3: final goal (%.2f, %.2f) is not on the road (cell cost %u, "
        "road = known & cost <= %d); projected onto road centre: cell cost %u, "
        "%.2f m clear of non-road; nearest road was %.2f m away (limit %.1f m), "
        "target moved %.2f m in total",
        target_pose.position.x,
        target_pose.position.y,
        static_cast<unsigned int>(requested_cost),
        goal_road_max_cost_,
        static_cast<unsigned int>(resolved_cost),
        clearance_m,
        edge_distance_m,
        search_radius_m,
        std::hypot(
          static_cast<double>(resolved_mx) - static_cast<double>(requested_mx),
          static_cast<double>(resolved_my) - static_cast<double>(requested_my)) * resolution);
    }

    target_mx = resolved_mx;
    target_my = resolved_my;

    // Keep target_pose consistent with the actual cell NavFn is being
    // asked to reach, so that step 14 appends the true target rather
    // than the original OSM point / clicked goal. Orientation is left
    // untouched (segment tangent, or the clicked goal's own heading).
    //
    // The intermediate lookahead target has always been snapped to its
    // cell centre. The final goal is only re-positioned when it was
    // actually moved, so a goal that already sits on the road keeps its
    // exact requested coordinates.
    if (!targeting_final_goal || target_moved) {
      costmap_->mapToWorld(
        target_mx, target_my, target_pose.position.x, target_pose.position.y);
    }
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
    true,
    true);  // allow_unknown_space

  /*
   * ------------------------------------------------------------
   * 10. Configure NavFn start/goal.
   *
   * The START handed to NavFn is always the physical robot pose
   * supplied to createPlan() (never /matched_pose). The "goal" is
   * either the temporary lookahead target on the currently active
   * ordered OSM segment (route_lookahead_m_ ahead of matched-pose
   * progress, clamped to the segment's directed end, interpolated from
   * the geometry published on /route_segments), or (only once the
   * route is genuinely consumed) the real final goal. Either way,
   * NavFn performs the exact same Dijkstra/A* search over the live
   * (OSM-biased) costmap that it always did -- obstacle avoidance and
   * HOW to traverse the segment are still 100% NavFn's decision, over
   * 100% current costmap data. VASCO only ever decides WHICH segment
   * comes next and how far ahead along it NavFn is asked to plan.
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
      "VASCO v3: NavFn failed to calculate a path (%s)",
      targeting_final_goal ?
      "targeting final goal" :
      "targeting lookahead point on active OSM segment -- reporting planning "
      "failure, NOT falling back to the final goal");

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
   * either the (possibly nudged) lookahead point on the active OSM
   * segment, or the (possibly nudged) real final goal -- never the
   * final goal while an ordered segment is active. Appending it here
   * just guarantees the
   * plan ends exactly there, without silently reintroducing the "cut
   * straight across to the goal" behavior this planner exists to
   * prevent: while a segment is active, the path legitimately ends at
   * the lookahead point (at most the segment's real directed end),
   * and each later planning cycle moves that point forward as
   * matched-pose progress along the segment's own geometry increases.
   * Reaching it does NOT complete the segment.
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
    } else if (targeting_final_goal) {
      // NavFn's last path point already coincides with the resolved final
      // goal (always the case when the goal was moved onto a traversable
      // cell centre). Nothing to append, but the final pose must still
      // carry the clicked goal's heading rather than the path tangent.
      plan.poses.back().pose.orientation = target_pose.orientation;
    }
  }

  if (targeting_final_goal) {
    RCLCPP_INFO(
      node->get_logger(),
      "VASCO v3 generated NavFn path with %zu poses (targeting final goal, "
      "route consumed)",
      plan.poses.size());
  } else {
    RCLCPP_INFO(
      node->get_logger(),
      "VASCO v3 generated NavFn path with %zu poses (targeting lookahead point "
      "on ordered OSM segment %zu/%zu: matched progress=%.1f m, target=%.1f m, "
      "lookahead=%.1f m, segment length=%.1f m)",
      plan.poses.size(),
      active_segment_index + 1,
      num_segments_snapshot,
      active_segment_progress_s,
      active_target_s,
      route_lookahead_m_,
      segment_geometry_snapshot[active_segment_index].length);
  }

  return plan;
}

}  // namespace vasco_v3_navfn

PLUGINLIB_EXPORT_CLASS(
  vasco_v3_navfn::VascoV3Navfn,
  nav2_core::GlobalPlanner)
