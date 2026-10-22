#include "vasco_v3_navfn/vasco_v3_navfn.hpp"

// Current VASCO v3 revision: ordered-segment lookahead, OSM-outside-map fallback, and known-traversable target resolution.

/*
 * =======================
 *
 * VASCO is a Nav2 GlobalPlanner plugin. Nav2 calls createPlan() again and
 * again as the robot moves; this file does not drive the motors itself.
 * It returns a nav_msgs/Path for Nav2's controller to follow.
 *
 * Three sources of information have different jobs:
 *   1. /route_segments: the ordered route intention. It says which directed
 *      road segment must be handled now, and which segment comes next.
 *   2. /matched_pose: where another node believes the robot lies along OSM.
 *      VASCO uses it to update forward-only progress on the active segment.
 *   3. The live costmap: the current local picture of obstacles/known space.
 *      VASCO copies it for each plan and uses that copy to decide where the
 *      robot can actually travel.
 *
 * NavFn does the grid search. VASCO's job is to pick a suitable temporary
 * target, make OSM a bounded preference rather than a wall, and validate the
 * path NavFn returned.
 *
 * A normal planning cycle, in broad strokes:
 *   configure()                 get Nav2 resources and create subscriptions
 *   routeSegmentsCallback()     validate/cache the ordered OSM segments
 *   matchedPoseCallback()        remember the newest matched robot pose
 *   createPlan()                 copy the live costmap and update route progress
 *     -> select a rolling target on the ACTIVE segment
 *     -> if that OSM geometry is outside the rolling map, use a forward-ray
 *        target based on that same segment's direction (never jump to a later
 *        segment or directly to the final goal just because OSM is out of view)
 *     -> resolve the requested target to known, connected traversable space
 *     -> optionally add the small OSM guidance penalty to the temporary map
 *     -> run NavFn, clean its output, and check the returned path for safety
 *
 * Coordinate vocabulary used below:
 *   world coordinates (x, y) = metres in the costmap's global frame.
 *   map coordinates (mx, my) = integer indices of a costmap grid cell.
 *   resolution             = metres represented by one cell.
 *   arc-length s            = distance, in metres, measured along a polyline.
 *   cost                    = occupancy/traversability value stored per cell.
 *
 * A few C++ patterns you will see repeatedly:
 *   const T & value  : read an existing value without copying or changing it.
 *   T & output       : a reference used by a function to write a result back.
 *   std::vector<T>   : a dynamically sized array.
 *   std::lock_guard  : take a mutex for this scope, then release it on exit.
 *   return false     : a helper could not produce a valid result; callers decide
 *                      whether to try a fallback or stop this planning cycle.
 *
 */

#include <algorithm>
#include <cstddef>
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


// Estimates the local directed yaw of a polyline at arc-length `s`.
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

// Finds the furthest point forward along an active OSM segment that:
//   - is no more than `max_ahead_m` from matched progress in arc-length,
//   - is no more than `max_ahead_m` from the physical robot start, and
//   - lies inside the current rolling/global costmap.
//
// The search walks backward from the desired lookahead point, so if the
// requested point is just outside the rolling window we naturally pick
// the furthest still-usable point rather than treating that as a planning
// failure.
bool findForwardInBoundsSegmentTarget(
  const SegmentGeometry & geom,
  double matched_s,
  double max_ahead_m,
  double robot_x,
  double robot_y,
  nav2_costmap_2d::Costmap2D * costmap,
  double & out_s,
  double & out_x,
  double & out_y)
{
  if (!costmap || !geom.valid || geom.points.size() < 2 ||
    geom.cumdist.size() != geom.points.size() ||
    !std::isfinite(matched_s) || !std::isfinite(max_ahead_m) ||
    max_ahead_m <= 0.0)
  {
    return false;
  }

  const double lower_s = std::clamp(matched_s, 0.0, geom.length);
  const double desired_s = std::min(lower_s + max_ahead_m, geom.length);
  const double resolution = std::max(costmap->getResolution(), 0.01);
  const double step_m = std::max(0.02, 0.5 * resolution);
  const double range_tol = std::max(0.05, resolution);

  for (double s = desired_s; s >= lower_s - 1e-9; s -= step_m) {
    const double sample_s = std::max(lower_s, s);

    if (!pointAtArcLength(
        geom.points, geom.cumdist, sample_s, out_x, out_y))
    {
      continue;
    }

    if (std::hypot(out_x - robot_x, out_y - robot_y) > max_ahead_m + range_tol) {
      continue;
    }

    unsigned int mx = 0;
    unsigned int my = 0;
    if (!costmap->worldToMap(out_x, out_y, mx, my)) {
      continue;
    }

    out_s = sample_s;
    return true;
  }

  return false;
}

// Fallback used when NO point of the active OSM segment's forward
// window lies inside the current rolling costmap (OSM line offset from
// the real road, or the road bends out of the window).
//
// OSM stays authoritative for ORDER and DIRECTION: the target is built
// from the robot's own position along the active segment's local
// directed tangent, never from the final goal and never from another
// segment. It is capped by both the lookahead horizon and the
// remaining length of the ACTIVE segment (so it cannot run past the
// segment end into the next one). NavFn + the live costmap then find
// the actual drivable path; step 7 projects the point onto known
// traversable space.
//
// out_dir_s receives the arc-length at which the direction was sampled
// (diagnostics and target yaw).
// Beginner note: this fallback is intentionally NOT a nearest-point projection
// back onto the OSM line. If every forward OSM sample is outside the rolling
// map, it estimates the active segment's direction (yaw), starts at the actual
// robot position, and tests points along that forward ray until one lies inside
// the map. Target occupancy/reachability is checked later in createPlan().
// That separation matters: "inside the costmap" only means that the location is
// represented by the map grid; it does not by itself mean the cell is drivable.
bool findForwardSegmentFallbackTarget(
  const SegmentGeometry & geom,
  double matched_s,
  double max_ahead_m,
  double robot_x,
  double robot_y,
  nav2_costmap_2d::Costmap2D * costmap,
  double & out_dir_s,
  double & out_x,
  double & out_y)
{
  if (!costmap || !geom.valid || geom.points.size() < 2 ||
    geom.cumdist.size() != geom.points.size() ||
    !std::isfinite(matched_s) || !std::isfinite(max_ahead_m) ||
    max_ahead_m <= 0.0 || !std::isfinite(robot_x) || !std::isfinite(robot_y))
  {
    return false;
  }

  const double resolution = std::max(costmap->getResolution(), 0.01);
  const double step_m = std::max(0.02, 0.5 * resolution);

  const double lower_s = std::clamp(matched_s, 0.0, geom.length);
  const double remaining = geom.length - lower_s;
  const double desired_s = std::min(lower_s + max_ahead_m, geom.length);

  // Forward direction: segment tangent halfway through the forward window.
  const double dir_s = lower_s + 0.5 * (desired_s - lower_s);
  double yaw = 0.0;
  if (!tangentYawAtArcLength(geom.points, geom.cumdist, dir_s, 1.0, yaw)) {
    const auto & first = geom.points.front();
    const auto & last = geom.points.back();
    if (std::hypot(last.first - first.first, last.second - first.second) <= 1e-6) {
      return false;
    }
    yaw = std::atan2(last.second - first.second, last.first - first.first);
  }

  const double ux = std::cos(yaw);
  const double uy = std::sin(yaw);

  // Never aim past the end of the active segment, nor past the horizon.
  const double d_max = std::min(max_ahead_m, remaining);
  const double d_min = 2.0 * resolution;
  if (d_max < d_min) {
    return false;
  }

  for (double d = d_max; d >= d_min - 1e-9; d -= step_m) {
    const double x = robot_x + ux * d;
    const double y = robot_y + uy * d;

    unsigned int mx = 0;
    unsigned int my = 0;
    if (!costmap->worldToMap(x, y, mx, my)) {
      continue;
    }

    out_x = x;
    out_y = y;
    out_dir_s = dir_s;
    return true;
  }

  return false;
}

// Builds a rolling-horizon target toward the real final goal. The goal
// itself does NOT need to be inside the current rolling/global costmap.
// We choose a point no more than `max_ahead_m` from the physical start,
// along the direct goal direction, and back up until that point is inside
// the available map window.
bool findRollingGoalTarget(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  double max_ahead_m,
  nav2_costmap_2d::Costmap2D * costmap,
  geometry_msgs::msg::Pose & out_pose)
{
  if (!costmap || !std::isfinite(max_ahead_m) || max_ahead_m <= 0.0) {
    return false;
  }

  const double sx = start.pose.position.x;
  const double sy = start.pose.position.y;
  const double gx = goal.pose.position.x;
  const double gy = goal.pose.position.y;

  const double dx = gx - sx;
  const double dy = gy - sy;
  const double distance = std::hypot(dx, dy);

  if (!std::isfinite(distance)) {
    return false;
  }

  if (distance <= 1e-6) {
    out_pose = goal.pose;
    unsigned int mx = 0;
    unsigned int my = 0;
    return costmap->worldToMap(out_pose.position.x, out_pose.position.y, mx, my);
  }

  const double target_distance = std::min(max_ahead_m, distance);
  const double ux = dx / distance;
  const double uy = dy / distance;

  const double resolution = std::max(costmap->getResolution(), 0.01);
  const double step_m = std::max(0.02, 0.5 * resolution);
  const double range_tol = std::max(0.05, resolution);

  for (double d = target_distance; d >= -1e-9; d -= step_m) {
    const double sample_d = std::max(0.0, d);
    const double x = sx + ux * sample_d;
    const double y = sy + uy * sample_d;

    unsigned int mx = 0;
    unsigned int my = 0;
    if (!costmap->worldToMap(x, y, mx, my)) {
      continue;
    }

    out_pose = goal.pose;
    out_pose.position.x = x;
    out_pose.position.y = y;
    out_pose.position.z = 0.0;

    // Preserve the final-goal orientation only when the actual final goal
    // is the selected target; otherwise point the temporary target toward
    // the final destination.
    if (std::abs(sample_d - distance) <= range_tol) {
      out_pose.orientation = goal.pose.orientation;
    } else {
      const double yaw = std::atan2(gy - y, gx - x);
      out_pose.orientation.x = 0.0;
      out_pose.orientation.y = 0.0;
      out_pose.orientation.z = std::sin(yaw * 0.5);
      out_pose.orientation.w = std::cos(yaw * 0.5);
    }

    return true;
  }

  return false;
}

// Target semantics are deliberately safety-first:
//
//   1. NO_INFORMATION means "unobserved", so it is not a valid driving target.
//      An unobserved requested target must be projected onto a known cell that
//      is traversable and connected to the robot (after the bounded start-gap
//      bridge, if that exception applies).
//
//   2. A known cost >= INSCRIBED_INFLATED_OBSTACLE is not traversable.
//      Relocation candidates must be confirmed known traversable cells.
//
// This lets a distant OSM target guide direction without authorizing travel
// through terrain that the live costmap has not established as traversable.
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

// Flood-fills (4-connected, matching NavFn's propagation) outward from the
// robot start over KNOWN traversable cells only, bounded to
// `max_radius_cells` of the start. The result is the set of cells NavFn can
// genuinely reach without ever touching unknown (NO_INFORMATION), lethal or
// inscribed space. Any target must come from this set, which is what makes
// "never plan through places with no costmap" a hard guarantee rather than
// a hope.
// Think of this as a small breadth-first search (BFS) over the costmap grid.
// It begins at the robot's start cell and visits only 4-neighbour cells that
// are known and traversable, stopping at max_radius_cells. A value of 1 in the
// returned mask means "connected to the start under these rules"; 0 means that
// the cell must not be selected as a target by the later projection logic.
// The queue stores flattened cell indices, where index = y * size_x + x.
std::vector<unsigned char> computeReachableKnownMask(
  const std::vector<unsigned char> & costmap_data,
  unsigned int size_x,
  unsigned int size_y,
  unsigned int start_mx,
  unsigned int start_my,
  unsigned int max_radius_cells,
  size_t & out_count)
{
  std::vector<unsigned char> mask(static_cast<size_t>(size_x) * size_y, 0);
  out_count = 0;

  if (start_mx >= size_x || start_my >= size_y) {
    return mask;
  }

  const double r2 = static_cast<double>(max_radius_cells) * max_radius_cells;
  std::vector<size_t> queue;
  queue.reserve(4096);

  const size_t start_idx = static_cast<size_t>(start_my) * size_x + start_mx;
  mask[start_idx] = 1;
  queue.push_back(start_idx);

  static const int kNx[4] = {1, -1, 0, 0};
  static const int kNy[4] = {0, 0, 1, -1};

  size_t head = 0;
  while (head < queue.size()) {
    const size_t idx = queue[head++];
    const int x = static_cast<int>(idx % size_x);
    const int y = static_cast<int>(idx / size_x);

    for (int k = 0; k < 4; ++k) {
      const int nx = x + kNx[k];
      const int ny = y + kNy[k];
      if (nx < 0 || ny < 0 || nx >= static_cast<int>(size_x) ||
        ny >= static_cast<int>(size_y))
      {
        continue;
      }

      const size_t nidx = static_cast<size_t>(ny) * size_x + nx;
      if (mask[nidx]) {
        continue;
      }

      const double dxs = static_cast<double>(nx) - static_cast<double>(start_mx);
      const double dys = static_cast<double>(ny) - static_cast<double>(start_my);
      if (dxs * dxs + dys * dys > r2) {
        continue;
      }

      if (!isKnownTraversable(costmap_data[nidx])) {
        continue;
      }

      mask[nidx] = 1;
      queue.push_back(nidx);
    }
  }

  out_count = queue.size();
  return mask;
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
  unsigned int & out_y,
  unsigned int anchor_mx,
  unsigned int anchor_my,
  unsigned int max_anchor_distance_cells,
  double distance_cost_weight,
  const std::vector<unsigned char> * allowed_mask = nullptr)
{
  if (size_x == 0 || size_y == 0 || cx >= size_x || cy >= size_y) {
    return false;
  }

  const double kDistanceCostWeight = distance_cost_weight;  // cost units per metre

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

      const int anchor_dx = x - static_cast<int>(anchor_mx);
      const int anchor_dy = y - static_cast<int>(anchor_my);
      const double anchor_distance_sq =
        static_cast<double>(anchor_dx) * anchor_dx +
        static_cast<double>(anchor_dy) * anchor_dy;

      if (anchor_distance_sq >
        static_cast<double>(max_anchor_distance_cells) * max_anchor_distance_cells)
      {
        continue;
      }

      const unsigned char cost =
        costmap_data[static_cast<size_t>(y) * size_x + static_cast<size_t>(x)];

      if (!isKnownTraversable(cost)) {
        continue;
      }

      // Optional reachability filter (known-traversable flood fill from
      // the robot start).
      if (allowed_mask != nullptr &&
        !(*allowed_mask)[static_cast<size_t>(y) * size_x + static_cast<size_t>(x)])
      {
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


// ------------------------------------------------------------
// Path sanitising for ConstrainedSmoother.
//
// ConstrainedSmoother's Ceres residuals divide by segment lengths and
// use normalised direction vectors, so it produces NaN Jacobians when
// the path has (near-)zero-length hops, sharp cusps / spikes, or too
// few points. Everything here is applied to the world-frame points
// BEFORE they become nav_msgs/Path poses.
// ------------------------------------------------------------

using Point2 = std::pair<double, double>;

inline double dist2d(const Point2 & a, const Point2 & b)
{
  return std::hypot(a.first - b.first, a.second - b.second);
}

// This helper improves the shape/conditioning of NavFn's returned point list.
// It is NOT the obstacle-avoidance algorithm and does not choose a new route:
// NavFn already did the grid search. The final safety sampler in createPlan()
// still checks the cleaned polyline against the temporary costmap afterwards.
std::vector<Point2> sanitizePathPoints(
  const std::vector<Point2> & raw,
  double min_spacing)
{
  // 1. Drop non-finite points.
  std::vector<Point2> pts;
  pts.reserve(raw.size());
  for (const auto & p : raw) {
    if (std::isfinite(p.first) && std::isfinite(p.second)) {
      pts.push_back(p);
    }
  }
  if (pts.size() < 2) {
    return pts;
  }

  // 2. Enforce a minimum spacing. The first point (robot start) and the
  //    last point (target) are always kept: if the last point is too
  //    close to what we have, the earlier point gives way instead.
  std::vector<Point2> out;
  out.reserve(pts.size());
  out.push_back(pts.front());

  for (size_t i = 1; i < pts.size(); ++i) {
    const bool is_last = (i + 1 == pts.size());

    if (!is_last) {
      if (dist2d(pts[i], out.back()) >= min_spacing) {
        out.push_back(pts[i]);
      }
      continue;
    }

    while (out.size() >= 2 && dist2d(pts[i], out.back()) < min_spacing) {
      out.pop_back();
    }
    if (dist2d(pts[i], out.back()) >= min_spacing) {
      out.push_back(pts[i]);
    }
    // else: whole path collapses to a single point (start == target).
  }

  // 3. Remove spikes / cusps: a point where the path turns back on
  //    itself by more than ~120 degrees.
  bool changed = true;
  int guard = 0;
  while (changed && out.size() >= 3 && guard++ < 100) {
    changed = false;
    for (size_t i = 1; i + 1 < out.size(); ++i) {
      const double v1x = out[i].first - out[i - 1].first;
      const double v1y = out[i].second - out[i - 1].second;
      const double v2x = out[i + 1].first - out[i].first;
      const double v2y = out[i + 1].second - out[i].second;
      const double n1 = std::hypot(v1x, v1y);
      const double n2 = std::hypot(v2x, v2y);
      if (n1 < 1e-9 || n2 < 1e-9 ||
        (v1x * v2x + v1y * v2y) / (n1 * n2) < -0.5)
      {
        out.erase(out.begin() + static_cast<std::ptrdiff_t>(i));
        changed = true;
        break;
      }
    }
  }

  // 4. Very short polylines (2-3 points) are resampled to 4 evenly
  //    spaced points along the same polyline so the smoother has enough
  //    points to build its residual blocks.
  if (out.size() >= 2 && out.size() < 4) {
    std::vector<double> cum(out.size(), 0.0);
    for (size_t i = 1; i < out.size(); ++i) {
      cum[i] = cum[i - 1] + dist2d(out[i], out[i - 1]);
    }
    const double total = cum.back();
    if (total >= 3.0 * min_spacing) {
      std::vector<Point2> resampled;
      for (int k = 0; k < 4; ++k) {
        const double s = total * static_cast<double>(k) / 3.0;
        size_t j = 1;
        while (j + 1 < cum.size() && cum[j] < s) {
          ++j;
        }
        const double seg = cum[j] - cum[j - 1];
        const double t = seg > 1e-9 ? std::clamp((s - cum[j - 1]) / seg, 0.0, 1.0) : 0.0;
        resampled.emplace_back(
          out[j - 1].first + t * (out[j].first - out[j - 1].first),
          out[j - 1].second + t * (out[j].second - out[j - 1].second));
      }
      out = std::move(resampled);
    }
  }

  return out;
}

}  // namespace

// Nav2 lifecycle setup. The weak parent pointer avoids owning the lifecycle
// node; lock() gives us a temporary shared_ptr while we configure. The costmap
// and its global frame come from Nav2, while subscriptions deliver route intent
// and the matched robot pose from the user's other nodes.
void VascoV3Navfn::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;
  name_ = name;
  tf_ = tf;

  // A WeakPtr does not keep the ROS node alive by itself. lock() succeeds only
  // while the parent node still exists; if shutdown has started, we cannot
  // safely declare parameters or create publishers/subscriptions.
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
      15.0);

  osm_route_sigma_ =
    node->declare_parameter<double>(
      name_ + ".osm_route_sigma",
      3.0);

  osm_corridor_width_ =
    node->declare_parameter<double>(
      name_ + ".osm_corridor_width",
      3.0);

  matched_pose_tolerance_m_ =
    node->declare_parameter<double>(
      name_ + ".matched_pose_tolerance_m",
      2.0);

  route_off_corridor_penalty_ =
    node->declare_parameter<double>(
      name_ + ".route_off_corridor_penalty",
      12.0);

  // The OSM line is guidance only. Even if a deployment YAML contains the
  // older, much larger weights, its contribution is capped at a small number
  // of cost units so live drivable-road costs dominate.
  node->declare_parameter<double>(
    name_ + ".osm_penalty_cap",
    12.0);

  max_route_deviation_m_ =
    node->declare_parameter<double>(
      name_ + ".max_route_deviation_m",
      6.0);

  // Kept as a ROS parameter rather than a class member so this .cpp remains
  // ABI-compatible with the current vasco_v3_navfn.hpp. createPlan() reads
  // the value each cycle, which also makes the configured 8 m horizon explicit.
  double configured_route_lookahead_m =
    node->declare_parameter<double>(
      name_ + ".route_lookahead_m",
      8.0);

  // Cost units per metre traded off against live cost when projecting the
  // OSM target onto the real road. Higher = stay closer to the OSM point;
  // lower = prefer the lowest-cost (road interior) cell even if further away.
  node->declare_parameter<double>(
    name_ + ".target_projection_distance_weight",
    4.0);

  // Allow the planner to bridge a short, forward-facing unobserved strip
  // immediately in front of the robot. This models the camera's near-field
  // blind gap without treating all unknown space as free. Only NO_INFORMATION
  // cells in a bounded route-aligned corridor are changed in the temporary
  // planning copy; the live costmap is never modified.
  node->declare_parameter<double>(
    name_ + ".start_unknown_gap_tolerance_m",
    1.0);
  node->declare_parameter<double>(
    name_ + ".start_unknown_gap_half_width_m",
    0.75);

  if (!std::isfinite(configured_route_lookahead_m) || configured_route_lookahead_m <= 0.0) {
    RCLCPP_WARN(
      node->get_logger(),
      "VASCO v3: %s.route_lookahead_m=%.2f is invalid; using 8.0 m",
      name_.c_str(),
      configured_route_lookahead_m);

    node->set_parameter(
      rclcpp::Parameter(name_ + ".route_lookahead_m", 8.0));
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

  node->get_parameter(name_ + ".route_lookahead_m", configured_route_lookahead_m);

  RCLCPP_INFO(
    node->get_logger(),
    "VASCO v3 parameters: allow_unknown requested=%s (planning is known-only), "
    "OSM weight=%.2f sigma=%.2f corridor=%.2f m matched_tolerance=%.2f m "
    "max_deviation=%.2f m route_lookahead=%.2f m",
    allow_unknown_ ? "true" : "false",
    osm_route_weight_,
    osm_route_sigma_,
    osm_corridor_width_,
    matched_pose_tolerance_m_,
    max_route_deviation_m_,
    configured_route_lookahead_m);
}

// Lifecycle cleanup: stop receiving new messages and release cached planning
// state. Nav2 can later configure/activate this plugin again as needed.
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

// Reset the persistent "where am I in the ordered route?" state. This is not
// a geometric reset of the robot; it is a reset of route bookkeeping. The
// caller holds route_mutex_ so callbacks/planning cannot observe half a reset.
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

// Runs when /route_segments publishes a new ordered route. The callback first
// builds and validates a complete replacement in local variables; only after
// all segments pass validation does it lock and commit the new route. This
// avoids leaving a half-old / half-new route in shared state.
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

// Keep only the newest matched pose. This callback intentionally does not
// advance route progress itself; createPlan() consumes the latest pose while
// holding route_mutex_, so route progression stays coordinated with planning.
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

// Advance progress only on the ACTIVE segment. The function's name ending in
// "Locked" is a convention: its caller must already own route_mutex_. A pose
// that is far from this segment is treated as uncertain (for example during an
// obstacle detour), so the planner holds its progress instead of jumping ahead.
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

// Convert route geometry into a low-strength cost added to nearby grid cells.
// NavFn sees these extra costs as a preference to stay near OSM, not a command
// that forbids leaving it. Existing obstacle/unknown costs remain authoritative.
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
  double osm_penalty_cap = 12.0;
  node->get_parameter(name_ + ".osm_penalty_cap", osm_penalty_cap);
  if (!std::isfinite(osm_penalty_cap)) {
    osm_penalty_cap = 12.0;
  }
  // Keep this cap bounded even if a YAML override is accidentally enormous.
  osm_penalty_cap = std::clamp(osm_penalty_cap, 0.0, 30.0);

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

      // OSM is a weak directional preference, never a substitute for the
      // live traversability costs. Keep its contribution small enough that
      // it cannot swamp the road's own cost gradient.
      penalty = std::clamp(penalty, 0.0, osm_penalty_cap);
      field[index] = static_cast<unsigned char>(std::lround(penalty));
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

// Main planning entry point called by Nav2. A nav_msgs::msg::Path is returned
// on success. On any condition where this implementation cannot establish a
// valid safe path, the function returns the default-constructed path (empty
// poses), allowing Nav2 to report planning failure for this cycle.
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

  double route_lookahead_m = 8.0;
  node->get_parameter(name_ + ".route_lookahead_m", route_lookahead_m);
  if (!std::isfinite(route_lookahead_m) || route_lookahead_m <= 0.0) {
    route_lookahead_m = 8.0;
  }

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

  // std::vector's iterator-range constructor makes a private byte-for-byte copy
  // of the live grid. Later edits (clearing the start cell, bridging the small
  // unknown gap, adding OSM preference) affect only this vector, never Nav2's
  // shared live costmap. Row-major storage means cell (mx,my) is at my*size_x+mx.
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
    // This lock protects route callback state from concurrent access. The
    // lock_guard releases automatically when this brace-delimited scope ends,
    // including if the function returns early later in the scope.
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
   * NavFn's target is NEVER simply the final goal while an ordered
   * segment is active (that would make this an ordinary free-space
   * planner). It is a ROLLING LOOKAHEAD TARGET along the CURRENTLY
   * ACTIVE ORDERED OSM SEGMENT, chosen as far forward as is usable
   * within route_lookahead_m and never beyond that segment's end.
   * The segment's own directed geometry comes straight from
   * /route_segments -- and "currently active" is derived from the robot's actual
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

  // Arc-length of the temporary active-segment target. Kept for diagnostics.
  double active_target_s = 0.0;

  // True when no OSM point was inside the costmap and the target is a
  // forward ray along the active segment's direction instead.
  bool target_is_fallback_ray = false;

  if (use_route_progression && active_segment_index < num_segments_snapshot) {
    targeting_final_goal = false;

    const SegmentGeometry & target_geom = segment_geometry_snapshot[active_segment_index];

    if (!target_geom.valid || target_geom.points.size() < 2 ||
      target_geom.cumdist.size() != target_geom.points.size())
    {
      RCLCPP_WARN(
        node->get_logger(),
        "VASCO v3: no valid geometry for active OSM segment %zu/%zu; "
        "reporting planning failure",
        active_segment_index + 1,
        num_segments_snapshot);

      return plan;
    }

    const double matched_s = std::isfinite(active_segment_progress_s) ?
      std::clamp(active_segment_progress_s, 0.0, target_geom.length) : 0.0;

    double target_x = 0.0;
    double target_y = 0.0;

    // First choice: use actual OSM geometry, taking the furthest point within
    // the lookahead that also lies inside the current rolling costmap. If all
    // sampled OSM points lie just outside the moving map window, try the local
    // forward-ray fallback immediately below instead of failing immediately.
    if (!findForwardInBoundsSegmentTarget(
        target_geom,
        matched_s,
        route_lookahead_m,
        start.pose.position.x,
        start.pose.position.y,
        costmap_,
        active_target_s,
        target_x,
        target_y))
    {
      // No OSM point of the forward window is inside the rolling costmap.
      // That is NOT a planning failure: keep following the ACTIVE
      // segment's forward direction and let NavFn find the real road.
      if (!findForwardSegmentFallbackTarget(
          target_geom,
          matched_s,
          route_lookahead_m,
          start.pose.position.x,
          start.pose.position.y,
          costmap_,
          active_target_s,
          target_x,
          target_y))
      {
        RCLCPP_WARN(
          node->get_logger(),
          "VASCO v3: no OSM point within %.1f m ahead on active segment "
          "%zu/%zu is inside the costmap, and no forward local target could "
          "be built along that segment (remaining length %.2f m); "
          "reporting planning failure",
          route_lookahead_m,
          active_segment_index + 1,
          num_segments_snapshot,
          target_geom.length - matched_s);

        return plan;
      }

      target_is_fallback_ray = true;

      RCLCPP_INFO_THROTTLE(
        node->get_logger(),
        *node->get_clock(),
        2000,
        "VASCO v3: OSM segment %zu/%zu is outside the current costmap; "
        "using a forward local target along the segment direction "
        "(%.1f m from robot) instead of the OSM point",
        active_segment_index + 1,
        num_segments_snapshot,
        std::hypot(
          target_x - start.pose.position.x,
          target_y - start.pose.position.y));
    }

    target_pose.position.x = target_x;
    target_pose.position.y = target_y;
    target_pose.position.z = 0.0;

    constexpr double kTangentHalfWindowM = 1.0;
    double yaw = 0.0;

    if (!tangentYawAtArcLength(
        target_geom.points,
        target_geom.cumdist,
        active_target_s,
        kTangentHalfWindowM,
        yaw))
    {
      const auto & first = target_geom.points.front();
      const auto & last = target_geom.points.back();

      if (std::hypot(last.first - first.first, last.second - first.second) > 1e-6) {
        yaw = std::atan2(last.second - first.second, last.first - first.first);
      }
    }

    target_pose.orientation.x = 0.0;
    target_pose.orientation.y = 0.0;
    target_pose.orientation.z = std::sin(yaw * 0.5);
    target_pose.orientation.w = std::cos(yaw * 0.5);
  } else {
    // The ordered route is fully consumed (or absent). The final goal is
    // still treated as a rolling-horizon objective: its exact world point
    // does NOT have to be inside the current rolling costmap.
    if (!findRollingGoalTarget(start, goal, route_lookahead_m, costmap_, target_pose)) {
      RCLCPP_WARN(
        node->get_logger(),
        "VASCO v3: could not construct a %.1f m rolling target toward the "
        "final goal inside the current global costmap",
        route_lookahead_m);

      return plan;
    }
  }

  /*
   * ------------------------------------------------------------
   * 7. Resolve the rolling target against the live costmap.
   *
   * Preserve the OSM route as the forward target. If its cell is already
   * known traversable and connected to the robot, keep it exactly as chosen;
   * do not replace a valid target with a cheaper cell closer to the robot.
   *
   * UNKNOWN targets are not accepted as targets and never enable unknown-space
   * traversal. They are projected onto known, connected, traversable cells.
   *
   * Projection is bounded by the configured route deviation and planning
   * horizon, with candidates too close to the robot excluded so a failed
   * projection cannot collapse the plan to the start cell. If local projection
   * fails, the directed, forward-known-cell fallback remains available.
   * ------------------------------------------------------------
   */

  const double resolution = std::max(costmap_->getResolution(), 0.01);
  const unsigned int max_radius_cells =
    static_cast<unsigned int>(std::ceil(max_route_deviation_m_ / resolution));
  const unsigned int max_horizon_cells =
    static_cast<unsigned int>(std::ceil(route_lookahead_m / resolution));

  double projection_distance_weight = 4.0;
  node->get_parameter(
    name_ + ".target_projection_distance_weight", projection_distance_weight);
  if (!std::isfinite(projection_distance_weight) || projection_distance_weight < 0.0) {
    projection_distance_weight = 4.0;
  }
  // Do not let an old YAML value make target resolution hug OSM at the
  // expense of a lower-cost, safer part of the drivable road.
  projection_distance_weight = std::clamp(projection_distance_weight, 0.0, 8.0);

  const double desired_x = target_pose.position.x;
  const double desired_y = target_pose.position.y;

  unsigned int requested_mx = 0;
  unsigned int requested_my = 0;
  if (!costmap_->worldToMap(desired_x, desired_y, requested_mx, requested_my)) {
    RCLCPP_WARN(
      node->get_logger(),
      "VASCO v3: resolved rolling target is outside the global costmap; "
      "reporting planning failure");
    return plan;
  }

  const size_t requested_index =
    static_cast<size_t>(requested_my) * size_x + requested_mx;
  const bool target_is_true_goal =
    targeting_final_goal &&
    std::hypot(
      target_pose.position.x - goal.pose.position.x,
      target_pose.position.y - goal.pose.position.y) <= std::max(0.05, resolution);

  // Direction for fallback/projection follows the active OSM tangent (or the
  // rolling target's forward orientation), not an arbitrary nearest-cell
  // direction. For the actual final goal, use the robot-to-goal vector because
  // the requested goal orientation need not point along the approach path.
  double projection_dir_x = desired_x - start.pose.position.x;
  double projection_dir_y = desired_y - start.pose.position.y;
  if (!target_is_true_goal) {
    const auto & q = target_pose.orientation;
    const double yaw = std::atan2(
      2.0 * (q.w * q.z + q.x * q.y),
      1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    if (std::isfinite(yaw)) {
      projection_dir_x = std::cos(yaw);
      projection_dir_y = std::sin(yaw);
    }
  }
  const double projection_dir_norm = std::hypot(projection_dir_x, projection_dir_y);
  if (projection_dir_norm > 1e-6) {
    projection_dir_x /= projection_dir_norm;
    projection_dir_y /= projection_dir_norm;
  } else {
    projection_dir_x = 0.0;
    projection_dir_y = 0.0;
  }

  // Separate direction for the very short synthetic near-field bridge. The
  // robot pose orientation is the immediate physical heading; the OSM tangent
  // is only a longer-range directional guide.
  const auto & start_q = start.pose.orientation;
  const double start_yaw = std::atan2(
    2.0 * (start_q.w * start_q.z + start_q.x * start_q.y),
    1.0 - 2.0 * (start_q.y * start_q.y + start_q.z * start_q.z));
  const double gap_dir_x = std::cos(start_yaw);
  const double gap_dir_y = std::sin(start_yaw);

  // Bridge only the camera's short near-field blank strip, aligned with the
  // ROBOT'S CURRENT HEADING, not the OSM tangent. This limits how much a
  // displaced OSM line can steer through unobserved space near the robot.
  // Known obstacles (including lethal side walls) are never overwritten, and
  // unknown cells outside this bounded corridor stay unknown. This temporary
  // exception is applied only to planner_costmap, never to Nav2's live map.
  double gap_tolerance_m = 1.0;
  double gap_half_width_m = 0.75;
  node->get_parameter(name_ + ".start_unknown_gap_tolerance_m", gap_tolerance_m);
  node->get_parameter(name_ + ".start_unknown_gap_half_width_m", gap_half_width_m);
  if (!std::isfinite(gap_tolerance_m)) {
    gap_tolerance_m = 1.0;
  }
  if (!std::isfinite(gap_half_width_m)) {
    gap_half_width_m = 0.75;
  }
  gap_tolerance_m = std::clamp(gap_tolerance_m, 0.0, 3.0);
  gap_half_width_m = std::clamp(gap_half_width_m, 0.0, 2.0);

  size_t bridged_unknown_cells = 0;
  if (gap_tolerance_m > 0.0 && gap_half_width_m > 0.0)
  {
    const int extent_cells = static_cast<int>(std::ceil(
      std::hypot(gap_tolerance_m, gap_half_width_m) / resolution)) + 1;
    const int min_x = std::max(0, static_cast<int>(start_mx) - extent_cells);
    const int max_x = std::min(
      static_cast<int>(size_x) - 1, static_cast<int>(start_mx) + extent_cells);
    const int min_y = std::max(0, static_cast<int>(start_my) - extent_cells);
    const int max_y = std::min(
      static_cast<int>(size_y) - 1, static_cast<int>(start_my) + extent_cells);

    for (int my = min_y; my <= max_y; ++my) {
      for (int mx = min_x; mx <= max_x; ++mx) {
        double wx = 0.0;
        double wy = 0.0;
        costmap_->mapToWorld(
          static_cast<unsigned int>(mx), static_cast<unsigned int>(my), wx, wy);

        const double dx = wx - start.pose.position.x;
        const double dy = wy - start.pose.position.y;
        const double forward = dx * gap_dir_x + dy * gap_dir_y;
        const double lateral = std::abs(
          -dx * gap_dir_y + dy * gap_dir_x);

        if (forward < -0.5 * resolution || forward > gap_tolerance_m ||
          lateral > gap_half_width_m)
        {
          continue;
        }

        const size_t idx = static_cast<size_t>(my) * size_x +
          static_cast<size_t>(mx);
        if (planner_costmap[idx] == nav2_costmap_2d::NO_INFORMATION) {
          planner_costmap[idx] = nav2_costmap_2d::FREE_SPACE;
          ++bridged_unknown_cells;
        }
      }
    }
  }

  if (bridged_unknown_cells > 0) {
    RCLCPP_INFO_THROTTLE(
      node->get_logger(), *node->get_clock(), 2000,
      "VASCO v3: bridged %zu unknown cells within %.2f m forward / %.2f m half-width "
      "of the robot in the temporary planning map",
      bridged_unknown_cells, gap_tolerance_m, gap_half_width_m);
  }

  // IMPORTANT: compute connectivity AFTER applying the temporary gap bridge.
  // Previously this mask was computed before the bridge, so target selection
  // still saw the disconnected pre-bridge map and repeatedly reported only one
  // reachable cell even when the bridge had changed planner_costmap.
  size_t reachable_count = 0;
  // Build a connectivity mask after the tiny unknown-gap exception is applied.
  // A target may be geometrically close and known, yet lie behind a wall; the
  // mask prevents choosing a cell not connected to the robot's start.
  const std::vector<unsigned char> reachable_mask = computeReachableKnownMask(
    planner_costmap, size_x, size_y, start_mx, start_my,
    max_horizon_cells, reachable_count);

  RCLCPP_INFO_THROTTLE(
    node->get_logger(), *node->get_clock(), 2000,
    "VASCO v3: %zu known traversable cells connected within %.1f m after gap bridge",
    reachable_count, route_lookahead_m);

  // Read target occupancy AFTER the bridge too, so if the requested target cell
  // lies inside the bounded bridge corridor its temporary planner cost is used
  // consistently by target classification and connectivity checks.
  const unsigned char requested_target_cost = planner_costmap[requested_index];
  const bool target_is_unknown =
    requested_target_cost == nav2_costmap_2d::NO_INFORMATION;
  const bool target_is_known_bad = isKnownBad(requested_target_cost);

  // Hard safety rule: unknown cells are never traversable, except for the
  // explicitly bounded near-field gap already changed to FREE in this TEMPORARY
  // copy. The allow_unknown parameter cannot authorize travel through the rest
  // of the unknown map. Unknown OSM targets must be projected below.
  const bool planning_allow_unknown = false;
  if (allow_unknown_) {
    RCLCPP_WARN_THROTTLE(
      node->get_logger(), *node->get_clock(), 5000,
      "VASCO v3: allow_unknown=true was requested, but this planner enforces "
      "known-only paths to stay within the live drivable costmap");
  }
  if (target_is_unknown) {
    RCLCPP_DEBUG(
      node->get_logger(),
      "VASCO v3: target cell (%u,%u) is NO_INFORMATION; seeking a known, "
      "connected traversable target instead of planning through unknown",
      requested_mx, requested_my);
  }

  // Build a target-projection mask from known cells connected to the robot,
  // excluding cells so close to the robot that projecting to them would
  // produce an unusably short plan. The minimum scales with requested target
  // distance and is capped, so genuinely nearby goals remain valid.
  std::vector<unsigned char> projection_mask = reachable_mask;
  const double requested_distance = std::hypot(
    desired_x - start.pose.position.x,
    desired_y - start.pose.position.y);
  const double min_projection_distance_m =
    std::min(3.0, std::max(0.5, 0.4 * requested_distance));

  for (unsigned int my = 0; my < size_y; ++my) {
    for (unsigned int mx = 0; mx < size_x; ++mx) {
      const size_t idx = static_cast<size_t>(my) * size_x + mx;
      if (!projection_mask[idx]) {
        continue;
      }

      double wx = 0.0;
      double wy = 0.0;
      costmap_->mapToWorld(mx, my, wx, wy);
      const double dx_from_start = wx - start.pose.position.x;
      const double dy_from_start = wy - start.pose.position.y;
      const double distance_from_start = std::hypot(dx_from_start, dy_from_start);
      const double forward_progress =
        dx_from_start * projection_dir_x + dy_from_start * projection_dir_y;
      if (distance_from_start < min_projection_distance_m ||
        forward_progress < min_projection_distance_m)
      {
        projection_mask[idx] = 0;
      }
    }
  }

  // Project requested points, including UNKNOWN OSM targets, onto reachable,
  // known-traversable cells. Unknown is never itself a valid target.
  // A local lambda (an unnamed helper defined inside createPlan). It tries to
  // keep the requested cell if it is already acceptable; otherwise it searches
  // nearby for a cell that is known, traversable, connected to the start, and
  // still within the planning horizon. The returned mx/my are CELL indices.
  auto try_project = [&](
    double wx, double wy, bool only_if_needed,
    unsigned int & out_mx, unsigned int & out_my) -> bool
    {
      unsigned int mx = 0;
      unsigned int my = 0;
      if (!costmap_->worldToMap(wx, wy, mx, my)) {
        return false;
      }

      const size_t idx = static_cast<size_t>(my) * size_x + mx;
      if (only_if_needed && isKnownTraversable(planner_costmap[idx]) &&
        projection_mask[idx])
      {
        out_mx = mx;
        out_my = my;
        return true;
      }

      unsigned int rx = mx;
      unsigned int ry = my;
      if (!findBestKnownTraversableCell(
          planner_costmap, size_x, size_y, mx, my,
          max_radius_cells, resolution, rx, ry,
          start_mx, start_my, max_horizon_cells,
          projection_distance_weight, &projection_mask))
      {
        return false;
      }

      out_mx = rx;
      out_my = ry;
      return true;
    };

  unsigned int target_mx = requested_mx;
  unsigned int target_my = requested_my;
  bool target_backed_off = false;
  bool projected = false;

  const size_t requested_cell_index = requested_index;
  const bool requested_known_traversable = isKnownTraversable(requested_target_cost);
  const bool requested_cell_reachable = reachable_mask[requested_cell_index] != 0;

  if (requested_known_traversable && requested_cell_reachable) {
    // A target already on known connected drivable space is valid.
    target_mx = requested_mx;
    target_my = requested_my;
    projected = true;
  } else {
    // Includes UNKNOWN OSM targets: resolve them to the best known road cell
    // within the configured deviation/horizon, never by enabling unknown.
    projected = try_project(
      target_pose.position.x, target_pose.position.y,
      target_is_true_goal, target_mx, target_my);
  }

  // If the ideal target cannot be used, progressively try nearer target
  // points. This is a bounded recovery strategy, not permission to skip the
  // active OSM segment. The segment-based backoff remains on that same segment;
  // the ray/final-goal backoff remains on that same forward line.
  if (!projected) {
    constexpr double kBackoffStepM = 0.5;
    const double range_tol = std::max(0.05, resolution);

    if (!targeting_final_goal && !target_is_fallback_ray) {
      // Walk back along the active OSM segment toward matched progress.
      const SegmentGeometry & geom = segment_geometry_snapshot[active_segment_index];
      const double lower_s = std::isfinite(active_segment_progress_s) ?
        std::clamp(active_segment_progress_s, 0.0, geom.length) : 0.0;

      for (double s = active_target_s - kBackoffStepM; s >= lower_s - 1e-9;
        s -= kBackoffStepM)
      {
        double bx = 0.0;
        double by = 0.0;
        if (!pointAtArcLength(geom.points, geom.cumdist, std::max(s, lower_s), bx, by)) {
          continue;
        }
        if (std::hypot(bx - start.pose.position.x, by - start.pose.position.y) >
          route_lookahead_m + range_tol)
        {
          continue;
        }
        if (try_project(bx, by, false, target_mx, target_my)) {
          target_pose.position.x = bx;
          target_pose.position.y = by;
          active_target_s = std::max(s, lower_s);
          target_backed_off = true;
          projected = true;
          break;
        }
      }
    } else {
      // Walk back along the line toward the target (final goal or route
      // fallback ray), retaining the same forward-progress projection mask.
      const double sx = start.pose.position.x;
      const double sy = start.pose.position.y;
      const double ddx = target_pose.position.x - sx;
      const double ddy = target_pose.position.y - sy;
      const double dist = std::hypot(ddx, ddy);

      if (dist > 1e-6) {
        for (double d = dist - kBackoffStepM; d >= 0.0; d -= kBackoffStepM) {
          const double bx = sx + ddx / dist * d;
          const double by = sy + ddy / dist * d;
          if (try_project(bx, by, false, target_mx, target_my)) {
            target_pose.position.x = bx;
            target_pose.position.y = by;
            target_backed_off = true;
            projected = true;
            break;
          }
        }
      }
    }
  }

  if (!projected) {
    // Last resort, even when the requested target was UNKNOWN: select the
    // furthest reachable known cell in the required
    // direction. Prefer forward progress first; use target distance and live
    // cost only to break ties between nearly equal forward positions.
    const double sx_w = start.pose.position.x;
    const double sy_w = start.pose.position.y;
    const double ux = projection_dir_x;
    const double uy = projection_dir_y;

    const double min_forward_m = std::max(0.5, 5.0 * resolution);
    const int sxm = static_cast<int>(start_mx);
    const int sym = static_cast<int>(start_my);
    const int hc = static_cast<int>(max_horizon_cells);

    double best_forward = -std::numeric_limits<double>::max();
    double best_tie_score = std::numeric_limits<double>::max();
    bool found_frontier = false;

    for (int y = std::max(0, sym - hc);
      y <= std::min(static_cast<int>(size_y) - 1, sym + hc); ++y)
    {
      for (int x = std::max(0, sxm - hc);
        x <= std::min(static_cast<int>(size_x) - 1, sxm + hc); ++x)
      {
        const size_t idx = static_cast<size_t>(y) * size_x + x;
        if (!reachable_mask[idx]) {
          continue;
        }

        double wx = 0.0;
        double wy = 0.0;
        costmap_->mapToWorld(
          static_cast<unsigned int>(x), static_cast<unsigned int>(y), wx, wy);

        const double forward = (wx - sx_w) * ux + (wy - sy_w) * uy;
        if (forward < min_forward_m) {
          continue;
        }

        const double tie_score = static_cast<double>(planner_costmap[idx]) +
          projection_distance_weight * std::hypot(wx - desired_x, wy - desired_y);
        const double forward_tolerance = std::max(0.5 * resolution, 0.02);

        if (!found_frontier || forward > best_forward + forward_tolerance ||
          (std::abs(forward - best_forward) <= forward_tolerance &&
          tie_score < best_tie_score))
        {
          found_frontier = true;
          best_forward = forward;
          best_tie_score = tie_score;
          target_mx = static_cast<unsigned int>(x);
          target_my = static_cast<unsigned int>(y);
        }
      }
    }

    if (found_frontier) {
      projected = true;
      target_backed_off = true;
      RCLCPP_INFO_THROTTLE(
        node->get_logger(),
        *node->get_clock(),
        2000,
        "VASCO v3: target could not be projected locally; using a forward "
        "reachable known cell (%zu reachable cells within the horizon)",
        reachable_count);
    }
  }

  if (!projected) {
    RCLCPP_WARN(
      node->get_logger(),
      "VASCO v3: no suitable target is reachable ahead (target_unknown=%s, "
      "target_known_bad=%s; %zu known traversable cells connected within %.1f m)",
      target_is_unknown ? "true" : "false",
      target_is_known_bad ? "true" : "false",
      reachable_count,
      route_lookahead_m);
    return plan;
  }

  // Move the world-frame target onto the selected known traversable cell when
  // projection changes the requested cell. A requested UNKNOWN cell cannot be
  // kept as the final planning target.
  {
    unsigned int cur_mx = 0;
    unsigned int cur_my = 0;
    const bool in_map = costmap_->worldToMap(
      target_pose.position.x, target_pose.position.y, cur_mx, cur_my);

    if (!in_map || cur_mx != target_mx || cur_my != target_my) {
      const double old_x = target_pose.position.x;
      const double old_y = target_pose.position.y;
      costmap_->mapToWorld(
        target_mx, target_my,
        target_pose.position.x, target_pose.position.y);

      RCLCPP_DEBUG(
        node->get_logger(),
        "VASCO v3: target resolved to cell (%u,%u), moved %.2f m%s",
        target_mx, target_my,
        std::hypot(target_pose.position.x - old_x, target_pose.position.y - old_y),
        target_backed_off ? " (after backing off toward the robot)" : "");
    }
  }

  // Final safety bound against cell-centre rounding / diagonal offsets.
  {
    const double resolved_distance_from_start = std::hypot(
      target_pose.position.x - start.pose.position.x,
      target_pose.position.y - start.pose.position.y);

    if (resolved_distance_from_start > route_lookahead_m + resolution) {
      RCLCPP_WARN(
        node->get_logger(),
        "VASCO v3: resolved target is %.2f m from start, beyond the %.1f m "
        "horizon; reporting planning failure",
        resolved_distance_from_start,
        route_lookahead_m);
      return plan;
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
      std::min(
      segment_start_s_snapshot[active_segment_index] + active_geom.length,
      window_start_s + route_lookahead_m);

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
   * The "goal" handed to NavFn is always a rolling target: while an
   * ordered OSM segment is active it is the furthest usable point up to
   * route_lookahead_m ahead on that segment; once the route is consumed it
   * is a point up to the same horizon toward the final goal. The exact
   * final goal never needs to be inside the current rolling map. NavFn
   * searches over the live costmap plus the bounded near-field bridge and
   * weak OSM bias. Unknown traversal is disabled; targets are projected onto
   * known connected traversable cells. OSM supplies ordered-segment direction,
   * while the live costmap determines where the robot may drive.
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

  // Dijkstra-style propagation calculates NavFn's potential field over the
  // supplied temporary map. The `true` here requests the planner's internal
  // Dijkstra calculation mode; unknown-cell passage is separately disabled by
  // planning_allow_unknown above.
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
   * 13. Convert NavFn path into a smoother-safe nav_msgs/Path.
   *
   * ROOT CAUSE OF THE DUPLICATE POINTS: NavFn's path is in FLOAT cell
   * coordinates (steps of a fraction of a cell), but
   * Costmap2D::mapToWorld() takes unsigned ints, so passing floats
   * silently truncated every point to its cell. Consecutive sub-cell
   * steps therefore landed on the SAME cell centre => exact duplicate
   * poses and a staircase path. We now convert with the same
   * sub-cell formula Nav2's own NavfnPlanner uses.
   *
   * On top of that, the path is sanitised (minimum spacing, spike
   * removal, minimum point count) and exactly anchored on the real
   * start and the resolved target, without ever dropping the target.
   * Duplicate filtering never discards the route target, so continuous
   * replanning always reaches the end of the rolling window.
   * ------------------------------------------------------------
   */

  const double res_m = std::max(costmap_->getResolution(), 0.01);
  const double origin_x = costmap_->getOriginX();
  const double origin_y = costmap_->getOriginY();
  const double min_spacing_m = std::max(0.5 * res_m, 0.02);

  std::vector<Point2> raw_points;
  raw_points.reserve(static_cast<size_t>(actual_path_len) + 2);

  for (int i = 0; i < actual_path_len; ++i) {
    raw_points.emplace_back(
      origin_x + (static_cast<double>(path_x[i]) + 0.5) * res_m,
      origin_y + (static_cast<double>(path_y[i]) + 0.5) * res_m);
  }

  // Anchor the first point on the real robot start.
  raw_points.front() = Point2(start.pose.position.x, start.pose.position.y);

  // Anchor the last point on the resolved target: replace the final
  // NavFn point if it is in the target's neighbourhood, else append.
  const Point2 target_pt(target_pose.position.x, target_pose.position.y);
  if (raw_points.size() >= 2 && dist2d(raw_points.back(), target_pt) <= 2.0 * res_m) {
    raw_points.back() = target_pt;
  } else {
    raw_points.push_back(target_pt);
  }

  const std::vector<Point2> clean_points =
    sanitizePathPoints(raw_points, min_spacing_m);

  if (clean_points.empty()) {
    RCLCPP_WARN(
      node->get_logger(),
      "VASCO v3: NavFn path was empty after sanitising");
    return plan;
  }

  // Final hard safety check on the actual returned polyline, not just NavFn's
  // internal grid path. Sampling every half cell catches short segments that
  // might cut across unknown/lethal cells after path sanitisation. The only
  // unknown cells made traversable are those in the explicitly bounded,
  // temporary near-field bridge created above; the live costmap is unchanged.
  const double validation_step_m = std::max(0.01, 0.5 * res_m);
  double invalid_x = clean_points.front().first;
  double invalid_y = clean_points.front().second;
  unsigned char invalid_cost = nav2_costmap_2d::NO_INFORMATION;

  // These lambdas sample the actual world-space line segments between returned
  // poses. NavFn planned on cells and sanitization can move points slightly, so
  // checking only the path vertices would miss a short segment crossing a bad
  // cell. The planner rejects the whole path if any sampled point is outside
  // the map or is not known traversable in the temporary planning copy.
  auto pointIsTraversable = [&](const Point2 & p) -> bool {
      unsigned int mx = 0;
      unsigned int my = 0;
      if (!costmap_->worldToMap(p.first, p.second, mx, my)) {
        invalid_x = p.first;
        invalid_y = p.second;
        invalid_cost = nav2_costmap_2d::NO_INFORMATION;
        return false;
      }
      const size_t idx = static_cast<size_t>(my) * size_x + mx;
      invalid_x = p.first;
      invalid_y = p.second;
      invalid_cost = planner_costmap[idx];
      return isKnownTraversable(invalid_cost);
    };

  auto segmentIsTraversable = [&](const Point2 & a, const Point2 & b) -> bool {
      const double length = dist2d(a, b);
      const int steps = std::max(
        1, static_cast<int>(std::ceil(length / validation_step_m)));
      for (int k = 0; k <= steps; ++k) {
        const double t = static_cast<double>(k) / static_cast<double>(steps);
        const Point2 p(
          a.first + t * (b.first - a.first),
          a.second + t * (b.second - a.second));
        if (!pointIsTraversable(p)) {
          return false;
        }
      }
      return true;
    };

  bool path_is_safe = true;
  if (clean_points.size() == 1) {
    path_is_safe = pointIsTraversable(clean_points.front());
  } else {
    for (size_t i = 1; i < clean_points.size(); ++i) {
      if (!segmentIsTraversable(clean_points[i - 1], clean_points[i])) {
        path_is_safe = false;
        break;
      }
    }
  }

  if (!path_is_safe) {
    RCLCPP_WARN(
      node->get_logger(),
      "VASCO v3: rejecting path because the returned polyline crosses "
      "unknown/blocked costmap space near (%.2f, %.2f), sampled cost=%u",
      invalid_x, invalid_y, static_cast<unsigned int>(invalid_cost));
    return plan;
  }

  plan.poses.reserve(clean_points.size());

  double target_yaw = 0.0;
  {
    const auto & q = target_pose.orientation;
    target_yaw = std::atan2(
      2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    if (!std::isfinite(target_yaw)) {
      target_yaw = 0.0;
    }
  }

  for (size_t i = 0; i < clean_points.size(); ++i) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = plan.header;
    pose.pose.position.x = clean_points[i].first;
    pose.pose.position.y = clean_points[i].second;
    pose.pose.position.z = 0.0;

    double yaw = target_yaw;
    if (clean_points.size() >= 2) {
      const size_t a = (i + 1 < clean_points.size()) ? i : i - 1;
      yaw = std::atan2(
        clean_points[a + 1].second - clean_points[a].second,
        clean_points[a + 1].first - clean_points[a].first);
    }

    pose.pose.orientation.x = 0.0;
    pose.pose.orientation.y = 0.0;
    pose.pose.orientation.z = std::sin(yaw * 0.5);
    pose.pose.orientation.w = std::cos(yaw * 0.5);

    plan.poses.push_back(pose);
  }

  if (targeting_final_goal) {
    RCLCPP_INFO(
      node->get_logger(),
      "VASCO v3 generated NavFn path with %zu poses (rolling target toward "
      "final goal, route consumed, horizon=%.1f m)",
      plan.poses.size(),
      route_lookahead_m);
  } else {
    RCLCPP_INFO(
      node->get_logger(),
      "VASCO v3 generated NavFn path with %zu poses (rolling target on ordered "
      "OSM segment %zu/%zu: matched progress=%.1f m, target=%.1f m, "
      "horizon=%.1f m, segment length=%.1f m)",
      plan.poses.size(),
      active_segment_index + 1,
      num_segments_snapshot,
      active_segment_progress_s,
      active_target_s,
      route_lookahead_m,
      segment_geometry_snapshot[active_segment_index].length);
  }

  return plan;
}

}  // namespace vasco_v3_navfn

PLUGINLIB_EXPORT_CLASS(
  vasco_v3_navfn::VascoV3Navfn,
  nav2_core::GlobalPlanner)
