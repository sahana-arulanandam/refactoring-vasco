#include "vasco_v3_navfn/vasco_v3_navfn.hpp"

// Fixed VASCO v3 revision: endpoint-target semantics + safest live-costmap target resolution.

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <cstddef>
#include <cmath>
#include <limits>
#include <mutex>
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

// Immutable input captured briefly under the live Costmap2D mutex.
// Planning uses this geometry and these bytes together after the mutex is
// released, so a rolling-window origin update cannot reinterpret old cells.
struct CostmapSnapshot
{
  unsigned int size_x{0};
  unsigned int size_y{0};
  double resolution{0.0};
  double origin_x{0.0};
  double origin_y{0.0};
  std::vector<unsigned char> costs;

  bool valid() const
  {
    return size_x > 0 && size_y > 0 && std::isfinite(resolution) && resolution > 0.0 &&
           std::isfinite(origin_x) && std::isfinite(origin_y) &&
           costs.size() == static_cast<size_t>(size_x) * size_y;
  }

  bool worldToMap(
    double wx, double wy, unsigned int & mx, unsigned int & my) const
  {
    if (!valid() || !std::isfinite(wx) || !std::isfinite(wy) ||
      wx < origin_x || wy < origin_y)
    {
      return false;
    }

    const double cell_x = (wx - origin_x) / resolution;
    const double cell_y = (wy - origin_y) / resolution;
    if (cell_x < 0.0 || cell_y < 0.0 ||
      cell_x >= static_cast<double>(size_x) ||
      cell_y >= static_cast<double>(size_y))
    {
      return false;
    }

    mx = static_cast<unsigned int>(cell_x);
    my = static_cast<unsigned int>(cell_y);
    return mx < size_x && my < size_y;
  }

  void mapToWorld(unsigned int mx, unsigned int my, double & wx, double & wy) const
  {
    wx = origin_x + (static_cast<double>(mx) + 0.5) * resolution;
    wy = origin_y + (static_cast<double>(my) + 0.5) * resolution;
  }

  unsigned char getCost(unsigned int mx, unsigned int my) const
  {
    if (mx >= size_x || my >= size_y || costs.empty()) {
      return nav2_costmap_2d::NO_INFORMATION;
    }
    return costs[static_cast<size_t>(my) * size_x + mx];
  }
};

// Builds a target ON the active ordered OSM segment. Unlike the old
// robot-position + tangent ray, this preserves the segment's actual geometry
// through bends and turns. The point is later projected onto known,
// reachable costmap cells, so small OSM/camera offsets remain acceptable.
// During route recovery the requested point may be behind the robot (for
// example, after it has driven past a missed intersection); that is deliberate:
// NavFn must return to the active segment instead of continuing down the wrong
// branch.
bool findForwardSegmentRouteTarget(
  const SegmentGeometry & geom,
  double matched_s,
  double max_ahead_m,
  double robot_x,
  double robot_y,
  const CostmapSnapshot & costmap,
  double & out_target_s,
  double & out_x,
  double & out_y)
{
  if (!costmap.valid() || !geom.valid || geom.points.size() < 2 ||
    geom.cumdist.size() != geom.points.size() ||
    !std::isfinite(matched_s) || !std::isfinite(max_ahead_m) ||
    max_ahead_m <= 0.0 || !std::isfinite(robot_x) || !std::isfinite(robot_y))
  {
    return false;
  }

  const double lower_s = std::clamp(matched_s, 0.0, geom.length);
  const double desired_s = std::min(lower_s + max_ahead_m, geom.length);
  const double step_m = std::max(0.10, 0.5 * costmap.resolution);
  const double max_euclidean_range = max_ahead_m + costmap.resolution;

  // Prefer the furthest point in the active segment that is still inside the
  // current map and within the bounded planning/recovery horizon. Backing up
  // along this SAME segment is important near a missed turn or a partially
  // outside rolling-map window.
  for (double s = desired_s; s >= lower_s - 1e-9; s -= step_m) {
    const double candidate_s = std::max(lower_s, s);
    double x = 0.0;
    double y = 0.0;
    unsigned int mx = 0;
    unsigned int my = 0;
    if (!pointAtArcLength(geom.points, geom.cumdist, candidate_s, x, y) ||
      !costmap.worldToMap(x, y, mx, my))
    {
      continue;
    }

    if (std::hypot(x - robot_x, y - robot_y) > max_euclidean_range) {
      continue;
    }

    out_target_s = candidate_s;
    out_x = x;
    out_y = y;
    return true;
  }

  // Always test the exact current progress once; the decrementing loop may
  // step over it due to floating-point rounding.
  double x = 0.0;
  double y = 0.0;
  unsigned int mx = 0;
  unsigned int my = 0;
  if (pointAtArcLength(geom.points, geom.cumdist, lower_s, x, y) &&
    costmap.worldToMap(x, y, mx, my) &&
    std::hypot(x - robot_x, y - robot_y) <= max_euclidean_range)
  {
    out_target_s = lower_s;
    out_x = x;
    out_y = y;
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
  const CostmapSnapshot & costmap,
  geometry_msgs::msg::Pose & out_pose)
{
  if (!costmap.valid() || !std::isfinite(max_ahead_m) || max_ahead_m <= 0.0) {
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
    return costmap.worldToMap(out_pose.position.x, out_pose.position.y, mx, my);
  }

  const double target_distance = std::min(max_ahead_m, distance);
  const double ux = dx / distance;
  const double uy = dy / distance;

  const double resolution = std::max(costmap.resolution, 0.01);
  const double step_m = std::max(0.02, 0.5 * resolution);
  const double range_tol = std::max(0.05, resolution);

  for (double d = target_distance; d >= -1e-9; d -= step_m) {
    const double sample_d = std::max(0.0, d);
    const double x = sx + ux * sample_d;
    const double y = sy + uy * sample_d;

    unsigned int mx = 0;
    unsigned int my = 0;
    if (!costmap.worldToMap(x, y, mx, my)) {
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

// A road-boundary cost at or above kNonTraversableCost is a hard traversal
// limit for this planner. The current configured threshold is 90.
// NO_INFORMATION remains distinct and is handled by the known-only policy.
constexpr unsigned char kNonTraversableCost = 90;

// Target semantics are deliberately safety-first:
//
//   1. NO_INFORMATION means "unobserved", so it is not a valid driving target.
//      An unobserved requested target must be projected onto a known cell that
//      is traversable and connected to the robot (after the bounded start-gap
//      bridge, if that exception applies).
//
//   2. A known cost >= kNonTraversableCost is not traversable.
//      Relocation candidates must be confirmed known traversable cells.
//
// This lets a distant OSM target guide direction without authorizing travel
// through terrain that the live costmap has not established as traversable.
inline bool isKnownTraversable(unsigned char cost)
{
  return cost != nav2_costmap_2d::NO_INFORMATION &&
    cost < kNonTraversableCost;
}

inline bool isKnownBad(unsigned char cost)
{
  return cost != nav2_costmap_2d::NO_INFORMATION &&
    cost >= kNonTraversableCost;
}

// A paired cross-section is accepted only when a hard boundary is observed on
// BOTH sides of the local road direction. A single observed boundary is not
// enough to define a road centre and therefore must not create a long-range
// lateral attraction/repulsion field.
struct BoundaryPairObservation
{
  double s{0.0};
  double base_x{0.0};
  double base_y{0.0};
  double normal_x{0.0};
  double normal_y{0.0};
  double lateral_offset_m{0.0};
  double width_m{0.0};
  bool frame_valid{false};
  bool valid{false};
};

struct MedialCenterlineSample
{
  double s{0.0};
  double x{0.0};
  double y{0.0};
  double width_m{0.0};
};

// Search from a reference point along one side of its local normal and return
// the first known hard boundary cell. Unknown cells are not boundary evidence.
bool findBoundaryOnNormal(
  const CostmapSnapshot & snapshot,
  double base_x,
  double base_y,
  double normal_x,
  double normal_y,
  double side_sign,
  double max_search_m,
  double & out_distance_m,
  unsigned int & out_mx,
  unsigned int & out_my)
{
  if (!snapshot.valid()) {
    return false;
  }

  const double step = std::max(0.5 * snapshot.resolution, 0.025);
  const double first_sample = 0.5 * snapshot.resolution;
  unsigned int previous_mx = std::numeric_limits<unsigned int>::max();
  unsigned int previous_my = std::numeric_limits<unsigned int>::max();

  for (double distance = first_sample;
    distance <= max_search_m + 1e-9; distance += step)
  {
    const double wx = base_x + side_sign * normal_x * distance;
    const double wy = base_y + side_sign * normal_y * distance;
    unsigned int mx = 0;
    unsigned int my = 0;
    if (!snapshot.worldToMap(wx, wy, mx, my)) {
      continue;
    }
    if (mx == previous_mx && my == previous_my) {
      continue;
    }
    previous_mx = mx;
    previous_my = my;

    if (!isKnownBad(snapshot.getCost(mx, my))) {
      continue;
    }

    double boundary_x = 0.0;
    double boundary_y = 0.0;
    snapshot.mapToWorld(mx, my, boundary_x, boundary_y);
    const double signed_projection = side_sign * (
      (boundary_x - base_x) * normal_x +
      (boundary_y - base_y) * normal_y);
    if (signed_projection <= 0.0) {
      continue;
    }

    out_distance_m = signed_projection;
    out_mx = mx;
    out_my = my;
    return true;
  }

  return false;
}

// Build a medial centreline from paired road-boundary observations along the
// active directed segment. The OSM geometry supplies only stationing and local
// direction. The centre position itself comes from the midpoint of the two
// costmap-observed boundaries, never from the OSM lateral coordinate.
//
// A pair must have plausible width and a known-traversable midpoint. The
// lateral offset and width are averaged over a short longitudinal window, and
// at least three paired observations are required. Short gaps are therefore
// bridged smoothly; a long stretch with only one visible boundary produces no
// centreline preference at all. The original graded costmap values remain in
// force there, so the planner still avoids the observed edge without chasing it
// across the entire road.
std::vector<MedialCenterlineSample> buildPairedBoundaryCenterline(
  const SegmentGeometry & reference,
  double start_s,
  double end_s,
  const CostmapSnapshot & snapshot,
  double max_side_search_m,
  double max_center_offset_m,
  double min_road_width_m,
  double max_road_width_m,
  size_t & out_paired_sections)
{
  out_paired_sections = 0;
  std::vector<MedialCenterlineSample> centerline;

  if (!snapshot.valid() || !reference.valid || reference.points.size() < 2 ||
    reference.cumdist.size() != reference.points.size())
  {
    return centerline;
  }

  const double s0 = std::clamp(start_s, 0.0, reference.length);
  const double s1 = std::clamp(end_s, s0, reference.length);
  if (s1 - s0 < 0.5) {
    return centerline;
  }

  const double sample_step = std::clamp(
    std::max(0.25, 4.0 * snapshot.resolution), 0.25, 0.50);
  const size_t intervals = std::max<size_t>(
    2, static_cast<size_t>(std::ceil((s1 - s0) / sample_step)));
  std::vector<BoundaryPairObservation> observations;
  observations.reserve(intervals + 1);

  for (size_t i = 0; i <= intervals; ++i) {
    BoundaryPairObservation observation;
    observation.s = s0 + (s1 - s0) *
      static_cast<double>(i) / static_cast<double>(intervals);

    double yaw = 0.0;
    if (!pointAtArcLength(
        reference.points, reference.cumdist, observation.s,
        observation.base_x, observation.base_y) ||
      !tangentYawAtArcLength(
        reference.points, reference.cumdist, observation.s, 0.5, yaw))
    {
      observations.push_back(observation);
      continue;
    }

    observation.normal_x = -std::sin(yaw);
    observation.normal_y = std::cos(yaw);
    observation.frame_valid = true;

    double left_distance = 0.0;
    double right_distance = 0.0;
    unsigned int left_mx = 0;
    unsigned int left_my = 0;
    unsigned int right_mx = 0;
    unsigned int right_my = 0;

    const bool have_left = findBoundaryOnNormal(
      snapshot, observation.base_x, observation.base_y,
      observation.normal_x, observation.normal_y, 1.0,
      max_side_search_m, left_distance, left_mx, left_my);
    const bool have_right = findBoundaryOnNormal(
      snapshot, observation.base_x, observation.base_y,
      observation.normal_x, observation.normal_y, -1.0,
      max_side_search_m, right_distance, right_mx, right_my);

    if (!have_left || !have_right ||
      (left_mx == right_mx && left_my == right_my))
    {
      observations.push_back(observation);
      continue;
    }

    const double width = left_distance + right_distance;
    const double lateral_offset = 0.5 * (left_distance - right_distance);
    if (!std::isfinite(width) || width < min_road_width_m ||
      width > max_road_width_m ||
      std::abs(lateral_offset) > max_center_offset_m)
    {
      observations.push_back(observation);
      continue;
    }

    const double center_x = observation.base_x +
      lateral_offset * observation.normal_x;
    const double center_y = observation.base_y +
      lateral_offset * observation.normal_y;
    unsigned int center_mx = 0;
    unsigned int center_my = 0;
    if (!snapshot.worldToMap(center_x, center_y, center_mx, center_my) ||
      !isKnownTraversable(snapshot.getCost(center_mx, center_my)))
    {
      observations.push_back(observation);
      continue;
    }

    observation.lateral_offset_m = lateral_offset;
    observation.width_m = width;
    observation.valid = true;
    ++out_paired_sections;
    observations.push_back(observation);
  }

  // Smooth the measured lateral offset and width along the route station.
  // Requiring multiple paired sections prevents a single obstacle cell or
  // transient boundary detection from moving the preferred centreline.
  constexpr double kSmoothingHalfWindowM = 0.75;
  constexpr size_t kMinimumPairSupport = 3;
  centerline.reserve(observations.size());

  for (size_t i = 0; i < observations.size(); ++i) {
    const auto & current = observations[i];
    if (!current.frame_valid) {
      continue;
    }
    double offset_sum = 0.0;
    double width_sum = 0.0;
    size_t support = 0;

    for (size_t j = 0; j < observations.size(); ++j) {
      const auto & candidate = observations[j];
      if (!candidate.valid ||
        std::abs(candidate.s - current.s) > kSmoothingHalfWindowM)
      {
        continue;
      }
      offset_sum += candidate.lateral_offset_m;
      width_sum += candidate.width_m;
      ++support;
    }

    if (support < kMinimumPairSupport) {
      continue;
    }

    const double smoothed_offset = offset_sum / static_cast<double>(support);
    const double smoothed_width = width_sum / static_cast<double>(support);
    MedialCenterlineSample sample;
    sample.s = current.s;
    sample.x = current.base_x + smoothed_offset * current.normal_x;
    sample.y = current.base_y + smoothed_offset * current.normal_y;
    sample.width_m = smoothed_width;
    centerline.push_back(sample);
  }

  return centerline;
}

// Apply a soft quadratic penalty for lateral distance from the paired-boundary
// centreline. The penalty is only applied where a reliable two-sided centreline
// exists. In one-sided or partially observed areas, the original graded road
// costs and lethal boundary threshold remain the only boundary guidance.
size_t applyPairedCenterlinePenalty(
  const std::vector<MedialCenterlineSample> & centerline,
  const CostmapSnapshot & snapshot,
  std::vector<unsigned char> & planner_costmap,
  const std::vector<unsigned char> & exempt_mask,
  double weight,
  double max_penalty)
{
  if (centerline.size() < 2 || !snapshot.valid() ||
    planner_costmap.size() != snapshot.costs.size() ||
    exempt_mask.size() != planner_costmap.size() ||
    weight <= 0.0 || max_penalty <= 0.0)
  {
    return 0;
  }

  const size_t cell_count = planner_costmap.size();
  const float infinity = std::numeric_limits<float>::infinity();
  std::vector<float> penalty_field(cell_count, infinity);
  const double padding_m = std::max(0.35, snapshot.resolution);
  constexpr double kMaxCenterlineGapM = 1.0;

  for (size_t i = 1; i < centerline.size(); ++i) {
    const auto & a = centerline[i - 1];
    const auto & b = centerline[i];
    if (b.s - a.s > kMaxCenterlineGapM) {
      continue;
    }

    const double vx = b.x - a.x;
    const double vy = b.y - a.y;
    const double length_sq = vx * vx + vy * vy;
    if (length_sq < 1e-8) {
      continue;
    }

    const double max_half_width = 0.5 * std::max(a.width_m, b.width_m);
    const double pad = max_half_width + padding_m;
    const double min_wx = std::min(a.x, b.x) - pad;
    const double max_wx = std::max(a.x, b.x) + pad;
    const double min_wy = std::min(a.y, b.y) - pad;
    const double max_wy = std::max(a.y, b.y) + pad;

    const int min_x = std::max(0, static_cast<int>(std::floor(
      (min_wx - snapshot.origin_x) / snapshot.resolution)));
    const int max_x = std::min(static_cast<int>(snapshot.size_x) - 1,
      static_cast<int>(std::floor(
        (max_wx - snapshot.origin_x) / snapshot.resolution)));
    const int min_y = std::max(0, static_cast<int>(std::floor(
      (min_wy - snapshot.origin_y) / snapshot.resolution)));
    const int max_y = std::min(static_cast<int>(snapshot.size_y) - 1,
      static_cast<int>(std::floor(
        (max_wy - snapshot.origin_y) / snapshot.resolution)));

    if (min_x > max_x || min_y > max_y) {
      continue;
    }

    for (int y = min_y; y <= max_y; ++y) {
      for (int x = min_x; x <= max_x; ++x) {
        const size_t index = static_cast<size_t>(y) * snapshot.size_x +
          static_cast<size_t>(x);
        if (exempt_mask[index] || !isKnownTraversable(planner_costmap[index])) {
          continue;
        }

        double wx = 0.0;
        double wy = 0.0;
        snapshot.mapToWorld(
          static_cast<unsigned int>(x), static_cast<unsigned int>(y), wx, wy);
        const double t = std::clamp(
          ((wx - a.x) * vx + (wy - a.y) * vy) / length_sq, 0.0, 1.0);
        const double qx = a.x + t * vx;
        const double qy = a.y + t * vy;
        const double lateral_distance = std::hypot(wx - qx, wy - qy);
        const double local_half_width = 0.5 * (
          a.width_m + t * (b.width_m - a.width_m));

        if (lateral_distance > local_half_width + padding_m) {
          continue;
        }

        // Cost grows smoothly with squared distance from the medial line.
        // The nearest centreline segment wins where neighbouring segments
        // overlap, so costs never accumulate at bends or sample joins.
        const double penalty = std::min(
          max_penalty, weight * lateral_distance * lateral_distance);
        penalty_field[index] = std::min(
          penalty_field[index], static_cast<float>(penalty));
      }
    }
  }

  size_t penalized_cells = 0;
  for (size_t i = 0; i < cell_count; ++i) {
    if (!std::isfinite(penalty_field[i]) || exempt_mask[i] ||
      !isKnownTraversable(planner_costmap[i]))
    {
      continue;
    }

    const int updated_cost = static_cast<int>(planner_costmap[i]) +
      static_cast<int>(std::lround(penalty_field[i]));
    const unsigned char bounded_cost = static_cast<unsigned char>(std::min(
      static_cast<int>(kNonTraversableCost) - 1, updated_cost));
    if (bounded_cost != planner_costmap[i]) {
      planner_costmap[i] = bounded_cost;
      ++penalized_cells;
    }
  }

  return penalized_cells;
}

// Adds a symmetric clearance preference away from ALL known hard-cost cells
// (camera road boundaries and LiDAR obstacle cores). A two-pass 8-neighbour
// chamfer distance transform is linear in the costmap size. Because distance
// is measured from every hard boundary/obstacle seed, both sides of a road
// contribute equally: the middle of a bounded corridor generally has the
// greatest clearance, rather than a one-sided normal search pulling the path
// toward one particular edge.
size_t applyBoundaryClearancePenalty(
  const CostmapSnapshot & snapshot,
  std::vector<unsigned char> & planner_costmap,
  const std::vector<unsigned char> & exempt_mask,
  double weight,
  double decay_m,
  double max_penalty)
{
  if (!snapshot.valid() || planner_costmap.size() != snapshot.costs.size() ||
    exempt_mask.size() != planner_costmap.size() ||
    !std::isfinite(weight) || weight <= 0.0 ||
    !std::isfinite(decay_m) || decay_m <= 0.0 ||
    !std::isfinite(max_penalty) || max_penalty <= 0.0)
  {
    return 0;
  }

  const unsigned int size_x = snapshot.size_x;
  const unsigned int size_y = snapshot.size_y;
  const size_t cell_count = snapshot.costs.size();
  const float infinity = std::numeric_limits<float>::max() / 4.0F;
  const float axial = static_cast<float>(snapshot.resolution);
  const float diagonal = static_cast<float>(snapshot.resolution * std::sqrt(2.0));
  std::vector<float> distance(cell_count, infinity);
  size_t seed_count = 0;

  for (size_t i = 0; i < cell_count; ++i) {
    const unsigned char source = snapshot.costs[i];
    if (source != nav2_costmap_2d::NO_INFORMATION &&
      source >= kNonTraversableCost)
    {
      distance[i] = 0.0F;
      ++seed_count;
    }
  }

  if (seed_count == 0) {
    return 0;
  }

  // Forward pass: left, up, and the two upper diagonals.
  for (unsigned int y = 0; y < size_y; ++y) {
    for (unsigned int x = 0; x < size_x; ++x) {
      const size_t idx = static_cast<size_t>(y) * size_x + x;
      float best = distance[idx];
      if (x > 0) {
        best = std::min(best, distance[idx - 1] + axial);
      }
      if (y > 0) {
        best = std::min(best, distance[idx - size_x] + axial);
        if (x > 0) {
          best = std::min(best, distance[idx - size_x - 1] + diagonal);
        }
        if (x + 1 < size_x) {
          best = std::min(best, distance[idx - size_x + 1] + diagonal);
        }
      }
      distance[idx] = best;
    }
  }

  // Backward pass: right, down, and the two lower diagonals.
  for (int y = static_cast<int>(size_y) - 1; y >= 0; --y) {
    for (int x = static_cast<int>(size_x) - 1; x >= 0; --x) {
      const size_t idx = static_cast<size_t>(y) * size_x + static_cast<size_t>(x);
      float best = distance[idx];
      if (x + 1 < static_cast<int>(size_x)) {
        best = std::min(best, distance[idx + 1] + axial);
      }
      if (y + 1 < static_cast<int>(size_y)) {
        best = std::min(best, distance[idx + size_x] + axial);
        if (x > 0) {
          best = std::min(best, distance[idx + size_x - 1] + diagonal);
        }
        if (x + 1 < static_cast<int>(size_x)) {
          best = std::min(best, distance[idx + size_x + 1] + diagonal);
        }
      }
      distance[idx] = best;
    }
  }

  size_t penalized_cells = 0;
  for (size_t i = 0; i < cell_count; ++i) {
    if (exempt_mask[i] || !isKnownTraversable(planner_costmap[i]) ||
      !std::isfinite(distance[i]) || distance[i] >= infinity * 0.5F)
    {
      continue;
    }

    // Exponential decay gives a smooth preference that is strongest beside a
    // hard edge/obstacle and fades with distance. It never changes a cell into
    // a lethal cell; the existing >=90 hard threshold remains authoritative.
    const double clearance_m = static_cast<double>(distance[i]);
    const double penalty = std::min(
      max_penalty, weight * std::exp(-clearance_m / decay_m));
    const int updated = static_cast<int>(planner_costmap[i]) +
      static_cast<int>(std::lround(penalty));
    const unsigned char bounded = static_cast<unsigned char>(std::min(
      static_cast<int>(kNonTraversableCost) - 1, updated));
    if (bounded != planner_costmap[i]) {
      planner_costmap[i] = bounded;
      ++penalized_cells;
    }
  }

  return penalized_cells;
}

// Flood-fills (4-connected, matching NavFn's propagation) outward from the
// robot start over KNOWN traversable cells only, bounded to `max_radius_cells`.
// The result excludes unknown and known cells at or above the hard threshold.
// Any target must come from this set, which is what makes
// "never plan through places with no costmap" a hard guarantee rather than
// a hope.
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

std::vector<Point2> sanitizePathPoints(
  const std::vector<Point2> & raw,
  double min_spacing,
  std::vector<Point2> * after_spacing = nullptr,
  std::vector<Point2> * after_cusp_removal = nullptr)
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
    if (after_spacing != nullptr) {
      *after_spacing = pts;
    }
    if (after_cusp_removal != nullptr) {
      *after_cusp_removal = pts;
    }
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

  // Diagnostic snapshot: after minimum-spacing filtering, before cusp removal.
  if (after_spacing != nullptr) {
    *after_spacing = out;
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

  // Diagnostic snapshot: after cusp removal, before any short-path resampling.
  if (after_cusp_removal != nullptr) {
    *after_cusp_removal = out;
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

  // Prefer the middle ONLY when both road boundaries are visible and can
  // be paired consistently along the active directed segment. This is a
  // quadratic lateral-deviation penalty in cost units per square metre.
  boundary_centerline_weight_ = node->declare_parameter<double>(
    name_ + ".boundary_centerline_weight", 12.0);
  boundary_centerline_max_penalty_ = node->declare_parameter<double>(
    name_ + ".boundary_centerline_max_penalty", 32.0);

  if (!std::isfinite(boundary_centerline_weight_)) {
    boundary_centerline_weight_ = 12.0;
  }
  boundary_centerline_weight_ =
    std::clamp(boundary_centerline_weight_, 0.0, 40.0);
  if (!std::isfinite(boundary_centerline_max_penalty_)) {
    boundary_centerline_max_penalty_ = 32.0;
  }
  boundary_centerline_max_penalty_ =
    std::clamp(boundary_centerline_max_penalty_, 0.0, 45.0);

  // Symmetric clearance preference from hard camera boundaries and LiDAR
  // obstacle cores. Existing graded costmap inflation remains in the map;
  // this adds a smooth secondary cost for cells too close to those hard seeds.
  boundary_clearance_weight_ = node->declare_parameter<double>(
    name_ + ".boundary_clearance_weight", 32.0);
  boundary_clearance_decay_m_ = node->declare_parameter<double>(
    name_ + ".boundary_clearance_decay_m", 0.80);
  boundary_clearance_max_penalty_ = node->declare_parameter<double>(
    name_ + ".boundary_clearance_max_penalty", 38.0);

  if (!std::isfinite(boundary_clearance_weight_)) {
    boundary_clearance_weight_ = 32.0;
  }
  boundary_clearance_weight_ = std::clamp(boundary_clearance_weight_, 0.0, 50.0);
  if (!std::isfinite(boundary_clearance_decay_m_)) {
    boundary_clearance_decay_m_ = 0.80;
  }
  boundary_clearance_decay_m_ = std::clamp(boundary_clearance_decay_m_, 0.15, 3.0);
  if (!std::isfinite(boundary_clearance_max_penalty_)) {
    boundary_clearance_max_penalty_ = 38.0;
  }
  boundary_clearance_max_penalty_ =
    std::clamp(boundary_clearance_max_penalty_, 0.0, 50.0);

  route_endpoint_capture_radius_m_ = node->declare_parameter<double>(
    name_ + ".route_endpoint_capture_radius_m", 1.25);
  if (!std::isfinite(route_endpoint_capture_radius_m_)) {
    route_endpoint_capture_radius_m_ = 1.25;
  }
  route_endpoint_capture_radius_m_ =
    std::clamp(route_endpoint_capture_radius_m_, 0.25, 3.0);

  route_recovery_horizon_m_ = node->declare_parameter<double>(
    name_ + ".route_recovery_horizon_m", 12.0);
  if (!std::isfinite(route_recovery_horizon_m_)) {
    route_recovery_horizon_m_ = 12.0;
  }
  route_recovery_horizon_m_ =
    std::clamp(route_recovery_horizon_m_, 8.0, 20.0);
  const double legacy_target_search = node->declare_parameter<double>(
    name_ + ".boundary_target_search_radius_m", 0.0);
  const double legacy_target_shift = node->declare_parameter<double>(
    name_ + ".boundary_target_max_longitudinal_shift_m", 0.0);
  if (legacy_target_search > 0.0 || legacy_target_shift > 0.0) {
    RCLCPP_WARN(
      node->get_logger(),
      "VASCO v3: legacy boundary target-recentering parameters are ignored; "
      "the rolling target is no longer moved for clearance");
  }

  // Allow the planner to bridge a short, forward-facing unobserved strip
  // immediately in front of the robot. This models the camera's near-field
  // blind gap without treating all unknown space as free. Only NO_INFORMATION
  // cells in a bounded route-aligned corridor are changed in the temporary
  // planning copy; the live costmap is never modified.
  node->declare_parameter<double>(
    name_ + ".start_unknown_gap_tolerance_m",
    1.2);
  node->declare_parameter<double>(
    name_ + ".start_unknown_gap_half_width_m",
    0.75);

  // Heading error (deg) beyond which VASCO emits a short straight path in the
  // target direction so the controller rotates in place instead of arcing.
  node->declare_parameter<double>(
    name_ + ".rotate_in_place_angle_deg", 90.0);
  // Length (m) of that straight path.
  node->declare_parameter<double>(
    name_ + ".rotate_in_place_corridor_m", 2.0);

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

  RCLCPP_INFO(
    node->get_logger(),
    "VASCO v3 paired-boundary centre preference: weight=%.2f cost/m^2 "
    "max_penalty=%.1f (target recentering disabled)",
    boundary_centerline_weight_, boundary_centerline_max_penalty_);

  RCLCPP_INFO(
    node->get_logger(),
    "VASCO v3 route recovery: lateral capture=%.2f m, endpoint capture=%.2f m, "
    "recovery horizon=%.1f m; symmetric boundary clearance weight=%.1f, "
    "decay=%.2f m, max_penalty=%.1f",
    matched_pose_tolerance_m_, route_endpoint_capture_radius_m_,
    route_recovery_horizon_m_, boundary_clearance_weight_,
    boundary_clearance_decay_m_, boundary_clearance_max_penalty_);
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
  route_recovery_active_ = false;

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

  if (!proj.valid) {
    // The matched pose could not be projected onto the active segment.
    // Hold progress and request recovery toward the active route segment;
    // never reset it or skip an ordered segment.
    route_recovery_active_ = true;
    return false;
  }

  // Route progress is only trusted while the matched pose remains inside the
  // active segment's capture corridor. Without this gate, a robot pushed onto
  // a parallel/wrong branch can be projected onto the clamped segment endpoint
  // and falsely consume the turn it has not actually reached.
  if (proj.lateral_distance > matched_pose_tolerance_m_) {
    route_recovery_active_ = true;
    if (auto node = node_.lock()) {
      RCLCPP_WARN_THROTTLE(
        node->get_logger(), *node->get_clock(), 2000,
        "VASCO route recovery: matched pose is %.2f m from active segment %zu/%zu "
        "(capture limit %.2f m); holding ordered progress",
        proj.lateral_distance, current_segment_index_ + 1,
        num_route_segments_, matched_pose_tolerance_m_);
    }
    return false;
  }

  // Forward-only progress: a projection landing behind previously
  // confirmed progress can never pull it back.
  current_segment_progress_s_ = std::max(current_segment_progress_s_, proj.s);
  current_segment_search_index_ =
    std::max(current_segment_search_index_, proj.segment_index);

  have_progress_ = true;

  const double endpoint_distance = std::hypot(
    px - active.points.back().first,
    py - active.points.back().second);
  const bool segment_progress_reached_end =
    current_segment_progress_s_ >= (active.length - matched_pose_tolerance_m_);
  const bool endpoint_captured =
    endpoint_distance <= route_endpoint_capture_radius_m_;
  const bool segment_complete = segment_progress_reached_end && endpoint_captured;

  // A pose that has reached the end station but is not physically near the
  // endpoint is a missed-turn/rejoin case. Keep the incoming segment active;
  // createPlan() will aim back at its actual geometry instead of advancing.
  route_recovery_active_ = segment_progress_reached_end && !endpoint_captured;

  if (route_recovery_active_) {
    if (auto node = node_.lock()) {
      RCLCPP_WARN_THROTTLE(
        node->get_logger(), *node->get_clock(), 2000,
        "VASCO route recovery: active segment %zu/%zu is at its end station, "
        "but endpoint distance is %.2f m (capture radius %.2f m); retaining "
        "the segment and routing back to its endpoint",
        current_segment_index_ + 1, num_route_segments_, endpoint_distance,
        route_endpoint_capture_radius_m_);
    }
  }

  if (segment_complete) {
    // Advance AT MOST ONE ordered segment per call -- never a
    // multi-segment jump in a single planning cycle.
    current_segment_index_ += 1;
    current_segment_progress_s_ = 0.0;
    current_segment_search_index_ = 0;
    route_recovery_active_ = false;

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

nav_msgs::msg::Path VascoV3Navfn::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  nav_msgs::msg::Path plan;

  static std::atomic<std::uint64_t> diagnostic_plan_sequence{0};
  const std::uint64_t diagnostic_plan_id =
    diagnostic_plan_sequence.fetch_add(1, std::memory_order_relaxed) + 1;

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
  double configured_recovery_horizon_m = route_recovery_horizon_m_;
  node->get_parameter(
    name_ + ".route_recovery_horizon_m", configured_recovery_horizon_m);
  if (!std::isfinite(configured_recovery_horizon_m)) {
    configured_recovery_horizon_m = 12.0;
  }
  configured_recovery_horizon_m = std::clamp(
    configured_recovery_horizon_m,
    route_lookahead_m,
    std::max(20.0, route_lookahead_m));

  /*
   * ------------------------------------------------------------
   * 1. Take one internally consistent costmap snapshot.
   *
   * Hold the live costmap mutex only while copying its metadata and bytes.
   * The live rolling costmap remains free to update during the subsequent
   * planning work. All world/map conversions below use this snapshot.
   * ------------------------------------------------------------
   */

  CostmapSnapshot costmap_snapshot;
  {
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> costmap_lock(
      *(costmap_->getMutex()));

    costmap_snapshot.size_x = costmap_->getSizeInCellsX();
    costmap_snapshot.size_y = costmap_->getSizeInCellsY();
    costmap_snapshot.resolution = costmap_->getResolution();
    costmap_snapshot.origin_x = costmap_->getOriginX();
    costmap_snapshot.origin_y = costmap_->getOriginY();

    const size_t cell_count =
      static_cast<size_t>(costmap_snapshot.size_x) * costmap_snapshot.size_y;
    const unsigned char * live_cells = costmap_->getCharMap();
    if (live_cells != nullptr && cell_count > 0) {
      costmap_snapshot.costs.assign(live_cells, live_cells + cell_count);
    }
  }

  if (!costmap_snapshot.valid()) {
    RCLCPP_WARN(
      node->get_logger(),
      "VASCO v3: could not take a valid costmap snapshot");
    return plan;
  }

  const unsigned int size_x = costmap_snapshot.size_x;
  const unsigned int size_y = costmap_snapshot.size_y;
  const double diagnostic_copy_origin_x = costmap_snapshot.origin_x;
  const double diagnostic_copy_origin_y = costmap_snapshot.origin_y;
  const double diagnostic_copy_resolution = costmap_snapshot.resolution;

  unsigned int start_mx = 0;
  unsigned int start_my = 0;
  if (!costmap_snapshot.worldToMap(
      start.pose.position.x,
      start.pose.position.y,
      start_mx,
      start_my))
  {
    RCLCPP_WARN(
      node->get_logger(),
      "VASCO v3: start position is outside the captured global costmap snapshot");
    return plan;
  }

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

  const std::vector<unsigned char> & source_costmap_snapshot = costmap_snapshot.costs;
  std::vector<unsigned char> planner_costmap = source_costmap_snapshot;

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
  bool route_recovery_active_snapshot = false;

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
      route_recovery_active_snapshot = route_recovery_active_;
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

  // A missed turn/off-route pose gets a longer, but still bounded, horizon so
  // NavFn can target the active OSM segment even when its endpoint is now
  // behind the robot. Normal route tracking retains the configured lookahead.
  const double planning_horizon_m = route_recovery_active_snapshot ?
    std::max(route_lookahead_m, configured_recovery_horizon_m) : route_lookahead_m;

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

  // Arc-length of the temporary active-segment target. Kept for diagnostics.
  double active_target_s = 0.0;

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

    // Use an actual point on the active segment geometry. It is subsequently
    // projected onto known, connected road cells, allowing small OSM/camera
    // offsets without discarding the shape of the route at an intersection.
    // During recovery this point may be behind the robot; that is intentional
    // so NavFn returns to the required turn instead of continuing straight.
    if (!findForwardSegmentRouteTarget(
        target_geom,
        matched_s,
        planning_horizon_m,
        start.pose.position.x,
        start.pose.position.y,
        costmap_snapshot,
        active_target_s,
        target_x,
        target_y))
    {
      RCLCPP_WARN(
        node->get_logger(),
        "VASCO v3: could not build a route-geometry target along active "
        "segment %zu/%zu (remaining length %.2f m); reporting planning failure",
        active_segment_index + 1,
        num_segments_snapshot,
        target_geom.length - matched_s);
      return plan;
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
    if (!findRollingGoalTarget(start, goal, route_lookahead_m, costmap_snapshot, target_pose)) {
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
   * 7. Resolve the rolling target against the per-call costmap snapshot.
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

  const double resolution = std::max(costmap_snapshot.resolution, 0.01);
  const unsigned int max_radius_cells =
    static_cast<unsigned int>(std::ceil(max_route_deviation_m_ / resolution));
  const unsigned int max_horizon_cells =
    static_cast<unsigned int>(std::ceil(planning_horizon_m / resolution));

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
  if (!costmap_snapshot.worldToMap(desired_x, desired_y, requested_mx, requested_my)) {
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

  // Treat the first 1.2 m directly in front of the robot as FREE in the
  // TEMPORARY planner map, regardless of live cost: unknown, inflation,
  // high/low cost, and lethal obstacle cells are all overwritten here.
  // The corridor follows the robot's current heading and retains the existing
  // 0.75 m half-width. Nav2's live costmap is never modified.
  constexpr double gap_tolerance_m = 1.2;
  double gap_half_width_m = 0.75;
  node->get_parameter(name_ + ".start_unknown_gap_half_width_m", gap_half_width_m);
  if (!std::isfinite(gap_half_width_m)) {
    gap_half_width_m = 0.75;
  }
  gap_half_width_m = std::clamp(gap_half_width_m, 0.0, 2.0);

  // Cells deliberately opened by the existing near-field / turn-in-place
  // exceptions are exempt from the paired-centreline preference. Their current
  // semantics remain exactly as before.
  std::vector<unsigned char> centerline_exempt_mask(planner_costmap.size(), 0);
  centerline_exempt_mask[start_index] = 1;

  size_t forced_free_cells = 0;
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
        costmap_snapshot.mapToWorld(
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
        centerline_exempt_mask[idx] = 1;
        if (planner_costmap[idx] != nav2_costmap_2d::FREE_SPACE) {
          planner_costmap[idx] = nav2_costmap_2d::FREE_SPACE;
          ++forced_free_cells;
        }
      }
    }
  }

  if (forced_free_cells > 0) {
    RCLCPP_INFO_THROTTLE(
      node->get_logger(), *node->get_clock(), 2000,
      "VASCO v3: forced %zu cells FREE within %.2f m forward / %.2f m half-width "
      "of the robot in the temporary planning map",
      forced_free_cells, gap_tolerance_m, gap_half_width_m);
  }

  // ------------------------------------------------------------
  // Turn-in-place mode. If the target lies well behind (or far to the
  // side of) the robot's heading, the cells in that direction are usually
  // unobserved (forward-facing camera), so known-only planning could only
  // produce a wide forward arc. Rotating in place needs no new terrain, so
  // mark ONLY the NO_INFORMATION cells in a short corridor toward the
  // target as FREE in the TEMPORARY map. Known lethal/inscribed cells there
  // are left untouched.
  // ------------------------------------------------------------
  constexpr double kPi = 3.14159265358979323846;

  double rotate_angle_deg = 90.0;
  node->get_parameter(name_ + ".rotate_in_place_angle_deg", rotate_angle_deg);
  if (!std::isfinite(rotate_angle_deg)) {
    rotate_angle_deg = 90.0;
  }
  rotate_angle_deg = std::clamp(rotate_angle_deg, 30.0, 175.0);

  double rotate_corridor_m = 2.0;
  node->get_parameter(name_ + ".rotate_in_place_corridor_m", rotate_corridor_m);
  if (!std::isfinite(rotate_corridor_m)) {
    rotate_corridor_m = 2.0;
  }
  rotate_corridor_m = std::clamp(rotate_corridor_m, 0.8, 4.0);

  const double turn_half_width_m = std::max(gap_half_width_m, 0.5);

  double turn_dir_x = desired_x - start.pose.position.x;
  double turn_dir_y = desired_y - start.pose.position.y;
  double turn_dir_norm = std::hypot(turn_dir_x, turn_dir_y);
  if (turn_dir_norm < 0.5) {
    turn_dir_x = projection_dir_x;
    turn_dir_y = projection_dir_y;
    turn_dir_norm = std::hypot(turn_dir_x, turn_dir_y);
  }

  bool turn_in_place = false;
  if (turn_dir_norm > 1e-6) {
    turn_dir_x /= turn_dir_norm;
    turn_dir_y /= turn_dir_norm;
    const double cos_err = std::clamp(
      turn_dir_x * gap_dir_x + turn_dir_y * gap_dir_y, -1.0, 1.0);
    turn_in_place = std::acos(cos_err) > rotate_angle_deg * kPi / 180.0;
  }

  if (turn_in_place) {
    const int extent_cells = static_cast<int>(std::ceil(
      std::hypot(rotate_corridor_m, turn_half_width_m) / resolution)) + 1;
    const int tmin_x = std::max(0, static_cast<int>(start_mx) - extent_cells);
    const int tmax_x = std::min(
      static_cast<int>(size_x) - 1, static_cast<int>(start_mx) + extent_cells);
    const int tmin_y = std::max(0, static_cast<int>(start_my) - extent_cells);
    const int tmax_y = std::min(
      static_cast<int>(size_y) - 1, static_cast<int>(start_my) + extent_cells);

    size_t turn_free_cells = 0;
    for (int my = tmin_y; my <= tmax_y; ++my) {
      for (int mx = tmin_x; mx <= tmax_x; ++mx) {
        double wx = 0.0;
        double wy = 0.0;
        costmap_snapshot.mapToWorld(
          static_cast<unsigned int>(mx), static_cast<unsigned int>(my), wx, wy);

        const double dx = wx - start.pose.position.x;
        const double dy = wy - start.pose.position.y;
        const double forward = dx * turn_dir_x + dy * turn_dir_y;
        const double lateral = std::abs(-dx * turn_dir_y + dy * turn_dir_x);

        if (forward < -0.5 * resolution || forward > rotate_corridor_m ||
          lateral > turn_half_width_m)
        {
          continue;
        }

        const size_t idx = static_cast<size_t>(my) * size_x +
          static_cast<size_t>(mx);
        if (planner_costmap[idx] == nav2_costmap_2d::NO_INFORMATION) {
          planner_costmap[idx] = nav2_costmap_2d::FREE_SPACE;
          centerline_exempt_mask[idx] = 1;
          ++turn_free_cells;
        }
      }
    }

    RCLCPP_INFO_THROTTLE(
      node->get_logger(), *node->get_clock(), 2000,
      "VASCO v3: target is >%.0f deg off the robot heading; turn-in-place "
      "mode (%zu unobserved cells assumed free in a %.1f m corridor toward "
      "the target)",
      rotate_angle_deg, turn_free_cells, rotate_corridor_m);
  }

  // Enforce the road-boundary traversal threshold in the TEMPORARY planner map.
  // This happens AFTER the intentional near-field and turn-in-place overrides,
  // so their existing behaviour is preserved. NavFn's native lethal threshold
  // is higher than kNonTraversableCost; without this conversion it would
  // still route through expensive boundary cells. Keep NO_INFORMATION unchanged.
  size_t blocked_high_cost_cells = 0;
  for (auto & cell_cost : planner_costmap) {
    if (cell_cost != nav2_costmap_2d::NO_INFORMATION &&
      cell_cost >= kNonTraversableCost)
    {
      cell_cost = nav2_costmap_2d::LETHAL_OBSTACLE;
      ++blocked_high_cost_cells;
    }
  }

  RCLCPP_INFO_THROTTLE(
    node->get_logger(), *node->get_clock(), 5000,
    "VASCO v3: treated %zu known costmap cells with cost >= %u as lethal",
    blocked_high_cost_cells, static_cast<unsigned int>(kNonTraversableCost));

  // Restore symmetric clearance preference BEFORE reachability and target
  // projection are computed. This lets both NavFn and target-cell selection
  // prefer the interior of the drivable corridor and maintain clearance from
  // camera boundaries and LiDAR obstacle cores. All additions stay below the
  // existing hard traversal threshold; live costmap bytes remain untouched.
  const size_t clearance_penalized_cells = applyBoundaryClearancePenalty(
    costmap_snapshot,
    planner_costmap,
    centerline_exempt_mask,
    boundary_clearance_weight_,
    boundary_clearance_decay_m_,
    boundary_clearance_max_penalty_);

  RCLCPP_INFO_THROTTLE(
    node->get_logger(), *node->get_clock(), 3000,
    "VASCO v3 symmetric boundary clearance: penalized %zu traversable cells "
    "(weight=%.1f, decay=%.2f m, max=%.1f)",
    clearance_penalized_cells,
    boundary_clearance_weight_, boundary_clearance_decay_m_,
    boundary_clearance_max_penalty_);

  // IMPORTANT: compute connectivity AFTER applying the temporary gap bridge
  // and the configured hard-block threshold.
  // Previously this mask was computed before the bridge, so target selection
  // still saw the disconnected pre-bridge map and repeatedly reported only one
  // reachable cell even when the bridge had changed planner_costmap.
  size_t reachable_count = 0;
  const std::vector<unsigned char> reachable_mask = computeReachableKnownMask(
    planner_costmap, size_x, size_y, start_mx, start_my,
    max_horizon_cells, reachable_count);

  RCLCPP_INFO_THROTTLE(
    node->get_logger(), *node->get_clock(), 2000,
    "VASCO v3: %zu known traversable cells connected within %.1f m after gap bridge",
    reachable_count, planning_horizon_m);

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
      costmap_snapshot.mapToWorld(mx, my, wx, wy);
      const double dx_from_start = wx - start.pose.position.x;
      const double dy_from_start = wy - start.pose.position.y;
      const double distance_from_start = std::hypot(dx_from_start, dy_from_start);
      // Distance from the robot is a safety/utility filter, but OSM's
      // tangent is NOT a hard half-plane constraint. A real road may turn
      // laterally away from an offset OSM segment while remaining connected
      // and traversable. Keep those cells eligible for target projection.
      if (distance_from_start < min_projection_distance_m) {
        projection_mask[idx] = 0;
      }
    }
  }

  // Project requested points, including UNKNOWN OSM targets, onto reachable,
  // known-traversable cells. Unknown is never itself a valid target.
  auto try_project = [&](
    double wx, double wy, bool only_if_needed,
    unsigned int & out_mx, unsigned int & out_my) -> bool
    {
      unsigned int mx = 0;
      unsigned int my = 0;
      if (!costmap_snapshot.worldToMap(wx, wy, mx, my)) {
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

  if (turn_in_place) {
    // Pick the far end of the straight corridor toward the target, so the
    // path points the way the robot needs to face.
    const double min_turn_progress_m = std::max(0.5, 5.0 * resolution);
    const int extent_cells = static_cast<int>(std::ceil(
      std::hypot(rotate_corridor_m, turn_half_width_m) / resolution)) + 1;

    double best_turn_score = -std::numeric_limits<double>::max();
    bool found_turn_target = false;

    for (int y = std::max(0, static_cast<int>(start_my) - extent_cells);
      y <= std::min(static_cast<int>(size_y) - 1,
        static_cast<int>(start_my) + extent_cells); ++y)
    {
      for (int x = std::max(0, static_cast<int>(start_mx) - extent_cells);
        x <= std::min(static_cast<int>(size_x) - 1,
          static_cast<int>(start_mx) + extent_cells); ++x)
      {
        const size_t idx = static_cast<size_t>(y) * size_x + x;
        if (!reachable_mask[idx]) {
          continue;
        }

        double wx = 0.0;
        double wy = 0.0;
        costmap_snapshot.mapToWorld(
          static_cast<unsigned int>(x), static_cast<unsigned int>(y), wx, wy);

        const double dx = wx - start.pose.position.x;
        const double dy = wy - start.pose.position.y;
        const double forward = dx * turn_dir_x + dy * turn_dir_y;
        const double lateral = std::abs(-dx * turn_dir_y + dy * turn_dir_x);

        if (forward < min_turn_progress_m ||
          forward > rotate_corridor_m + resolution ||
          lateral > turn_half_width_m + resolution)
        {
          continue;
        }

        const double score = forward - lateral;
        if (!found_turn_target || score > best_turn_score) {
          found_turn_target = true;
          best_turn_score = score;
          target_mx = static_cast<unsigned int>(x);
          target_my = static_cast<unsigned int>(y);
        }
      }
    }

    if (found_turn_target) {
      projected = true;
      target_backed_off = true;

      const double turn_yaw = std::atan2(turn_dir_y, turn_dir_x);
      target_pose.orientation.x = 0.0;
      target_pose.orientation.y = 0.0;
      target_pose.orientation.z = std::sin(turn_yaw * 0.5);
      target_pose.orientation.w = std::cos(turn_yaw * 0.5);
    }
  }

  if (projected) {
    // Already resolved by the turn-in-place selection above.
  } else if (requested_known_traversable && requested_cell_reachable) {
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

  if (!projected) {
    constexpr double kBackoffStepM = 0.5;
    const double range_tol = std::max(0.05, resolution);

    if (!targeting_final_goal) {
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
          planning_horizon_m + range_tol)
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
      // Walk back along the line toward the final rolling goal, retaining the
      // same reachable known-cell projection mask.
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

  if (!projected && targeting_final_goal) {
    // A broad frontier fallback remains available only after the ordered OSM
    // route has been consumed. While an OSM segment is active, choosing an
    // arbitrary forward reachable cell can silently select the straight road
    // at a junction and abandon the required turn. In route mode we instead
    // fail this planning cycle and retry the same active segment target.
    const double sx_w = start.pose.position.x;
    const double sy_w = start.pose.position.y;
    const double ux = projection_dir_x;
    const double uy = projection_dir_y;

    const int sxm = static_cast<int>(start_mx);
    const int sym = static_cast<int>(start_my);
    const int hc = static_cast<int>(max_horizon_cells);

    double best_frontier_score = -std::numeric_limits<double>::max();
    bool found_frontier = false;

    // Avoid handing Nav2 a tiny fallback path when a useful, farther
    // reachable target exists. Search in descending minimum-progress bands:
    // prefer >=1.5 m of progress, then relax to >=1.0 m and finally >=0.5 m
    // only when the current connected known space cannot support the longer
    // target. This keeps the fallback adaptive near narrow/partially observed
    // areas without allowing a nearby cell to win merely because it is close.
    const double min_progress_bands[] = {
      std::max(1.5, 10.0 * resolution),
      std::max(1.0, 5.0 * resolution),
      std::max(0.5, 5.0 * resolution)};

    for (const double min_forward_m : min_progress_bands) {
      best_frontier_score = -std::numeric_limits<double>::max();
      found_frontier = false;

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
          costmap_snapshot.mapToWorld(
            static_cast<unsigned int>(x), static_cast<unsigned int>(y), wx, wy);

          const double dx = wx - sx_w;
          const double dy = wy - sy_w;
          const double distance_from_start = std::hypot(dx, dy);
          if (distance_from_start < min_forward_m) {
            continue;
          }

          const double forward = dx * ux + dy * uy;
          const double lateral = std::abs(-dx * uy + dy * ux);
          const double target_distance = std::hypot(wx - desired_x, wy - desired_y);
          const double live_cost = static_cast<double>(planner_costmap[idx]);
          // Forward progress helps preserve route order, but a connected road
          // turn is allowed to win if it is closer to the requested route target.
          const double frontier_score =
            forward - 0.35 * lateral - 0.25 * target_distance - 0.01 * live_cost;

          if (!found_frontier || frontier_score > best_frontier_score) {
            found_frontier = true;
            best_frontier_score = frontier_score;
            target_mx = static_cast<unsigned int>(x);
            target_my = static_cast<unsigned int>(y);
          }
        }
      }

      if (found_frontier) {
        break;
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

  if (!projected && !targeting_final_goal) {
    RCLCPP_WARN_THROTTLE(
      node->get_logger(), *node->get_clock(), 1000,
      "VASCO route recovery: no connected, known target could be resolved "
      "on active OSM segment %zu/%zu within %.1f m; holding segment and "
      "refusing an off-route forward frontier",
      active_segment_index + 1, num_segments_snapshot, planning_horizon_m);
    return plan;
  }

  if (!projected) {
    RCLCPP_WARN(
      node->get_logger(),
      "VASCO v3: no suitable final-goal target is reachable ahead "
      "(target_unknown=%s, target_known_bad=%s; %zu known traversable cells "
      "connected within %.1f m)",
      target_is_unknown ? "true" : "false",
      target_is_known_bad ? "true" : "false",
      reachable_count,
      planning_horizon_m);
    return plan;
  }

  // Move the world-frame target onto the selected known traversable cell when
  // projection changes the requested cell. A requested UNKNOWN cell cannot be
  // kept as the final planning target.
  {
    unsigned int cur_mx = 0;
    unsigned int cur_my = 0;
    const bool in_map = costmap_snapshot.worldToMap(
      target_pose.position.x, target_pose.position.y, cur_mx, cur_my);

    if (!in_map || cur_mx != target_mx || cur_my != target_my) {
      const double old_x = target_pose.position.x;
      const double old_y = target_pose.position.y;
      costmap_snapshot.mapToWorld(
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

    if (resolved_distance_from_start > planning_horizon_m + resolution) {
      RCLCPP_WARN(
        node->get_logger(),
        "VASCO v3: resolved target is %.2f m from start, beyond the %.1f m "
        "horizon; reporting planning failure",
        resolved_distance_from_start,
        planning_horizon_m);
      return plan;
    }
  }

  // Paired medial-centre preference supplies an additional route-aligned
  // centre bias only when both sides can be matched consistently. This avoids
  // inventing a centreline from a single visible edge.
  // ------------------------------------------------------------
  size_t paired_boundary_sections = 0;
  std::vector<MedialCenterlineSample> medial_centerline;
  if (!turn_in_place && use_route_progression &&
    active_segment_index < num_segments_snapshot)
  {
    const SegmentGeometry & active_geometry =
      segment_geometry_snapshot[active_segment_index];
    const double centerline_start_s = std::max(
      0.0, active_segment_progress_s - 0.5);
    const double centerline_end_s = std::min(
      active_geometry.length,
      active_segment_progress_s + planning_horizon_m + 0.75);
    const double configured_pair_search_m =
      std::isfinite(max_route_deviation_m_) ? max_route_deviation_m_ + 4.0 : 10.0;
    const double max_side_search_m = std::clamp(
      configured_pair_search_m, 3.0, 12.0);
    const double max_center_offset_m = std::clamp(
      std::isfinite(max_route_deviation_m_) ? max_route_deviation_m_ + 0.5 : 6.5,
      1.0, 8.0);

    medial_centerline = buildPairedBoundaryCenterline(
      active_geometry,
      centerline_start_s,
      centerline_end_s,
      costmap_snapshot,
      max_side_search_m,
      max_center_offset_m,
      1.2,   // reject implausibly narrow boundary pairs
      12.0,  // reject implausibly wide pairs / adjacent-road matches
      paired_boundary_sections);
  }

  const size_t centerline_penalized_cells = applyPairedCenterlinePenalty(
    medial_centerline,
    costmap_snapshot,
    planner_costmap,
    centerline_exempt_mask,
    boundary_centerline_weight_,
    boundary_centerline_max_penalty_);

  RCLCPP_INFO_THROTTLE(
    node->get_logger(), *node->get_clock(), 3000,
    "VASCO v3 paired-boundary centreline: %zu paired cross-sections, "
    "%zu smoothed samples, penalized %zu traversable cells "
    "(weight=%.2f cost/m^2, max=%.1f)",
    paired_boundary_sections, medial_centerline.size(),
    centerline_penalized_cells,
    boundary_centerline_weight_, boundary_centerline_max_penalty_);

  // OSM spatial cost bias intentionally removed. The live costmap is the
  // sole authority for traversability and path costs. OSM contributes only
  // the active segment's directed tangent and along-segment progress used
  // to place the local rolling target from the robot's actual pose.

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
   * searches over the per-call costmap snapshot plus the bounded near-field
   * bridge. Unknown traversal is disabled; targets are projected onto known,
   * connected traversable cells. OSM supplies ordered-segment direction,
   * while the captured costmap snapshot determines where the robot may drive.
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

  const double res_m = std::max(costmap_snapshot.resolution, 0.01);
  const double origin_x = costmap_snapshot.origin_x;
  const double origin_y = costmap_snapshot.origin_y;
  const double min_spacing_m = std::max(0.5 * res_m, 0.02);

  std::vector<Point2> navfn_points;
  navfn_points.reserve(static_cast<size_t>(actual_path_len));

  for (int i = 0; i < actual_path_len; ++i) {
    navfn_points.emplace_back(
      origin_x + (static_cast<double>(path_x[i]) + 0.5) * res_m,
      origin_y + (static_cast<double>(path_y[i]) + 0.5) * res_m);
  }

  // Keep a separate copy of the points exactly as converted from NavFn.
  // This allows diagnostics to distinguish NavFn output from VASCO's
  // endpoint adjustments and path sanitisation.
  std::vector<Point2> raw_points = navfn_points;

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

  std::vector<Point2> points_after_spacing;
  std::vector<Point2> points_after_cusp_removal;
  const std::vector<Point2> clean_points = sanitizePathPoints(
    raw_points, min_spacing_m,
    &points_after_spacing, &points_after_cusp_removal);

  if (clean_points.empty()) {
    RCLCPP_WARN(
      node->get_logger(),
      "VASCO v3: NavFn path was empty after sanitising (diag plan=%llu, "
      "NavFn points=%zu, endpoint-adjusted points=%zu)",
      static_cast<unsigned long long>(diagnostic_plan_id),
      navfn_points.size(), raw_points.size());
    return plan;
  }

  // Final hard safety check on the actual returned polyline. Diagnostic
  // stage checks below run only after a rejection, so successful planning
  // retains almost all of its previous validation cost.
  const double validation_step_m = std::max(0.01, 0.5 * res_m);

  enum class ValidationFailure { NONE, OUTSIDE_MAP, UNKNOWN_CELL, BLOCKED_CELL };
  struct ValidationResult
  {
    bool safe{true};
    ValidationFailure failure{ValidationFailure::NONE};
    Point2 point{0.0, 0.0};
    Point2 segment_start{0.0, 0.0};
    Point2 segment_end{0.0, 0.0};
    size_t segment_index{0};
    int sample_index{0};
    int sample_count{0};
    double sample_t{0.0};
    double segment_length{0.0};
    int map_x{-1};
    int map_y{-1};
    unsigned char planner_cost{nav2_costmap_2d::NO_INFORMATION};
    unsigned char source_cost{nav2_costmap_2d::NO_INFORMATION};
    unsigned char snapshot_cost_at_check{nav2_costmap_2d::NO_INFORMATION};
  };

  auto validatePolyline = [&](const std::vector<Point2> & points) -> ValidationResult {
      ValidationResult result;
      auto check_sample = [&](const Point2 & p,
          const Point2 & a, const Point2 & b,
          size_t segment_index, int sample_index, int sample_count,
          double sample_t, double segment_length) -> bool
        {
          unsigned int mx = 0;
          unsigned int my = 0;
          result.point = p;
          result.segment_start = a;
          result.segment_end = b;
          result.segment_index = segment_index;
          result.sample_index = sample_index;
          result.sample_count = sample_count;
          result.sample_t = sample_t;
          result.segment_length = segment_length;

          if (!costmap_snapshot.worldToMap(p.first, p.second, mx, my)) {
            result.safe = false;
            result.failure = ValidationFailure::OUTSIDE_MAP;
            result.map_x = -1;
            result.map_y = -1;
            return false;
          }

          result.map_x = static_cast<int>(mx);
          result.map_y = static_cast<int>(my);
          const size_t idx = static_cast<size_t>(my) * size_x + mx;
          result.planner_cost = planner_costmap[idx];
          result.source_cost = source_costmap_snapshot[idx];
          result.snapshot_cost_at_check = costmap_snapshot.getCost(mx, my);

          if (result.planner_cost == nav2_costmap_2d::NO_INFORMATION) {
            result.safe = false;
            result.failure = ValidationFailure::UNKNOWN_CELL;
            return false;
          }
          if (!isKnownTraversable(result.planner_cost)) {
            result.safe = false;
            result.failure = ValidationFailure::BLOCKED_CELL;
            return false;
          }
          return true;
        };

      if (points.empty()) {
        result.safe = false;
        result.failure = ValidationFailure::OUTSIDE_MAP;
        return result;
      }

      if (points.size() == 1) {
        check_sample(points.front(), points.front(), points.front(),
          0, 0, 0, 0.0, 0.0);
        return result;
      }

      for (size_t i = 1; i < points.size(); ++i) {
        const Point2 & a = points[i - 1];
        const Point2 & b = points[i];
        const double length = dist2d(a, b);
        const int steps = std::max(
          1, static_cast<int>(std::ceil(length / validation_step_m)));
        for (int k = 0; k <= steps; ++k) {
          const double t = static_cast<double>(k) / static_cast<double>(steps);
          const Point2 p(
            a.first + t * (b.first - a.first),
            a.second + t * (b.second - a.second));
          if (!check_sample(p, a, b, i - 1, k, steps, t, length)) {
            return result;
          }
        }
      }
      return result;
    };

  auto failureName = [](ValidationFailure failure) -> const char * {
      switch (failure) {
        case ValidationFailure::OUTSIDE_MAP: return "OUTSIDE_MAP";
        case ValidationFailure::UNKNOWN_CELL: return "UNKNOWN_CELL";
        case ValidationFailure::BLOCKED_CELL: return "BLOCKED_CELL";
        default: return "NONE";
      }
    };

  const ValidationResult final_validation = validatePolyline(clean_points);
  if (!final_validation.safe) {
    // These additional checks are diagnostic only. The returned path remains
    // rejected exactly as before; the checks identify the first stage at which
    // the invalid segment appears.
    const ValidationResult navfn_validation = validatePolyline(navfn_points);
    const ValidationResult endpoint_validation = validatePolyline(raw_points);
    const ValidationResult spacing_validation = validatePolyline(points_after_spacing);
    const ValidationResult cusp_validation = validatePolyline(points_after_cusp_removal);

    auto log_stage = [&](const char * stage, const ValidationResult & check,
        size_t point_count) {
        RCLCPP_INFO(
          node->get_logger(),
          "VASCO_DIAG plan=%llu stage=%s result=%s reason=%s points=%zu",
          static_cast<unsigned long long>(diagnostic_plan_id), stage,
          check.safe ? "PASS" : "FAIL", failureName(check.failure), point_count);
      };

    log_stage("NAVFN_RAW", navfn_validation, navfn_points.size());
    log_stage("ENDPOINT_ADJUSTED", endpoint_validation, raw_points.size());
    log_stage("AFTER_MIN_SPACING", spacing_validation, points_after_spacing.size());
    log_stage("AFTER_CUSP_REMOVAL", cusp_validation, points_after_cusp_removal.size());
    log_stage("FINAL_SANITIZED", final_validation, clean_points.size());

    const double validation_origin_x = costmap_snapshot.origin_x;
    const double validation_origin_y = costmap_snapshot.origin_y;
    const double validation_resolution = costmap_snapshot.resolution;

    const char * first_bad_stage = "FINAL_SANITIZED";
    const ValidationResult * first_bad_validation = &final_validation;
    if (!navfn_validation.safe) {
      first_bad_stage = "NAVFN_RAW";
      first_bad_validation = &navfn_validation;
    } else if (!endpoint_validation.safe) {
      first_bad_stage = "ENDPOINT_ADJUSTED";
      first_bad_validation = &endpoint_validation;
    } else if (!spacing_validation.safe) {
      first_bad_stage = "AFTER_MIN_SPACING";
      first_bad_validation = &spacing_validation;
    } else if (!cusp_validation.safe) {
      first_bad_stage = "AFTER_CUSP_REMOVAL";
      first_bad_validation = &cusp_validation;
    }

    RCLCPP_ERROR(
      node->get_logger(),
      "VASCO_DIAG plan=%llu REJECT first_bad_stage=%s reason=%s "
      "sample=(%.3f,%.3f) cell=(%d,%d) segment=%zu t=%.4f "
      "segment_length=%.3f segment=(%.3f,%.3f)->(%.3f,%.3f) "
      "planner_cost=%u source_snapshot_cost=%u snapshot_cost_at_check=%u "
      "final_sample=(%.3f,%.3f) final_reason=%s final_cell=(%d,%d) "
      "start=(%.3f,%.3f) requested_goal=(%.3f,%.3f) resolved_target=(%.3f,%.3f) "
      "navfn_points=%zu endpoint_points=%zu spacing_points=%zu cusp_points=%zu final_points=%zu "
      "start_cell=(%u,%u) target_cell=(%u,%u) "
      "map_size=%ux%u snapshot_origin=(%.3f,%.3f) path_origin=(%.3f,%.3f) "
      "validation_origin=(%.3f,%.3f) "
      "snapshot_resolution=%.4f path_resolution=%.4f validation_resolution=%.4f "
      "validation_step=%.4f threshold=%u",
      static_cast<unsigned long long>(diagnostic_plan_id), first_bad_stage,
      failureName(first_bad_validation->failure),
      first_bad_validation->point.first, first_bad_validation->point.second,
      first_bad_validation->map_x, first_bad_validation->map_y,
      first_bad_validation->segment_index, first_bad_validation->sample_t,
      first_bad_validation->segment_length,
      first_bad_validation->segment_start.first, first_bad_validation->segment_start.second,
      first_bad_validation->segment_end.first, first_bad_validation->segment_end.second,
      static_cast<unsigned int>(first_bad_validation->planner_cost),
      static_cast<unsigned int>(first_bad_validation->source_cost),
      static_cast<unsigned int>(first_bad_validation->snapshot_cost_at_check),
      final_validation.point.first, final_validation.point.second,
      failureName(final_validation.failure),
      final_validation.map_x, final_validation.map_y,
      start.pose.position.x, start.pose.position.y,
      goal.pose.position.x, goal.pose.position.y,
      target_pose.position.x, target_pose.position.y,
      navfn_points.size(), raw_points.size(), points_after_spacing.size(),
      points_after_cusp_removal.size(), clean_points.size(),
      start_mx, start_my, target_mx, target_my,
      size_x, size_y,
      diagnostic_copy_origin_x, diagnostic_copy_origin_y,
      origin_x, origin_y,
      validation_origin_x, validation_origin_y,
      diagnostic_copy_resolution, res_m, validation_resolution,
      validation_step_m, static_cast<unsigned int>(kNonTraversableCost));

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
      "final goal, route consumed, horizon=%.1f m, diag_plan=%llu, "
      "start=(%.2f,%.2f), goal=(%.2f,%.2f))",
      plan.poses.size(),
      route_lookahead_m,
      static_cast<unsigned long long>(diagnostic_plan_id),
      start.pose.position.x, start.pose.position.y,
      goal.pose.position.x, goal.pose.position.y);
  } else {
    RCLCPP_INFO(
      node->get_logger(),
      "VASCO v3 generated NavFn path with %zu poses (rolling target on ordered "
      "OSM segment %zu/%zu: matched progress=%.1f m, target=%.1f m, "
      "horizon=%.1f m, recovery=%s, segment length=%.1f m, diag_plan=%llu, "
      "start=(%.2f,%.2f), goal=(%.2f,%.2f))",
      plan.poses.size(),
      active_segment_index + 1,
      num_segments_snapshot,
      active_segment_progress_s,
      active_target_s,
      planning_horizon_m,
      route_recovery_active_snapshot ? "active" : "inactive",
      segment_geometry_snapshot[active_segment_index].length,
      static_cast<unsigned long long>(diagnostic_plan_id),
      start.pose.position.x, start.pose.position.y,
      goal.pose.position.x, goal.pose.position.y);
  }

  return plan;
}

}  // namespace vasco_v3_navfn

PLUGINLIB_EXPORT_CLASS(
  vasco_v3_navfn::VascoV3Navfn,
  nav2_core::GlobalPlanner)
