#include "vasco_nav2_planner/vasco_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/LinearMath/Quaternion.h"

namespace vasco_nav2_planner
{

namespace
{

geometry_msgs::msg::Quaternion yawToQuaternion(double yaw)
{
  tf2::Quaternion quaternion;
  quaternion.setRPY(0.0, 0.0, yaw);

  geometry_msgs::msg::Quaternion msg;
  msg.x = quaternion.x();
  msg.y = quaternion.y();
  msg.z = quaternion.z();
  msg.w = quaternion.w();
  return msg;
}

const char * statusName(uint8_t status)
{
  switch (status) {
    case vasco_msgs::msg::RoadState::STATUS_MATCHED:
      return "MATCHED";
    case vasco_msgs::msg::RoadState::STATUS_PARTIAL:
      return "PARTIAL";
    default:
      return "NOT_OBSERVED";
  }
}

}  // namespace

// ----------------------------------------------------------------------
// Lifecycle
// ----------------------------------------------------------------------

void VascoPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent.lock();
  if (!node_) {
    throw std::runtime_error("Unable to lock lifecycle node");
  }

  name_ = name;
  tf_ = tf;
  costmap_ros_ = costmap_ros;
  global_frame_ = costmap_ros_->getGlobalFrameID();

  nav2_util::declare_parameter_if_not_declared(
    node_, name_ + ".local_horizon_m", rclcpp::ParameterValue(8.0));
  nav2_util::declare_parameter_if_not_declared(
    node_, name_ + ".duplicate_point_epsilon_m", rclcpp::ParameterValue(0.05));
  nav2_util::declare_parameter_if_not_declared(
    node_, name_ + ".resample_spacing_m", rclcpp::ParameterValue(0.25));

  local_horizon_m_ = node_->get_parameter(name_ + ".local_horizon_m").as_double();
  duplicate_point_epsilon_m_ =
    node_->get_parameter(name_ + ".duplicate_point_epsilon_m").as_double();
  resample_spacing_m_ = node_->get_parameter(name_ + ".resample_spacing_m").as_double();

  route_sub_ = node_->create_subscription<vasco_msgs::msg::Route>(
    "/route",
    rclcpp::SystemDefaultsQoS(),
    std::bind(&VascoPlanner::routeCallback, this, std::placeholders::_1));

  road_states_sub_ = node_->create_subscription<vasco_msgs::msg::RoadStateArray>(
    "/road_states",
    rclcpp::SystemDefaultsQoS(),
    std::bind(&VascoPlanner::roadStatesCallback, this, std::placeholders::_1));

  matched_pose_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/matched_pose",
    rclcpp::SystemDefaultsQoS(),
    std::bind(&VascoPlanner::matchedPoseCallback, this, std::placeholders::_1));

  RCLCPP_INFO(
    node_->get_logger(),
    "Configured VascoPlanner '%s' (RoadState-only, local_horizon_m=%.2f, "
    "duplicate_point_epsilon_m=%.3f, resample_spacing_m=%.3f)",
    name_.c_str(),
    local_horizon_m_,
    duplicate_point_epsilon_m_,
    resample_spacing_m_);
}

void VascoPlanner::cleanup()
{
  route_sub_.reset();
  road_states_sub_.reset();
  matched_pose_sub_.reset();

  {
    std::lock_guard<std::mutex> lock(route_mutex_);
    has_route_ = false;
  }
  {
    std::lock_guard<std::mutex> lock(road_states_mutex_);
    road_states_.clear();
  }
  {
    std::lock_guard<std::mutex> lock(matched_pose_mutex_);
    has_matched_pose_ = false;
  }

  RCLCPP_INFO(node_->get_logger(), "Cleaned up VascoPlanner '%s'", name_.c_str());
}

void VascoPlanner::activate()
{
  RCLCPP_INFO(node_->get_logger(), "Activated VascoPlanner '%s'", name_.c_str());
}

void VascoPlanner::deactivate()
{
  RCLCPP_INFO(node_->get_logger(), "Deactivated VascoPlanner '%s'", name_.c_str());
}

// ----------------------------------------------------------------------
// Subscriptions
// ----------------------------------------------------------------------

void VascoPlanner::routeCallback(const vasco_msgs::msg::Route::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(route_mutex_);
  latest_route_ = *msg;
  has_route_ = true;
}

void VascoPlanner::roadStatesCallback(const vasco_msgs::msg::RoadStateArray::SharedPtr msg)
{
  // Build the new snapshot first (outside the lock), keeping only the
  // best-status entry per segment_id: STATUS_MATCHED beats
  // STATUS_PARTIAL beats STATUS_NOT_OBSERVED. The enum values themselves
  // are ordered that way (0/1/2), so a plain numeric comparison is
  // sufficient and MATCHED can never be displaced by a later PARTIAL.
  std::unordered_map<int, vasco_msgs::msg::RoadState> updated;
  updated.reserve(msg->roads.size());

  for (const auto & road : msg->roads) {
    const auto found = updated.find(road.segment_id);
    if (found == updated.end()) {
      updated.emplace(road.segment_id, road);
    } else if (road.status >= found->second.status) {
      found->second = road;
    }
  }

  std::lock_guard<std::mutex> lock(road_states_mutex_);
  road_states_ = std::move(updated);
}

void VascoPlanner::matchedPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  // Stored for diagnostics/parity only. The geometric planning start is
  // always the current RoadState's matched_pose (see planLocalPath),
  // never this topic.
  std::lock_guard<std::mutex> lock(matched_pose_mutex_);
  latest_matched_pose_ = *msg;
  has_matched_pose_ = true;
}

// ----------------------------------------------------------------------
// Nav2 entry point
// ----------------------------------------------------------------------

nav_msgs::msg::Path VascoPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  // Nav2 requires start/goal in the global frame; we still honor that
  // contract even though neither pose is used as the geometric start.
  if (start.header.frame_id != global_frame_ || goal.header.frame_id != global_frame_) {
    RCLCPP_WARN(
      node_->get_logger(),
      "VascoPlanner expected start/goal in '%s' but received '%s' and '%s'",
      global_frame_.c_str(),
      start.header.frame_id.c_str(),
      goal.header.frame_id.c_str());
    return nav_msgs::msg::Path();
  }

  nav_msgs::msg::Path local_path = planLocalPath();
  if (local_path.poses.empty()) {
    // planLocalPath() already logged why (no /route, no /road_states,
    // no current segment, etc.); there is nothing to extend.
    return local_path;
  }

  // ---- Extend the trusted ~8 m RoadState path to the real goal --------
  // planLocalPath() only ever returns the trusted RoadState centreline,
  // rebuilt fresh from the current matched pose and capped at
  // local_horizon_m_ (~8 m). There is no OSM/RoadGraph geometry
  // available to this planner to fill in the remainder, so we bridge
  // the gap with a single straight-line point at the real Nav2 `goal`.
  // This is recomputed on every createPlan() call -- nothing is
  // persisted or appended across calls, since planLocalPath() always
  // rebuilds its ~8 m centreline from scratch from the latest matched
  // pose. The result is one continuous path whose final pose is always
  // the real goal, so Nav2's existing controller/GoalChecker treat the
  // real goal (not the 8 m horizon) as the destination.
  std::vector<Point2D> path_points;
  path_points.reserve(local_path.poses.size() + 1);
  for (const auto & pose : local_path.poses) {
    path_points.push_back(Point2D{pose.pose.position.x, pose.pose.position.y});
  }

  const Point2D goal_xy{goal.pose.position.x, goal.pose.position.y};

  if (path_points.size() >= 2) {
    // If the real goal already lies on the trusted RoadState geometry
    // we just built (i.e. it's within the ~8 m local horizon), simply
    // terminate the path there instead of creating a straight
    // extension beyond it. Reuses the same polyline-projection helpers
    // planLocalPath() uses for matched-pose projection.
    // `resample_spacing_m_` doubles as the "close enough to be
    // considered on the trusted centreline" tolerance, since it already
    // represents the geometric resolution this planner treats points
    // at.
    const double on_path_tolerance_m = std::max(resample_spacing_m_, duplicate_point_epsilon_m_);
    const std::size_t goal_edge_index = projectToPolylineIndex(path_points, goal_xy);
    const Point2D goal_projection = closestPointOnPolyline(path_points, goal_xy);
    const double goal_residual_m = distance(goal_projection, goal_xy);

    if (goal_residual_m <= on_path_tolerance_m) {
      // Goal is within the trusted horizon: truncate here rather than
      // extending a straight line past it.
      path_points.resize(goal_edge_index + 1);
    }
  }

  path_points.push_back(goal_xy);

  // Same finishing steps planLocalPath() already applies: dedupe,
  // resample, then regenerate yaw from geometry for the whole stitched
  // path (robot -> ~8 m RoadState centreline -> straight line -> goal).
  path_points = removeDuplicatePoints(path_points, duplicate_point_epsilon_m_);
  path_points = resamplePath(path_points, resample_spacing_m_);

  return makePath(path_points);
}

// ----------------------------------------------------------------------
// Core planning pipeline (RoadState-only, no RoadGraph/OSM)
// ----------------------------------------------------------------------

nav_msgs::msg::Path VascoPlanner::planLocalPath()
{
  auto emptyPath = [this]() {
    nav_msgs::msg::Path path;
    path.header.frame_id = global_frame_;
    path.header.stamp = node_->now();
    return path;
  };

  // ---- Snapshot latest inputs -----------------------------------
  vasco_msgs::msg::Route route;
  bool has_route = false;
  {
    std::lock_guard<std::mutex> lock(route_mutex_);
    route = latest_route_;
    has_route = has_route_;
  }

  std::unordered_map<int, vasco_msgs::msg::RoadState> road_states;
  {
    std::lock_guard<std::mutex> lock(road_states_mutex_);
    road_states = road_states_;
  }

  if (!has_route) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 2000,
      "VascoPlanner: no /route received yet; returning empty path.");
    return emptyPath();
  }

  if (road_states.empty()) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 2000,
      "VascoPlanner: no /road_states received yet (centreline estimator unavailable); "
      "returning empty path.");
    return emptyPath();
  }

  // ---- Current segment --------------------------------------------
  const auto current_state_opt = findCurrentRoadState(road_states);
  if (!current_state_opt.has_value()) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 2000,
      "VascoPlanner: no RoadState is flagged is_current_segment; returning empty path.");
    return emptyPath();
  }
  const vasco_msgs::msg::RoadState & current_state = current_state_opt.value();
  const int current_segment_id = current_state.segment_id;

  const auto start_index_opt = findRouteIndex(route, current_segment_id);
  if (!start_index_opt.has_value()) {
    RCLCPP_WARN(
      node_->get_logger(),
      "VascoPlanner: current segment %d (route %u) is not present in route.segment_ids; "
      "returning empty path.",
      current_segment_id,
      route.route_id);
    return emptyPath();
  }
  const std::size_t start_index = start_index_opt.value();

  // ---- Projected start (RoadState.matched_pose projected onto the ----
  // ---- current segment's centreline, in route.segment_directions order) ----
  // The projection must use the SAME traversal order that the route-
  // building loop below will use for this segment, otherwise the
  // projected index (and everything "ahead" of it) is wrong whenever
  // route.segment_directions[start_index] == -1.
  std::vector<Point2D> current_centreline = centrelineToPoints(current_state);
  if (current_centreline.size() < 2) {
    RCLCPP_WARN(
      node_->get_logger(),
      "VascoPlanner: current segment %d has an unusable centreline (%zu points); "
      "returning empty path.",
      current_segment_id,
      current_centreline.size());
    return emptyPath();
  }

  const int8_t current_direction =
    (start_index < route.segment_directions.size()) ? route.segment_directions[start_index] : 1;
  current_centreline = applyDirection(std::move(current_centreline), current_direction);

  const Point2D matched_xy{
    current_state.matched_pose.position.x,
    current_state.matched_pose.position.y};
  const Point2D projected_start = closestPointOnPolyline(current_centreline, matched_xy);

  // ---- Walk the route from the current segment, accumulating an -----
  // ---- 8 m (local_horizon_m_) continuous local horizon --------------
  std::vector<Point2D> path_points;
  std::vector<SegmentContribution> diagnostics;
  double accumulated_m = 0.0;
  bool horizon_reached = false;

  for (std::size_t i = start_index; i < route.segment_ids.size(); ++i) {
    const int segment_id = route.segment_ids[i];
    const int8_t direction = (i < route.segment_directions.size()) ? route.segment_directions[i] : 1;

    const auto state_opt = findUsableRoadState(road_states, segment_id);
    if (!state_opt.has_value()) {
      RCLCPP_WARN(
        node_->get_logger(),
        "VascoPlanner: no usable RoadState (MATCHED/PARTIAL) for route segment %d; "
        "truncating local horizon here rather than fabricating geometry.",
        segment_id);
      break;
    }
    const vasco_msgs::msg::RoadState & state = state_opt.value();

    std::vector<Point2D> points = centrelineToPoints(state);
    if (points.size() < 2) {
      RCLCPP_WARN(
        node_->get_logger(),
        "VascoPlanner: RoadState for segment %d has an unusable centreline (%zu points); "
        "truncating local horizon here.",
        segment_id,
        points.size());
      break;
    }

    points = applyDirection(std::move(points), direction);

    if (segment_id == current_segment_id) {
      const std::size_t edge_index = projectToPolylineIndex(points, projected_start);
      std::vector<Point2D> trimmed;
      trimmed.push_back(projected_start);
      for (std::size_t k = edge_index + 1; k < points.size(); ++k) {
        trimmed.push_back(points[k]);
      }
      points = std::move(trimmed);
    }

    diagnostics.push_back(SegmentContribution{segment_id, direction, state.status, points.size()});

    for (std::size_t k = 0; k + 1 < points.size(); ++k) {
      const Point2D & p1 = points[k];
      const Point2D & p2 = points[k + 1];
      const double edge_length = distance(p1, p2);

      if (edge_length < 1e-9) {
        // Degenerate edge: contributes no distance or direction.
        continue;
      }

      if (accumulated_m + edge_length >= local_horizon_m_) {
        const double remaining = local_horizon_m_ - accumulated_m;
        const double ratio = remaining / edge_length;
        const Point2D endpoint{
          p1.x + ratio * (p2.x - p1.x),
          p1.y + ratio * (p2.y - p1.y)};

        path_points.push_back(p1);
        path_points.push_back(endpoint);
        accumulated_m = local_horizon_m_;
        horizon_reached = true;
        break;
      }

      path_points.push_back(p1);
      accumulated_m += edge_length;
    }

    if (horizon_reached) {
      break;
    }

    if (!points.empty()) {
      path_points.push_back(points.back());
    }
  }

  // ---- Finish: dedupe + resample -----------------------------------
  path_points = removeDuplicatePoints(path_points, duplicate_point_epsilon_m_);
  path_points = resamplePath(path_points, resample_spacing_m_);

  // ---- Diagnostics ---------------------------------------------------
  for (const auto & seg : diagnostics) {
    RCLCPP_INFO(
      node_->get_logger(),
      "VascoPlanner segment %4d dir %2d status %-11s pts %zu",
      seg.segment_id,
      seg.direction,
      statusName(seg.status_used),
      seg.point_count);
  }

  if (path_points.empty()) {
    RCLCPP_WARN(
      node_->get_logger(),
      "VascoPlanner: no usable geometry could be assembled for route %u starting at "
      "segment %d (route index %zu); returning empty path.",
      route.route_id,
      current_segment_id,
      start_index);
    return emptyPath();
  }

  double path_length = 0.0;
  for (std::size_t k = 0; k + 1 < path_points.size(); ++k) {
    path_length += distance(path_points[k], path_points[k + 1]);
  }

  RCLCPP_INFO(
    node_->get_logger(),
    "VascoPlanner createPlan: route %u, current segment %d, start index %zu, "
    "%zu path points, length %.2f m (horizon_reached=%s)",
    route.route_id,
    current_segment_id,
    start_index,
    path_points.size(),
    path_length,
    horizon_reached ? "true" : "false");

  return makePath(path_points);
}

// ----------------------------------------------------------------------
// Helpers
// ----------------------------------------------------------------------

std::optional<vasco_msgs::msg::RoadState> VascoPlanner::findCurrentRoadState(
  const std::unordered_map<int, vasco_msgs::msg::RoadState> & road_states)
{
  for (const auto & [segment_id, state] : road_states) {
    (void)segment_id;
    if (state.is_current_segment) {
      return state;
    }
  }
  return std::nullopt;
}

std::optional<std::size_t> VascoPlanner::findRouteIndex(
  const vasco_msgs::msg::Route & route, int segment_id)
{
  for (std::size_t i = 0; i < route.segment_ids.size(); ++i) {
    if (route.segment_ids[i] == segment_id) {
      return i;
    }
  }
  return std::nullopt;
}

std::optional<vasco_msgs::msg::RoadState> VascoPlanner::findUsableRoadState(
  const std::unordered_map<int, vasco_msgs::msg::RoadState> & road_states, int segment_id)
{
  const auto found = road_states.find(segment_id);
  if (found == road_states.end()) {
    return std::nullopt;
  }
  if (found->second.status == vasco_msgs::msg::RoadState::STATUS_NOT_OBSERVED) {
    return std::nullopt;
  }
  return found->second;
}

std::vector<Point2D> VascoPlanner::centrelineToPoints(const vasco_msgs::msg::RoadState & state)
{
  std::vector<Point2D> points;
  points.reserve(state.centreline.size());
  for (const auto & pose : state.centreline) {
    points.push_back(Point2D{pose.position.x, pose.position.y});
  }
  return points;
}

std::vector<Point2D> VascoPlanner::applyDirection(std::vector<Point2D> points, int8_t direction)
{
  if (direction == -1) {
    std::reverse(points.begin(), points.end());
  }
  return points;
}

Point2D VascoPlanner::closestPointOnPolyline(
  const std::vector<Point2D> & points, const Point2D & target)
{
  Point2D best_point = points.front();
  double best_dist = std::numeric_limits<double>::infinity();

  for (std::size_t i = 0; i + 1 < points.size(); ++i) {
    const Point2D & p1 = points[i];
    const Point2D & p2 = points[i + 1];

    const double vx = p2.x - p1.x;
    const double vy = p2.y - p1.y;
    const double denom = vx * vx + vy * vy;

    if (denom == 0.0) {
      continue;
    }

    double t = ((target.x - p1.x) * vx + (target.y - p1.y) * vy) / denom;
    t = std::max(0.0, std::min(1.0, t));

    const Point2D projection{p1.x + t * vx, p1.y + t * vy};
    const double d = distance(projection, target);

    if (d < best_dist) {
      best_dist = d;
      best_point = projection;
    }
  }

  return best_point;
}

std::size_t VascoPlanner::projectToPolylineIndex(
  const std::vector<Point2D> & points, const Point2D & target)
{
  std::size_t best_index = 0;
  double best_dist = std::numeric_limits<double>::infinity();

  for (std::size_t i = 0; i + 1 < points.size(); ++i) {
    const Point2D & p1 = points[i];
    const Point2D & p2 = points[i + 1];

    const double vx = p2.x - p1.x;
    const double vy = p2.y - p1.y;
    const double denom = vx * vx + vy * vy;

    double t = 0.0;
    if (denom != 0.0) {
      t = ((target.x - p1.x) * vx + (target.y - p1.y) * vy) / denom;
    }
    t = std::max(0.0, std::min(1.0, t));

    const Point2D projection{p1.x + t * vx, p1.y + t * vy};
    const double d = distance(projection, target);

    if (d < best_dist) {
      best_dist = d;
      best_index = i;
    }
  }

  return best_index;
}

double VascoPlanner::distance(const Point2D & a, const Point2D & b)
{
  const double dx = a.x - b.x;
  const double dy = a.y - b.y;
  return std::sqrt(dx * dx + dy * dy);
}

std::vector<Point2D> VascoPlanner::removeDuplicatePoints(
  const std::vector<Point2D> & points, double threshold)
{
  if (points.empty()) {
    return points;
  }

  std::vector<Point2D> output;
  output.push_back(points.front());

  for (std::size_t i = 1; i < points.size(); ++i) {
    if (distance(output.back(), points[i]) > threshold) {
      output.push_back(points[i]);
    }
  }

  return output;
}

std::vector<Point2D> VascoPlanner::resamplePath(const std::vector<Point2D> & points, double spacing)
{
  if (points.size() < 2) {
    return points;
  }

  std::vector<Point2D> output;
  output.push_back(points.front());

  for (std::size_t i = 0; i + 1 < points.size(); ++i) {
    const Point2D & p1 = points[i];
    const Point2D & p2 = points[i + 1];

    const double length = distance(p1, p2);
    if (length == 0.0) {
      continue;
    }

    const std::size_t steps = std::max<std::size_t>(1, static_cast<std::size_t>(std::ceil(length / spacing)));

    for (std::size_t j = 1; j <= steps; ++j) {
      const double t = static_cast<double>(j) / static_cast<double>(steps);
      output.push_back(Point2D{p1.x + t * (p2.x - p1.x), p1.y + t * (p2.y - p1.y)});
    }
  }

  return output;
}

nav_msgs::msg::Path VascoPlanner::makePath(const std::vector<Point2D> & points) const
{
  nav_msgs::msg::Path path;
  path.header.frame_id = global_frame_;
  path.header.stamp = node_->now();

  if (points.empty()) {
    return path;
  }

  path.poses.reserve(points.size());

  for (std::size_t i = 0; i < points.size(); ++i) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = points[i].x;
    pose.pose.position.y = points[i].y;
    pose.pose.position.z = 0.0;

    double yaw = 0.0;
    if (i + 1 < points.size()) {
      // Every point except the last: face the next point.
      yaw = std::atan2(points[i + 1].y - points[i].y, points[i + 1].x - points[i].x);
    } else if (points.size() > 1) {
      // Final point: keep the preceding segment's direction.
      yaw = std::atan2(points[i].y - points[i - 1].y, points[i].x - points[i - 1].x);
    }
    // A single-point path (points.size() == 1) has no defined direction;
    // yaw stays 0.0 in that degenerate case.

    pose.pose.orientation = yawToQuaternion(yaw);
    path.poses.push_back(pose);
  }

  return path;
}

}  // namespace vasco_nav2_planner

PLUGINLIB_EXPORT_CLASS(vasco_nav2_planner::VascoPlanner, nav2_core::GlobalPlanner)
