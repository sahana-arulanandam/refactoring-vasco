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
    "VASCO v3 OSM parameters: weight=%.2f sigma=%.2f corridor=%.2f m lookahead=%.2f m",
    osm_route_weight_,
    osm_route_sigma_,
    osm_corridor_width_,
    route_lookahead_m_);
}

void VascoV3Navfn::cleanup()
{
  route_sub_.reset();
  graph_path_sub_.reset();

  {
    std::lock_guard<std::mutex> lock(route_mutex_);

    latest_graph_path_.poses.clear();
    latest_route_id_ = 0;

    have_route_ = false;
    have_graph_path_ = false;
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

void VascoV3Navfn::routeCallback(
  const vasco_msgs::msg::Route::SharedPtr msg)
{
  auto node = node_.lock();

  if (!node || !msg) {
    return;
  }

  std::lock_guard<std::mutex> lock(route_mutex_);

  /*
   * A route without segment IDs is not useful to V3.
   */
  if (msg->segment_ids.empty()) {
    have_route_ = false;

    RCLCPP_WARN(
      node->get_logger(),
      "VASCO v3 received an empty /route");
    return;
  }

  latest_route_id_ = msg->route_id;
  have_route_ = true;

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

    RCLCPP_WARN(
      node->get_logger(),
      "VASCO v3 received an OSM /graph_path with fewer than 2 poses");
    return;
  }

  latest_graph_path_ = *msg;
  have_graph_path_ = true;

  RCLCPP_INFO(
    node->get_logger(),
    "VASCO v3 received OSM graph path with %zu poses",
    latest_graph_path_.poses.size());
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
   * 1. Convert start and goal to map cells
   * ------------------------------------------------------------
   */

  unsigned int start_mx;
  unsigned int start_my;

  unsigned int goal_mx;
  unsigned int goal_my;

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

  if (!costmap_->worldToMap(
      goal.pose.position.x,
      goal.pose.position.y,
      goal_mx,
      goal_my))
  {
    RCLCPP_WARN(
      node->get_logger(),
      "VASCO v3: goal position is outside global costmap");

    return plan;
  }

  const unsigned int size_x =
    costmap_->getSizeInCellsX();

  const unsigned int size_y =
    costmap_->getSizeInCellsY();

  /*
   * ------------------------------------------------------------
   * 2. Synchronize NavFn dimensions
   * ------------------------------------------------------------
   */

  navfn_->setNavArr(size_x, size_y);

  /*
   * ------------------------------------------------------------
   * 3. Copy the LIVE costmap
   * ------------------------------------------------------------
   *
   * V3 NEVER changes Nav2's actual costmap.
   *
   * The copy is our temporary planning costmap.
   * ------------------------------------------------------------
   */

  std::vector<unsigned char> planner_costmap(
    costmap_->getCharMap(),
    costmap_->getCharMap() + (size_x * size_y));

  /*
   * ------------------------------------------------------------
   * 4. Clear the robot's starting cell in the TEMPORARY map
   * ------------------------------------------------------------
   */

  const unsigned int start_index =
    start_my * size_x + start_mx;

  planner_costmap[start_index] =
    nav2_costmap_2d::FREE_SPACE;

  /*
   * ------------------------------------------------------------
   * 5. Apply OSM route preference
   * ------------------------------------------------------------
   */

  bool use_osm_preference = false;

  nav_msgs::msg::Path osm_path;

  uint32_t route_id = 0;

  {
    std::lock_guard<std::mutex> lock(route_mutex_);

    if (
      osm_preference_enabled_ &&
      have_route_ &&
      have_graph_path_ &&
      latest_graph_path_.poses.size() >= 2)
    {
      osm_path = latest_graph_path_;
      route_id = latest_route_id_;
      use_osm_preference = true;
    }
  }

  if (use_osm_preference) {
    /*
     * ----------------------------------------------------------
     * Build a route polyline from the OSM /graph_path.
     *
     * We use the already-directed geometry produced by the OSM
     * planner. Therefore the geometry already respects the
     * segment_directions contained in /route.
     * ----------------------------------------------------------
     */

    std::vector<std::pair<double, double>> route_points;

    route_points.reserve(osm_path.poses.size());

    for (const auto & pose : osm_path.poses) {
      const double x = pose.pose.position.x;
      const double y = pose.pose.position.y;

      if (!std::isfinite(x) || !std::isfinite(y)) {
        continue;
      }

      /*
       * Remove immediately duplicated points.
       */
      if (!route_points.empty()) {
        const double dx =
          x - route_points.back().first;

        const double dy =
          y - route_points.back().second;

        if ((dx * dx + dy * dy) < 1e-10) {
          continue;
        }
      }

      route_points.emplace_back(x, y);
    }

    if (route_points.size() >= 2) {
      /*
       * --------------------------------------------------------
       * Determine the portion of the OSM route relevant to the
       * robot's current position.
       *
       * We don't want a nearby point on the already-traversed
       * part of the route to pull NavFn backwards.
       * --------------------------------------------------------
       */

      size_t nearest_segment = 0;
      double nearest_distance_sq =
        std::numeric_limits<double>::max();

      for (size_t i = 0; i + 1 < route_points.size(); ++i) {
        const double d2 =
          pointSegmentDistanceSquared(
            start.pose.position.x,
            start.pose.position.y,
            route_points[i].first,
            route_points[i].second,
            route_points[i + 1].first,
            route_points[i + 1].second);

        if (d2 < nearest_distance_sq) {
          nearest_distance_sq = d2;
          nearest_segment = i;
        }
      }

      /*
       * Start preference at the nearest route segment.
       *
       * This is deliberately simple for the first V3 version.
       * Later we can make this progress-aware using /matched_pose
       * and the route's segment IDs.
       */

      const size_t route_begin =
        nearest_segment;

      /*
       * Limit the preference to a finite lookahead.
       *
       * We don't want a route several hundred metres ahead to
       * influence the current planning decision.
       */

      std::vector<std::pair<double, double>> preference_points;

      preference_points.reserve(
        route_points.size() - route_begin);

      preference_points.push_back(
        route_points[route_begin]);

      double accumulated_distance = 0.0;

      for (
        size_t i = route_begin + 1;
        i < route_points.size();
        ++i)
      {
        const double dx =
          route_points[i].first -
          route_points[i - 1].first;

        const double dy =
          route_points[i].second -
          route_points[i - 1].second;

        accumulated_distance +=
          std::hypot(dx, dy);

        preference_points.push_back(
          route_points[i]);

        if (accumulated_distance >= route_lookahead_m_) {
          break;
        }
      }

      /*
       * --------------------------------------------------------
       * Apply a SOFT distance penalty.
       *
       * Important:
       *
       *   - lethal cells stay lethal
       *   - unknown/free/traversable cells remain traversable
       *   - we ONLY increase cost
       *
       * Therefore OSM is a preference, not a hard corridor.
       * --------------------------------------------------------
       */

      const double sigma =
        std::max(osm_route_sigma_, 0.1);

      const double corridor =
        std::max(osm_corridor_width_, 0.0);

      const double weight =
        std::max(osm_route_weight_, 0.0);

      for (unsigned int my = 0; my < size_y; ++my) {
        for (unsigned int mx = 0; mx < size_x; ++mx) {
          const unsigned int index =
            my * size_x + mx;

          const unsigned char original_cost =
            planner_costmap[index];

          /*
           * Never modify lethal cells.
           */
          if (
            original_cost >=
            nav2_costmap_2d::LETHAL_OBSTACLE)
          {
            continue;
          }

          double wx;
          double wy;

          costmap_->mapToWorld(
            mx,
            my,
            wx,
            wy);

          /*
           * Find distance to the directed OSM route.
           */
          double min_distance_sq =
            std::numeric_limits<double>::max();

          for (
            size_t i = 0;
            i + 1 < preference_points.size();
            ++i)
          {
            const double d2 =
              pointSegmentDistanceSquared(
                wx,
                wy,
                preference_points[i].first,
                preference_points[i].second,
                preference_points[i + 1].first,
                preference_points[i + 1].second);

            if (d2 < min_distance_sq) {
              min_distance_sq = d2;
            }
          }

          if (!std::isfinite(min_distance_sq)) {
            continue;
          }

          const double distance =
            std::sqrt(min_distance_sq);

          /*
           * Inside the corridor the penalty is small.
           *
           * Outside it, the penalty grows smoothly toward
           * osm_route_weight_.
           *
           * This is deliberately NOT a hard cutoff.
           */

          double normalized_distance =
            distance / sigma;

          double penalty =
            weight *
            (1.0 -
            std::exp(
              -0.5 *
              normalized_distance *
              normalized_distance));

          /*
           * Keep the route preference bounded and soft.
           */
          penalty =
            std::clamp(
              penalty,
              0.0,
              weight);

          /*
           * Inside the explicit corridor, soften the penalty
           * further. This creates a broad preferred road region
           * rather than forcing NavFn onto one exact OSM line.
           */
          if (corridor > 0.0 && distance <= corridor) {
            const double corridor_factor =
              distance / corridor;

            penalty *=
              0.25 +
              0.75 * corridor_factor;
          }

          const int new_cost =
            static_cast<int>(
              std::round(
                static_cast<double>(original_cost) +
                penalty));

          planner_costmap[index] =
            static_cast<unsigned char>(
              std::clamp(
                new_cost,
                0,
                static_cast<int>(
                  nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE)));
        }
      }

      RCLCPP_INFO(
        node->get_logger(),
        "VASCO v3 applied soft OSM preference for route #%u using %zu route points",
        route_id,
        preference_points.size());
    }
  } else {
    RCLCPP_DEBUG(
      node->get_logger(),
      "VASCO v3: no complete OSM route/graph path available; using raw costmap");
  }

  /*
   * ------------------------------------------------------------
   * 6. Give the temporary costmap to NavFn
   * ------------------------------------------------------------
   */

  navfn_->setCostmap(
    planner_costmap.data(),
    true,
    true);

  /*
   * ------------------------------------------------------------
   * 7. Configure NavFn start/goal
   *
   * This follows the actual Humble NavFn convention.
   * ------------------------------------------------------------
   */

  int map_start[2];

  map_start[0] =
    static_cast<int>(start_mx);

  map_start[1] =
    static_cast<int>(start_my);

  int map_goal[2];

  map_goal[0] =
    static_cast<int>(goal_mx);

  map_goal[1] =
    static_cast<int>(goal_my);

  navfn_->setStart(map_start);
navfn_->setGoal(map_goal);
  /*
   * ------------------------------------------------------------
   * 8. Calculate potential field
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
   * 9. Extract path
   * ------------------------------------------------------------
   */

  const int max_cycles =
    static_cast<int>(
      std::max(size_x, size_y) * 4);

  const int path_len =
    navfn_->calcPath(max_cycles);

  if (path_len <= 0) {
    RCLCPP_WARN(
      node->get_logger(),
      "VASCO v3: NavFn could not extract a path");

    return plan;
  }

  float * path_x =
    navfn_->getPathX();

  float * path_y =
    navfn_->getPathY();

  const int actual_path_len =
    navfn_->getPathLen();

  if (
    path_x == nullptr ||
    path_y == nullptr ||
    actual_path_len <= 0)
  {
    RCLCPP_WARN(
      node->get_logger(),
      "VASCO v3: NavFn returned invalid path data");

    return plan;
  }

  /*
   * ------------------------------------------------------------
   * 10. Convert NavFn path into nav_msgs/Path
   * ------------------------------------------------------------
   */

  plan.poses.reserve(
    static_cast<size_t>(actual_path_len));

  for (
  int i = 0;
  i < actual_path_len;
  ++i)
  {
    geometry_msgs::msg::PoseStamped pose;

    pose.header = plan.header;

    costmap_->mapToWorld(
      path_x[i],
      path_y[i],
      pose.pose.position.x,
      pose.pose.position.y);

    pose.pose.position.z = 0.0;

    pose.pose.orientation.x = 0.0;
    pose.pose.orientation.y = 0.0;
    pose.pose.orientation.z = 0.0;
    pose.pose.orientation.w = 1.0;

    plan.poses.push_back(pose);
  }

  /*
   * ------------------------------------------------------------
   * 11. Make sure the exact requested goal is represented.
   * ------------------------------------------------------------
   */

  if (!plan.poses.empty()) {
    const auto & last =
      plan.poses.back();

    const double dx =
      goal.pose.position.x -
      last.pose.position.x;

    const double dy =
      goal.pose.position.y -
      last.pose.position.y;

    const double distance_sq =
      dx * dx + dy * dy;

    if (distance_sq > 1e-8) {
      geometry_msgs::msg::PoseStamped goal_pose;

      goal_pose.header = plan.header;
      goal_pose.pose = goal.pose;

      plan.poses.push_back(goal_pose);
    }
  }

  RCLCPP_INFO(
    node->get_logger(),
    "VASCO v3 generated NavFn path with %zu poses",
    plan.poses.size());

  return plan;
}

}  // namespace vasco_v3_navfn

PLUGINLIB_EXPORT_CLASS(
  vasco_v3_navfn::VascoV3Navfn,
  nav2_core::GlobalPlanner)
