#include "yolo_plugin/yolo_costmap_layer.hpp"

#include <algorithm>
#include <builtin_interfaces/msg/time.hpp>
#include <cmath>
#include <limits>
#include <utility>

#include "nav2_costmap_2d/cost_values.hpp"
#include "pluginlib/class_list_macros.hpp"

#include "tf2/exceptions.h"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Vector3.h"
#include "tf2_ros/buffer.h"

namespace
{

// Small timeout for TF lookups. The source grid is a live rolling grid,
// so we do not want the costmap update thread waiting for long.
constexpr double kTfLookupTimeoutSec = 0.20;

// Returns -1, 0, or 1. Occupancy and generated cost grids inherit the same
// camera-frame stamp, so exact stamp equality is the pairing contract.
int compareStamps(
  const builtin_interfaces::msg::Time & a,
  const builtin_interfaces::msg::Time & b)
{
  if (a.sec < b.sec) return -1;
  if (a.sec > b.sec) return 1;
  if (a.nanosec < b.nanosec) return -1;
  if (a.nanosec > b.nanosec) return 1;
  return 0;
}

bool transformPoint(
  const geometry_msgs::msg::TransformStamped & transform,
  double input_x,
  double input_y,
  double input_z,
  double & output_x,
  double & output_y,
  double & output_z)
{
  const tf2::Quaternion q(
    transform.transform.rotation.x,
    transform.transform.rotation.y,
    transform.transform.rotation.z,
    transform.transform.rotation.w);

  const tf2::Matrix3x3 rotation(q);

  const tf2::Vector3 input(input_x, input_y, input_z);
  const tf2::Vector3 translated(
    transform.transform.translation.x,
    transform.transform.translation.y,
    transform.transform.translation.z);

  const tf2::Vector3 output = rotation * input + translated;

  output_x = output.x();
  output_y = output.y();
  output_z = output.z();

  return std::isfinite(output_x) &&
         std::isfinite(output_y) &&
         std::isfinite(output_z);
}

}  // namespace

namespace yolo_plugin
{

YoloCostmapLayer::YoloCostmapLayer()
{
}

void YoloCostmapLayer::onInitialize()
{
  auto node = node_.lock();

  if (!node) {
    throw std::runtime_error(
      "YoloCostmapLayer: failed to lock lifecycle node");
  }

  clock_ = node->get_clock();

  global_frame_ = layered_costmap_->getGlobalFrameID();

  declareParameter(
    "enabled",
    rclcpp::ParameterValue(true));

  declareParameter(
    "occupancy_topic",
    rclcpp::ParameterValue(
      std::string("/road_mask/occupancy_grid")));

  declareParameter(
    "costmap_topic",
    rclcpp::ParameterValue(
      std::string("/road_mask/costmap")));

  declareParameter(
    "observation_timeout",
    // A non-positive timeout latches the most recent matched road result.
    // That is the safe default for this layer: an intermittent perception
    // stream must not make the entire traversability band blink out.
    rclcpp::ParameterValue(0.0));

  node->get_parameter(
    name_ + ".enabled",
    enabled_);

  node->get_parameter(
    name_ + ".occupancy_topic",
    occupancy_topic_);

  node->get_parameter(
    name_ + ".costmap_topic",
    costmap_topic_);

  node->get_parameter(
    name_ + ".observation_timeout",
    observation_timeout_);

  current_ = false;

  occupancy_sub_ =
    node->create_subscription<nav_msgs::msg::OccupancyGrid>(
    occupancy_topic_,
    rclcpp::QoS(1),
    std::bind(
      &YoloCostmapLayer::occupancyCallback,
      this,
      std::placeholders::_1));

  costmap_sub_ =
    node->create_subscription<nav_msgs::msg::OccupancyGrid>(
    costmap_topic_,
    rclcpp::QoS(1),
    std::bind(
      &YoloCostmapLayer::costmapCallback,
      this,
      std::placeholders::_1));

  RCLCPP_INFO(
    node->get_logger(),
    "YoloCostmapLayer initialized");

  RCLCPP_INFO(
    node->get_logger(),
    "  global frame: %s",
    global_frame_.c_str());

  RCLCPP_INFO(
    node->get_logger(),
    "  occupancy topic: %s",
    occupancy_topic_.c_str());

  RCLCPP_INFO(
    node->get_logger(),
    "  costmap topic: %s",
    costmap_topic_.c_str());

  RCLCPP_INFO(
    node->get_logger(),
    "  observation timeout: %.2f s",
    observation_timeout_);
}

void YoloCostmapLayer::occupancyCallback(
  const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  if (!msg) {
    return;
  }

  std::lock_guard<std::mutex> lock(data_mutex_);

  // Do not let an out-of-order message replace a newer pending or paired frame.
  if (latest_occupancy_ &&
    compareStamps(msg->header.stamp, latest_occupancy_->header.stamp) <= 0)
  {
    return;
  }
  if (pending_occupancy_ &&
    compareStamps(msg->header.stamp, pending_occupancy_->header.stamp) < 0)
  {
    return;
  }

  pending_occupancy_ = msg;
  trySynchronizePendingLocked();
}

void YoloCostmapLayer::costmapCallback(
  const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  if (!msg) {
    return;
  }

  std::lock_guard<std::mutex> lock(data_mutex_);

  if (latest_costmap_ &&
    compareStamps(msg->header.stamp, latest_costmap_->header.stamp) <= 0)
  {
    return;
  }
  if (pending_costmap_ &&
    compareStamps(msg->header.stamp, pending_costmap_->header.stamp) < 0)
  {
    return;
  }

  pending_costmap_ = msg;
  trySynchronizePendingLocked();
}

void YoloCostmapLayer::trySynchronizePendingLocked()
{
  if (!pending_occupancy_ || !pending_costmap_) {
    return;
  }

  const int stamp_order = compareStamps(
    pending_occupancy_->header.stamp,
    pending_costmap_->header.stamp);

  if (stamp_order < 0) {
    // Costmap is ahead: discard the older occupancy message and wait for its pair.
    pending_occupancy_.reset();
    return;
  }
  if (stamp_order > 0) {
    // Occupancy is ahead: discard the older derived-costmap message and wait for its pair.
    pending_costmap_.reset();
    return;
  }

  // Promote only a strictly newer, exactly matching pair.
  if (latest_occupancy_ && compareStamps(
      pending_occupancy_->header.stamp, latest_occupancy_->header.stamp) <= 0)
  {
    pending_occupancy_.reset();
    pending_costmap_.reset();
    return;
  }

  latest_occupancy_ = pending_occupancy_;
  latest_costmap_ = pending_costmap_;
  // Keep the acquisition time, not the receipt time.  Treating a delayed
  // inference result as new when it arrives makes the road band visibly trail
  // the vehicle while it is moving.
  last_pair_time_ = rclcpp::Time(
    pending_occupancy_->header.stamp, clock_->get_clock_type());
  pending_occupancy_.reset();
  pending_costmap_.reset();
}

bool YoloCostmapLayer::sourceDataValid(
  const nav_msgs::msg::OccupancyGrid & occupancy,
  const nav_msgs::msg::OccupancyGrid & costmap) const
{
  auto node = node_.lock();

  if (!node) {
    return false;
  }

  const std::size_t occupancy_expected =
    static_cast<std::size_t>(occupancy.info.width) *
    static_cast<std::size_t>(occupancy.info.height);

  const std::size_t costmap_expected =
    static_cast<std::size_t>(costmap.info.width) *
    static_cast<std::size_t>(costmap.info.height);

  if (compareStamps(occupancy.header.stamp, costmap.header.stamp) != 0) {
    RCLCPP_WARN_THROTTLE(
      node->get_logger(),
      *clock_,
      2000,
      "YoloCostmapLayer: occupancy and costmap timestamps differ; skipping mixed frame");
    return false;
  }

  if (occupancy.data.size() != occupancy_expected) {
    RCLCPP_WARN_THROTTLE(
      node->get_logger(),
      *clock_,
      5000,
      "YoloCostmapLayer: invalid occupancy data size");

    return false;
  }

  if (costmap.data.size() != costmap_expected) {
    RCLCPP_WARN_THROTTLE(
      node->get_logger(),
      *clock_,
      5000,
      "YoloCostmapLayer: invalid costmap data size");

    return false;
  }

  if (occupancy.info.width != costmap.info.width ||
      occupancy.info.height != costmap.info.height)
  {
    RCLCPP_WARN_THROTTLE(
      node->get_logger(),
      *clock_,
      5000,
      "YoloCostmapLayer: occupancy and costmap dimensions differ");

    return false;
  }

  if (std::abs(
        occupancy.info.resolution -
        costmap.info.resolution) > 1e-6)
  {
    RCLCPP_WARN_THROTTLE(
      node->get_logger(),
      *clock_,
      5000,
      "YoloCostmapLayer: occupancy and costmap resolutions differ");

    return false;
  }

  /*
   * These two grids are generated from the same road mask.
   * Therefore they must describe the same local grid geometry.
   */
  if (occupancy.header.frame_id != costmap.header.frame_id) {
    RCLCPP_WARN_THROTTLE(
      node->get_logger(),
      *clock_,
      5000,
      "YoloCostmapLayer: occupancy frame '%s' != costmap frame '%s'",
      occupancy.header.frame_id.c_str(),
      costmap.header.frame_id.c_str());

    return false;
  }

  const double eps = 1e-6;

  if (std::abs(
        occupancy.info.origin.position.x -
        costmap.info.origin.position.x) > eps ||
      std::abs(
        occupancy.info.origin.position.y -
        costmap.info.origin.position.y) > eps ||
      std::abs(
        occupancy.info.origin.position.z -
        costmap.info.origin.position.z) > eps)
  {
    RCLCPP_WARN_THROTTLE(
      node->get_logger(),
      *clock_,
      5000,
      "YoloCostmapLayer: occupancy and costmap origins differ");

    return false;
  }

  if (std::abs(
        occupancy.info.origin.orientation.x -
        costmap.info.origin.orientation.x) > eps ||
      std::abs(
        occupancy.info.origin.orientation.y -
        costmap.info.origin.orientation.y) > eps ||
      std::abs(
        occupancy.info.origin.orientation.z -
        costmap.info.origin.orientation.z) > eps ||
      std::abs(
        occupancy.info.origin.orientation.w -
        costmap.info.origin.orientation.w) > eps)
  {
    RCLCPP_WARN_THROTTLE(
      node->get_logger(),
      *clock_,
      5000,
      "YoloCostmapLayer: occupancy and costmap orientations differ");

    return false;
  }

  return true;
}

double YoloCostmapLayer::yawFromQuaternion(
  const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(
    2.0 * (q.w * q.z + q.x * q.y),
    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

void YoloCostmapLayer::gridCellToWorld(
  const nav_msgs::msg::OccupancyGrid & grid,
  int mx,
  int my,
  double & wx,
  double & wy)
{
  const double resolution = grid.info.resolution;

  const double local_x =
    (static_cast<double>(mx) + 0.5) * resolution;

  const double local_y =
    (static_cast<double>(my) + 0.5) * resolution;

  const double yaw =
    yawFromQuaternion(grid.info.origin.orientation);

  const double c = std::cos(yaw);
  const double s = std::sin(yaw);

  wx =
    grid.info.origin.position.x +
    c * local_x -
    s * local_y;

  wy =
    grid.info.origin.position.y +
    s * local_x +
    c * local_y;
}

bool YoloCostmapLayer::worldToGridCell(
  const nav_msgs::msg::OccupancyGrid & grid,
  double wx,
  double wy,
  int & mx,
  int & my)
{
  const double dx =
    wx - grid.info.origin.position.x;

  const double dy =
    wy - grid.info.origin.position.y;

  const double yaw =
    yawFromQuaternion(grid.info.origin.orientation);

  const double c = std::cos(yaw);
  const double s = std::sin(yaw);

  // Inverse rotation: source-frame coordinates -> grid local coordinates.
  const double local_x =
    c * dx + s * dy;

  const double local_y =
    -s * dx + c * dy;

  if (local_x < 0.0 || local_y < 0.0) {
    return false;
  }

  mx = static_cast<int>(
    std::floor(local_x / grid.info.resolution));

  my = static_cast<int>(
    std::floor(local_y / grid.info.resolution));

  if (mx < 0 ||
      my < 0 ||
      mx >= static_cast<int>(grid.info.width) ||
      my >= static_cast<int>(grid.info.height))
  {
    return false;
  }

  return true;
}

void YoloCostmapLayer::expandBoundsWithGrid(
  const nav_msgs::msg::OccupancyGrid & grid,
  double * min_x,
  double * min_y,
  double * max_x,
  double * max_y)
{
  const int width =
    static_cast<int>(grid.info.width);

  const int height =
    static_cast<int>(grid.info.height);

  if (width <= 0 || height <= 0) {
    return;
  }

  const double resolution = grid.info.resolution;

  const double local_x[4] = {
    0.0,
    width * resolution,
    width * resolution,
    0.0
  };

  const double local_y[4] = {
    0.0,
    0.0,
    height * resolution,
    height * resolution
  };

  const double yaw =
    yawFromQuaternion(grid.info.origin.orientation);

  const double c = std::cos(yaw);
  const double s = std::sin(yaw);

  for (int i = 0; i < 4; ++i) {
    const double wx =
      grid.info.origin.position.x +
      c * local_x[i] -
      s * local_y[i];

    const double wy =
      grid.info.origin.position.y +
      s * local_x[i] +
      c * local_y[i];

    *min_x = std::min(*min_x, wx);
    *min_y = std::min(*min_y, wy);
    *max_x = std::max(*max_x, wx);
    *max_y = std::max(*max_y, wy);
  }
}

void YoloCostmapLayer::updateBounds(
  double /*robot_x*/,
  double /*robot_y*/,
  double /*robot_yaw*/,
  double * min_x,
  double * min_y,
  double * max_x,
  double * max_y)
{
  if (!enabled_) {
    current_ = true;
    return;
  }

  nav_msgs::msg::OccupancyGrid::SharedPtr occupancy;
  nav_msgs::msg::OccupancyGrid::SharedPtr costmap;
  bool have_previous_bounds = false;
  double previous_min_x = 0.0;
  double previous_min_y = 0.0;
  double previous_max_x = 0.0;
  double previous_max_y = 0.0;

  {
    std::lock_guard<std::mutex> lock(data_mutex_);

    // Start each Nav2 update with no active snapshot. updateCosts() must only
    // consume a pair that was validated and latched by this updateBounds() call.
    cycle_occupancy_.reset();
    cycle_costmap_.reset();

    have_previous_bounds = have_previous_bounds_;
    previous_min_x = previous_min_x_;
    previous_min_y = previous_min_y_;
    previous_max_x = previous_max_x_;
    previous_max_y = previous_max_y_;

    if (have_previous_bounds) {
      *min_x = std::min(*min_x, previous_min_x);
      *min_y = std::min(*min_y, previous_min_y);
      *max_x = std::max(*max_x, previous_max_x);
      *max_y = std::max(*max_y, previous_max_y);
    }

    if (latest_occupancy_ && latest_costmap_) {
      const double pair_age = (clock_->now() - last_pair_time_).seconds();
      // Keep the newest matched road result latched unless a positive timeout
      // was explicitly requested. QoS depth one prevents a backlog, so this
      // never walks through stale queued frames; it merely avoids a blinking
      // costmap during gaps in perception output.
      if (observation_timeout_ <= 0.0 ||
        (pair_age >= 0.0 && pair_age <= observation_timeout_)) {
        occupancy = latest_occupancy_;
        costmap = latest_costmap_;
        cycle_occupancy_ = occupancy;
        cycle_costmap_ = costmap;
        cycle_pair_time_ = last_pair_time_;
      } else {
        // This cycle includes the previous bounds above, so they will be reset.
        // Forget them after that one clearing cycle to avoid repeatedly dirtying it.
        have_previous_bounds_ = false;
      }
    } else {
      // If there is no usable pair, this cycle still clears the old footprint once.
      have_previous_bounds_ = false;
    }
  }

  if (!occupancy || !costmap) {
    current_ = false;
    return;
  }

  if (!sourceDataValid(*occupancy, *costmap)) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    cycle_occupancy_.reset();
    cycle_costmap_.reset();
    have_previous_bounds_ = false;
    current_ = false;
    return;
  }

  // Compute this frame's world-space AABB separately. Keeping the prior AABB
  // in the aggregate bounds lets the layered costmap clear old cells that have
  // moved out of the rolling base_link grid before the inflation layer recomputes.
  double grid_min_x = std::numeric_limits<double>::infinity();
  double grid_min_y = std::numeric_limits<double>::infinity();
  double grid_max_x = -std::numeric_limits<double>::infinity();
  double grid_max_y = -std::numeric_limits<double>::infinity();

  if (occupancy->header.frame_id == global_frame_) {
    expandBoundsWithGrid(
      *occupancy, &grid_min_x, &grid_min_y, &grid_max_x, &grid_max_y);
  } else {
    geometry_msgs::msg::TransformStamped source_to_global;
    try {
      source_to_global = tf_->lookupTransform(
        global_frame_,
        occupancy->header.frame_id,
        rclcpp::Time(occupancy->header.stamp),
        tf2::durationFromSec(kTfLookupTimeoutSec));
    } catch (const tf2::TransformException & ex) {
      auto node = node_.lock();
      if (node) {
        RCLCPP_WARN_THROTTLE(
          node->get_logger(),
          *clock_,
          2000,
          "YoloCostmapLayer: TF lookup failed for bounds %s <- %s: %s",
          global_frame_.c_str(), occupancy->header.frame_id.c_str(), ex.what());
      }
      std::lock_guard<std::mutex> lock(data_mutex_);
      cycle_occupancy_.reset();
      cycle_costmap_.reset();
      have_previous_bounds_ = false;
      current_ = false;
      return;
    }

    const int width = static_cast<int>(occupancy->info.width);
    const int height = static_cast<int>(occupancy->info.height);
    const double resolution = occupancy->info.resolution;
    const double local_x[4] = {
      0.0, width * resolution, width * resolution, 0.0};
    const double local_y[4] = {
      0.0, 0.0, height * resolution, height * resolution};
    const double yaw = yawFromQuaternion(occupancy->info.origin.orientation);
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);

    for (int i = 0; i < 4; ++i) {
      const double source_x = occupancy->info.origin.position.x +
        c * local_x[i] - s * local_y[i];
      const double source_y = occupancy->info.origin.position.y +
        s * local_x[i] + c * local_y[i];
      double global_x;
      double global_y;
      double global_z;
      if (!transformPoint(
          source_to_global, source_x, source_y,
          occupancy->info.origin.position.z, global_x, global_y, global_z))
      {
        std::lock_guard<std::mutex> lock(data_mutex_);
        cycle_occupancy_.reset();
        cycle_costmap_.reset();
        have_previous_bounds_ = false;
        current_ = false;
        return;
      }
      grid_min_x = std::min(grid_min_x, global_x);
      grid_min_y = std::min(grid_min_y, global_y);
      grid_max_x = std::max(grid_max_x, global_x);
      grid_max_y = std::max(grid_max_y, global_y);
    }
  }

  *min_x = std::min(*min_x, grid_min_x);
  *min_y = std::min(*min_y, grid_min_y);
  *max_x = std::max(*max_x, grid_max_x);
  *max_y = std::max(*max_y, grid_max_y);

  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    previous_min_x_ = grid_min_x;
    previous_min_y_ = grid_min_y;
    previous_max_x_ = grid_max_x;
    previous_max_y_ = grid_max_y;
    have_previous_bounds_ = true;
  }

  current_ = true;
}

void YoloCostmapLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid,
  int min_i,
  int min_j,
  int max_i,
  int max_j)
{
  if (!enabled_) {
    return;
  }

  nav_msgs::msg::OccupancyGrid::SharedPtr occupancy;
  nav_msgs::msg::OccupancyGrid::SharedPtr costmap;
  rclcpp::Time cycle_pair_time;

  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    occupancy = cycle_occupancy_;
    costmap = cycle_costmap_;
    cycle_pair_time = cycle_pair_time_;
  }

  if (!occupancy || !costmap) {
    return;
  }

  const double cycle_age = (clock_->now() - cycle_pair_time).seconds();
  if (observation_timeout_ > 0.0 &&
    (cycle_age < 0.0 || cycle_age > observation_timeout_)) {
    current_ = false;
    return;
  }

  if (!sourceDataValid(*occupancy, *costmap)) {
    return;
  }

  /*
   * We have already established that the occupancy grid and the
   * generated YOLO costmap use the same geometry and frame.
   *
   * The grid frame is normally base_link.
   *
   * We therefore perform ONE TF lookup and transform each Nav2
   * master-cell center:
   *
   *        map -> base_link
   *
   * before looking up the corresponding YOLO source cell.
   */
  geometry_msgs::msg::TransformStamped global_to_source;

  if (occupancy->header.frame_id != global_frame_) {
    try {
      global_to_source =
        tf_->lookupTransform(
          occupancy->header.frame_id,
          global_frame_,
          rclcpp::Time(occupancy->header.stamp),
          tf2::durationFromSec(kTfLookupTimeoutSec));
    } catch (const tf2::TransformException & ex) {
      auto node = node_.lock();

      if (node) {
        RCLCPP_WARN_THROTTLE(
          node->get_logger(),
          *clock_,
          5000,
          "YoloCostmapLayer: TF lookup failed for costs "
          "%s <- %s: %s",
          occupancy->header.frame_id.c_str(),
          global_frame_.c_str(),
          ex.what());
      }

      current_ = false;
      return;
    }
  }

  std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> guard(
    *master_grid.getMutex());

  const int start_i = std::max(0, min_i);
  const int start_j = std::max(0, min_j);

  const int end_i = std::min(
    max_i,
    static_cast<int>(master_grid.getSizeInCellsX()));

  const int end_j = std::min(
    max_j,
    static_cast<int>(master_grid.getSizeInCellsY()));

  for (int my = start_j; my < end_j; ++my) {
    for (int mx = start_i; mx < end_i; ++mx) {

      /*
       * Get the center of this Nav2 master cell in map.
       */
      double global_x;
      double global_y;

      master_grid.mapToWorld(
        static_cast<unsigned int>(mx),
        static_cast<unsigned int>(my),
        global_x,
        global_y);

      /*
       * Convert map -> YOLO source frame.
       *
       * If the source is already map, avoid the TF operation.
       */
      double source_x = global_x;
      double source_y = global_y;
      double source_z = 0.0;

      if (occupancy->header.frame_id != global_frame_) {
        if (!transformPoint(
            global_to_source,
            global_x,
            global_y,
            0.0,
            source_x,
            source_y,
            source_z))
        {
          continue;
        }
      }

      /*
       * Find the corresponding YOLO grid cell.
       */
      int sx;
      int sy;

      if (!worldToGridCell(
          *occupancy,
          source_x,
          source_y,
          sx,
          sy))
      {
        continue;
      }

      const std::size_t index =
        static_cast<std::size_t>(sy) *
        occupancy->info.width +
        static_cast<std::size_t>(sx);

      /*
       * The occupancy grid contains sampled road pixels (0) and unknown
       * background (-1). Positive values from older unprojection publishers
       * are merely candidate background projections and must not be made
       * lethal indiscriminately. road_costmap has already selected the two
       * lateral side walls: its value 100 outside known road is the explicit
       * side-wall mark. Only those selected side cells become lethal.
       */
      const int occupancy_value = static_cast<int>(occupancy->data[index]);
      const int raw_cost = static_cast<int>(costmap->data[index]);
      unsigned char yolo_cost;

      if (occupancy_value == 0) {
        // Known road: use its graded, inward-only side-boundary cost.
        if (raw_cost < 0) {
          continue;
        }
        yolo_cost = static_cast<unsigned char>(std::clamp(raw_cost, 0, 100));
      } else {
        // Unknown/non-road input is ignored unless road_costmap explicitly
        // marked this cell as part of a lateral side wall. End caps and all
        // other background projections remain non-lethal.
        if (raw_cost < 100) {
          continue;
        }
        yolo_cost = nav2_costmap_2d::LETHAL_OBSTACLE;
      }

      const unsigned char master_cost =
        master_grid.getCost(
          static_cast<unsigned int>(mx),
          static_cast<unsigned int>(my));

      unsigned char final_cost;

      if (master_cost ==
          nav2_costmap_2d::NO_INFORMATION)
      {
        /*
         * Important for a rolling global costmap:
         *
         * if the master is unknown but YOLO explicitly says
         * "road", let YOLO establish that cell as traversable.
         */
        final_cost = yolo_cost;
      } else {
        /*
         * Never reduce a safety cost already supplied by
         * semantic segmentation, inflation, obstacle layers, etc.
         */
        final_cost =
          std::max(master_cost, yolo_cost);
      }

      master_grid.setCost(
        static_cast<unsigned int>(mx),
        static_cast<unsigned int>(my),
        final_cost);
    }
  }

  current_ = true;
}

void YoloCostmapLayer::reset()
{
  std::lock_guard<std::mutex> lock(data_mutex_);

  latest_occupancy_.reset();
  latest_costmap_.reset();
  pending_occupancy_.reset();
  pending_costmap_.reset();
  cycle_occupancy_.reset();
  cycle_costmap_.reset();
  have_previous_bounds_ = false;

  current_ = false;
}

bool YoloCostmapLayer::isClearable()
{
  return false;
}

void YoloCostmapLayer::activate()
{
  // Regular ROS subscriptions remain active.
}

void YoloCostmapLayer::deactivate()
{
  // Regular ROS subscriptions remain active.
}

}  // namespace yolo_plugin

PLUGINLIB_EXPORT_CLASS(
  yolo_plugin::YoloCostmapLayer,
  nav2_costmap_2d::Layer)
