#include "yolo_plugin/yolo_costmap_layer.hpp"

#include <algorithm>
#include <builtin_interfaces/msg/time.hpp>
#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <sstream>
#include <utility>
#include <vector>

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

void recordLayerTiming(
  const std::string & metric,
  const std::chrono::steady_clock::duration & duration,
  const rclcpp::Logger & logger)
{
  using Clock = std::chrono::steady_clock;
  static std::mutex stats_mutex;
  static std::map<std::string, std::vector<double>> samples;
  static auto last_report = Clock::now();

  std::ostringstream report;
  {
    std::lock_guard<std::mutex> lock(stats_mutex);
    samples[metric].push_back(
      std::chrono::duration<double, std::milli>(duration).count());

    const auto now = Clock::now();
    if (now - last_report < std::chrono::seconds(5)) {
      return;
    }

    for (auto & entry : samples) {
      auto values = std::move(entry.second);
      std::sort(values.begin(), values.end());
      if (values.empty()) {
        continue;
      }
      const auto percentile = [&values](const double p) {
          const auto index = static_cast<std::size_t>(
            std::ceil(p * static_cast<double>(values.size()))) - 1U;
          return values[std::min(index, values.size() - 1U)];
        };
      const double median = values.size() % 2U == 0U ?
        (values[values.size() / 2U - 1U] + values[values.size() / 2U]) / 2.0 :
        values[values.size() / 2U];
      report << " " << entry.first << "{n=" << values.size()
             << ",median=" << median << "ms,p95=" << percentile(0.95)
             << "ms,p99=" << percentile(0.99) << "ms,max="
             << values.back() << "ms}";
      entry.second.clear();
    }
    last_report = now;
  }

  RCLCPP_INFO(logger, "YOLO_LAYER_TIMING%s", report.str().c_str());
}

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

YoloCostmapLayer::~YoloCostmapLayer()
{
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    stop_transform_worker_ = true;
  }
  transform_condition_.notify_all();
  if (transform_worker_.joinable()) {
    transform_worker_.join();
  }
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

  if (!transform_worker_.joinable()) {
    transform_worker_ = std::thread(&YoloCostmapLayer::transformWorker, this);
  }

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
  ++latest_pair_generation_;
  transform_request_generation_ = latest_pair_generation_;
  transform_cache_generation_ = 0;
  have_cached_transform_ = false;
  transform_condition_.notify_one();
  // Keep the acquisition time, not the receipt time.  Treating a delayed
  // inference result as new when it arrives makes the road band visibly trail
  // the vehicle while it is moving.
  last_pair_time_ = rclcpp::Time(
    pending_occupancy_->header.stamp, clock_->get_clock_type());
  pending_occupancy_.reset();
  pending_costmap_.reset();
}

void YoloCostmapLayer::transformWorker()
{
  while (true) {
    nav_msgs::msg::OccupancyGrid::SharedPtr occupancy;
    nav_msgs::msg::OccupancyGrid::SharedPtr costmap;
    rclcpp::Time pair_time;
    std::uint64_t generation = 0;
    {
      std::unique_lock<std::mutex> lock(data_mutex_);
      transform_condition_.wait(lock, [this]() {
        return stop_transform_worker_ || transform_request_generation_ != 0;
      });
      if (stop_transform_worker_) {
        return;
      }
      generation = transform_request_generation_;
      transform_request_generation_ = 0;
      occupancy = latest_occupancy_;
      costmap = latest_costmap_;
      pair_time = last_pair_time_;
    }

    if (!occupancy || !costmap || occupancy->header.frame_id == global_frame_) {
      continue;
    }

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

      std::unique_lock<std::mutex> lock(data_mutex_);
      if (stop_transform_worker_) {
        return;
      }
      if (latest_pair_generation_ == generation &&
        transform_request_generation_ == 0)
      {
        transform_condition_.wait_for(
          lock, std::chrono::milliseconds(50), [this, generation]() {
            return stop_transform_worker_ || transform_request_generation_ != 0 ||
                   latest_pair_generation_ != generation;
          });
        if (stop_transform_worker_) {
          return;
        }
        if (latest_pair_generation_ == generation &&
          transform_request_generation_ == 0)
        {
          transform_request_generation_ = generation;
        }
      }
      continue;
    }

    std::lock_guard<std::mutex> lock(data_mutex_);
    if (!stop_transform_worker_ && latest_pair_generation_ == generation) {
      cached_source_to_global_ = std::move(source_to_global);
      transform_cache_generation_ = generation;
      have_cached_transform_ = true;
      applied_occupancy_ = std::move(occupancy);
      applied_costmap_ = std::move(costmap);
      applied_source_to_global_ = cached_source_to_global_;
      applied_pair_time_ = pair_time;
    }
  }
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
  geometry_msgs::msg::TransformStamped source_to_global;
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
      const auto now = clock_->now();
      const double pair_age = (now - last_pair_time_).seconds();
      // Keep the newest matched road result latched unless a positive timeout
      // was explicitly requested. QoS depth one prevents a backlog, so this
      // never walks through stale queued frames; it merely avoids a blinking
      // costmap during gaps in perception output.
      if (observation_timeout_ <= 0.0 ||
        (pair_age >= 0.0 && pair_age <= observation_timeout_)) {
        if (latest_occupancy_->header.frame_id == global_frame_) {
          occupancy = latest_occupancy_;
          costmap = latest_costmap_;
          cycle_pair_time_ = last_pair_time_;
        } else if (have_cached_transform_ &&
          transform_cache_generation_ == latest_pair_generation_)
        {
          occupancy = latest_occupancy_;
          costmap = latest_costmap_;
          source_to_global = cached_source_to_global_;
          cycle_pair_time_ = last_pair_time_;
        } else if (applied_occupancy_ && applied_costmap_) {
          // Keep the last TF-resolved pair active while a newer pair is pending.
          const double applied_age = (now - applied_pair_time_).seconds();
          if (observation_timeout_ <= 0.0 ||
            (applied_age >= 0.0 && applied_age <= observation_timeout_))
          {
            occupancy = applied_occupancy_;
            costmap = applied_costmap_;
            source_to_global = applied_source_to_global_;
            cycle_pair_time_ = applied_pair_time_;
          }
        }
        if (occupancy && costmap) {
          cycle_occupancy_ = occupancy;
          cycle_costmap_ = costmap;
        }
      }
    }

    if (!occupancy || !costmap) {
      // This cycle still clears the old footprint once.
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
   * The occupancy and generated YOLO costmap have already been validated
   * to share geometry and frame. Build the map-to-source and source-to-grid
   * transforms once per update, not once per master cell.
   *
   * The previous implementation rebuilt a TF rotation matrix and evaluated
   * sin/cos for the source-grid origin inside the inner cell loop. Those
   * quantities are constant for this complete update cycle.
   */
  const bool source_is_global =
    occupancy->header.frame_id == global_frame_;

  // Map-frame point -> YOLO source-frame point. Identity when frames match.
  double r00 = 1.0;
  double r01 = 0.0;
  double r10 = 0.0;
  double r11 = 1.0;
  double tx = 0.0;
  double ty = 0.0;

  if (!source_is_global) {
    geometry_msgs::msg::TransformStamped global_to_source;

    const auto tf_start = std::chrono::steady_clock::now();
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
        recordLayerTiming(
          "tf_lookup",
          std::chrono::steady_clock::now() - tf_start,
          node->get_logger());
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
    if (auto node = node_.lock()) {
      recordLayerTiming(
        "tf_lookup",
        std::chrono::steady_clock::now() - tf_start,
        node->get_logger());
    }

    const auto & q_msg = global_to_source.transform.rotation;
    const tf2::Quaternion q(
      q_msg.x, q_msg.y, q_msg.z, q_msg.w);
    const tf2::Matrix3x3 rotation(q);

    // Only x/y are needed because the original code transforms z=0.
    r00 = rotation[0][0];
    r01 = rotation[0][1];
    r10 = rotation[1][0];
    r11 = rotation[1][1];

    tx = global_to_source.transform.translation.x;
    ty = global_to_source.transform.translation.y;
  }

  // Source-frame point -> source occupancy-grid local coordinates.
  const double grid_yaw =
    yawFromQuaternion(occupancy->info.origin.orientation);
  const double grid_c = std::cos(grid_yaw);
  const double grid_s = std::sin(grid_yaw);
  const double grid_origin_x = occupancy->info.origin.position.x;
  const double grid_origin_y = occupancy->info.origin.position.y;
  const double inverse_resolution = 1.0 / occupancy->info.resolution;
  const int source_width = static_cast<int>(occupancy->info.width);
  const int source_height = static_cast<int>(occupancy->info.height);

  const auto mutex_wait_start = std::chrono::steady_clock::now();
  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> guard(
    *master_grid.getMutex());
  const auto mutex_hold_start = std::chrono::steady_clock::now();
  if (auto node = node_.lock()) {
    recordLayerTiming(
      "master_costmap_mutex_wait",
      mutex_hold_start - mutex_wait_start,
      node->get_logger());
  }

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
      double global_x;
      double global_y;

      master_grid.mapToWorld(
        static_cast<unsigned int>(mx),
        static_cast<unsigned int>(my),
        global_x,
        global_y);

      // Apply the precomputed map -> source-frame planar transform.
      const double source_x =
        r00 * global_x + r01 * global_y + tx;
      const double source_y =
        r10 * global_x + r11 * global_y + ty;

      // Apply the precomputed inverse occupancy-grid-origin rotation.
      const double dx = source_x - grid_origin_x;
      const double dy = source_y - grid_origin_y;
      const double local_x = grid_c * dx + grid_s * dy;
      const double local_y = -grid_s * dx + grid_c * dy;

      if (local_x < 0.0 || local_y < 0.0) {
        continue;
      }

      const int sx = static_cast<int>(
        std::floor(local_x * inverse_resolution));
      const int sy = static_cast<int>(
        std::floor(local_y * inverse_resolution));

      if (sx < 0 || sy < 0 ||
        sx >= source_width || sy >= source_height)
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
        // Let explicit YOLO road data establish traversable cells in unknown space.
        final_cost = yolo_cost;
      } else {
        // Never reduce a safety cost supplied by another layer.
        final_cost = std::max(master_cost, yolo_cost);
      }

      master_grid.setCost(
        static_cast<unsigned int>(mx),
        static_cast<unsigned int>(my),
        final_cost);
    }
  }

  current_ = true;
  const auto mutex_hold_duration =
    std::chrono::steady_clock::now() - mutex_hold_start;
  guard.unlock();
  if (auto node = node_.lock()) {
    recordLayerTiming(
      "master_costmap_mutex_hold",
      mutex_hold_duration,
      node->get_logger());
  }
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
  applied_occupancy_.reset();
  applied_costmap_.reset();
  applied_source_to_global_ = geometry_msgs::msg::TransformStamped{};
  ++latest_pair_generation_;
  transform_request_generation_ = 0;
  transform_cache_generation_ = 0;
  have_cached_transform_ = false;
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
