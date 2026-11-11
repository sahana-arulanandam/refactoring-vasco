#include "vasco_lidar_obstacle_layer/lidar_obstacle_layer.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <exception>
#include <functional>
#include <stdexcept>
#include <limits>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/exceptions.h"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Vector3.h"
#include "tf2/time.h"
#include "tf2_ros/buffer.h"

namespace
{

constexpr double kDefaultTfTimeoutSec = 0.10;

bool transformPoint(
  const geometry_msgs::msg::TransformStamped & transform,
  double input_x, double input_y, double input_z,
  double & output_x, double & output_y, double & output_z)
{
  const tf2::Quaternion q(
    transform.transform.rotation.x,
    transform.transform.rotation.y,
    transform.transform.rotation.z,
    transform.transform.rotation.w);
  const tf2::Matrix3x3 rotation(q);
  const tf2::Vector3 input(input_x, input_y, input_z);
  const tf2::Vector3 translation(
    transform.transform.translation.x,
    transform.transform.translation.y,
    transform.transform.translation.z);
  const tf2::Vector3 output = rotation * input + translation;
  output_x = output.x();
  output_y = output.y();
  output_z = output.z();
  return std::isfinite(output_x) && std::isfinite(output_y) &&
         std::isfinite(output_z);
}

double yawFromQuaternion(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(
    2.0 * (q.w * q.z + q.x * q.y),
    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

bool worldToGridCell(
  const nav_msgs::msg::OccupancyGrid & grid,
  double wx, double wy, int & mx, int & my)
{
  if (grid.info.resolution <= 0.0 ||
    grid.info.width == 0 || grid.info.height == 0)
  {
    return false;
  }

  const double dx = wx - grid.info.origin.position.x;
  const double dy = wy - grid.info.origin.position.y;
  const double yaw = yawFromQuaternion(grid.info.origin.orientation);
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  const double local_x = c * dx + s * dy;
  const double local_y = -s * dx + c * dy;

  if (local_x < 0.0 || local_y < 0.0) {
    return false;
  }

  mx = static_cast<int>(std::floor(local_x / grid.info.resolution));
  my = static_cast<int>(std::floor(local_y / grid.info.resolution));
  return mx >= 0 && my >= 0 &&
         mx < static_cast<int>(grid.info.width) &&
         my < static_cast<int>(grid.info.height);
}

bool validRoadGrid(const nav_msgs::msg::OccupancyGrid & grid)
{
  const std::size_t expected =
    static_cast<std::size_t>(grid.info.width) * grid.info.height;
  return !grid.header.frame_id.empty() &&
         grid.info.width > 0 && grid.info.height > 0 &&
         std::isfinite(grid.info.resolution) && grid.info.resolution > 0.0 &&
         grid.data.size() == expected;
}

}  // namespace

namespace vasco_lidar_obstacle_layer
{

LidarObstacleLayer::LidarObstacleLayer() = default;

void LidarObstacleLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("LidarObstacleLayer: failed to lock lifecycle node");
  }

  clock_ = node->get_clock();
  global_frame_ = layered_costmap_->getGlobalFrameID();

  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter(
    "pointcloud_topic",
    rclcpp::ParameterValue(std::string("/terrain/non_ground_points")));
  declareParameter(
    "road_mask_topic",
    rclcpp::ParameterValue(std::string("/road_mask/occupancy_grid")));
  declareParameter("observation_timeout", rclcpp::ParameterValue(0.50));
  declareParameter("inflation_radius", rclcpp::ParameterValue(0.35));
  // Keep the soft inflation strictly below VASCO's hard threshold of 90.
  declareParameter("inflation_max_cost", rclcpp::ParameterValue(89));
  declareParameter("inflation_decay", rclcpp::ParameterValue(3.0));
  // Point cloud is already non-ground. These limits reject extreme returns
  // while retaining low obstacles near the ground plane in base_link.
  declareParameter("min_obstacle_height", rclcpp::ParameterValue(-0.10));
  declareParameter("max_obstacle_height", rclcpp::ParameterValue(2.00));
  declareParameter("tf_lookup_timeout", rclcpp::ParameterValue(kDefaultTfTimeoutSec));

  node->get_parameter(name_ + ".enabled", enabled_);
  node->get_parameter(name_ + ".pointcloud_topic", pointcloud_topic_);
  node->get_parameter(name_ + ".road_mask_topic", road_mask_topic_);
  node->get_parameter(name_ + ".observation_timeout", observation_timeout_);
  node->get_parameter(name_ + ".inflation_radius", inflation_radius_);
  node->get_parameter(name_ + ".inflation_max_cost", inflation_max_cost_);
  node->get_parameter(name_ + ".inflation_decay", inflation_decay_);
  node->get_parameter(name_ + ".min_obstacle_height", min_obstacle_height_);
  node->get_parameter(name_ + ".max_obstacle_height", max_obstacle_height_);
  node->get_parameter(name_ + ".tf_lookup_timeout", tf_lookup_timeout_);

  if (!std::isfinite(observation_timeout_) || observation_timeout_ <= 0.0) {
    observation_timeout_ = 0.50;
  }
  if (!std::isfinite(inflation_radius_) || inflation_radius_ < 0.0) {
    inflation_radius_ = 0.35;
  }
  inflation_radius_ = std::clamp(inflation_radius_, 0.0, 2.0);
  // 90+ is lethal to the current VASCO planner, so radial costs are capped at 89.
  inflation_max_cost_ = std::clamp(inflation_max_cost_, 1, 89);
  if (!std::isfinite(inflation_decay_) || inflation_decay_ <= 0.0) {
    inflation_decay_ = 3.0;
  }
  inflation_decay_ = std::clamp(inflation_decay_, 0.1, 20.0);
  if (!std::isfinite(min_obstacle_height_)) {
    min_obstacle_height_ = -0.10;
  }
  if (!std::isfinite(max_obstacle_height_) ||
    max_obstacle_height_ <= min_obstacle_height_)
  {
    max_obstacle_height_ = 2.0;
  }
  if (!std::isfinite(tf_lookup_timeout_) || tf_lookup_timeout_ < 0.0) {
    tf_lookup_timeout_ = kDefaultTfTimeoutSec;
  }
  tf_lookup_timeout_ = std::clamp(tf_lookup_timeout_, 0.0, 0.5);

  cloud_sub_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
    pointcloud_topic_, rclcpp::SensorDataQoS().keep_last(1),
    std::bind(&LidarObstacleLayer::cloudCallback, this, std::placeholders::_1));

  road_mask_sub_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
    road_mask_topic_, rclcpp::QoS(1),
    std::bind(&LidarObstacleLayer::roadMaskCallback, this, std::placeholders::_1));

  current_ = false;

  RCLCPP_INFO(
    node->get_logger(),
    "LidarObstacleLayer initialized: cloud=%s, road_mask=%s, global_frame=%s",
    pointcloud_topic_.c_str(), road_mask_topic_.c_str(), global_frame_.c_str());
  RCLCPP_INFO(
    node->get_logger(),
    "LiDAR obstacle timeout=%.2f s, inflation radius=%.2f m, soft max cost=%d, "
    "decay=%.2f, height=[%.2f, %.2f] m",
    observation_timeout_, inflation_radius_, inflation_max_cost_, inflation_decay_,
    min_obstacle_height_, max_obstacle_height_);
}

void LidarObstacleLayer::cloudCallback(
  const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  if (!msg) {
    return;
  }
  std::lock_guard<std::mutex> lock(data_mutex_);
  if (latest_cloud_ && compareStamps(
      msg->header.stamp, latest_cloud_->header.stamp) <= 0)
  {
    return;
  }
  latest_cloud_ = msg;
  last_cloud_received_ = clock_->now();
}

void LidarObstacleLayer::roadMaskCallback(
  const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  if (!msg) {
    return;
  }
  std::lock_guard<std::mutex> lock(data_mutex_);
  if (latest_road_mask_ && compareStamps(
      msg->header.stamp, latest_road_mask_->header.stamp) <= 0)
  {
    return;
  }
  latest_road_mask_ = msg;
}

int LidarObstacleLayer::compareStamps(
  const builtin_interfaces::msg::Time & a,
  const builtin_interfaces::msg::Time & b)
{
  if (a.sec != b.sec) {
    return a.sec < b.sec ? -1 : 1;
  }
  if (a.nanosec != b.nanosec) {
    return a.nanosec < b.nanosec ? -1 : 1;
  }
  return 0;
}

bool LidarObstacleLayer::isRoadPoint(
  const nav_msgs::msg::OccupancyGrid & road_mask,
  const geometry_msgs::msg::TransformStamped & global_to_road,
  bool road_frame_is_global,
  double global_x,
  double global_y) const
{
  double road_x = global_x;
  double road_y = global_y;
  double road_z = 0.0;
  if (!road_frame_is_global && !transformPoint(
      global_to_road, global_x, global_y, 0.0, road_x, road_y, road_z))
  {
    return false;
  }

  int mx = 0;
  int my = 0;
  if (!worldToGridCell(road_mask, road_x, road_y, mx, my)) {
    return false;
  }

  const std::size_t index =
    static_cast<std::size_t>(my) * road_mask.info.width +
    static_cast<std::size_t>(mx);
  // In this stack, exactly zero denotes a camera-confirmed road cell.
  return road_mask.data[index] == 0;
}

void LidarObstacleLayer::updateBounds(
  double, double, double,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  // Include the last obstacle footprint so the layered costmap resets it
  // before this cycle's road and LiDAR layers are applied.
  if (have_previous_bounds_) {
    *min_x = std::min(*min_x, previous_min_x_);
    *min_y = std::min(*min_y, previous_min_y_);
    *max_x = std::max(*max_x, previous_max_x_);
    *max_y = std::max(*max_y, previous_max_y_);
  }
  have_previous_bounds_ = false;

  if (!enabled_) {
    current_ = true;
    cycle_obstacles_.clear();
    cycle_road_mask_.reset();
    cycle_valid_ = false;
    return;
  }

  sensor_msgs::msg::PointCloud2::SharedPtr cloud;
  nav_msgs::msg::OccupancyGrid::SharedPtr road_mask;
  rclcpp::Time cloud_received(0, 0, clock_->get_clock_type());
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    cloud = latest_cloud_;
    road_mask = latest_road_mask_;
    cloud_received = last_cloud_received_;
  }

  // The old footprint has already been included above; now prepare this cycle.
  cycle_obstacles_.clear();
  cycle_road_mask_.reset();
  cycle_valid_ = false;

  if (!cloud || !road_mask || !validRoadGrid(*road_mask) ||
    cloud->header.frame_id.empty())
  {
    current_ = false;
    return;
  }

  const double received_age = (clock_->now() - cloud_received).seconds();
  if (received_age < 0.0 || received_age > observation_timeout_) {
    current_ = false;
    return;
  }

  geometry_msgs::msg::TransformStamped cloud_to_global;
  geometry_msgs::msg::TransformStamped global_to_road;
  const bool cloud_frame_is_global = cloud->header.frame_id == global_frame_;
  const bool road_frame_is_global = road_mask->header.frame_id == global_frame_;

  try {
    if (!cloud_frame_is_global) {
      cloud_to_global = tf_->lookupTransform(
        global_frame_, cloud->header.frame_id,
        rclcpp::Time(cloud->header.stamp, clock_->get_clock_type()),
        tf2::durationFromSec(tf_lookup_timeout_));
    }
    if (!road_frame_is_global) {
      global_to_road = tf_->lookupTransform(
        road_mask->header.frame_id, global_frame_,
        rclcpp::Time(road_mask->header.stamp, clock_->get_clock_type()),
        tf2::durationFromSec(tf_lookup_timeout_));
    }
  } catch (const tf2::TransformException & ex) {
    auto node = node_.lock();
    if (node) {
      RCLCPP_WARN_THROTTLE(
        node->get_logger(), *clock_, 2000,
        "LidarObstacleLayer: TF lookup failed; cloud=%s road=%s: %s",
        cloud->header.frame_id.c_str(), road_mask->header.frame_id.c_str(), ex.what());
    }
    // Keep the last valid obstacle layer briefly through a transient TF gap.
    // This avoids clearing a known obstacle for one missed transform cycle.
    const double cache_age = (clock_->now() - last_successful_cycle_time_).seconds();
    if (have_cached_cycle_ && cache_age >= 0.0 &&
      cache_age <= observation_timeout_ &&
      received_age >= 0.0 && received_age <= observation_timeout_)
    {
      cycle_obstacles_ = cached_obstacles_;
      cycle_road_mask_ = cached_road_mask_;
      cycle_global_to_road_ = cached_global_to_road_;
      cycle_road_frame_is_global_ = cached_road_frame_is_global_;
      cycle_valid_ = true;
      current_ = false;

      if (!cycle_obstacles_.empty()) {
        const double padding = std::max(inflation_radius_, 0.05);
        double bx0 = std::numeric_limits<double>::infinity();
        double by0 = std::numeric_limits<double>::infinity();
        double bx1 = -std::numeric_limits<double>::infinity();
        double by1 = -std::numeric_limits<double>::infinity();
        for (const auto & p : cycle_obstacles_) {
          bx0 = std::min(bx0, p.x - padding);
          by0 = std::min(by0, p.y - padding);
          bx1 = std::max(bx1, p.x + padding);
          by1 = std::max(by1, p.y + padding);
        }
        *min_x = std::min(*min_x, bx0);
        *min_y = std::min(*min_y, by0);
        *max_x = std::max(*max_x, bx1);
        *max_y = std::max(*max_y, by1);
        previous_min_x_ = bx0;
        previous_min_y_ = by0;
        previous_max_x_ = bx1;
        previous_max_y_ = by1;
        have_previous_bounds_ = true;
      }
    } else {
      current_ = false;
      cached_obstacles_.clear();
      cached_road_mask_.reset();
      have_cached_cycle_ = false;
    }
    return;
  }

  std::vector<unsigned char> seen_road_cells(road_mask->data.size(), 0);
  std::size_t input_points = 0;
  std::size_t height_points = 0;
  std::size_t road_points = 0;

  try {
    sensor_msgs::PointCloud2ConstIterator<float> iter_x(*cloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(*cloud, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iter_z(*cloud, "z");

    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
      ++input_points;
      const double x = static_cast<double>(*iter_x);
      const double y = static_cast<double>(*iter_y);
      const double z = static_cast<double>(*iter_z);
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) ||
        z < min_obstacle_height_ || z > max_obstacle_height_)
      {
        continue;
      }
      ++height_points;

      double gx = x;
      double gy = y;
      double gz = z;
      if (!cloud_frame_is_global && !transformPoint(
          cloud_to_global, x, y, z, gx, gy, gz))
      {
        continue;
      }

      double rx = gx;
      double ry = gy;
      double rz = 0.0;
      if (!road_frame_is_global && !transformPoint(
          global_to_road, gx, gy, 0.0, rx, ry, rz))
      {
        continue;
      }

      int road_mx = 0;
      int road_my = 0;
      if (!worldToGridCell(*road_mask, rx, ry, road_mx, road_my)) {
        continue;
      }
      const std::size_t road_index =
        static_cast<std::size_t>(road_my) * road_mask->info.width +
        static_cast<std::size_t>(road_mx);
      if (road_mask->data[road_index] != 0 || seen_road_cells[road_index]) {
        continue;
      }

      seen_road_cells[road_index] = 1;
      cycle_obstacles_.push_back(ObstaclePoint{gx, gy});
      ++road_points;
    }
  } catch (const std::exception & ex) {
    auto node = node_.lock();
    if (node) {
      RCLCPP_ERROR_THROTTLE(
        node->get_logger(), *clock_, 5000,
        "LidarObstacleLayer: unable to read x/y/z PointCloud2 fields: %s", ex.what());
    }
    cycle_obstacles_.clear();
    current_ = false;
    return;
  }

  cycle_road_mask_ = road_mask;
  cycle_global_to_road_ = global_to_road;
  cycle_road_frame_is_global_ = road_frame_is_global;
  cycle_valid_ = true;
  current_ = true;

  cached_obstacles_ = cycle_obstacles_;
  cached_road_mask_ = cycle_road_mask_;
  cached_global_to_road_ = cycle_global_to_road_;
  cached_road_frame_is_global_ = cycle_road_frame_is_global_;
  have_cached_cycle_ = true;
  last_successful_cycle_time_ = clock_->now();

  if (!cycle_obstacles_.empty()) {
    double new_min_x = std::numeric_limits<double>::infinity();
    double new_min_y = std::numeric_limits<double>::infinity();
    double new_max_x = -std::numeric_limits<double>::infinity();
    double new_max_y = -std::numeric_limits<double>::infinity();

    const double bounds_padding = std::max(inflation_radius_, 0.05);
    for (const auto & point : cycle_obstacles_) {
      new_min_x = std::min(new_min_x, point.x - bounds_padding);
      new_min_y = std::min(new_min_y, point.y - bounds_padding);
      new_max_x = std::max(new_max_x, point.x + bounds_padding);
      new_max_y = std::max(new_max_y, point.y + bounds_padding);
    }

    *min_x = std::min(*min_x, new_min_x);
    *min_y = std::min(*min_y, new_min_y);
    *max_x = std::max(*max_x, new_max_x);
    *max_y = std::max(*max_y, new_max_y);

    previous_min_x_ = new_min_x;
    previous_min_y_ = new_min_y;
    previous_max_x_ = new_max_x;
    previous_max_y_ = new_max_y;
    have_previous_bounds_ = true;
  }

  auto node = node_.lock();
  if (node) {
    RCLCPP_INFO_THROTTLE(
      node->get_logger(), *clock_, 2000,
      "LidarObstacleLayer: cloud points=%zu height-filtered=%zu on-road=%zu",
      input_points, height_points, road_points);
  }
}

unsigned char LidarObstacleLayer::inflationCost(double distance_m) const
{
  if (inflation_radius_ <= 0.0 || distance_m >= inflation_radius_) {
    return 0;
  }
  if (distance_m <= 0.0) {
    return static_cast<unsigned char>(inflation_max_cost_);
  }

  const double ratio = std::clamp(distance_m / inflation_radius_, 0.0, 1.0);
  const double edge = std::exp(-inflation_decay_);
  const double value =
    static_cast<double>(inflation_max_cost_) *
    (std::exp(-inflation_decay_ * ratio) - edge) / (1.0 - edge);

  return static_cast<unsigned char>(std::clamp(
    static_cast<int>(std::lround(value)), 0, inflation_max_cost_));
}

void LidarObstacleLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid,
  int min_i, int min_j, int max_i, int max_j)
{
  if (!enabled_ || !cycle_valid_ || !cycle_road_mask_ ||
    cycle_obstacles_.empty())
  {
    return;
  }

  std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> guard(
    *master_grid.getMutex());

  const int start_i = std::max(0, min_i);
  const int start_j = std::max(0, min_j);
  const int end_i = std::min(
    max_i, static_cast<int>(master_grid.getSizeInCellsX()));
  const int end_j = std::min(
    max_j, static_cast<int>(master_grid.getSizeInCellsY()));

  const double resolution = master_grid.getResolution();
  if (resolution <= 0.0) {
    return;
  }

  const int radius_cells =
    static_cast<int>(std::ceil(inflation_radius_ / resolution));
  // Deduplicate obstacle seeds at master-grid resolution. The input cloud can
  // contain many returns in one cell; inflating each return separately wastes
  // work without changing the resulting grid.
  std::unordered_set<std::uint64_t> visited_seeds;
  visited_seeds.reserve(cycle_obstacles_.size());

  std::size_t marked_cells = 0;
  std::size_t inflated_cells = 0;

  for (const auto & point : cycle_obstacles_) {
    unsigned int seed_mx = 0;
    unsigned int seed_my = 0;
    if (!master_grid.worldToMap(point.x, point.y, seed_mx, seed_my)) {
      continue;
    }

    const std::uint64_t seed_key =
      (static_cast<std::uint64_t>(seed_my) << 32U) |
      static_cast<std::uint64_t>(seed_mx);
    if (!visited_seeds.insert(seed_key).second) {
      continue;
    }

    for (int dy = -radius_cells; dy <= radius_cells; ++dy) {
      for (int dx = -radius_cells; dx <= radius_cells; ++dx) {
        const int mx = static_cast<int>(seed_mx) + dx;
        const int my = static_cast<int>(seed_my) + dy;
        if (mx < start_i || my < start_j || mx >= end_i || my >= end_j) {
          continue;
        }

        double wx = 0.0;
        double wy = 0.0;
        master_grid.mapToWorld(
          static_cast<unsigned int>(mx), static_cast<unsigned int>(my), wx, wy);

        const bool seed_cell =
          static_cast<unsigned int>(mx) == seed_mx &&
          static_cast<unsigned int>(my) == seed_my;
        const double distance = std::hypot(wx - point.x, wy - point.y);
        if (!seed_cell && distance > inflation_radius_ + 1e-9) {
          continue;
        }

        // Inflation is restricted to camera-confirmed road cells. This avoids
        // converting unknown/off-road space into apparently traversable space.
        if (!isRoadPoint(
            *cycle_road_mask_, cycle_global_to_road_,
            cycle_road_frame_is_global_, wx, wy))
        {
          continue;
        }

        unsigned char obstacle_cost = 0;
        if (seed_cell) {
          obstacle_cost = nav2_costmap_2d::LETHAL_OBSTACLE;
        } else {
          obstacle_cost = inflationCost(distance);
        }
        if (obstacle_cost == 0) {
          continue;
        }

        const unsigned char old_cost = master_grid.getCost(
          static_cast<unsigned int>(mx), static_cast<unsigned int>(my));
        const unsigned char new_cost =
          old_cost == nav2_costmap_2d::NO_INFORMATION ?
          obstacle_cost : std::max(old_cost, obstacle_cost);

        master_grid.setCost(
          static_cast<unsigned int>(mx), static_cast<unsigned int>(my), new_cost);
        if (obstacle_cost == nav2_costmap_2d::LETHAL_OBSTACLE) {
          ++marked_cells;
        } else {
          ++inflated_cells;
        }
      }
    }
  }

  auto node = node_.lock();
  if (node) {
    RCLCPP_INFO_THROTTLE(
      node->get_logger(), *clock_, 2000,
      "LidarObstacleLayer: marked lethal cells=%zu, inflated road cells=%zu",
      marked_cells, inflated_cells);
  }
}

void LidarObstacleLayer::reset()
{
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    latest_cloud_.reset();
    last_cloud_received_ = rclcpp::Time(0, 0, clock_->get_clock_type());
  }
  cycle_obstacles_.clear();
  cycle_road_mask_.reset();
  cycle_valid_ = false;
  cached_obstacles_.clear();
  cached_road_mask_.reset();
  have_cached_cycle_ = false;
  have_previous_bounds_ = false;
  current_ = false;
}

bool LidarObstacleLayer::isClearable()
{
  return true;
}

void LidarObstacleLayer::activate()
{
}

void LidarObstacleLayer::deactivate()
{
}

}  // namespace vasco_lidar_obstacle_layer

PLUGINLIB_EXPORT_CLASS(
  vasco_lidar_obstacle_layer::LidarObstacleLayer,
  nav2_costmap_2d::Layer)
