#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "behaviortree_cpp_v3/condition_node.h"
#include "behaviortree_cpp_v3/bt_factory.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/rclcpp.hpp"

namespace vasco_bt_plugins
{

using SteadyClock = std::chrono::steady_clock;

class RoadMaskMonitor
{
public:
  RoadMaskMonitor(
    const rclcpp::Node::SharedPtr & node,
    const std::string & topic)
  : topic_(topic)
  {
    const std::string monitor_name =
      std::string(node->get_name()) + "_road_mask_monitor";
    rclcpp::NodeOptions node_options;
    node_options.use_global_arguments(false);
    monitor_node_ = std::make_shared<rclcpp::Node>(monitor_name, node_options);
    executor_ =
      std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    subscription_ = monitor_node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
      topic_,
      rclcpp::QoS(10),
      [this](const nav_msgs::msg::OccupancyGrid::SharedPtr message) {
        receive(message);
      });
    executor_->add_node(monitor_node_);
    executor_thread_ = std::thread([executor = executor_]() {
        executor->spin();
      });
  }

  ~RoadMaskMonitor()
  {
    executor_->cancel();
    if (executor_thread_.joinable()) {
      executor_thread_.join();
    }
  }

  const std::string & topic() const
  {
    return topic_;
  }

  void beginGoal(const std::string & goal_key)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (goal_active_ && goal_key_ == goal_key) {
      return;
    }

    goal_key_ = goal_key;
    goal_started_ = SteadyClock::now();
    last_goal_message_.reset();
    goal_active_ = true;
    spin_claimed_ = false;
  }

  bool isFresh(const std::chrono::duration<double> & stale_timeout) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!goal_active_) {
      return false;
    }

    const auto now = SteadyClock::now();
    const auto last_message = last_goal_message_.value_or(goal_started_);
    return now - last_message < stale_timeout;
  }

  bool claimSpinIfStale(const std::chrono::duration<double> & stale_timeout)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!goal_active_ || spin_claimed_) {
      return false;
    }

    const auto now = SteadyClock::now();
    const auto last_message = last_goal_message_.value_or(goal_started_);
    if (now - last_message < stale_timeout) {
      return false;
    }

    spin_claimed_ = true;
    return true;
  }

private:
  void receive(const nav_msgs::msg::OccupancyGrid::SharedPtr & message)
  {
    if (!message) {
      return;
    }

    const auto stamp = std::make_pair(
      message->header.stamp.sec,
      message->header.stamp.nanosec);

    std::lock_guard<std::mutex> lock(mutex_);
    if (have_source_stamp_ && stamp <= last_source_stamp_) {
      return;
    }

    last_source_stamp_ = stamp;
    have_source_stamp_ = true;
    if (goal_active_) {
      last_goal_message_ = SteadyClock::now();
      spin_claimed_ = false;
    }
  }

  const std::string topic_;
  rclcpp::Node::SharedPtr monitor_node_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr executor_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr subscription_;
  std::thread executor_thread_;
  mutable std::mutex mutex_;
  std::pair<std::int32_t, std::uint32_t> last_source_stamp_{0, 0};
  SteadyClock::time_point goal_started_{};
  std::optional<SteadyClock::time_point> last_goal_message_;
  std::string goal_key_;
  bool have_source_stamp_{false};
  bool goal_active_{false};
  bool spin_claimed_{false};
};

std::shared_ptr<RoadMaskMonitor> getMonitor(
  const BT::NodeConfiguration & config,
  const rclcpp::Node::SharedPtr & node,
  const std::string & topic)
{
  constexpr char kMonitorKey[] = "vasco_road_mask_monitor";
  std::shared_ptr<RoadMaskMonitor> monitor;
  if (config.blackboard->get(kMonitorKey, monitor)) {
    if (monitor->topic() != topic) {
      throw std::runtime_error(
              "Road mask BT conditions must use the same occupancy-grid topic");
    }
    return monitor;
  }

  monitor = std::make_shared<RoadMaskMonitor>(node, topic);
  config.blackboard->set(kMonitorKey, monitor);
  return monitor;
}

std::string makeGoalKey(const geometry_msgs::msg::PoseStamped & goal)
{
  std::ostringstream key;
  key << goal.header.frame_id << ':' << goal.header.stamp.sec << ':'
      << goal.header.stamp.nanosec << std::setprecision(17) << ':'
      << goal.pose.position.x << ':' << goal.pose.position.y << ':'
      << goal.pose.position.z << ':' << goal.pose.orientation.x << ':'
      << goal.pose.orientation.y << ':' << goal.pose.orientation.z << ':'
      << goal.pose.orientation.w;
  return key.str();
}

std::string makeGoalKey(
  const std::vector<geometry_msgs::msg::PoseStamped> & goals)
{
  if (goals.empty()) {
    return "empty-goals";
  }
  return makeGoalKey(goals.back());
}

std::chrono::duration<double> getTimeout(const BT::TreeNode & node)
{
  const auto timeout = node.getInput<double>("stale_timeout");
  if (!timeout || !std::isfinite(timeout.value()) || timeout.value() <= 0.0) {
    throw std::runtime_error(
            "Road mask stale_timeout must be a finite positive number");
  }
  return std::chrono::duration<double>(timeout.value());
}

class RoadMaskFreshCondition : public BT::ConditionNode
{
public:
  RoadMaskFreshCondition(
    const std::string & name,
    const BT::NodeConfiguration & config)
  : BT::ConditionNode(name, config)
  {
    node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
    const auto topic = getInput<std::string>("topic");
    if (!topic || topic.value().empty()) {
      throw std::runtime_error("RoadMaskFresh requires a non-empty topic");
    }
    monitor_ = getMonitor(config, node_, topic.value());
    stale_timeout_ = getTimeout(*this);
  }

  BT::NodeStatus tick() override
  {
    std::string goal_key;
    geometry_msgs::msg::PoseStamped goal;
    std::vector<geometry_msgs::msg::PoseStamped> goals;
    if (getInput("goal", goal)) {
      goal_key = makeGoalKey(goal);
    } else if (getInput("goals", goals)) {
      goal_key = makeGoalKey(goals);
    } else {
      throw std::runtime_error(
              "RoadMaskFresh requires either a goal or goals blackboard port");
    }

    monitor_->beginGoal(goal_key);
    return monitor_->isFresh(stale_timeout_) ?
           BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::string>("topic"),
      BT::InputPort<double>("stale_timeout"),
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
      BT::InputPort<std::vector<geometry_msgs::msg::PoseStamped>>("goals")
    };
  }

private:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<RoadMaskMonitor> monitor_;
  std::chrono::duration<double> stale_timeout_{0.0};
};

class RoadMaskFailureSpinAllowedCondition : public BT::ConditionNode
{
public:
  RoadMaskFailureSpinAllowedCondition(
    const std::string & name,
    const BT::NodeConfiguration & config)
  : BT::ConditionNode(name, config)
  {
    node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
    const auto topic = getInput<std::string>("topic");
    if (!topic || topic.value().empty()) {
      throw std::runtime_error(
              "RoadMaskFailureSpinAllowed requires a non-empty topic");
    }
    monitor_ = getMonitor(config, node_, topic.value());
    stale_timeout_ = getTimeout(*this);
  }

  BT::NodeStatus tick() override
  {
    if (!monitor_->claimSpinIfStale(stale_timeout_)) {
      return BT::NodeStatus::FAILURE;
    }
    RCLCPP_WARN(
      node_->get_logger(),
      "Road mask is stale during this navigation goal; allowing one spin recovery");
    return BT::NodeStatus::SUCCESS;
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::string>("topic"),
      BT::InputPort<double>("stale_timeout")
    };
  }

private:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<RoadMaskMonitor> monitor_;
  std::chrono::duration<double> stale_timeout_{0.0};
};

}  // namespace vasco_bt_plugins

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<vasco_bt_plugins::RoadMaskFreshCondition>(
    "RoadMaskFresh");
  factory.registerNodeType<vasco_bt_plugins::RoadMaskFailureSpinAllowedCondition>(
    "RoadMaskFailureSpinAllowed");
}
