#include <algorithm>
#include <chrono>
#include <cstdint>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "behaviortree_cpp/loggers/abstract_logger.h"

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "bnav/mission_settings.hpp"
#include "nav2_behavior_tree/behavior_tree_engine.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/executors.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using namespace std::chrono_literals;

namespace bnav
{

struct NodeTiming
{
  int completed{0};
  double total_seconds{0.0};
  std::chrono::steady_clock::time_point started;
  bool running{false};
};

class BtTimingLogger : public BT::StatusChangeLogger
{
public:
  BtTimingLogger(BT::TreeNode * root, std::map<std::string, NodeTiming> & stats)
  : BT::StatusChangeLogger(root), stats_(stats) {}

  void callback(
    BT::Duration, const BT::TreeNode & node,
    BT::NodeStatus previous, BT::NodeStatus status) override
  {
    auto & stat = stats_[node.fullPath()];
    if (status == BT::NodeStatus::RUNNING && previous != BT::NodeStatus::RUNNING) {
      stat.started = std::chrono::steady_clock::now();
      stat.running = true;
    } else if (status == BT::NodeStatus::SUCCESS || status == BT::NodeStatus::FAILURE) {
      if (stat.running) {
        stat.total_seconds += std::chrono::duration<double>(
          std::chrono::steady_clock::now() - stat.started).count();
        stat.running = false;
      }
      ++stat.completed;
    }
  }

  void flush() override {}

  void report(const rclcpp::Logger & logger) const
  {
    std::vector<std::pair<std::string, NodeTiming>> ordered(
      stats_.begin(), stats_.end());
    std::sort(
      ordered.begin(), ordered.end(),
      [](const auto & a, const auto & b) {
        return a.second.total_seconds > b.second.total_seconds;
      });
    for (size_t i = 0; i < ordered.size() && i < 12; ++i) {
      const auto & entry = ordered[i];
      const double average = entry.second.completed > 0 ?
        entry.second.total_seconds / entry.second.completed : 0.0;
      RCLCPP_INFO(
        logger, "BT node %s: total=%.2fs avg=%.2fs runs=%d",
        entry.first.c_str(), entry.second.total_seconds, average,
        entry.second.completed);
    }
  }

private:
  std::map<std::string, NodeTiming> & stats_;
};

class MissionRunner
{
public:
  explicit MissionRunner(nav2::LifecycleNode::SharedPtr node)
  : node_(std::move(node)),
    bt_xml_(node_->declare_parameter<std::string>("bt_xml", defaultTreePath())),
    groot_port_(node_->declare_parameter<int>("groot_port", 3003)),
    retry_delay_ms_(node_->declare_parameter<int>("retry_delay_ms", 2000)),
    plugin_libs_(node_->declare_parameter<std::vector<std::string>>(
      "plugin_libs", defaultPluginLibs())),
    repeat_(node_->declare_parameter<bool>("repeat", true)),
    drop_locations_(node_->declare_parameter<std::string>(
      "drop_locations",
      "table;0.25,0.4,0;0.7,0.55,0.785398;0.85,1.0,1.570796;0.25,1.6,0;0.7,1.45,-0.785398")),
    box_policy_(node_->declare_parameter<std::string>("box_policy", ""))
  {
    const auto mission = bnav::load_mission_settings(box_policy_);
    engine_ = std::make_unique<nav2_behavior_tree::BehaviorTreeEngine>(plugin_libs_, node_);

    blackboard_ = BT::Blackboard::create();
    blackboard_->set("node", node_);
    blackboard_->set<std::chrono::milliseconds>("server_timeout", 20s);
    blackboard_->set<std::chrono::milliseconds>("bt_loop_duration", 10ms);
    blackboard_->set<std::chrono::milliseconds>("wait_for_service_timeout", 60000ms);
    blackboard_->set("drop_locations", drop_locations_);
    blackboard_->set("box_policy", box_policy_);
    blackboard_->set<double>("approach_offset", mission.approach_offset);
    blackboard_->set<double>("drop_robot_offset", mission.drop_robot_offset);
    blackboard_->set<int>("drop_count", 0);

    executor_.add_node(node_->get_node_base_interface());
  }

  bool run()
  {
    while (rclcpp::ok()) {
      const auto status = runTreeOnce();

      if (!repeat_) {
        return status == nav2_behavior_tree::BtStatus::SUCCEEDED;
      }

      if (!rclcpp::ok()) {
        break;
      }
      rclcpp::sleep_for(std::chrono::milliseconds(retry_delay_ms_));
    }
    return true;
  }

private:
  nav2_behavior_tree::BtStatus runTreeOnce()
  {
    try {
      auto tree = engine_->createTreeFromFile(bt_xml_, blackboard_);

      engine_->resetGrootMonitor();
      if (groot_port_ > 0) {
        engine_->addGrootMonitoring(&tree, static_cast<uint16_t>(groot_port_));
      }

      BtTimingLogger timing_logger(tree.rootNode(), timing_stats_);
      RCLCPP_INFO(node_->get_logger(), "Running behavior tree: %s", bt_xml_.c_str());
      const auto status = engine_->run(
        &tree,
        [this]() {executor_.spin_some();},
        []() {return !rclcpp::ok();});

      RCLCPP_INFO(
        node_->get_logger(), "Behavior tree finished: %s", statusName(status));
      timing_logger.report(node_->get_logger());
      return status;
    } catch (const std::exception & e) {
      RCLCPP_ERROR(
        node_->get_logger(), "Behavior tree failed: %s", e.what());
      return nav2_behavior_tree::BtStatus::FAILED;
    }
  }

  static std::string defaultTreePath()
  {
    return (ament_index_cpp::get_package_share_path("bnav") / "bt" / "alternate.xml").string();
  }

  static std::vector<std::string> defaultPluginLibs()
  {
    return {
      "nav2_navigate_to_pose_action_bt_node",
      "random_pose_in_square_bt_node",
      "box_mission_bt_nodes",
    };
  }

  static const char * statusName(nav2_behavior_tree::BtStatus status)
  {
    switch (status) {
      case nav2_behavior_tree::BtStatus::SUCCEEDED:
        return "SUCCEEDED";
      case nav2_behavior_tree::BtStatus::FAILED:
        return "FAILED";
      case nav2_behavior_tree::BtStatus::CANCELED:
        return "CANCELED";
    }
    return "UNKNOWN";
  }

  nav2::LifecycleNode::SharedPtr node_;
  std::string bt_xml_;
  int groot_port_;
  int retry_delay_ms_;
  std::vector<std::string> plugin_libs_;
  bool repeat_;
  std::string drop_locations_;
  std::string box_policy_;
  std::unique_ptr<nav2_behavior_tree::BehaviorTreeEngine> engine_;
  std::map<std::string, NodeTiming> timing_stats_;
  BT::Blackboard::Ptr blackboard_;
  rclcpp::executors::SingleThreadedExecutor executor_;
};

}  // namespace bnav

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<nav2::LifecycleNode>("alternate_goals_mission");
  node->configure();
  node->activate();

  auto nav_client =
    rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(
    node, "navigate_to_pose");
  while (rclcpp::ok() && !nav_client->wait_for_action_server(1s)) {
    RCLCPP_INFO(node->get_logger(), "Waiting for navigate_to_pose action server");
  }


  try {
    bnav::MissionRunner runner(node);
    if (!runner.run()) {
      rclcpp::shutdown();
      return 1;
    }
  } catch (const std::exception & e) {
    RCLCPP_FATAL(node->get_logger(), "Mission runner failed to start: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
