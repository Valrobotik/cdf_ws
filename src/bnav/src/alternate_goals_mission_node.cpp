#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "nav2_behavior_tree/behavior_tree_engine.hpp"
#include "nav2_ros_common/service_client.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/executors.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"

using namespace std::chrono_literals;

namespace bnav
{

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
      "table;0.25,0.4,0;0.7,0.55,0.785398;0.85,1.0,1.570796;0.25,1.6,0;0.7,1.45,-0.785398"))
  {
    engine_ = std::make_unique<nav2_behavior_tree::BehaviorTreeEngine>(plugin_libs_, node_);

    blackboard_ = BT::Blackboard::create();
    blackboard_->set("node", node_);
    blackboard_->set<std::chrono::milliseconds>("server_timeout", 20s);
    blackboard_->set<std::chrono::milliseconds>("bt_loop_duration", 10ms);
    blackboard_->set<std::chrono::milliseconds>("wait_for_service_timeout", 5000ms);
    blackboard_->set("drop_locations", drop_locations_);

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

      RCLCPP_INFO(node_->get_logger(), "Running behavior tree: %s", bt_xml_.c_str());
      const auto status = engine_->run(
        &tree,
        [this]() {executor_.spin_some();},
        []() {return !rclcpp::ok();});

      RCLCPP_INFO(
        node_->get_logger(), "Behavior tree finished: %s", statusName(status));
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
  std::unique_ptr<nav2_behavior_tree::BehaviorTreeEngine> engine_;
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

  nav2::ServiceClient<std_srvs::srv::Trigger> active_client(
    "/lifecycle_manager_nav2/is_active", node);
  while (rclcpp::ok()) {
    auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
    std_srvs::srv::Trigger::Response::SharedPtr response;
    try {
      if (active_client.invoke(request, response, 2s) && response->success) {
        break;
      }
    } catch (const std::exception &) {
      // Lifecycle manager is not up yet.
    }
    rclcpp::sleep_for(500ms);
  }

  auto nav_client =
    rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(
    node, "navigate_to_pose");
  while (rclcpp::ok() && !nav_client->wait_for_action_server(1s)) {
    RCLCPP_INFO(node->get_logger(), "Waiting for navigate_to_pose action server");
  }

  // Gazebo loads the vacuum plugin slightly after Nav2. Wait for its service
  // before the first Grab(false) tick so the mission does not abort during
  // startup.
  auto vacuum_client = node->create_client<std_srvs::srv::SetBool>("/vacuum/front");
  while (rclcpp::ok() && !vacuum_client->wait_for_service(1s)) {
    RCLCPP_INFO(node->get_logger(), "Waiting for /vacuum/front service");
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
