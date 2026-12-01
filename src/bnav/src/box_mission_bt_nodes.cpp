#include <cmath>
#include <condition_variable>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "behaviortree_cpp/bt_factory.h"
#include "geometry_msgs/msg/pose_array.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_behavior_tree/bt_service_node.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/create_subscription.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/utils.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace
{

class SelectBox : public BT::SyncActionNode
{
public:
  SelectBox(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::SyncActionNode(name, conf)
  {
    node_ = conf.blackboard->get<nav2::LifecycleNode::SharedPtr>("node");
    sub_node_ = rclcpp::Node::make_shared("box_selector");
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(sub_node_->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    boxes_sub_ = sub_node_->create_subscription<geometry_msgs::msg::PoseArray>(
      "/aruco/boxes", rclcpp::QoS(10),
      [this](const geometry_msgs::msg::PoseArray::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        boxes_ = *msg;
        boxes_cv_.notify_all();
      });
    sub_executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    sub_executor_->add_node(sub_node_);
    sub_thread_ = std::thread([this]() {sub_executor_->spin();});
  }

  ~SelectBox() override
  {
    sub_executor_->cancel();
    if (sub_thread_.joinable()) {
      sub_thread_.join();
    }
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("approach_offset", 0.225, "touch distance from box centre"),
      BT::InputPort<double>("pre_grasp_distance", 0.10, "stand-off before touch"),
      BT::InputPort<std::string>("map_frame", "map", "navigation frame"),
      BT::InputPort<std::string>("table_frame", "table", "table frame"),
      BT::InputPort<double>("table_center_x", 1.5, "table centre x"),
      BT::InputPort<double>("table_center_y", 1.0, "table centre y"),
      BT::InputPort<double>("attempt_tolerance", 0.08, "same-box tolerance"),
      BT::InputPort<std::string>("box_long_axis", "x", "box long axis in tag frame"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("approach"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("touch"),
    };
  }

  BT::NodeStatus tick() override
  {
    geometry_msgs::msg::PoseArray boxes;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      boxes_cv_.wait_for(
        lock, std::chrono::seconds(2),
        [this]() {return !boxes_.poses.empty();});
      boxes = boxes_;
    }
    if (boxes.poses.empty()) {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 2000, "No /aruco/boxes received");
      return BT::NodeStatus::FAILURE;
    }

    double offset, pre_distance, cx, cy, tolerance;
    std::string map_frame, table_frame, long_axis;
    getInput("approach_offset", offset);
    getInput("pre_grasp_distance", pre_distance);
    getInput("map_frame", map_frame);
    getInput("table_frame", table_frame);
    getInput("table_center_x", cx);
    getInput("table_center_y", cy);
    getInput("attempt_tolerance", tolerance);
    getInput("box_long_axis", long_axis);

    geometry_msgs::msg::PoseStamped center_table;
    center_table.header.frame_id = table_frame;
    center_table.pose.position.x = cx;
    center_table.pose.position.y = cy;
    center_table.pose.orientation.w = 1.0;

    geometry_msgs::msg::PoseStamped center_map;
    bool transformed = false;
    for (int attempt = 0; attempt < 50 && rclcpp::ok(); ++attempt) {
      try {
        tf_buffer_->transform(center_table, center_map, map_frame);
        transformed = true;
        break;
      } catch (const tf2::TransformException &) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
    }
    if (!transformed) {
      RCLCPP_WARN(
        node_->get_logger(), "Cannot transform %s -> %s (is ArUco calibrated?)",
        table_frame.c_str(), map_frame.c_str());
      return BT::NodeStatus::FAILURE;
    }

    const std::string source_frame =
      boxes.header.frame_id.empty() ? map_frame : boxes.header.frame_id;

    for (const auto & box : boxes.poses) {
      geometry_msgs::msg::PoseStamped box_map;
      box_map.header.frame_id = source_frame;
      box_map.pose = box;
      if (source_frame != map_frame) {
        try {
          box_map = tf_buffer_->transform(box_map, map_frame);
        } catch (const tf2::TransformException &) {
          continue;
        }
      }

      bool attempted = false;
      for (const auto & p : attempted_) {
        if (std::hypot(box_map.pose.position.x - p.first,
            box_map.pose.position.y - p.second) < tolerance)
        {
          attempted = true;
          break;
        }
      }
      if (attempted) {
        continue;
      }

      // The box long axis is local x.  Pick the long side facing the
      // table centre, then put the robot in front of that side.
      const double box_yaw = tf2::getYaw(box_map.pose.orientation);
      double ux = std::cos(box_yaw);
      double uy = std::sin(box_yaw);
      if (long_axis == "y") {
        ux = -std::sin(box_yaw);
        uy = std::cos(box_yaw);
      }
      double nx = -uy;
      double ny = ux;
      double side = (center_map.pose.position.x - box_map.pose.position.x) * nx +
        (center_map.pose.position.y - box_map.pose.position.y) * ny;
      if (side < 0.0) {
        nx = -nx;
        ny = -ny;
      }

      geometry_msgs::msg::PoseStamped touch;
      touch.header = box_map.header;
      touch.pose.position.x = box_map.pose.position.x + offset * nx;
      touch.pose.position.y = box_map.pose.position.y + offset * ny;
      const double yaw = std::atan2(
        box_map.pose.position.y - touch.pose.position.y,
        box_map.pose.position.x - touch.pose.position.x);
      touch.pose.orientation.z = std::sin(yaw / 2.0);
      touch.pose.orientation.w = std::cos(yaw / 2.0);

      geometry_msgs::msg::PoseStamped approach = touch;
      approach.pose.position.x += pre_distance * nx;
      approach.pose.position.y += pre_distance * ny;

      attempted_.emplace_back(box_map.pose.position.x, box_map.pose.position.y);
      RCLCPP_INFO(
        node_->get_logger(),
        "Selected box at %.3f, %.3f; pre-grasp %.3f, %.3f; touch %.3f, %.3f",
        box_map.pose.position.x, box_map.pose.position.y,
        approach.pose.position.x, approach.pose.position.y,
        touch.pose.position.x, touch.pose.position.y);
      setOutput("approach", approach);
      setOutput("touch", touch);
      return BT::NodeStatus::SUCCESS;
    }

    RCLCPP_WARN(node_->get_logger(), "All detected boxes have been attempted");
    return BT::NodeStatus::FAILURE;
  }

private:
  nav2::LifecycleNode::SharedPtr node_;
  rclcpp::Node::SharedPtr sub_node_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::shared_ptr<rclcpp::Subscription<geometry_msgs::msg::PoseArray>> boxes_sub_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> sub_executor_;
  std::thread sub_thread_;
  std::mutex mutex_;
  std::condition_variable boxes_cv_;
  geometry_msgs::msg::PoseArray boxes_;
  std::vector<std::pair<double, double>> attempted_;
};

class SelectDrop : public BT::SyncActionNode
{
public:
  SelectDrop(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::SyncActionNode(name, conf) {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("drop_x", 1.5, "deposit x"),
      BT::InputPort<double>("drop_y", 1.0, "deposit y"),
      BT::InputPort<double>("drop_yaw", 0.0, "deposit yaw"),
      BT::InputPort<std::string>("drop_frame", "table", "deposit frame"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("drop"),
    };
  }

  BT::NodeStatus tick() override
  {
    double x, y, yaw;
    std::string frame;
    getInput("drop_x", x);
    getInput("drop_y", y);
    getInput("drop_yaw", yaw);
    getInput("drop_frame", frame);

    geometry_msgs::msg::PoseStamped drop;
    drop.header.frame_id = frame;
    drop.pose.position.x = x;
    drop.pose.position.y = y;
    drop.pose.orientation.z = std::sin(yaw / 2.0);
    drop.pose.orientation.w = std::cos(yaw / 2.0);
    setOutput("drop", drop);
    return BT::NodeStatus::SUCCESS;
  }
};

class Grab : public nav2_behavior_tree::BtServiceNode<std_srvs::srv::SetBool>
{
public:
  Grab(const std::string & name, const BT::NodeConfiguration & conf)
  : BtServiceNode(name, conf, "/vacuum/front") {}

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts({BT::InputPort<bool>("enable", "vacuum on/off")});
  }

  void on_tick() override
  {
    bool enable = false;
    getInput("enable", enable);
    request_->data = enable;
  }

  BT::NodeStatus on_completion(std::shared_ptr<std_srvs::srv::SetBool::Response> response)
  override
  {
    if (!response->success) {
      RCLCPP_WARN(node_->get_logger(), "Vacuum request failed: %s", response->message.c_str());
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::SUCCESS;
  }
};

}  // namespace

extern "C" __attribute__((visibility("default")))
void BT_RegisterNodesFromPlugin(BT::BehaviorTreeFactory & factory)
{
  factory.registerNodeType<SelectBox>("SelectBox");
  factory.registerNodeType<SelectDrop>("SelectDrop");
  factory.registerNodeType<Grab>("Grab");
}
