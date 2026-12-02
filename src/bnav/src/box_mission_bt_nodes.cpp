#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <chrono>
#include <memory>
#include <mutex>
#include <sstream>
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

struct DropLocation
{
  double x;
  double y;
  double yaw;
};

std::vector<DropLocation> parse_drop_locations(const std::string & spec)
{
  std::vector<DropLocation> locations;
  std::stringstream entries(spec);
  std::string entry;
  while (std::getline(entries, entry, ';')) {
    std::stringstream fields(entry);
    std::string sx, sy, syaw;
    if (!std::getline(fields, sx, ',') || !std::getline(fields, sy, ',')) {
      continue;
    }
    std::getline(fields, syaw, ',');
    try {
      locations.push_back({std::stod(sx), std::stod(sy), syaw.empty() ? 0.0 : std::stod(syaw)});
    } catch (const std::exception &) {
      // Ignore malformed list entries.
    }
  }
  return locations;
}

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
      BT::InputPort<double>("drop_robot_offset", 0.215, "box centre -> robot base distance"),
      BT::InputPort<double>("attempt_tolerance", 0.08, "same-box tolerance"),
      BT::InputPort<std::string>("box_long_axis", "x", "box long axis in tag frame"),
      BT::InputPort<std::string>("drop_locations", "", "deposit locations: x,y,yaw;..."),
      BT::InputPort<std::string>("drop_frame", "table", "deposit frame"),
      BT::InputPort<double>("drop_clearance", 0.25, "deposit exclusion radius"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("approach"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("touch"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("approach_alternate"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("touch_alternate"),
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

    double offset, pre_distance, cx, cy, tolerance, drop_clearance;
    std::string map_frame, table_frame, long_axis, drop_spec, drop_frame;
    getInput("approach_offset", offset);
    getInput("pre_grasp_distance", pre_distance);
    getInput("map_frame", map_frame);
    getInput("table_frame", table_frame);
    getInput("table_center_x", cx);
    getInput("table_center_y", cy);
    getInput("attempt_tolerance", tolerance);
    getInput("box_long_axis", long_axis);
    getInput("drop_locations", drop_spec);
    getInput("drop_frame", drop_frame);
    getInput("drop_clearance", drop_clearance);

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

    std::vector<std::pair<double, double>> drop_points_map;
    for (const auto & drop : parse_drop_locations(drop_spec)) {
      geometry_msgs::msg::PoseStamped drop_table;
      drop_table.header.frame_id = drop_frame;
      drop_table.pose.position.x = drop.x;
      drop_table.pose.position.y = drop.y;
      drop_table.pose.orientation.w = 1.0;
      try {
        const auto drop_map = tf_buffer_->transform(drop_table, map_frame);
        drop_points_map.emplace_back(
          drop_map.pose.position.x, drop_map.pose.position.y);
      } catch (const tf2::TransformException &) {
        // A missing deposit frame must not prevent grasping.
      }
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

      bool at_deposit = false;
      for (const auto & p : drop_points_map) {
        if (std::hypot(box_map.pose.position.x - p.first,
            box_map.pose.position.y - p.second) < drop_clearance)
        {
          at_deposit = true;
          break;
        }
      }
      if (at_deposit) {
        continue;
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

      const auto make_touch = [&](double nx_side, double ny_side) {
          geometry_msgs::msg::PoseStamped touch;
          touch.header = box_map.header;
          touch.pose.position.x = box_map.pose.position.x + offset * nx_side;
          touch.pose.position.y = box_map.pose.position.y + offset * ny_side;
          const double yaw = std::atan2(
            box_map.pose.position.y - touch.pose.position.y,
            box_map.pose.position.x - touch.pose.position.x);
          touch.pose.orientation.z = std::sin(yaw / 2.0);
          touch.pose.orientation.w = std::cos(yaw / 2.0);
          return touch;
        };
      const auto make_approach = [&](const geometry_msgs::msg::PoseStamped & touch,
          double nx_side, double ny_side) {
          geometry_msgs::msg::PoseStamped approach = touch;
          approach.pose.position.x += pre_distance * nx_side;
          approach.pose.position.y += pre_distance * ny_side;
          return approach;
        };

      const auto touch = make_touch(nx, ny);
      const auto approach = make_approach(touch, nx, ny);
      const auto touch_alternate = make_touch(-nx, -ny);
      const auto approach_alternate = make_approach(touch_alternate, -nx, -ny);

      attempted_.emplace_back(box_map.pose.position.x, box_map.pose.position.y);
      RCLCPP_INFO(
        node_->get_logger(),
        "Selected box at %.3f, %.3f; primary pre-grasp %.3f, %.3f; "
        "alternate pre-grasp %.3f, %.3f",
        box_map.pose.position.x, box_map.pose.position.y,
        approach.pose.position.x, approach.pose.position.y,
        approach_alternate.pose.position.x, approach_alternate.pose.position.y);
      setOutput("approach", approach);
      setOutput("touch", touch);
      setOutput("approach_alternate", approach_alternate);
      setOutput("touch_alternate", touch_alternate);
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
  : BT::SyncActionNode(name, conf)
  {
    node_ = conf.blackboard->get<nav2::LifecycleNode::SharedPtr>("node");
    sub_node_ = rclcpp::Node::make_shared("drop_selector");
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(sub_node_->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    boxes_sub_ = sub_node_->create_subscription<geometry_msgs::msg::PoseArray>(
      "/aruco/boxes", rclcpp::QoS(10),
      [this](const geometry_msgs::msg::PoseArray::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        boxes_ = *msg;
      });
    sub_executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    sub_executor_->add_node(sub_node_);
    sub_thread_ = std::thread([this]() {sub_executor_->spin();});
  }

  ~SelectDrop() override
  {
    sub_executor_->cancel();
    if (sub_thread_.joinable()) {
      sub_thread_.join();
    }
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::string>("drop_locations", "", "deposit locations: x,y,yaw;..."),
      BT::InputPort<std::string>("drop_frame", "table", "deposit frame"),
      BT::InputPort<std::string>("map_frame", "map", "navigation frame"),
      BT::InputPort<double>("drop_clearance", 0.25, "occupied-location radius"),
      BT::InputPort<double>("table_center_x", 1.5, "table centre x"),
      BT::InputPort<double>("table_center_y", 1.0, "table centre y"),
      BT::InputPort<double>("drop_robot_offset", 0.215, "box centre -> robot base distance"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("drop"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("drop_alternate"),
    };
  }

  BT::NodeStatus tick() override
  {
    std::string spec, drop_frame, map_frame;
    double clearance, center_x, center_y, robot_offset;
    getInput("drop_locations", spec);
    getInput("drop_frame", drop_frame);
    getInput("map_frame", map_frame);
    getInput("drop_clearance", clearance);
    getInput("table_center_x", center_x);
    getInput("table_center_y", center_y);
    getInput("drop_robot_offset", robot_offset);

    const auto locations = parse_drop_locations(spec);
    if (locations.empty()) {
      RCLCPP_WARN(node_->get_logger(), "No drop locations configured");
      return BT::NodeStatus::FAILURE;
    }

    geometry_msgs::msg::PoseArray boxes;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      boxes = boxes_;
    }

    std::vector<geometry_msgs::msg::PoseStamped> boxes_map;
    const std::string source_frame =
      boxes.header.frame_id.empty() ? map_frame : boxes.header.frame_id;
    for (const auto & box : boxes.poses) {
      geometry_msgs::msg::PoseStamped p;
      p.header.frame_id = source_frame;
      p.pose = box;
      if (source_frame != map_frame) {
        try {
          p = tf_buffer_->transform(p, map_frame);
        } catch (const tf2::TransformException &) {
          continue;
        }
      }
      boxes_map.push_back(p);
    }

    for (size_t i = 0; i < locations.size(); ++i) {
      if (std::find(used_.begin(), used_.end(), i) != used_.end()) {
        continue;
      }

      // The list contains box centres. The robot base must stand one
      // gripper/box offset behind the box along the robot heading. The box
      // long side is perpendicular to that heading, i.e. the listed yaw is
      // the approach direction and the box itself is rotated by +90 degrees.
      // The listed angle is the box wall direction; the robot/box drop
      // heading is rotated +90 degrees from it.
      double yaw = locations[i].yaw + M_PI / 2.0;
      const double dx = locations[i].x - center_x;
      const double dy = locations[i].y - center_y;
      const double heading_to_outside =
        std::cos(yaw) * dx + std::sin(yaw) * dy;
      if (heading_to_outside < 0.0) {
        yaw += M_PI;
      }

      const auto robot_pose_for = [&](double heading) {
          geometry_msgs::msg::PoseStamped pose;
          pose.header.frame_id = drop_frame;
          pose.pose.position.x = locations[i].x - robot_offset * std::cos(heading);
          pose.pose.position.y = locations[i].y - robot_offset * std::sin(heading);
          pose.pose.orientation.z = std::sin(heading / 2.0);
          pose.pose.orientation.w = std::cos(heading / 2.0);
          return pose;
        };

      geometry_msgs::msg::PoseStamped drop = robot_pose_for(yaw);
      geometry_msgs::msg::PoseStamped drop_alternate = robot_pose_for(yaw + M_PI);

      geometry_msgs::msg::PoseStamped drop_map;
      geometry_msgs::msg::PoseStamped drop_alternate_map;
      try {
        drop_map = tf_buffer_->transform(drop, map_frame);
        drop_alternate_map = tf_buffer_->transform(drop_alternate, map_frame);
      } catch (const tf2::TransformException &) {
        continue;
      }

      bool occupied = false;
      for (const auto & box : boxes_map) {
        if (std::hypot(
            box.pose.position.x - drop_map.pose.position.x,
            box.pose.position.y - drop_map.pose.position.y) < clearance)
        {
          occupied = true;
          break;
        }
      }
      if (occupied) {
        continue;
      }

      used_.push_back(i);
      setOutput("drop", drop_map);
      setOutput("drop_alternate", drop_alternate_map);
      RCLCPP_INFO(
        node_->get_logger(),
        "Selected drop location %zu (box %.3f, %.3f; robot %.3f, %.3f); "
        "primary yaw %.2f, alternate yaw %.2f",
        i, locations[i].x, locations[i].y,
        drop_map.pose.position.x, drop_map.pose.position.y,
        tf2::getYaw(drop_map.pose.orientation),
        tf2::getYaw(drop_alternate_map.pose.orientation));
      return BT::NodeStatus::SUCCESS;
    }

    RCLCPP_WARN(node_->get_logger(), "All drop locations are occupied");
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
  geometry_msgs::msg::PoseArray boxes_;
  std::vector<size_t> used_;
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
