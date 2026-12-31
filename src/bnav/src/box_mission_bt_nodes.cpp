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
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav2_behavior_tree/bt_service_node.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/create_subscription.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/utils.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace
{

// Live view of the global costmap used by the goal selectors.  The costmap
// topic is written by Nav2; a goal cell with lethal cost cannot be planned to
// (the planner reports "Goal was in lethal cost").
class CostmapCache
{
public:
  explicit CostmapCache(const rclcpp::Node::SharedPtr & node)
  {
    sub_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/global_costmap/costmap", rclcpp::QoS(1).transient_local(),
      [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        grid_ = *msg;
        have_ = true;
      });
  }

  // Published Nav2 cost in the 0..100 occupancy scale; -1/out-of-map is
  // reported as lethal.
  int cost_at(double x, double y) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!have_ || grid_.info.resolution <= 0.0f) {
      return 0;
    }
    const auto & info = grid_.info;
    const double fx = (x - info.origin.position.x) / info.resolution;
    const double fy = (y - info.origin.position.y) / info.resolution;
    if (fx < 0.0 || fy < 0.0 ||
      fx >= static_cast<double>(info.width) ||
      fy >= static_cast<double>(info.height))
    {
      return 100;
    }
    const size_t mx = static_cast<size_t>(std::floor(fx));
    const size_t my = static_cast<size_t>(std::floor(fy));
    const size_t index = my * static_cast<size_t>(info.width) + mx;
    if (index >= grid_.data.size()) {
      return 100;
    }
    const int value = grid_.data[index];
    return value < 0 ? 100 : value;
  }

  bool is_lethal(double x, double y) const
  {
    return cost_at(x, y) >= 99;
  }

private:
  std::shared_ptr<rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>> sub_;
  mutable std::mutex mutex_;
  nav_msgs::msg::OccupancyGrid grid_;
  bool have_{false};
};


struct DropLocation
{
  double x;
  double y;
  double yaw;
};

struct DropConfig
{
  std::string frame;
  std::vector<DropLocation> locations;
};

// Fixed geometry of this robot and its play area. Keeping these here avoids
// repeating constants as BehaviorTree ports.
constexpr double kApproachOffset = 0.225;   // box centre -> touch pose distance
constexpr double kPreGraspDistance = 0.20;  // stand-off before the touch pose
constexpr double kAttemptTolerance = 0.08;  // same box if within this distance
constexpr double kDropClearance = 0.25;     // box is at a deposit if closer than this
constexpr double kDropRobotOffset = 0.215;  // box centre -> robot base offset
constexpr double kDropFootprintRadius = 0.33;  // held footprint clearance check
constexpr double kTableCenterX = 1.5;       // table centre, used to pick inside side
constexpr double kTableCenterY = 1.0;       // table centre, used to pick inside side
constexpr double kTableXMin = 0.0;          // playable table bounds used to reject
constexpr double kTableXMax = 3.0;          // an unreachable alternate side
constexpr double kTableYMin = 0.0;
constexpr double kTableYMax = 2.0;

DropConfig parse_drop_config(const std::string & spec)
{
  DropConfig config{"table", {}};
  std::stringstream entries(spec);
  std::string entry;
  bool first = true;
  while (std::getline(entries, entry, ';')) {
    if (first) {
      first = false;
      if (entry.find(',') == std::string::npos) {
        config.frame = entry;
        continue;
      }
    }
    std::stringstream fields(entry);
    std::string sx, sy, syaw;
    if (!std::getline(fields, sx, ',') || !std::getline(fields, sy, ',')) {
      continue;
    }
    std::getline(fields, syaw, ',');
    try {
      config.locations.push_back(
        {std::stod(sx), std::stod(sy), syaw.empty() ? 0.0 : std::stod(syaw)});
    } catch (const std::exception &) {
      // Ignore malformed list entries.
    }
  }
  return config;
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
    costmap_ = std::make_shared<CostmapCache>(sub_node_);
    selected_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>(
      "/box_mission/selected_box", 10);
    deposited_sub_ = sub_node_->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/box_mission/deposited_box", 10,
      [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(deposited_mutex_);
        deposited_.push_back(*msg);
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
      BT::InputPort<std::string>(
        "drop_config", "", "deposit frame and locations: frame;x,y,yaw;..."),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("approach"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("touch"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("approach_alternate"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("touch_alternate"),
      BT::OutputPort<bool>("has_alternate", "opposite side is on the table"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("box_target"),
      BT::OutputPort<double>("held_forward", "default box-centre offset"),
      BT::OutputPort<double>("held_lateral", "default box-centre offset"),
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

    std::string drop_spec;
    getInput("drop_config", drop_spec);
    const auto drop_config = parse_drop_config(drop_spec);
    constexpr const char * map_frame = "map";
    constexpr const char * table_frame = "table";

    geometry_msgs::msg::PoseStamped center_table;
    center_table.header.frame_id = table_frame;
    center_table.pose.position.x = kTableCenterX;
    center_table.pose.position.y = kTableCenterY;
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
        table_frame, map_frame);
      return BT::NodeStatus::FAILURE;
    }

    std::vector<std::pair<double, double>> drop_points_map;
    for (const auto & drop : drop_config.locations) {
      geometry_msgs::msg::PoseStamped drop_table;
      drop_table.header.frame_id = drop_config.frame;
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

    double robot_x = 0.0;
    double robot_y = 0.0;
    bool robot_known = false;
    try {
      const auto robot = tf_buffer_->lookupTransform(
        map_frame, "base_link", tf2::TimePointZero);
      robot_x = robot.transform.translation.x;
      robot_y = robot.transform.translation.y;
      robot_known = true;
    } catch (const tf2::TransformException &) {
      // Nearest-box ordering is optional.
    }

    std::vector<geometry_msgs::msg::PoseStamped> deposited;
    {
      std::lock_guard<std::mutex> lock(deposited_mutex_);
      deposited = deposited_;
    }
    constexpr double kDepositedClearance = 0.40;
    const auto near_deposited = [&](const geometry_msgs::msg::PoseStamped & p) {
        for (const auto & d : deposited) {
          if (std::hypot(
              p.pose.position.x - d.pose.position.x,
              p.pose.position.y - d.pose.position.y) < kDepositedClearance)
          {
            return true;
          }
        }
        return false;
      };

    const std::string source_frame =
      boxes.header.frame_id.empty() ? map_frame : boxes.header.frame_id;
    std::vector<geometry_msgs::msg::PoseStamped> ordered_boxes;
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
            box_map.pose.position.y - p.second) < kDropClearance)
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
            box_map.pose.position.y - p.second) < kAttemptTolerance)
        {
          attempted = true;
          break;
        }
      }
      if (!attempted) {
        ordered_boxes.push_back(box_map);
      }
    }

    if (ordered_boxes.empty()) {
      RCLCPP_WARN(node_->get_logger(), "All detected boxes have been attempted");
      return BT::NodeStatus::FAILURE;
    }
    if (robot_known) {
      std::sort(ordered_boxes.begin(), ordered_boxes.end(),
        [robot_x, robot_y](const geometry_msgs::msg::PoseStamped & a,
        const geometry_msgs::msg::PoseStamped & b) {
          return std::hypot(a.pose.position.x - robot_x, a.pose.position.y - robot_y) <
                 std::hypot(b.pose.position.x - robot_x, b.pose.position.y - robot_y);
        });
    }
    const auto in_table = [](const geometry_msgs::msg::PoseStamped & pose) {
        return pose.pose.position.x >= kTableXMin &&
               pose.pose.position.x <= kTableXMax &&
               pose.pose.position.y >= kTableYMin &&
               pose.pose.position.y <= kTableYMax;
      };

    for (const auto & box_map : ordered_boxes) {
      // The box long axis is local x.  Pick the long side facing the table
      // centre, then put the robot in front of that side.
      const double box_yaw = tf2::getYaw(box_map.pose.orientation);
      const double ux = std::cos(box_yaw);
      const double uy = std::sin(box_yaw);
      double nx = -uy;
      double ny = ux;
      const double side = (center_map.pose.position.x - box_map.pose.position.x) * nx +
        (center_map.pose.position.y - box_map.pose.position.y) * ny;
      if (side < 0.0) {
        nx = -nx;
        ny = -ny;
      }

      const auto make_touch = [&](double nx_side, double ny_side) {
          geometry_msgs::msg::PoseStamped touch;
          touch.header = box_map.header;
          touch.pose.position.x = box_map.pose.position.x + kApproachOffset * nx_side;
          touch.pose.position.y = box_map.pose.position.y + kApproachOffset * ny_side;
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
          approach.pose.position.x += kPreGraspDistance * nx_side;
          approach.pose.position.y += kPreGraspDistance * ny_side;
          return approach;
        };

      const auto touch = make_touch(nx, ny);
      auto approach = make_approach(touch, nx, ny);
      const auto touch_alternate = make_touch(-nx, -ny);
      auto approach_alternate = make_approach(touch_alternate, -nx, -ny);

      const auto side_ok = [&](const geometry_msgs::msg::PoseStamped & a,
        const geometry_msgs::msg::PoseStamped & t) {
          return in_table(a) && in_table(t) &&
                 !near_deposited(a) && !near_deposited(t) &&
                 !costmap_->is_lethal(a.pose.position.x, a.pose.position.y);
        };
      bool primary_ok = side_ok(approach, touch);
      bool alternate_ok = side_ok(approach_alternate, touch_alternate);

      if (!primary_ok && !alternate_ok) {
        attempted_.emplace_back(box_map.pose.position.x, box_map.pose.position.y);
        RCLCPP_INFO_THROTTLE(
          node_->get_logger(), *node_->get_clock(), 1000,
          "Skipping box at %.3f, %.3f: no approach free in the global costmap",
          box_map.pose.position.x, box_map.pose.position.y);
        continue;
      }

      bool use_alternate = !primary_ok;
      if (primary_ok && alternate_ok && robot_known) {
        const double dp = std::hypot(
          approach.pose.position.x - robot_x, approach.pose.position.y - robot_y);
        const double da = std::hypot(
          approach_alternate.pose.position.x - robot_x,
          approach_alternate.pose.position.y - robot_y);
        use_alternate = da < dp;
      }

      geometry_msgs::msg::PoseStamped chosen_approach = use_alternate ?
        approach_alternate : approach;
      geometry_msgs::msg::PoseStamped chosen_touch = use_alternate ?
        touch_alternate : touch;
      geometry_msgs::msg::PoseStamped other_approach = use_alternate ?
        approach : approach_alternate;
      geometry_msgs::msg::PoseStamped other_touch = use_alternate ?
        touch : touch_alternate;
      const bool other_ok = use_alternate ? primary_ok : alternate_ok;
      if (!other_ok) {
        other_approach = chosen_approach;
        other_touch = chosen_touch;
      }

      attempted_.emplace_back(box_map.pose.position.x, box_map.pose.position.y);
      if (selected_pub_) {
        geometry_msgs::msg::PoseStamped selected;
        selected.header = box_map.header;
        selected.pose = box_map.pose;
        selected_pub_->publish(selected);
      }
      RCLCPP_INFO(
        node_->get_logger(),
        "Selected box at %.3f, %.3f; primary pre-grasp %.3f, %.3f; "
        "alternate pre-grasp %.3f, %.3f (costmap ok=%d)",
        box_map.pose.position.x, box_map.pose.position.y,
        chosen_approach.pose.position.x, chosen_approach.pose.position.y,
        other_approach.pose.position.x, other_approach.pose.position.y,
        other_ok ? 1 : 0);
      setOutput("approach", chosen_approach);
      setOutput("touch", chosen_touch);
      setOutput("approach_alternate", other_approach);
      setOutput("touch_alternate", other_touch);
      setOutput("has_alternate", other_ok);
      setOutput("box_target", box_map);
      // A successful CenterGrasp overwrites this with its live measurement.
      // Keeping a sane default lets a direct Grab at the touch pose proceed.
      setOutput("held_forward", kApproachOffset);
      setOutput("held_lateral", 0.0);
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
  std::shared_ptr<CostmapCache> costmap_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr selected_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr deposited_sub_;
  std::mutex deposited_mutex_;
  std::vector<geometry_msgs::msg::PoseStamped> deposited_;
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
    costmap_ = std::make_shared<CostmapCache>(sub_node_);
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
      BT::InputPort<std::string>(
        "drop_config", "", "deposit frame and locations: frame;x,y,yaw;..."),
      BT::InputPort<double>(
        "held_forward", kDropRobotOffset, "picked box centre ahead of base_link"),
      BT::InputPort<double>(
        "held_lateral", 0.0, "picked box centre left of base_link"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("drop"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("drop_alternate"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("drop_pre"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("drop_pre_alternate"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("drop_box"),
    };
  }

  BT::NodeStatus tick() override
  {
    std::string spec;
    getInput("drop_config", spec);
    double held_forward = kDropRobotOffset;
    double held_lateral = 0.0;
    getInput("held_forward", held_forward);
    getInput("held_lateral", held_lateral);
    const auto drop_config = parse_drop_config(spec);
    const auto & locations = drop_config.locations;
    const std::string & drop_frame = drop_config.frame;
    constexpr const char * map_frame = "map";  // navigation/costmap frame
    if (locations.empty()) {
      RCLCPP_WARN(node_->get_logger(), "No drop locations configured");
      return BT::NodeStatus::FAILURE;
    }

    geometry_msgs::msg::PoseArray boxes;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      boxes = boxes_;
    }

    double robot_x = 0.0;
    double robot_y = 0.0;
    bool robot_known = false;
    try {
      const auto robot = tf_buffer_->lookupTransform(
        map_frame, "base_link", tf2::TimePointZero);
      robot_x = robot.transform.translation.x;
      robot_y = robot.transform.translation.y;
      robot_known = true;
    } catch (const tf2::TransformException &) {
      // Proximity preference is optional.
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

      // The list contains box centres. The listed angle is the box wall
      // direction; the robot/box drop heading is +90 degrees from it, and the
      // robot base stands one gripper offset behind the box. Keep this
      // heading exact; the alternates are only used as navigation fallbacks.
      const double yaw = locations[i].yaw + M_PI / 2.0;

      const auto robot_pose_for = [&](double heading, double extra) {
          geometry_msgs::msg::PoseStamped pose;
          pose.header.frame_id = drop_frame;
          const double forward = held_forward + extra;
          pose.pose.position.x = locations[i].x -
            (forward * std::cos(heading) - held_lateral * std::sin(heading));
          pose.pose.position.y = locations[i].y -
            (forward * std::sin(heading) + held_lateral * std::cos(heading));
          pose.pose.orientation.z = std::sin(heading / 2.0);
          pose.pose.orientation.w = std::cos(heading / 2.0);
          return pose;
        };

      geometry_msgs::msg::PoseStamped drop = robot_pose_for(yaw, 0.0);
      geometry_msgs::msg::PoseStamped drop_alternate = robot_pose_for(yaw + M_PI, 0.0);
      geometry_msgs::msg::PoseStamped drop_pre = robot_pose_for(yaw, 0.10);
      geometry_msgs::msg::PoseStamped drop_pre_alternate =
        robot_pose_for(yaw + M_PI, 0.10);

      geometry_msgs::msg::PoseStamped drop_map;
      geometry_msgs::msg::PoseStamped drop_alternate_map;
      geometry_msgs::msg::PoseStamped drop_pre_map;
      geometry_msgs::msg::PoseStamped drop_pre_alternate_map;
      geometry_msgs::msg::PoseStamped target_map;
      try {
        drop_map = tf_buffer_->transform(drop, map_frame);
        drop_alternate_map = tf_buffer_->transform(drop_alternate, map_frame);
        drop_pre_map = tf_buffer_->transform(drop_pre, map_frame);
        drop_pre_alternate_map = tf_buffer_->transform(drop_pre_alternate, map_frame);
        geometry_msgs::msg::PoseStamped target;
        target.header.frame_id = drop_frame;
        target.pose.position.x = locations[i].x;
        target.pose.position.y = locations[i].y;
        target.pose.orientation.z = std::sin(yaw / 2.0);
        target.pose.orientation.w = std::cos(yaw / 2.0);
        target_map = tf_buffer_->transform(target, map_frame);
      } catch (const tf2::TransformException &) {
        continue;
      }

      const auto drop_clearance = [](const geometry_msgs::msg::PoseStamped & pose) {
          const double x = pose.pose.position.x;
          const double y = pose.pose.position.y;
          return std::min(
            std::min(x - kTableXMin, kTableXMax - x),
            std::min(y - kTableYMin, kTableYMax - y)) - kDropFootprintRadius;
        };
      const auto is_occupied = [&](const geometry_msgs::msg::PoseStamped & pose) {
          if (costmap_->is_lethal(pose.pose.position.x, pose.pose.position.y)) {
            return true;
          }
          for (const auto & box : boxes_map) {
            // The box at the target is the one being placed, not a third-party
            // obstacle. Ignoring it lets the selector use the clear side.
            if (std::hypot(
                box.pose.position.x - target_map.pose.position.x,
                box.pose.position.y - target_map.pose.position.y) < kDropClearance)
            {
              continue;
            }
            if (std::hypot(
                box.pose.position.x - pose.pose.position.x,
                box.pose.position.y - pose.pose.position.y) < kDropClearance)
            {
              return true;
            }
          }
          return false;
        };

      bool primary_occupied = is_occupied(drop_map);
      bool alternate_occupied = is_occupied(drop_alternate_map);
      const double primary_clearance = drop_clearance(drop_map);
      const double alternate_clearance = drop_clearance(drop_alternate_map);

      // Pick the side with usable table clearance before driving there.
      // This avoids trying to rotate/drop from a side that is already
      // pressed against the table edge.
      if ((primary_occupied && !alternate_occupied) ||
        (!alternate_occupied && alternate_clearance > primary_clearance + 0.05))
      {
        std::swap(drop_map, drop_alternate_map);
        std::swap(drop_pre_map, drop_pre_alternate_map);
        std::swap(primary_occupied, alternate_occupied);
      }
      if (!primary_occupied && !alternate_occupied && robot_known) {
        const double primary_distance = std::hypot(
          drop_map.pose.position.x - robot_x, drop_map.pose.position.y - robot_y);
        const double alternate_distance = std::hypot(
          drop_alternate_map.pose.position.x - robot_x,
          drop_alternate_map.pose.position.y - robot_y);
        if (alternate_distance + 0.20 < primary_distance) {
          std::swap(drop_map, drop_alternate_map);
          std::swap(drop_pre_map, drop_pre_alternate_map);
        }
      }
      if (primary_occupied) {
        continue;
      }

      used_.push_back(i);
      setOutput("drop", drop_map);
      setOutput("drop_alternate", drop_alternate_map);
      setOutput("drop_pre", drop_pre_map);
      setOutput("drop_pre_alternate", drop_pre_alternate_map);
      setOutput("drop_box", target_map);
      RCLCPP_INFO(
        node_->get_logger(),
        "Selected drop location %zu (box %.3f, %.3f; robot %.3f, %.3f); "
        "primary yaw %.2f, alternate yaw %.2f; clearance %.2f/%.2f; "
        "held fwd %.3f lat %.3f",
        i, locations[i].x, locations[i].y,
        drop_map.pose.position.x, drop_map.pose.position.y,
        tf2::getYaw(drop_map.pose.orientation),
        tf2::getYaw(drop_alternate_map.pose.orientation),
        primary_clearance, alternate_clearance, held_forward, held_lateral);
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
  std::shared_ptr<CostmapCache> costmap_;
  geometry_msgs::msg::PoseArray boxes_;
  std::vector<size_t> used_;
};

class DropBudget : public BT::ConditionNode
{
public:
  DropBudget(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::ConditionNode(name, conf) {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<int>("drop_count", 0, "successful drops"),
      BT::InputPort<int>("max_drops", 5, "maximum number of deposits"),
    };
  }

  BT::NodeStatus tick() override
  {
    int count = 0;
    int maximum = 5;
    getInput("drop_count", count);
    getInput("max_drops", maximum);
    return count < maximum ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
};

class DriveToGoal : public BT::StatefulActionNode
{
public:
  DriveToGoal(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::StatefulActionNode(name, conf)
  {
    node_ = conf.blackboard->get<nav2::LifecycleNode::SharedPtr>("node");
    cmd_pub_ = node_->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);
    pose_sub_ = rclcpp::create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      *node_, "/pose", rclcpp::QoS(10),
      [this](const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
        pose_ = msg->pose.pose;
        pose_valid_ = true;
      });
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
      BT::InputPort<double>("timeout", 25.0, "seconds"),
      BT::InputPort<double>("tolerance", 0.08, "metres"),
      BT::InputPort<double>("max_distance", 0.75, "metres"),
      BT::InputPort<double>("min_margin", 0.12, "metres"),
      BT::InputPort<double>("yaw_tolerance", 0.20, "radians"),
    };
  }

  BT::NodeStatus onStart() override
  {
    if (!getInput("goal", goal_)) {
      return BT::NodeStatus::FAILURE;
    }
    getInput("timeout", timeout_);
    getInput("tolerance", tolerance_);
    getInput("max_distance", max_distance_);
    getInput("min_margin", min_margin_);
    getInput("yaw_tolerance", yaw_tolerance_);
    const double margin = min_margin_;
    if (goal_.pose.position.x < margin || goal_.pose.position.x > 3.0 - margin ||
      goal_.pose.position.y < margin || goal_.pose.position.y > 2.0 - margin)
    {
      RCLCPP_WARN(node_->get_logger(), "DriveToGoal target outside safe table area");
      return BT::NodeStatus::FAILURE;
    }
    start_ = std::chrono::steady_clock::now();
    settle_started_ = false;
    RCLCPP_INFO(
      node_->get_logger(), "DriveToGoal start target %.2f, %.2f",
      goal_.pose.position.x, goal_.pose.position.y);
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    if (std::chrono::duration<double>(
        std::chrono::steady_clock::now() - start_).count() > timeout_)
    {
      stop();
      RCLCPP_WARN(node_->get_logger(), "DriveToGoal timeout");
      return BT::NodeStatus::FAILURE;
    }
    try {
      const auto tf = tf_buffer_->lookupTransform("map", "base_link", tf2::TimePointZero);
      pose_.position.x = tf.transform.translation.x;
      pose_.position.y = tf.transform.translation.y;
      pose_.position.z = tf.transform.translation.z;
      pose_.orientation = tf.transform.rotation;
      pose_valid_ = true;
    } catch (const tf2::TransformException &) {
      // Keep the latest /pose fallback until TF is available.
    }
    if (!pose_valid_) {
      return BT::NodeStatus::RUNNING;
    }
    if (!start_checked_) {
      start_checked_ = true;
      const double initial = std::hypot(
        goal_.pose.position.x - pose_.position.x,
        goal_.pose.position.y - pose_.position.y);
      RCLCPP_INFO(
        node_->get_logger(), "DriveToGoal initial distance %.3f", initial);
      if (initial > max_distance_) {
        stop();
        RCLCPP_WARN(
          node_->get_logger(),
          "DriveToGoal refused: target too far for a final approach");
        return BT::NodeStatus::FAILURE;
      }
    }
    const double margin = min_margin_;
    if (pose_.position.x < margin || pose_.position.x > 3.0 - margin ||
      pose_.position.y < margin || pose_.position.y > 2.0 - margin)
    {
      stop();
      RCLCPP_WARN(node_->get_logger(), "DriveToGoal stopped at table safety boundary");
      return BT::NodeStatus::FAILURE;
    }

    const double yaw = tf2::getYaw(pose_.orientation);
    const double dx = goal_.pose.position.x - pose_.position.x;
    const double dy = goal_.pose.position.y - pose_.position.y;
    const double ex = std::cos(yaw) * dx + std::sin(yaw) * dy;
    const double ey = -std::sin(yaw) * dx + std::cos(yaw) * dy;
    const double eyaw = std::remainder(
      tf2::getYaw(goal_.pose.orientation) - yaw, 2.0 * M_PI);

    const bool in_goal =
      std::hypot(dx, dy) < tolerance_ && std::abs(eyaw) < yaw_tolerance_;
    if (in_goal) {
      stop();
      // For the final drop alignment, require the pose to remain stable
      // briefly.  The base can still be coasting/rotating after the last
      // velocity command, and dropping during that spin skews the stack.
      if (yaw_tolerance_ < 0.15) {
        if (!settle_started_) {
          settle_started_ = true;
          settle_start_ = std::chrono::steady_clock::now();
        } else if (std::chrono::duration<double>(
            std::chrono::steady_clock::now() - settle_start_).count() > 0.35)
        {
          RCLCPP_INFO(
            node_->get_logger(), "DriveToGoal reached error %.3f, yaw %.3f",
            std::hypot(dx, dy), eyaw);
          return BT::NodeStatus::SUCCESS;
        }
        return BT::NodeStatus::RUNNING;
      }
      RCLCPP_INFO(
        node_->get_logger(), "DriveToGoal reached error %.3f, yaw %.3f",
        std::hypot(dx, dy), eyaw);
      return BT::NodeStatus::SUCCESS;
    }
    settle_started_ = false;

    geometry_msgs::msg::TwistStamped cmd;
    cmd.header.stamp = node_->now();
    cmd.header.frame_id = "base_link";
    cmd.twist.linear.x = std::clamp(1.5 * ex, -0.28, 0.28);
    cmd.twist.linear.y = std::clamp(1.5 * ey, -0.28, 0.28);
    cmd.twist.angular.z = std::clamp(1.5 * eyaw, -0.9, 0.9);
    cmd_pub_->publish(cmd);
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override
  {
    stop();
  }

private:
  void stop()
  {
    if (cmd_pub_) {
      geometry_msgs::msg::TwistStamped cmd;
      cmd.header.stamp = node_->now();
      cmd.header.frame_id = "base_link";
      cmd_pub_->publish(cmd);
    }
  }

  nav2::LifecycleNode::SharedPtr node_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_sub_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  geometry_msgs::msg::PoseStamped goal_;
  geometry_msgs::msg::Pose pose_;
  bool pose_valid_{false};
  bool start_checked_{false};
  bool settle_started_{false};
  std::chrono::steady_clock::time_point settle_start_{};
  double timeout_{25.0};
  double tolerance_{0.08};
  double max_distance_{0.75};
  double min_margin_{0.12};
  double yaw_tolerance_{0.20};
  std::chrono::steady_clock::time_point start_{};
};

class CenterGrasp : public BT::StatefulActionNode
{
public:
  CenterGrasp(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::StatefulActionNode(name, conf)
  {
    node_ = conf.blackboard->get<nav2::LifecycleNode::SharedPtr>("node");
    cmd_pub_ = node_->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);
    boxes_sub_ = rclcpp::create_subscription<geometry_msgs::msg::PoseArray>(
      *node_, "/aruco/boxes", rclcpp::QoS(10),
      [this](const geometry_msgs::msg::PoseArray::SharedPtr msg) {boxes_ = *msg;});
    pose_sub_ = rclcpp::create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      *node_, "/pose", rclcpp::QoS(10),
      [this](const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
        pose_ = msg->pose.pose;
        pose_valid_ = true;
      });
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("offset", 0.225, "box centre ahead of base_link"),
      BT::InputPort<double>("tolerance", 0.015, "lateral tolerance"),
      BT::InputPort<double>("timeout", 5.0, "seconds"),
      BT::InputPort<geometry_msgs::msg::PoseStamped>("box", "selected box fallback"),
      BT::OutputPort<double>("held_forward", "measured box centre ahead of base_link"),
      BT::OutputPort<double>("held_lateral", "measured box centre left of base_link"),
    };
  }

  BT::NodeStatus onStart() override
  {
    getInput("offset", offset_);
    getInput("tolerance", tolerance_);
    getInput("timeout", timeout_);
    target_valid_ = getInput("box", target_).has_value();
    start_ = std::chrono::steady_clock::now();
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    if (std::chrono::duration<double>(
        std::chrono::steady_clock::now() - start_).count() > timeout_)
    {
      stop();
      RCLCPP_WARN(node_->get_logger(), "CenterGrasp timeout");
      return BT::NodeStatus::FAILURE;
    }
    try {
      const auto tf = tf_buffer_->lookupTransform("map", "base_link", tf2::TimePointZero);
      pose_.position.x = tf.transform.translation.x;
      pose_.position.y = tf.transform.translation.y;
      pose_.position.z = tf.transform.translation.z;
      pose_.orientation = tf.transform.rotation;
      pose_valid_ = true;
    } catch (const tf2::TransformException &) {
      // Keep the latest /pose fallback until TF is available.
    }
    if (!pose_valid_) {
      return BT::NodeStatus::RUNNING;
    }

    const double yaw = tf2::getYaw(pose_.orientation);
    const double ex = pose_.position.x + offset_ * std::cos(yaw);
    const double ey = pose_.position.y + offset_ * std::sin(yaw);
    double best = 1e9;
    geometry_msgs::msg::Pose best_pose;
    for (const auto & box : boxes_.poses) {
      const double d = std::hypot(box.position.x - ex, box.position.y - ey);
      if (d < best) {
        best = d;
        best_pose = box;
      }
    }
    if (best > 0.10) {
      if (target_valid_) {
        // The near-field tag can disappear once the camera is close. Fall
        // back to the selected box pose so the final alignment does not
        // blindly drive into the box.
        best_pose = target_.pose;
        best = std::hypot(
          best_pose.position.x - ex, best_pose.position.y - ey);
      } else if (boxes_.poses.empty()) {
        return BT::NodeStatus::RUNNING;
      } else {
        stop();
        RCLCPP_WARN(node_->get_logger(), "CenterGrasp found no box near gripper");
        return BT::NodeStatus::FAILURE;
      }
    }

    const double dx = best_pose.position.x - pose_.position.x;
    const double dy = best_pose.position.y - pose_.position.y;
    const double forward = std::cos(yaw) * dx + std::sin(yaw) * dy;
    const double lateral = -std::sin(yaw) * dx + std::cos(yaw) * dy;

    if (std::abs(lateral) < tolerance_ && std::abs(forward - offset_) < 0.02) {
      stop();
      setOutput("held_forward", forward);
      setOutput("held_lateral", lateral);
      RCLCPP_INFO(
        node_->get_logger(), "CenterGrasp aligned lateral %.3f forward %.3f",
        lateral, forward);
      return BT::NodeStatus::SUCCESS;
    }

    geometry_msgs::msg::TwistStamped cmd;
    cmd.header.stamp = node_->now();
    cmd.header.frame_id = "base_link";
    cmd.twist.linear.x = std::clamp(0.8 * (forward - offset_), -0.05, 0.05);
    cmd.twist.linear.y = std::clamp(0.8 * lateral, -0.05, 0.05);
    cmd_pub_->publish(cmd);
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override {stop();}

private:
  void stop()
  {
    if (cmd_pub_) {
      geometry_msgs::msg::TwistStamped cmd;
      cmd.header.stamp = node_->now();
      cmd.header.frame_id = "base_link";
      cmd_pub_->publish(cmd);
    }
  }

  nav2::LifecycleNode::SharedPtr node_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr boxes_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_sub_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  geometry_msgs::msg::PoseArray boxes_;
  geometry_msgs::msg::PoseStamped target_;
  geometry_msgs::msg::Pose pose_;
  bool target_valid_{false};
  bool pose_valid_{false};
  double offset_{0.225};
  double tolerance_{0.015};
  double timeout_{5.0};
  std::chrono::steady_clock::time_point start_{};
};

class CountDrop : public BT::SyncActionNode
{
public:
  CountDrop(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::SyncActionNode(name, conf)
  {
    node_ = conf.blackboard->get<nav2::LifecycleNode::SharedPtr>("node");
    deposited_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>(
      "/box_mission/deposited_box", 10);
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::BidirectionalPort<int>("drop_count", 0, "successful drops"),
      BT::InputPort<geometry_msgs::msg::PoseStamped>("drop_box"),
    };
  }

  BT::NodeStatus tick() override
  {
    int count = 0;
    getInput("drop_count", count);
    geometry_msgs::msg::PoseStamped placed;
    if (getInput("drop_box", placed) && deposited_pub_) {
      placed.header.stamp = node_->now();
      deposited_pub_->publish(placed);
    }
    setOutput("drop_count", count + 1);
    RCLCPP_INFO(node_->get_logger(), "Deposit %d completed", count + 1);
    return BT::NodeStatus::SUCCESS;
  }

private:
  nav2::LifecycleNode::SharedPtr node_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr deposited_pub_;
};

class HasAlternate : public BT::ConditionNode
{
public:
  HasAlternate(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::ConditionNode(name, conf) {}

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<bool>("has_alternate", false, "alternate side exists")};
  }

  BT::NodeStatus tick() override
  {
    bool has_alternate = false;
    getInput("has_alternate", has_alternate);
    return has_alternate ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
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

  BT::NodeStatus on_completion(
    std::shared_ptr<std_srvs::srv::SetBool::Response> response) override
  {
    if (!response->success) {
      RCLCPP_WARN(
        node_->get_logger(), "Vacuum request failed: %s",
        response->message.c_str());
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
  factory.registerNodeType<HasAlternate>("HasAlternate");
  factory.registerNodeType<DropBudget>("DropBudget");
  factory.registerNodeType<CountDrop>("CountDrop");
  factory.registerNodeType<DriveToGoal>("DriveToGoal");
  factory.registerNodeType<CenterGrasp>("CenterGrasp");
  factory.registerNodeType<Grab>("Grab");
}
