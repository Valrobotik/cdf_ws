#include <algorithm>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <chrono>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "behaviortree_cpp/bt_factory.h"
#include "bnav/mission_settings.hpp"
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
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/utils.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "yaml-cpp/yaml.h"

namespace
{

std::vector<size_t> completed_drop_indices;
std::mutex completed_drops_mutex;

bnav::MissionSettings & mission_config()
{
  static bnav::MissionSettings settings;
  return settings;
}

void init_mission_config(const nav2::LifecycleNode * node)
{
  static std::once_flag once;
  std::call_once(once, [node]() {
      std::string path;
      if (node != nullptr && node->has_parameter("box_policy")) {
        path = node->get_parameter("box_policy").as_string();
      }
      mission_config() = bnav::load_mission_settings(path);
      if (node != nullptr) {
        const auto & m = mission_config();
        RCLCPP_INFO(
          node->get_logger(),
          "Mission settings loaded from %s (approach %.3f, drop order %s)",
          path.empty() ? "<defaults>" : path.c_str(), m.approach_offset,
          m.ungrouped_depot_order.c_str());
      }
    });
}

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

  bool ready() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return have_;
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


struct PickupRule
{
  std::string name;
  double priority{0.0};
  // Apply only before this many successful picks; 0 means no phase limit.
  int only_before_pick{0};
  bool last{false};
  double x_min{-1.0e9};
  double x_max{1.0e9};
  double y_min{-1.0e9};
  double y_max{1.0e9};
  std::string orientation{"any"};
  bool has_choose{false};
  double choose_x{0.0};
  double choose_y{0.0};
  double inside_weight{0.0};
  double outside_weight{0.0};
  std::string deposit_group;
};

struct DropRule
{
  int index{-1};
  bool last{false};
  std::string required_side;
  std::string group;
};

struct BoxPolicy
{
  bool loaded{false};
  std::vector<PickupRule> pickup_rules;
  std::vector<DropRule> drop_rules;
  int total_picks{0};
  double inside_weight{0.0};
  double outside_weight{0.0};
};

BoxPolicy load_box_policy(const std::string & path)
{
  BoxPolicy policy;
  if (path.empty()) {
    return policy;
  }
  try {
    const YAML::Node root = YAML::LoadFile(path);
    policy.loaded = true;
    if (const auto pickup = root["pickup"]) {
      policy.total_picks = pickup["total_picks"].as<int>(0);
      if (const auto side = pickup["side_weights"]) {
        policy.inside_weight = side["inside"].as<double>(0.0);
        policy.outside_weight = side["outside"].as<double>(0.0);
      }
      for (const auto & r : pickup["rules"]) {
        PickupRule rule;
        rule.name = r["name"].as<std::string>("");
        rule.priority = r["priority"].as<double>(0.0);
        rule.only_before_pick = r["only_before_pick"].as<int>(0);
        rule.last = r["last"].as<bool>(false);
        if (const auto match = r["match"]) {
          rule.x_min = match["x_min"].as<double>(-1.0e9);
          rule.x_max = match["x_max"].as<double>(1.0e9);
          rule.y_min = match["y_min"].as<double>(-1.0e9);
          rule.y_max = match["y_max"].as<double>(1.0e9);
          rule.orientation = match["orientation"].as<std::string>("any");
        }
        if (const auto center = r["choose_nearest"]) {
          if (center.IsSequence() && center.size() >= 2) {
            rule.has_choose = true;
            rule.choose_x = center[0].as<double>();
            rule.choose_y = center[1].as<double>();
          }
        }
        if (const auto side = r["side_weights"]) {
          rule.inside_weight = side["inside"].as<double>(0.0);
          rule.outside_weight = side["outside"].as<double>(0.0);
        }
        rule.deposit_group = r["deposit_group"].as<std::string>("");
        policy.pickup_rules.push_back(rule);
      }
    }
    if (const auto deposits = root["deposits"]) {
      for (const auto & r : deposits["rules"]) {
        DropRule rule;
        rule.index = r["index"].as<int>(-1);
        rule.last = r["last"].as<bool>(false);
        rule.required_side = r["required_side"].as<std::string>("");
        rule.group = r["group"].as<std::string>("");
        policy.drop_rules.push_back(rule);
      }
    }
  } catch (const std::exception & exc) {
    std::cerr << "box policy: cannot load '" << path << "': " << exc.what() << std::endl;
  }
  return policy;
}

bool orientation_matches(const std::string & wanted, double yaw)
{
  if (wanted.empty() || wanted == "any") {
    return true;
  }
  const bool vertical = std::abs(std::sin(yaw)) > std::abs(std::cos(yaw));
  if (wanted == "vertical") {
    return vertical;
  }
  if (wanted == "horizontal") {
    return !vertical;
  }
  return true;
}

bool pickup_rule_matches(
  const PickupRule & rule, const geometry_msgs::msg::PoseStamped & box)
{
  const auto & p = box.pose.position;
  return p.x >= rule.x_min && p.x <= rule.x_max &&
         p.y >= rule.y_min && p.y <= rule.y_max &&
         orientation_matches(rule.orientation, tf2::getYaw(box.pose.orientation));
}

bool pickup_rule_active(const PickupRule & rule, int selected_count)
{
  return rule.only_before_pick <= 0 || selected_count < rule.only_before_pick;
}

class SelectBox : public BT::SyncActionNode
{
public:
  SelectBox(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::SyncActionNode(name, conf)
  {
    node_ = conf.blackboard->get<nav2::LifecycleNode::SharedPtr>("node");
    init_mission_config(node_.get());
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
    scores_sub_ = sub_node_->create_subscription<std_msgs::msg::Float64MultiArray>(
      "/box_mission/pickup_scores", 10,
      [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        scores_ = msg->data;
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
      BT::InputPort<std::string>(
        "box_policy", "", "YAML pickup/deposit priority policy"),
      BT::InputPort<int>(
        "completed_picks", 0, "deposits completed before this selection"),
      BT::OutputPort<std::string>("pickup_group"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("approach"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("touch"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("approach_alternate"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("touch_alternate"),
      BT::OutputPort<bool>("has_alternate", "opposite side is on the table"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("box_target"),
      BT::OutputPort<double>("held_forward", "default box-centre offset"),
      BT::OutputPort<double>("held_lateral", "default box-centre offset"),
      BT::OutputPort<double>("held_yaw", "measured box yaw relative to base_link"),
    };
  }

  BT::NodeStatus tick() override
  {
    geometry_msgs::msg::PoseArray boxes;
    std::vector<double> dynamic_scores;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      boxes_cv_.wait_for(
        lock, std::chrono::seconds(2),
        [this]() {return !boxes_.poses.empty();});
      boxes = boxes_;
      dynamic_scores = scores_;
    }
    if (boxes.poses.empty()) {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 2000, "No /aruco/boxes received");
      return BT::NodeStatus::FAILURE;
    }

    std::string drop_spec;
    getInput("drop_config", drop_spec);
    const auto drop_config = parse_drop_config(drop_spec);
    std::string box_policy_path;
    getInput("box_policy", box_policy_path);
    const BoxPolicy policy = load_box_policy(box_policy_path);
    int completed_picks = 0;
    getInput("completed_picks", completed_picks);
    selected_count_ = completed_picks;
    constexpr const char * map_frame = "map";
    constexpr const char * table_frame = "table";

    geometry_msgs::msg::PoseStamped center_table;
    center_table.header.frame_id = table_frame;
    center_table.pose.position.x = mission_config().table_center_x;
    center_table.pose.position.y = mission_config().table_center_y;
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
    const auto near_deposited = [&](const geometry_msgs::msg::PoseStamped & p) {
        for (const auto & d : deposited) {
          if (std::hypot(
              p.pose.position.x - d.pose.position.x,
              p.pose.position.y - d.pose.position.y) <
            mission_config().deposited_clearance)
          {
            return true;
          }
        }
        return false;
      };

    const std::string source_frame =
      boxes.header.frame_id.empty() ? map_frame : boxes.header.frame_id;
    std::vector<geometry_msgs::msg::PoseStamped> ordered_boxes;
    std::vector<geometry_msgs::msg::PoseStamped> all_boxes_map;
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
      all_boxes_map.push_back(box_map);

      bool at_deposit = false;
      for (const auto & p : drop_points_map) {
        if (std::hypot(box_map.pose.position.x - p.first,
            box_map.pose.position.y - p.second) < mission_config().drop_clearance)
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
            box_map.pose.position.y - p.second) < mission_config().attempt_tolerance)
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

    const int total_picks = policy.loaded && policy.total_picks > 0 ?
      policy.total_picks : static_cast<int>(drop_config.locations.size());
    const bool is_last_pick = policy.loaded && total_picks > 0 &&
      selected_count_ == total_picks - 1;

    const auto matches_last = [&policy](const geometry_msgs::msg::PoseStamped & box) {
        for (const auto & rule : policy.pickup_rules) {
          if (rule.last && pickup_rule_matches(rule, box) &&
            pickup_rule_active(rule, 0))
          {
            return true;
          }
        }
        return false;
      };
    const auto score_box = [&](const geometry_msgs::msg::PoseStamped & box) {
        double score = 0.0;
        for (size_t i = 0; i < policy.pickup_rules.size(); ++i) {
          const auto & rule = policy.pickup_rules[i];
          if (!pickup_rule_matches(rule, box) ||
            !pickup_rule_active(rule, selected_count_) ||
            (rule.last && !is_last_pick))
          {
            continue;
          }
          score += rule.priority;
          if (i < dynamic_scores.size()) {
            score += dynamic_scores[i];
          }
        }
        double distance = 0.0;
        if (robot_known) {
          distance = std::hypot(
            box.pose.position.x - robot_x, box.pose.position.y - robot_y);
        }
        if (is_last_pick) {
          double best = std::numeric_limits<double>::infinity();
          for (const auto & rule : policy.pickup_rules) {
            if (!rule.last || !rule.has_choose || !pickup_rule_matches(rule, box)) {
              continue;
            }
            best = std::min(best, std::hypot(
                box.pose.position.x - rule.choose_x,
                box.pose.position.y - rule.choose_y));
          }
          if (std::isfinite(best)) {
            distance = best;
          }
        }
        return score - distance;
      };

    if (is_last_pick) {
      std::vector<geometry_msgs::msg::PoseStamped> last_boxes;
      for (const auto & box : ordered_boxes) {
        if (matches_last(box)) {
          last_boxes.push_back(box);
        }
      }
      if (!last_boxes.empty()) {
        ordered_boxes = std::move(last_boxes);
      }
    } else if (policy.loaded && total_picks > 0) {
      // Reserve the best matching last-pick box until the final slot.
      int reserved = -1;
      double best = std::numeric_limits<double>::infinity();
      for (size_t i = 0; i < ordered_boxes.size(); ++i) {
        if (!matches_last(ordered_boxes[i])) {
          continue;
        }
        double key = std::numeric_limits<double>::infinity();
        for (const auto & rule : policy.pickup_rules) {
          if (!rule.last || !pickup_rule_matches(rule, ordered_boxes[i])) {
            continue;
          }
          if (rule.has_choose) {
            key = std::min(key, std::hypot(
                ordered_boxes[i].pose.position.x - rule.choose_x,
                ordered_boxes[i].pose.position.y - rule.choose_y));
          } else if (robot_known) {
            key = std::min(key, std::hypot(
                ordered_boxes[i].pose.position.x - robot_x,
                ordered_boxes[i].pose.position.y - robot_y));
          } else {
            key = std::min(key, 0.0);
          }
        }
        if (key < best) {
          best = key;
          reserved = static_cast<int>(i);
        }
      }
      if (reserved >= 0 && ordered_boxes.size() > 1) {
        ordered_boxes.erase(ordered_boxes.begin() + reserved);
      }
    }

    std::stable_sort(ordered_boxes.begin(), ordered_boxes.end(),
      [&score_box](const geometry_msgs::msg::PoseStamped & a,
      const geometry_msgs::msg::PoseStamped & b) {
        return score_box(a) > score_box(b);
      });
    const auto in_table = [](const geometry_msgs::msg::PoseStamped & pose) {
        return pose.pose.position.x >= mission_config().table_x_min + mission_config().robot_safety_margin &&
               pose.pose.position.x <= mission_config().table_x_max - mission_config().robot_safety_margin &&
               pose.pose.position.y >= mission_config().table_y_min + mission_config().robot_safety_margin &&
               pose.pose.position.y <= mission_config().table_y_max - mission_config().robot_safety_margin;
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
          touch.pose.position.x = box_map.pose.position.x + mission_config().approach_offset * nx_side;
          touch.pose.position.y = box_map.pose.position.y + mission_config().approach_offset * ny_side;
          const double yaw = std::atan2(
            box_map.pose.position.y - touch.pose.position.y,
            box_map.pose.position.x - touch.pose.position.x);
          touch.pose.orientation.z = std::sin(yaw / 2.0);
          touch.pose.orientation.w = std::cos(yaw / 2.0);
          return touch;
        };
      const double approach_distance = mission_config().pre_grasp_distance;
      const auto make_approach = [&](const geometry_msgs::msg::PoseStamped & touch,
          double nx_side, double ny_side) {
          geometry_msgs::msg::PoseStamped approach = touch;
          approach.pose.position.x += approach_distance * nx_side;
          approach.pose.position.y += approach_distance * ny_side;
          return approach;
        };

      const auto touch = make_touch(nx, ny);
      auto approach = make_approach(touch, nx, ny);
      const auto touch_alternate = make_touch(-nx, -ny);
      auto approach_alternate = make_approach(touch_alternate, -nx, -ny);

      const auto side_ok = [&](const geometry_msgs::msg::PoseStamped & a,
        const geometry_msgs::msg::PoseStamped & t) {
          if (!in_table(a) || !in_table(t) ||
            near_deposited(a) || near_deposited(t) ||
            costmap_->is_lethal(a.pose.position.x, a.pose.position.y))
          {
            return false;
          }
          return true;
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

      // Add policy side preferences to the distance-based side choice.
      // "inside" is the side facing the table centre, which is the primary
      // side constructed above; "outside" is its opposite.
      double inside_weight = policy.inside_weight;
      double outside_weight = policy.outside_weight;
      if (policy.loaded) {
        for (const auto & rule : policy.pickup_rules) {
          if (!pickup_rule_matches(rule, box_map) ||
            !pickup_rule_active(rule, selected_count_) ||
            (rule.last && !is_last_pick))
          {
            continue;
          }
          inside_weight += rule.inside_weight;
          outside_weight += rule.outside_weight;
        }
      }
      bool use_alternate = !primary_ok;
      if (primary_ok && alternate_ok && robot_known) {
        const double dp = std::hypot(
          approach.pose.position.x - robot_x, approach.pose.position.y - robot_y) +
          inside_weight;
        const double da = std::hypot(
          approach_alternate.pose.position.x - robot_x,
          approach_alternate.pose.position.y - robot_y) +
          outside_weight;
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

      std::string pickup_group;
      double group_priority = -std::numeric_limits<double>::infinity();
      for (const auto & rule : policy.pickup_rules) {
        if (!pickup_rule_matches(rule, box_map) ||
          !pickup_rule_active(rule, selected_count_)) {
          continue;
        }
        if (rule.deposit_group.empty() || (rule.last && !is_last_pick)) {
          continue;
        }
        if (rule.priority >= group_priority) {
          group_priority = rule.priority;
          pickup_group = rule.deposit_group;
        }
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
        "alternate pre-grasp %.3f, %.3f (costmap ok=%d, side weights in/out %.3f/%.3f, group=%s)",
        box_map.pose.position.x, box_map.pose.position.y,
        chosen_approach.pose.position.x, chosen_approach.pose.position.y,
        other_approach.pose.position.x, other_approach.pose.position.y,
        other_ok ? 1 : 0, inside_weight, outside_weight,
        pickup_group.empty() ? "-" : pickup_group.c_str());
      setOutput("approach", chosen_approach);
      setOutput("touch", chosen_touch);
      setOutput("approach_alternate", other_approach);
      setOutput("touch_alternate", other_touch);
      setOutput("has_alternate", other_ok);
      setOutput("box_target", box_map);
      // A successful CenterGrasp overwrites this with its live measurement.
      // Keeping a sane default lets a direct Grab at the touch pose proceed.
      setOutput("held_forward", mission_config().approach_offset);
      setOutput("held_lateral", 0.0);
      setOutput("held_yaw", -M_PI / 2.0);
      setOutput("pickup_group", pickup_group);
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
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr scores_sub_;
  std::vector<double> scores_;
  int selected_count_{0};
  std::vector<std::pair<double, double>> attempted_;
};

class SelectDrop : public BT::SyncActionNode
{
public:
  SelectDrop(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::SyncActionNode(name, conf)
  {
    node_ = conf.blackboard->get<nav2::LifecycleNode::SharedPtr>("node");
    init_mission_config(node_.get());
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
        "held_forward", mission_config().drop_robot_offset, "picked box centre ahead of base_link"),
      BT::InputPort<double>(
        "held_lateral", 0.0, "picked box centre left of base_link"),
      BT::InputPort<double>(
        "held_yaw", -M_PI / 2.0, "picked box yaw relative to base_link"),
      BT::InputPort<std::string>(
        "box_policy", "", "YAML pickup/deposit priority policy"),
      BT::InputPort<std::string>(
        "pickup_group", "", "deposit affinity group of the picked box"),
      BT::InputPort<geometry_msgs::msg::PoseStamped>(
        "box_target", "picked box centre in map"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("drop"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("drop_alternate"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("drop_pre"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("drop_pre_alternate"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("drop_box"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("retreat"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("drop_via"),
      BT::OutputPort<bool>("allow_retreat", "do a post-drop backup after the final drop"),
      BT::OutputPort<bool>("has_drop_alternate"),
      BT::OutputPort<int>("drop_index", "selected depot index"),
    };
  }

  BT::NodeStatus tick() override
  {
    std::string spec;
    getInput("drop_config", spec);
    double held_forward = mission_config().drop_robot_offset;
    double held_lateral = 0.0;
    double held_yaw = -M_PI / 2.0;
    getInput("held_forward", held_forward);
    getInput("held_lateral", held_lateral);
    getInput("held_yaw", held_yaw);
    const auto drop_config = parse_drop_config(spec);
    {
      std::lock_guard<std::mutex> lock(completed_drops_mutex);
      used_.assign(completed_drop_indices.begin(), completed_drop_indices.end());
    }
    std::string box_policy_path;
    getInput("box_policy", box_policy_path);
    const BoxPolicy policy = load_box_policy(box_policy_path);
    std::string pickup_group;
    getInput("pickup_group", pickup_group);
    geometry_msgs::msg::PoseStamped selected_box;
    bool selected_box_valid = false;
    if (getInput("box_target", selected_box)) {
      selected_box_valid = true;
    }
    const auto & locations = drop_config.locations;
    const std::string & drop_frame = drop_config.frame;
    constexpr const char * map_frame = "map";  // navigation/costmap frame
    if (locations.empty()) {
      RCLCPP_WARN(node_->get_logger(), "No drop locations configured");
      return BT::NodeStatus::FAILURE;
    }

    std::vector<bool> drop_is_last(locations.size(), false);
    std::vector<std::string> drop_required_side(locations.size(), "");
    std::vector<std::string> drop_group(locations.size(), "");
    for (const auto & rule : policy.drop_rules) {
      if (rule.index < 0 || rule.index >= static_cast<int>(locations.size())) {
        continue;
      }
      if (rule.last) {
        drop_is_last[rule.index] = true;
      }
      if (!rule.required_side.empty()) {
        drop_required_side[rule.index] = rule.required_side;
      }
      if (!rule.group.empty()) {
        drop_group[rule.index] = rule.group;
      }
    }

    geometry_msgs::msg::PoseArray boxes;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      boxes = boxes_;
    }

    double robot_x = 0.0;
    double robot_y = 0.0;
    double robot_yaw = 0.0;
    bool robot_known = false;
    try {
      const auto robot = tf_buffer_->lookupTransform(
        map_frame, "base_link", tf2::TimePointZero);
      robot_x = robot.transform.translation.x;
      robot_y = robot.transform.translation.y;
      robot_yaw = tf2::getYaw(robot.transform.rotation);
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

    std::vector<size_t> location_order(locations.size());
    for (size_t i = 0; i < locations.size(); ++i) {
      location_order[i] = i;
    }
    if (policy.loaded && selected_box_valid) {
      geometry_msgs::msg::PoseStamped selected_map = selected_box;
      if (selected_map.header.frame_id.empty()) {
        selected_map.header.frame_id = map_frame;
      }
      try {
        if (selected_map.header.frame_id != map_frame) {
          selected_map = tf_buffer_->transform(selected_map, map_frame);
        }
      } catch (const tf2::TransformException &) {
        selected_box_valid = false;
      }
      if (selected_box_valid) {
        std::vector<double> distances(locations.size(), 1.0e9);
        std::vector<double> target_ys(locations.size(), 0.0);
        for (size_t i = 0; i < locations.size(); ++i) {
          geometry_msgs::msg::PoseStamped target;
          target.header.frame_id = drop_frame;
          target.pose.position.x = locations[i].x;
          target.pose.position.y = locations[i].y;
          target.pose.orientation.z = std::sin(locations[i].yaw / 2.0);
          target.pose.orientation.w = std::cos(locations[i].yaw / 2.0);
          try {
            const auto target_map = tf_buffer_->transform(target, map_frame);
            distances[i] = std::hypot(
              target_map.pose.position.x - selected_map.pose.position.x,
              target_map.pose.position.y - selected_map.pose.position.y);
            target_ys[i] = target_map.pose.position.y;
          } catch (const tf2::TransformException &) {
            // Keep original order for an inaccessible target.
          }
        }
        // Ungrouped middle pickups use the higher map-side 45-degree depot
        // first.  That keeps the lower 45-degree depot empty until the next
        // lower pickup has been collected.  Grouped pickups still use the
        // nearest matching depot.
        const bool prefer_upper = pickup_group.empty() &&
          mission_config().ungrouped_depot_order != "nearest";
        std::stable_sort(
          location_order.begin(), location_order.end(),
          [&distances, &target_ys, prefer_upper](size_t a, size_t b) {
            return prefer_upper ? target_ys[a] > target_ys[b] : distances[a] < distances[b];
          });
      }
    }

    for (size_t i : location_order) {
      if (std::find(used_.begin(), used_.end(), i) != used_.end()) {
        continue;
      }
      if (drop_is_last[i]) {
        bool nonlast_unused = false;
        for (size_t j = 0; j < locations.size(); ++j) {
          if (std::find(used_.begin(), used_.end(), j) == used_.end() &&
            !drop_is_last[j])
          {
            nonlast_unused = true;
            break;
          }
        }
        if (nonlast_unused) {
          continue;
        }
      }
      // A pickup rule may bind a box to a group of depots.  Grouped depots
      // are reserved for that group and are not silently used by ungrouped
      // pickups.
      if (!pickup_group.empty()) {
        if (drop_group[i] != pickup_group) {
          continue;
        }
      } else if (!drop_group[i].empty()) {
        continue;
      }

      // The list contains box centres. The listed angle is the desired box
      // wall/long-axis direction. Compensate the measured box yaw relative to
      // the base link. Canonicalize to [0, pi) because the box is symmetric,
      // so the primary/alternate side cannot flip between equivalent poses.
      double held_yaw_eff = std::fmod(held_yaw, M_PI);
      if (held_yaw_eff < 0.0) {
        held_yaw_eff += M_PI;
      }
      const double yaw = locations[i].yaw - held_yaw_eff;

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
        target.pose.orientation.z = std::sin(locations[i].yaw / 2.0);
        target.pose.orientation.w = std::cos(locations[i].yaw / 2.0);
        target_map = tf_buffer_->transform(target, map_frame);
      } catch (const tf2::TransformException &) {
        continue;
      }

      const auto drop_clearance = [](const geometry_msgs::msg::PoseStamped & pose) {
          const double x = pose.pose.position.x;
          const double y = pose.pose.position.y;
          return std::min(
            std::min(x - mission_config().table_x_min, mission_config().table_x_max - x),
            std::min(y - mission_config().table_y_min, mission_config().table_y_max - y)) - mission_config().drop_footprint_radius;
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
                box.pose.position.y - target_map.pose.position.y) < mission_config().drop_clearance)
            {
              continue;
            }
            if (std::hypot(
                box.pose.position.x - pose.pose.position.x,
                box.pose.position.y - pose.pose.position.y) < mission_config().drop_clearance)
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

      const std::string required_side = drop_required_side[i];
      const bool required_active = !required_side.empty();
      bool primary_inside = false;
      if (required_active) {
        const double primary_center_distance = std::hypot(
          drop.pose.position.x - mission_config().table_center_x, drop.pose.position.y - mission_config().table_center_y);
        const double alternate_center_distance = std::hypot(
          drop_alternate.pose.position.x - mission_config().table_center_x,
          drop_alternate.pose.position.y - mission_config().table_center_y);
        primary_inside = primary_center_distance < alternate_center_distance;
        bool required_use_alternate = false;
        if (required_side == "alternate") {
          required_use_alternate = true;
        } else if (required_side == "inside") {
          required_use_alternate = !primary_inside;
        } else if (required_side == "outside") {
          required_use_alternate = primary_inside;
        }
        if (required_use_alternate) {
          std::swap(drop_map, drop_alternate_map);
          std::swap(drop_pre_map, drop_pre_alternate_map);
          std::swap(primary_occupied, alternate_occupied);
        }
      } else {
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
          const double primary_yaw_error = std::abs(std::remainder(
            tf2::getYaw(drop_map.pose.orientation) - robot_yaw, 2.0 * M_PI));
          const double alternate_yaw_error = std::abs(std::remainder(
            tf2::getYaw(drop_alternate_map.pose.orientation) - robot_yaw, 2.0 * M_PI));
          const double primary_score = primary_distance + 0.50 * primary_yaw_error -
            0.15 * drop_clearance(drop_map);
          const double alternate_score = alternate_distance + 0.50 * alternate_yaw_error -
            0.15 * drop_clearance(drop_alternate_map);
          if (alternate_score + 0.10 < primary_score) {
            std::swap(drop_map, drop_alternate_map);
            std::swap(drop_pre_map, drop_pre_alternate_map);
          }
        }
      }
      if (primary_occupied) {
        continue;
      }
      const bool has_drop_alternate = !required_active && !alternate_occupied;

      // Choose a post-release retreat point away from the just-placed stack,
      // inside the table and clear of every other detected box.  The fixed
      // reverse backup could otherwise leave the next planning start inside
      // the inflation of a neighbouring deposit.
      geometry_msgs::msg::PoseStamped retreat_map = drop_map;
      {
        const double base_angle = std::atan2(
          drop_map.pose.position.y - target_map.pose.position.y,
          drop_map.pose.position.x - target_map.pose.position.x);
        const double retreat_radii[] = {
          mission_config().drop_robot_offset + 0.30, mission_config().drop_robot_offset + 0.18, mission_config().drop_robot_offset + 0.10};
        double best_angle_cost = 1.0e9;
        double best_fallback_clearance = -1.0;
        geometry_msgs::msg::PoseStamped fallback_retreat = drop_map;
        // Only consider the half-circle behind the box.  A point on the
        // far side would require driving through the just-deposited box.
        for (int k = -6; k <= 6; ++k) {
          const double angle = base_angle + k * (M_PI / 12.0);
          for (double retreat_radius : retreat_radii) {
            const double x = target_map.pose.position.x + retreat_radius * std::cos(angle);
            const double y = target_map.pose.position.y + retreat_radius * std::sin(angle);
            if (x < mission_config().robot_safety_margin + mission_config().escape_edge_margin || x > mission_config().table_x_max - mission_config().robot_safety_margin - 0.02 ||
              y < mission_config().robot_safety_margin + mission_config().escape_edge_margin || y > mission_config().table_y_max - mission_config().robot_safety_margin - 0.02 ||
              costmap_->is_lethal(x, y))
            {
              continue;
            }
            double min_clearance = 1.0e9;
            for (const auto & box : boxes_map) {
              if (std::hypot(
                  box.pose.position.x - target_map.pose.position.x,
                  box.pose.position.y - target_map.pose.position.y) < mission_config().drop_clearance)
              {
                continue;
              }
              min_clearance = std::min(
                min_clearance,
                std::hypot(box.pose.position.x - x, box.pose.position.y - y));
            }
            geometry_msgs::msg::PoseStamped candidate = drop_map;
            candidate.pose.position.x = x;
            candidate.pose.position.y = y;
            if (min_clearance >= 0.50) {
              // Prefer straight behind the deposit, then the shortest radius
              // that still clears the table edge.
              const double deviation = std::abs(std::remainder(angle - base_angle, 2.0 * M_PI));
              if (deviation < best_angle_cost - 1.0e-6) {
                best_angle_cost = deviation;
                retreat_map = candidate;
              }
            } else if (min_clearance > best_fallback_clearance) {
              best_fallback_clearance = min_clearance;
              fallback_retreat = candidate;
            }
          }
        }
        if (best_angle_cost > 1.0e8 && best_fallback_clearance >= 0.0) {
          retreat_map = fallback_retreat;
        }
      }

      const bool final_drop = used_.size() + 1 >= locations.size();
      if (final_drop) {
        // The last placement completes the wall.  Stay on the required side
        // instead of retreating away from it, so the robot finishes inside.
        retreat_map = drop_map;
      }
      geometry_msgs::msg::PoseStamped drop_via = drop_map;
      setOutput("drop", drop_map);
      setOutput("drop_alternate", drop_alternate_map);
      setOutput("drop_pre", drop_pre_map);
      setOutput("drop_pre_alternate", drop_pre_alternate_map);
      setOutput("drop_box", target_map);
      setOutput("retreat", retreat_map);
      setOutput("drop_via", drop_via);
      setOutput("allow_retreat", !final_drop);
      setOutput("has_drop_alternate", has_drop_alternate);
      setOutput("drop_index", static_cast<int>(i));
      RCLCPP_INFO(
        node_->get_logger(),
        "Selected drop location %zu (box %.3f, %.3f; robot %.3f, %.3f); "
        "primary yaw %.2f, alternate yaw %.2f; clearance %.2f/%.2f; "
        "held fwd %.3f lat %.3f required_side=%s group=%s has_alternate=%d",
        i, locations[i].x, locations[i].y,
        drop_map.pose.position.x, drop_map.pose.position.y,
        tf2::getYaw(drop_map.pose.orientation),
        tf2::getYaw(drop_alternate_map.pose.orientation),
        primary_clearance, alternate_clearance, held_forward, held_lateral,
        required_side.empty() ? "any" : required_side.c_str(),
        pickup_group.empty() ? "-" : pickup_group.c_str(),
        has_drop_alternate ? 1 : 0);
      RCLCPP_INFO(
        node_->get_logger(),
        "Retreat point %.3f, %.3f", retreat_map.pose.position.x,
        retreat_map.pose.position.y);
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
    init_mission_config(node_.get());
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
    const double margin = std::max(min_margin_, mission_config().robot_safety_margin);
    if (goal_.pose.position.x < margin || goal_.pose.position.x > 3.0 - margin ||
      goal_.pose.position.y < margin || goal_.pose.position.y > 2.0 - margin)
    {
      RCLCPP_WARN(node_->get_logger(), "DriveToGoal target outside safe table area");
      return BT::NodeStatus::FAILURE;
    }
    start_ = std::chrono::steady_clock::now();
    start_checked_ = false;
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
    const double margin = std::max(min_margin_, mission_config().robot_safety_margin);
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
    init_mission_config(node_.get());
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
      BT::InputPort<double>("yaw_tolerance", 0.05, "heading tolerance"),
      BT::InputPort<double>("timeout", 5.0, "seconds"),
      BT::InputPort<geometry_msgs::msg::PoseStamped>("box", "selected box fallback"),
      BT::OutputPort<double>("held_forward", "measured box centre ahead of base_link"),
      BT::OutputPort<double>("held_lateral", "measured box centre left of base_link"),
      BT::OutputPort<double>("held_yaw", "measured box yaw relative to base_link"),
    };
  }

  BT::NodeStatus onStart() override
  {
    getInput("offset", offset_);
    getInput("tolerance", tolerance_);
    getInput("yaw_tolerance", yaw_tolerance_);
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

    // Square the robot to the box face that is currently nearest the cup.
    // A vacuum grab is locked in by a fixed joint, so do not attach at an
    // arbitrary approach angle.  Only the heading is corrected here; the
    // measured forward/lateral offset is still preserved.
    const double box_yaw = tf2::getYaw(best_pose.orientation);
    const double to_robot = std::atan2(
      pose_.position.y - best_pose.position.y,
      pose_.position.x - best_pose.position.x);
    double face_normal = box_yaw;
    double best_alignment = -2.0;
    for (int k : {1, 3}) {
      const double candidate = box_yaw + k * (M_PI / 2.0);
      const double alignment = std::cos(candidate - to_robot);
      if (alignment > best_alignment) {
        best_alignment = alignment;
        face_normal = candidate;
      }
    }
    const double desired_yaw = std::remainder(face_normal + M_PI, 2.0 * M_PI);
    const double yaw_error = std::remainder(desired_yaw - yaw, 2.0 * M_PI);

    if (std::abs(lateral) < tolerance_ &&
      std::abs(forward - offset_) < tolerance_ &&
      std::abs(yaw_error) < yaw_tolerance_)
    {
      stop();
      setOutput("held_forward", forward);
      setOutput("held_lateral", lateral);
      setOutput(
        "held_yaw", std::remainder(tf2::getYaw(best_pose.orientation) - yaw, 2.0 * M_PI));
      RCLCPP_INFO(
        node_->get_logger(), "CenterGrasp aligned lateral %.3f forward %.3f yaw_error %.3f",
        lateral, forward, yaw_error);
      return BT::NodeStatus::SUCCESS;
    }

    geometry_msgs::msg::TwistStamped cmd;
    cmd.header.stamp = node_->now();
    cmd.header.frame_id = "base_link";
    cmd.twist.linear.x = std::clamp(0.8 * (forward - offset_), -0.05, 0.05);
    cmd.twist.linear.y = std::clamp(0.8 * lateral, -0.05, 0.05);
    cmd.twist.angular.z = std::clamp(1.2 * yaw_error, -0.6, 0.6);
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
  double yaw_tolerance_{0.05};
  double timeout_{5.0};
  std::chrono::steady_clock::time_point start_{};
};

class MeasureHeld : public BT::SyncActionNode
{
public:
  MeasureHeld(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::SyncActionNode(name, conf)
  {
    node_ = conf.blackboard->get<nav2::LifecycleNode::SharedPtr>("node");
    init_mission_config(node_.get());
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<geometry_msgs::msg::PoseStamped>("box", "grasped box target in map"),
      BT::OutputPort<double>("held_forward", "box centre ahead of base_link"),
      BT::OutputPort<double>("held_lateral", "box centre left of base_link"),
      BT::OutputPort<double>("held_yaw", "box yaw relative to base_link"),
    };
  }

  BT::NodeStatus tick() override
  {
    geometry_msgs::msg::PoseStamped box;
    if (!getInput("box", box)) {
      return BT::NodeStatus::FAILURE;
    }
    try {
      const auto tf = tf_buffer_->lookupTransform("map", "base_link", tf2::TimePointZero);
      const double robot_yaw = tf2::getYaw(tf.transform.rotation);
      const double dx = box.pose.position.x - tf.transform.translation.x;
      const double dy = box.pose.position.y - tf.transform.translation.y;
      const double forward = std::cos(robot_yaw) * dx + std::sin(robot_yaw) * dy;
      const double lateral = -std::sin(robot_yaw) * dx + std::cos(robot_yaw) * dy;
      const double held_yaw = std::remainder(
        tf2::getYaw(box.pose.orientation) - robot_yaw, 2.0 * M_PI);
      setOutput("held_forward", forward);
      setOutput("held_lateral", lateral);
      setOutput("held_yaw", held_yaw);
      RCLCPP_INFO(
        node_->get_logger(),
        "Measured held offset fwd %.3f lat %.3f yaw %.3f", forward, lateral, held_yaw);
      return BT::NodeStatus::SUCCESS;
    } catch (const tf2::TransformException &) {
      return BT::NodeStatus::FAILURE;
    }
  }

private:
  nav2::LifecycleNode::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

class SetCorrectedHeld : public BT::SyncActionNode
{
public:
  SetCorrectedHeld(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::SyncActionNode(name, conf) {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("held_lateral", 0.0, "measured lateral offset"),
      BT::InputPort<double>(
        "drop_offset", bnav::MissionSettings{}.drop_robot_offset,
        "expected box-centre held offset after vacuum correction"),
      BT::OutputPort<double>("held_forward", "corrected held forward offset"),
      BT::OutputPort<double>("held_yaw", "corrected held yaw"),
    };
  }

  BT::NodeStatus tick() override
  {
    double lateral = 0.0;
    double drop_offset = mission_config().drop_robot_offset;
    getInput("held_lateral", lateral);
    getInput("drop_offset", drop_offset);
    // The vacuum plugin places the long face 55 mm ahead of the cup link,
    // which is 0.160 m ahead of base_link, and turns the long axis across
    // the robot heading.
    setOutput("held_forward", drop_offset);
    setOutput("held_yaw", M_PI / 2.0);
    return BT::NodeStatus::SUCCESS;
  }
};

class PickupClearanceOk : public BT::SyncActionNode
{
public:
  PickupClearanceOk(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::SyncActionNode(name, conf)
  {
    node_ = conf.blackboard->get<nav2::LifecycleNode::SharedPtr>("node");
    init_mission_config(node_.get());
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  }

  static BT::PortsList providedPorts() {return {};}

  BT::NodeStatus tick() override
  {
    try {
      const auto tf = tf_buffer_->lookupTransform("map", "base_link", tf2::TimePointZero);
      const double x = tf.transform.translation.x;
      const double y = tf.transform.translation.y;
      const double yaw = tf2::getYaw(tf.transform.rotation);
      const double c = std::cos(yaw);
      const double s = std::sin(yaw);
      const std::pair<double, double> held_points[] = {
        {0.270, 0.160}, {0.270, -0.160}, {0.160, -0.160}, {0.160, -0.140},
        {-0.160, -0.140}, {-0.160, 0.140}, {0.160, 0.140}, {0.160, 0.160}};
      const double edge = mission_config().pickup_edge_clearance;
      for (const auto & point : held_points) {
        const double wx = x + c * point.first - s * point.second;
        const double wy = y + s * point.first + c * point.second;
        if (wx < edge || wx > mission_config().table_x_max - edge ||
          wy < edge || wy > mission_config().table_y_max - edge)
        {
          RCLCPP_INFO(
            node_->get_logger(),
            "Held footprint leaves table at %.2f, %.2f; clearing edge before drop",
            wx, wy);
          return BT::NodeStatus::FAILURE;
        }
      }
      return BT::NodeStatus::SUCCESS;
    } catch (const tf2::TransformException &) {
      return BT::NodeStatus::FAILURE;
    }
  }

private:
  nav2::LifecycleNode::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

class RequireSelectedObstacle : public BT::SyncActionNode
{
public:
  RequireSelectedObstacle(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::SyncActionNode(name, conf)
  {
    node_ = conf.blackboard->get<nav2::LifecycleNode::SharedPtr>("node");
    init_mission_config(node_.get());
    sub_node_ = std::make_shared<rclcpp::Node>("require_selected_obstacle_sub_node");
    costmap_ = std::make_shared<CostmapCache>(sub_node_);
    sub_executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    sub_executor_->add_node(sub_node_);
    sub_thread_ = std::thread([this]() {sub_executor_->spin();});
  }

  ~RequireSelectedObstacle() override
  {
    sub_executor_->cancel();
    if (sub_thread_.joinable()) {
      sub_thread_.join();
    }
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<geometry_msgs::msg::PoseStamped>("box_target"),
      BT::InputPort<double>("timeout", 2.5, "seconds to wait for live box obstacle"),
    };
  }

  BT::NodeStatus tick() override
  {
    geometry_msgs::msg::PoseStamped target;
    double timeout = 2.5;
    if (!getInput("box_target", target)) {
      return BT::NodeStatus::FAILURE;
    }
    getInput("timeout", timeout);
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(timeout);
    while (std::chrono::steady_clock::now() < deadline) {
      if (costmap_->ready()) {
        bool observed = false;
        for (double dx : {-0.06, 0.0, 0.06}) {
          for (double dy : {-0.06, 0.0, 0.06}) {
            if (costmap_->is_lethal(
                target.pose.position.x + dx, target.pose.position.y + dy))
            {
              observed = true;
              break;
            }
          }
          if (observed) {
            break;
          }
        }
        if (observed) {
          return BT::NodeStatus::SUCCESS;
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    RCLCPP_WARN(
      node_->get_logger(),
      "Selected box is not in the live costmap at %.2f, %.2f; refusing alternate-side route",
      target.pose.position.x, target.pose.position.y);
    return BT::NodeStatus::FAILURE;
  }

private:
  nav2::LifecycleNode::SharedPtr node_;
  rclcpp::Node::SharedPtr sub_node_;
  std::shared_ptr<CostmapCache> costmap_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> sub_executor_;
  std::thread sub_thread_;
};

class SelectEscape : public BT::SyncActionNode
{
public:
  SelectEscape(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::SyncActionNode(name, conf)
  {
    node_ = conf.blackboard->get<nav2::LifecycleNode::SharedPtr>("node");
    init_mission_config(node_.get());
    sub_node_ = std::make_shared<rclcpp::Node>("select_escape_sub_node");
    costmap_ = std::make_shared<CostmapCache>(sub_node_);
    sub_executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    sub_executor_->add_node(sub_node_);
    sub_thread_ = std::thread([this]() {sub_executor_->spin();});
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  }

  ~SelectEscape() override
  {
    sub_executor_->cancel();
    if (sub_thread_.joinable()) {
      sub_thread_.join();
    }
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("distance", 0.25, "metres to move to clearer space"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("escape", "clear escape pose"),
    };
  }

  BT::NodeStatus tick() override
  {
    double distance = 0.25;
    getInput("distance", distance);
    if (!costmap_->ready()) {
      return BT::NodeStatus::FAILURE;
    }
    geometry_msgs::msg::PoseStamped escape;
    try {
      const auto tf = tf_buffer_->lookupTransform("map", "base_link", tf2::TimePointZero);
      const double x = tf.transform.translation.x;
      const double y = tf.transform.translation.y;
      const double yaw = tf2::getYaw(tf.transform.rotation);
      escape.header.frame_id = "map";
      escape.header.stamp = node_->now();
      escape.pose.position.z = 0.0;
      escape.pose.orientation = tf.transform.rotation;
      double best_score = 1.0e9;
      const double edge = mission_config().robot_safety_margin +
        mission_config().escape_edge_margin;
      // Start at the requested minimum stand-off, then try progressively
      // farther points.  A tight finished wall can leave every point at the
      // nominal distance still inside the global inflation; the planner will
      // then reject the robot's current start as occupied.  The longer search
      // finds a genuinely low-cost cell while still preferring the shortest
      // escape that clears the start.
      for (int k = 0; k < 36; ++k) {
        const double angle = 2.0 * M_PI * k / 36.0;
        for (double radius = std::max(0.20, distance);
          radius <= 0.55 + 1.0e-6; radius += 0.10)
        {
          const double tx = x + radius * std::cos(angle);
          const double ty = y + radius * std::sin(angle);
          if (tx < edge || tx > mission_config().table_x_max - edge ||
            ty < edge || ty > mission_config().table_y_max - edge)
          {
            continue;
          }
          double max_cost = 0.0;
          bool hard_blocked = false;
          for (int step = 1; step <= 10; ++step) {
            const double t = radius * static_cast<double>(step) / 10.0;
            const int cost = costmap_->cost_at(
              x + t * std::cos(angle), y + t * std::sin(angle));
            max_cost = std::max(max_cost, static_cast<double>(cost));
            // The intentional start escape may pass through the robot's own
            // inflated cell, but must not drive through a later hard obstacle.
            if (t > 0.25 && cost >= 99) {
              hard_blocked = true;
              break;
            }
          }
          if (hard_blocked) {
            continue;
          }
          const int endpoint_cost = costmap_->cost_at(tx, ty);
          const double deviation = std::abs(
            std::remainder(angle - (yaw + M_PI), 2.0 * M_PI));
          const double score = 3.0 * endpoint_cost + max_cost +
            2.0 * deviation + 0.5 * radius;
          if (score < best_score) {
            best_score = score;
            escape.pose.position.x = tx;
            escape.pose.position.y = ty;
          }
        }
      }
      if (best_score > 1.0e8) {
        // No perfect candidate.  Still move straight away from the robot's
        // heading (or toward the table centre if that would leave the table)
        // instead of leaving the robot beside the box.
        geometry_msgs::msg::PoseStamped fallback;
        fallback.header = escape.header;
        fallback.pose.orientation = escape.pose.orientation;
        const double reverse_angle = yaw + M_PI;
        const double edge = mission_config().robot_safety_margin + mission_config().escape_edge_margin;
        double fx = x + 0.18 * std::cos(reverse_angle);
        double fy = y + 0.18 * std::sin(reverse_angle);
        if (fx < edge || fx > mission_config().table_x_max - edge ||
          fy < edge || fy > mission_config().table_y_max - edge)
        {
          const double to_center = std::atan2(
            mission_config().table_center_y - y, mission_config().table_center_x - x);
          fx = x + 0.18 * std::cos(to_center);
          fy = y + 0.18 * std::sin(to_center);
        }
        fallback.pose.position.x = std::clamp(fx, edge, mission_config().table_x_max - edge);
        fallback.pose.position.y = std::clamp(fy, edge, mission_config().table_y_max - edge);
        setOutput("escape", fallback);
        RCLCPP_WARN(
          node_->get_logger(), "No perfect escape; using straight-away fallback %.2f, %.2f",
          fallback.pose.position.x, fallback.pose.position.y);
        return BT::NodeStatus::SUCCESS;
      }
      setOutput("escape", escape);
      RCLCPP_INFO(
        node_->get_logger(), "Selected escape %.2f, %.2f (score %.1f)",
        escape.pose.position.x, escape.pose.position.y, best_score);
      return BT::NodeStatus::SUCCESS;
    } catch (const tf2::TransformException &) {
      return BT::NodeStatus::FAILURE;
    }
  }

private:
  nav2::LifecycleNode::SharedPtr node_;
  rclcpp::Node::SharedPtr sub_node_;
  std::shared_ptr<CostmapCache> costmap_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> sub_executor_;
  std::thread sub_thread_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

class AlwaysSucceed : public BT::SyncActionNode
{
public:
  AlwaysSucceed(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::SyncActionNode(name, conf) {}

  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus tick() override {return BT::NodeStatus::SUCCESS;}
};

class HasRetreat : public BT::ConditionNode
{
public:
  HasRetreat(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::ConditionNode(name, conf) {}

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<bool>("allow_retreat", true, "post-drop backup allowed")};
  }

  BT::NodeStatus tick() override
  {
    bool allow = false;
    getInput("allow_retreat", allow);
    return allow ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
};

class CountDrop : public BT::SyncActionNode
{
public:
  CountDrop(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::SyncActionNode(name, conf)
  {
    node_ = conf.blackboard->get<nav2::LifecycleNode::SharedPtr>("node");
    init_mission_config(node_.get());
    deposited_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>(
      "/box_mission/deposited_box", 10);
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::BidirectionalPort<int>("drop_count", 0, "successful drops"),
      BT::InputPort<geometry_msgs::msg::PoseStamped>("drop_box"),
      BT::InputPort<int>("drop_index", -1, "confirmed depot index"),
    };
  }

  BT::NodeStatus tick() override
  {
    int count = 0;
    int drop_index = -1;
    getInput("drop_count", count);
    getInput("drop_index", drop_index);
    if (drop_index >= 0) {
      std::lock_guard<std::mutex> lock(completed_drops_mutex);
      if (std::find(
          completed_drop_indices.begin(), completed_drop_indices.end(),
          static_cast<size_t>(drop_index)) == completed_drop_indices.end())
      {
        completed_drop_indices.push_back(static_cast<size_t>(drop_index));
      }
    }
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

class RetryPause : public BT::StatefulActionNode
{
public:
  RetryPause(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::StatefulActionNode(name, conf) {}

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<int>("msec", 2000, "pause before the next retry")};
  }

  BT::NodeStatus onStart() override
  {
    getInput("msec", msec_);
    started_ = std::chrono::steady_clock::now();
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    if (std::chrono::duration<double>(
        std::chrono::steady_clock::now() - started_).count() * 1000.0 >= msec_)
    {
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override {}

private:
  int msec_{2000};
  std::chrono::steady_clock::time_point started_{};
};

class HoldingBox : public BT::ConditionNode
{
public:
  HoldingBox(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::ConditionNode(name, conf)
  {
    node_ = conf.blackboard->get<nav2::LifecycleNode::SharedPtr>("node");
    sub_node_ = rclcpp::Node::make_shared("holding_box_observer");
    attached_sub_ = sub_node_->create_subscription<std_msgs::msg::Bool>(
      "/vacuum/front/attached", rclcpp::QoS(10),
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        attached_.store(msg->data);
      });
    sub_executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    sub_executor_->add_node(sub_node_);
    sub_thread_ = std::thread([this]() {sub_executor_->spin();});
  }

  ~HoldingBox() override
  {
    sub_executor_->cancel();
    if (sub_thread_.joinable()) {
      sub_thread_.join();
    }
  }

  static BT::PortsList providedPorts() {return {};}

  BT::NodeStatus tick() override
  {
    return attached_.load() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  nav2::LifecycleNode::SharedPtr node_;
  rclcpp::Node::SharedPtr sub_node_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr attached_sub_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> sub_executor_;
  std::thread sub_thread_;
  std::atomic<bool> attached_{false};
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
  factory.registerNodeType<MeasureHeld>("MeasureHeld");
  factory.registerNodeType<HasRetreat>("HasRetreat");
  factory.registerNodeType<SelectEscape>("SelectEscape");
  factory.registerNodeType<RequireSelectedObstacle>("RequireSelectedObstacle");
  factory.registerNodeType<PickupClearanceOk>("PickupClearanceOk");
  factory.registerNodeType<SetCorrectedHeld>("SetCorrectedHeld");
  factory.registerNodeType<AlwaysSucceed>("AlwaysSucceed");
  factory.registerNodeType<HoldingBox>("HoldingBox");
  factory.registerNodeType<RetryPause>("RetryPause");
  factory.registerNodeType<Grab>("Grab");
}
