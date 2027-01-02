#ifndef BNAV_MISSION_SETTINGS_HPP_
#define BNAV_MISSION_SETTINGS_HPP_

#include <iostream>
#include <string>

#include <yaml-cpp/yaml.h>

namespace bnav
{

// Mission geometry and ordering defaults.  Values are overridden by the
// "mission" section of the YAML file passed as the box_policy launch argument.
struct MissionSettings
{
  double approach_offset{0.225};
  double pre_grasp_distance{0.20};
  double attempt_tolerance{0.08};
  double drop_clearance{0.25};
  double drop_robot_offset{0.215};
  double drop_footprint_radius{0.33};
  double deposited_clearance{0.30};
  double pickup_edge_clearance{0.12};
  double escape_edge_margin{0.02};
  double robot_safety_margin{0.20};
  double table_x_min{0.0};
  double table_x_max{3.0};
  double table_y_min{0.0};
  double table_y_max{2.0};
  double table_center_x{1.5};
  double table_center_y{1.0};
  // "upper_first" keeps the higher map-side 45 degree depot free until the
  // corresponding lower pickup; "nearest" orders by the selected box.
  std::string ungrouped_depot_order{"upper_first"};
};

inline MissionSettings load_mission_settings(const std::string & path)
{
  MissionSettings settings;
  try {
    const YAML::Node root = YAML::LoadFile(path);
    const auto mission = root["mission"];
    if (!mission) {
      return settings;
    }
    if (const auto table = mission["table"]) {
      settings.table_x_min = table["x_min"].as<double>(settings.table_x_min);
      settings.table_x_max = table["x_max"].as<double>(settings.table_x_max);
      settings.table_y_min = table["y_min"].as<double>(settings.table_y_min);
      settings.table_y_max = table["y_max"].as<double>(settings.table_y_max);
      settings.table_center_x = table["center_x"].as<double>(settings.table_center_x);
      settings.table_center_y = table["center_y"].as<double>(settings.table_center_y);
    }
    if (const auto geometry = mission["geometry"]) {
      settings.approach_offset =
        geometry["approach_offset"].as<double>(settings.approach_offset);
      settings.pre_grasp_distance =
        geometry["pre_grasp_distance"].as<double>(settings.pre_grasp_distance);
      settings.attempt_tolerance =
        geometry["attempt_tolerance"].as<double>(settings.attempt_tolerance);
      settings.drop_clearance =
        geometry["drop_clearance"].as<double>(settings.drop_clearance);
      settings.drop_robot_offset =
        geometry["drop_robot_offset"].as<double>(settings.drop_robot_offset);
      settings.drop_footprint_radius =
        geometry["drop_footprint_radius"].as<double>(settings.drop_footprint_radius);
      settings.deposited_clearance =
        geometry["deposited_clearance"].as<double>(settings.deposited_clearance);
      settings.pickup_edge_clearance =
        geometry["pickup_edge_clearance"].as<double>(settings.pickup_edge_clearance);
      settings.escape_edge_margin =
        geometry["escape_edge_margin"].as<double>(settings.escape_edge_margin);
      settings.robot_safety_margin =
        geometry["robot_safety_margin"].as<double>(settings.robot_safety_margin);
    }
    if (const auto navigation = mission["navigation"]) {
      settings.ungrouped_depot_order = navigation["ungrouped_depot_order"].as<std::string>(
        settings.ungrouped_depot_order);
    }
  } catch (const std::exception & exc) {
    std::cerr << "mission settings: cannot load '" << path << "': " << exc.what() << std::endl;
  }
  return settings;
}

}  // namespace bnav

#endif  // BNAV_MISSION_SETTINGS_HPP_
