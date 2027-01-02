cmake_minimum_required(VERSION 3.20)
project(bnav)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)
find_package(nav2_behavior_tree REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(nav2_ros_common REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(yaml-cpp REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/box_obstacles_node.py
  scripts/dynamic_footprint_node.py
  scripts/bt_timing.py
  scripts/vacuum_stub.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  launch
  maps
  bt
  DESTINATION share/${PROJECT_NAME}
)

add_library(random_pose_in_square_bt_node SHARED src/random_pose_in_square.cpp)
target_include_directories(random_pose_in_square_bt_node PRIVATE include)
target_link_libraries(random_pose_in_square_bt_node
  behaviortree_cpp::behaviortree_cpp
  geometry_msgs::geometry_msgs__rosidl_typesupport_cpp
)
install(TARGETS random_pose_in_square_bt_node
  LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)

add_library(box_mission_bt_nodes SHARED src/box_mission_bt_nodes.cpp)
target_include_directories(box_mission_bt_nodes PRIVATE include)
target_link_libraries(box_mission_bt_nodes
  nav2_behavior_tree::nav2_behavior_tree
  behaviortree_cpp::behaviortree_cpp
  tf2_ros::tf2_ros
  tf2_geometry_msgs::tf2_geometry_msgs
  std_srvs::std_srvs__rosidl_typesupport_cpp
  geometry_msgs::geometry_msgs__rosidl_typesupport_cpp
  rclcpp::rclcpp
  yaml-cpp)
install(TARGETS box_mission_bt_nodes
  LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)

add_executable(alternate_goals_mission src/alternate_goals_mission_node.cpp)
target_include_directories(alternate_goals_mission PRIVATE include)
target_link_libraries(alternate_goals_mission
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  nav2_msgs::nav2_msgs__rosidl_typesupport_cpp
  std_srvs::std_srvs__rosidl_typesupport_cpp
  nav2_behavior_tree::nav2_behavior_tree
  nav2_ros_common::nav2_ros_common
  ament_index_cpp::ament_index_cpp
  yaml-cpp
)
install(TARGETS alternate_goals_mission DESTINATION lib/${PROJECT_NAME})

add_library(bnav_box_layer SHARED src/box_layer.cpp)
target_compile_features(bnav_box_layer PUBLIC cxx_std_17)
target_include_directories(bnav_box_layer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(bnav_box_layer
  nav2_costmap_2d::nav2_costmap_2d_core
  nav_msgs::nav_msgs__rosidl_typesupport_cpp
  tf2::tf2
  tf2_ros::tf2_ros
  rclcpp::rclcpp
  pluginlib::pluginlib)
pluginlib_export_plugin_description_file(nav2_costmap_2d bnav_box_layer.xml)
install(TARGETS bnav_box_layer
  LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
install(FILES bnav_box_layer.xml DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
