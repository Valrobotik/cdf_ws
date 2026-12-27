cmake_minimum_required(VERSION 3.16)
project(aruco_pose_estimation)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)
#find_package(open3d REQUIRED)
#find_package(numpy REQUIRED)
#find_package(cv2 REQUIRED)
#find_package(cv_bridge REQUIRED)
#find_package(tf_transformations REQUIRED)
find_package(aruco_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d aruco)

# C++ detector node
add_executable(aruco_detector_cpp src/aruco_detector_cpp.cpp)
target_compile_options(aruco_detector_cpp PRIVATE -O3)
target_include_directories(aruco_detector_cpp PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(aruco_detector_cpp
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  sensor_msgs::sensor_msgs__rosidl_typesupport_cpp
  geometry_msgs::geometry_msgs__rosidl_typesupport_cpp
  cv_bridge::cv_bridge
  aruco_interfaces::aruco_interfaces__rosidl_typesupport_cpp
  ${OpenCV_LIBS})

# Install Python modules
ament_python_install_package(${PROJECT_NAME})

# Install Python executables
install(TARGETS aruco_detector_cpp
    DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
    scripts/aruco_calibrator.py
    scripts/aruco_boxes.py
    scripts/aruco_robot.py
    scripts/aruco_visualizer.py
    DESTINATION lib/${PROJECT_NAME}
)

# Install directories
install(DIRECTORY
    launch rviz config
    DESTINATION share/${PROJECT_NAME}
)
ament_package()