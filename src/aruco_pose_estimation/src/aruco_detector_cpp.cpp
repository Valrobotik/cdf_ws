#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/image_encodings.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "cv_bridge/cv_bridge.hpp"
#include "opencv2/aruco.hpp"
#include "opencv2/calib3d.hpp"
#include "opencv2/imgproc.hpp"
#include "aruco_interfaces/msg/aruco_markers.hpp"

namespace
{
using CallbackReturn =
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

geometry_msgs::msg::Quaternion quaternion_from_rotation(const cv::Mat & rotation)
{
  const double m00 = rotation.at<double>(0, 0), m01 = rotation.at<double>(0, 1),
    m02 = rotation.at<double>(0, 2);
  const double m10 = rotation.at<double>(1, 0), m11 = rotation.at<double>(1, 1),
    m12 = rotation.at<double>(1, 2);
  const double m20 = rotation.at<double>(2, 0), m21 = rotation.at<double>(2, 1),
    m22 = rotation.at<double>(2, 2);
  double x = 0.0, y = 0.0, z = 0.0, w = 1.0;
  const double trace = m00 + m11 + m22;
  if (trace > 0.0) {
    const double s = std::sqrt(trace + 1.0) * 2.0;
    w = 0.25 * s;
    x = (m21 - m12) / s;
    y = (m02 - m20) / s;
    z = (m10 - m01) / s;
  } else if (m00 > m11 && m00 > m22) {
    const double s = std::sqrt(1.0 + m00 - m11 - m22) * 2.0;
    w = (m21 - m12) / s;
    x = 0.25 * s;
    y = (m01 + m10) / s;
    z = (m02 + m20) / s;
  } else if (m11 > m22) {
    const double s = std::sqrt(1.0 + m11 - m00 - m22) * 2.0;
    w = (m02 - m20) / s;
    x = (m01 + m10) / s;
    y = 0.25 * s;
    z = (m12 + m21) / s;
  } else {
    const double s = std::sqrt(1.0 + m22 - m00 - m11) * 2.0;
    w = (m10 - m01) / s;
    x = (m02 + m20) / s;
    y = (m12 + m21) / s;
    z = 0.25 * s;
  }
  const double norm = std::sqrt(x * x + y * y + z * z + w * w);
  geometry_msgs::msg::Quaternion q;
  if (norm > 1e-12) {
    q.x = x / norm;
    q.y = y / norm;
    q.z = z / norm;
    q.w = w / norm;
  } else {
    q.w = 1.0;
  }
  return q;
}

int dictionary_id(const std::string & name)
{
  if (name == "DICT_4X4_50") {return cv::aruco::DICT_4X4_50;}
  if (name == "DICT_4X4_100") {return cv::aruco::DICT_4X4_100;}
  if (name == "DICT_4X4_250") {return cv::aruco::DICT_4X4_250;}
  if (name == "DICT_4X4_1000") {return cv::aruco::DICT_4X4_1000;}
  if (name == "DICT_5X5_50") {return cv::aruco::DICT_5X5_50;}
  if (name == "DICT_5X5_100") {return cv::aruco::DICT_5X5_100;}
  if (name == "DICT_5X5_250") {return cv::aruco::DICT_5X5_250;}
  if (name == "DICT_5X5_1000") {return cv::aruco::DICT_5X5_1000;}
  if (name == "DICT_6X6_50") {return cv::aruco::DICT_6X6_50;}
  if (name == "DICT_6X6_100") {return cv::aruco::DICT_6X6_100;}
  if (name == "DICT_6X6_250") {return cv::aruco::DICT_6X6_250;}
  if (name == "DICT_6X6_1000") {return cv::aruco::DICT_6X6_1000;}
  if (name == "DICT_7X7_50") {return cv::aruco::DICT_7X7_50;}
  if (name == "DICT_7X7_100") {return cv::aruco::DICT_7X7_100;}
  if (name == "DICT_7X7_250") {return cv::aruco::DICT_7X7_250;}
  if (name == "DICT_7X7_1000") {return cv::aruco::DICT_7X7_1000;}
  if (name == "DICT_ARUCO_ORIGINAL") {return cv::aruco::DICT_ARUCO_ORIGINAL;}
  if (name == "DICT_APRILTAG_16h5") {return cv::aruco::DICT_APRILTAG_16h5;}
  if (name == "DICT_APRILTAG_25h9") {return cv::aruco::DICT_APRILTAG_25h9;}
  if (name == "DICT_APRILTAG_36h10") {return cv::aruco::DICT_APRILTAG_36h10;}
  if (name == "DICT_APRILTAG_36h11") {return cv::aruco::DICT_APRILTAG_36h11;}
  return -1;
}
}  // namespace

class ArucoDetector : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit ArucoDetector(const rclcpp::NodeOptions & options)
  : rclcpp_lifecycle::LifecycleNode("aruco_detector", options)
  {
    marker_size_ = declare_parameter<double>("marker_size", 0.071);
    dictionary_name_ = declare_parameter<std::string>("aruco_dictionary_id", "DICT_4X4_50");
    image_topic_ = declare_parameter<std::string>("image_topic", "/mcc/camera/image_raw");
    camera_info_topic_ = declare_parameter<std::string>(
      "camera_info_topic", "/mcc/camera/camera_info");
    camera_frame_ = declare_parameter<std::string>("camera_frame", "camera_link_optical");
    markers_topic_ = declare_parameter<std::string>("detected_markers_topic", "/aruco/markers");
    detection_max_width_ = declare_parameter<int>("detection_max_width", 1920);
    detection_adaptive_thresh_max_ = declare_parameter<int>("detection_adaptive_thresh_max", 13);
    declare_parameter<bool>("use_depth_input", false);
    declare_parameter<std::string>(
      "depth_image_topic", "/camera/aligned_depth_to_color/image_raw");

    markers_pub_ = create_publisher<aruco_interfaces::msg::ArucoMarkers>(markers_topic_, 10);
    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      camera_info_topic_, rclcpp::QoS(10),
      [this](sensor_msgs::msg::CameraInfo::SharedPtr msg) {on_camera_info(std::move(msg));});
    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      image_topic_, rclcpp::QoS(10),
      [this](sensor_msgs::msg::Image::SharedPtr msg) {on_image(std::move(msg));});
    RCLCPP_INFO(
      get_logger(), "C++ ArUco detector: dictionary=%s, max_width=%d",
      dictionary_name_.c_str(), detection_max_width_);
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    const int id = dictionary_id(dictionary_name_);
    if (id < 0) {
      RCLCPP_ERROR(get_logger(), "Unknown ArUco dictionary: %s", dictionary_name_.c_str());
      return CallbackReturn::FAILURE;
    }
    dictionary_ = cv::aruco::getPredefinedDictionary(id);
    cv::aruco::DetectorParameters params;
    params.adaptiveThreshWinSizeMax = detection_adaptive_thresh_max_;
    detector_ = std::make_unique<cv::aruco::ArucoDetector>(dictionary_, params);
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override
  {
    const auto ret = rclcpp_lifecycle::LifecycleNode::on_activate(state);
    active_ = true;
    RCLCPP_INFO(get_logger(), "C++ ArUco detector active");
    return ret;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override
  {
    active_ = false;
    return rclcpp_lifecycle::LifecycleNode::on_deactivate(state);
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override
  {
    active_ = false;
    detector_.reset();
    return CallbackReturn::SUCCESS;
  }

private:
  void on_camera_info(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
  {
    camera_matrix_ = cv::Mat(3, 3, CV_64F);
    for (int i = 0; i < 9; ++i) {
      camera_matrix_.at<double>(i / 3, i % 3) = msg->k[i];
    }
    distortion_ = cv::Mat(1, static_cast<int>(msg->d.size()), CV_64F);
    for (size_t i = 0; i < msg->d.size(); ++i) {
      distortion_.at<double>(0, static_cast<int>(i)) = msg->d[i];
    }
    have_info_ = true;
    if (!info_logged_) {
      info_logged_ = true;
      RCLCPP_INFO(
        get_logger(), "Camera info: %ux%u", msg->width, msg->height);
    }
  }

  void on_image(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    if (!active_ || !have_info_ || !detector_) {
      return;
    }

    cv::Mat gray;
    try {
      gray = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::MONO8)->image;
    } catch (const cv_bridge::Exception & ex) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "cv_bridge conversion failed: %s", ex.what());
      return;
    }
    if (gray.empty()) {
      return;
    }

    cv::Mat detect_image = gray;
    double scale_x = 1.0;
    double scale_y = 1.0;
    if (detection_max_width_ > 0 && gray.cols > detection_max_width_) {
      const int detect_width = detection_max_width_;
      const int detect_height = std::max(
        1, static_cast<int>(std::lround(
          gray.rows * static_cast<double>(detect_width) / gray.cols)));
      cv::resize(
        gray, detect_image, cv::Size(detect_width, detect_height),
        0.0, 0.0, cv::INTER_AREA);
      scale_x = static_cast<double>(gray.cols) / detect_width;
      scale_y = static_cast<double>(gray.rows) / detect_height;
    }

    std::vector<std::vector<cv::Point2f>> corners;
    std::vector<int> ids;
    std::vector<std::vector<cv::Point2f>> rejected;
    detector_->detectMarkers(detect_image, corners, ids, rejected);

    aruco_interfaces::msg::ArucoMarkers detections;
    detections.header.frame_id = camera_frame_.empty() ?
      info_frame_ : camera_frame_;
    detections.header.stamp = msg->header.stamp;

    const double half = marker_size_ / 2.0;
    const std::vector<cv::Point3f> object_points{
      cv::Point3f(-half, half, 0.0F), cv::Point3f(half, half, 0.0F),
      cv::Point3f(half, -half, 0.0F), cv::Point3f(-half, -half, 0.0F)};

    for (size_t i = 0; i < corners.size(); ++i) {
      std::vector<cv::Point2f> image_points = corners[i];
      if (scale_x != 1.0 || scale_y != 1.0) {
        for (auto & point : image_points) {
          point.x = static_cast<float>(point.x * scale_x);
          point.y = static_cast<float>(point.y * scale_y);
        }
      }
      cv::Vec3d rvec, tvec;
      if (!cv::solvePnP(
          object_points, image_points, camera_matrix_, distortion_,
          rvec, tvec, false, cv::SOLVEPNP_IPPE_SQUARE))
      {
        continue;
      }
      cv::Mat rotation;
      cv::Rodrigues(rvec, rotation);
      if (!cv::checkRange(rotation)) {
        continue;
      }
      const auto q = quaternion_from_rotation(rotation);
      geometry_msgs::msg::Pose pose;
      pose.position.x = tvec[0];
      pose.position.y = tvec[1];
      pose.position.z = tvec[2];
      pose.orientation = q;

      detections.marker_ids.push_back(ids[i]);
      detections.poses.push_back(pose);
      for (const auto & point : image_points) {
        geometry_msgs::msg::Point p;
        p.x = point.x;
        p.y = point.y;
        detections.corners.push_back(p);
      }
    }
    markers_pub_->publish(detections);
  }

  double marker_size_{0.071};
  std::string dictionary_name_{"DICT_4X4_50"};
  std::string image_topic_;
  std::string camera_info_topic_;
  std::string camera_frame_;
  std::string markers_topic_;
  std::string info_frame_{"camera_link_optical"};
  int detection_max_width_{1920};
  int detection_adaptive_thresh_max_{13};
  bool active_{false};
  bool have_info_{false};
  bool info_logged_{false};
  cv::Mat camera_matrix_;
  cv::Mat distortion_;
  cv::aruco::Dictionary dictionary_;
  std::unique_ptr<cv::aruco::ArucoDetector> detector_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Publisher<aruco_interfaces::msg::ArucoMarkers>::SharedPtr markers_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ArucoDetector>(rclcpp::NodeOptions());
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
