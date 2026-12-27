#!/usr/bin/env python3
"""Lifecycle node: publish the marker visualization and annotated image."""
import cv2
import numpy as np
import rclpy
import rclpy.node
from rclpy.executors import MultiThreadedExecutor
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn
from rclpy.qos import qos_profile_default
from cv_bridge import CvBridge

from aruco_pose_estimation.utils import aruco_display
from aruco_interfaces.msg import ArucoMarkers
from sensor_msgs.msg import CameraInfo, Image
from geometry_msgs.msg import PoseArray


class ArucoVisualizer(LifecycleNode):
    def __init__(self):
        super().__init__('aruco_visualizer')

        self.declare_parameter('image_topic', '/mcc/camera/image_raw')
        self.declare_parameter('camera_info_topic', '/mcc/camera/camera_info')
        self.declare_parameter('detected_markers_topic', '/aruco/markers')
        self.declare_parameter('markers_visualization_topic', '/aruco/poses')
        self.declare_parameter('output_image_topic', '/aruco/image')

        self.image_topic = str(self.get_parameter('image_topic').value)
        self.info_topic = str(self.get_parameter('camera_info_topic').value)
        self.detected_markers_topic = str(
            self.get_parameter('detected_markers_topic').value)
        self.markers_visualization_topic = str(
            self.get_parameter('markers_visualization_topic').value)
        self.output_image_topic = str(
            self.get_parameter('output_image_topic').value)

        self._active = False
        self.bridge = CvBridge()
        self.info_msg = None
        self.intrinsic_mat = None
        self.distortion = None
        self.latest_detections = ArucoMarkers()
        self.poses_pub = None
        self.image_pub = None

        self.info_sub = self.create_subscription(
            CameraInfo, self.info_topic, self.info_callback,
            qos_profile_default)
        self.detections_sub = self.create_subscription(
            ArucoMarkers, self.detected_markers_topic, self.detections_callback,
            qos_profile_default)
        self.image_sub = self.create_subscription(
            Image, self.image_topic, self.image_callback,
            qos_profile_default)

    def on_configure(self, state):
        self.get_logger().info('Configuring ArUco visualizer')
        self.poses_pub = self.create_lifecycle_publisher(
            PoseArray, self.markers_visualization_topic, 10)
        self.image_pub = self.create_lifecycle_publisher(
            Image, self.output_image_topic, 10)
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state):
        ret = super().on_activate(state)
        if ret != TransitionCallbackReturn.SUCCESS:
            return ret
        self._active = True
        self.get_logger().info('ArUco visualizer active')
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state):
        self._active = False
        return super().on_deactivate(state)

    def on_cleanup(self, state):
        self._active = False
        for attr in ('poses_pub', 'image_pub'):
            pub = getattr(self, attr)
            if pub is not None:
                self.destroy_publisher(pub)
                setattr(self, attr, None)
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state):
        self._active = False
        return TransitionCallbackReturn.SUCCESS

    def info_callback(self, info_msg):
        self.info_msg = info_msg
        self.intrinsic_mat = np.reshape(np.array(info_msg.k), (3, 3))
        self.distortion = np.array(info_msg.d)

    def detections_callback(self, detections):
        if not self._active:
            return
        self.latest_detections = detections
        poses = PoseArray()
        poses.header = detections.header
        poses.poses = list(detections.poses)
        self.poses_pub.publish(poses)

    def image_callback(self, img_msg):
        if not self._active:
            return
        image = self.bridge.imgmsg_to_cv2(img_msg, desired_encoding='rgb8')
        detections = self.latest_detections
        ids = list(detections.marker_ids)
        corners = detections.corners

        if ids and len(corners) == 4 * len(ids):
            frame_corners = []
            for i in range(len(ids)):
                pts = np.array([[p.x, p.y] for p in corners[4 * i:4 * i + 4]],
                               dtype=np.float32).reshape(1, 4, 2)
                frame_corners.append(pts)
            image = aruco_display(corners=frame_corners, ids=np.asarray(ids),
                                  image=image)
            if self.intrinsic_mat is not None:
                for pose in detections.poses:
                    q = pose.orientation
                    r = np.array([
                        [1 - 2 * (q.y * q.y + q.z * q.z), 2 * (q.x * q.y - q.z * q.w), 2 * (q.x * q.z + q.y * q.w)],
                        [2 * (q.x * q.y + q.z * q.w), 1 - 2 * (q.x * q.x + q.z * q.z), 2 * (q.y * q.z - q.x * q.w)],
                        [2 * (q.x * q.z - q.y * q.w), 2 * (q.y * q.z + q.x * q.w), 1 - 2 * (q.x * q.x + q.y * q.y)],
                    ])
                    rvec, _ = cv2.Rodrigues(r)
                    tvec = np.array([[pose.position.x], [pose.position.y], [pose.position.z]])
                    cv2.drawFrameAxes(image, self.intrinsic_mat, self.distortion,
                                      rvec, tvec, 0.05, 3)
        self.image_pub.publish(self.bridge.cv2_to_imgmsg(image, encoding='rgb8'))


def main():
    rclpy.init()
    node = ArucoVisualizer()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
