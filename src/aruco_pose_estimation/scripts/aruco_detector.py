#!/usr/bin/env python3
"""Lifecycle node: detect ArUco markers and estimate their camera-frame poses.

This node is the only place where image detection runs.  It publishes one
ArucoMarkers message per processed image, including the image corners needed by
the calibration node downstream.
"""
import cv2
import numpy as np
import rclpy
import rclpy.node
import rclpy.time
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn
from rclpy.qos import qos_profile_default
from cv_bridge import CvBridge
import message_filters

from aruco_pose_estimation.utils import ARUCO_DICT
from aruco_pose_estimation.pose_estimation import (
    my_estimatePoseSingleMarkers, depth_to_pointcloud_centroid,
)
from sensor_msgs.msg import CameraInfo, Image
from geometry_msgs.msg import Point, Pose
from aruco_interfaces.msg import ArucoMarkers


class ArucoDetector(LifecycleNode):
    def __init__(self):
        super().__init__('aruco_detector')

        self.declare_parameter('marker_size', 0.071)
        self.declare_parameter('aruco_dictionary_id', 'DICT_4X4_50')
        self.declare_parameter('use_depth_input', False)
        self.declare_parameter('image_topic', '/mcc/camera/image_raw')
        self.declare_parameter('depth_image_topic', '/camera/aligned_depth_to_color/image_raw')
        self.declare_parameter('camera_info_topic', '/mcc/camera/camera_info')
        self.declare_parameter('camera_frame', 'camera_link_optical')
        self.declare_parameter('detected_markers_topic', '/aruco/markers')

        self.marker_size = float(self.get_parameter('marker_size').value)
        self.dictionary_id_name = str(self.get_parameter('aruco_dictionary_id').value)
        self.use_depth_input = bool(self.get_parameter('use_depth_input').value)
        self.image_topic = str(self.get_parameter('image_topic').value)
        self.depth_image_topic = str(self.get_parameter('depth_image_topic').value)
        self.info_topic = str(self.get_parameter('camera_info_topic').value)
        self.camera_frame = str(self.get_parameter('camera_frame').value)
        self.detected_markers_topic = str(self.get_parameter('detected_markers_topic').value)

        self._active = False
        self.info_msg = None
        self.intrinsic_mat = None
        self.distortion = None
        self._info_logged = False
        self.bridge = CvBridge()
        self.aruco_detector = None
        self.markers_pub = None

        # Create all ROS entities before the executor starts.  Lifecycle
        # transitions must not add wait-set entities to an already spinning
        # node.
        self.sensor_group = MutuallyExclusiveCallbackGroup()
        self.info_sub = self.create_subscription(
            CameraInfo, self.info_topic, self.info_callback,
            qos_profile_default, callback_group=self.sensor_group)
        if self.use_depth_input:
            self.image_sub = message_filters.Subscriber(
                self, Image, self.image_topic, qos_profile=qos_profile_default)
            self.depth_image_sub = message_filters.Subscriber(
                self, Image, self.depth_image_topic,
                qos_profile=qos_profile_default)
            self.synchronizer = message_filters.ApproximateTimeSynchronizer(
                [self.image_sub, self.depth_image_sub], queue_size=10, slop=0.05)
            self.synchronizer.registerCallback(self.rgb_depth_sync_callback)
        else:
            self.image_sub = self.create_subscription(
                Image, self.image_topic, self.image_callback,
                qos_profile_default, callback_group=self.sensor_group)

    def on_configure(self, state):
        self.get_logger().info('Configuring ArUco detector')
        try:
            dictionary_id = getattr(cv2.aruco, self.dictionary_id_name)
            if dictionary_id not in ARUCO_DICT.values():
                raise AttributeError
        except AttributeError:
            self.get_logger().error(
                'bad aruco_dictionary_id: {}'.format(self.dictionary_id_name))
            self.get_logger().error(
                'valid options: {}'.format('\n'.join(ARUCO_DICT)))
            return TransitionCallbackReturn.FAILURE

        dictionary = cv2.aruco.getPredefinedDictionary(dictionary_id)
        parameters = cv2.aruco.DetectorParameters()
        self.aruco_detector = cv2.aruco.ArucoDetector(dictionary, parameters)
        self.markers_pub = self.create_lifecycle_publisher(
            ArucoMarkers, self.detected_markers_topic, 10)
        self.info_msg = None
        self.intrinsic_mat = None
        self.distortion = None
        self.get_logger().info(
            'Detector configured: dictionary={}, marker_size={}'.format(
                self.dictionary_id_name, self.marker_size))
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state):
        ret = super().on_activate(state)
        if ret != TransitionCallbackReturn.SUCCESS:
            return ret
        self._active = True
        self.get_logger().info('ArUco detector active')
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state):
        self._active = False
        self.get_logger().info('ArUco detector inactive')
        return super().on_deactivate(state)

    def on_cleanup(self, state):
        self._active = False
        if self.markers_pub is not None:
            self.destroy_publisher(self.markers_pub)
            self.markers_pub = None
        self.get_logger().info('ArUco detector cleaned up')
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state):
        self._active = False
        return TransitionCallbackReturn.SUCCESS

    def info_callback(self, info_msg):
        self.info_msg = info_msg
        self.intrinsic_mat = np.reshape(np.array(info_msg.k), (3, 3))
        self.distortion = np.array(info_msg.d)
        if not self._info_logged:
            self._info_logged = True
            self.get_logger().info(
                'Camera info: {}x{}'.format(info_msg.width, info_msg.height))

    def _process(self, rgb_msg, depth_msg=None):
        if not self._active or self.intrinsic_mat is None or self.aruco_detector is None:
            return
        cv_image = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding='rgb8')
        corners, marker_ids, _ = self.aruco_detector.detectMarkers(image=cv_image)

        detections = ArucoMarkers()
        if self.camera_frame:
            detections.header.frame_id = self.camera_frame
        else:
            detections.header.frame_id = self.info_msg.header.frame_id
        detections.header.stamp = rgb_msg.header.stamp

        if marker_ids is not None:
            for corner, marker_id in zip(corners, marker_ids.flatten()):
                tvec, rvec, quat = my_estimatePoseSingleMarkers(
                    corners=corner, marker_size=self.marker_size,
                    camera_matrix=self.intrinsic_mat,
                    distortion=self.distortion)
                if tvec is None:
                    continue
                pose = Pose()
                if depth_msg is not None:
                    centroid = depth_to_pointcloud_centroid(
                        depth_image=depth_msg,
                        intrinsic_matrix=self.intrinsic_mat,
                        corners=corner)
                    pose.position.x = float(centroid[0])
                    pose.position.y = float(centroid[1])
                    pose.position.z = float(centroid[2])
                else:
                    pose.position.x = float(tvec[0])
                    pose.position.y = float(tvec[1])
                    pose.position.z = float(tvec[2])
                pose.orientation.x = float(quat[0])
                pose.orientation.y = float(quat[1])
                pose.orientation.z = float(quat[2])
                pose.orientation.w = float(quat[3])

                detections.marker_ids.append(int(marker_id))
                detections.poses.append(pose)
                for x, y in np.asarray(corner, dtype=float).reshape(4, 2):
                    point = Point()
                    point.x = float(x)
                    point.y = float(y)
                    point.z = 0.0
                    detections.corners.append(point)

        # Publish every processed frame, including an empty detection list.
        # Consumers use the empty message to expire stale boxes.
        self.markers_pub.publish(detections)

    def image_callback(self, img_msg):
        self._process(img_msg)

    def rgb_depth_sync_callback(self, rgb_msg, depth_msg):
        self._process(rgb_msg, depth_msg)


def main():
    rclpy.init()
    node = ArucoDetector()
    executor = MultiThreadedExecutor(num_threads=4)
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
