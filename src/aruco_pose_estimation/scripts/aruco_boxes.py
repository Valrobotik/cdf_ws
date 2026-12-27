#!/usr/bin/env python3
"""Lifecycle node: turn detected box-tag poses into box poses in the map frame."""
import math

import rclpy
import rclpy.executors
import rclpy.node
import rclpy.time
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn
from rclpy.qos import qos_profile_default
from rclpy.time import Time
import tf2_ros

from aruco_pose_estimation.calibration import (
    box_pose_in_map, quat_to_matrix, transform_to_matrix,
)
from geometry_msgs.msg import Pose, PoseArray
from aruco_interfaces.msg import ArucoMarkers


class ArucoBoxes(LifecycleNode):
    def __init__(self):
        super().__init__('aruco_boxes')

        self.declare_parameter('detected_markers_topic', '/aruco/markers')
        self.declare_parameter('boxes_topic', '/aruco/boxes')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('box_marker_ids', [13])
        self.declare_parameter('box_tag_to_center', 0.16)
        self.declare_parameter('box_tag_min_normal_z', 0.8)
        self.declare_parameter('box_cluster_distance', 0.08)
        self.declare_parameter('box_tag_long_axis', 'x')

        self.detected_markers_topic = str(
            self.get_parameter('detected_markers_topic').value)
        self.boxes_topic = str(self.get_parameter('boxes_topic').value)
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.box_ids = {int(i) for i in self.get_parameter('box_marker_ids').value}
        self.box_tag_to_center = float(
            self.get_parameter('box_tag_to_center').value)
        self.box_tag_min_normal_z = float(
            self.get_parameter('box_tag_min_normal_z').value)
        self.box_cluster_distance = float(
            self.get_parameter('box_cluster_distance').value)
        self.box_long_axis = {'x': 0, 'y': 1}[
            self.get_parameter('box_tag_long_axis').value]

        self._active = False
        self.boxes_pub = None

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.detections_sub = self.create_subscription(
            ArucoMarkers, self.detected_markers_topic, self.on_detections,
            qos_profile_default)

    def on_configure(self, state):
        self.get_logger().info('Configuring ArUco box localizer')
        self.boxes_pub = self.create_lifecycle_publisher(
            PoseArray, self.boxes_topic, 10)
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state):
        ret = super().on_activate(state)
        if ret != TransitionCallbackReturn.SUCCESS:
            return ret
        self._active = True
        self.get_logger().info('ArUco box localizer active')
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state):
        self._active = False
        return super().on_deactivate(state)

    def on_cleanup(self, state):
        self._active = False
        if self.boxes_pub is not None:
            self.destroy_publisher(self.boxes_pub)
            self.boxes_pub = None
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state):
        self._active = False
        return TransitionCallbackReturn.SUCCESS

    def _box_pose_from_marker(self, T, pose):
        p, q = pose.position, pose.orientation
        r_cam_tag = quat_to_matrix([q.x, q.y, q.z, q.w])
        res = box_pose_in_map(
            T, [p.x, p.y, p.z], r_cam_tag, self.box_tag_to_center,
            self.box_long_axis, min_normal_z=self.box_tag_min_normal_z)
        if res is None:
            return None
        x, y, z, yaw = res
        box = Pose()
        box.position.x, box.position.y, box.position.z = x, y, z
        box.orientation.z = math.sin(yaw / 2.0)
        box.orientation.w = math.cos(yaw / 2.0)
        return box

    def _merge_duplicate_boxes(self, poses):
        merged = []
        for box in poses:
            if all(math.hypot(box.position.x - other.position.x,
                              box.position.y - other.position.y)
                   >= self.box_cluster_distance for other in merged):
                merged.append(box)
        return merged

    def on_detections(self, detections):
        if not self._active:
            return
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame, detections.header.frame_id, Time())
        except Exception as exc:
            self.get_logger().warning(
                'box localizer: cannot transform {} -> {}: {}'.format(
                    self.map_frame, detections.header.frame_id, exc),
                throttle_duration_sec=2.0)
            return
        t, q = tf.transform.translation, tf.transform.rotation
        T = transform_to_matrix([t.x, t.y, t.z], [q.x, q.y, q.z, q.w])

        boxes = PoseArray()
        boxes.header.frame_id = self.map_frame
        boxes.header.stamp = detections.header.stamp
        poses = []
        for marker_id, pose in zip(detections.marker_ids, detections.poses):
            marker_id = int(marker_id)
            if marker_id not in self.box_ids:
                continue
            box = self._box_pose_from_marker(T, pose)
            if box is None:
                qq = pose.orientation
                r_tag = T[:3, :3] @ quat_to_matrix([qq.x, qq.y, qq.z, qq.w])
                n = r_tag[:, 2]
                axes = [r_tag[:, 0], r_tag[:, 1]]
                self.get_logger().warning(
                    'box tag {} ignored (not horizontal): normal=({:.2f},{:.2f},{:.2f}) '
                    'axes=({:.2f},{:.2f},{:.2f})/({:.2f},{:.2f},{:.2f})'.format(
                        marker_id, n[0], n[1], n[2],
                        axes[0][0], axes[0][1], axes[0][2],
                        axes[1][0], axes[1][1], axes[1][2]),
                    throttle_duration_sec=1.0)
                continue
            poses.append(box)
        boxes.poses = self._merge_duplicate_boxes(poses)
        self.boxes_pub.publish(boxes)


def main():
    rclpy.init()
    node = ArucoBoxes()
    executor = rclpy.executors.MultiThreadedExecutor(num_threads=2)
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
