#!/usr/bin/env python3
"""Lifecycle node: turn the robot ArUco tag detection into /pose in map frame."""
import math

import numpy as np
import rclpy
import rclpy.node
import rclpy.time
from rclpy.executors import MultiThreadedExecutor
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn
from rclpy.qos import qos_profile_default
from rclpy.time import Time
import tf2_ros

from aruco_pose_estimation.calibration import (
    quat_to_matrix, transform_to_matrix, matrix_to_rpy,
)
from geometry_msgs.msg import PoseWithCovarianceStamped
from aruco_interfaces.msg import ArucoMarkers


class ArucoRobot(LifecycleNode):
    def __init__(self):
        super().__init__('aruco_robot')

        self.declare_parameter('detected_markers_topic', '/aruco/markers')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('robot_tag_id', 1)
        self.declare_parameter('robot_tag_frame', 'aruco_link')
        self.declare_parameter('robot_base_frame', 'base_link')
        self.declare_parameter('robot_ground_frame', '')
        self.declare_parameter('robot_tag_yaw_offset', 0.0)
        self.declare_parameter('robot_pose_xy_variance', 0.01)
        self.declare_parameter('robot_pose_yaw_variance', 0.05)
        self.declare_parameter('set_ekf_pose_on_first', False)

        self.detected_markers_topic = str(
            self.get_parameter('detected_markers_topic').value)
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.robot_tag_id = int(self.get_parameter('robot_tag_id').value)
        self.robot_tag_frame = str(self.get_parameter('robot_tag_frame').value)
        self.robot_base_frame = str(self.get_parameter('robot_base_frame').value)
        self.robot_ground_frame = str(self.get_parameter('robot_ground_frame').value)
        self.robot_tag_yaw_offset = float(
            self.get_parameter('robot_tag_yaw_offset').value)
        self.robot_xy_var = float(
            self.get_parameter('robot_pose_xy_variance').value)
        self.robot_yaw_var = float(
            self.get_parameter('robot_pose_yaw_variance').value)
        self.set_ekf_pose_on_first = bool(
            self.get_parameter('set_ekf_pose_on_first').value)

        self._active = False
        self.pose_pub = None
        self.set_pose_pub = None
        self._robot_tag_tf = None
        self._ekf_pose_set = False

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.detections_sub = self.create_subscription(
            ArucoMarkers, self.detected_markers_topic, self.on_detections,
            qos_profile_default)

    def on_configure(self, state):
        self.get_logger().info('Configuring ArUco robot localizer')
        self.pose_pub = self.create_lifecycle_publisher(
            PoseWithCovarianceStamped, '/pose', 10)
        self.set_pose_pub = self.create_lifecycle_publisher(
            PoseWithCovarianceStamped, '/set_pose', 10)
        self._robot_tag_tf = None
        self._ekf_pose_set = False
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state):
        ret = super().on_activate(state)
        if ret != TransitionCallbackReturn.SUCCESS:
            return ret
        self._active = True
        self.get_logger().info('ArUco robot localizer active')
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state):
        self._active = False
        return super().on_deactivate(state)

    def on_cleanup(self, state):
        self._active = False
        for attr in ('pose_pub', 'set_pose_pub'):
            pub = getattr(self, attr)
            if pub is not None:
                self.destroy_publisher(pub)
                setattr(self, attr, None)
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state):
        self._active = False
        return TransitionCallbackReturn.SUCCESS

    def _robot_tag_transform(self):
        if self._robot_tag_tf is not None:
            return self._robot_tag_tf
        ground = self.robot_ground_frame or self.robot_base_frame
        try:
            tf = self.tf_buffer.lookup_transform(
                self.robot_base_frame, self.robot_tag_frame, Time())
            t, q = tf.transform.translation, tf.transform.rotation
            T_base_link = transform_to_matrix(
                [t.x, t.y, t.z], [q.x, q.y, q.z, q.w])
            if ground == self.robot_base_frame:
                height = float(T_base_link[2, 3])
            else:
                tf_g = self.tf_buffer.lookup_transform(
                    ground, self.robot_tag_frame, Time())
                height = float(tf_g.transform.translation.z)
        except Exception as exc:
            self.get_logger().warning(
                'robot pose: cannot look up {} -> {} (ground frame {}): {}'.format(
                    self.robot_base_frame, self.robot_tag_frame, ground, exc),
                throttle_duration_sec=5.0)
            return None

        self._robot_tag_tf = (
            T_base_link[:3, :3].copy(), T_base_link[:3, 3].copy(), height)
        self.get_logger().info(
            'Robot tag: {} in {} at xyz = [{:.4f}, {:.4f}, {:.4f}] m; '
            'height above {} = {:.4f} m'.format(
                self.robot_tag_frame, self.robot_base_frame,
                *T_base_link[:3, 3], ground, height))
        return self._robot_tag_tf

    def on_detections(self, detections):
        if not self._active:
            return
        if self.robot_tag_id not in detections.marker_ids:
            return
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame, detections.header.frame_id, Time())
        except Exception as exc:
            self.get_logger().warning(
                'robot pose: cannot transform {} -> {}: {}'.format(
                    self.map_frame, detections.header.frame_id, exc),
                throttle_duration_sec=2.0)
            return
        t, qtf = tf.transform.translation, tf.transform.rotation
        T_map_optical = transform_to_matrix(
            [t.x, t.y, t.z], [qtf.x, qtf.y, qtf.z, qtf.w])

        robot_tf = self._robot_tag_transform()
        if robot_tf is None:
            return
        R_base_link, t_base_link, height = robot_tf

        idx = list(detections.marker_ids).index(self.robot_tag_id)
        pose = detections.poses[idx]
        p, q = pose.position, pose.orientation
        p_cam = np.array([p.x, p.y, p.z], dtype=np.float64)
        norm = np.linalg.norm(p_cam)
        if not np.isfinite(norm) or norm < 1e-6:
            return

        R_map_optical = T_map_optical[:3, :3]
        cam = T_map_optical[:3, 3]
        ray = R_map_optical @ (p_cam / norm)
        if ray[2] > -1e-3:
            self.get_logger().warning(
                'robot tag ignored: ray does not reach the table',
                throttle_duration_sec=5.0)
            return
        tag = cam + ray * ((height - cam[2]) / ray[2])

        c, s = math.cos(self.robot_tag_yaw_offset), math.sin(self.robot_tag_yaw_offset)
        R_tag_link = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        R_map_link = (
            R_map_optical @ quat_to_matrix([q.x, q.y, q.z, q.w]) @ R_tag_link)
        R_map_base = R_map_link @ R_base_link.T
        yaw = matrix_to_rpy(R_map_base)[2]

        cy, sy = math.cos(yaw), math.sin(yaw)
        x = tag[0] - (cy * t_base_link[0] - sy * t_base_link[1])
        y = tag[1] - (sy * t_base_link[0] + cy * t_base_link[1])

        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = detections.header.stamp
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        cov = [0.0] * 36
        cov[0] = cov[7] = self.robot_xy_var
        cov[14] = cov[21] = cov[28] = 999.0
        cov[35] = self.robot_yaw_var
        msg.pose.covariance = cov
        self.pose_pub.publish(msg)

        if self.set_ekf_pose_on_first and not self._ekf_pose_set:
            self.set_pose_pub.publish(msg)
            self._ekf_pose_set = True
            self.get_logger().info(
                'EKF pose reset on /set_pose: x={:.3f} y={:.3f} yaw={:.3f}'.format(
                    x, y, yaw))


def main():
    rclpy.init()
    node = ArucoRobot()
    executor = MultiThreadedExecutor(num_threads=2)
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
