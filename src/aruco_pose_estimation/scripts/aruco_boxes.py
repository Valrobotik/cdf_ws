#!/usr/bin/env python3
"""Lifecycle node: turn detected box-tag poses into box poses in the map frame.

Boxes are located from horizontal top/bottom tags and from vertical side tags
on the four long faces. Side tags use the same marker ID, remove the half
cross-section (0.056 m) along the tag normal, and use the horizontal in-plane
axis as the box long axis.
"""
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
        self.declare_parameter('min_track_frames', 3)
        self.declare_parameter('track_match_distance', 0.06)
        self.declare_parameter('track_timeout', 0.5)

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
        self.min_track_frames = int(self.get_parameter('min_track_frames').value)
        self.track_match_distance = float(
            self.get_parameter('track_match_distance').value)
        self.track_timeout = float(self.get_parameter('track_timeout').value)
        self.tracks_ = []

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
        self.tracks_ = []
        return super().on_deactivate(state)

    def on_cleanup(self, state):
        self._active = False
        self.tracks_ = []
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

    def _temporal_filter(self, boxes, stamp):
        """Keep a box only after its centre is stable across frames."""
        if not boxes.poses:
            self.tracks_ = []
            return boxes

        now = stamp.sec + stamp.nanosec * 1e-9
        if now <= 0.0:
            now = self.get_clock().now().nanoseconds * 1e-9
        matched = []
        for box in boxes.poses:
            best = None
            best_d = self.track_match_distance
            for track in self.tracks_:
                d = math.hypot(
                    box.position.x - track['x'], box.position.y - track['y'])
                if d < best_d:
                    best, best_d = track, d
            if best is None:
                best = {'x': box.position.x, 'y': box.position.y,
                        'count': 0, 'sum_x': 0.0, 'sum_y': 0.0,
                        'last': now, 'pose': box}
                self.tracks_.append(best)
            best['count'] += 1
            best['sum_x'] += box.position.x
            best['sum_y'] += box.position.y
            best['x'] = best['sum_x'] / best['count']
            best['y'] = best['sum_y'] / best['count']
            best['last'] = now
            best['pose'] = box
            matched.append(best)

        self.tracks_ = [
            t for t in self.tracks_
            if now - t['last'] <= self.track_timeout]
        stable = PoseArray()
        stable.header = boxes.header
        for track in matched:
            if track['count'] < self.min_track_frames:
                continue
            box = Pose()
            box.position.x = track['x']
            box.position.y = track['y']
            box.position.z = track['pose'].position.z
            box.orientation = track['pose'].orientation
            stable.poses.append(box)
        return stable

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
        boxes = self._temporal_filter(boxes, detections.header.stamp)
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
