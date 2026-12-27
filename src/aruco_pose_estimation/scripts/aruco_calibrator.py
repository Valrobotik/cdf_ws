#!/usr/bin/env python3
"""Lifecycle node: calibrate map -> camera_link from table reference tags.

It consumes the shared ArUco detection message and is the only publisher of
map -> camera_link and map -> table.  Activation blocks until calibration has
succeeded, so lifecycle-manager ordering is the readiness mechanism (no fixed
delays).
"""
import math
import threading

import numpy as np
import rclpy
import rclpy.node
import rclpy.time
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn
from rclpy.qos import qos_profile_default
from rclpy.time import Time
import tf2_ros

from aruco_pose_estimation.calibration import (
    CalibrationError, tag_center_normalized, solve_camera_pose,
    transform_to_matrix, matrix_to_quat, matrix_to_rpy,
)
from sensor_msgs.msg import CameraInfo
from geometry_msgs.msg import TransformStamped
from std_srvs.srv import Trigger
from aruco_interfaces.msg import ArucoMarkers


class _CalibrationRequest:
    """One calibration attempt. `result` is (success, message) once `event` is set."""

    def __init__(self, num_frames, tag_ids):
        self.num_frames = num_frames
        self.samples = {i: [] for i in tag_ids}
        self.event = threading.Event()
        self.result = None
        self._lock = threading.Lock()

    def finish(self, success, message):
        with self._lock:
            if self.event.is_set():
                return False
            self.result = (success, message)
            self.event.set()
            return True


class ArucoCalibrator(LifecycleNode):
    def __init__(self):
        super().__init__('aruco_calibrator')

        self.declare_parameter('detected_markers_topic', '/aruco/markers')
        self.declare_parameter('camera_info_topic', '/mcc/camera/camera_info')
        self.declare_parameter('camera_frame', 'camera_link_optical')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('camera_link_frame', 'camera_link')
        self.declare_parameter('calibrate_on_start', True)
        self.declare_parameter('calibration_frames', 30)
        self.declare_parameter('max_reprojection_error_px', 2.0)
        self.declare_parameter('reference_tag_ids', [20, 21, 22, 23])
        self.declare_parameter('reference_tag_x', [2.4, 0.6, 2.4, 0.6])
        self.declare_parameter('reference_tag_y', [0.6, 0.6, 1.4, 1.4])
        self.declare_parameter('table_frame', 'table')
        self.declare_parameter('table_width', 3.0)
        self.declare_parameter('table_height', 2.0)

        self.detected_markers_topic = str(
            self.get_parameter('detected_markers_topic').value)
        self.info_topic = str(self.get_parameter('camera_info_topic').value)
        self.camera_frame = str(self.get_parameter('camera_frame').value)
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.camera_link_frame = str(self.get_parameter('camera_link_frame').value)
        self.calibrate_on_start = bool(self.get_parameter('calibrate_on_start').value)
        self.calibration_frames = int(self.get_parameter('calibration_frames').value)
        self.max_reprojection_error_px = float(
            self.get_parameter('max_reprojection_error_px').value)
        self.table_frame = str(self.get_parameter('table_frame').value)
        self.table_width = float(self.get_parameter('table_width').value)
        self.table_height = float(self.get_parameter('table_height').value)

        self.ref_ids = [int(i) for i in self.get_parameter('reference_tag_ids').value]
        ref_x = list(self.get_parameter('reference_tag_x').value)
        ref_y = list(self.get_parameter('reference_tag_y').value)
        if not (len(self.ref_ids) == len(ref_x) == len(ref_y)) or len(self.ref_ids) < 4:
            raise ValueError('reference_tag_ids/x/y must have the same length and at least 4 tags')
        if len(set(self.ref_ids)) != len(self.ref_ids):
            raise ValueError('reference_tag_ids contains duplicates')
        self.ref_xy = np.column_stack((ref_x, ref_y)).astype(np.float64)

        self._active = False
        self.info_msg = None
        self.intrinsic_mat = None
        self.distortion = None
        self._info_logged = False
        self._cal_lock = threading.Lock()
        self._cal_request = None
        self._pose_lock = threading.Lock()
        self._T_map_link = None
        self._T_map_optical = None
        self.calibrated = False
        self.calibrate_srv = None

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        self.sensor_group = MutuallyExclusiveCallbackGroup()
        self.calibration_group = MutuallyExclusiveCallbackGroup()
        self.info_sub = self.create_subscription(
            CameraInfo, self.info_topic, self.info_callback,
            qos_profile_default, callback_group=self.sensor_group)
        # Subscriptions are created before the executor starts.  The node only
        # processes messages while active.
        self.detections_sub = self.create_subscription(
            ArucoMarkers, self.detected_markers_topic, self.detections_callback,
            qos_profile_default, callback_group=self.sensor_group)

    # ------------------------------------------------------------------
    # Lifecycle transitions
    # ------------------------------------------------------------------
    def on_configure(self, state):
        self.get_logger().info('Configuring ArUco calibrator')
        self._init_calibration_state()
        self.calibrate_srv = self.create_service(
            Trigger, '~/calibrate', self.calibrate_callback,
            callback_group=self.calibration_group)
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state):
        ret = super().on_activate(state)
        if ret != TransitionCallbackReturn.SUCCESS:
            return ret
        self._active = True
        if not self.calibrate_on_start:
            self.get_logger().info('ArUco calibrator active (automatic calibration disabled)')
            return TransitionCallbackReturn.SUCCESS

        self.get_logger().info('Waiting for calibration from reference tags')
        req = self._start_calibration()
        while rclpy.ok() and self._active and not self.calibrated:
            if req.event.wait(timeout=0.2):
                if req.result is not None and req.result[0]:
                    self.calibrated = True
                    break
                req = self._start_calibration()
        if not self.calibrated:
            self.get_logger().warning('ArUco calibration interrupted')
            self._active = False
            return TransitionCallbackReturn.FAILURE
        self.get_logger().info('ArUco calibrator active and calibrated')
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state):
        self._active = False
        with self._cal_lock:
            req = self._cal_request
            self._cal_request = None
        if req is not None:
            req.finish(False, 'node deactivated')
        with self._pose_lock:
            self._T_map_link = None
            self._T_map_optical = None
        self.calibrated = False
        return super().on_deactivate(state)

    def on_cleanup(self, state):
        self._active = False
        if self.calibrate_srv is not None:
            self.destroy_service(self.calibrate_srv)
            self.calibrate_srv = None
        self._init_calibration_state()
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state):
        self._active = False
        return TransitionCallbackReturn.SUCCESS

    def _init_calibration_state(self):
        with getattr(self, '_cal_lock', threading.Lock()):
            self._cal_request = None
        with getattr(self, '_pose_lock', threading.Lock()):
            self._T_map_link = None
            self._T_map_optical = None
        self.calibrated = False

    # ------------------------------------------------------------------
    # Calibration input
    # ------------------------------------------------------------------
    def info_callback(self, info_msg):
        self.info_msg = info_msg
        self.intrinsic_mat = np.reshape(np.array(info_msg.k), (3, 3))
        self.distortion = np.array(info_msg.d)
        if not self._info_logged:
            self._info_logged = True
            self.get_logger().info(
                'Camera info: {}x{}'.format(info_msg.width, info_msg.height))

    def _optical_frame(self, detections):
        if self.camera_frame:
            return self.camera_frame
        if detections.header.frame_id:
            return detections.header.frame_id
        return self.info_msg.header.frame_id

    def _start_calibration(self):
        with self._cal_lock:
            req = self._cal_request
            if req is not None and not req.event.is_set():
                return req
            req = _CalibrationRequest(self.calibration_frames, self.ref_ids)
            self._cal_request = req
        self.get_logger().info(
            'Calibration started: collecting {} detections of tags {}'.format(
                self.calibration_frames, self.ref_ids))
        return req

    def _fail_calibration(self, req, message):
        if req.finish(False, message):
            self.get_logger().warning('Calibration failed: {}'.format(message))

    def calibrate_callback(self, request, response):
        if not self._active:
            response.success = False
            response.message = 'ArUco calibrator is not active'
            return response
        req = self._start_calibration()
        while rclpy.ok() and self._active and not req.event.wait(timeout=0.5):
            pass
        if req.result is None:
            req.finish(False, 'calibration interrupted')
        response.success, response.message = req.result
        return response

    def _calibration_active(self):
        req = self._cal_request
        return req is not None and not req.event.is_set()

    def _calibration_step(self, detections):
        req = self._cal_request
        if req is None or req.event.is_set() or self.intrinsic_mat is None:
            return
        ids = list(detections.marker_ids)
        if len(detections.corners) != 4 * len(ids):
            self.get_logger().warning(
                'Detection message has {} corners for {} markers; expected 4 per marker'.format(
                    len(detections.corners), len(ids)),
                throttle_duration_sec=5.0)
            return
        for index, marker_id in enumerate(ids):
            marker_id = int(marker_id)
            if marker_id not in req.samples:
                continue
            points = detections.corners[4 * index:4 * index + 4]
            corner = np.array([[p.x, p.y] for p in points], dtype=np.float64)
            centre = tag_center_normalized(
                corner, self.intrinsic_mat, self.distortion)
            if centre is not None:
                req.samples[marker_id].append(centre)
        if all(len(v) >= req.num_frames for v in req.samples.values()):
            self._finish_calibration(req, detections)

    def _finish_calibration(self, req, detections):
        K = self.intrinsic_mat
        focal = 0.5 * (K[0, 0] + K[1, 1])
        centres = np.array([np.median(req.samples[i], axis=0) for i in self.ref_ids])
        spread_px = {
            i: float(np.linalg.norm(np.std(req.samples[i], axis=0)) * focal)
            for i in self.ref_ids}

        try:
            T_map_optical, rms_norm, info = solve_camera_pose(self.ref_xy, centres)
        except CalibrationError as exc:
            self._fail_calibration(req, str(exc))
            return

        rms_px = rms_norm * focal
        if rms_px > self.max_reprojection_error_px:
            self._fail_calibration(
                req,
                'reprojection error {:.2f} px exceeds the {:.2f} px limit; '
                'check reference_tag_* parameters and tag ids'.format(
                    rms_px, self.max_reprojection_error_px))
            return

        try:
            tf = self.tf_buffer.lookup_transform(
                self.camera_link_frame, self._optical_frame(detections),
                Time())
        except Exception as exc:
            self._fail_calibration(
                req, 'cannot look up {} -> {}: {}'.format(
                    self.camera_link_frame, self._optical_frame(detections), exc))
            return
        t, q = tf.transform.translation, tf.transform.rotation
        T_link_optical = transform_to_matrix(
            [t.x, t.y, t.z], [q.x, q.y, q.z, q.w])
        T_map_link = T_map_optical @ np.linalg.inv(T_link_optical)

        with self._pose_lock:
            self._T_map_link = T_map_link
            self._T_map_optical = T_map_optical
        roll, pitch, yaw = matrix_to_rpy(T_map_link[:3, :3])
        message = (
            'camera_link in {}: xyz = [{:.4f}, {:.4f}, {:.4f}] m, '
            'rpy = [{:.4f}, {:.4f}, {:.4f}] rad, reprojection RMS {:.2f} px'
        ).format(self.map_frame, *T_map_link[:3, 3], roll, pitch, yaw, rms_px)
        if req.finish(True, message):
            self.calibrated = True
            self.get_logger().info('Calibration succeeded: ' + message)

    # ------------------------------------------------------------------
    # TF output and detection callback
    # ------------------------------------------------------------------
    def publish_tf(self):
        if not self._active:
            return
        with self._pose_lock:
            T = self._T_map_link
        if T is None:
            return
        qx, qy, qz, qw = matrix_to_quat(T[:3, :3])
        now = self.get_clock().now().to_msg()
        msg = TransformStamped()
        msg.header.stamp = now
        msg.header.frame_id = self.map_frame
        msg.child_frame_id = self.camera_link_frame
        msg.transform.translation.x = float(T[0, 3])
        msg.transform.translation.y = float(T[1, 3])
        msg.transform.translation.z = float(T[2, 3])
        msg.transform.rotation.x = float(qx)
        msg.transform.rotation.y = float(qy)
        msg.transform.rotation.z = float(qz)
        msg.transform.rotation.w = float(qw)

        table = TransformStamped()
        table.header.stamp = now
        table.header.frame_id = self.map_frame
        table.child_frame_id = self.table_frame
        table.transform.translation.x = self.table_width
        table.transform.translation.y = self.table_height
        table.transform.translation.z = 0.0
        table.transform.rotation.x = 0.0
        table.transform.rotation.y = 0.0
        table.transform.rotation.z = 1.0
        table.transform.rotation.w = 0.0
        self.tf_broadcaster.sendTransform([msg, table])

    def detections_callback(self, detections):
        if not self._active:
            return
        # Calibration itself consumes corners; publishing TF on every detected
        # frame keeps the static camera transform available to downstream nodes.
        self._calibration_step(detections)
        if self.calibrated:
            self.publish_tf()


def main():
    rclpy.init()
    node = ArucoCalibrator()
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
