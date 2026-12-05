#!/usr/bin/env python3
"""
ROS2 wrapper code taken from:
https://github.com/JMU-ROBOTICS-VIVA/ros2_aruco/tree/main

This node locates Aruco AR markers in images and publishes their ids and poses.

Subscriptions:
   /camera/image_raw (sensor_msgs.msg.Image)
   /camera/camera_info (sensor_msgs.msg.CameraInfo)

Published Topics:
    /aruco_poses (geometry_msgs.msg.PoseArray)
       Pose of all detected markers (suitable for rviz visualization)

    /aruco_markers (aruco_interfaces.msg.ArucoMarkers)
       Provides an array of all poses along with the corresponding
       marker ids.

    /aruco_image (sensor_msgs.msg.Image)
       Annotated image with marker locations and ids, with markers drawn on it

Services:
    ~/calibrate (std_srvs.srv.Trigger)
       Re-calibrates the camera pose from the reference tags (see below).

Camera calibration:
    The node estimates the pose of the camera in the map frame from the 4 reference
    tags fixed on the playing area (positions given by the reference_tag_* parameters)
    and publishes it on /tf as `map_frame -> camera_link_frame` with each processed frame.
    Nothing is published on that transform until a calibration has succeeded.
    A calibration runs at startup (calibrate_on_start) and every time ~/calibrate
    is called. A failed calibration never overwrites the last good one.

    Once calibrated, the node also publishes `map_frame -> table_frame` on /tf. The table
    frame has its origin at the top-right corner of the play area (as seen in the usual
    camera view), x pointing left and y pointing down, z up (same as map). It is the map
    frame rotated by 180 deg about z and shifted by (table_width, table_height), i.e.
    x_table = table_width - x_map, y_table = table_height - y_map. Goals sent to Nav2
    with header.frame_id = table_frame are converted to the map frame through TF.

Robot pose:
    The robot tag (robot_tag_id) is turned into a robot pose in the map frame and published
    on /pose (PoseWithCovarianceStamped, frame_id = map_frame) for the EKF. Only the *direction*
    from the camera to the tag centre is used (its estimated distance is the weakest part of the
    PnP pose). That ray is intersected with the plane at the height of the tag link above the
    table, and the fixed transform robot_base_frame -> robot_tag_frame (read from TF, i.e. from
    the URDF) is then removed to get the robot_base_frame position and yaw. Nothing is published
    until the camera calibration has succeeded and that transform is available.

Parameters:
    marker_size - size of the markers in meters (default .065)
    aruco_dictionary_id - dictionary that was used to generate markers (default DICT_5X5_250)
    image_topic - image topic to subscribe to (default /camera/color/image_raw)
    camera_info_topic - camera info topic to subscribe to (default /camera/camera_info)
    camera_frame - camera optical frame to use (default "camera_depth_optical_frame")
    detected_markers_topic - topic to publish detected markers (default /aruco_markers)
    markers_visualization_topic - topic to publish markers visualization (default /aruco_poses)
    output_image_topic - topic to publish annotated image (default /aruco_image)
    map_frame - parent frame of the published camera transform (default "map")
    camera_link_frame - child frame of the published camera transform (default "camera_link")
    calibrate_on_start - calibrate during activation; activation does not succeed before a
        calibration does, and there is no timeout (default True)
    calibration_frames - number of detections of every reference tag to collect (default 30)
    max_reprojection_error_px - reject a calibration with a larger RMS error (default 2.0)
    reference_tag_ids / reference_tag_x / reference_tag_y - tag ids and centre positions
        in the map frame [m]
    table_frame - name of the play-area frame published as a child of map_frame (default "table")
    table_width - play area size along the map x axis [m] (default 3.0)
    table_height - play area size along the map y axis [m] (default 2.0)
    robot_tag_id - id of the tag on the robot (default 1)
    robot_tag_frame - URDF frame of that tag, origin at the tag centre (default "aruco_link")
    robot_base_frame - frame whose pose is published on /pose (default "base_link")
    robot_ground_frame - frame lying on the table plane, used to get the tag height; "" means
        robot_base_frame is assumed to lie on the table plane (default "")
    robot_tag_yaw_offset - rotation [rad] of robot_tag_frame about its z axis relative to the
        detector's tag frame (x right, y up in the tag image, z out of the tag); 0 if the URDF
        frame follows the same convention (default 0.0)
    robot_pose_xy_variance / robot_pose_yaw_variance - covariance written on /pose
    set_ekf_pose_on_first - also publish the first robot pose on /set_pose to reset the EKF
        state to it (default False)

Author: Simone Giampà
Version: 2024-01-29

"""

# ROS2 imports
import rclpy
import rclpy.node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn
import rclpy.time
import tf2_ros
from rclpy.qos import qos_profile_default
from cv_bridge import CvBridge
import message_filters

# Python imports
import math
import threading
import numpy as np
import cv2

# Local imports for custom defined functions
from aruco_pose_estimation.utils import ARUCO_DICT
from aruco_pose_estimation.pose_estimation import pose_estimation
from aruco_pose_estimation.calibration import (
    CalibrationError, tag_center_normalized, solve_camera_pose,
    transform_to_matrix, matrix_to_quat, matrix_to_rpy, quat_to_matrix, box_pose_in_map,
)

# ROS2 message imports
from sensor_msgs.msg import CameraInfo
from sensor_msgs.msg import Image
from geometry_msgs.msg import Pose, PoseArray, PoseWithCovarianceStamped, TransformStamped
from std_srvs.srv import Trigger
from aruco_interfaces.msg import ArucoMarkers
from rcl_interfaces.msg import ParameterDescriptor, ParameterType


class _CalibrationRequest:
    """One calibration attempt. `result` is (success, message) once `event` is set."""

    def __init__(self, num_frames, tag_ids):
        self.num_frames = num_frames
        self.samples = {i: [] for i in tag_ids}
        self.event = threading.Event()
        self.result = None
        self._lock = threading.Lock()

    def finish(self, success, message):
        """Set the result once; later calls are ignored. Returns True if this call set it."""
        with self._lock:
            if self.event.is_set():
                return False
            self.result = (success, message)
            self.event.set()
            return True


class ArucoNode(LifecycleNode):
    def __init__(self):
        super().__init__("aruco_node")

        self.initialize_parameters()

        # Runtime state. All ROS entities are created in on_configure() and
        # only publish/process while the node is in the active state.
        self._active = False
        self._lifecycle_publishers = []
        self.info_msg = None
        self.intrinsic_mat = None
        self.distortion = None
        self._init_calibration_state()

        # Callback groups must exist before the executor starts, otherwise
        # rclpy does not register groups created later (during configure or
        # activate) and their timers/services never run.
        self.calibration_group = MutuallyExclusiveCallbackGroup()
        self.sensor_group = MutuallyExclusiveCallbackGroup()

        # Create the TF interfaces and their timer before the executor starts.
        # A timer created from on_activate() after the node was added to the
        # executor is not guaranteed to be picked up by rclpy.
        # TF interfaces are also created before the executor starts: adding
        # subscriptions from inside a lifecycle transition can make rclpy add
        # the same entity to the executor wait set twice.
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        # Inputs are created before the executor starts. Creating
        # subscriptions from inside on_configure() can make rclpy add the
        # same entity to the executor wait set twice (RCLError).
        self.info_sub = self.create_subscription(
            CameraInfo, self.info_topic, self.info_callback,
            qos_profile_default, callback_group=self.sensor_group)
        if bool(self.use_depth_input):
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

    # ------------------------------------------------------------------
    # Lifecycle transitions
    # ------------------------------------------------------------------
    def _init_calibration_state(self):
        self._cal_lock = threading.Lock()
        self._cal_request = None
        self._pose_lock = threading.Lock()
        self._T_map_link = None
        self._T_map_optical = None
        self.calibrated = False
        self._robot_tag_tf = None      # cached (R_base_link, t_base_link, link_height)
        self._ekf_pose_set = False

    def on_configure(self, state):
        """Create the ROS interfaces. Called once by the lifecycle manager."""
        self.get_logger().info("Configuring ArUco node")
        self._init_calibration_state()
        # Keep any camera_info received between construction and configure.

        # Make sure we have a valid dictionary id:
        try:
            dictionary_id = cv2.aruco.__getattribute__(self.dictionary_id_name)
            # check if the dictionary_id is a valid dictionary inside ARUCO_DICT values
            if dictionary_id not in ARUCO_DICT.values():
                raise AttributeError
        except AttributeError:
            self.get_logger().error(
                "bad aruco_dictionary_id: {}".format(self.dictionary_id_name))
            options = "\n".join([s for s in ARUCO_DICT])
            self.get_logger().error("valid options: {}".format(options))
            return TransitionCallbackReturn.FAILURE

        self.aruco_dictionary = cv2.aruco.getPredefinedDictionary(dictionary_id)
        self.aruco_parameters = cv2.aruco.DetectorParameters()
        self.aruco_detector = cv2.aruco.ArucoDetector(
            self.aruco_dictionary, self.aruco_parameters)
        self.bridge = CvBridge()

        # Lifecycle publishers only emit while this node is active.
        self.poses_pub = self.create_lifecycle_publisher(
            PoseArray, self.markers_visualization_topic, 10)
        self.pose_pub = self.create_lifecycle_publisher(
            PoseWithCovarianceStamped, '/pose', 10)
        self.set_pose_pub = self.create_lifecycle_publisher(
            PoseWithCovarianceStamped, '/set_pose', 10)
        self.markers_pub = self.create_lifecycle_publisher(
            ArucoMarkers, self.detected_markers_topic, 10)
        self.image_pub = self.create_lifecycle_publisher(
            Image, self.output_image_topic, 10)
        self.boxes_pub = self.create_lifecycle_publisher(
            PoseArray, self.boxes_topic, 10)
        self._lifecycle_publishers = [
            self.poses_pub, self.pose_pub, self.set_pose_pub, self.markers_pub,
            self.image_pub, self.boxes_pub]

        # The service runs in its own group so a long calibration does not
        # block the image callbacks.
        self.calibrate_srv = self.create_service(
            Trigger, "~/calibrate", self.calibrate_callback,
            callback_group=self.calibration_group)

        self.get_logger().info(
            "Calibration service available at {}".format(
                self.get_fully_qualified_name() + "/calibrate"))
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state):
        ret = super().on_activate(state)
        if ret != TransitionCallbackReturn.SUCCESS:
            return ret

        self._active = True
        if not self.calibrate_on_start:
            return TransitionCallbackReturn.SUCCESS

        # Activation is the calibration gate: the lifecycle manager reports
        # this node active only once a calibration succeeded.  There is no
        # timeout: the robot may be started long before the tags are visible.
        self.get_logger().info("Activating ArUco: waiting for calibration")
        req = self._start_calibration()
        while rclpy.ok() and self._active and not self.calibrated:
            if req.event.wait(timeout=0.2):
                if req.result is not None and req.result[0]:
                    self.calibrated = True
                    break
                req = self._start_calibration()

        if not self.calibrated:
            self.get_logger().warning("ArUco activation interrupted")
            self._active = False
            return TransitionCallbackReturn.FAILURE

        self.get_logger().info("ArUco node active and calibrated")
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state):
        self._active = False

        with self._cal_lock:
            req = self._cal_request
            self._cal_request = None
        if req is not None:
            req.finish(False, "node deactivated")

        with self._pose_lock:
            self._T_map_link = None
            self._T_map_optical = None
        self.calibrated = False
        self._robot_tag_tf = None
        self.get_logger().info("ArUco node inactive")
        return super().on_deactivate(state)

    def on_cleanup(self, state):
        self._active = False

        for pub in self._lifecycle_publishers:
            self.destroy_publisher(pub)
        self._lifecycle_publishers = []

        for attr in ('calibrate_srv',):
            srv = getattr(self, attr, None)
            if srv is not None:
                self.destroy_service(srv)
                setattr(self, attr, None)

        self.info_msg = None
        self.intrinsic_mat = None
        self.distortion = None
        self._init_calibration_state()
        self.get_logger().info("ArUco node cleaned up")
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state):
        self._active = False
        return TransitionCallbackReturn.SUCCESS

    def _start_calibration(self) -> _CalibrationRequest:
        """Start a calibration attempt, or join the one already running."""
        with self._cal_lock:
            req = self._cal_request
            if req is not None and not req.event.is_set():
                return req
            req = _CalibrationRequest(self.calibration_frames, self.ref_ids)
            self._cal_request = req
        self.get_logger().info("Calibration started: collecting {} detections of tags {}".format(
            self.calibration_frames, self.ref_ids))
        return req

    def _fail_calibration(self, req, message):
        if req.finish(False, message):
            self.get_logger().warning("Calibration failed: {}".format(message))

    def _optical_frame(self):
        if self.camera_frame != "":
            return self.camera_frame
        return self.info_msg.header.frame_id

    def calibrate_callback(self, request, response):
        if not self._active:
            response.success = False
            response.message = "ArUco node is not active"
            return response
        req = self._start_calibration()
        while rclpy.ok() and self._active and not req.event.wait(timeout=0.5):
            pass
        if req.result is None:
            req.finish(False, "calibration interrupted")
        response.success, response.message = req.result
        return response

    def _calibration_active(self):
        req = self._cal_request
        return req is not None and not req.event.is_set()

    def _calibration_step(self, cv_image):
        """Collect reference tag detections from one frame; solve once enough were collected."""
        req = self._cal_request
        if req is None or req.event.is_set() or self.intrinsic_mat is None:
            return

        corners, marker_ids, _ = self.aruco_detector.detectMarkers(image=cv_image)
        if marker_ids is not None:
            for corner, marker_id in zip(corners, marker_ids.flatten()):
                marker_id = int(marker_id)
                if marker_id not in req.samples:
                    continue
                centre = tag_center_normalized(corner, self.intrinsic_mat, self.distortion)
                if centre is not None:
                    req.samples[marker_id].append(centre)

        if all(len(v) >= req.num_frames for v in req.samples.values()):
            self._finish_calibration(req)

    def _finish_calibration(self, req):
        K = self.intrinsic_mat
        focal = 0.5 * (K[0, 0] + K[1, 1])

        # the camera is static, so the median over many frames rejects noise/outliers
        centres = np.array([np.median(req.samples[i], axis=0) for i in self.ref_ids])
        spread_px = {i: float(np.linalg.norm(np.std(req.samples[i], axis=0)) * focal) for i in self.ref_ids}

        try:
            T_map_optical, rms_norm, info = solve_camera_pose(self.ref_xy, centres)
        except CalibrationError as e:
            self._fail_calibration(req, str(e))
            return

        rms_px = rms_norm * focal
        if rms_px > self.max_reprojection_error_px:
            self._fail_calibration(
                req, "reprojection error {:.2f} px exceeds the {:.2f} px limit; check reference_tag_* "
                     "parameters and tag ids (detection jitter per tag [px]: {})".format(
                         rms_px, self.max_reprojection_error_px,
                         {i: round(v, 2) for i, v in spread_px.items()}))
            return

        # T_map_optical = T_map_link * T_link_optical, with T_link_optical being the fixed
        # transform from the URDF
        try:
            tf = self.tf_buffer.lookup_transform(self.camera_link_frame, self._optical_frame(),
                                                 rclpy.time.Time())
        except Exception as e:  # tf2 raises several exception types
            self._fail_calibration(req, "cannot look up {} -> {}: {}".format(
                self.camera_link_frame, self._optical_frame(), e))
            return
        t, q = tf.transform.translation, tf.transform.rotation
        T_link_optical = transform_to_matrix([t.x, t.y, t.z], [q.x, q.y, q.z, q.w])
        T_map_link = T_map_optical @ np.linalg.inv(T_link_optical)

        with self._pose_lock:
            self._T_map_link = T_map_link
            self._T_map_optical = T_map_optical
        roll, pitch, yaw = matrix_to_rpy(T_map_link[:3, :3])
        message = ("camera_link in {}: xyz = [{:.4f}, {:.4f}, {:.4f}] m, rpy = [{:.4f}, {:.4f}, {:.4f}] rad, "
                   "reprojection RMS {:.2f} px".format(
                       self.map_frame, *T_map_link[:3, 3], roll, pitch, yaw, rms_px))
        if req.finish(True, message):
            self.calibrated = True
            self.get_logger().info("Calibration succeeded: " + message)
            self.get_logger().info(
                "Publishing {} -> {} (origin at top-right of the play area, x left, y down)".format(
                    self.map_frame, self.table_frame))

    def publish_tf(self):
        if not self._active:
            return
        with self._pose_lock:
            T = self._T_map_link
        if T is None:
            return
        qx, qy, qz, qw = matrix_to_quat(T[:3, :3])
        msg = TransformStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.child_frame_id = self.camera_link_frame
        msg.transform.translation.x = float(T[0, 3])
        msg.transform.translation.y = float(T[1, 3])
        msg.transform.translation.z = float(T[2, 3])
        msg.transform.rotation.x = float(qx)
        msg.transform.rotation.y = float(qy)
        msg.transform.rotation.z = float(qz)
        msg.transform.rotation.w = float(qw)

        # map -> table: fixed 180 deg rotation about z, origin at (width, height) in map.
        # Only published once the calibration has succeeded.
        table = TransformStamped()
        table.header.stamp = msg.header.stamp
        table.header.frame_id = self.map_frame
        table.child_frame_id = self.table_frame
        table.transform.translation.x = self.table_width
        table.transform.translation.y = self.table_height
        table.transform.translation.z = 0.0
        table.transform.rotation.x = 0.0
        table.transform.rotation.y = 0.0
        table.transform.rotation.z = 1.0  # sin(pi/2)
        table.transform.rotation.w = 0.0  # cos(pi/2)

        self.tf_broadcaster.sendTransform([msg, table])

    def _box_pose_from_marker(self, T, pose):
        """Convert one marker pose to a box Pose, or None if it is not usable."""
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
        """Collapse tags/boxes that project to the same x/y."""
        merged = []
        for box in poses:
            if all(math.hypot(box.position.x - other.position.x,
                              box.position.y - other.position.y)
                   >= self.box_cluster_distance for other in merged):
                merged.append(box)
        return merged

    def _publish_boxes(self, markers):
        """
        Publish the centre and yaw of every detected box in the map frame
        (PoseArray, always published once calibrated, empty if no box is seen).
        """
        with self._pose_lock:
            T = self._T_map_optical
        if T is None:
            return

        boxes = PoseArray()
        boxes.header.frame_id = self.map_frame
        boxes.header.stamp = markers.header.stamp
        poses = []
        for marker_id, pose in zip(markers.marker_ids, markers.poses):
            if int(marker_id) not in self.box_ids:
                continue
            box = self._box_pose_from_marker(T, pose)
            if box is None:
                q = pose.orientation
                r_tag = T[:3, :3] @ quat_to_matrix([q.x, q.y, q.z, q.w])
                n = r_tag[:, 2]
                axes = [r_tag[:, 0], r_tag[:, 1]]
                self.get_logger().warning(
                    f"box tag {int(marker_id)} ignored (not horizontal): "
                    f"normal=({n[0]:.2f},{n[1]:.2f},{n[2]:.2f}) "
                    f"axes=({axes[0][0]:.2f},{axes[0][1]:.2f},{axes[0][2]:.2f}) / "
                    f"({axes[1][0]:.2f},{axes[1][1]:.2f},{axes[1][2]:.2f})",
                    throttle_duration_sec=1.0)
                continue
            poses.append(box)
        boxes.poses = self._merge_duplicate_boxes(poses)
        self.boxes_pub.publish(boxes)

    def _robot_tag_transform(self):
        """
        Fixed pose of the robot tag link, read once from TF (robot_state_publisher):
        returns (R_base_link, t_base_link, link_height) where the first two are the pose of
        robot_tag_frame in robot_base_frame and link_height is the height of the tag link
        origin above the table. Returns None (with a throttled warning) until available.
        """
        if self._robot_tag_tf is not None:
            return self._robot_tag_tf
        ground = self.robot_ground_frame or self.robot_base_frame
        try:
            tf = self.tf_buffer.lookup_transform(self.robot_base_frame, self.robot_tag_frame,
                                                 rclpy.time.Time())
            t, q = tf.transform.translation, tf.transform.rotation
            T_base_link = transform_to_matrix([t.x, t.y, t.z], [q.x, q.y, q.z, q.w])
            if ground == self.robot_base_frame:
                height = float(T_base_link[2, 3])
            else:
                tf_g = self.tf_buffer.lookup_transform(ground, self.robot_tag_frame,
                                                       rclpy.time.Time())
                height = float(tf_g.transform.translation.z)
        except Exception as e:  # tf2 raises several exception types
            self.get_logger().warning(
                "robot pose: cannot look up {} -> {} (ground frame {}): {}".format(
                    self.robot_base_frame, self.robot_tag_frame, ground, e),
                throttle_duration_sec=5.0)
            return None

        self._robot_tag_tf = (T_base_link[:3, :3].copy(), T_base_link[:3, 3].copy(), height)
        self.get_logger().info(
            "Robot tag: {} in {} at xyz = [{:.4f}, {:.4f}, {:.4f}] m; height above {} = {:.4f} m".format(
                self.robot_tag_frame, self.robot_base_frame, *T_base_link[:3, 3], ground, height))
        return self._robot_tag_tf

    def _publish_robot_pose(self, markers):
        """
        Publish the pose (x, y, yaw) of robot_base_frame in the map frame on /pose.

        Only the direction camera -> tag is used; it is intersected with the horizontal plane at
        the height of the tag link, which gives the tag position in the map. The robot yaw comes
        from the tag orientation, and the fixed robot_base_frame -> robot_tag_frame transform
        (from the URDF) is removed to get the base position.
        """
        if self.robot_tag_id not in markers.marker_ids:
            return
        with self._pose_lock:
            T = self._T_map_optical
        if T is None:
            return
        robot_tf = self._robot_tag_transform()
        if robot_tf is None:
            return
        R_base_link, t_base_link, height = robot_tf

        idx = list(markers.marker_ids).index(self.robot_tag_id)
        p, q = markers.poses[idx].position, markers.poses[idx].orientation
        p_cam = np.array([p.x, p.y, p.z], dtype=np.float64)
        norm = np.linalg.norm(p_cam)
        if not np.isfinite(norm) or norm < 1e-6:
            return

        R_map_optical = T[:3, :3]
        cam = T[:3, 3]
        ray = R_map_optical @ (p_cam / norm)
        if ray[2] > -1e-3:
            self.get_logger().warning("robot tag ignored: ray does not reach the table",
                                      throttle_duration_sec=5.0)
            return
        tag = cam + ray * ((height - cam[2]) / ray[2])

        c, s = math.cos(self.robot_tag_yaw_offset), math.sin(self.robot_tag_yaw_offset)
        R_tag_link = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        R_map_link = R_map_optical @ quat_to_matrix([q.x, q.y, q.z, q.w]) @ R_tag_link
        R_map_base = R_map_link @ R_base_link.T
        yaw = matrix_to_rpy(R_map_base)[2]

        # the robot is planar: remove the tag offset with the yaw rotation only
        cy, sy = math.cos(yaw), math.sin(yaw)
        x = tag[0] - (cy * t_base_link[0] - sy * t_base_link[1])
        y = tag[1] - (sy * t_base_link[0] + cy * t_base_link[1])

        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = markers.header.stamp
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
                "EKF pose reset on /set_pose: x={:.3f} y={:.3f} yaw={:.3f}".format(x, y, yaw))

    def info_callback(self, info_msg):
        self.info_msg = info_msg
        # get the intrinsic matrix and distortion coefficients from the camera info
        self.intrinsic_mat = np.reshape(np.array(self.info_msg.k), (3, 3))
        self.distortion = np.array(self.info_msg.d)

        self.get_logger().info("Camera info received.")
        self.get_logger().info("Intrinsic matrix: {}".format(self.intrinsic_mat))
        self.get_logger().info("Distortion coefficients: {}".format(self.distortion))
        self.get_logger().info("Camera frame: {}x{}".format(self.info_msg.width, self.info_msg.height))

        # Assume that camera parameters will remain the same...
        self.destroy_subscription(self.info_sub)
        self.info_sub = None

    def image_callback(self, img_msg: Image):
        if not self._active:
            return
        if self.info_msg is None:
            self.get_logger().warning("No camera info has been received!")
            return

        # convert the image messages to cv2 format
        cv_image = self.bridge.imgmsg_to_cv2(img_msg, desired_encoding="rgb8")

        if self._calibration_active():
            self._calibration_step(cv_image)

        # create the ArucoMarkers and PoseArray messages
        markers = ArucoMarkers()
        pose_array = PoseArray()

        # Set the frame id and timestamp for the markers and pose array
        if self.camera_frame == "":
            markers.header.frame_id = self.info_msg.header.frame_id
            pose_array.header.frame_id = self.info_msg.header.frame_id
        else:
            markers.header.frame_id = self.camera_frame
            pose_array.header.frame_id = self.camera_frame

        markers.header.stamp = img_msg.header.stamp
        pose_array.header.stamp = img_msg.header.stamp

        """
        # OVERRIDE: use calibrated intrinsic matrix and distortion coefficients
        self.intrinsic_mat = np.reshape([615.95431, 0., 325.26983,
                                         0., 617.92586, 257.57722,
                                         0., 0., 1.], (3, 3))
        self.distortion = np.array([0.142588, -0.311967, 0.003950, -0.006346, 0.000000])
        """
        
        # call the pose estimation function
        frame, pose_array, markers = pose_estimation(rgb_frame=cv_image, depth_frame=None,
                                                     aruco_detector=self.aruco_detector,
                                                     marker_size=self.marker_size, matrix_coefficients=self.intrinsic_mat,
                                                     distortion_coefficients=self.distortion, pose_array=pose_array, markers=markers)
        self._publish_boxes(markers)
        if len(markers.marker_ids) > 0:
            self._publish_robot_pose(markers)

            # Publish the results with the poses and markers positions
            self.poses_pub.publish(pose_array)
            self.markers_pub.publish(markers)

        # publish the image frame with computed markers positions over the image
        self.image_pub.publish(self.bridge.cv2_to_imgmsg(frame, "rgb8"))
        # Publish the calibrated map -> camera_link / map -> table transforms
        # with each processed frame.  The camera rate is sufficient and does
        # not depend on a separate timer.
        if self.calibrated:
            self.publish_tf()

    def depth_image_callback(self, depth_msg: Image):
        if self.info_msg is None:
            self.get_logger().warning("No camera info has been received!")
            return

    def rgb_depth_sync_callback(self, rgb_msg: Image, depth_msg: Image):
        if not self._active:
            return
        if self.info_msg is None:
            self.get_logger().warning("No camera info has been received!")
            return

        # convert the image messages to cv2 format
        cv_depth_image = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding="16UC1")
        cv_image = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding="rgb8")

        if self._calibration_active():
            self._calibration_step(cv_image)

        # create the ArucoMarkers and PoseArray messages
        markers = ArucoMarkers()
        pose_array = PoseArray()

        # Set the frame id and timestamp for the markers and pose array
        if self.camera_frame == "":
            markers.header.frame_id = self.info_msg.header.frame_id
            pose_array.header.frame_id = self.info_msg.header.frame_id
        else:
            markers.header.frame_id = self.camera_frame
            pose_array.header.frame_id = self.camera_frame

        markers.header.stamp = rgb_msg.header.stamp
        pose_array.header.stamp = rgb_msg.header.stamp

        # call the pose estimation function
        frame, pose_array, markers = pose_estimation(rgb_frame=cv_image, depth_frame=cv_depth_image,
                                                     aruco_detector=self.aruco_detector,
                                                     marker_size=self.marker_size, matrix_coefficients=self.intrinsic_mat,
                                                     distortion_coefficients=self.distortion, pose_array=pose_array, markers=markers)
        self._publish_boxes(markers)

        # if some markers are detected
        if len(markers.marker_ids) > 0:
            self._publish_robot_pose(markers)

            # Publish the results with the poses and markers positions
            self.poses_pub.publish(pose_array)
            self.markers_pub.publish(markers)

        # publish the image frame with computed markers positions over the image
        self.image_pub.publish(self.bridge.cv2_to_imgmsg(frame, "rgb8"))
        if self.calibrated:
            self.publish_tf()

    def initialize_parameters(self):
        # Declare and read parameters from aruco_params.yaml
        self.declare_parameter(
            name="marker_size",
            value=0.0625,
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_DOUBLE,
                description="Size of the markers in meters.",
            ),
        )

        self.declare_parameter(
            name="aruco_dictionary_id",
            value="DICT_5X5_250",
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_STRING,
                description="Dictionary that was used to generate markers.",
            ),
        )

        self.declare_parameter(
            name="use_depth_input",
            value=True,
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_BOOL,
                description="Use depth camera input for pose estimation instead of RGB image",
            ),
        )

        self.declare_parameter(
            name="image_topic",
            value="/camera/image_raw",
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_STRING,
                description="Image topic to subscribe to.",
            ),
        )

        self.declare_parameter(
            name="depth_image_topic",
            value="/camera/depth/image_raw",
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_STRING,
                description="Depth camera topic to subscribe to.",
            ),
        )

        self.declare_parameter(
            name="camera_info_topic",
            value="/camera/camera_info",
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_STRING,
                description="Camera info topic to subscribe to.",
            ),
        )

        self.declare_parameter(
            name="camera_frame",
            value="",
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_STRING,
                description="Camera optical frame to use.",
            ),
        )

        self.declare_parameter(
            name="detected_markers_topic",
            value="/aruco_markers",
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_STRING,
                description="Topic to publish detected markers as array of marker ids and poses",
            ),
        )

        self.declare_parameter(
            name="markers_visualization_topic",
            value="/aruco_poses",
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_STRING,
                description="Topic to publish markers as pose array",
            ),
        )

        self.declare_parameter(
            name="output_image_topic",
            value="/aruco_image",
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_STRING,
                description="Topic to publish annotated images with markers drawn on them",
            ),
        )

        self.declare_parameter(
            name="map_frame", value="map",
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_STRING,
                description="Parent frame of the published camera transform."))
        self.declare_parameter(
            name="camera_link_frame", value="camera_link",
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_STRING,
                description="Child frame of the published camera transform (the camera body link)."))
        self.declare_parameter(
            name="calibrate_on_start", value=True,
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_BOOL,
                description="Calibrate automatically at startup (retries until it succeeds)."))
        self.declare_parameter(
            name="calibration_frames", value=30,
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_INTEGER,
                description="Detections of every reference tag to collect per calibration."))
        self.declare_parameter(
            name="max_reprojection_error_px", value=2.0,
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_DOUBLE,
                description="Calibrations with a larger RMS reprojection error are rejected."))
        self.declare_parameter(
            name="reference_tag_ids", value=[20, 21, 22, 23],
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_INTEGER_ARRAY,
                description="Ids of the reference tags fixed on the playing area."))
        self.declare_parameter(
            name="reference_tag_x", value=[2.4, 0.6, 2.4, 0.6],
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_DOUBLE_ARRAY,
                description="x of the reference tag centres in the map frame [m] (same order as ids)."))
        self.declare_parameter(
            name="reference_tag_y", value=[0.6, 0.6, 1.4, 1.4],
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_DOUBLE_ARRAY,
                description="y of the reference tag centres in the map frame [m] (same order as ids)."))
        self.declare_parameter(
            name="table_frame", value="table",
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_STRING,
                description="Play-area frame (origin top-right, x left, y down), child of map_frame."))
        self.declare_parameter(
            name="table_width", value=3.0,
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_DOUBLE,
                description="Play area size along the map x axis [m]."))
        self.declare_parameter(
            name="table_height", value=2.0,
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_DOUBLE,
                description="Play area size along the map y axis [m]."))

        self.declare_parameter(
            name="boxes_topic", value="/aruco/boxes",
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_STRING,
                description="Output PoseArray with the centre and yaw of every box, in map_frame."))
        self.declare_parameter(
            name="box_marker_ids", value=[13],
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_INTEGER_ARRAY,
                description="Ids of the tags stuck on the boxes."))
        self.declare_parameter(
            name="box_tag_to_center", value=0.16,
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_DOUBLE,
                description="Distance from a box tag to the box centre along the tag normal; z-only for horizontal tags [m]."))
        self.declare_parameter(
            name="box_tag_min_normal_z", value=0.8,
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_DOUBLE,
                description="Minimum |normal_z| of a horizontal box tag."))
        self.declare_parameter(
            name="box_cluster_distance", value=0.08,
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_DOUBLE,
                description="Merge box poses closer than this in x/y [m]."))
        self.declare_parameter(
            name="box_tag_long_axis", value="x",
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_STRING,
                description="In-plane tag axis (x or y) parallel to the long side of the box."))

        self.declare_parameter(
            name="robot_tag_id", value=1,
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_INTEGER,
                description="Id of the tag stuck on the robot."))
        self.declare_parameter(
            name="robot_tag_frame", value="aruco_link",
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_STRING,
                description="URDF frame of the robot tag (origin at the tag centre)."))
        self.declare_parameter(
            name="robot_base_frame", value="base_link",
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_STRING,
                description="Frame whose pose is published on /pose."))
        self.declare_parameter(
            name="robot_ground_frame", value="",
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_STRING,
                description="Frame lying on the table plane (e.g. base_footprint). Empty: "
                            "robot_base_frame is assumed to lie on the table plane."))
        self.declare_parameter(
            name="robot_tag_yaw_offset", value=0.0,
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_DOUBLE,
                description="Rotation [rad] of the URDF tag frame about its z axis relative to "
                            "the detector tag frame (x right, y up in the tag image)."))
        self.declare_parameter(
            name="robot_pose_xy_variance", value=0.01,
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_DOUBLE,
                description="x/y variance [m^2] written in the /pose covariance."))
        self.declare_parameter(
            name="robot_pose_yaw_variance", value=0.05,
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_DOUBLE,
                description="Yaw variance [rad^2] written in the /pose covariance."))
        self.declare_parameter(
            name="set_ekf_pose_on_first", value=False,
            descriptor=ParameterDescriptor(
                type=ParameterType.PARAMETER_BOOL,
                description="Also publish the first robot pose on /set_pose to reset the EKF."))

        # read parameters from aruco_params.yaml and store them
        self.marker_size = (
            self.get_parameter("marker_size").get_parameter_value().double_value
        )
        self.get_logger().info(f"Marker size: {self.marker_size}")

        self.dictionary_id_name = (
            self.get_parameter("aruco_dictionary_id").get_parameter_value().string_value
        )
        self.get_logger().info(f"Marker type: {self.dictionary_id_name}")

        self.use_depth_input = (
            self.get_parameter("use_depth_input").get_parameter_value().bool_value
        )
        self.get_logger().info(f"Use depth input: {self.use_depth_input}")

        self.image_topic = (
            self.get_parameter("image_topic").get_parameter_value().string_value
        )
        self.get_logger().info(f"Input image topic: {self.image_topic}")

        self.depth_image_topic = (
            self.get_parameter("depth_image_topic").get_parameter_value().string_value
        )
        self.get_logger().info(f"Input depth image topic: {self.depth_image_topic}")

        self.info_topic = (
            self.get_parameter("camera_info_topic").get_parameter_value().string_value
        )
        self.get_logger().info(f"Image camera info topic: {self.info_topic}")

        self.camera_frame = (
            self.get_parameter("camera_frame").get_parameter_value().string_value
        )
        self.get_logger().info(f"Camera frame: {self.camera_frame}")

        # Output topics
        self.detected_markers_topic = (
            self.get_parameter("detected_markers_topic").get_parameter_value().string_value
        )

        self.markers_visualization_topic = (
            self.get_parameter("markers_visualization_topic").get_parameter_value().string_value
        )

        self.output_image_topic = (
            self.get_parameter("output_image_topic").get_parameter_value().string_value
        )

        # Calibration parameters
        self.map_frame = self.get_parameter("map_frame").value
        self.camera_link_frame = self.get_parameter("camera_link_frame").value
        self.calibrate_on_start = bool(self.get_parameter("calibrate_on_start").value)
        self.calibration_frames = int(self.get_parameter("calibration_frames").value)
        self.max_reprojection_error_px = float(self.get_parameter("max_reprojection_error_px").value)

        self.table_frame = self.get_parameter("table_frame").value
        self.table_width = float(self.get_parameter("table_width").value)
        self.table_height = float(self.get_parameter("table_height").value)

        self.boxes_topic = self.get_parameter("boxes_topic").value
        self.box_ids = {int(i) for i in self.get_parameter("box_marker_ids").value}
        self.box_tag_to_center = float(self.get_parameter("box_tag_to_center").value)
        self.box_tag_min_normal_z = float(self.get_parameter("box_tag_min_normal_z").value)
        self.box_cluster_distance = float(self.get_parameter("box_cluster_distance").value)
        self.box_long_axis = {"x": 0, "y": 1}[self.get_parameter("box_tag_long_axis").value]

        self.robot_tag_id = int(self.get_parameter("robot_tag_id").value)
        self.robot_tag_frame = self.get_parameter("robot_tag_frame").value
        self.robot_base_frame = self.get_parameter("robot_base_frame").value
        self.robot_ground_frame = self.get_parameter("robot_ground_frame").value
        self.robot_tag_yaw_offset = float(self.get_parameter("robot_tag_yaw_offset").value)
        self.robot_xy_var = float(self.get_parameter("robot_pose_xy_variance").value)
        self.robot_yaw_var = float(self.get_parameter("robot_pose_yaw_variance").value)
        self.set_ekf_pose_on_first = bool(self.get_parameter("set_ekf_pose_on_first").value)

        self.ref_ids = [int(i) for i in self.get_parameter("reference_tag_ids").value]
        ref_x = list(self.get_parameter("reference_tag_x").value)
        ref_y = list(self.get_parameter("reference_tag_y").value)
        if not (len(self.ref_ids) == len(ref_x) == len(ref_y)) or len(self.ref_ids) < 4:
            raise ValueError("reference_tag_ids/x/y must have the same length and contain at least 4 tags")
        if len(set(self.ref_ids)) != len(self.ref_ids):
            raise ValueError("reference_tag_ids contains duplicates")
        self.ref_xy = np.column_stack((ref_x, ref_y)).astype(np.float64)
        self.get_logger().info("Reference tags (id: x, y in {}): {}".format(
            self.map_frame, {i: tuple(p) for i, p in zip(self.ref_ids, self.ref_xy)}))


def main():
    rclpy.init()
    node = ArucoNode()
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


if __name__ == "__main__":
    main()