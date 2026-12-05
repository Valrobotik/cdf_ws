#!/usr/bin/env python3
"""Readiness gate between the robot controllers, the camera and Nav2.

The lifecycle transitions are performed by the two ``nav2_lifecycle_manager``
instances.  This node only waits for the conditions a lifecycle manager cannot
observe (controllers and camera frames) and then calls their standard
``/manage_nodes`` service.  It is robot-agnostic: the topics, controller names
and manager names are parameters.

ArUco activation is itself the calibration gate: its ``on_activate`` returns
success only after a calibration succeeded.  Therefore starting the ArUco
manager is enough; no extra calibration topic is needed.
"""

import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_default

from nav2_msgs.action import (
    BackUp, ComputePathToPose, DriveOnHeading, FollowPath, Spin, Wait)
from nav2_msgs.srv import ManageLifecycleNodes
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_srvs.srv import Trigger


class StackSupervisor(Node):
    def __init__(self):
        super().__init__('stack_supervisor')

        p = self.declare_parameter
        self.joint_state_topic = p(
            'joint_state_topic', '/joint_states').value
        self.odom_topic = p('odom_topic', '/odom').value
        self.image_topic = p(
            'camera_image_topic', '/mcc/camera/image_raw').value
        self.info_topic = p(
            'camera_info_topic', '/mcc/camera/camera_info').value
        self.aruco_manager = p(
            'aruco_manager', '/lifecycle_manager_aruco').value
        self.nav2_manager = p(
            'nav2_manager', '/lifecycle_manager_nav2').value
        self.sensor_timeout = float(p('sensor_timeout', 180.0).value)
        self.manager_timeout = float(p('manager_timeout', 300.0).value)
        self.poll_period = float(p('poll_period', 0.25).value)

        self.joint_state_seen = False
        self.odom_seen = False
        self.image_seen = False
        self.info_seen = False
        self._subscriptions = [
            self.create_subscription(
                JointState, self.joint_state_topic, self._joint_state_cb,
                qos_profile_default),
            self.create_subscription(
                Odometry, self.odom_topic, self._odom_cb,
                qos_profile_default),
            self.create_subscription(
                Image, self.image_topic, self._image_cb, qos_profile_default),
            self.create_subscription(
                CameraInfo, self.info_topic, self._info_cb,
                qos_profile_default),
        ]

        # Used to wait until the Nav2 servers are discoverable before
        # activating bt_navigator, which looks them up during activation.
        self.nav2_action_clients = [
            ('compute_path_to_pose',
             ActionClient(self, ComputePathToPose, 'compute_path_to_pose')),
            ('follow_path',
             ActionClient(self, FollowPath, 'follow_path')),
            ('spin', ActionClient(self, Spin, 'spin')),
            ('backup', ActionClient(self, BackUp, 'backup')),
            ('wait', ActionClient(self, Wait, 'wait')),
            ('drive_on_heading',
             ActionClient(self, DriveOnHeading, 'drive_on_heading')),
        ]

    # ------------------------------------------------------------------
    # Readiness probes
    # ------------------------------------------------------------------
    def _joint_state_cb(self, _msg):
        self.joint_state_seen = True

    def _odom_cb(self, _msg):
        self.odom_seen = True

    def _image_cb(self, _msg):
        self.image_seen = True

    def _info_cb(self, _msg):
        self.info_seen = True

    def _wait_for(self, predicate, timeout):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            if predicate():
                return True
            rclpy.spin_once(self, timeout_sec=min(0.1, self.poll_period))
        return predicate()

    # ------------------------------------------------------------------
    # Lifecycle manager helpers
    # ------------------------------------------------------------------
    def _call(self, client, request, timeout=None):
        future = client.call_async(request)
        deadline = None if timeout is None else time.monotonic() + timeout
        while rclpy.ok() and not future.done():
            if deadline is not None and time.monotonic() >= deadline:
                break
            rclpy.spin_once(self, timeout_sec=0.1)
        if not future.done():
            return None
        try:
            return future.result()
        except Exception as exc:
            self.get_logger().error(f'service call failed: {exc}')
            return None

    def _manager_active(self, manager):
        client = self.create_client(Trigger, f'{manager}/is_active')
        if not client.wait_for_service(timeout_sec=1.0):
            self.destroy_client(client)
            return False
        response = self._call(client, Trigger.Request(), 2.0)
        self.destroy_client(client)
        return bool(response is not None and response.success)

    def _start_manager(self, manager, timeout):
        if self._manager_active(manager):
            return True

        client = self.create_client(
            ManageLifecycleNodes, f'{manager}/manage_nodes')
        if not client.wait_for_service(timeout_sec=30.0):
            self.get_logger().error(f'{manager}/manage_nodes is not available')
            self.destroy_client(client)
            return False

        request = ManageLifecycleNodes.Request()
        request.command = ManageLifecycleNodes.Request.STARTUP
        self.get_logger().info(f'Activating managed nodes of {manager}')
        response = self._call(client, request, timeout)
        self.destroy_client(client)
        if response is None or not response.success:
            self.get_logger().error(f'{manager} failed to activate its nodes')
            return False
        return self._wait_for(lambda: self._manager_active(manager), 5.0)

    def _send_manager_command(self, manager, command):
        client = self.create_client(
            ManageLifecycleNodes, f'{manager}/manage_nodes')
        if not client.wait_for_service(timeout_sec=30.0):
            self.get_logger().error(f'{manager}/manage_nodes is not available')
            self.destroy_client(client)
            return False
        request = ManageLifecycleNodes.Request()
        request.command = command
        response = self._call(client, request, self.manager_timeout)
        self.destroy_client(client)
        return bool(response is not None and response.success)

    def _start_nav2(self):
        if self._manager_active(self.nav2_manager):
            return True

        # Configure first, wait until the action servers bt_navigator needs are
        # discoverable, then activate.  Activating straight from unconfigured
        # can lose the 1 s action-server race in bt_navigator.
        if not self._send_manager_command(
                self.nav2_manager, ManageLifecycleNodes.Request.CONFIGURE):
            return False

        for name, client in self.nav2_action_clients:
            if not client.wait_for_server(timeout_sec=30.0):
                self.get_logger().error(
                    f'Action server {name} is not available')
                return False

        if not self._send_manager_command(
                self.nav2_manager, ManageLifecycleNodes.Request.RESUME):
            return False
        return self._wait_for(
            lambda: self._manager_active(self.nav2_manager), 5.0)

    # ------------------------------------------------------------------
    # Sequence
    # ------------------------------------------------------------------
    def run(self):
        stages = 4
        start = time.monotonic()

        self.get_logger().info(
            f'[1/{stages}] waiting for controller outputs on '
            f'{self.joint_state_topic} and {self.odom_topic}')
        if not self._wait_for(
                lambda: self.joint_state_seen and self.odom_seen,
                self.sensor_timeout):
            self.get_logger().error(
                'Controllers did not publish joint states and odometry')
            return False

        self.get_logger().info(
            f'[2/{stages}] waiting for camera data on '
            f'{self.image_topic} and {self.info_topic}')
        if not self._wait_for(
                lambda: self.image_seen and self.info_seen,
                self.sensor_timeout):
            self.get_logger().error(
                'Camera did not publish both image and camera_info')
            return False

        self.get_logger().info(
            f'[3/{stages}] activating ArUco via {self.aruco_manager} '
            '(activation includes calibration)')
        # No timeout: in a match the tags may only become visible long after
        # the computer was started.
        if not self._start_manager(self.aruco_manager, timeout=None):
            return False

        self.get_logger().info(
            f'[4/{stages}] activating Nav2 via {self.nav2_manager}')
        if not self._start_nav2():
            return False

        self.get_logger().info(
            f'Stack ready in {time.monotonic() - start:.1f}s')
        return True


def main():
    rclpy.init()
    node = StackSupervisor()
    try:
        ok = node.run()
    except KeyboardInterrupt:
        ok = False
    finally:
        if not ok:
            node.get_logger().fatal('Stack startup failed')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
