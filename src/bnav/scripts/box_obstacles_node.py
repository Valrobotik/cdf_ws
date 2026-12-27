#!/usr/bin/env python3
"""
box_obstacles: turns the boxes detected by aruco_node into an occupancy grid for Nav2.

Subscribes
  /aruco/boxes (geometry_msgs/PoseArray)  box centres + yaw in the map frame (from aruco_node)
  /map         (nav_msgs/OccupancyGrid)   only used to copy the grid geometry
Publishes
  /box_map               (nav_msgs/OccupancyGrid)  boxes only, same geometry as /map
  /box_obstacles/markers (visualization_msgs/MarkerArray)  footprints for RViz

/box_map is consumed by an extra nav2_costmap_2d::StaticLayer in the global and
local costmaps (see nav2_params.yaml), placed before the inflation layer.
"""

import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseArray, PoseStamped, PoseWithCovarianceStamped
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from std_msgs.msg import Bool
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray

from bnav.box_map import BoxTracker, HeldBoxFilter, rasterize_boxes


def quaternion_to_yaw(q):
    """Yaw from a geometry_msgs Quaternion."""
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class BoxObstaclesNode(Node):
    def __init__(self):
        super().__init__("box_obstacles")

        p = self.declare_parameter
        self.boxes_topic = p("boxes_topic", "/aruco/boxes").value
        self.base_map_topic = p("base_map_topic", "/map").value
        self.grid_topic = p("grid_topic", "/box_map").value
        self.viz_topic = p("viz_topic", "/box_obstacles/markers").value
        self.robot_pose_topic = p("robot_pose_topic", "/pose").value
        self.robot_base_frame = p("robot_base_frame", "base_link").value
        self.attached_topic = p("attached_topic", "/vacuum/front/attached").value
        self.selected_box_topic = p("selected_box_topic", "/box_mission/selected_box").value
        self.selected_match_distance = p("selected_match_distance", 0.15).value
        self.deposited_box_topic = p("deposited_box_topic", "/box_mission/deposited_box").value
        self.held_forward_min = p("held_forward_min", 0.08).value
        self.held_forward_max = p("held_forward_max", 0.42).value
        self.held_lateral_max = p("held_lateral_max", 0.12).value
        self.held_expected_forward = p("held_expected_forward", 0.215).value
        self.held_stack_radius = p("held_stack_radius", 0.10).value
        self.robot_pose_timeout = p("robot_pose_timeout", 1.0).value
        self.box_length = p("box_length", 0.32).value
        self.box_width = p("box_width", 0.11).value
        self.footprint_padding = p("footprint_padding", 0.0).value
        self.timeout = p("timeout", 0.0).value
        self.no_message_timeout = p("no_message_timeout", 1.0).value
        self.heartbeat = p("heartbeat_period", 2.0).value
        publish_rate = p("publish_rate", 10.0).value

        self.tracker = BoxTracker(p("association_distance", 0.08).value, self.timeout,
                                  p("max_boxes", 15).value)
        self.robot_pose = None
        self.robot_yaw = 0.0
        self.robot_pose_stamp = 0.0
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.attached = False
        self.selected_pose = None
        self.selected_relative = None
        self.deposited_boxes = []
        self.held_filter = HeldBoxFilter(
            forward_min=self.held_forward_min,
            forward_max=self.held_forward_max,
            lateral_max=self.held_lateral_max,
            expected_forward=self.held_expected_forward,
            stack_radius=self.held_stack_radius)
        self.base_map = None
        self.last_grid = None
        self.last_publish = 0.0

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, self.base_map_topic, self.on_base_map, latched)
        self.create_subscription(PoseArray, self.boxes_topic, self.on_boxes, 10)
        self.create_subscription(
            PoseWithCovarianceStamped, self.robot_pose_topic, self.on_robot_pose, 10)
        self.create_subscription(Bool, self.attached_topic, self.on_attached, 10)
        self.create_subscription(
            PoseStamped, self.selected_box_topic, self.on_selected_box, 10)
        self.create_subscription(
            PoseStamped, self.deposited_box_topic, self.on_deposited_box, 10)
        self.grid_pub = self.create_publisher(OccupancyGrid, self.grid_topic, latched)
        self.viz_pub = self.create_publisher(MarkerArray, self.viz_topic, 10)
        self.create_timer(1.0 / publish_rate, self.on_timer)

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_base_map(self, msg):
        self.base_map = msg

    def on_boxes(self, msg):
        if self.base_map and msg.header.frame_id != self.base_map.header.frame_id:
            self.get_logger().warning(
                f"boxes are in '{msg.header.frame_id}', map is '{self.base_map.header.frame_id}'",
                throttle_duration_sec=5.0)
        boxes = [dict(x=b.position.x, y=b.position.y,
                      yaw=2.0 * math.atan2(b.orientation.z, b.orientation.w),
                      hl=self.box_length / 2.0, hw=self.box_width / 2.0)
                 for b in msg.poses]
        if self.tracker.update(boxes, self.now_s()):
            self.get_logger().warning("too many boxes, ignoring extras", throttle_duration_sec=5.0)

    def on_robot_pose(self, msg):
        self.robot_pose = msg.pose.pose.position
        self.robot_yaw = quaternion_to_yaw(msg.pose.pose.orientation)
        self.robot_pose_stamp = self.now_s()

    def on_selected_box(self, msg):
        self.selected_pose = msg.pose
        self.selected_relative = None

    def on_deposited_box(self, msg):
        self.deposited_boxes.append(dict(
            x=msg.pose.position.x, y=msg.pose.position.y,
            yaw=2.0 * math.atan2(msg.pose.orientation.z, msg.pose.orientation.w),
            hl=self.box_length / 2.0, hw=self.box_width / 2.0))

    def on_attached(self, msg):
        self.attached = msg.data
        if not self.attached:
            self.held_filter.reset()
            self.selected_pose = None
            self.selected_relative = None

    def on_timer(self):
        self.tracker.expire(self.now_s(), self.no_message_timeout)
        boxes = self.tracker.boxes()
        stamp = self.get_clock().now().to_msg()

        # Prefer the map->base_link TF; /pose is only a fallback because it
        # depends on the robot ArUco tag being visible.
        if self.base_map is not None:
            try:
                tf = self.tf_buffer.lookup_transform(
                    self.base_map.header.frame_id, self.robot_base_frame, Time())
                self.robot_pose = tf.transform.translation
                self.robot_yaw = quaternion_to_yaw(tf.transform.rotation)
                self.robot_pose_stamp = self.now_s()
            except TransformException as exc:
                self.get_logger().warning(
                    f"map -> {self.robot_base_frame} unavailable: {exc}",
                    throttle_duration_sec=5.0)

        # Remove the selected pickup box immediately after suction attaches,
        # using its robot-relative pose. This does not depend on the box still
        # being detected in the gripper and prevents the robot from treating
        # the just-grasped box as an obstacle.
        selected_removed = False
        if (self.attached and self.selected_pose is not None and
                self.robot_pose is not None and
                self.now_s() - self.robot_pose_stamp < self.robot_pose_timeout):
            if self.selected_relative is None:
                c, s = math.cos(self.robot_yaw), math.sin(self.robot_yaw)
                dx = self.selected_pose.position.x - self.robot_pose.x
                dy = self.selected_pose.position.y - self.robot_pose.y
                self.selected_relative = (
                    c * dx + s * dy, -s * dx + c * dy)
            forward, lateral = self.selected_relative
            c, s = math.cos(self.robot_yaw), math.sin(self.robot_yaw)
            px = self.robot_pose.x + c * forward - s * lateral
            py = self.robot_pose.y + s * forward + c * lateral
            kept = [
                b for b in boxes
                if math.hypot(b["x"] - px, b["y"] - py) > self.selected_match_distance]
            selected_removed = len(kept) != len(boxes)
            boxes = kept
            if selected_removed:
                self.get_logger().info(
                    "Excluding selected pickup box from /box_map",
                    throttle_duration_sec=1.0)

        # Remove the carried stack while keeping every other box as an
        # obstacle. The filter also latches its robot-relative position so a
        # brief ArUco miss does not republish the box.
        if (self.attached and self.robot_pose is not None and
                self.now_s() - self.robot_pose_stamp < self.robot_pose_timeout):
            boxes, held_indices = self.held_filter.apply(
                boxes, self.robot_pose.x, self.robot_pose.y, self.robot_yaw, self.attached)
            if held_indices:
                self.get_logger().info(
                    f"Excluding {len(held_indices)} carried box(es) from /box_map",
                    throttle_duration_sec=1.0)
            elif not selected_removed:
                self.get_logger().warning(
                    "Vacuum attached but no box found in the gripper zone",
                    throttle_duration_sec=2.0)

        # A deposited box is a real, persistent obstacle even after its tag
        # stops being detected. Keep it in the obstacle map for navigation.
        boxes = list(boxes) + list(self.deposited_boxes)

        if self.base_map is None:
            self.get_logger().warning(f"waiting for {self.base_map_topic}", throttle_duration_sec=5.0)
        else:
            info = self.base_map.info
            grid = rasterize_boxes(boxes, info.width, info.height, info.resolution,
                                   info.origin.position.x, info.origin.position.y,
                                   self.footprint_padding)
            now = self.now_s()
            if (self.last_grid is None or not np.array_equal(grid, self.last_grid)
                    or now - self.last_publish >= self.heartbeat):
                out = OccupancyGrid()
                out.header.stamp = stamp
                out.header.frame_id = self.base_map.header.frame_id
                out.info = info
                out.data = grid.ravel()
                self.grid_pub.publish(out)
                self.last_grid, self.last_publish = grid, now

        self.publish_markers(boxes, stamp)

    def publish_markers(self, boxes, stamp):
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        frame = self.base_map.header.frame_id if self.base_map else "map"
        for i, b in enumerate(boxes):
            m = Marker()
            m.header.stamp, m.header.frame_id = stamp, frame
            m.ns, m.id, m.type, m.action = "boxes", i, Marker.CUBE, Marker.ADD
            m.pose.position.x, m.pose.position.y = b["x"], b["y"]
            m.pose.position.z = self.box_width / 2.0
            m.pose.orientation.z = math.sin(b["yaw"] / 2.0)
            m.pose.orientation.w = math.cos(b["yaw"] / 2.0)
            m.scale.x, m.scale.y, m.scale.z = 2 * b["hl"], 2 * b["hw"], self.box_width
            m.color.r, m.color.g, m.color.b, m.color.a = 0.8, 0.5, 0.2, 0.7
            arr.markers.append(m)
        self.viz_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = BoxObstaclesNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()