#!/usr/bin/env python3
"""Publish the Nav2 footprint from the robot URDF.

The base footprint covers the chassis, the four mecanum wheels and the front
suction cup.  When the vacuum reports an attached box, the footprint is
replaced by the footprint of the robot plus the box hanging in front of it.
"""

import rclpy
from geometry_msgs.msg import Point32, Polygon
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from std_msgs.msg import Bool


def polygon(points):
    msg = Polygon()
    for x, y in points:
        msg.points.append(Point32(x=x, y=y, z=0.0))
    return msg


BASE_INFLATION_RADIUS = 0.20
HELD_INFLATION_RADIUS = 0.33

BASE_FOOTPRINT = polygon([
    # front centre, front-right corner, right wheel, rear-right wheel,
    # rear-right corner, rear-left corner, left wheel, front-left wheel,
    # front-left corner, front centre
    (0.175, 0.015),
    (0.160, 0.084),
    (0.108, 0.104),
    (-0.108, 0.104),
    (-0.160, 0.084),
    (-0.160, -0.084),
    (-0.108, -0.104),
    (0.108, -0.104),
    (0.160, -0.084),
    (0.175, -0.015),
])

# Robot plus a 320 x 110 mm box held across the front suction cup.  The box
# centre is 0.215 m ahead of base_link; its long axis is across the robot.
HELD_FOOTPRINT = polygon([
    (0.270, 0.160),
    (0.270, -0.160),
    (-0.160, -0.160),
    (-0.160, 0.160),
])


class DynamicFootprint(Node):
    def __init__(self):
        super().__init__('dynamic_footprint')
        self.attached = False
        self.base_pub = self.create_publisher(
            Polygon, '/local_costmap/footprint', 10)
        self.global_pub = self.create_publisher(
            Polygon, '/global_costmap/footprint', 10)
        self.create_subscription(
            Bool, '/vacuum/front/attached', self.on_attached, 10)
        self.param_clients = [
            self.create_client(
                SetParameters, '/local_costmap/local_costmap/set_parameters'),
            self.create_client(
                SetParameters, '/global_costmap/global_costmap/set_parameters'),
        ]
        # The costmap footprint input is volatile, so publish periodically
        # even when the state has not changed.
        self.create_timer(0.2, self.publish_footprint)
        self.get_logger().info('Dynamic footprint node started')

    def set_inflation_radius(self, radius):
        for client in self.param_clients:
            if not client.service_is_ready():
                continue
            request = SetParameters.Request()
            request.parameters = [Parameter(
                name='inflation_layer.inflation_radius',
                value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE,
                    double_value=radius))]
            client.call_async(request)

    def on_attached(self, msg):
        if msg.data != self.attached:
            self.attached = msg.data
            self.set_inflation_radius(
                HELD_INFLATION_RADIUS if self.attached else BASE_INFLATION_RADIUS)
            self.get_logger().info(
                f"Footprint switched to "
                f"{'carrying a box' if self.attached else 'base'}")

    def publish_footprint(self):
        footprint = HELD_FOOTPRINT if self.attached else BASE_FOOTPRINT
        self.base_pub.publish(footprint)
        self.global_pub.publish(footprint)


def main(args=None):
    rclpy.init(args=args)
    node = DynamicFootprint()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
