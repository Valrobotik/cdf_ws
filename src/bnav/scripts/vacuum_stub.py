#!/usr/bin/env python3
"""Test-only stub for /vacuum/front.

Provides the same SetBool service and attached Bool topic as the Gazebo
vacuum plugin, without controlling any physical suction hardware.
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from std_srvs.srv import SetBool


class VacuumStub(Node):
    def __init__(self):
        super().__init__('vacuum_stub')
        self.declare_parameter('attached_on_enable', True)
        self.attached_on_enable = bool(
            self.get_parameter('attached_on_enable').value)
        self.attached_pub = self.create_publisher(Bool, '/vacuum/front/attached', 10)
        self.create_service(SetBool, '/vacuum/front', self.on_set)
        self.state = False
        self.timer = self.create_timer(1.0, self.publish_state)
        self.publish_state()
        self.get_logger().warning('VACUUM STUB ACTIVE: no physical suction control')

    def on_set(self, request, response):
        self.state = bool(request.data)
        response.success = True
        response.message = 'vacuum stub ' + ('enabled' if self.state else 'disabled')
        self.publish_state()
        self.get_logger().info(response.message)
        return response

    def publish_state(self):
        msg = Bool()
        msg.data = self.state and self.attached_on_enable
        self.attached_pub.publish(msg)


def main():
    rclpy.init()
    node = VacuumStub()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
