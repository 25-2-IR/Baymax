#!/usr/bin/env python3
"""Nav2 /cmd_vel → /ego/cmd_vel 릴레이.

Nav2(velocity_smoother) 출력 /cmd_vel 을 로봇이 구독하는 /ego/cmd_vel 로 전달.
PARK_REVERSE 상태에서는 parking_node 가 /ego/cmd_vel 에 직접 쓰고 Nav2 목표가
취소돼 있으므로 충돌 없음.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class CmdVelRelayNode(Node):
    def __init__(self):
        super().__init__('cmd_vel_relay')
        self._pub = self.create_publisher(Twist, '/ego/cmd_vel', 10)
        self.create_subscription(Twist, '/cmd_vel', self._cb, 10)
        self.get_logger().info('cmd_vel_relay: /cmd_vel → /ego/cmd_vel')

    def _cb(self, msg: Twist):
        self._pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelRelayNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
