#!/usr/bin/env python3
"""把 Nav2 的 /cmd_vel 转发给差速控制器订阅的 /diff_cont/cmd_vel_unstamped。

Nav2 默认往 /cmd_vel 发 Twist，而 diff_drive_controller 订阅的是带命名空间前缀的
/diff_cont/cmd_vel_unstamped。两者名字不同，中间必须有这个转发。
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

IN_TOPIC = '/cmd_vel'
OUT_TOPIC = '/diff_cont/cmd_vel_unstamped'


class CmdVelRelay(Node):
    def __init__(self):
        super().__init__('cmd_vel_relay')
        self.pub = self.create_publisher(Twist, OUT_TOPIC, 10)
        self.sub = self.create_subscription(Twist, IN_TOPIC, self.on_cmd, 10)
        self.count = 0
        self.get_logger().info(f'relay started: {IN_TOPIC} -> {OUT_TOPIC}')

    def on_cmd(self, msg: Twist):
        self.pub.publish(msg)
        self.count += 1
        if self.count % 100 == 1:
            self.get_logger().info(
                f'forwarded {self.count} msgs, last v={msg.linear.x:.2f} w={msg.angular.z:.2f}')


def main():
    rclpy.init()
    node = CmdVelRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
