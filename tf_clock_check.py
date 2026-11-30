#!/usr/bin/env python3

import time
import rclpy

from rclpy.node import Node
from tf2_msgs.msg import TFMessage


class TFClockCheck(Node):
    def __init__(self):
        super().__init__('tf_clock_check')

        self.subscription = self.create_subscription(
            TFMessage,
            '/tf',
            self.tf_callback,
            100
        )

        self.get_logger().info('Monitoring odom -> base_link timestamps')

    def tf_callback(self, msg):
        now_ns = time.time_ns()

        for transform in msg.transforms:
            if (
                transform.header.frame_id == 'odom'
                and transform.child_frame_id == 'base_link'
            ):
                stamp = transform.header.stamp
                stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec

                age_ms = (now_ns - stamp_ns) / 1_000_000

                print(
                    f'TF timestamp: {stamp.sec}.{stamp.nanosec:09d} | '
                    f'Local time: {now_ns / 1e9:.9f} | '
                    f'Delay: {age_ms:+.2f} ms',
                    flush=True
                )


def main():
    rclpy.init()
    node = TFClockCheck()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()