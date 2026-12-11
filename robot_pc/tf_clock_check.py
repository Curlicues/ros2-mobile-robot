#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_msgs.msg import TFMessage


class TFClockCheck(Node):
    def __init__(self):
        super().__init__('tf_clock_check')
        self.latest = {('map', 'odom'): None, ('odom', 'base_link'): None}
        self.subscription = self.create_subscription(
            TFMessage, '/tf', self.tf_callback, qos_profile_sensor_data)
        self.timer = self.create_timer(1.0, self.report)

    def tf_callback(self, msg):
        for transform in msg.transforms:
            key = (transform.header.frame_id, transform.child_frame_id)
            if key in self.latest:
                stamp = transform.header.stamp
                self.latest[key] = stamp.sec * 1_000_000_000 + stamp.nanosec

    def report(self):
        now_ns = self.get_clock().now().nanoseconds
        fields = []
        for (parent, child), stamp_ns in self.latest.items():
            label = f'{parent} -> {child}'
            if stamp_ns is None:
                fields.append(f'{label}: waiting')
            else:
                age = (now_ns - stamp_ns) / 1e9
                seconds, nanos = divmod(stamp_ns, 1_000_000_000)
                fields.append(f'{label}: stamp={seconds}.{nanos:09d} age={age:+.3f}s')
        print(' | '.join(fields), flush=True)


def main():
    rclpy.init()
    node = TFClockCheck()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
