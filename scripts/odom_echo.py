#!/usr/bin/env python3
"""odom_echo — Live odometry display for calibration and debugging.

Subscribes to /odom and prints position, heading, and cumulative rotation
to the terminal. Cumulative yaw is tracked across full turns, making it
easy to measure rotation accuracy (e.g. 5 full turns = 1800 deg expected).

Usage
-----
After sourcing your workspace::

    ros2 run tongyi_canopen_driver odom_echo

Or run directly::

    python3 scripts/odom_echo.py

Note: Odometry resets to zero every time the driver node is (re)started.

Calibration workflow
--------------------
1. Place robot in open space with room to spin.
2. Start the driver node, then run this script.
3. Command N full turns (e.g. N=5) via teleop.
4. Read ``cum_yaw`` → expected = N × 360 deg.
5. Correction factor = expected / measured.
6. Update ``wheel_base`` in the YAML: new_value = old_value × correction.
"""

import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry


class OdomEcho(Node):
    def __init__(self):
        super().__init__('odom_echo')
        self.create_subscription(Odometry, '/odom', self._cb, 10)
        self._prev_yaw = None   # last wrapped yaw (rad)
        self._cum_yaw  = 0.0   # accumulated yaw across wrap-arounds (rad)
        self.get_logger().info('odom_echo started. Waiting for /odom ...')

    def _cb(self, msg: Odometry) -> None:
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation

        # Yaw from quaternion (wrapped to (-π, π])
        yaw = 2.0 * math.atan2(q.z, q.w)

        # Shortest-arc delta to accumulate across wrap-arounds
        if self._prev_yaw is not None:
            delta = yaw - self._prev_yaw
            delta = math.atan2(math.sin(delta), math.cos(delta))
            self._cum_yaw += delta
        self._prev_yaw = yaw

        dist = math.hypot(x, y)
        print(
            f'x={x:+.4f} m  y={y:+.4f} m  '
            f'yaw={math.degrees(yaw):+8.3f} deg  '
            f'cum_yaw={math.degrees(self._cum_yaw):+9.2f} deg  '
            f'dist={dist:.4f} m',
            end='\r', flush=True,
        )


def main():
    rclpy.init()
    node = OdomEcho()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print()  # newline after \r
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
