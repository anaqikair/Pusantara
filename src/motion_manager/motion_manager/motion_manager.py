import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data


class MotionManager(Node):

    def __init__(self):
        super().__init__('motion_manager')

        self.declare_parameter('mode', 'SAFE')
        self.declare_parameter('stop_distance', 0.35)
        self.declare_parameter('warning_distance', 0.60)
        self.declare_parameter('front_angle', 30.0)
        self.declare_parameter('scan_timeout', 0.75)

        self.mode = self.get_parameter('mode').value.upper()
        self.stop_distance = self.get_parameter('stop_distance').value
        self.warning_distance = self.get_parameter('warning_distance').value
        self.front_angle = self.get_parameter('front_angle').value
        self.scan_timeout = self.get_parameter('scan_timeout').value

        self.front_distance = float('inf')
        self.last_scan_time = None
        self.last_command = 'M,0,0'
        self.last_sent_command = ''
        self.last_safety_reason = None

        self.command_sub = self.create_subscription(
            String, '/robot_command',
            self.command_callback, 10
        )

        self.scan_sub = self.create_subscription(
            LaserScan, '/scan',
            self.scan_callback, qos_profile_sensor_data
        )

        self.safe_pub = self.create_publisher(
            String, '/safe_robot_command', 10
        )

        self.safety_timer = self.create_timer(
            0.1, self.safety_loop
        )

        self.get_logger().info(
            'Motion Manager Started - Safety Enabled'
        )

    def scan_callback(self, msg):
        front = []
        front_angle = math.radians(self.front_angle)

        for i, distance in enumerate(msg.ranges):
            angle = msg.angle_min + i * msg.angle_increment
            angle = math.atan2(math.sin(angle), math.cos(angle))

            if abs(angle) > front_angle:
                continue

            if not math.isfinite(distance):
                continue

            if distance < msg.range_min or distance > msg.range_max:
                continue

            front.append(distance)

        self.front_distance = min(front) if front else float('inf')
        self.last_scan_time = time.monotonic()

    def command_callback(self, msg):
        self.last_command = msg.data.strip()

    def parse_motor_command(self, cmd):
        try:
            if not cmd.startswith('M,'):
                return None

            parts = cmd.split(',')
            if len(parts) != 3:
                return None

            return int(parts[1]), int(parts[2])

        except (ValueError, IndexError):
            return None

    def moving_forward(self, cmd):
        result = self.parse_motor_command(cmd)

        if result is not None:
            right, left = result
            return right > 0 or left > 0

        return cmd == 'W'

    def publish_if_changed(self, cmd):
        if cmd == self.last_sent_command:
            return

        msg = String()
        msg.data = cmd
        self.safe_pub.publish(msg)
        self.last_sent_command = cmd

    def safety_stop(self, reason):
        if reason != self.last_safety_reason:
            self.get_logger().warn(reason)

        self.last_safety_reason = reason
        self.publish_if_changed('M,0,0')

    def safety_loop(self):
        self.mode = self.get_parameter('mode').value.upper()

        cmd = self.last_command

        # Reject malformed motor commands
        if cmd.startswith('M,') and self.parse_motor_command(cmd) is None:
            self.safety_stop('Invalid motor command - STOP')
            return

        # Apply front safety to forward movement and pivot turns
        if self.moving_forward(cmd):

            if self.last_scan_time is None:
                self.safety_stop('No LiDAR data received - STOP')
                return

            scan_age = time.monotonic() - self.last_scan_time

            if scan_age > self.scan_timeout:
                self.safety_stop(
                    f'LiDAR timeout ({scan_age:.2f}s) - STOP'
                )
                return

            if self.front_distance <= self.stop_distance:
                self.safety_stop(
                    f'Obstacle at {self.front_distance:.2f}m - STOP'
                )
                return

            if (
                self.mode == 'ASSIST'
                and self.front_distance <= self.warning_distance
            ):
                self.last_safety_reason = 'SLOWDOWN'
                self.publish_if_changed('M,10,10')
                return

        # OVERRIDE does not bypass obstacle or LiDAR safety.
        self.last_safety_reason = None
        self.publish_if_changed(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = MotionManager()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_if_changed('M,0,0')
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
