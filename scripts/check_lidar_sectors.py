import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanCheck(Node):
    def __init__(self):
        super().__init__('scan_sector_check')

        self.sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.callback,
            qos_profile_sensor_data
        )

    def callback(self, msg):
        sectors = {
            'front': [],
            'left': [],
            'right': [],
            'rear': []
        }

        for i, distance in enumerate(msg.ranges):
            angle = msg.angle_min + i * msg.angle_increment
            angle = math.atan2(math.sin(angle), math.cos(angle))
            degrees = math.degrees(angle)

            if not math.isfinite(distance):
                continue

            if not msg.range_min <= distance <= msg.range_max:
                continue

            if abs(degrees) <= 30:
                sectors['front'].append(distance)
            elif 30 < degrees <= 100:
                sectors['left'].append(distance)
            elif -100 <= degrees < -30:
                sectors['right'].append(distance)
            else:
                sectors['rear'].append(distance)

        print('\n===== LIDAR SECTORS =====')

        for name, values in sectors.items():
            if values:
                print(
                    f'{name:>6}: minimum={min(values):.3f} m, '
                    f'valid points={len(values)}'
                )
            else:
                print(f'{name:>6}: no valid returns')

        print('=========================\n')
        rclpy.shutdown()


def main():
    rclpy.init()
    node = ScanCheck()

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
