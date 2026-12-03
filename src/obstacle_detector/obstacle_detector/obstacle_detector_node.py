import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32MultiArray


class ObstacleDetector(Node):
    """Publishes [front, front_left, left, right, front_right, back] min ranges (m)."""

    # (name, centre angle rad, half-width rad); 0 rad = robot forward, CCW positive
    SECTORS = [
        ('front', 0.0, math.radians(20)),
        ('front_left', math.radians(45), math.radians(20)),
        ('left', math.radians(90), math.radians(15)),
        ('right', math.radians(-90), math.radians(15)),
        ('front_right', math.radians(-45), math.radians(20)),
        ('back', math.pi, math.radians(30)),
    ]

    def __init__(self):
        super().__init__('obstacle_detector')
        self.pub = self.create_publisher(Float32MultiArray, '/obstacle_ranges', 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.get_logger().info('obstacle_detector ready')

    @staticmethod
    def wrap(a):
        return math.atan2(math.sin(a), math.cos(a))

    def sector_min(self, scan, centre, half):
        best = float('inf')
        for i, r in enumerate(scan.ranges):
            if not math.isfinite(r) or r < scan.range_min or r > scan.range_max:
                continue  # inf = nothing in range, not an obstacle
            angle = scan.angle_min + i * scan.angle_increment
            if abs(self.wrap(angle - centre)) <= half:
                best = min(best, r)
        return best

    def on_scan(self, scan):
        msg = Float32MultiArray()
        # inf (nothing seen) is reported as range_max so downstream math stays finite
        msg.data = [
            min(self.sector_min(scan, c, h), scan.range_max)
            for _, c, h in self.SECTORS
        ]
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ObstacleDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
