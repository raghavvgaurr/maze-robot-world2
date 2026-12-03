import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float32MultiArray


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class MazeController(Node):
    def __init__(self):
        super().__init__('maze_controller')
        self.declare_parameter('max_lin', 1)
        self.declare_parameter('max_ang', 0.8)
        self.declare_parameter('lookahead', 1.0)
        self.declare_parameter('goal_tol', 0.3)
        self.declare_parameter('stop_dist', 1.0)
        self.pose = None
        self.path = []
        self.front = 10.0
        self.done = False
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(Path, '/path', self.on_path, 10)
        self.create_subscription(Float32MultiArray, '/obstacle_ranges',
                                 self.on_ranges, 10)
        self.create_timer(0.1, self.step)
        self.get_logger().info('maze_controller ready')

    def on_odom(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, yaw)

    def on_path(self, m):
        self.path = [(p.pose.position.x, p.pose.position.y) for p in m.poses]

    def on_ranges(self, m):
        if m.data:
            self.front = m.data[0]  # order: front, front_left, left, right, ...

    def step(self):
        cmd = Twist()
        if self.pose is None or not self.path:
            self.cmd_pub.publish(cmd)  # no path means stand still
            return
        x, y, yaw = self.pose
        gx, gy = self.path[-1]
        if math.hypot(gx - x, gy - y) < self.get_parameter('goal_tol').value:
            if not self.done:
                self.get_logger().info('GOAL REACHED')
                self.done = True
            self.cmd_pub.publish(cmd)
            return

        dists = [math.hypot(px - x, py - y) for px, py in self.path]
        i = min(range(len(dists)), key=dists.__getitem__)
        j = i
        look = self.get_parameter('lookahead').value
        while j < len(self.path) - 1 and dists[j] < look:
            j += 1
        tx, ty = self.path[j]

        err = wrap(math.atan2(ty - y, tx - x) - yaw)
        max_lin = self.get_parameter('max_lin').value
        max_ang = self.get_parameter('max_ang').value
        if abs(err) > 0.6:
            lin = 0.0  # turn in place first
        else:
            lin = max_lin * (1.0 - abs(err))
        ang = clamp(1.5 * err, -max_ang, max_ang)

        if lin > 0.0 and self.front < self.get_parameter('stop_dist').value:
            lin = 0.0
            self.get_logger().warn('obstacle ahead, holding',
                                   throttle_duration_sec=2.0)
        cmd.linear.x = lin
        cmd.angular.z = ang
        self.cmd_pub.publish(cmd)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = MazeController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(10):  # always leave the robot stopped
            node.cmd_pub.publish(Twist())
            time.sleep(0.05)
        node.destroy_node()
        rclpy.try_shutdown()

