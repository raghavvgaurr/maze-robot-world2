import math
import re
import subprocess
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def true_yaw():
    out = subprocess.run(
        ['gz', 'topic', '-e', '-n', '1', '-t', '/world/maze_world/pose/info'],
        capture_output=True, text=True, timeout=30).stdout
    blk = out[out.index('name: "maze_robot"'):]
    o = blk[blk.index('orientation'):]
    z = float(re.search(r'z:\s*(\S+)', o).group(1))
    w = float(re.search(r'w:\s*(\S+)', o).group(1))
    return 2.0 * math.atan2(z, w)


rclpy.init()
n = rclpy.create_node('yaw_test')
pub = n.create_publisher(Twist, '/cmd_vel', 10)
odom = {}


def cb(m):
    q = m.pose.pose.orientation
    odom['yaw'] = 2.0 * math.atan2(q.z, q.w)


n.create_subscription(Odometry, '/odom', cb, 10)
while pub.get_subscription_count() == 0 or 'yaw' not in odom:
    rclpy.spin_once(n, timeout_sec=0.1)

o0, t0 = odom['yaw'], true_yaw()
cmd = Twist()
cmd.angular.z = 0.4
end = time.time() + 4.0
while time.time() < end:
    pub.publish(cmd)
    rclpy.spin_once(n, timeout_sec=0.1)
end = time.time() + 3.0
while time.time() < end:
    pub.publish(Twist())
    rclpy.spin_once(n, timeout_sec=0.1)

o1, t1 = odom['yaw'], true_yaw()
do, dt = math.degrees(wrap(o1 - o0)), math.degrees(wrap(t1 - t0))
print(f'odom turned {do:.1f} deg, true turn {dt:.1f} deg, ratio {do / dt:.2f}')
rclpy.shutdown()
