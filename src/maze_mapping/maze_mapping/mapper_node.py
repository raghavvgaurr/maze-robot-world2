import math

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy, qos_profile_sensor_data)
from sensor_msgs.msg import LaserScan


class MazeMapper(Node):
    """Log-odds occupancy grid in the odom frame (origin = robot spawn)."""

    RES = 0.1        # m per cell
    W = 140
    H = 120
    ORIGIN_X = -2.0
    ORIGIN_Y = -6.0
    L_OCC = 0.85
    L_FREE = -0.4
    L_MAX = 5.0

    def __init__(self):
        super().__init__('maze_mapper')
        self.logodds = np.zeros((self.H, self.W))
        self.pose = None

        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan,
                                 qos_profile_sensor_data)

        map_qos = QoSProfile(depth=1,
                             reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', map_qos)
        self.create_timer(0.5, self.publish_map)
        self.get_logger().info('maze_mapper ready')

    def on_odom(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, yaw)

    def cell_index(self, px, py):
        ix = np.floor((px - self.ORIGIN_X) / self.RES).astype(int)
        iy = np.floor((py - self.ORIGIN_Y) / self.RES).astype(int)
        ok = (ix >= 0) & (ix < self.W) & (iy >= 0) & (iy < self.H)
        return np.unique(iy[ok] * self.W + ix[ok])

    def on_scan(self, scan):
        if self.pose is None:
            return
        x, y, yaw = self.pose
        r = np.array(scan.ranges, dtype=float)
        ang = yaw + scan.angle_min + np.arange(len(r)) * scan.angle_increment

        hit = np.isfinite(r) & (r >= scan.range_min) & (r <= scan.range_max)
        miss = np.isposinf(r)          # nothing in range: free space only
        keep = hit | miss
        r_eff = np.where(hit, r, scan.range_max)

        # free space: sample along each ray, stopping one cell before the end
        ds = np.arange(0.0, scan.range_max, self.RES / 2.0)[None, :]
        mask = (ds < (r_eff[:, None] - self.RES)) & keep[:, None]
        px = (x + ds * np.cos(ang)[:, None])[mask]
        py = (y + ds * np.sin(ang)[:, None])[mask]
        flat = self.logodds.reshape(-1)
        flat[self.cell_index(px, py)] += self.L_FREE

        # occupied: the cell where a beam actually hit something
        ex = x + r[hit] * np.cos(ang[hit])
        ey = y + r[hit] * np.sin(ang[hit])
        flat[self.cell_index(ex, ey)] += self.L_OCC

        np.clip(self.logodds, -self.L_MAX, self.L_MAX, out=self.logodds)

    def publish_map(self):
        data = np.full((self.H, self.W), -1, dtype=np.int8)
        data[self.logodds < -0.5] = 0
        data[self.logodds > 0.5] = 100
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.info.resolution = self.RES
        msg.info.width = self.W
        msg.info.height = self.H
        msg.info.origin.position.x = self.ORIGIN_X
        msg.info.origin.position.y = self.ORIGIN_Y
        msg.info.origin.orientation.w = 1.0
        msg.data = data.reshape(-1).tolist()
        self.map_pub.publish(msg)


def main():
    rclpy.init()
    node = MazeMapper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
