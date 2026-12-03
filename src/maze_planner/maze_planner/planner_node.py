import heapq
import math
import pathlib
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)

SQ2 = math.sqrt(2.0)
MOVES = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
         (1, 1, SQ2), (1, -1, SQ2), (-1, 1, SQ2), (-1, -1, SQ2)]


def neighbors(blocked, cell):
    x, y = cell
    h, w = blocked.shape
    for dx, dy, c in MOVES:
        nx, ny = x + dx, y + dy
        if not (0 <= nx < w and 0 <= ny < h) or blocked[ny, nx]:
            continue
        if dx and dy and (blocked[y, nx] or blocked[ny, x]):
            continue  # no corner cutting
        yield (nx, ny), c


def octile(a, b):
    dx, dy = abs(a[0] - b[0]), abs(a[1] - b[1])
    return (dx + dy) + (SQ2 - 2.0) * min(dx, dy)


def reachable(blocked, start):
    seen = {start}
    stack = [start]
    while stack:
        cur = stack.pop()
        for nxt, _ in neighbors(blocked, cur):
            if nxt not in seen:
                seen.add(nxt)
                stack.append(nxt)
    return seen


def search(blocked, start, goal, algo):
    prev = {start: None}
    if algo in ('astar', 'dijkstra'):
        g = {start: 0.0}
        heap = [(0.0, start)]
        while heap:
            _, cur = heapq.heappop(heap)
            if cur == goal:
                break
            for nxt, c in neighbors(blocked, cur):
                ng = g[cur] + c
                if nxt not in g or ng < g[nxt]:
                    g[nxt] = ng
                    prev[nxt] = cur
                    h = octile(nxt, goal) if algo == 'astar' else 0.0
                    heapq.heappush(heap, (ng + h, nxt))
    else:  # bfs / dfs
        frontier = deque([start])
        seen = {start}
        while frontier:
            cur = frontier.popleft() if algo == 'bfs' else frontier.pop()
            if cur == goal:
                break
            for nxt, _ in neighbors(blocked, cur):
                if nxt not in seen:
                    seen.add(nxt)
                    prev[nxt] = cur
                    frontier.append(nxt)
    if goal not in prev:
        return None
    path, cur = [], goal
    while cur is not None:
        path.append(cur)
        cur = prev[cur]
    return path[::-1]


class MazePlanner(Node):
    def __init__(self):
        super().__init__('maze_planner')
        self.declare_parameter('algorithm', 'astar')  # astar|dijkstra|bfs|dfs
        self.declare_parameter('goal_x', 8.9)
        self.declare_parameter('goal_y', 0.0)
        self.declare_parameter('inflation', 0.35)
        # arena limits in the odom frame (spawn = origin, x forward, y left)
        self.declare_parameter('bounds_min_x', -0.5)
        self.declare_parameter('bounds_max_x', 9.1)
        self.declare_parameter('bounds_min_y', -4.8)
        self.declare_parameter('bounds_max_y', 4.8)
        self.grid = None
        self.pose = None
        map_qos = QoSProfile(depth=1,
                             reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.path_pub = self.create_publisher(Path, '/path', 10)
        self.create_timer(1.0, self.plan)
        self.get_logger().info('maze_planner ready')

    def on_map(self, msg):
        self.grid = msg

    def on_odom(self, msg):
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def build_blocked(self, inflation):
        g = self.grid
        w, h = g.info.width, g.info.height
        occ = np.array(g.data, dtype=np.int8).reshape(h, w) == 100
        # drop isolated stray hits: keep a cell only if it has 2+ neighbours
        p = np.pad(occ, 1)
        cnt = sum(p[1 + dy:1 + dy + h, 1 + dx:1 + dx + w].astype(int)
                  for dy in (-1, 0, 1) for dx in (-1, 0, 1))
        occ = occ & (cnt >= 3)
        r = int(math.ceil(inflation / g.info.resolution))
        pad = np.pad(occ, r)
        blocked = occ.copy()
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if dx * dx + dy * dy <= r * r:
                    blocked |= pad[r + dy:r + dy + h, r + dx:r + dx + w]
        return blocked

    @staticmethod
    def clear(blocked, cell, r):
        h, w = blocked.shape
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                x, y = cell[0] + dx, cell[1] + dy
                if dx * dx + dy * dy <= r * r and 0 <= x < w and 0 <= y < h:
                    blocked[y, x] = False

    def publish_path(self, cells, g):
        msg = Path()
        msg.header.frame_id = 'odom'
        msg.header.stamp = self.get_clock().now().to_msg()
        res = g.info.resolution
        for ix, iy in cells or []:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = g.info.origin.position.x + (ix + 0.5) * res
            ps.pose.position.y = g.info.origin.position.y + (iy + 0.5) * res
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.path_pub.publish(msg)

    def plan(self):
        if self.grid is None or self.pose is None:
            return
        g = self.grid
        res = g.info.resolution
        ox, oy = g.info.origin.position.x, g.info.origin.position.y
        w, h = g.info.width, g.info.height

        def to_cell(x, y):
            return int(math.floor((x - ox) / res)), int(math.floor((y - oy) / res))

        start = to_cell(*self.pose)
        goal = to_cell(self.get_parameter('goal_x').value,
                       self.get_parameter('goal_y').value)
        for name, c in (('start', start), ('goal', goal)):
            if not (0 <= c[0] < w and 0 <= c[1] < h):
                self.get_logger().warn(f'{name} is outside the map',
                                       throttle_duration_sec=5.0)
                self.publish_path(None, g)
                return

        blocked = self.build_blocked(self.get_parameter('inflation').value)
        # geofence: unknown space outside the arena is not free
        xs = ox + (np.arange(w) + 0.5) * res
        ys = oy + (np.arange(h) + 0.5) * res
        gp = self.get_parameter
        out_x = (xs < gp('bounds_min_x').value) | (xs > gp('bounds_max_x').value)
        out_y = (ys < gp('bounds_min_y').value) | (ys > gp('bounds_max_y').value)
        blocked |= out_x[None, :] | out_y[:, None]
        self.clear(blocked, start, 3)  # the robot's own cell is never blocked
        if blocked[goal[1], goal[0]]:
            self.get_logger().warn('goal cell is blocked', throttle_duration_sec=5.0)
            self.publish_path(None, g)
            return

        algo = str(self.get_parameter('algorithm').value).lower()
        if algo not in ('astar', 'dijkstra', 'bfs', 'dfs'):
            algo = 'astar'
        path = search(blocked, start, goal, algo)
        if path is None:
            seen = reachable(blocked, start)
            far = max(c[0] for c in seen)
            self.get_logger().warn(
                f'no path found: {len(seen)} cells reachable, '
                f'farthest x = {ox + far * res:.2f} m, '
                f'robot at ({self.pose[0]:.2f}, {self.pose[1]:.2f})',
                throttle_duration_sec=5.0)
            rows = []
            for iy in range(h - 1, -1, -2):
                row = ''
                for ix in range(0, w, 2):
                    ch = '#' if blocked[iy, ix] else '.'
                    if abs(ix - start[0]) <= 1 and abs(iy - start[1]) <= 1:
                        ch = 'S'
                    if abs(ix - goal[0]) <= 1 and abs(iy - goal[1]) <= 1:
                        ch = 'G'
                    row += ch
                rows.append(row)
            pathlib.Path('/tmp/planner_blocked.txt').write_text('\n'.join(rows) + '\n')
        else:
            self.get_logger().info(f'{algo}: {len(path)} cells',
                                   throttle_duration_sec=5.0)
        self.publish_path(path, g)


def main():
    rclpy.init()
    node = MazePlanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
