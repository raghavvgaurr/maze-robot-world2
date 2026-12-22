# Autonomous Maze Navigation — World 2 (ROS 2 Jazzy + Gazebo Sim)

A differential-drive robot that maps an unknown arena with its LiDAR, plans a path on the fly
(A\*, Dijkstra, BFS or DFS) and drives itself to a goal, in the **World 2** environment
(a zigzag arena with three long walls whose gaps alternate sides).

Everything runs on ROS 2 Jazzy and Gazebo Sim (gz-sim, Harmonic), with no Nav2 or SLAM
toolbox: the mapper, planner and controller are written from scratch in Python.

**Live browser demo:** https://maze-robot-world2.vercel.app
(a JavaScript port of the mapper, planner and controller with a simple LiDAR and diff-drive
stand-in for Gazebo; source in [`web-demo/`](web-demo), self-check: `node web-demo/test_sim.js`)

---

## 1. How it works

```
 Gazebo (world2.sdf) ──/scan,/odom──► ros_gz_bridge
                                        │
          ┌─────────────────────────────┼──────────────────────────┐
          ▼                             ▼                          ▼
 obstacle_detector              maze_mapping (mapper_node)     maze_controller
 /scan → /obstacle_ranges       /scan + /odom → /map             ▲   │
          │                             │                        │   ▼
          │                             ▼                        │ /cmd_vel → Gazebo
          │                     maze_planner (planner_node)      │
          │                     /map + /odom → /path ────────────┘
          └──────────────── /obstacle_ranges ─────────────────────┘
```

| Package | Node | What it does |
|---|---|---|
| `maze_world` | – | Gazebo world `worlds/world2.sdf` (10 m × 10 m arena, 3 zigzag walls) |
| `maze_robot_description` | – | Robot URDF (`urdf/maze_robot.urdf`) and its xacro source |
| `maze_bringup` | – | Launch files and the ROS ↔ Gazebo bridge config |
| `obstacle_detector` | `obstacle_detector_node` | Splits `/scan` into 6 sectors and publishes the closest range in each on `/obstacle_ranges` (front, front_left, left, right, front_right, back) |
| `maze_mapping` | `mapper_node` | Log-odds occupancy grid (0.1 m cells, 14 m × 12 m) in the `odom` frame, published on `/map` |
| `maze_planner` | `planner_node` | Inflates obstacles by 0.35 m, applies an arena geofence, re-plans every second and publishes `/path` |
| `maze_controller` | `controller_node` | Pure-pursuit style follower: turns in place when the heading error is large, stops if something is closer than 1 m in front, prints `GOAL REACHED` |
| `maze_sensor` | – | Placeholder package (no nodes yet) |

**Frames.** The robot spawns at world `(0, -4.3)` facing +y. All planning happens in the
`odom` frame, whose origin is the spawn point: **x = forward from spawn, y = to the left**.
The default goal `(8.9, 0.0)` is therefore the far side of the arena, behind all three walls.

---

## 2. Requirements

- Ubuntu 24.04 (native or WSL2)
- ROS 2 **Jazzy** (`ros-jazzy-desktop`)
- Gazebo Sim Harmonic with the ROS bridge
- Python 3 with `numpy`

Install the ROS packages:

```bash
sudo apt update
sudo apt install -y ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge \
    ros-jazzy-robot-state-publisher ros-jazzy-xacro ros-jazzy-rviz2 \
    python3-colcon-common-extensions python3-numpy
```

`requirements.txt` lists the full set of apt packages used during development.

---

## 3. Build

```bash
git clone <this-repo-url> maze_robot_world2
cd maze_robot_world2
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

Run `source install/setup.bash` in **every new terminal** before using `ros2`.

---

## 4. Run

### Full autonomous run (simulation + mapping + planning + control)

```bash
ros2 launch maze_bringup auto.launch.py
```

Gazebo opens World 2, the robot explores and maps while driving, and the controller terminal
prints `GOAL REACHED` when it arrives.

Launch arguments:

| Argument | Default | Meaning |
|---|---|---|
| `goal_x` | `8.9` | Goal x in the odom frame (m, forward from spawn) |
| `goal_y` | `0.0` | Goal y in the odom frame (m, left of spawn) |
| `algorithm` | `astar` | `astar`, `dijkstra`, `bfs` or `dfs` |
| `world` | `world2.sdf` | World file inside `maze_world/worlds` |

Examples:

```bash
# compare planners
ros2 launch maze_bringup auto.launch.py algorithm:=dijkstra
ros2 launch maze_bringup auto.launch.py algorithm:=bfs

# a different goal
ros2 launch maze_bringup auto.launch.py goal_x:=6.0 goal_y:=2.0
```

### Simulation only (drive it yourself)

```bash
ros2 launch maze_bringup sim.launch.py
# in a second terminal (sudo apt install ros-jazzy-teleop-twist-keyboard)
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

### Visualise in RViz

```bash
rviz2 -d maze.rviz
```

Shows `/map`, `/path`, `/scan` and the robot model (fixed frame `odom`).

---

## 5. Useful checks

```bash
ros2 topic list                       # /scan /odom /map /path /cmd_vel /obstacle_ranges ...
ros2 topic echo /obstacle_ranges      # 6 sector distances
ros2 topic hz /map                    # ~2 Hz
ros2 param set /maze_planner algorithm dfs   # switch planner live
```

`tools/yaw_test.py` (run while `sim.launch.py` is up) spins the robot for 4 s and compares the
odometry yaw with Gazebo's true yaw, to check wheel-odometry calibration:

```bash
python3 tools/yaw_test.py
```

---

## 6. Tuning

Parameters can be changed with `ros2 param set` or added to the launch file.

| Node | Parameter | Default | Effect |
|---|---|---|---|
| `maze_planner` | `inflation` | `0.35` | Clearance kept from walls (m) |
| `maze_planner` | `bounds_min_x / max_x` | `-0.5 / 9.1` | Arena geofence, odom x (m) |
| `maze_planner` | `bounds_min_y / max_y` | `-4.8 / 4.8` | Arena geofence, odom y (m) |
| `maze_controller` | `max_lin` | `1` | Top forward speed (m/s) |
| `maze_controller` | `max_ang` | `0.8` | Top turn rate (rad/s) |
| `maze_controller` | `lookahead` | `1.0` | Pure-pursuit lookahead (m) |
| `maze_controller` | `goal_tol` | `0.3` | Distance counted as "arrived" (m) |
| `maze_controller` | `stop_dist` | `1.0` | Hold if an obstacle is this close in front (m) |

---

## 7. Troubleshooting

| Symptom | Fix |
|---|---|
| `Package 'maze_bringup' not found` | `source install/setup.bash` in that terminal |
| Robot never moves, planner logs `no path found` | The map is still unknown near the goal or inflation is too large; lower `inflation`. A coarse picture of the blocked grid is written to `/tmp/planner_blocked.txt` |
| `goal cell is blocked` | Pick a goal away from walls, or lower `inflation` |
| `obstacle ahead, holding` repeating | Something is within `stop_dist`; lower it slightly or move the obstacle |
| Gazebo window black on WSL | `export LIBGL_ALWAYS_SOFTWARE=1` before launching |
| No `/scan` data | Check the bridge is running: `ros2 node list` should show `ros_gz_bridge` |

---

## 8. Repository layout

```
maze_robot_world2/
├── README.md
├── requirements.txt
├── maze.rviz
├── tools/
│   └── yaw_test.py
└── src/
    ├── maze_bringup/            launch/{sim,auto}.launch.py, config/bridge.yaml
    ├── maze_world/              worlds/world2.sdf
    ├── maze_robot_description/  urdf/maze_robot.urdf(.xacro)
    ├── obstacle_detector/
    ├── maze_mapping/
    ├── maze_planner/
    ├── maze_controller/
    └── maze_sensor/
```

## Author

Raghav Gaur
