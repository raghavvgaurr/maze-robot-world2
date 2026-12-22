# Browser demo — World 2 maze navigation

**Live:** https://maze-robot-world2.vercel.app

The ROS 2 project needs Ubuntu, ROS 2 Jazzy and Gazebo Sim, so it cannot run on a phone or a
hosting service such as Vercel (Gazebo alone needs 1–2 GB of RAM and a display). This folder is
a browser version of the same navigation stack, made so the project can be shown live from any
device. It is a port of the Python nodes, **not** ROS running in the browser.

## What was done

1. **Ported the four ROS nodes to JavaScript** (`sim.js`), keeping their logic and parameters:

   | ROS node | In `sim.js` | Kept the same |
   |---|---|---|
   | `obstacle_detector` | `sectors()` | 6 sectors, front = ±20°, `inf` reported as `range_max` |
   | `maze_mapping` | `mapScan()`, `publishMap()` | log-odds grid, 0.1 m cells, 140 × 120, origin (−2, −6), +0.85 / −0.4 / ±5, each cell updated once per scan, `/map` thresholds ±0.5 at 2 Hz |
   | `maze_planner` | `buildBlocked()`, `search()`, `plan()` | stray-hit filter (3+ occupied in 3×3), 0.35 m inflation, arena geofence, robot's own cell cleared (r = 3), A* (octile), Dijkstra, BFS, DFS with 8-way moves and no corner cutting, re-plan at 1 Hz |
   | `maze_controller` | `control()` | pure pursuit, turn in place above 0.6 rad error, `lin = max_lin·(1 − |err|)`, `ang = 1.5·err` clamped to 0.8, goal_tol 0.3 m, holds inside `stop_dist`, prints `GOAL REACHED` |

2. **Wrote a small stand-in for Gazebo**, because Gazebo cannot run in a browser:
   - **World 2 walls** copied from `src/maze_world/worlds/world2.sdf` (6 outer segments + 3 zigzag walls).
   - **LiDAR**: 720 beams, 360°, 0.12–15 m (from the URDF), ray-cast against the walls at 20 Hz, no noise.
   - **Diff-drive physics**: integrates `/cmd_vel` at 50 Hz; the robot slides along a wall if its 0.4 m wide body touches one.
   - **Odometry** is perfect (no wheel slip), which is the main difference from Gazebo.
   - Everything runs in the `odom` frame (origin = spawn, x forward, y left), exactly like the ROS code.

3. **Found and handled the "holding" problem.** With the ROS defaults (`lookahead` 1.0 m,
   `stop_dist` 1.0 m) the robot aims at a point past the first wall end, cuts the corner, sees
   the wall within 1 m in its front sector and stops for good — the
   `obstacle ahead, holding` case in the main README's troubleshooting table. The demo therefore
   starts with **lookahead 0.5 m** and **stop_dist 0.4 m**. Both are sliders on the page; drag
   them back to 1.0 to show the problem live.

4. **Built the page** (`index.html`): an RViz-style top-down view (unknown / free / occupied
   cells, inflated zone, LiDAR hits, planned path, robot, goal), controls for the planner and
   speed, tap-to-set goal, live readouts (sim time, distance, path cells, cells expanded, front
   range, `cmd_vel`), a node log in ROS format, and a button that runs all four planners on the
   map built so far and compares path length and search effort.

5. **Tested it** (`test_sim.js`) and **deployed** it to Vercel as a static site.

## Results of the self-check

`node test_sim.js` drives the full stack from spawn to the default goal `(8.9, 0.0)`:

| Planner | Reached goal | Sim time | Distance driven | Wall contacts |
|---|---|---|---|---|
| A* | yes | 33 s | 21.0 m | 0 |
| Dijkstra | yes | 32 s | 21.1 m | 0 |
| BFS | yes | 32 s | 21.2 m | 0 |
| DFS | not tested | – | – | – |

DFS is left out of the test on purpose: its route changes on every 1 Hz re-plan, so the robot
wanders and may not arrive. That is DFS's real behaviour in this planner, and why A* is the default.

## Files

| File | What it is |
|---|---|
| `index.html` | The page: drawing, controls, log, comparison |
| `sim.js` | The ported nodes plus the Gazebo stand-in (no libraries) |
| `test_sim.js` | Self-check: A*, Dijkstra and BFS must reach the goal without touching a wall |

## Run it locally

```bash
cd web-demo
python3 -m http.server 8000     # then open http://localhost:8000
node test_sim.js                # self-check
```

The live site is a single file with `sim.js` inlined, deployed with `vercel deploy --prod`.
