// Browser port of the ROS 2 nodes in maze-robot-world2 (obstacle_detector, maze_mapping,
// maze_planner, maze_controller) plus a tiny stand-in for Gazebo: diff-drive physics and a
// 720-beam LiDAR ray-cast against the World 2 walls. Everything runs in the odom frame
// (origin = spawn, x forward, y left), exactly like the ROS code.
(function (root) {
  const SQ2 = Math.SQRT2;
  const MOVES = [[1, 0, 1], [-1, 0, 1], [0, 1, 1], [0, -1, 1], [1, 1, SQ2], [1, -1, SQ2], [-1, 1, SQ2], [-1, -1, SQ2]];

  // world2.sdf boxes: [cx, cy, sx, sy] in the world frame
  const WORLD_WALLS = [
    [-2.875, -4.925, 4.25, 0.15], [2.875, -4.925, 4.25, 0.15],
    [-4.925, 0, 0.15, 10], [4.925, 0, 0.15, 10],
    [-2.875, 4.925, 4.25, 0.15], [2.875, 4.925, 4.25, 0.15],
    [-1.175, -2.5, 7.35, 0.15], [1.175, 0, 7.35, 0.15], [-1.175, 2.5, 7.35, 0.15],
  ];
  const SPAWN_Y = -4.3; // robot spawns at world (0, -4.3) facing +y
  // world -> odom: ox = wy - SPAWN_Y, oy = -wx (a 90 degree turn keeps boxes axis-aligned)
  const WALLS = WORLD_WALLS.map(([cx, cy, sx, sy]) => {
    const ox = cy - SPAWN_Y, oy = -cx;
    return { x0: ox - sy / 2, x1: ox + sy / 2, y0: oy - sx / 2, y1: oy + sx / 2 };
  });

  // map (maze_mapping)
  const RES = 0.1, W = 140, H = 120, OX = -2.0, OY = -6.0;
  const L_OCC = 0.85, L_FREE = -0.4, L_MAX = 5.0;
  // lidar (urdf)
  const BEAMS = 720, R_MIN = 0.12, R_MAX = 15.0;
  // planner defaults
  const INFL = 0.35, BOUNDS = { x0: -0.5, x1: 9.1, y0: -4.8, y1: 4.8 };
  // controller
  const MAX_LIN = 1, MAX_ANG = 0.8, GOAL_TOL = 0.3;
  const ROBOT_R = 0.25; // half the 0.4 m chassis width (urdf), for the physics stand-in
  const SECTORS = [[0, 20], [45, 20], [90, 15], [-90, 15], [-45, 20], [180, 30]].map(([c, h]) => [c * Math.PI / 180, h * Math.PI / 180]);

  const wrap = a => Math.atan2(Math.sin(a), Math.cos(a));
  const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));

  function rayBox(x, y, dx, dy, b) {
    let t0 = -Infinity, t1 = Infinity;
    for (const [p, d, lo, hi] of [[x, dx, b.x0, b.x1], [y, dy, b.y0, b.y1]]) {
      if (Math.abs(d) < 1e-12) { if (p < lo || p > hi) return Infinity; continue; }
      let a = (lo - p) / d, c = (hi - p) / d;
      if (a > c) [a, c] = [c, a];
      t0 = Math.max(t0, a); t1 = Math.min(t1, c);
      if (t0 > t1) return Infinity;
    }
    return t0 >= 0 ? t0 : (t1 >= 0 ? 0 : Infinity);
  }

  function boxDist(x, y, b) {
    const dx = Math.max(b.x0 - x, 0, x - b.x1), dy = Math.max(b.y0 - y, 0, y - b.y1);
    return Math.hypot(dx, dy);
  }

  // min-heap of [priority, idx]
  class Heap {
    constructor() { this.a = []; }
    get size() { return this.a.length; }
    push(p, v) {
      const a = this.a; a.push([p, v]); let i = a.length - 1;
      while (i > 0) { const j = (i - 1) >> 1; if (a[j][0] <= a[i][0]) break; [a[i], a[j]] = [a[j], a[i]]; i = j; }
    }
    pop() {
      const a = this.a, top = a[0], last = a.pop();
      if (a.length) {
        a[0] = last; let i = 0;
        for (;;) {
          const l = 2 * i + 1, r = l + 1; let m = i;
          if (l < a.length && a[l][0] < a[m][0]) m = l;
          if (r < a.length && a[r][0] < a[m][0]) m = r;
          if (m === i) break; [a[i], a[m]] = [a[m], a[i]]; i = m;
        }
      }
      return top;
    }
  }

  function* neighbors(blocked, idx) {
    const x = idx % W, y = (idx / W) | 0;
    for (const [dx, dy, c] of MOVES) {
      const nx = x + dx, ny = y + dy;
      if (nx < 0 || nx >= W || ny < 0 || ny >= H || blocked[ny * W + nx]) continue;
      if (dx && dy && (blocked[y * W + nx] || blocked[ny * W + x])) continue; // no corner cutting
      yield [ny * W + nx, c];
    }
  }

  function octile(a, b) {
    const dx = Math.abs(a % W - b % W), dy = Math.abs(((a / W) | 0) - ((b / W) | 0));
    return dx + dy + (SQ2 - 2) * Math.min(dx, dy);
  }

  // same algorithms as planner_node.search; returns {path, expanded, visited}
  function search(blocked, start, goal, algo) {
    const prev = new Int32Array(W * H).fill(-2); // -2 = unseen, -1 = start
    const visited = new Uint8Array(W * H);
    prev[start] = -1;
    let expanded = 0;
    if (algo === 'astar' || algo === 'dijkstra') {
      const g = new Float64Array(W * H).fill(Infinity);
      g[start] = 0;
      const heap = new Heap(); heap.push(0, start);
      while (heap.size) {
        const [, cur] = heap.pop();
        if (visited[cur]) continue;
        visited[cur] = 1; expanded++;
        if (cur === goal) break;
        for (const [nxt, c] of neighbors(blocked, cur)) {
          const ng = g[cur] + c;
          if (ng < g[nxt]) {
            g[nxt] = ng; prev[nxt] = cur;
            heap.push(ng + (algo === 'astar' ? octile(nxt, goal) : 0), nxt);
          }
        }
      }
    } else {
      const q = [start]; let head = 0;
      while (algo === 'bfs' ? head < q.length : q.length) {
        const cur = algo === 'bfs' ? q[head++] : q.pop();
        visited[cur] = 1; expanded++;
        if (cur === goal) break;
        for (const [nxt] of neighbors(blocked, cur)) {
          if (prev[nxt] === -2) { prev[nxt] = cur; q.push(nxt); }
        }
      }
    }
    if (prev[goal] === -2) return { path: null, expanded, visited };
    const path = [];
    for (let c = goal; c !== -1; c = prev[c]) path.push(c);
    return { path: path.reverse(), expanded, visited };
  }

  const toCell = (x, y) => [Math.floor((x - OX) / RES), Math.floor((y - OY) / RES)];
  const cellCentre = idx => [OX + (idx % W + 0.5) * RES, OY + (((idx / W) | 0) + 0.5) * RES];

  class Sim {
    constructor(opts = {}) {
      this.algo = opts.algo || 'astar';
      this.goal = opts.goal || [8.9, 0.0];
      this.look = opts.look ?? 1.0; // ROS default lookahead
      this.stopDist = opts.stopDist ?? 1.0; // ROS default; README: lower it if "holding" repeats
      this.reset();
    }

    reset() {
      this.t = 0;
      this.pose = [0, 0, 0];
      this.cmd = [0, 0];
      this.logodds = new Float32Array(W * H);
      this.map = new Int8Array(W * H).fill(-1); // last published /map
      this.stamp = new Uint32Array(W * H); this.scanId = 0;
      this.scan = null; this.hits = [];
      this.front = R_MAX;
      this.path = []; this.pathCells = null;
      this.blocked = null; this.visited = null; this.expanded = 0;
      this.done = false; this.scrapes = 0; this.holding = false;
      this.driven = 0;
      this.log = [];
      this.next = { scan: 0, map: 0.5, plan: 1.0, ctrl: 0 };
      this.say('maze_mapper', 'ready'); this.say('maze_planner', 'ready'); this.say('maze_controller', 'ready');
    }

    say(node, msg, level = 'INFO') {
      this.log.push({ t: this.t, node, msg, level });
      if (this.log.length > 200) this.log.shift();
    }

    // ---- Gazebo stand-in: LiDAR ----
    lidar() {
      const [x, y, yaw] = this.pose;
      const r = new Float32Array(BEAMS);
      for (let i = 0; i < BEAMS; i++) {
        const a = yaw - Math.PI + i * (2 * Math.PI / BEAMS);
        const dx = Math.cos(a), dy = Math.sin(a);
        let best = Infinity;
        for (const b of WALLS) best = Math.min(best, rayBox(x, y, dx, dy, b));
        r[i] = best >= R_MIN && best <= R_MAX ? best : Infinity;
      }
      return r;
    }

    // ---- obstacle_detector ----
    sectors(r) {
      return SECTORS.map(([c, h]) => {
        let best = Infinity;
        for (let i = 0; i < BEAMS; i++) {
          if (!isFinite(r[i])) continue;
          const ang = -Math.PI + i * (2 * Math.PI / BEAMS);
          if (Math.abs(wrap(ang - c)) <= h) best = Math.min(best, r[i]);
        }
        return Math.min(best, R_MAX);
      });
    }

    // ---- maze_mapping.on_scan (each cell updated once per scan, like np.unique) ----
    mapScan(r) {
      const [x, y, yaw] = this.pose;
      const id = ++this.scanId, st = this.stamp, lo = this.logodds;
      const free = [], occ = [];
      this.hits = [];
      for (let i = 0; i < BEAMS; i++) {
        const a = yaw - Math.PI + i * (2 * Math.PI / BEAMS);
        const ca = Math.cos(a), sa = Math.sin(a);
        const hit = isFinite(r[i]);
        const reff = hit ? r[i] : R_MAX;
        for (let d = 0; d < R_MAX && d < reff - RES; d += RES / 2) {
          const [ix, iy] = toCell(x + d * ca, y + d * sa);
          if (ix < 0 || ix >= W || iy < 0 || iy >= H) break; // the grid is a rectangle: once out, the ray stays out
          const k = iy * W + ix;
          if (st[k] !== id) { st[k] = id; free.push(k); }
        }
        if (hit) {
          const ex = x + r[i] * ca, ey = y + r[i] * sa;
          this.hits.push([ex, ey]);
          const [ix, iy] = toCell(ex, ey);
          if (ix >= 0 && ix < W && iy >= 0 && iy < H) occ.push(iy * W + ix);
        }
      }
      for (const k of free) lo[k] += L_FREE;
      for (const k of new Set(occ)) lo[k] += L_OCC;
      for (const k of free.concat(occ)) lo[k] = clamp(lo[k], -L_MAX, L_MAX);
    }

    publishMap() {
      for (let k = 0; k < W * H; k++) this.map[k] = this.logodds[k] < -0.5 ? 0 : this.logodds[k] > 0.5 ? 100 : -1;
    }

    // ---- maze_planner.build_blocked + geofence ----
    buildBlocked(map = this.map) {
      const occ = new Uint8Array(W * H);
      for (let k = 0; k < W * H; k++) occ[k] = map[k] === 100 ? 1 : 0;
      const keep = new Uint8Array(W * H);
      for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
        if (!occ[y * W + x]) continue;
        let n = 0;
        for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
          const nx = x + dx, ny = y + dy;
          if (nx >= 0 && nx < W && ny >= 0 && ny < H) n += occ[ny * W + nx];
        }
        keep[y * W + x] = n >= 3 ? 1 : 0; // drop isolated stray hits
      }
      const rr = Math.ceil(INFL / RES - 1e-9);
      const blocked = new Uint8Array(W * H);
      for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
        if (!keep[y * W + x]) continue;
        for (let dy = -rr; dy <= rr; dy++) for (let dx = -rr; dx <= rr; dx++) {
          const nx = x + dx, ny = y + dy;
          if (dx * dx + dy * dy <= rr * rr && nx >= 0 && nx < W && ny >= 0 && ny < H) blocked[ny * W + nx] = 1;
        }
      }
      for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
        const cx = OX + (x + 0.5) * RES, cy = OY + (y + 0.5) * RES;
        if (cx < BOUNDS.x0 || cx > BOUNDS.x1 || cy < BOUNDS.y0 || cy > BOUNDS.y1) blocked[y * W + x] = 1;
      }
      return blocked;
    }

    planFrom(startXY, map = this.map, algo = this.algo) {
      const [sx, sy] = toCell(...startXY), [gx, gy] = toCell(...this.goal);
      if (gx < 0 || gx >= W || gy < 0 || gy >= H) return { error: 'goal is outside the map' };
      const blocked = this.buildBlocked(map);
      for (let dy = -3; dy <= 3; dy++) for (let dx = -3; dx <= 3; dx++) {
        const x = sx + dx, y = sy + dy;
        if (dx * dx + dy * dy <= 9 && x >= 0 && x < W && y >= 0 && y < H) blocked[y * W + x] = 0; // own cell never blocked
      }
      const goal = gy * W + gx;
      if (blocked[goal]) return { error: 'goal cell is blocked', blocked };
      return { ...search(blocked, sy * W + sx, goal, algo), blocked };
    }

    plan() {
      const res = this.planFrom(this.pose);
      this.blocked = res.blocked || null;
      this.visited = res.visited || null;
      this.expanded = res.expanded || 0;
      if (res.error || !res.path) {
        this.path = []; this.pathCells = null;
        this.say('maze_planner', res.error || 'no path found', 'WARN');
        return;
      }
      this.pathCells = res.path;
      this.path = res.path.map(cellCentre);
      if (!this.lastPlanLog || this.t - this.lastPlanLog >= 5) {
        this.say('maze_planner', `${this.algo}: ${res.path.length} cells`);
        this.lastPlanLog = this.t;
      }
    }

    // ---- maze_controller.step ----
    control() {
      if (!this.path.length) { this.cmd = [0, 0]; return; }
      const [x, y, yaw] = this.pose;
      const [gx, gy] = this.path[this.path.length - 1];
      if (Math.hypot(gx - x, gy - y) < GOAL_TOL) {
        if (!this.done) { this.say('maze_controller', 'GOAL REACHED'); this.done = true; }
        this.cmd = [0, 0]; return;
      }
      const d = this.path.map(([px, py]) => Math.hypot(px - x, py - y));
      let i = 0; for (let k = 1; k < d.length; k++) if (d[k] < d[i]) i = k;
      let j = i; while (j < this.path.length - 1 && d[j] < this.look) j++;
      const [tx, ty] = this.path[j];
      const err = wrap(Math.atan2(ty - y, tx - x) - yaw);
      let lin = Math.abs(err) > 0.6 ? 0 : MAX_LIN * (1 - Math.abs(err));
      const ang = clamp(1.5 * err, -MAX_ANG, MAX_ANG);
      this.holding = lin > 0 && this.front < this.stopDist;
      if (this.holding) {
        lin = 0;
        if (!this.lastHold || this.t - this.lastHold >= 2) { this.say('maze_controller', 'obstacle ahead, holding', 'WARN'); this.lastHold = this.t; }
      }
      this.cmd = [lin, ang];
    }

    // ---- Gazebo stand-in: diff-drive physics ----
    physics(dt) {
      const [x, y, yaw] = this.pose, [v, w] = this.cmd;
      const nyaw = wrap(yaw + w * dt);
      const nx = x + v * Math.cos(yaw) * dt, ny = y + v * Math.sin(yaw) * dt;
      const free = (px, py) => !WALLS.some(b => boxDist(px, py, b) < ROBOT_R);
      // contact: slide along the wall like a scraping robot in Gazebo, else stay put
      let [px, py] = free(nx, ny) ? [nx, ny] : free(nx, y) ? [nx, y] : free(x, ny) ? [x, ny] : [x, y];
      if ((px !== nx || py !== ny) && v > 0) {
        this.scrapes++;
        if (!this.lastScrape || this.t - this.lastScrape >= 2) { this.say('gazebo', 'robot body touching a wall', 'WARN'); this.lastScrape = this.t; }
      }
      this.driven += Math.hypot(px - x, py - y);
      this.pose = [px, py, nyaw];
    }

    // advance the whole system by `seconds` of sim time
    step(seconds) {
      const dt = 0.02, end = this.t + seconds;
      while (this.t < end - 1e-9) {
        if (this.t >= this.next.scan) {
          this.scan = this.lidar();
          this.front = this.sectors(this.scan)[0];
          this.mapScan(this.scan);
          this.next.scan += 0.05;
        }
        if (this.t >= this.next.map) { this.publishMap(); this.next.map += 0.5; }
        if (this.t >= this.next.plan) { if (!this.done) this.plan(); this.next.plan += 1.0; }
        if (this.t >= this.next.ctrl) { this.control(); this.next.ctrl += 0.1; }
        this.physics(dt);
        this.t += dt;
      }
    }
  }

  const api = { Sim, WALLS, WORLD_WALLS, SPAWN_Y, RES, W, H, OX, OY, BOUNDS, INFL, cellCentre, toCell, search };
  if (typeof module !== 'undefined' && module.exports) module.exports = api;
  else root.MazeSim = api;
})(this);
