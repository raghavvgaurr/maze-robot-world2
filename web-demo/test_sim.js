// self-check: every algorithm must reach the goal without touching a wall
const assert = require('assert');
const { Sim } = require('./sim.js');
for (const algo of ['astar', 'dijkstra', 'bfs']) {
  const s = new Sim({ algo, look: 0.5, stopDist: 0.4 });
  const t0 = Date.now();
  while (!s.done && s.t < 200) s.step(1);
  console.log(algo.padEnd(9), 'done', s.done, 'scrapes', s.scrapes, 'simT', s.t.toFixed(1), 'driven', s.driven.toFixed(1), 'pose', s.pose.map(v => v.toFixed(2)).join(','), 'cpu ms', Date.now() - t0);
  assert(s.done && s.scrapes === 0, algo + ' failed');
}
