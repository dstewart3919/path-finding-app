// Randomised correctness tests for the engine: every optimal algorithm must match Dijkstra.
const PF = require('../src/engine.js');
const { Grid, run, optimum, generate, GENS, ALGOS, altPrepare, lineOfSight, makeGraph, ReplanSim, rng, INF } = PF;

let fails = 0, checks = 0, aborted = 0; const abortBy = {};
const bad = (msg) => { fails++; if (fails < 40) console.log('FAIL', msg); };
const near = (a, b) => (a === INF && b === INF) || Math.abs(a - b) < 1e-6;

function randomGrid(r, W, H, D, density, terrain) {
  const g = new Grid(W, H, D);
  for (let i = 0; i < g.N; i++) {
    g.wall[i] = r() < density ? 1 : 0;
    if (terrain && r() < 0.4) g.cost[i] = [1, 2, 4, 8][Math.floor(r() * 4)];
  }
  const open = []; for (let i = 0; i < g.N; i++) if (!g.wall[i]) open.push(i);
  if (open.length < 2) { g.wall.fill(0); return randomGrid(r, W, H, D, 0, terrain); }
  g.start = open[Math.floor(r() * open.length)];
  g.goal = open[Math.floor(r() * open.length)];
  return g;
}

function validPath(grid, path, diag, anyAngle) {
  if (!path.length) return 'empty';
  if (path[0] !== grid.start) return 'bad start';
  if (path[path.length - 1] !== grid.goal) return 'bad goal';
  const G = makeGraph(grid, {});
  for (const v of path) if (grid.wall[v]) return 'through wall at ' + v;
  for (let i = 1; i < path.length; i++) {
    const a = path[i - 1], b = path[i];
    if (anyAngle) { if (!lineOfSight(G, a, b)) return 'no line of sight ' + a + '->' + b; continue; }
    const dx = Math.abs(grid.X[a] - grid.X[b]), dy = Math.abs(grid.Y[a] - grid.Y[b]), dz = Math.abs(grid.Z[a] - grid.Z[b]);
    const s = dx + dy + dz;
    if (s === 1) continue;
    if (diag && dz === 0 && dx === 1 && dy === 1) {
      if (grid.wall[grid.idx(grid.X[b], grid.Y[a], grid.Z[a])] || grid.wall[grid.idx(grid.X[a], grid.Y[b], grid.Z[a])]) return 'corner cut';
      continue;
    }
    return 'jump ' + a + '->' + b;
  }
  return null;
}

const OPTIMAL = new Set(['dijkstra', 'bidijkstra', 'spfa', 'astar', 'biastar', 'idastar', 'fringe', 'alt', 'dstarlite', 'deadend']);
const STEP_OPT = new Set(['bfs', 'bibfs', 'iddfs']);
const COMPLETE = new Set(['dfs', 'greedy', 'tremaux', 'theta', 'lazytheta', ...OPTIMAL, ...STEP_OPT, 'wastar', 'jps']);

function testGrid(g, opts, label) {
  const ref = optimum(g, opts);
  const uniform = !g.hasTerrain();
  const unitSteps = uniform && !opts.diag && (g.D === 1 || (opts.climb || 1) === 1);
  const lm = altPrepare(g, { diag: opts.diag, climb: opts.climb }, 4, 3);
  for (const A of ALGOS) {
    if (A.only2D && g.D > 1) continue;
    const o = Object.assign({ landmarks: lm, weight: 2, beamWidth: 6, seed: 5 }, opts);
    let res;
    try { res = run(A.id, g, o, new PF.Trace(200000)); } catch (e) { bad(`${label} ${A.id} threw ${e.stack}`); continue; }
    checks++;
    if (res.found) {
      const v = validPath(g, res.path, opts.diag, res.anyAngle);
      if (v) bad(`${label} ${A.id} invalid path: ${v}`);
    }
    const admissibleH = !(opts.metric === 'manhattan' && opts.diag);
    if (res.aborted) { aborted++; abortBy[A.id] = (abortBy[A.id] || 0) + 1; continue; }
    if (OPTIMAL.has(A.id) && (admissibleH || ['dijkstra', 'bidijkstra', 'spfa', 'deadend'].includes(A.id))) {
      if (!near(res.cost, ref)) bad(`${label} ${A.id} cost ${res.cost} vs ref ${ref}`);
    }
    if (STEP_OPT.has(A.id) && unitSteps && !near(res.cost, ref)) bad(`${label} ${A.id} (unit) cost ${res.cost} vs ref ${ref}`);
    if (A.id === 'jps' && uniform && admissibleH && !near(res.cost, ref)) bad(`${label} jps cost ${res.cost} vs ref ${ref}`);
    if (A.id === 'wastar' && admissibleH && res.cost > 2 * ref + 1e-6) bad(`${label} wastar cost ${res.cost} > 2x ${ref}`);
    if (COMPLETE.has(A.id) && (ref < INF) !== res.found && !res.aborted) {
      if (!(A.id === 'jps' && !uniform)) bad(`${label} ${A.id} found=${res.found} but ref=${ref}`);
    }
  }
}

const r = rng(20261211);
const t0 = Date.now();
// 2D
for (let trial = 0; trial < 700; trial++) {
  const W = 3 + Math.floor(r() * 26), H = 3 + Math.floor(r() * 26);
  const density = r() * 0.45, terrain = r() < 0.4, diag = r() < 0.5;
  const metrics = diag ? ['octile', 'euclid', 'cheby', 'zero', 'manhattan'] : ['manhattan', 'euclid', 'octile', 'cheby', 'zero'];
  const metric = metrics[Math.floor(r() * (r() < 0.7 ? 1 : metrics.length))];
  const g = randomGrid(r, W, H, 1, density, terrain);
  testGrid(g, { diag, metric }, `2D#${trial} ${W}x${H} d=${density.toFixed(2)} terr=${terrain} diag=${diag} h=${metric}`);
}
console.log('2D random done', checks, 'checks', fails, 'fails', (Date.now() - t0) + 'ms');
// 3D
for (let trial = 0; trial < 300; trial++) {
  const W = 3 + Math.floor(r() * 9), H = 3 + Math.floor(r() * 9), D = 2 + Math.floor(r() * 5);
  const density = r() * 0.4, terrain = r() < 0.3, climb = [1, 1, 2, 3][Math.floor(r() * 4)];
  const metric = ['manhattan', 'euclid', 'cheby'][Math.floor(r() * (r() < 0.7 ? 1 : 3))];
  const g = randomGrid(r, W, H, D, density, terrain);
  testGrid(g, { climb, metric }, `3D#${trial} ${W}x${H}x${D} d=${density.toFixed(2)} terr=${terrain} climb=${climb} h=${metric}`);
}
console.log('3D random done', checks, 'checks', fails, 'fails', (Date.now() - t0) + 'ms');

// mazes: perfect (spanning tree) property and solvability
function checkMaze(res, label, loops) {
  const g = res.grid; const c = g.cells;
  const NC = c.cw * c.ch * c.cd;
  let openCells = 0, openBetween = 0;
  for (let i = 0; i < g.N; i++) {
    if (g.wall[i]) continue;
    const odd = (g.X[i] & 1) + (g.Y[i] & 1) + (g.D > 1 ? (g.Z[i] & 1) : 1);
    if (odd === 3) openCells++;
    else if (odd === 2) openBetween++;
    else bad(`${label} pillar/corner open at ${g.X[i]},${g.Y[i]},${g.Z[i]}`);
  }
  if (openCells !== NC) bad(`${label} open cells ${openCells} != ${NC}`);
  if (!loops && openBetween !== NC - 1) bad(`${label} passages ${openBetween} != ${NC - 1} (not a perfect maze)`);
  const s = optimum(g, {});
  if (s === INF) bad(`${label} unsolvable`);
  // replaying ops from init must give the final grid
  const w = res.init.slice();
  for (const op of res.ops) w[op >> 1] = op & 1;
  for (let i = 0; i < g.N; i++) if (w[i] !== g.wall[i]) { bad(`${label} op replay mismatch`); break; }
  checks++;
}
for (const def of GENS) {
  if (def.kind !== 'maze') continue;
  for (let seed = 1; seed <= 6; seed++) {
    const W = 2 * (2 + seed * 3) + 1, H = 2 * (3 + seed * 2) + 1;
    checkMaze(generate(def.id, { W, H }, seed, 0), `maze2D ${def.id} s${seed}`, 0);
    checkMaze(generate(def.id, { W, H }, seed, 15), `maze2D+loops ${def.id} s${seed}`, 15);
    if (!def.only2D) {
      checkMaze(generate(def.id, { cw: 2 + seed, ch: 3 + (seed % 3), cd: 2 + (seed % 3) }, seed, 0), `maze3D ${def.id} s${seed}`, 0);
      checkMaze(generate(def.id, { cw: 2 + seed, ch: 3 + (seed % 3), cd: 2 + (seed % 3) }, seed, 20), `maze3D+loops ${def.id} s${seed}`, 20);
    }
  }
}
for (const def of GENS) {
  if (def.kind !== 'map') continue;
  for (let seed = 1; seed <= 5; seed++) {
    const g = generate(def.id, { W: 41, H: 31 }, seed, 0).grid;
    if (g.wall[g.start] || g.wall[g.goal]) bad(`map ${def.id} start/goal on a wall`);
    if (optimum(g, {}) === INF) bad(`map ${def.id} s${seed} unsolvable`);
    checks++;
  }
}
console.log('generators done', checks, 'checks', fails, 'fails', (Date.now() - t0) + 'ms');

// full-size mazes: optimal algorithms agree, and timing sanity
for (const id of ['backtracker', 'prim', 'division', 'wilson']) {
  const res = generate(id, { W: 81, H: 121 }, 42, 10);
  testGrid(res.grid, { metric: 'manhattan' }, `big2D ${id}`);
}
{
  const res = generate('backtracker', { cw: 14, ch: 14, cd: 6 }, 9, 12);
  testGrid(res.grid, { metric: 'manhattan', climb: 2 }, 'big3D backtracker');
}
for (const id of ['caves', 'rooms', 'forest', 'scatter', 'empty']) {
  const g = generate(id, { W: 101, H: 141 }, 7, 0).grid;
  testGrid(g, { diag: true, metric: 'octile' }, `bigmap ${id} diag`);
  testGrid(g, { diag: false, metric: 'manhattan' }, `bigmap ${id} 4way`);
}
console.log('big done', checks, 'checks', fails, 'fails', (Date.now() - t0) + 'ms');

// D* Lite replanning in a partially known world
for (let trial = 0; trial < 160; trial++) {
  const W = 5 + Math.floor(r() * 30), H = 5 + Math.floor(r() * 30);
  const diag = r() < 0.5, terrain = r() < 0.3;
  const g = randomGrid(r, W, H, 1, 0.1 + r() * 0.3, terrain);
  const truthOpt = optimum(g, { diag });
  const sim = new ReplanSim(g, { diag, radius: 1 + Math.floor(r() * 3) });
  let guard = 0;
  while (sim.status !== 'done' && sim.status !== 'blocked' && guard++ < 20000) {
    sim.step();
    // the D* Lite value at the robot must equal a fresh optimum on the known map
    const k = sim.known.clone(); k.start = sim.pos;
    const o = optimum(k, { diag });
    const dv = sim.dsl.rhs[sim.pos];
    if (!near(o, dv) && !(o === INF && dv === INF)) { bad(`replan#${trial} step ${sim.steps}: dstar ${dv} vs fresh ${o}`); break; }
  }
  if ((truthOpt < INF) !== (sim.status === 'done')) bad(`replan#${trial} status ${sim.status} but truth opt ${truthOpt}`);
  for (let i = 1; i < sim.trail.length; i++) if (g.wall[sim.trail[i]]) { bad(`replan#${trial} walked into wall`); break; }
  checks++;
}
console.log('replan done', checks, 'checks', fails, 'fails', (Date.now() - t0) + 'ms');
console.log("budget aborts:", aborted, JSON.stringify(abortBy));
console.log(fails ? `\n${fails} FAILURES` : '\nALL PASS');
process.exit(fails ? 1 : 0);
