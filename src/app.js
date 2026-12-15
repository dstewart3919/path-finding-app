/* ==========================================================================
   Path Finding App — interface: 2D map, 3D maze, compare, replanning robot
   ========================================================================== */
(() => {
'use strict';
const PF = window.PF, EV = PF.EV, INF = Infinity;
const $ = (s) => document.querySelector(s);
const $$ = (s) => Array.from(document.querySelectorAll(s));
const app = $('#app');
const rmq = matchMedia('(prefers-reduced-motion: reduce)');
const reduced = () => rmq.matches;
const fmtInt = (n) => Math.round(n).toLocaleString('en-US');
const fmtCost = (n) => (n == null || n === INF ? '—' : Math.abs(n - Math.round(n)) < 1e-6 ? fmtInt(n) : n.toFixed(1));
const fmtMs = (n) => (n < 0.01 ? '<0.01' : n < 1 ? n.toFixed(2) : n < 10 ? n.toFixed(1) : fmtInt(n));
const near = (a, b) => Math.abs(a - b) < 1e-6;
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
const esc = (s) => String(s).replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
const TRACE_CAP = 2500000, BUDGET = 1000000;
const SIZE2 = { S: 21, M: 41, L: 81, XL: 161 };
const SIZE3 = { S: [5, 5, 3], M: [8, 8, 4], L: [12, 12, 5], XL: [16, 16, 7] };
const VIEWS = ['map', 'maze3d', 'compare', 'replan'];
const AGENTS = new Set(['wall', 'tremaux', 'mouse']);
const SVG_PLAY = '<svg viewBox="0 0 24 24" aria-hidden="true"><path d="M7 4.5v15l12.5-7.5z" fill="currentColor"/></svg>';
const SVG_PAUSE = '<svg viewBox="0 0 24 24" aria-hidden="true"><path d="M6.5 4.5h4v15h-4zm7 0h4v15h-4z" fill="currentColor"/></svg>';
const ICON = {
  ok: '<svg viewBox="0 0 24 24" aria-hidden="true"><circle cx="12" cy="12" r="10" fill="var(--sea2)"/><path d="m7.5 12.4 3 3 6-6.4" fill="none" stroke="#fff" stroke-width="2.4" stroke-linecap="round" stroke-linejoin="round"/></svg>',
  warn: '<svg viewBox="0 0 24 24" aria-hidden="true"><path d="M12 3 2 21h20z" fill="var(--land)" stroke="var(--contour)" stroke-width="1.6" stroke-linejoin="round"/><path d="M12 10v4.5m0 2.7v.3" stroke="var(--contour)" stroke-width="2.2" stroke-linecap="round"/></svg>',
  no: '<svg viewBox="0 0 24 24" aria-hidden="true"><circle cx="12" cy="12" r="10" fill="none" stroke="var(--contour)" stroke-width="2"/><path d="m8.5 8.5 7 7m0-7-7 7" stroke="var(--contour)" stroke-width="2.2" stroke-linecap="round"/></svg>',
  info: '<svg viewBox="0 0 24 24" aria-hidden="true"><circle cx="12" cy="12" r="10" fill="none" stroke="var(--muted)" stroke-width="1.8"/><path d="M12 11v6m0-9.6v.3" stroke="var(--muted)" stroke-width="2.2" stroke-linecap="round"/></svg>',
};
const INFO = {
  bfs: 'Explores outward in rings of equal step count, using a first-in first-out queue. Finds the route with the fewest moves, but ignores what the ground costs. Also known as the Lee algorithm.',
  dfs: 'Follows one passage as deep as it goes and backtracks only at dead ends, using a stack. Sometimes quick to find a route, rarely the shortest one.',
  bibfs: 'Two breadth-first waves, one from each end, that stop when they touch. Each wave only needs to go half as deep, so far fewer cells are explored.',
  dijkstra: 'Always expands the cheapest cell found so far, using a priority queue. The reference method: the shortest route even when terrain costs differ.',
  bidijkstra: 'Dijkstra from both ends at once. It stops as soon as the two cheapest frontier keys together reach the best meeting cost already found.',
  iddfs: 'Depth-limited DFS repeated with limits 0, 1, 2 and so on. Needs memory only for the current depth, but repeats the shallow work every round.',
  spfa: 'Bellman–Ford with a work queue: keeps relaxing edges until nothing improves. It copes with negative costs (none here), but may revisit cells many times.',
  greedy: 'Expands whichever cell looks closest to the finish and ignores the distance already travelled. Very fast in the open, easily lured into dead ends.',
  astar: 'Dijkstra steered by a heuristic: expands the cell with the lowest f = g + h. When h never overestimates, the route is the shortest. The standard choice.',
  wastar: 'A* with the heuristic multiplied by w. It rushes toward the finish and expands far fewer cells; the route costs at most w times the shortest.',
  biastar: 'A* from both ends with averaged potentials, which keeps the meeting test exact. A strong all-rounder on long routes.',
  idastar: 'A* without an open list: depth-first passes bounded by f, raising the bound after each pass. Tiny memory, but cells are expanded again and again.',
  fringe: 'Keeps the f-thresholds of IDA* but stores the frontier between passes, so it never restarts from scratch. The same route as A*, without a priority queue.',
  beam: 'Breadth-first, but keeps only the k most promising cells of each layer. Cheap and fast, yet it can prune away every route to the finish.',
  alt: 'A* with landmarks: exact distances to a few landmark cells, computed once per map, bound the remaining cost through the triangle inequality. In mazes this beats straight-line estimates by far.',
  jps: 'For grids where every cell costs the same: scans straight lines and stops only at jump points where the route may need to turn, skipping the many equivalent paths. The same shortest route as A*, a fraction of the queue work.',
  theta: 'Any-angle A*: a cell may link straight to its grandparent when there is a clear line of sight, giving the taut routes a person would walk.',
  lazytheta: 'Theta* that assumes a line of sight and checks it only when a cell is expanded. Nearly the same routes with far fewer line checks.',
  dstarlite: 'Incremental search that works backwards from the finish. Here it plans once; on the Replan tab it repairs its plan as new walls appear.',
  wall: 'Keeps one hand on the wall and walks. Needs no memory and always gets through a perfect maze; can circle forever around a loop.',
  tremaux: 'Marks every passage it walks and never takes one marked twice. Solves any maze; the passages marked once form the route.',
  deadend: 'Fills in every dead end, again and again, until only routes between start and finish remain. Needs the whole map; ideal for perfect mazes.',
  mouse: 'Walks at random and never turns back unless forced. Gets there eventually.',
};
const OPT_LABEL = { yes: 'Shortest route', steps: 'Fewest moves', bounded: 'At most w × shortest', uniform: 'Shortest on uniform ground', anyangle: 'Any-angle route', no: 'Not the shortest' };

/* ---------------------------------------------------------------- settings */
const DEF = {
  view: 'map', algo: 'astar', metric: 'manhattan', diag: false, weight: 2, beamWidth: 12, landmarks: 8, hand: 'left',
  gen2: 'backtracker', size2: 'M', loops2: 6, seed2: 2026, animateBuild: true,
  gen3: 'backtracker', size3: 'M', loops3: 10, seed3: 7, climb: 1,
  speed: 6, tool: 'wall', terrain: 4, spacing: 3.2, focus: -1, autoRotate: false, tap: 'start',
  cmpSource: '2d', cmpSlow: false, sensor: 2,
};
const S = Object.assign({}, DEF);
function absorb(j) { if (j && typeof j === 'object') for (const k of Object.keys(DEF)) if (typeof j[k] === typeof DEF[k]) S[k] = j[k]; }
try { absorb(JSON.parse(localStorage.getItem('pfapp.v1') || 'null')); } catch (e) { /* storage unavailable */ }
function sanitize() {
  if (!PF.ALGO[S.algo]) S.algo = 'astar';
  if (!['manhattan', 'octile', 'euclid', 'cheby', 'zero'].includes(S.metric)) S.metric = 'manhattan';
  if (!PF.GEN[S.gen2]) S.gen2 = 'backtracker';
  if (!PF.GEN[S.gen3] || PF.GEN[S.gen3].kind !== 'maze' || PF.GEN[S.gen3].only2D) S.gen3 = 'backtracker';
  if (!SIZE2[S.size2]) S.size2 = 'M';
  if (!SIZE3[S.size3]) S.size3 = 'M';
  S.speed = clamp(Math.round(S.speed) || 6, 1, 10);
  S.loops2 = clamp(Math.round(S.loops2) || 0, 0, 40); S.loops3 = clamp(Math.round(S.loops3) || 0, 0, 40);
  S.seed2 = clamp(Math.round(S.seed2) || 1, 1, 999999); S.seed3 = clamp(Math.round(S.seed3) || 1, 1, 999999);
  if (!['wall', 'erase', 'terrain', 'start', 'goal'].includes(S.tool)) S.tool = 'wall';
  if (![2, 4, 8].includes(S.terrain)) S.terrain = 4;
  S.spacing = clamp(+S.spacing || 3.2, 1.1, 5); S.climb = clamp(+S.climb || 1, 1, 4); S.sensor = clamp(Math.round(S.sensor) || 2, 1, 6);
  S.weight = clamp(+S.weight || 2, 1, 5); S.beamWidth = clamp(Math.round(S.beamWidth) || 12, 1, 64); S.landmarks = clamp(Math.round(S.landmarks) || 8, 1, 16);
  if (!['start', 'goal', 'none'].includes(S.tap)) S.tap = 'start';
  if (!['2d', '3d'].includes(S.cmpSource)) S.cmpSource = '2d';
  if (!['left', 'right'].includes(S.hand)) S.hand = 'left';
  if (!VIEWS.includes(S.view)) S.view = 'map';
  S.focus = Math.round(S.focus); if (!(S.focus >= -1)) S.focus = -1;
}
let saveTimer = 0;
function save() { clearTimeout(saveTimer); saveTimer = setTimeout(() => { try { localStorage.setItem('pfapp.v1', JSON.stringify(S)); } catch (e) { /* ignore */ } }, 250); }

/* ---------------------------------------------------------------- colours (resolved from CSS for canvas and WebGL) */
const COLOR_NAMES = ['bg', 'paper', 'panel', 'ink', 'muted', 'rule', 'wall', 'block', 'sea', 'sea2', 'land', 'land2', 'contour', 'scan', 'grey', 'dead', 'route', 'veg1', 'veg2', 'veg3'];
let C = {};
function parseColor(s) {
  const m = s.match(/-?[\d.]+(?:e-?\d+)?/g) || [];
  if (/^color\(/.test(s)) return [0, 1, 2].map((k) => Math.round(clamp(+m[k] || 0, 0, 1) * 255));
  return [0, 1, 2].map((k) => clamp(Math.round(+m[k] || 0), 0, 255));
}
const mix = (a, b, t) => [0, 1, 2].map((k) => Math.round(a[k] + (b[k] - a[k]) * t));
const pack = (c) => ((255 << 24) | (c[2] << 16) | (c[1] << 8) | c[0]) >>> 0;
const css = (c, a) => (a == null ? `rgb(${c[0]},${c[1]},${c[2]})` : `rgba(${c[0]},${c[1]},${c[2]},${a})`);
const ST = { OPEN: 1, CLOSED: 2, OPEN_B: 3, CLOSED_B: 4, SCAN: 5, PRUNE: 6, FILL: 7, WALK: 8, BACK: 9, FAINT: 10 };
const NS = 11;
const PAL = new Uint32Array(4 * NS);
let PAL_WALL = 0, PAL_GHOST = 0, STATE_RGB = [];
const tclass = (c) => (c <= 1 ? 0 : c <= 2 ? 1 : c <= 4 ? 2 : 3);
function buildPalette() {
  const p = document.createElement('i'); p.style.display = 'none'; document.body.appendChild(p);
  for (const n of COLOR_NAMES) { p.style.color = 'var(--' + n + ')'; C[n] = parseColor(getComputedStyle(p).color); }
  p.remove();
  const base = [C.paper, C.veg1, C.veg2, C.veg3];
  STATE_RGB = [null, C.sea2, C.sea, C.land2, C.land, C.scan, mix(C.grey, C.contour, 0.22), C.grey, C.sea, C.dead, mix(C.paper, C.land, 0.4)];
  for (let tc = 0; tc < 4; tc++) for (let s = 0; s < NS; s++) PAL[tc * NS + s] = pack(s ? mix(base[tc], STATE_RGB[s], tc ? 0.72 : 1) : base[tc]);
  PAL_WALL = pack(C.wall); PAL_GHOST = pack(mix(C.paper, C.wall, 0.2));
}

/* ---------------------------------------------------------------- frame scheduler */
const tasks = new Map();
let raf = 0, drawWanted = false;
function kick() { if (!raf) raf = requestAnimationFrame(frame); }
function addTask(k, fn) { tasks.set(k, fn); kick(); }
function requestDraw() { drawWanted = true; kick(); }
function frame(ts) {
  raf = 0;
  for (const [k, fn] of Array.from(tasks)) {
    let keep = false;
    try { keep = fn(ts); } catch (e) { console.error(e); }
    if (!keep && tasks.get(k) === fn) tasks.delete(k);
  }
  const mv = activeMap();
  if (mv && (drawWanted || mv.dirty || tasks.size)) mv.draw();
  if (S.view === 'maze3d' && view3d) view3d.frame();
  drawWanted = false;
  if (tasks.size || (S.view === 'maze3d' && view3d && view3d.busy())) kick();
}

/* ---------------------------------------------------------------- 2D map renderer */
class MapView {
  constructor(cv) {
    this.cv = cv; this.ctx = cv.getContext('2d');
    this.off = document.createElement('canvas'); this.octx = this.off.getContext('2d');
    this.grid = null; this.walls = null; this.state = null; this.px = null; this.img = null;
    this.path = null; this.prog = 1; this.agent = -1; this.lms = null;
    this.trail = null; this.plan = null; this.sensor = 0; this.hideEnds = false;
    this.L = { ox: 0, oy: 0, cell: 1, dpr: 1 }; this.dirty = false;
  }
  setGrid(grid, walls) {
    this.grid = grid; this.walls = walls || grid.wall;
    this.state = new Uint8Array(grid.N);
    if (this.off.width !== grid.W || this.off.height !== grid.H) { this.off.width = grid.W; this.off.height = grid.H; }
    this.img = this.octx.createImageData(grid.W, grid.H); this.px = new Uint32Array(this.img.data.buffer);
    this.path = null; this.agent = -1; this.lms = null; this.trail = null; this.plan = null;
    this.repaintAll(); this.fit();
  }
  setWalls(w) { this.walls = w; this.repaintAll(); }
  color(i) { const w = this.walls[i]; return w === 1 ? PAL_WALL : w === 2 ? PAL_GHOST : PAL[tclass(this.grid.cost[i]) * NS + this.state[i]]; }
  paint(i) { this.px[i] = this.color(i); this.dirty = true; }
  repaintAll() { if (!this.grid) return; const n = this.grid.N; for (let i = 0; i < n; i++) this.px[i] = this.color(i); this.dirty = true; requestDraw(); }
  setState(v, s) { this.state[v] = s; this.px[v] = this.color(v); this.dirty = true; }
  getState(v) { return this.state[v]; }
  clear() { this.state.fill(0); this.agent = -1; this.repaintAll(); }
  setAgent(v) { this.agent = v; }
  setPath(p) { this.path = p; this.prog = 1; requestDraw(); }
  setPathProgress(p) { this.prog = p; }
  setLandmarks(l) { this.lms = l && l.length ? l : null; }
  flush() { requestDraw(); }
  touched() { let n = 0; for (let i = 0; i < this.state.length; i++) if (this.state[i]) n++; return n; }
  fit() {
    if (!this.grid) return;
    const r = this.cv.getBoundingClientRect(); if (r.width < 2 || r.height < 2) return;
    const dpr = Math.min(window.devicePixelRatio || 1, 3);
    const w = Math.round(r.width * dpr), h = Math.round(r.height * dpr);
    if (this.cv.width !== w) this.cv.width = w;
    if (this.cv.height !== h) this.cv.height = h;
    const padX = 12 * dpr, padT = 50 * dpr, padB = 28 * dpr;
    let cell = Math.min((w - 2 * padX) / this.grid.W, (h - padT - padB) / this.grid.H);
    if (cell >= 3) cell = Math.floor(cell);
    cell = Math.max(cell, 0.5);
    const ox = Math.round((w - cell * this.grid.W) / 2), oy = Math.round(padT + (h - padT - padB - cell * this.grid.H) / 2);
    this.L = { ox, oy, cell, dpr };
    requestDraw();
  }
  cellAt(cx, cy) {
    if (!this.grid) return -1;
    const r = this.cv.getBoundingClientRect(), L = this.L;
    const x = Math.floor(((cx - r.left) * L.dpr - L.ox) / L.cell), y = Math.floor(((cy - r.top) * L.dpr - L.oy) / L.cell);
    if (x < 0 || y < 0 || x >= this.grid.W || y >= this.grid.H) return -1;
    return y * this.grid.W + x;
  }
  ctr(i) { const L = this.L, g = this.grid; return [L.ox + (g.X[i] + 0.5) * L.cell, L.oy + (g.Y[i] + 0.5) * L.cell]; }
  stroke(ids, prog, lw, col, dash, alpha) {
    const ctx = this.ctx, n = ids.length - 1, upto = prog >= 1 ? n : prog * n, full = Math.floor(upto), frac = upto - full;
    ctx.beginPath();
    let p = this.ctr(ids[0]); ctx.moveTo(p[0], p[1]);
    for (let k = 1; k <= full; k++) { p = this.ctr(ids[k]); ctx.lineTo(p[0], p[1]); }
    if (frac > 0 && full < n) { const a = this.ctr(ids[full]), b = this.ctr(ids[full + 1]); ctx.lineTo(a[0] + (b[0] - a[0]) * frac, a[1] + (b[1] - a[1]) * frac); }
    ctx.setLineDash(dash || []);
    ctx.strokeStyle = css(C.paper, 0.85); ctx.lineWidth = lw + 2.5 * this.L.dpr; ctx.stroke();
    ctx.strokeStyle = css(col, alpha == null ? 1 : alpha); ctx.lineWidth = lw; ctx.stroke();
    ctx.setLineDash([]);
  }
  draw() {
    const g = this.grid; if (!g) return;
    const ctx = this.ctx, cv = this.cv, L = this.L, dpr = L.dpr, cell = L.cell;
    if (this.dirty) { this.octx.putImageData(this.img, 0, 0); this.dirty = false; }
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.fillStyle = css(C.bg); ctx.fillRect(0, 0, cv.width, cv.height);
    const Wp = g.W * cell, Hp = g.H * cell;
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(this.off, L.ox, L.oy, Wp, Hp);
    if (cell >= 11 * dpr) {
      ctx.beginPath();
      for (let x = 1; x < g.W; x++) { const X = L.ox + x * cell + 0.5; ctx.moveTo(X, L.oy); ctx.lineTo(X, L.oy + Hp); }
      for (let y = 1; y < g.H; y++) { const Y = L.oy + y * cell + 0.5; ctx.moveTo(L.ox, Y); ctx.lineTo(L.ox + Wp, Y); }
      ctx.strokeStyle = css(C.ink, 0.07); ctx.lineWidth = 1; ctx.stroke();
    }
    ctx.strokeStyle = css(C.ink, 0.45); ctx.lineWidth = Math.max(1, dpr);
    ctx.strokeRect(L.ox - 0.5 * dpr, L.oy - 0.5 * dpr, Wp + dpr, Hp + dpr);
    const lw = Math.max(2.4 * dpr, cell * 0.34);
    ctx.lineCap = 'round'; ctx.lineJoin = 'round';
    if (this.lms) {
      const s = Math.max(cell * 0.95, 9 * dpr);
      ctx.strokeStyle = css(C.contour); ctx.lineWidth = Math.max(1.6 * dpr, cell * 0.14);
      for (const v of this.lms) { const p = this.ctr(v); ctx.strokeRect(p[0] - s / 2, p[1] - s / 2, s, s); }
    }
    if (this.trail && this.trail.length > 1) this.stroke(this.trail, 1, lw, C.route, null, 0.6);
    if (this.plan && this.plan.length > 1) this.stroke(this.plan, 1, Math.max(2 * dpr, lw * 0.7), C.route, [lw * 1.3, lw * 1.2]);
    if (this.path && this.path.length > 1 && this.prog > 0) this.stroke(this.path, this.prog, lw, C.route);
    if (this.sensor && this.agent >= 0) {
      const r = this.sensor, x = L.ox + (g.X[this.agent] - r) * cell, y = L.oy + (g.Y[this.agent] - r) * cell, s = (2 * r + 1) * cell;
      ctx.setLineDash([4 * dpr, 3 * dpr]); ctx.strokeStyle = css(C.sea2); ctx.lineWidth = 1.5 * dpr; ctx.strokeRect(x, y, s, s); ctx.setLineDash([]);
    }
    if (!this.hideEnds) {
      const sp = this.ctr(g.start), R = Math.max(cell * 0.95, 10 * dpr), w2 = Math.max(2.2 * dpr, cell * 0.16);
      ctx.beginPath(); ctx.moveTo(sp[0], sp[1] - R); ctx.lineTo(sp[0] + R * 0.866, sp[1] + R * 0.5); ctx.lineTo(sp[0] - R * 0.866, sp[1] + R * 0.5); ctx.closePath();
      ctx.strokeStyle = css(C.paper, 0.9); ctx.lineWidth = w2 + 3 * dpr; ctx.stroke();
      ctx.strokeStyle = css(C.route); ctx.lineWidth = w2; ctx.stroke();
      const gp = this.ctr(g.goal), R2 = Math.max(cell * 0.85, 9 * dpr);
      for (const pass of [0, 1]) {
        ctx.beginPath(); ctx.arc(gp[0], gp[1], R2, 0, Math.PI * 2); ctx.moveTo(gp[0] + R2 * 0.56, gp[1]); ctx.arc(gp[0], gp[1], R2 * 0.56, 0, Math.PI * 2);
        ctx.strokeStyle = pass ? css(C.route) : css(C.paper, 0.9); ctx.lineWidth = pass ? w2 : w2 + 3 * dpr; ctx.stroke();
      }
    }
    if (this.agent >= 0) {
      const p = this.ctr(this.agent), r = Math.max(cell * 0.42, 5.5 * dpr);
      ctx.beginPath(); ctx.arc(p[0], p[1], r, 0, Math.PI * 2);
      ctx.fillStyle = css(C.route); ctx.fill(); ctx.lineWidth = 2 * dpr; ctx.strokeStyle = css(C.paper); ctx.stroke();
    }
  }
}

/* ---------------------------------------------------------------- 3D renderer (three.js r128, loaded on demand) */
class View3D {
  constructor(host) {
    const T = window.THREE; this.T = T; this.host = host;
    const r = this.renderer = new T.WebGLRenderer({ antialias: true });
    r.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    host.appendChild(r.domElement); this.el = r.domElement;
    this.scene = new T.Scene(); this.camera = new T.PerspectiveCamera(40, 1, 0.1, 5000);
    this.hemi = new T.HemisphereLight(0xffffff, 0x7d8b92, 0.8); this.scene.add(this.hemi);
    this.sun = new T.DirectionalLight(0xffffff, 0.5); this.sun.position.set(0.5, 1, 0.3); this.scene.add(this.sun);
    this.world = new T.Group(); this.scene.add(this.world);
    this.target = new T.Vector3(); this.rad = 40; this.theta = 0.82; this.phi = 1.08;
    this.spacing = S.spacing; this.focus = S.focus; this.autoRotate = S.autoRotate; this.hold = false;
    this.geo = {
      box: new T.BoxGeometry(1, 1, 1), tile: new T.BoxGeometry(0.94, 0.1, 0.94), shaft: new T.BoxGeometry(0.42, 1, 0.42),
      cyl: new T.CylinderGeometry(1, 1, 1, 10, 1), sph: new T.SphereGeometry(1, 16, 12), cone: new T.ConeGeometry(0.5, 1, 3),
      ring: new T.TorusGeometry(1, 0.13, 8, 48), oct: new T.OctahedronGeometry(1),
    };
    this.mRoute = new T.MeshBasicMaterial({ color: 0xd6127e }); this.mLm = new T.MeshLambertMaterial({ color: 0xa8551b });
    this.grid = null; this.state = null; this.levels = []; this.gaps = []; this.meshes = [];
    this.pathM = null; this.pathData = null; this.pathProg = 1; this.agentV = -1; this.lmList = null;
    this.dirtyM = new Set(); this.dirty = true;
    this.m4 = new T.Matrix4(); this.ray = new T.Raycaster(); this.ndc = new T.Vector2();
    this.agentM = new T.Mesh(this.geo.sph, this.mRoute); this.agentM.scale.setScalar(0.3); this.agentM.visible = false; this.scene.add(this.agentM);
    this.lmGroup = new T.Group(); this.scene.add(this.lmGroup);
    this.bind();
    this.ro = new ResizeObserver(() => this.resize()); this.ro.observe(host);
    this.theme();
  }
  col(c) { return new this.T.Color(c[0] / 255, c[1] / 255, c[2] / 255); }
  theme() {
    this.scene.background = this.col(C.bg);
    this.cBlock = this.col(C.block); this.cShaft = this.col(mix(C.paper, C.contour, 0.45));
    const base = [C.paper, C.veg1, C.veg2, C.veg3];
    this.cState = [];
    for (let tc = 0; tc < 4; tc++) for (let s = 0; s < NS; s++) this.cState[tc * NS + s] = this.col(s ? mix(base[tc], STATE_RGB[s], tc ? 0.72 : 1) : base[tc]);
    this.mRoute.color.copy(this.col(C.route)); this.mLm.color.copy(this.col(C.contour));
    for (const l of this.levels) l.wm.color.copy(this.cBlock);
    if (this.grid) this.recolorAll();
    this.dirty = true; kick();
  }
  colorOf(v) { const s = this.state[v]; if (!s && (this.grid.Z[v] & 1) === 0) return this.cShaft; return this.cState[tclass(this.grid.cost[v]) * NS + s]; }
  recolorAll() {
    for (const m of this.meshes) {
      const vox = m.userData.vox;
      for (let j = 0; j < vox.length; j++) m.setColorAt(j, this.colorOf(vox[j]));
      if (m.instanceColor) m.instanceColor.needsUpdate = true;
    }
    this.dirty = true;
  }
  clearScene() {
    for (const ch of Array.from(this.world.children)) {
      this.world.remove(ch);
      ch.traverse((o) => { if (o.isInstancedMesh) { if (o.dispose) o.dispose(); if (o.material !== this.mRoute) o.material.dispose(); } });
    }
    this.levels = []; this.gaps = []; this.meshes = []; this.pathM = null; this.startM = null;
  }
  build(grid) {
    const T = this.T;
    this.clearScene();
    this.grid = grid; this.state = new Uint8Array(grid.N); this.pathData = null; this.agentV = -1; this.agentM.visible = false; this.lmList = null; this.placeLandmarks();
    const W = grid.W, H = grid.H, D = grid.D, L = (D - 1) >> 1; this.L = L;
    this.ox = -(W - 1) / 2; this.oz = -(H - 1) / 2;
    this.vMesh = new Int16Array(grid.N).fill(-1); this.vInst = new Int32Array(grid.N);
    const m4 = this.m4, WH = 0.62;
    for (let k = 0; k < L; k++) {
      const z = 2 * k + 1, walls = [], opens = [];
      for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) { const i = (z * H + y) * W + x; (grid.wall[i] ? walls : opens).push(i); }
      const grp = new T.Group();
      const wm = new T.MeshLambertMaterial({ color: this.cBlock, transparent: true });
      const wMesh = new T.InstancedMesh(this.geo.box, wm, Math.max(1, walls.length)); wMesh.count = walls.length;
      for (let j = 0; j < walls.length; j++) { const i = walls[j]; m4.makeScale(1, WH, 1); m4.setPosition(grid.X[i] + this.ox, WH / 2, grid.Y[i] + this.oz); wMesh.setMatrixAt(j, m4); }
      const tm = new T.MeshBasicMaterial({ color: 0xffffff, transparent: true });
      const tMesh = new T.InstancedMesh(this.geo.tile, tm, Math.max(1, opens.length)); tMesh.count = opens.length;
      for (let j = 0; j < opens.length; j++) { const i = opens[j]; m4.makeTranslation(grid.X[i] + this.ox, 0.05, grid.Y[i] + this.oz); tMesh.setMatrixAt(j, m4); this.vMesh[i] = this.meshes.length; this.vInst[i] = j; }
      tMesh.userData.vox = opens; wMesh.userData.isWall = true;
      this.meshes.push(tMesh); grp.add(wMesh); grp.add(tMesh); this.world.add(grp);
      this.levels.push({ grp, wMesh, tMesh, wm, tm });
    }
    for (let k = 0; k < L - 1; k++) {
      const z = 2 * k + 2, opens = [];
      for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) { const i = (z * H + y) * W + x; if (!grid.wall[i]) opens.push(i); }
      const grp = new T.Group();
      const sm = new T.MeshLambertMaterial({ color: 0xffffff, transparent: true });
      const sMesh = new T.InstancedMesh(this.geo.shaft, sm, Math.max(1, opens.length)); sMesh.count = opens.length;
      for (let j = 0; j < opens.length; j++) { const i = opens[j]; m4.makeTranslation(grid.X[i] + this.ox, 0.5, grid.Y[i] + this.oz); sMesh.setMatrixAt(j, m4); this.vMesh[i] = this.meshes.length; this.vInst[i] = j; }
      sMesh.userData.vox = opens; this.meshes.push(sMesh); grp.add(sMesh); this.world.add(grp);
      this.gaps.push({ grp, sMesh, sm });
    }
    this.recolorAll();
    this.startM = new T.Mesh(this.geo.cone, this.mRoute); this.startM.scale.setScalar(0.85);
    this.goalA = new T.Mesh(this.geo.ring, this.mRoute); this.goalB = new T.Mesh(this.geo.ring, this.mRoute);
    this.goalA.rotation.x = this.goalB.rotation.x = -Math.PI / 2; this.goalA.scale.setScalar(0.42); this.goalB.scale.setScalar(0.24);
    this.world.add(this.startM); this.world.add(this.goalA); this.world.add(this.goalB);
    this.layout(); this.setFocus(this.focus); this.fit();
  }
  pos(i, out) {
    const g = this.grid; out = out || new this.T.Vector3();
    return out.set(g.X[i] + this.ox, ((g.Z[i] - 1) / 2) * this.spacing + 0.45, g.Y[i] + this.oz);
  }
  layout() {
    const sp = this.spacing;
    this.levels.forEach((l, k) => { l.grp.position.y = k * sp; });
    this.gaps.forEach((g, k) => { g.grp.position.y = k * sp + 0.1; g.grp.scale.y = Math.max(0.05, sp - 0.1); });
    this.placeMarkers(); this.rebuildPath(); this.placeLandmarks();
    if (this.agentV >= 0) this.setAgent(this.agentV);
    this.dirty = true; kick();
  }
  placeMarkers() {
    const g = this.grid; if (!g || !this.startM) return;
    this.pos(g.start, this.startM.position); this.startM.position.y += 0.18;
    this.pos(g.goal, this.goalA.position); this.goalA.position.y -= 0.3; this.goalB.position.copy(this.goalA.position);
    this.dirty = true;
  }
  setPath(p) { this.pathData = p ? p.slice() : null; this.pathProg = 1; this.rebuildPath(); }
  rebuildPath() {
    const T = this.T;
    if (this.pathM) { this.world.remove(this.pathM.cyl); this.world.remove(this.pathM.jo); if (this.pathM.cyl.dispose) { this.pathM.cyl.dispose(); this.pathM.jo.dispose(); } this.pathM = null; }
    const p = this.pathData; if (!p || !p.length || !this.grid) { this.dirty = true; return; }
    const pts = p.map((i) => this.pos(i)), n = Math.max(0, pts.length - 1), r = 0.16;
    const cyl = new T.InstancedMesh(this.geo.cyl, this.mRoute, Math.max(1, n)), jo = new T.InstancedMesh(this.geo.sph, this.mRoute, pts.length);
    const up = new T.Vector3(0, 1, 0), q = new T.Quaternion(), sc = new T.Vector3(), mid = new T.Vector3(), dir = new T.Vector3();
    for (let k = 0; k < n; k++) {
      dir.subVectors(pts[k + 1], pts[k]); const len = dir.length() || 0.001; dir.divideScalar(len);
      q.setFromUnitVectors(up, dir); mid.addVectors(pts[k], pts[k + 1]).multiplyScalar(0.5); sc.set(r, len, r);
      this.m4.compose(mid, q, sc); cyl.setMatrixAt(k, this.m4);
    }
    q.identity(); sc.set(r, r, r);
    for (let k = 0; k < pts.length; k++) { this.m4.compose(pts[k], q, sc); jo.setMatrixAt(k, this.m4); }
    this.world.add(cyl); this.world.add(jo); this.pathM = { cyl, jo, n, m: pts.length };
    this.setPathProgress(this.pathProg);
  }
  setPathProgress(pv) {
    this.pathProg = pv; if (!this.pathM) return;
    const k = Math.round(pv * this.pathM.n);
    this.pathM.cyl.count = k; this.pathM.jo.count = Math.min(this.pathM.m, k + 1); this.dirty = true;
  }
  setAgent(v) { this.agentV = v; if (v < 0 || !this.grid) this.agentM.visible = false; else { this.pos(v, this.agentM.position); this.agentM.visible = true; } this.dirty = true; }
  setLandmarks(l) { this.lmList = l && l.length ? l : null; this.placeLandmarks(); }
  placeLandmarks() {
    for (const ch of Array.from(this.lmGroup.children)) this.lmGroup.remove(ch);
    if (!this.lmList || !this.grid) return;
    for (const v of this.lmList) { const m = new this.T.Mesh(this.geo.oct, this.mLm); m.scale.setScalar(0.3); this.pos(v, m.position); this.lmGroup.add(m); }
    this.dirty = true;
  }
  setFocus(k) {
    this.focus = k;
    this.levels.forEach((l, i) => { const on = k < 0 || i === k; l.wm.opacity = on ? 1 : 0.06; l.tm.opacity = on ? 1 : 0.14; l.wm.depthWrite = l.tm.depthWrite = on; });
    this.gaps.forEach((g, i) => { const on = k < 0 || i === k || i === k - 1; g.sm.opacity = on ? 1 : 0.08; g.sm.depthWrite = on; });
    this.dirty = true; kick();
  }
  setState(v, s) { this.state[v] = s; const mi = this.vMesh[v]; if (mi < 0) return; const m = this.meshes[mi]; m.setColorAt(this.vInst[v], this.colorOf(v)); this.dirtyM.add(m); }
  getState(v) { return this.state[v]; }
  clear() { if (!this.grid) return; this.state.fill(0); this.recolorAll(); this.setAgent(-1); }
  flush() { this.dirty = true; kick(); }
  touched() { let n = 0; for (let i = 0; i < this.state.length; i++) if (this.state[i]) n++; return n; }
  fit() {
    const g = this.grid; if (!g) return;
    const h = (this.L - 1) * this.spacing + 1, span = Math.hypot(g.W, g.H) * 0.92 + h * 0.45;
    this.target.set(0, h / 2 - 0.4, 0);
    const asp = this.camera.aspect || 1, f = Math.tan((this.camera.fov * Math.PI) / 360);
    this.rad = (span / 2 / f / Math.min(1, asp)) * 1.04;
    this.theta = 0.82; this.phi = 1.08; this.dirty = true; kick();
  }
  zoom(f) { this.rad = clamp(this.rad * f, 3, 800); }
  pan(dx, dy) {
    const T = this.T, k = (this.rad * 2 * Math.tan((this.camera.fov * Math.PI) / 360)) / Math.max(1, this.el.clientHeight);
    const right = new T.Vector3(), up = new T.Vector3(), fwd = new T.Vector3();
    this.camera.matrixWorld.extractBasis(right, up, fwd);
    this.target.addScaledVector(right, -dx * k).addScaledVector(up, dy * k);
  }
  bind() {
    const el = this.el, pts = new Map(); let sx = 0, sy = 0, moved = false, t0 = 0;
    el.addEventListener('contextmenu', (e) => e.preventDefault());
    el.addEventListener('pointerdown', (e) => {
      try { el.setPointerCapture(e.pointerId); } catch (err) { /* ignore */ }
      pts.set(e.pointerId, { x: e.clientX, y: e.clientY, b: e.button });
      if (pts.size === 1) { sx = e.clientX; sy = e.clientY; moved = false; t0 = performance.now(); } else moved = true;
      this.hold = true;
    });
    el.addEventListener('pointermove', (e) => {
      const p = pts.get(e.pointerId); if (!p) return;
      if (pts.size === 1) {
        const dx = e.clientX - p.x, dy = e.clientY - p.y;
        if (Math.abs(e.clientX - sx) + Math.abs(e.clientY - sy) > 6) moved = true;
        if (p.b === 2 || e.shiftKey) this.pan(dx, dy);
        else { this.theta += dx * 0.009; this.phi = clamp(this.phi - dy * 0.009, 0.1, 1.53); }
        p.x = e.clientX; p.y = e.clientY;
      } else if (pts.size === 2) {
        const [a, b] = Array.from(pts.values());
        const d0 = Math.hypot(a.x - b.x, a.y - b.y), mx0 = (a.x + b.x) / 2, my0 = (a.y + b.y) / 2;
        p.x = e.clientX; p.y = e.clientY;
        const d1 = Math.hypot(a.x - b.x, a.y - b.y), mx1 = (a.x + b.x) / 2, my1 = (a.y + b.y) / 2;
        if (d0 > 1 && d1 > 1) this.zoom(d0 / d1);
        this.pan(mx1 - mx0, my1 - my0);
      }
      this.dirty = true; kick();
    });
    el.addEventListener('pointerup', (e) => {
      if (!pts.has(e.pointerId)) return;
      if (pts.size === 1 && !moved && performance.now() - t0 < 500) this.tap(e.clientX, e.clientY);
      pts.delete(e.pointerId); if (!pts.size) this.hold = false;
    });
    el.addEventListener('pointercancel', (e) => { pts.delete(e.pointerId); if (!pts.size) this.hold = false; });
    el.addEventListener('wheel', (e) => { e.preventDefault(); this.zoom(Math.exp(e.deltaY * 0.0012)); this.dirty = true; kick(); }, { passive: false });
  }
  tap(cx, cy) {
    if (!this.grid || !this.onTap) return;
    const r = this.el.getBoundingClientRect();
    this.ndc.set(((cx - r.left) / r.width) * 2 - 1, -((cy - r.top) / r.height) * 2 + 1);
    this.camera.updateMatrixWorld();
    this.ray.setFromCamera(this.ndc, this.camera);
    const objs = [];
    this.levels.forEach((l, k) => { if (this.focus < 0 || this.focus === k) { objs.push(l.wMesh); objs.push(l.tMesh); } });
    const hits = this.ray.intersectObjects(objs, false);
    if (!hits.length) return;
    const first = hits[0], tile = hits.find((h) => !h.object.userData.isWall && h.instanceId != null);
    if (!tile) return;
    // a tap on a wall top picks the floor tile just behind it on the same floor
    if (first.object.userData.isWall && (tile.distance - first.distance > 2.2 || tile.object.parent !== first.object.parent)) return;
    this.onTap(tile.object.userData.vox[tile.instanceId]);
  }
  busy() { return this.autoRotate && !this.hold; }
  resize() {
    const r = this.host.getBoundingClientRect(); if (r.width < 2 || r.height < 2) return;
    this.renderer.setSize(r.width, r.height, false);
    this.camera.aspect = r.width / r.height; this.camera.updateProjectionMatrix();
    this.dirty = true; kick();
  }
  frame() {
    if (!this.grid) return;
    if (this.autoRotate && !this.hold) { this.theta += 0.004; this.dirty = true; }
    if (this.dirtyM.size) { for (const m of this.dirtyM) if (m.instanceColor) m.instanceColor.needsUpdate = true; this.dirtyM.clear(); this.dirty = true; }
    if (!this.dirty) return;
    const s = Math.sin(this.phi);
    this.camera.position.set(this.target.x + this.rad * s * Math.cos(this.theta), this.target.y + this.rad * Math.cos(this.phi), this.target.z + this.rad * s * Math.sin(this.theta));
    this.camera.lookAt(this.target);
    this.renderer.render(this.scene, this.camera);
    this.dirty = false;
  }
}
let view3d = null, threeP = null;
function loadThree() {
  if (window.THREE) return Promise.resolve();
  if (threeP) return threeP;
  threeP = new Promise((ok, bad) => {
    const s = document.createElement('script');
    s.src = 'https://cdnjs.cloudflare.com/ajax/libs/three.js/r128/three.min.js';
    s.onload = () => (window.THREE ? ok() : bad(new Error('three.js missing')));
    s.onerror = () => { threeP = null; s.remove(); bad(new Error('three.js failed to load')); };
    document.head.appendChild(s);
  });
  return threeP;
}

/* ---------------------------------------------------------------- trace playback */
const MAJOR = new Uint8Array(16);
for (const t of [EV.CLOSE, EV.CLOSE_B, EV.FILL, EV.WALK, EV.AGENT, EV.RESET]) MAJOR[t] = 1;
class Player {
  constructor() { this.trace = null; this.i = 0; this.tg = null; this.playing = false; this.cnt = { exp: 0, walk: 0, iter: 0 }; this.dim = 2; }
  load(trace, tg, dim) { this.trace = trace; this.i = 0; this.tg = tg; this.dim = dim; this.cnt = { exp: 0, walk: 0, iter: 0 }; this.playing = false; tg.clear(); tg.setAgent(-1); }
  get finished() { return !this.trace || this.i >= this.trace.n; }
  one() {
    const tr = this.trace, t = tr.t[this.i], v = tr.v[this.i]; this.i++;
    const tg = this.tg;
    if (t === EV.RESET) { tg.clear(); this.cnt.iter = v; return; }
    const s = tg.getState(v);
    switch (t) {
      case EV.OPEN: if (s === 0 || s === ST.SCAN || s === ST.PRUNE) tg.setState(v, ST.OPEN); break;
      case EV.CLOSE: tg.setState(v, ST.CLOSED); this.cnt.exp++; break;
      case EV.OPEN_B: if (s === 0 || s === ST.SCAN) tg.setState(v, ST.OPEN_B); break;
      case EV.CLOSE_B: tg.setState(v, ST.CLOSED_B); this.cnt.exp++; break;
      case EV.SCAN: if (s === 0) tg.setState(v, ST.SCAN); break;
      case EV.PRUNE: if (s === 0 || s === ST.OPEN) tg.setState(v, ST.PRUNE); break;
      case EV.FILL: tg.setState(v, ST.FILL); this.cnt.exp++; break;
      case EV.WALK: if (s < ST.WALK) tg.setState(v, ST.WALK); tg.setAgent(v); this.cnt.walk++; break;
      case EV.BACK: tg.setState(v, ST.BACK); break;
      case EV.AGENT: tg.setAgent(v); this.cnt.walk++; break;
      default: break;
    }
  }
  run(n) { const end = Math.min(this.trace.n, this.i + n); while (this.i < end) this.one(); }
  step() { const tr = this.trace; while (this.i < tr.n) { const t = tr.t[this.i]; this.one(); if (MAJOR[t]) break; } }
  all() { while (this.i < this.trace.n) this.one(); }
}
const player = new Player();
function replayStates(trace, N) {
  const st = new Uint8Array(N);
  const p = new Player();
  p.trace = trace; p.tg = { getState: (v) => st[v], setState: (v, s) => { st[v] = s; }, clear: () => st.fill(0), setAgent() {} };
  p.all();
  return st;
}
function perFrame(n) {
  const s = S.speed;
  if (s >= 10) return n;
  if (s <= 3) return [1, 2, 4][s - 1];
  const secs = [0, 0, 0, 0, 32, 16, 8, 4, 2, 0.8][s];
  return Math.max([0, 0, 0, 0, 4, 5, 7, 10, 16, 30][s], Math.ceil(n / (secs * 60)));
}

/* ---------------------------------------------------------------- state */
const mapMain = new MapView($('#map2d')), mapReplan = new MapView($('#map2d'));
const activeMap = () => (S.view === 'map' ? mapMain : S.view === 'replan' ? mapReplan : null);
let grid2 = null, grid3 = null, building = false, uid = 1;
const blankSlot = () => ({ res: null, trace: null, ref: INF, phase: 'idle', touched: 0 });
const R = { map: blankSlot(), m3: blankSlot() };
const undoStack = [];
const cache = { opt: new Map(), lm: new Map() };
const gkey = (grid, o) => `${grid.uid}.${grid.ver}.${o.diag ? 1 : 0}.${o.climb || 1}.${grid.start}.${grid.goal}`;
function optimumOf(grid, o) {
  const k = gkey(grid, o);
  if (!cache.opt.has(k)) { if (cache.opt.size > 60) cache.opt.clear(); cache.opt.set(k, PF.optimum(grid, o)); }
  return cache.opt.get(k);
}
function landmarksOf(grid, o) {
  const k = `${gkey(grid, o)}.${S.landmarks}`;
  if (!cache.lm.has(k)) { if (cache.lm.size > 6) cache.lm.clear(); cache.lm.set(k, PF.altPrepare(grid, { diag: o.diag, climb: o.climb }, S.landmarks, 11)); }
  return cache.lm.get(k);
}
const optsFor = (dim) => ({ diag: dim === 2 && S.diag, climb: dim === 3 ? S.climb : 1, metric: S.metric, weight: S.weight, beamWidth: S.beamWidth, hand: S.hand, seed: dim === 3 ? S.seed3 : S.seed2, maxExpand: BUDGET });
const algoFor = (dim) => (dim === 3 && PF.ALGO[S.algo].only2D ? 'astar' : S.algo);
const viewDim = () => (S.view === 'maze3d' ? 3 : 2);
const targetFor = (dim) => (dim === 3 ? view3d : mapMain);
function timeIt(id, grid, o, first) {
  if (first.ms > 150) return first.ms;
  let runs = 0; const t0 = PF.now(); let t = t0;
  while (runs < 400 && (t - t0 < 40 || runs < 2)) { PF.run(id, grid, o); runs++; t = PF.now(); }
  return (t - t0) / runs;
}

/* ---------------------------------------------------------------- running a search */
function runSearch(dim, mode) {
  stopPlay();
  const grid = dim === 3 ? grid3 : grid2, tg = targetFor(dim);
  if (!grid || !tg || !tg.grid) return;
  if (dim === 2 && building) finishBuild();
  const id = algoFor(dim), o = optsFor(dim);
  if (id === 'alt') o.landmarks = landmarksOf(grid, o);
  const trace = new PF.Trace(TRACE_CAP);
  let res;
  try { res = PF.run(id, grid, o, trace); } catch (e) { console.error(e); return; }
  res.msClean = mode === 'live' ? res.ms : timeIt(id, grid, o, res);
  const slot = dim === 3 ? R.m3 : R.map;
  Object.assign(slot, { res, trace, ref: optimumOf(grid, o), phase: 'running', touched: 0 });
  tg.setPath(null); tg.setLandmarks(res.landmarks || null);
  player.load(trace, tg, dim);
  if (mode === 'animate' && !reduced()) { player.playing = true; addTask('play', playFrame); liveStats(); }
  else if (mode === 'paused') liveStats();
  else { player.all(); finishRun(dim, true); }
  updateRunButtons();
}
function playFrame() {
  if (!player.playing) return false;
  player.run(perFrame(player.trace.n)); player.tg.flush(); liveStats();
  if (player.finished) { player.playing = false; finishRun(player.dim, false); return false; }
  return true;
}
function finishRun(dim, instant) {
  const slot = dim === 3 ? R.m3 : R.map, tg = targetFor(dim);
  if (!slot.res || !tg) return;
  slot.phase = 'done'; slot.touched = tg.touched(); tg.flush();
  showPath(dim, slot.res, instant);
  updateStats(); updateRunButtons();
}
function stopPlay() { player.playing = false; tasks.delete('play'); tasks.delete('path'); }
function finishNow() { if (player.trace && !player.finished) { player.playing = false; tasks.delete('play'); player.all(); finishRun(player.dim, true); } }
function showPath(dim, res, instant) {
  const tg = targetFor(dim);
  tasks.delete('path');
  if (!res.found) { tg.setPath(null); requestDraw(); return; }
  tg.setPath(res.path);
  if (instant || reduced()) { tg.setPathProgress(1); tg.flush(); return; }
  tg.setPathProgress(0);
  const t0 = performance.now(), dur = clamp(250 + res.path.length * 3, 450, 1400);
  addTask('path', () => { const p = Math.min(1, (performance.now() - t0) / dur); tg.setPathProgress(p); tg.flush(); return p < 1; });
}
function clearRun() {
  if (S.view === 'replan') { replanReset(); return; }
  stopPlay();
  const dim = viewDim(), tg = targetFor(dim); if (!tg || !tg.grid) return;
  if (dim === 3) R.m3 = blankSlot(); else R.map = blankSlot();
  player.trace = null;
  tg.clear(); tg.setPath(null); tg.setLandmarks(null); tg.flush();
  updateStats(); updateRunButtons();
}
function togglePause() {
  if (S.view === 'replan') { if (RP.playing) replanPause(); else replanPlay(); return; }
  const dim = viewDim();
  if (!player.trace || player.finished || player.dim !== dim) return;
  if (player.playing) { player.playing = false; tasks.delete('play'); }
  else { player.playing = true; addTask('play', playFrame); }
  updateRunButtons(); liveStats();
}
function stepOnce() {
  if (S.view === 'replan') { replanStep(); return; }
  if (S.view === 'compare') return;
  const dim = viewDim();
  if (!player.trace || player.finished || player.dim !== dim) runSearch(dim, 'paused');
  if (!player.trace) return;
  player.playing = false; tasks.delete('play');
  player.step(); player.tg.flush(); liveStats();
  if (player.finished) finishRun(dim, false);
  updateRunButtons();
}

/* ---------------------------------------------------------------- stats panel */
function setFig(k, label, value, unit) {
  $('#l' + k).textContent = label;
  const b = $('#f' + k); b.textContent = value;
  if (unit) { const s = document.createElement('small'); s.textContent = unit; b.appendChild(s); }
}
function setVerdict(kind, text) { $('#verdict').innerHTML = (ICON[kind] || '') + '<span>' + esc(text) + '</span>'; }
function setChip(html) { $('#chip').innerHTML = html; }
function verdictFor(res, ref, A, grid) {
  if (!res.found) {
    if (res.aborted) return ['no', `Gave up after ${fmtInt(res.walked || res.expanded)} ${res.walked ? 'steps' : 'expansions'}: ${A.short} is too slow for a map this size.`];
    if (res.note) return ['no', res.note];
    return ['no', ref === INF ? 'No route exists: the finish is walled off.' : `${A.short} found no route, though one exists.`];
  }
  if (ref === INF) return ['ok', 'Route found.'];
  if (res.anyAngle) {
    if (grid && grid.hasTerrain()) return ['info', `Any-angle route, ${fmtCost(res.cost)} long. Terrain costs were ignored.`];
    const d = (1 - res.cost / ref) * 100;
    return ['ok', d > 0.05 ? `Any-angle route, ${d.toFixed(1)}% shorter than the best grid route (${fmtCost(ref)}).` : 'Any-angle route. In corridors this narrow it is no shorter than the best grid route.'];
  }
  if (near(res.cost, ref)) return ['ok', 'Shortest route: the same cost Dijkstra finds.'];
  const d = (res.cost / ref - 1) * 100;
  return ['warn', `${d < 10 ? d.toFixed(1) : fmtInt(d)}% longer than the shortest route (${fmtCost(ref)}).`];
}
function subFor(res, slot) {
  const bits = [];
  if (res.peak) bits.push(`peak frontier ${fmtInt(res.peak)}`);
  if (slot.touched) bits.push(`${fmtInt(slot.touched)} cells touched`);
  if (res.scans) bits.push(`${fmtInt(res.scans)} cells scanned`);
  if (res.losChecks) bits.push(`${fmtInt(res.losChecks)} line-of-sight checks`);
  if (res.iterations) bits.push(`${fmtInt(res.iterations)} passes`);
  if (res.filled) bits.push(`${fmtInt(res.filled)} dead-end cells filled`);
  if (res.id === 'alt' && res.prepMs != null) bits.push(`landmarks precomputed in ${fmtMs(res.prepMs)} ms`);
  if (slot.trace && slot.trace.truncated) bits.push('animation shortened');
  const s = bits.join(' · ');
  return s ? s[0].toUpperCase() + s.slice(1) : '';
}
function updateStats() {
  if (S.view === 'replan') { replanStats(); return; }
  if (S.view === 'compare') return;
  const dim = viewDim(), slot = dim === 3 ? R.m3 : R.map, res = slot.res;
  const id = res ? res.id : algoFor(dim), A = PF.ALGO[id], agent = AGENTS.has(id);
  if (!res) {
    setFig(1, agent ? 'Steps walked' : 'Expanded', '—'); setFig(2, 'Route cost', '—'); setFig(3, 'Moves', '—'); setFig(4, 'Time', '—');
    setVerdict('info', `Press Run to watch ${A.short} search this maze.`);
    $('#substat').textContent = ''; setChip(`<b>${esc(A.short)}</b> ready`);
    return;
  }
  if (slot.phase === 'running') { liveStats(); return; }
  const walked = agent ? (res.walked || res.expanded) : res.expanded;
  setFig(1, agent ? 'Steps walked' : 'Expanded', fmtInt(walked));
  setFig(2, 'Route cost', res.found ? fmtCost(res.cost) : '—');
  setFig(3, res.anyAngle ? 'Segments' : 'Moves', res.found ? fmtInt(res.steps) : '—');
  setFig(4, 'Time', fmtMs(res.msClean), 'ms');
  const [kind, text] = verdictFor(res, slot.ref, A, dim === 3 ? grid3 : grid2);
  setVerdict(kind, text);
  $('#substat').textContent = subFor(res, slot);
  setChip(`<b>${esc(A.short)}</b> ${res.found ? 'route ' + fmtCost(res.cost) : res.aborted ? 'gave up' : 'no route'} · ${fmtInt(walked)} ${agent ? 'steps' : 'expanded'}`);
}
function liveStats() {
  const dim = player.dim, slot = dim === 3 ? R.m3 : R.map;
  if (!slot.res || slot.phase !== 'running' || dim !== viewDim() || S.view === 'compare' || S.view === 'replan') return;
  const A = PF.ALGO[slot.res.id], agent = AGENTS.has(slot.res.id), c = player.cnt;
  const v = agent ? Math.max(0, c.walk - 1) : c.exp;
  setFig(1, agent ? 'Steps walked' : 'Expanded', fmtInt(v)); setFig(2, 'Route cost', '…'); setFig(3, 'Moves', '…'); setFig(4, 'Time', '…');
  const what = c.iter ? `Pass ${fmtInt(c.iter)}${slot.res.iterations ? ' of ' + fmtInt(slot.res.iterations) : ''}` : agent ? 'Walking' : 'Searching';
  setVerdict('info', `${what}${player.playing ? '…' : ', paused. Step or resume.'}`);
  $('#substat').textContent = '';
  setChip(`<b>${esc(A.short)}</b> ${agent ? 'walking' : 'exploring'} · ${fmtInt(v)}`);
}
function updateRunButtons() {
  const rp = S.view === 'replan', dim = viewDim();
  const loaded = rp ? !!(RP.sim && RP.sim.status !== 'done' && RP.sim.status !== 'blocked') : !!(player.trace && !player.finished && player.dim === dim);
  const playing = rp ? RP.playing : player.playing;
  const bp = $('#bPause');
  bp.disabled = !loaded;
  bp.innerHTML = playing || !loaded ? SVG_PAUSE : SVG_PLAY;
  bp.setAttribute('aria-label', playing ? 'Pause' : 'Resume');
  $('#bReset').setAttribute('aria-label', rp ? 'Reset the robot' : 'Clear the search');
}

/* ---------------------------------------------------------------- algorithm panel */
function warningFor(id, dim) {
  const grid = dim === 3 ? grid3 : grid2, terr = !!grid && grid.hasTerrain(), A = PF.ALGO[id];
  if ((A.needs || []).includes('h') && S.metric === 'manhattan' && dim === 2 && S.diag) return 'Manhattan distance overestimates when diagonal moves are allowed, so this can miss the shortest route. Octile is the exact fit.';
  if (id === 'jps' && terr) return 'JPS assumes every cell costs the same, so it ignores the terrain on this map.';
  if ((id === 'theta' || id === 'lazytheta') && terr) return 'Any-angle search ignores terrain costs.';
  if ((id === 'bfs' || id === 'bibfs' || id === 'iddfs') && (terr || (dim === 2 && S.diag) || (dim === 3 && S.climb > 1))) return 'Counts moves, not cost: with terrain, diagonals or climbing costs, the fewest moves may not be the cheapest route.';
  if (id === 'wall' && dim === 2 && (S.loops2 > 0 || PF.GEN[S.gen2].kind === 'map')) return 'With loops or open ground, a hand on the wall can lead in circles forever.';
  if (id === 'beam') return 'Beam search discards all but the best k cells of each layer, so it can miss every route.';
  if (A.slow) return 'Can be very slow on large maps; it gives up after 1,000,000 expansions.';
  return null;
}
function updateAlgoInfo() {
  const dim = viewDim(), id = algoFor(dim), A = PF.ALGO[id];
  for (const o of $$('#algo option')) o.disabled = dim === 3 && !!PF.ALGO[o.value].only2D;
  $('#algo').value = id;
  $('#algoDesc').textContent = INFO[id];
  const good = A.opt === 'yes' || A.opt === 'steps' || A.opt === 'uniform';
  const badges = [[OPT_LABEL[A.opt], good], [A.complete === false ? 'May fail' : 'Complete', false], ['Memory ' + A.mem, false], ['Time ' + A.time, false]];
  $('#algoBadges').innerHTML = badges.map(([t, ok]) => `<span class="badge${ok ? ' ok' : ''}">${esc(t)}</span>`).join('');
  const needs = A.needs || [];
  for (const el of $$('[data-need]')) el.hidden = !needs.includes(el.dataset.need);
  const w = warningFor(id, dim);
  $('#warn').hidden = !w; $('#warnText').textContent = w || '';
}

/* ---------------------------------------------------------------- 2D mazes */
function dims2() {
  const cols = SIZE2[S.size2], st = $('#stage').getBoundingClientRect();
  let aspect = st.width > 80 && st.height > 80 ? (st.height - 80) / (st.width - 24) : 1.2;
  aspect = clamp(aspect, 0.5, 2.2);
  let rows = Math.round(cols * aspect); if (rows % 2 === 0) rows += 1;
  return { W: cols, H: Math.max(11, rows) };
}
function newMaze2(opts) {
  opts = opts || {};
  stopPlay(); tasks.delete('build'); building = false; mapMain.hideEnds = false;
  const g = PF.generate(S.gen2, dims2(), S.seed2, S.loops2);
  grid2 = g.grid; grid2.uid = uid++; grid2.ver = 0;
  undoStack.length = 0; R.map = blankSlot(); player.trace = null;
  mapMain.setGrid(grid2);
  caption(); syncGenUI(); updateAlgoInfo(); staleCompare();
  if (S.view === 'map') updateStats();
  if (opts.animate && g.ops && S.animateBuild && !reduced() && S.view === 'map') buildAnim(g, opts.then);
  else if (opts.then) opts.then();
}
function buildAnim(g, then) {
  building = true;
  const walls = g.init.slice(), ops = g.ops, per = Math.max(2, Math.ceil(ops.length / 140));
  let i = 0;
  mapMain.setWalls(walls); mapMain.hideEnds = true;
  setChip(`<b>Building</b> ${esc(PF.GEN[S.gen2].name)}`);
  addTask('build', () => {
    if (!building) return false;
    for (let k = 0; k < per && i < ops.length; k++, i++) { const op = ops[i], c = op >> 1; walls[c] = op & 1; mapMain.paint(c); }
    requestDraw();
    if (i >= ops.length) { finishBuild(); if (then) then(); else updateStats(); return false; }
    return true;
  });
}
function finishBuild() { if (!building) return; building = false; tasks.delete('build'); mapMain.hideEnds = false; mapMain.setWalls(grid2.wall); }
const regen2 = (animate) => newMaze2({ animate, then: () => runSearch(2, 'animate') });
function caption() {
  const cap = $('#cap');
  if (S.view === 'maze3d') { if (grid3) { const c = grid3.cells; cap.textContent = `${PF.GEN[S.gen3].name} · ${c.cw}×${c.ch} cells × ${c.cd} floors · seed ${S.seed3}`; } }
  else if (S.view === 'replan') cap.textContent = 'Inked walls are known to the robot, pale ones not yet seen. Yellow: the latest D* Lite repair; pale yellow: earlier plans.';
  else if (grid2) cap.textContent = `${PF.GEN[S.gen2].name} · ${grid2.W}×${grid2.H} · seed ${S.seed2}`;
}
function syncGenUI() {
  const def = PF.GEN[S.gen2];
  $('#gen2Note').textContent = def.note; $('#loopsF2').hidden = def.kind !== 'maze';
  $('#gen3Note').textContent = PF.GEN[S.gen3].note;
}

/* ---------------------------------------------------------------- editing the 2D map */
const snap = (g) => ({ wall: g.wall.slice(), cost: g.cost.slice(), start: g.start, goal: g.goal });
function lineCells(a, b, W) {
  let x0 = a % W, y0 = (a / W) | 0; const x1 = b % W, y1 = (b / W) | 0;
  const dx = Math.abs(x1 - x0), dy = -Math.abs(y1 - y0), sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1;
  let err = dx + dy; const out = [];
  for (let guard = 0; guard < 20000; guard++) {
    out.push(y0 * W + x0);
    if (x0 === x1 && y0 === y1) break;
    const e2 = 2 * err;
    if (e2 >= dy) { err += dy; x0 += sx; }
    if (e2 <= dx) { err += dx; y0 += sy; }
  }
  return out;
}
function paintCell(view, grid, i, tool) {
  if (i === grid.start || i === grid.goal) return false;
  if (S.view === 'replan' && RP.sim && i === RP.sim.pos) return false;
  let changed = false;
  if (tool === 'wall') { if (!grid.wall[i]) { grid.wall[i] = 1; changed = true; } }
  else if (tool === 'erase') { if (grid.wall[i] || grid.cost[i] !== 1) { grid.wall[i] = 0; grid.cost[i] = 1; changed = true; } }
  else if (tool === 'terrain') { if (grid.wall[i] || grid.cost[i] !== S.terrain) { grid.wall[i] = 0; grid.cost[i] = S.terrain; changed = true; } }
  if (changed) {
    grid.ver++;
    if (S.view === 'replan') RP.layer[i] = RP.sim.known.wall[i] ? 1 : grid.wall[i] ? 2 : 0;
    view.paint(i); requestDraw();
  }
  return changed;
}
function moveEnd(view, grid, which, i) {
  const other = which === 'start' ? grid.goal : grid.start;
  if (i === other || i === grid[which]) return false;
  const old = grid[which];
  grid.wall[i] = 0; grid[which] = i; grid.ver++;
  view.paint(old); view.paint(i); requestDraw();
  return true;
}
function bindMap() {
  const cv = $('#map2d'); let drag = null;
  cv.addEventListener('pointerdown', (e) => {
    if (e.button > 0 || (S.view !== 'map' && S.view !== 'replan')) return;
    const view = activeMap(), grid = view && view.grid; if (!grid) return;
    if (S.view === 'map') { finishBuild(); if (player.dim === 2) finishNow(); }
    const i = view.cellAt(e.clientX, e.clientY); if (i < 0) return;
    e.preventDefault();
    try { cv.setPointerCapture(e.pointerId); } catch (err) { /* ignore */ }
    const before = S.view === 'map' ? snap(grid) : null;
    if (S.view === 'map' && (i === grid.start || i === grid.goal)) { drag = { kind: i === grid.start ? 'start' : 'goal', before, changed: false, view, grid }; return; }
    let tool = S.tool;
    if (S.view === 'replan' && (tool === 'start' || tool === 'goal')) tool = 'wall';
    if (tool === 'start' || tool === 'goal') {
      const ch = moveEnd(view, grid, tool, i);
      drag = { kind: tool, before, changed: ch, view, grid };
      if (ch && R.map.res) runSearch(2, 'live');
      return;
    }
    if (tool === 'wall' && grid.wall[i] === 1) tool = 'erase';
    drag = { kind: 'paint', tool, last: i, before, changed: false, view, grid };
    drag.changed = paintCell(view, grid, i, tool);
  });
  cv.addEventListener('pointermove', (e) => {
    if (!drag) return;
    const i = drag.view.cellAt(e.clientX, e.clientY); if (i < 0) return;
    if (drag.kind === 'paint') {
      if (i === drag.last) return;
      for (const c of lineCells(drag.last, i, drag.grid.W)) if (paintCell(drag.view, drag.grid, c, drag.tool)) drag.changed = true;
      drag.last = i;
    } else if (moveEnd(drag.view, drag.grid, drag.kind, i)) {
      drag.changed = true;
      if (R.map.res && R.map.res.ms < 40) runSearch(2, 'live');
    }
  });
  const end = () => {
    if (!drag) return;
    const d = drag; drag = null;
    if (!d.changed || S.view !== 'map') return;
    undoStack.push(d.before); if (undoStack.length > 40) undoStack.shift();
    staleCompare();
    if (R.map.res) runSearch(2, 'instant'); else updateStats();
    updateAlgoInfo();
  };
  cv.addEventListener('pointerup', end); cv.addEventListener('pointercancel', end);
}
function editAll(fn) {
  if (!grid2) return;
  finishBuild(); finishNow();
  const before = snap(grid2);
  let changed = false;
  for (let i = 0; i < grid2.N; i++) { if (i === grid2.start || i === grid2.goal) continue; if (fn(i)) changed = true; }
  if (!changed) return;
  undoStack.push(before); grid2.ver++;
  mapMain.repaintAll(); staleCompare();
  if (R.map.res) runSearch(2, 'instant'); else updateStats();
  updateAlgoInfo();
}
function undo() {
  if (!grid2 || !undoStack.length) return;
  finishBuild(); finishNow();
  const s = undoStack.pop();
  grid2.wall.set(s.wall); grid2.cost.set(s.cost); grid2.start = s.start; grid2.goal = s.goal; grid2.ver++;
  mapMain.repaintAll(); staleCompare();
  if (R.map.res) runSearch(2, 'instant'); else updateStats();
  updateAlgoInfo();
}

/* ---------------------------------------------------------------- 3D mazes */
function newMaze3(opts) {
  const [cw, ch, cd] = SIZE3[S.size3];
  const g = PF.generate(S.gen3, { cw, ch, cd }, S.seed3, S.loops3);
  grid3 = g.grid; grid3.uid = uid++; grid3.ver = 0;
  R.m3 = blankSlot(); if (player.dim === 3) { stopPlay(); player.trace = null; }
  if (view3d) { view3d.build(grid3); fillFocus(); }
  syncGenUI(); staleCompare();
  if (S.view === 'maze3d') { caption(); updateAlgoInfo(); updateStats(); }
  if (opts && opts.then) opts.then();
}
const regen3 = () => newMaze3({ then: () => { if (view3d) runSearch(3, 'animate'); } });
function fillFocus() {
  const L = (grid3.D - 1) >> 1;
  if (S.focus >= L) S.focus = -1;
  $('#focus').innerHTML = '<option value="-1">All floors</option>' + Array.from({ length: L }, (_, k) => `<option value="${k}">Floor ${k + 1} only</option>`).join('');
  $('#focus').value = String(S.focus);
  if (view3d) view3d.setFocus(S.focus);
}
function open3D() {
  if (view3d) { view3d.resize(); view3d.dirty = true; kick(); after3D(); return; }
  const load = $('#load3');
  load.hidden = false; $('#spin3').hidden = false; $('#retry3').hidden = true; $('#loadMsg').textContent = 'Loading the 3D engine…';
  loadThree().then(() => {
    if (!view3d) {
      view3d = new View3D($('#v3'));
      view3d.onTap = on3DTap;
      if (!grid3) newMaze3(); else { view3d.build(grid3); fillFocus(); }
    }
    load.hidden = true; view3d.resize(); after3D();
  }).catch(() => {
    $('#spin3').hidden = true; $('#retry3').hidden = false;
    $('#loadMsg').textContent = 'The 3D view needs the three.js library from cdnjs.cloudflare.com, and it did not load. Check the connection and try again.';
  });
}
function after3D() {
  if (S.view !== 'maze3d' || !view3d) return;
  $('#hint3').hidden = false;
  caption(); updateAlgoInfo();
  if (!R.m3.res && !R.m3.auto) { R.m3.auto = true; runSearch(3, 'animate'); } else updateStats();
  kick();
}
function on3DTap(v) {
  if (!grid3 || S.tap === 'none' || grid3.wall[v]) return;
  const which = S.tap, other = which === 'start' ? grid3.goal : grid3.start;
  if (v === other || v === grid3[which]) return;
  grid3[which] = v; grid3.ver++; staleCompare();
  view3d.placeMarkers();
  if (R.m3.res) runSearch(3, 'instant'); else { view3d.dirty = true; kick(); }
}

/* ---------------------------------------------------------------- replanning robot (D* Lite vs repeated A*) */
const RP = { sim: null, truth: null, layer: null, playing: false, acc: 0, last: 0, src: '', full: INF };
const RATE = [1, 2, 4, 6, 10, 16, 25, 40, 80, 240];
function replanReset() {
  tasks.delete('replan'); RP.playing = false;
  if (!grid2) return;
  finishBuild();
  RP.truth = grid2.clone(); RP.truth.uid = uid++; RP.truth.ver = 0; RP.src = grid2.uid + '.' + grid2.ver;
  RP.sim = new PF.ReplanSim(RP.truth, { diag: S.diag, metric: S.diag ? 'octile' : 'manhattan', radius: S.sensor });
  RP.layer = new Uint8Array(RP.truth.N);
  RP.full = PF.optimum(RP.truth, { diag: S.diag });
  mapReplan.setGrid(RP.truth, RP.layer);
  replanPaint(); updateRunButtons();
}
function replanPaint() {
  const sim = RP.sim; if (!sim) return;
  const tr = RP.truth, kn = sim.known, L = RP.layer, st = mapReplan.state, mk = sim.mark, rd = sim.round;
  for (let i = 0; i < tr.N; i++) { L[i] = kn.wall[i] ? 1 : tr.wall[i] ? 2 : 0; const m = mk[i]; st[i] = m === 0 ? 0 : m === rd ? ST.CLOSED_B : ST.FAINT; }
  mapReplan.repaintAll();
  mapReplan.trail = sim.trail; mapReplan.plan = sim.status === 'done' ? null : sim.plan();
  mapReplan.agent = sim.pos; mapReplan.sensor = sim.R;
  if (S.view === 'replan') replanStats();
  requestDraw();
}
function replanFrame() {
  if (!RP.playing || !RP.sim) return false;
  const t = performance.now();
  RP.acc += Math.min(0.25, (t - RP.last) / 1000) * RATE[S.speed - 1]; RP.last = t;
  let n = Math.min(60, Math.floor(RP.acc)); RP.acc -= n;
  let moved = false; const tEnd = t + 14; // keep each frame responsive on huge maps
  for (let k = 0; k < n; k++) {
    const s = RP.sim.step(); moved = true;
    if (s === 'done' || s === 'blocked') { RP.playing = false; break; }
    if (performance.now() > tEnd) break;
  }
  if (moved) replanPaint();
  if (!RP.playing) updateRunButtons();
  return RP.playing;
}
function replanPlay() {
  if (!RP.sim || RP.sim.status === 'done' || RP.sim.status === 'blocked') replanReset();
  if (!RP.sim || RP.sim.status === 'blocked') { replanStats(); return; }
  RP.playing = true; RP.last = performance.now(); RP.acc = 1;
  addTask('replan', replanFrame); updateRunButtons();
}
function replanPause() { RP.playing = false; tasks.delete('replan'); updateRunButtons(); }
function replanStep() {
  replanPause();
  if (!RP.sim) replanReset();
  if (!RP.sim || RP.sim.status === 'done' || RP.sim.status === 'blocked') return;
  RP.sim.step(); replanPaint(); updateRunButtons();
}
function replanStats() {
  const sim = RP.sim; if (!sim) return;
  setFig(1, 'Moves', fmtInt(sim.steps)); setFig(2, 'Replans', fmtInt(sim.replans - 1));
  setFig(3, 'D* Lite', fmtInt(sim.expD)); setFig(4, 'A* each time', fmtInt(sim.expA));
  const ratio = sim.expA / Math.max(1, sim.expD), x = (r) => (r >= 10 ? fmtInt(r) : r.toFixed(1)) + '×';
  const vs = ratio >= 1.05 ? `${x(ratio)} less search than` : ratio <= 0.95 ? `${x(1 / ratio)} more search than` : 'about as much search as';
  const cells = (n) => `${fmtInt(n)} ${n === 1 ? 'cell' : 'cells'}`;
  let kind = 'info', text;
  if (sim.status === 'ready') text = `First plan done in ${fmtInt(sim.expD)} expansions, assuming every unseen cell is open. Press Run to drive.`;
  else if (sim.status === 'blocked') { kind = 'no'; text = 'No known route: as far as the robot can tell, the finish is walled off.'; }
  else if (sim.status === 'done') { kind = 'ok'; text = `Arrived after ${fmtInt(sim.steps)} moves, cost ${fmtCost(sim.walked)}; with the whole map known it would be ${fmtCost(RP.full)}. In total D* Lite did ${vs} running A* from scratch at every change.`; }
  else text = `Last repair: D* Lite expanded ${cells(sim.lastD)}; a fresh A* needed ${fmtInt(sim.lastA)}. So far D* Lite has done ${vs} A* from scratch${ratio <= 0.95 ? ': its first plan is the costly part, and each repair is cheap' : ''}.`;
  setVerdict(kind, text);
  $('#substat').textContent = `Expansions summed over every plan. Sensor range ${sim.R} cell${sim.R === 1 ? '' : 's'}.`;
  setChip(`<b>Robot</b> ${sim.status === 'done' ? 'arrived' : sim.status === 'blocked' ? 'stuck' : sim.status === 'ready' ? 'ready' : 'driving'} · ${fmtInt(sim.steps)} moves`);
}

/* ---------------------------------------------------------------- compare every algorithm */
const CMP = { results: null, stale: true, running: false, again: false, ref: INF, grid: null };
function staleCompare() { CMP.stale = true; }
const ratioTxt = (x) => (x >= 10 ? fmtInt(x) : x.toFixed(1)) + '×';
function describeMap(grid, dim) {
  if (dim === 3) { const c = grid.cells; return `On a 3D ${PF.GEN[S.gen3].name.toLowerCase()} maze of ${c.cw}×${c.ch} cells on ${c.cd} floors (seed ${S.seed3}), climbing cost ×${S.climb}.`; }
  return `On the ${grid.W}×${grid.H} ${PF.GEN[S.gen2].name.toLowerCase()} map (seed ${S.seed2}${grid.ver ? ', edited' : ''}), ${S.diag ? '8-way' : '4-way'} moves.`;
}
async function runCompare() {
  if (CMP.running) { CMP.again = true; return; }
  CMP.running = true; CMP.again = false;
  const is3 = S.cmpSource === '3d';
  if (is3 && !grid3) newMaze3();
  const grid = is3 ? grid3 : grid2, dim = is3 ? 3 : 2;
  if (!grid) { CMP.running = false; return; }
  const o = optsFor(dim);
  const list = PF.ALGOS.filter((a) => !(a.only2D && is3) && (S.cmpSlow || !a.slow));
  const ref = optimumOf(grid, o), out = [];
  $('#cmpMult').textContent = ''; $('#cmpBars').textContent = ''; $('#cmpTable').textContent = '';
  $('#cmpTitle').textContent = `Racing ${list.length} searches on one maze`;
  $('#cmpLede').textContent = describeMap(grid, dim);
  $('#cmpRun').disabled = true;
  for (let k = 0; k < list.length; k++) {
    const A = list[k];
    $('#cmpProg').textContent = `Running ${A.short}, ${k + 1} of ${list.length}`;
    await new Promise((r) => setTimeout(r, 16));
    const oo = Object.assign({}, o); if (A.id === 'alt') oo.landmarks = landmarksOf(grid, o);
    const trace = new PF.Trace(1500000);
    let res;
    try { res = PF.run(A.id, grid, oo, trace); } catch (e) { console.error(e); continue; }
    res.msClean = timeIt(A.id, grid, oo, res);
    const st = replayStates(trace, grid.N); let touched = 0;
    for (let i = 0; i < st.length; i++) if (st[i]) touched++;
    const item = { A, res, st, touched, dim };
    out.push(item);
    $('#cmpMult').appendChild(card(grid, item, ref));
  }
  CMP.results = out; CMP.ref = ref; CMP.grid = grid; CMP.dim = dim; CMP.stale = false; CMP.running = false;
  $('#cmpProg').textContent = ''; $('#cmpRun').disabled = false;
  renderCompare();
  if (CMP.again) runCompare();
}
function renderCompare() {
  const list = CMP.results, ref = CMP.ref; if (!list) return;
  const ok = list.filter((r) => r.res.found && !r.res.anyAngle && near(r.res.cost, ref));
  const dj = list.find((r) => r.A.id === 'dijkstra');
  const best = ok.slice().sort((a, b) => a.res.expanded - b.res.expanded)[0];
  const fast = ok.slice().sort((a, b) => a.res.msClean - b.res.msClean)[0];
  let title;
  if (ref === INF) title = 'No search can reach the finish on this map';
  else if (best && dj && dj.res.expanded / best.res.expanded >= 1.1) title = `${best.A.short} found the shortest route after expanding ${fmtInt(best.res.expanded)} cells, ${ratioTxt(dj.res.expanded / best.res.expanded)} fewer than Dijkstra`;
  else if (best) title = `${best.A.short} found the shortest route with the fewest expansions: ${fmtInt(best.res.expanded)}`;
  else title = 'Every search finished';
  $('#cmpTitle').textContent = title;
  const longer = list.filter((r) => r.res.found && !r.res.anyAngle && !near(r.res.cost, ref)).length;
  const none = list.filter((r) => !r.res.found).length;
  let lede = describeMap(CMP.grid, CMP.dim) + ' ';
  if (ref < INF) {
    const parts = [`${ok.length} of ${list.length} searches found the shortest route (cost ${fmtCost(ref)})`];
    if (longer) parts.push(`${longer} found a longer one`);
    if (none) parts.push(`${none} found no route`);
    lede += parts.length > 1 ? parts.slice(0, -1).join(', ') + ' and ' + parts[parts.length - 1] + '.' : parts[0] + '.';
  }
  if (fast) lede += ` Quickest to a shortest route: ${fast.A.short}, ${fmtMs(fast.res.msClean)} ms.`;
  $('#cmpLede').textContent = lede;
  drawBars(list, ref); drawTable(list, ref);
}
function drawBars(list, ref) {
  const rows = list.slice().sort((a, b) => a.res.expanded - b.res.expanded);
  const max = Math.max(10, ...rows.map((r) => r.res.expanded)), lmax = Math.log10(max);
  const pos = (v) => (Math.log10(Math.max(1, v)) / lmax) * 100;
  const ticks = []; for (let p = 10; p <= max; p *= 10) ticks.push(p);
  const tk = ticks.map((t) => `<span class="tk" style="left:${pos(t).toFixed(2)}%"></span>`).join('');
  let h = '';
  for (const r of rows) {
    const R0 = r.res, cls = !R0.found ? 'none' : R0.anyAngle ? 'any' : near(R0.cost, ref) ? '' : 'longer';
    h += `<span class="bn" title="${esc(r.A.name)}">${esc(r.A.short)}</span><div class="bt">${tk}<i class="${cls}" style="width:${Math.max(0.8, pos(R0.expanded)).toFixed(2)}%"></i></div><span class="bv">${fmtInt(R0.expanded)}${R0.aborted ? '+' : ''}</span>`;
  }
  const lab = (t) => (t >= 1e6 ? t / 1e6 + 'M' : t >= 1e3 ? t / 1e3 + 'k' : String(t));
  h += `<span></span><div class="axis">${ticks.map((t) => `<span style="left:${pos(t).toFixed(2)}%">${lab(t)}</span>`).join('')}</div><span></span>`;
  $('#cmpBars').innerHTML = h;
}
function vsText(R0, ref) {
  if (!R0.found) return R0.aborted ? 'gave up' : 'no route';
  if (R0.anyAngle) return 'any-angle';
  return near(R0.cost, ref) ? 'shortest' : '+' + ((R0.cost / ref - 1) * 100).toFixed(1) + '%';
}
function drawTable(list, ref) {
  const rows = list.slice().sort((a, b) => a.res.expanded - b.res.expanded);
  const head = '<thead><tr><th>Algorithm</th><th>Route cost</th><th>vs shortest</th><th>Expanded</th><th>Touched</th><th>Peak frontier</th><th>Time (ms)</th></tr></thead>';
  const body = rows.map((r) => {
    const R0 = r.res;
    return `<tr data-id="${esc(r.A.id)}" tabindex="0"><td>${esc(r.A.name)}</td><td>${R0.found ? fmtCost(R0.cost) : '—'}</td><td>${vsText(R0, ref)}</td><td>${fmtInt(R0.expanded)}</td><td>${fmtInt(r.touched)}</td><td>${fmtInt(R0.peak || 0)}</td><td>${fmtMs(R0.msClean)}</td></tr>`;
  }).join('');
  $('#cmpTable').innerHTML = head + '<tbody>' + body + '</tbody>';
}
function thumb(grid, res, st) {
  const W = grid.W, H = grid.H, D = grid.D;
  const cv = document.createElement('canvas'); cv.width = W; cv.height = H;
  const ctx = cv.getContext('2d'), img = ctx.createImageData(W, H), px = new Uint32Array(img.data.buffer);
  const route = pack(C.route), on = new Uint8Array(grid.N);
  if (res.found) {
    if (res.anyAngle) {
      for (let k = 1; k < res.path.length; k++) {
        const a = res.path[k - 1], b = res.path[k];
        const dx = grid.X[b] - grid.X[a], dy = grid.Y[b] - grid.Y[a], dz = grid.Z[b] - grid.Z[a], n = Math.ceil(Math.hypot(dx, dy, dz) * 3) + 1;
        for (let s = 0; s <= n; s++) { const t = s / n; on[grid.idx(Math.round(grid.X[a] + dx * t), Math.round(grid.Y[a] + dy * t), Math.round(grid.Z[a] + dz * t))] = 1; }
      }
    } else for (const v of res.path) on[v] = 1;
  }
  for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
    let col = PAL_WALL, rank = -1;
    for (let z = 0; z < D; z++) {
      const i = (z * H + y) * W + x;
      if (on[i]) { col = route; break; }
      if (!grid.wall[i]) { const r = st[i] ? 2 : 1; if (r > rank) { rank = r; col = PAL[tclass(grid.cost[i]) * NS + st[i]]; } }
    }
    px[y * W + x] = col;
  }
  ctx.putImageData(img, 0, 0);
  return cv;
}
function card(grid, item, ref) {
  const b = document.createElement('button'); b.className = 'card'; b.dataset.id = item.A.id; b.type = 'button';
  const R0 = item.res, cls = !R0.found ? 'none' : R0.anyAngle || near(R0.cost, ref) ? 'ok' : 'longer';
  b.setAttribute('aria-label', `${item.A.name}: ${vsText(R0, ref)}, ${fmtInt(R0.expanded)} expanded. Open it.`);
  b.appendChild(thumb(grid, R0, item.st));
  const t = document.createElement('b'); t.textContent = item.A.short; b.appendChild(t);
  const s = document.createElement('span'); s.textContent = `${fmtInt(R0.expanded)} expanded · ${fmtMs(R0.msClean)} ms`; b.appendChild(s);
  const v = document.createElement('span'); v.className = cls; v.textContent = vsText(R0, ref).replace(/^./, (c) => c.toUpperCase()); b.appendChild(v);
  return b;
}
function rebuildCards() {
  if (!CMP.results) return;
  const box = $('#cmpMult'); box.textContent = '';
  for (const item of CMP.results) box.appendChild(card(CMP.grid, item, CMP.ref));
}
function openFromCompare(id) {
  if (!PF.ALGO[id]) return;
  S.algo = id; save();
  const dim = CMP.dim || 2;
  if (dim === 3) { location.hash = 'maze3d'; setTimeout(() => { if (view3d) runSearch(3, 'animate'); }, 60); }
  else { location.hash = 'map'; setTimeout(() => runSearch(2, 'animate'), 30); }
}

/* ---------------------------------------------------------------- views */
function setView(v) {
  if (!VIEWS.includes(v)) v = 'map';
  const prev = S.view;
  if (prev !== v) {
    if (prev === 'replan') replanPause();
    if (player.playing) finishNow();
  }
  S.view = v; save();
  app.dataset.view = v;
  for (const a of $$('.tabs a')) { if (a.dataset.view === v) a.setAttribute('aria-current', 'page'); else a.removeAttribute('aria-current'); }
  for (const el of $$('[data-views]')) el.hidden = !el.dataset.views.split(' ').includes(v);
  $('#hint3').hidden = true;
  $('#bReset').title = v === 'replan' ? 'Reset the robot' : 'Clear';
  if (v === 'map') { mapMain.fit(); caption(); updateAlgoInfo(); updateStats(); requestDraw(); }
  else if (v === 'replan') {
    if (S.tool === 'start' || S.tool === 'goal') { S.tool = 'wall'; syncSeg('tool', S.tool); }
    if (!RP.sim || !grid2 || RP.src !== grid2.uid + '.' + grid2.ver) replanReset(); else { mapReplan.fit(); replanPaint(); }
    caption();
  } else if (v === 'maze3d') { caption(); updateAlgoInfo(); updateStats(); open3D(); }
  else if (v === 'compare') { syncSeg('cmpSrc', S.cmpSource); if (!CMP.results || CMP.stale) runCompare(); }
  $('#terrainF').hidden = S.tool !== 'terrain' || (v !== 'map' && v !== 'replan');
  updateRunButtons();
}
function onHash() { const v = (location.hash || '').replace(/^#/, ''); setView(VIEWS.includes(v) ? v : 'map'); }

/* ---------------------------------------------------------------- controls */
function syncSeg(id, v) { for (const b of $$('#' + id + ' button[data-v]')) b.setAttribute('aria-pressed', String(b.dataset.v === String(v))); }
function onSeg(id, fn) { $('#' + id).addEventListener('click', (e) => { const b = e.target.closest('button[data-v]'); if (b) fn(b.dataset.v); }); }
function rerun(dim) {
  dim = dim || viewDim();
  if (dim === 3 ? (grid3 && view3d) : grid2) runSearch(dim, 'instant');
}
function fillSelects() {
  const groups = {};
  for (const A of PF.ALGOS) (groups[A.group] = groups[A.group] || []).push(A);
  $('#algo').innerHTML = Object.keys(groups).map((g) => `<optgroup label="${esc(g)}">${groups[g].map((A) => `<option value="${A.id}">${esc(A.name)}</option>`).join('')}</optgroup>`).join('');
  const opt = (g) => `<option value="${g.id}">${esc(g.name)}</option>`;
  $('#gen2').innerHTML = `<optgroup label="Mazes">${PF.GENS.filter((g) => g.kind === 'maze').map(opt).join('')}</optgroup><optgroup label="Open maps">${PF.GENS.filter((g) => g.kind === 'map').map(opt).join('')}</optgroup>`;
  $('#gen3').innerHTML = PF.GENS.filter((g) => g.kind === 'maze' && !g.only2D).map(opt).join('');
}
function syncControls() {
  $('#algo').value = S.algo; $('#metric').value = S.metric;
  $('#weight').value = S.weight; $('#wVal').textContent = S.weight;
  $('#beamW').value = S.beamWidth; $('#beamVal').textContent = S.beamWidth;
  $('#lmK').value = S.landmarks; $('#lmVal').textContent = S.landmarks;
  syncSeg('hand', S.hand);
  $('#gen2').value = S.gen2; syncSeg('size2', S.size2);
  $('#loops2').value = S.loops2; $('#loops2Val').textContent = S.loops2 + '%';
  $('#seed2').value = S.seed2; $('#animBuild').checked = S.animateBuild; $('#diag').checked = S.diag; $('#diagR').checked = S.diag;
  syncSeg('tool', S.tool); syncSeg('terrain', S.terrain);
  $('#gen3').value = S.gen3; syncSeg('size3', S.size3);
  $('#loops3').value = S.loops3; $('#loops3Val').textContent = S.loops3 + '%';
  $('#climb').value = S.climb; $('#climbVal').textContent = S.climb;
  $('#seed3').value = S.seed3;
  $('#spacing').value = S.spacing; $('#spacingVal').textContent = S.spacing.toFixed(1);
  syncSeg('tap', S.tap); $('#autoRot').checked = S.autoRotate;
  $('#sensor').value = S.sensor; $('#sensorVal').textContent = S.sensor;
  $('#speed').value = S.speed;
  syncSeg('cmpSrc', S.cmpSource); $('#cmpSlow').checked = S.cmpSlow;
}
const rndSeed = () => 1 + Math.floor(Math.random() * 999999);
function bindControls() {
  $('#bRun').addEventListener('click', () => {
    if (S.view === 'replan') { if (RP.sim && RP.sim.status === 'moving' && !RP.playing) replanPlay(); else { if (RP.sim && RP.sim.status !== 'ready') replanReset(); replanPlay(); } return; }
    runSearch(viewDim(), 'animate');
  });
  $('#bPause').addEventListener('click', togglePause);
  $('#bStep').addEventListener('click', stepOnce);
  $('#bReset').addEventListener('click', clearRun);
  $('#speed').addEventListener('input', (e) => { S.speed = +e.target.value; save(); });

  $('#algo').addEventListener('change', (e) => { S.algo = e.target.value; save(); updateAlgoInfo(); rerun(); });
  $('#metric').addEventListener('change', (e) => { S.metric = e.target.value; save(); updateAlgoInfo(); rerun(); });
  $('#weight').addEventListener('input', (e) => { S.weight = +e.target.value; $('#wVal').textContent = S.weight; });
  $('#beamW').addEventListener('input', (e) => { S.beamWidth = +e.target.value; $('#beamVal').textContent = S.beamWidth; });
  $('#lmK').addEventListener('input', (e) => { S.landmarks = +e.target.value; $('#lmVal').textContent = S.landmarks; });
  for (const id of ['weight', 'beamW', 'lmK']) $('#' + id).addEventListener('change', () => { save(); rerun(); });
  onSeg('hand', (v) => { S.hand = v; syncSeg('hand', v); save(); rerun(); });

  $('#gen2').addEventListener('change', (e) => { S.gen2 = e.target.value; save(); syncGenUI(); regen2(true); });
  onSeg('size2', (v) => { S.size2 = v; syncSeg('size2', v); save(); regen2(true); });
  $('#loops2').addEventListener('input', (e) => { S.loops2 = +e.target.value; $('#loops2Val').textContent = S.loops2 + '%'; });
  $('#loops2').addEventListener('change', () => { save(); regen2(false); });
  $('#seed2').addEventListener('change', (e) => { S.seed2 = clamp(Math.round(+e.target.value) || 1, 1, 999999); e.target.value = S.seed2; save(); regen2(true); });
  $('#newMaze2').addEventListener('click', () => { S.seed2 = rndSeed(); $('#seed2').value = S.seed2; save(); regen2(true); });
  $('#animBuild').addEventListener('change', (e) => { S.animateBuild = e.target.checked; save(); });
  const setDiag = (on) => {
    S.diag = on; $('#diag').checked = on; $('#diagR').checked = on;
    if (on && S.metric === 'manhattan') S.metric = 'octile';
    if (!on && S.metric === 'octile') S.metric = 'manhattan';
    $('#metric').value = S.metric; save(); staleCompare(); updateAlgoInfo();
    if (S.view === 'replan') replanReset(); else if (S.view === 'map') rerun(2);
  };
  $('#diag').addEventListener('change', (e) => setDiag(e.target.checked));
  $('#diagR').addEventListener('change', (e) => setDiag(e.target.checked));

  onSeg('tool', (v) => { S.tool = v; syncSeg('tool', v); save(); $('#terrainF').hidden = v !== 'terrain'; });
  onSeg('terrain', (v) => { S.terrain = +v; syncSeg('terrain', S.terrain); save(); });
  $('#undo').addEventListener('click', undo);
  $('#clearWalls').addEventListener('click', () => editAll((i) => { if (grid2.wall[i]) { grid2.wall[i] = 0; return true; } return false; }));
  $('#clearTerrain').addEventListener('click', () => editAll((i) => { if (grid2.cost[i] !== 1) { grid2.cost[i] = 1; return true; } return false; }));

  $('#gen3').addEventListener('change', (e) => { S.gen3 = e.target.value; save(); syncGenUI(); regen3(); });
  onSeg('size3', (v) => { S.size3 = v; syncSeg('size3', v); save(); regen3(); });
  $('#loops3').addEventListener('input', (e) => { S.loops3 = +e.target.value; $('#loops3Val').textContent = S.loops3 + '%'; });
  $('#loops3').addEventListener('change', () => { save(); regen3(); });
  $('#climb').addEventListener('input', (e) => { S.climb = +e.target.value; $('#climbVal').textContent = S.climb; });
  $('#climb').addEventListener('change', () => { save(); staleCompare(); updateAlgoInfo(); rerun(3); });
  $('#seed3').addEventListener('change', (e) => { S.seed3 = clamp(Math.round(+e.target.value) || 1, 1, 999999); e.target.value = S.seed3; save(); regen3(); });
  $('#newMaze3').addEventListener('click', () => { S.seed3 = rndSeed(); $('#seed3').value = S.seed3; save(); regen3(); });
  $('#spacing').addEventListener('input', (e) => { S.spacing = +e.target.value; $('#spacingVal').textContent = S.spacing.toFixed(1); if (view3d) { view3d.spacing = S.spacing; view3d.layout(); } });
  $('#spacing').addEventListener('change', save);
  $('#focus').addEventListener('change', (e) => { S.focus = +e.target.value; save(); if (view3d) view3d.setFocus(S.focus); });
  onSeg('tap', (v) => { S.tap = v; syncSeg('tap', v); save(); });
  $('#autoRot').addEventListener('change', (e) => { S.autoRotate = e.target.checked; save(); if (view3d) { view3d.autoRotate = S.autoRotate; kick(); } });
  $('#resetCam').addEventListener('click', () => { if (view3d) view3d.fit(); });
  $('#retry3').addEventListener('click', open3D);

  $('#sensor').addEventListener('input', (e) => { S.sensor = +e.target.value; $('#sensorVal').textContent = S.sensor; if (RP.sim) { RP.sim.R = S.sensor; mapReplan.sensor = S.sensor; requestDraw(); } });
  $('#sensor').addEventListener('change', save);

  onSeg('cmpSrc', (v) => { S.cmpSource = v; syncSeg('cmpSrc', v); save(); runCompare(); });
  $('#cmpSlow').addEventListener('change', (e) => { S.cmpSlow = e.target.checked; save(); runCompare(); });
  $('#cmpRun').addEventListener('click', runCompare);
  $('#cmpMult').addEventListener('click', (e) => { const b = e.target.closest('.card'); if (b) openFromCompare(b.dataset.id); });
  $('#cmpTable').addEventListener('click', (e) => { const tr = e.target.closest('tr[data-id]'); if (tr) openFromCompare(tr.dataset.id); });
  $('#cmpTable').addEventListener('keydown', (e) => { const tr = e.target.closest('tr[data-id]'); if (tr && (e.key === 'Enter' || e.key === ' ')) { e.preventDefault(); openFromCompare(tr.dataset.id); } });

  window.addEventListener('hashchange', onHash);
  document.addEventListener('keydown', (e) => {
    if (e.target.closest && e.target.closest('input,select,textarea,button,[contenteditable]')) return;
    if (S.view === 'compare' || e.metaKey || e.ctrlKey || e.altKey) return;
    if (e.key === ' ') {
      e.preventDefault();
      if (S.view === 'replan') { if (RP.playing) replanPause(); else replanPlay(); return; }
      if (player.trace && !player.finished && player.dim === viewDim()) togglePause(); else runSearch(viewDim(), 'animate');
    } else if (e.key === 'ArrowRight') { e.preventDefault(); stepOnce(); }
  });
}
function onTheme() {
  buildPalette();
  if (mapMain.grid) mapMain.repaintAll();
  if (mapReplan.grid) mapReplan.repaintAll();
  if (view3d) view3d.theme();
  rebuildCards(); requestDraw();
}

/* ---------------------------------------------------------------- hot reload state */
function encodeGrid(g) {
  if (!g) return null;
  let s = '';
  for (let i = 0; i < g.N; i++) s += g.wall[i] ? '#' : String(g.cost[i]);
  return { W: g.W, H: g.H, start: g.start, goal: g.goal, cells: s };
}
function decodeGrid(d) {
  if (!d || typeof d.cells !== 'string' || !(d.W > 2) || !(d.H > 2) || d.cells.length !== d.W * d.H) return null;
  const g = new PF.Grid(d.W, d.H);
  for (let i = 0; i < g.N; i++) { const c = d.cells[i]; if (c === '#') g.wall[i] = 1; else g.cost[i] = clamp(+c || 1, 1, 8); }
  g.start = clamp(d.start | 0, 0, g.N - 1); g.goal = clamp(d.goal | 0, 0, g.N - 1);
  g.wall[g.start] = 0; g.wall[g.goal] = 0;
  return g;
}

/* ---------------------------------------------------------------- boot */
function start(data) {
  try { if (data && data.s) absorb(data.s); } catch (e) { /* ignore */ }
  const h = (location.hash || '').replace(/^#/, '');
  if (VIEWS.includes(h)) S.view = h;
  sanitize();
  buildPalette();
  fillSelects(); syncControls(); bindControls(); bindMap();
  app.dataset.view = S.view;
  const restored = data && decodeGrid(data.g);
  if (restored) { grid2 = restored; grid2.uid = uid++; grid2.ver = 1; mapMain.setGrid(grid2); syncGenUI(); }
  else newMaze2();
  setView(S.view);
  if (location.hash.replace(/^#/, '') !== S.view) { try { history.replaceState(null, '', '#' + S.view); } catch (e) { /* ignore */ } }
  if (S.view === 'map') runSearch(2, 'animate');
  new ResizeObserver(() => { const mv = activeMap(); if (mv) mv.fit(); requestDraw(); }).observe($('#stage'));
  matchMedia('(prefers-color-scheme: dark)').addEventListener('change', onTheme);
  new MutationObserver(onTheme).observe(document.documentElement, { attributes: true, attributeFilter: ['data-theme'] });
  if (window.claude && window.claude.hot && typeof window.claude.hot.snapshot === 'function') window.claude.hot.snapshot(() => ({ s: Object.assign({}, S), g: encodeGrid(grid2) }));
}
if (window.claude && window.claude.hot && typeof window.claude.hot.ready === 'function') window.claude.hot.ready(start);
else start((window.claude && window.claude.hot && window.claude.hot.data) || {});
})();
