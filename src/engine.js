/* ==========================================================================
   Path Finding App — engine
   Voxel grids (2D and 3D), maze generators, and search algorithms.
   Every search records a trace of events so the UI can replay it.
   ========================================================================== */
(function (root) {
'use strict';

const SQRT2 = Math.SQRT2, EPS = 1e-9, INF = Infinity;
const now = (typeof performance !== 'undefined' && performance.now) ? () => performance.now() : () => Date.now();

/* ------------------------------------------------------------------ random */
function rng(seed) {
  let a = (seed >>> 0) || 1;
  return function () {
    a = (a + 0x6D2B79F5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}
const rint = (r, n) => Math.floor(r() * n);
function shuffle(r, a) {
  for (let i = a.length - 1; i > 0; i--) { const j = rint(r, i + 1); const t = a[i]; a[i] = a[j]; a[j] = t; }
  return a;
}

/* ------------------------------------------------------------------ events */
const EV = { OPEN: 1, CLOSE: 2, OPEN_B: 3, CLOSE_B: 4, SCAN: 5, PRUNE: 6, FILL: 7, WALK: 8, BACK: 9, RESET: 10, AGENT: 11 };

class Trace {
  constructor(cap) {
    this.cap = cap || 3000000;
    this.t = new Uint8Array(8192); this.v = new Int32Array(8192);
    this.n = 0; this.truncated = false;
  }
  add(type, v) {
    if (this.n === this.t.length) {
      if (this.n >= this.cap) { this.truncated = true; return; }
      const m = Math.min(this.cap, this.n * 2);
      const t2 = new Uint8Array(m); t2.set(this.t); this.t = t2;
      const v2 = new Int32Array(m); v2.set(this.v); this.v = v2;
    }
    this.t[this.n] = type; this.v[this.n] = v; this.n++;
  }
}
const NOTRACE = { add() {}, n: 0 };

/* ------------------------------------------------------------------ grid */
class Grid {
  constructor(W, H, D) {
    D = D || 1;
    this.W = W; this.H = H; this.D = D; this.N = W * H * D;
    this.wall = new Uint8Array(this.N);
    this.cost = new Uint8Array(this.N).fill(1);
    const X = this.X = new Int16Array(this.N), Y = this.Y = new Int16Array(this.N), Z = this.Z = new Int16Array(this.N);
    let i = 0;
    for (let z = 0; z < D; z++) for (let y = 0; y < H; y++) for (let x = 0; x < W; x++, i++) { X[i] = x; Y[i] = y; Z[i] = z; }
    this.start = 0; this.goal = this.N - 1;
    this.cells = null;
  }
  get is3D() { return this.D > 1; }
  idx(x, y, z) { return ((z || 0) * this.H + y) * this.W + x; }
  inb(x, y, z) { z = z || 0; return x >= 0 && y >= 0 && z >= 0 && x < this.W && y < this.H && z < this.D; }
  isOpen(x, y, z) { return this.inb(x, y, z) && !this.wall[this.idx(x, y, z)]; }
  clone() {
    const g = new Grid(this.W, this.H, this.D);
    g.wall.set(this.wall); g.cost.set(this.cost);
    g.start = this.start; g.goal = this.goal; g.cells = this.cells;
    return g;
  }
  hasTerrain() {
    const w = this.wall, c = this.cost;
    for (let i = 0; i < this.N; i++) if (!w[i] && c[i] !== 1) return true;
    return false;
  }
}

/* ------------------------------------------------------------------ graph view over a grid
   Moving from u into v costs (step length) x (terrain cost of v).
   Diagonals (2D only) never cut a wall corner. */
function makeGraph(grid, o) {
  o = o || {};
  const { W, H, D, N, wall, cost, X, Y, Z } = grid;
  const diag = D === 1 && !!o.diag;
  const climb = D > 1 ? (o.climb || 1) : 1;
  const uniform = !!o.uniform;
  const dirs = [[0, -1, 0], [1, 0, 0], [0, 1, 0], [-1, 0, 0]];
  if (D > 1) dirs.push([0, 0, 1], [0, 0, -1]);
  if (diag) dirs.push([1, -1, 0], [1, 1, 0], [-1, 1, 0], [-1, -1, 0]);
  const ND = dirs.length;
  const dX = new Int8Array(ND), dY = new Int8Array(ND), dZ = new Int8Array(ND), dOff = new Int32Array(ND), dLen = new Float64Array(ND);
  for (let k = 0; k < ND; k++) {
    const [a, b, c] = dirs[k];
    dX[k] = a; dY[k] = b; dZ[k] = c; dOff[k] = a + b * W + c * W * H;
    dLen[k] = c ? climb : (a && b ? SQRT2 : 1);
  }
  function nbr(u, outV, outC) {
    const x = X[u], y = Y[u], z = Z[u]; let n = 0;
    for (let k = 0; k < ND; k++) {
      const nx = x + dX[k], ny = y + dY[k], nz = z + dZ[k];
      if (nx < 0 || ny < 0 || nz < 0 || nx >= W || ny >= H || nz >= D) continue;
      const v = u + dOff[k];
      if (wall[v]) continue;
      if (dX[k] !== 0 && dY[k] !== 0 && (wall[u + dX[k]] || wall[u + dY[k] * W])) continue;
      outV[n] = v; outC[n] = uniform ? dLen[k] : dLen[k] * cost[v]; n++;
    }
    return n;
  }
  function pred(u, outV, outC) {
    const x = X[u], y = Y[u], z = Z[u]; let n = 0;
    const cu = uniform ? 1 : cost[u];
    for (let k = 0; k < ND; k++) {
      const nx = x + dX[k], ny = y + dY[k], nz = z + dZ[k];
      if (nx < 0 || ny < 0 || nz < 0 || nx >= W || ny >= H || nz >= D) continue;
      const v = u + dOff[k];
      if (wall[v]) continue;
      if (dX[k] !== 0 && dY[k] !== 0 && (wall[u + dX[k]] || wall[u + dY[k] * W])) continue;
      outV[n] = v; outC[n] = dLen[k] * cu; n++;
    }
    return n;
  }
  const metric = o.metric || (diag ? 'octile' : 'manhattan');
  let h;
  switch (metric) {
    case 'zero': h = () => 0; break;
    case 'euclid': h = (a, b) => { const dx = X[a] - X[b], dy = Y[a] - Y[b], dz = (Z[a] - Z[b]) * climb; return Math.sqrt(dx * dx + dy * dy + dz * dz); }; break;
    case 'cheby': h = (a, b) => Math.max(Math.abs(X[a] - X[b]), Math.abs(Y[a] - Y[b]), Math.abs(Z[a] - Z[b]) * climb); break;
    case 'octile': h = (a, b) => {
      const dx = Math.abs(X[a] - X[b]), dy = Math.abs(Y[a] - Y[b]);
      return (dx > dy ? dx + (SQRT2 - 1) * dy : dy + (SQRT2 - 1) * dx) + Math.abs(Z[a] - Z[b]) * climb;
    }; break;
    default: h = (a, b) => Math.abs(X[a] - X[b]) + Math.abs(Y[a] - Y[b]) + Math.abs(Z[a] - Z[b]) * climb;
  }
  return {
    grid, N, W, H, D, X, Y, Z, wall, cost, diag, climb, uniform, ND, dX, dY, dZ, dOff, dLen,
    nbr, pred, h, metric, admissible: !(metric === 'manhattan' && diag)
  };
}

/* ------------------------------------------------------------------ heaps */
class Heap { // min-heap on (a, b) carrying an int
  constructor(cap) { cap = cap || 256; this.a = new Float64Array(cap); this.b = new Float64Array(cap); this.v = new Int32Array(cap); this.n = 0; }
  _grow() {
    const m = this.v.length * 2;
    let t = new Float64Array(m); t.set(this.a); this.a = t;
    t = new Float64Array(m); t.set(this.b); this.b = t;
    const u = new Int32Array(m); u.set(this.v); this.v = u;
  }
  push(v, a, b) {
    if (this.n === this.v.length) this._grow();
    const A = this.a, B = this.b, V = this.v;
    let i = this.n++;
    while (i > 0) {
      const p = (i - 1) >> 1, d = a - A[p];
      if (d < -EPS || (d <= EPS && b < B[p])) { A[i] = A[p]; B[i] = B[p]; V[i] = V[p]; i = p; } else break;
    }
    A[i] = a; B[i] = b; V[i] = v;
  }
  pop() {
    const A = this.a, B = this.b, V = this.v;
    const top = V[0]; this.ka = A[0]; this.kb = B[0];
    const n = --this.n;
    if (n > 0) {
      const a = A[n], b = B[n], v = V[n];
      let i = 0;
      for (;;) {
        let c = 2 * i + 1; if (c >= n) break;
        if (c + 1 < n) { const d = A[c + 1] - A[c]; if (d < -EPS || (d <= EPS && B[c + 1] < B[c])) c++; }
        const d = A[c] - a;
        if (d < -EPS || (d <= EPS && B[c] < b)) { A[i] = A[c]; B[i] = B[c]; V[i] = V[c]; i = c; } else break;
      }
      A[i] = a; B[i] = b; V[i] = v;
    }
    return top;
  }
  topA() { return this.a[0]; }
  topV() { return this.v[0]; }
}

class IHeap { // indexed min-heap with update/remove (used by D* Lite)
  constructor(N) { this.pos = new Int32Array(N).fill(-1); this.v = new Int32Array(256); this.a = new Float64Array(256); this.b = new Float64Array(256); this.n = 0; }
  has(u) { return this.pos[u] >= 0; }
  _grow() {
    const m = this.v.length * 2;
    let t = new Float64Array(m); t.set(this.a); this.a = t;
    t = new Float64Array(m); t.set(this.b); this.b = t;
    const u = new Int32Array(m); u.set(this.v); this.v = u;
  }
  _less(i, j) { const d = this.a[i] - this.a[j]; return d < -EPS || (d <= EPS && this.b[i] < this.b[j] - EPS); }
  _swap(i, j) {
    const A = this.a, B = this.b, V = this.v;
    let t = A[i]; A[i] = A[j]; A[j] = t; t = B[i]; B[i] = B[j]; B[j] = t;
    const u = V[i]; V[i] = V[j]; V[j] = u; this.pos[V[i]] = i; this.pos[V[j]] = j;
  }
  _up(i) { while (i > 0) { const p = (i - 1) >> 1; if (this._less(i, p)) { this._swap(i, p); i = p; } else break; } return i; }
  _down(i) {
    for (;;) {
      const l = 2 * i + 1; if (l >= this.n) break;
      let c = l; if (l + 1 < this.n && this._less(l + 1, l)) c = l + 1;
      if (this._less(c, i)) { this._swap(c, i); i = c; } else break;
    }
    return i;
  }
  insert(u, a, b) { if (this.n === this.v.length) this._grow(); const i = this.n++; this.v[i] = u; this.a[i] = a; this.b[i] = b; this.pos[u] = i; this._up(i); }
  update(u, a, b) { const i = this.pos[u]; this.a[i] = a; this.b[i] = b; this._down(this._up(i)); }
  remove(u) {
    const i = this.pos[u]; if (i < 0) return;
    const last = --this.n;
    if (i !== last) { this._swap(i, last); this._down(this._up(i)); }
    this.pos[u] = -1;
  }
}

/* ------------------------------------------------------------------ helpers */
function walkParents(parent, t, N) {
  const p = []; let v = t, guard = 0;
  while (v !== -1 && guard++ <= N) { p.push(v); v = parent[v]; }
  return p.reverse();
}
function loopErase(trail, N) {
  const pos = new Int32Array(N).fill(-1), out = [];
  for (const v of trail) {
    const k = pos[v];
    if (k >= 0) { for (let i = k + 1; i < out.length; i++) pos[out[i]] = -1; out.length = k + 1; }
    else { pos[v] = out.length; out.push(v); }
  }
  return out;
}
const fail = (exp, peak, extra) => Object.assign({ found: false, path: [], expanded: exp || 0, peak: peak || 0 }, extra || {});
const budgetOf = (o) => (o && o.maxExpand) || 2000000;

/* ================================================================== UNINFORMED */
function bfs(G, s, t, o, T) {
  const N = G.N, parent = new Int32Array(N).fill(-1), seen = new Uint8Array(N), q = new Int32Array(N);
  const nv = new Int32Array(G.ND), nc = new Float64Array(G.ND);
  let qh = 0, qt = 0, exp = 0, peak = 1;
  q[qt++] = s; seen[s] = 1; T.add(EV.OPEN, s);
  if (s === t) return { found: true, path: [s], expanded: 0, peak: 1 };
  while (qh < qt) {
    const u = q[qh++]; T.add(EV.CLOSE, u); exp++;
    const n = G.nbr(u, nv, nc);
    for (let i = 0; i < n; i++) {
      const v = nv[i]; if (seen[v]) continue;
      seen[v] = 1; parent[v] = u; T.add(EV.OPEN, v);
      if (v === t) return { found: true, path: walkParents(parent, t, N), expanded: exp, peak: Math.max(peak, qt - qh + 1) };
      q[qt++] = v;
    }
    if (qt - qh > peak) peak = qt - qh;
  }
  return fail(exp, peak);
}

function dfs(G, s, t, o, T) {
  const N = G.N, parent = new Int32Array(N).fill(-1), vis = new Uint8Array(N), MAXE = budgetOf(o);
  const nv = new Int32Array(G.ND), nc = new Float64Array(G.ND);
  let cap = 1024, sv = new Int32Array(cap), sf = new Int32Array(cap), sp = 0, exp = 0, peak = 1;
  sv[0] = s; sf[0] = -1; sp = 1; T.add(EV.OPEN, s);
  while (sp > 0) {
    sp--; const u = sv[sp], f = sf[sp];
    if (vis[u]) continue;
    vis[u] = 1; parent[u] = f; T.add(EV.CLOSE, u); exp++;
    if (u === t) return { found: true, path: walkParents(parent, t, N), expanded: exp, peak };
    if (exp > MAXE) return fail(exp, peak, { aborted: true });
    const n = G.nbr(u, nv, nc);
    for (let i = n - 1; i >= 0; i--) {
      const v = nv[i]; if (vis[v]) continue;
      if (sp === cap) { cap *= 2; let a = new Int32Array(cap); a.set(sv); sv = a; a = new Int32Array(cap); a.set(sf); sf = a; }
      sv[sp] = v; sf[sp] = u; sp++; T.add(EV.OPEN, v);
    }
    if (sp > peak) peak = sp;
  }
  return fail(exp, peak);
}

function bibfs(G, s, t, o, T) {
  const N = G.N, dF = new Int32Array(N).fill(-1), dB = new Int32Array(N).fill(-1);
  const pF = new Int32Array(N).fill(-1), pB = new Int32Array(N).fill(-1);
  const nv = new Int32Array(G.ND), nc = new Float64Array(G.ND);
  if (s === t) return { found: true, path: [s], expanded: 0, peak: 1 };
  let curF = [s], curB = [t]; dF[s] = 0; dB[t] = 0; T.add(EV.OPEN, s); T.add(EV.OPEN_B, t);
  let best = INF, meet = -1, exp = 0, peak = 2;
  while (curF.length && curB.length) {
    const fwd = curF.length <= curB.length;
    const cur = fwd ? curF : curB, D1 = fwd ? dF : dB, D2 = fwd ? dB : dF, P1 = fwd ? pF : pB;
    const next = [];
    for (const u of cur) {
      T.add(fwd ? EV.CLOSE : EV.CLOSE_B, u); exp++;
      const n = fwd ? G.nbr(u, nv, nc) : G.pred(u, nv, nc);
      for (let i = 0; i < n; i++) {
        const v = nv[i];
        if (D1[v] < 0) { D1[v] = D1[u] + 1; P1[v] = u; next.push(v); T.add(fwd ? EV.OPEN : EV.OPEN_B, v); }
        if (D2[v] >= 0) { const c = D1[v] + D2[v]; if (c < best) { best = c; meet = v; } }
      }
    }
    if (fwd) curF = next; else curB = next;
    if (curF.length + curB.length > peak) peak = curF.length + curB.length;
    if (best < INF) break; // the whole layer was finished, so the best meeting is the shortest
  }
  if (meet < 0) return fail(exp, peak);
  const path = walkParents(pF, meet, N);
  let v = pB[meet]; while (v !== -1) { path.push(v); v = pB[v]; }
  return { found: true, path, expanded: exp, peak, meet };
}

/* Best-first family: Dijkstra, A*, weighted A*, greedy, ALT (A* with landmark heuristic) */
function bestFirst(G, s, t, o, T, kind, hfun) {
  o = o || {};
  const N = G.N, g = new Float64Array(N).fill(INF), parent = new Int32Array(N).fill(-1), closed = new Uint8Array(N);
  const nv = new Int32Array(G.ND), nc = new Float64Array(G.ND), heap = new Heap(1024), MAXE = budgetOf(o);
  const w = kind === 'wastar' ? (o.weight || 2) : 1;
  const h = hfun || ((v) => G.h(v, t));
  const tie = o.tie === 'low' ? 1 : -1;
  const key = kind === 'dijkstra' ? (v, gv) => gv : kind === 'greedy' ? (v) => h(v) : (v, gv) => gv + w * h(v);
  g[s] = 0; heap.push(s, key(s, 0), 0); T.add(EV.OPEN, s);
  let exp = 0, open = 1, peak = 1;
  while (heap.n) {
    const u = heap.pop();
    if (closed[u]) continue;
    closed[u] = 1; open--; T.add(EV.CLOSE, u); exp++;
    if (u === t) return { found: true, path: walkParents(parent, t, N), expanded: exp, peak };
    if (exp > MAXE) return fail(exp, peak, { aborted: true });
    const gu = g[u], n = G.nbr(u, nv, nc);
    for (let i = 0; i < n; i++) {
      const v = nv[i]; if (closed[v]) continue;
      const ng = gu + nc[i];
      if (ng < g[v] - EPS) {
        if (g[v] === INF && ++open > peak) peak = open;
        g[v] = ng; parent[v] = u; heap.push(v, key(v, ng), tie * ng); T.add(EV.OPEN, v);
      }
    }
  }
  return fail(exp, peak);
}

/* Bidirectional Dijkstra / A*. A* uses the consistent average potential
   p(v) = (h(v,t) - h(s,v)) / 2, so both searches share one reduced graph and the
   classic stopping rule (top_f + top_b >= best meeting cost) stays exact. */
function biSearch(G, s, t, o, T, useH) {
  const N = G.N, MAXE = budgetOf(o);
  const gF = new Float64Array(N).fill(INF), gB = new Float64Array(N).fill(INF);
  const pF = new Int32Array(N).fill(-1), pB = new Int32Array(N).fill(-1);
  const cF = new Uint8Array(N), cB = new Uint8Array(N);
  const nv = new Int32Array(G.ND), nc = new Float64Array(G.ND);
  const HF = new Heap(1024), HB = new Heap(1024);
  const pot = useH ? (v) => (G.h(v, t) - G.h(s, v)) / 2 : () => 0;
  if (s === t) return { found: true, path: [s], expanded: 0, peak: 1 };
  gF[s] = 0; HF.push(s, pot(s), 0); T.add(EV.OPEN, s);
  gB[t] = 0; HB.push(t, -pot(t), 0); T.add(EV.OPEN_B, t);
  let mu = INF, meet = -1, exp = 0, peak = 2, openF = 1, openB = 1, turn = 0;
  for (;;) {
    while (HF.n && cF[HF.topV()]) HF.pop();
    while (HB.n && cB[HB.topV()]) HB.pop();
    if (!HF.n || !HB.n) break;
    if (HF.topA() + HB.topA() >= mu - EPS) break;
    if (exp > MAXE) return fail(exp, peak, { aborted: true });
    if ((turn++ & 1) === 0) {
      const u = HF.pop(); cF[u] = 1; openF--; T.add(EV.CLOSE, u); exp++;
      const n = G.nbr(u, nv, nc);
      for (let i = 0; i < n; i++) {
        const v = nv[i]; if (cF[v]) continue;
        const ng = gF[u] + nc[i];
        if (ng < gF[v] - EPS) {
          if (gF[v] === INF) openF++;
          gF[v] = ng; pF[v] = u; HF.push(v, ng + pot(v), -ng); T.add(EV.OPEN, v);
          if (gB[v] < INF && ng + gB[v] < mu) { mu = ng + gB[v]; meet = v; }
        }
      }
    } else {
      const u = HB.pop(); cB[u] = 1; openB--; T.add(EV.CLOSE_B, u); exp++;
      const n = G.pred(u, nv, nc);
      for (let i = 0; i < n; i++) {
        const v = nv[i]; if (cB[v]) continue;
        const ng = gB[u] + nc[i];
        if (ng < gB[v] - EPS) {
          if (gB[v] === INF) openB++;
          gB[v] = ng; pB[v] = u; HB.push(v, ng - pot(v), -ng); T.add(EV.OPEN_B, v);
          if (gF[v] < INF && gF[v] + ng < mu) { mu = gF[v] + ng; meet = v; }
        }
      }
    }
    if (openF + openB > peak) peak = openF + openB;
  }
  if (meet < 0) return fail(exp, peak);
  const path = walkParents(pF, meet, N);
  let v = pB[meet]; while (v !== -1) { path.push(v); v = pB[v]; }
  return { found: true, path, expanded: exp, peak, meet };
}

/* IDA* (and IDDFS when unit=true): f-bounded depth-first passes with an explicit stack.
   A per-pass transposition table (best g seen this pass) stops exponential re-expansion
   on grids, which are full of cycles. */
function idaCore(G, s, t, o, T, unit) {
  const N = G.N, ND = G.ND, MAXE = budgetOf(o);
  const h = unit ? () => 0 : (v) => G.h(v, t);
  const onPath = new Uint8Array(N), best = new Float64Array(N);
  let cap = 256;
  let stV = new Int32Array(cap), stG = new Float64Array(cap), stI = new Int32Array(cap), stN = new Int32Array(cap);
  let nbV = new Int32Array(cap * ND), nbC = new Float64Array(cap * ND);
  const nv = new Int32Array(ND), nc = new Float64Array(ND);
  let bound = h(s), exp = 0, peak = 1, iter = 0;
  for (;;) {
    iter++; T.add(EV.RESET, iter);
    best.fill(INF);
    let sp = 1, next = INF, found = false;
    stV[0] = s; stG[0] = 0; stI[0] = -1; onPath[s] = 1; best[s] = 0;
    while (sp > 0) {
      const d = sp - 1, u = stV[d];
      if (stI[d] === -1) {
        const f = stG[d] + h(u);
        if (f > bound + EPS) { if (f < next) next = f; onPath[u] = 0; sp--; continue; }
        if (u === t) { found = true; break; }
        T.add(EV.CLOSE, u); exp++;
        if (exp > MAXE) return fail(exp, peak, { aborted: true, iterations: iter });
        const n = G.nbr(u, nv, nc), base = d * ND;
        for (let i = 0; i < n; i++) { nbV[base + i] = nv[i]; nbC[base + i] = unit ? 1 : nc[i]; }
        stN[d] = n; stI[d] = 0;
      }
      if (stI[d] < stN[d]) {
        const k = d * ND + stI[d]++;
        const v = nbV[k], ng = stG[d] + nbC[k];
        if (onPath[v] || ng >= best[v] - EPS) continue;
        best[v] = ng;
        if (sp === cap) {
          cap *= 2;
          let a = new Int32Array(cap); a.set(stV); stV = a;
          let b = new Float64Array(cap); b.set(stG); stG = b;
          a = new Int32Array(cap); a.set(stI); stI = a;
          a = new Int32Array(cap); a.set(stN); stN = a;
          a = new Int32Array(cap * ND); a.set(nbV); nbV = a;
          b = new Float64Array(cap * ND); b.set(nbC); nbC = b;
        }
        stV[sp] = v; stG[sp] = ng; stI[sp] = -1; sp++; onPath[v] = 1;
        if (sp > peak) peak = sp;
      } else { onPath[u] = 0; sp--; }
    }
    if (found) return { found: true, path: Array.from(stV.subarray(0, sp)), expanded: exp, peak, iterations: iter };
    if (next === INF) return fail(exp, peak, { iterations: iter });
    bound = next;
  }
}

function spfa(G, s, t, o, T) {
  const N = G.N, MAXE = budgetOf(o);
  const dist = new Float64Array(N).fill(INF), parent = new Int32Array(N).fill(-1), inQ = new Uint8Array(N), q = new Int32Array(N + 1);
  const nv = new Int32Array(G.ND), nc = new Float64Array(G.ND);
  let qh = 0, qt = 0, qn = 0, exp = 0, peak = 1;
  dist[s] = 0; q[qt++] = s; qn = 1; inQ[s] = 1; T.add(EV.OPEN, s);
  while (qn > 0) {
    const u = q[qh]; qh = qh === N ? 0 : qh + 1; qn--; inQ[u] = 0;
    T.add(EV.CLOSE, u); exp++;
    if (exp > MAXE) return fail(exp, peak, { aborted: true });
    const n = G.nbr(u, nv, nc), du = dist[u];
    for (let i = 0; i < n; i++) {
      const v = nv[i], nd = du + nc[i];
      if (nd < dist[v] - EPS) {
        dist[v] = nd; parent[v] = u;
        if (!inQ[v]) { inQ[v] = 1; q[qt] = v; qt = qt === N ? 0 : qt + 1; qn++; T.add(EV.OPEN, v); }
      }
    }
    if (qn > peak) peak = qn;
  }
  if (dist[t] === INF) return fail(exp, peak);
  return { found: true, path: walkParents(parent, t, N), expanded: exp, peak };
}

/* ================================================================== HEURISTIC */
/* Fringe search (Björnsson et al. 2005): IDA*'s thresholds over a linked list that is kept between passes. */
function fringe(G, s, t, o, T) {
  const N = G.N, MAXE = budgetOf(o);
  const g = new Float64Array(N).fill(INF), parent = new Int32Array(N).fill(-1);
  const nx = new Int32Array(N).fill(-1), pv = new Int32Array(N).fill(-1), inL = new Uint8Array(N);
  const nv = new Int32Array(G.ND), nc = new Float64Array(G.ND);
  const h = (v) => G.h(v, t);
  let head = -1, len = 0;
  const remove = (v) => {
    const a = pv[v], b = nx[v];
    if (a !== -1) nx[a] = b; else head = b;
    if (b !== -1) pv[b] = a;
    pv[v] = nx[v] = -1; inL[v] = 0; len--;
  };
  const insertAfter = (u, v) => { const b = nx[u]; nx[u] = v; pv[v] = u; nx[v] = b; if (b !== -1) pv[b] = v; inL[v] = 1; len++; };
  g[s] = 0; head = s; inL[s] = 1; len = 1; T.add(EV.OPEN, s);
  let flimit = h(s), exp = 0, peak = 1, found = false, iter = 0;
  while (head !== -1 && !found) {
    iter++;
    let fmin = INF, node = head;
    while (node !== -1) {
      const f = g[node] + h(node);
      if (f > flimit + EPS) { if (f < fmin) fmin = f; node = nx[node]; continue; }
      if (node === t) { found = true; break; }
      T.add(EV.CLOSE, node); exp++;
      if (exp > MAXE) return fail(exp, peak, { aborted: true, iterations: iter });
      const n = G.nbr(node, nv, nc);
      for (let i = n - 1; i >= 0; i--) {
        const v = nv[i], gc = g[node] + nc[i];
        if (gc >= g[v] - EPS) continue;
        if (inL[v]) remove(v);
        insertAfter(node, v); g[v] = gc; parent[v] = node; T.add(EV.OPEN, v);
      }
      if (len > peak) peak = len;
      const nxt = nx[node]; remove(node); node = nxt;
    }
    if (found || fmin === INF) break;
    flimit = fmin;
  }
  if (!found) return fail(exp, peak, { iterations: iter });
  return { found: true, path: walkParents(parent, t, N), expanded: exp, peak, iterations: iter };
}

function beam(G, s, t, o, T) {
  const k = Math.max(1, (o && o.beamWidth) | 0 || 12);
  const N = G.N, seen = new Uint8Array(N), parent = new Int32Array(N).fill(-1);
  const nv = new Int32Array(G.ND), nc = new Float64Array(G.ND);
  const hv = new Float64Array(N);
  if (s === t) return { found: true, path: [s], expanded: 0, peak: 1 };
  let layer = [s]; seen[s] = 1; T.add(EV.OPEN, s);
  let exp = 0, peak = 1;
  while (layer.length) {
    const cand = [];
    for (const u of layer) {
      T.add(EV.CLOSE, u); exp++;
      const n = G.nbr(u, nv, nc);
      for (let i = 0; i < n; i++) {
        const v = nv[i]; if (seen[v]) continue;
        seen[v] = 1; parent[v] = u;
        if (v === t) { T.add(EV.OPEN, v); return { found: true, path: walkParents(parent, t, N), expanded: exp, peak }; }
        hv[v] = G.h(v, t); cand.push(v);
      }
    }
    cand.sort((a, b) => hv[a] - hv[b]);
    for (let i = k; i < cand.length; i++) T.add(EV.PRUNE, cand[i]);
    layer = cand.length > k ? cand.slice(0, k) : cand;
    for (const v of layer) T.add(EV.OPEN, v);
    if (layer.length > peak) peak = layer.length;
  }
  return fail(exp, peak, { note: 'The beam pruned every route to the goal.' });
}

/* ALT preprocessing: farthest-point landmarks + exact distances from/to each. */
function dijkstraAll(G, src, reverse) {
  const N = G.N, d = new Float64Array(N).fill(INF), done = new Uint8Array(N), heap = new Heap(1024);
  const nv = new Int32Array(G.ND), nc = new Float64Array(G.ND);
  d[src] = 0; heap.push(src, 0, 0);
  while (heap.n) {
    const u = heap.pop(); if (done[u]) continue; done[u] = 1;
    const n = reverse ? G.pred(u, nv, nc) : G.nbr(u, nv, nc), du = d[u];
    for (let i = 0; i < n; i++) { const v = nv[i], nd = du + nc[i]; if (nd < d[v] - EPS) { d[v] = nd; heap.push(v, nd, 0); } }
  }
  return d;
}
function altPrepare(grid, gopts, K, seed) {
  const t0 = now(), G = makeGraph(grid, gopts);
  const base = dijkstraAll(G, grid.start, false);
  const symmetric = !grid.hasTerrain();
  const L = [], from = [], to = [], minD = new Float64Array(G.N).fill(INF);
  let cand = -1, far = -1;
  for (let v = 0; v < G.N; v++) if (base[v] < INF && base[v] > far) { far = base[v]; cand = v; }
  for (let k = 0; k < (K || 8) && cand >= 0; k++) {
    L.push(cand);
    const df = dijkstraAll(G, cand, false);
    from.push(df); to.push(symmetric ? df : dijkstraAll(G, cand, true));
    let bestD = 0, bv = -1;
    for (let v = 0; v < G.N; v++) {
      if (base[v] === INF) continue;
      if (df[v] < minD[v]) minD[v] = df[v];
      if (minD[v] > bestD && minD[v] < INF) { bestD = minD[v]; bv = v; }
    }
    cand = bv;
  }
  return { L, from, to, ms: now() - t0 };
}
function altHeuristic(prep, G, t) {
  const K = prep.L.length, F = prep.from, To = prep.to;
  const ft = F.map((d) => d[t]), tt = To.map((d) => d[t]);
  return function (v) {
    let best = G.h(v, t);
    for (let k = 0; k < K; k++) {
      const a = F[k][v], b = ft[k];
      if (a < INF && b < INF && b - a > best) best = b - a;
      const c = To[k][v], e = tt[k];
      if (c < INF && e < INF && c - e > best) best = c - e;
    }
    return best;
  };
}

/* ================================================================== JUMP POINT SEARCH
   2D 8-way (no corner cutting), 2D 4-way and 3D 6-way. The 4/6-way variant orders axes
   (z before y before x): a scan along an axis also probes the lower axes at every step. */
function jps(G, s, t, o, T) {
  const N = G.N, W = G.W, H = G.H, D = G.D, wall = G.wall, X = G.X, Y = G.Y, Z = G.Z, MAXE = budgetOf(o);
  const climb = G.climb;
  const open3 = (x, y, z) => x >= 0 && y >= 0 && z >= 0 && x < W && y < H && z < D && !wall[(z * H + y) * W + x];
  const g = new Float64Array(N).fill(INF), parent = new Int32Array(N).fill(-1), closed = new Uint8Array(N), heap = new Heap(256);
  const h = (v) => G.h(v, t);
  const nv = new Int32Array(G.ND), nc = new Float64Array(G.ND), buf = new Int32Array(8);
  let scans = 0;

  function jump8(x, y, dx, dy) {
    for (;;) {
      if (!open3(x, y, 0)) return -1;
      const id = y * W + x; T.add(EV.SCAN, id); scans++;
      if (id === t) return id;
      if (dx !== 0 && dy !== 0) {
        if (jump8(x + dx, y, dx, 0) !== -1 || jump8(x, y + dy, 0, dy) !== -1) return id;
        if (!(open3(x + dx, y, 0) && open3(x, y + dy, 0))) return -1;
      } else if (dx !== 0) {
        if ((open3(x, y - 1, 0) && !open3(x - dx, y - 1, 0)) || (open3(x, y + 1, 0) && !open3(x - dx, y + 1, 0))) return id;
      } else {
        if ((open3(x - 1, y, 0) && !open3(x - 1, y - dy, 0)) || (open3(x + 1, y, 0) && !open3(x + 1, y - dy, 0))) return id;
      }
      x += dx; y += dy;
    }
  }
  function nbrs8(u) {
    const x = X[u], y = Y[u], p = parent[u]; let n = 0;
    if (p === -1) { const m = G.nbr(u, nv, nc); for (let i = 0; i < m; i++) buf[n++] = nv[i]; return n; }
    const dx = Math.sign(x - X[p]), dy = Math.sign(y - Y[p]);
    if (dx !== 0 && dy !== 0) {
      const a = open3(x, y + dy, 0), b = open3(x + dx, y, 0);
      if (a) buf[n++] = (y + dy) * W + x;
      if (b) buf[n++] = y * W + x + dx;
      if (a && b && open3(x + dx, y + dy, 0)) buf[n++] = (y + dy) * W + x + dx;
    } else if (dx !== 0) {
      const f = open3(x + dx, y, 0), up = open3(x, y + 1, 0), dn = open3(x, y - 1, 0);
      if (f) {
        buf[n++] = y * W + x + dx;
        if (up && open3(x + dx, y + 1, 0)) buf[n++] = (y + 1) * W + x + dx;
        if (dn && open3(x + dx, y - 1, 0)) buf[n++] = (y - 1) * W + x + dx;
      }
      if (up) buf[n++] = (y + 1) * W + x;
      if (dn) buf[n++] = (y - 1) * W + x;
    } else {
      const f = open3(x, y + dy, 0), rt = open3(x + 1, y, 0), lt = open3(x - 1, y, 0);
      if (f) {
        buf[n++] = (y + dy) * W + x;
        if (rt && open3(x + 1, y + dy, 0)) buf[n++] = (y + dy) * W + x + 1;
        if (lt && open3(x - 1, y + dy, 0)) buf[n++] = (y + dy) * W + x - 1;
      }
      if (rt) buf[n++] = y * W + x + 1;
      if (lt) buf[n++] = y * W + x - 1;
    }
    return n;
  }
  // axis-ordered straight jumps (2D 4-way when D == 1, 3D 6-way otherwise); ax 0=x 1=y 2=z
  function jumpA(x, y, z, ax, sg) {
    for (;;) {
      if (!open3(x, y, z)) return -1;
      const id = (z * H + y) * W + x; T.add(EV.SCAN, id); scans++;
      if (id === t) return id;
      const px = ax === 0 ? x - sg : x, py = ax === 1 ? y - sg : y, pz = ax === 2 ? z - sg : z;
      if (ax !== 0 && ((open3(x + 1, y, z) && !open3(px + 1, py, pz)) || (open3(x - 1, y, z) && !open3(px - 1, py, pz)))) return id;
      if (ax !== 1 && ((open3(x, y + 1, z) && !open3(px, py + 1, pz)) || (open3(x, y - 1, z) && !open3(px, py - 1, pz)))) return id;
      if (ax !== 2 && D > 1 && ((open3(x, y, z + 1) && !open3(px, py, pz + 1)) || (open3(x, y, z - 1) && !open3(px, py, pz - 1)))) return id;
      if (ax >= 1 && (jumpA(x + 1, y, z, 0, 1) !== -1 || jumpA(x - 1, y, z, 0, -1) !== -1)) return id;
      if (ax === 2 && (jumpA(x, y + 1, z, 1, 1) !== -1 || jumpA(x, y - 1, z, 1, -1) !== -1)) return id;
      if (ax === 0) x += sg; else if (ax === 1) y += sg; else z += sg;
    }
  }
  function nbrsA(u) {
    const p = parent[u]; let n = 0;
    const m = G.nbr(u, nv, nc);
    if (p === -1) { for (let i = 0; i < m; i++) buf[n++] = nv[i]; return n; }
    const bx = Math.sign(X[u] - X[p]), by = Math.sign(Y[u] - Y[p]), bz = Math.sign(Z[u] - Z[p]);
    for (let i = 0; i < m; i++) {
      const v = nv[i], ex = X[v] - X[u], ey = Y[v] - Y[u], ez = Z[v] - Z[u];
      if (ex === -bx && ey === -by && ez === -bz) continue; // never straight back
      buf[n++] = v;
    }
    return n;
  }
  const lineDist = (a, b) => {
    const ax = Math.abs(X[a] - X[b]), ay = Math.abs(Y[a] - Y[b]), az = Math.abs(Z[a] - Z[b]);
    if (ax && ay) return ax * SQRT2;
    return ax + ay + az * climb;
  };
  const eight = G.diag && D === 1;
  g[s] = 0; heap.push(s, h(s), 0); T.add(EV.OPEN, s);
  let exp = 0, open = 1, peak = 1;
  while (heap.n) {
    const u = heap.pop(); if (closed[u]) continue;
    closed[u] = 1; open--; T.add(EV.CLOSE, u); exp++;
    if (u === t) {
      const jp = walkParents(parent, t, N);
      return { found: true, path: expandLine(G, jp), jumpPoints: jp, expanded: exp, peak, scans };
    }
    if (exp > MAXE) return fail(exp, peak, { aborted: true });
    const n = eight ? nbrs8(u) : nbrsA(u);
    for (let i = 0; i < n; i++) {
      const v = buf[i];
      const dx = Math.sign(X[v] - X[u]), dy = Math.sign(Y[v] - Y[u]), dz = Math.sign(Z[v] - Z[u]);
      const j = eight ? jump8(X[v], Y[v], dx, dy) : jumpA(X[v], Y[v], Z[v], dx ? 0 : dy ? 1 : 2, dx || dy || dz);
      if (j === -1 || closed[j]) continue;
      const ng = g[u] + lineDist(u, j);
      if (ng < g[j] - EPS) {
        if (g[j] === INF && ++open > peak) peak = open;
        g[j] = ng; parent[j] = u; heap.push(j, ng + h(j), -ng); T.add(EV.OPEN, j);
      }
    }
  }
  return fail(exp, peak, { scans });
}
function expandLine(G, pts) {
  if (!pts.length) return [];
  const out = [pts[0]];
  for (let i = 1; i < pts.length; i++) {
    const a = pts[i - 1], b = pts[i];
    let x = G.X[a], y = G.Y[a], z = G.Z[a];
    const bx = G.X[b], by = G.Y[b], bz = G.Z[b];
    const sx = Math.sign(bx - x), sy = Math.sign(by - y), sz = Math.sign(bz - z);
    let guard = 0;
    while ((x !== bx || y !== by || z !== bz) && guard++ < G.N) { x += sx; y += sy; z += sz; out.push((z * G.H + y) * G.W + x); }
  }
  return out;
}

/* ================================================================== ANY-ANGLE
   Line of sight between cell centres, conservative: passing exactly through a corner or
   edge requires every cell that touches it to be free (same rule as diagonal moves). */
function lineOfSight(G, a, b) {
  const W = G.W, H = G.H, wall = G.wall;
  let x = G.X[a], y = G.Y[a], z = G.Z[a];
  const x1 = G.X[b], y1 = G.Y[b], z1 = G.Z[b];
  const nx = Math.abs(x1 - x), ny = Math.abs(y1 - y), nz = Math.abs(z1 - z);
  const sx = Math.sign(x1 - x), sy = Math.sign(y1 - y), sz = Math.sign(z1 - z);
  const bl = (X, Y, Z) => wall[(Z * H + Y) * W + X] !== 0;
  let ix = 0, iy = 0, iz = 0;
  while (ix < nx || iy < ny || iz < nz) {
    const tx = ix < nx ? (2 * ix + 1) / (2 * nx) : INF;
    const ty = iy < ny ? (2 * iy + 1) / (2 * ny) : INF;
    const tz = iz < nz ? (2 * iz + 1) / (2 * nz) : INF;
    const tm = Math.min(tx, ty, tz);
    const mx = tx === tm, my = ty === tm, mz = tz === tm;
    if (mx + my + mz > 1) {
      if (mx && bl(x + sx, y, z)) return false;
      if (my && bl(x, y + sy, z)) return false;
      if (mz && bl(x, y, z + sz)) return false;
      if (mx && my && mz && (bl(x + sx, y + sy, z) || bl(x + sx, y, z + sz) || bl(x, y + sy, z + sz))) return false;
    }
    if (mx) { x += sx; ix++; }
    if (my) { y += sy; iy++; }
    if (mz) { z += sz; iz++; }
    if (bl(x, y, z)) return false;
  }
  return true;
}
function thetaStar(G, s, t, o, T, lazy) {
  const N = G.N, X = G.X, Y = G.Y, Z = G.Z, MAXE = budgetOf(o);
  const g = new Float64Array(N).fill(INF), parent = new Int32Array(N).fill(-1), closed = new Uint8Array(N), heap = new Heap(1024);
  const nv = new Int32Array(G.ND), nc = new Float64Array(G.ND);
  const dist = (a, b) => { const dx = X[a] - X[b], dy = Y[a] - Y[b], dz = Z[a] - Z[b]; return Math.sqrt(dx * dx + dy * dy + dz * dz); };
  const h = (v) => dist(v, t);
  g[s] = 0; parent[s] = s; heap.push(s, h(s), 0); T.add(EV.OPEN, s);
  let exp = 0, open = 1, peak = 1, los = 0, done = false;
  while (heap.n) {
    const u = heap.pop(); if (closed[u]) continue;
    if (lazy && parent[u] !== u) {
      los++;
      if (!lineOfSight(G, parent[u], u)) {
        let bestG = INF, bp = -1; const n = G.nbr(u, nv, nc);
        for (let i = 0; i < n; i++) { const v = nv[i]; if (closed[v]) { const c = g[v] + dist(v, u); if (c < bestG) { bestG = c; bp = v; } } }
        g[u] = bestG; parent[u] = bp;
      }
    }
    closed[u] = 1; open--; T.add(EV.CLOSE, u); exp++;
    if (u === t) { done = true; break; }
    if (exp > MAXE) return fail(exp, peak, { aborted: true });
    const n = G.nbr(u, nv, nc), pu = parent[u];
    for (let i = 0; i < n; i++) {
      const v = nv[i]; if (closed[v]) continue;
      let ng, np;
      if (lazy) { ng = g[pu] + dist(pu, v); np = pu; }
      else if (pu !== u && (los++, lineOfSight(G, pu, v))) { ng = g[pu] + dist(pu, v); np = pu; }
      else { ng = g[u] + dist(u, v); np = u; }
      if (ng < g[v] - EPS) {
        if (g[v] === INF && ++open > peak) peak = open;
        g[v] = ng; parent[v] = np; heap.push(v, ng + h(v), -ng); T.add(EV.OPEN, v);
      }
    }
  }
  if (!done) return fail(exp, peak, { losChecks: los });
  const pts = []; let v = t, guard = 0;
  while (guard++ <= N) { pts.push(v); if (v === s) break; v = parent[v]; }
  pts.reverse();
  return { found: true, path: pts, anyAngle: true, expanded: exp, peak, losChecks: los };
}

/* ================================================================== D* LITE (Koenig & Likhachev 2002, optimised version)
   Searches backwards from the goal; g/rhs survive between plans, so after the map
   changes only the affected part of the search is repaired. */
class DStarLite {
  constructor(G, s, t, T) {
    this.G = G; this.s = s; this.t = t; this.last = s; this.T = T || NOTRACE;
    const N = G.N;
    this.g = new Float64Array(N).fill(INF); this.rhs = new Float64Array(N).fill(INF);
    this.U = new IHeap(N); this.km = 0;
    this.nv = new Int32Array(G.ND); this.nc = new Float64Array(G.ND);
    this.nv2 = new Int32Array(G.ND); this.nc2 = new Float64Array(G.ND);
    this.expanded = 0; this.peak = 1;
    this.rhs[t] = 0; this.U.insert(t, G.h(s, t), 0); this.T.add(EV.OPEN_B, t);
  }
  updateVertex(u) {
    const g = this.g, rhs = this.rhs, U = this.U;
    if (g[u] !== rhs[u]) {
      const m = Math.min(g[u], rhs[u]), k1 = m + this.G.h(this.s, u) + this.km;
      if (U.has(u)) U.update(u, k1, m);
      else { U.insert(u, k1, m); this.T.add(EV.OPEN_B, u); if (U.n > this.peak) this.peak = U.n; }
    } else if (U.has(u)) U.remove(u);
  }
  minSucc(v) {
    if (this.G.wall[v]) return INF;
    const n = this.G.nbr(v, this.nv2, this.nc2); let m = INF;
    for (let i = 0; i < n; i++) { const c = this.nc2[i] + this.g[this.nv2[i]]; if (c < m) m = c; }
    return m;
  }
  computeShortestPath(maxE) {
    const U = this.U, g = this.g, rhs = this.rhs, G = this.G, t = this.t, nv = this.nv, nc = this.nc;
    const MAXE = maxE || 5000000; let local = 0;
    while (U.n > 0) {
      const s = this.s;
      const u = U.v[0], ka = U.a[0], kb = U.b[0];
      const ms = Math.min(g[s], rhs[s]), sa = ms + this.km, sb = ms;
      const lessStart = ka < sa - EPS || (Math.abs(ka - sa) <= EPS && kb < sb - EPS);
      if (!lessStart && !(rhs[s] > g[s])) break;
      const mu = Math.min(g[u], rhs[u]), na = mu + G.h(s, u) + this.km, nb = mu;
      if (ka < na - EPS || (Math.abs(ka - na) <= EPS && kb < nb - EPS)) { U.update(u, na, nb); continue; }
      this.expanded++; this.T.add(EV.CLOSE_B, u);
      if (++local > MAXE) return false;
      if (g[u] > rhs[u]) {
        g[u] = rhs[u]; U.remove(u);
        const n = G.pred(u, nv, nc);
        for (let i = 0; i < n; i++) {
          const p = nv[i];
          if (p !== t) { const c = nc[i] + g[u]; if (c < rhs[p]) rhs[p] = c; }
          this.updateVertex(p);
        }
      } else {
        const gold = g[u]; g[u] = INF;
        const n = G.pred(u, nv, nc);
        for (let i = 0; i < n; i++) {
          const p = nv[i];
          if (p !== t && Math.abs(rhs[p] - (nc[i] + gold)) <= EPS) rhs[p] = this.minSucc(p);
          this.updateVertex(p);
        }
        this.updateVertex(u);
      }
    }
    return true;
  }
  updateCells(list) {
    const G = this.G, W = G.W, H = G.H, D = G.D, X = G.X, Y = G.Y, Z = G.Z;
    const aff = new Set();
    for (const w of list) {
      const x = X[w], y = Y[w], z = Z[w];
      if (D === 1) {
        for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
          const ax = x + dx, ay = y + dy; if (ax >= 0 && ay >= 0 && ax < W && ay < H) aff.add(ay * W + ax);
        }
      } else {
        aff.add(w);
        if (x > 0) aff.add(w - 1); if (x < W - 1) aff.add(w + 1);
        if (y > 0) aff.add(w - W); if (y < H - 1) aff.add(w + W);
        if (z > 0) aff.add(w - W * H); if (z < D - 1) aff.add(w + W * H);
      }
    }
    for (const v of aff) { if (v !== this.t) this.rhs[v] = this.minSucc(v); this.updateVertex(v); }
  }
  bestSucc(u) {
    const n = this.G.nbr(u, this.nv2, this.nc2); let m = INF, b = -1;
    for (let i = 0; i < n; i++) { const c = this.nc2[i] + this.g[this.nv2[i]]; if (c < m - EPS) { m = c; b = this.nv2[i]; } }
    return b;
  }
  extractPath(from, maxLen) {
    const p = [from]; let u = from, guard = 0;
    while (u !== this.t && guard++ < maxLen) { const v = this.bestSucc(u); if (v < 0) return null; p.push(v); u = v; }
    return u === this.t ? p : null;
  }
}
function dstarlite(G, s, t, o, T) {
  const d = new DStarLite(G, s, t, T);
  const ok = d.computeShortestPath(budgetOf(o));
  if (!ok) return fail(d.expanded, d.peak, { aborted: true });
  if (d.rhs[s] === INF) return fail(d.expanded, d.peak);
  const path = d.extractPath(s, G.N);
  if (!path) return fail(d.expanded, d.peak);
  return { found: true, path, expanded: d.expanded, peak: d.peak };
}

/* Partially-known world: the robot only sees walls within `radius`, assumes the rest is
   open, and replans with D* Lite. A* from scratch runs alongside for comparison. */
class ReplanSim {
  constructor(truth, opts) {
    opts = opts || {};
    this.truth = truth; this.opts = opts;
    const k = new Grid(truth.W, truth.H, truth.D);
    k.cost.set(truth.cost); k.start = truth.start; k.goal = truth.goal;
    this.known = k;
    this.seen = new Uint8Array(truth.N);
    this.G = makeGraph(k, { diag: opts.diag, climb: opts.climb, metric: opts.metric });
    this.R = Math.max(1, (opts.radius | 0) || 2);
    this.pos = truth.start; this.goal = truth.goal; this.trail = [this.pos];
    this.mark = new Uint16Array(truth.N); this.round = 1;
    const self = this;
    this.dT = { add(type, v) { if (type === EV.CLOSE_B) self.mark[v] = self.round; } };
    this.sense();
    this.dsl = new DStarLite(this.G, this.pos, this.goal, this.dT);
    this.dsl.computeShortestPath(opts.maxExpand || 5000000);
    this.expD = this.dsl.expanded;
    this.lastD = this.dsl.expanded;
    const a = bestFirst(this.G, this.pos, this.goal, {}, NOTRACE, 'astar');
    this.expA = a.expanded; this.lastA = a.expanded;
    this.replans = 1; this.steps = 0; this.walked = 0;
    this.status = this.dsl.rhs[this.pos] === INF ? 'blocked' : 'ready';
  }
  sense() {
    const tr = this.truth, kn = this.known, R = this.R, W = tr.W, H = tr.H, D = tr.D;
    const x0 = tr.X[this.pos], y0 = tr.Y[this.pos], z0 = tr.Z[this.pos];
    const changed = [];
    for (let z = Math.max(0, z0 - R); z <= Math.min(D - 1, z0 + R); z++)
      for (let y = Math.max(0, y0 - R); y <= Math.min(H - 1, y0 + R); y++)
        for (let x = Math.max(0, x0 - R); x <= Math.min(W - 1, x0 + R); x++) {
          const i = (z * H + y) * W + x;
          this.seen[i] = 1;
          if (kn.wall[i] !== tr.wall[i] || kn.cost[i] !== tr.cost[i]) { kn.wall[i] = tr.wall[i]; kn.cost[i] = tr.cost[i]; changed.push(i); }
        }
    return changed;
  }
  step() {
    if (this.pos === this.goal) return (this.status = 'done');
    const d = this.dsl;
    if (d.rhs[this.pos] === INF) return (this.status = 'blocked');
    const nxt = d.bestSucc(this.pos);
    if (nxt < 0) return (this.status = 'blocked');
    const u = this.pos;
    this.walked += stepLen(this.truth, u, nxt, this.G.climb) * this.truth.cost[nxt];
    this.pos = nxt; this.trail.push(nxt); d.s = nxt; this.steps++;
    const ch = this.sense();
    if (ch.length) {
      d.km += this.G.h(d.last, nxt); d.last = nxt;
      this.round++;
      const e0 = d.expanded;
      d.updateCells(ch);
      d.computeShortestPath(this.opts.maxExpand || 5000000);
      this.lastD = d.expanded - e0; this.expD += this.lastD;
      const a = bestFirst(this.G, this.pos, this.goal, {}, NOTRACE, 'astar');
      this.lastA = a.expanded; this.expA += a.expanded;
      this.replans++;
    }
    if (this.pos === this.goal) return (this.status = 'done');
    return (this.status = d.rhs[this.pos] === INF ? 'blocked' : 'moving');
  }
  plan() { return this.dsl.rhs[this.pos] === INF ? null : this.dsl.extractPath(this.pos, this.truth.N); }
}

/* ================================================================== MAZE SOLVERS (agents) */
function wallFollower(G, s, t, o, T) {
  const W = G.W, H = G.H, wall = G.wall, N = G.N;
  if (G.D > 1) return fail(0, 0, { note: 'Wall following needs a flat maze.' });
  const DX = [0, 1, 0, -1], DY = [-1, 0, 1, 0];
  const left = !(o && o.hand === 'right');
  const open = (x, y) => x >= 0 && y >= 0 && x < W && y < H && !wall[y * W + x];
  let x = G.X[s], y = G.Y[s], d = 1;
  const seen = new Uint8Array(N * 4), visits = new Uint16Array(N);
  const trail = [s]; visits[s] = 1; T.add(EV.WALK, s);
  const cap = (o && o.maxWalk) || Math.max(20000, N * 8);
  let steps = 0;
  for (;;) {
    const u = y * W + x;
    if (u === t) break;
    const st = u * 4 + d;
    if (seen[st]) return fail(steps, 1, { walked: steps, note: 'Walked in a circle around an island: the start or goal is not on a wall connected to the other.' });
    seen[st] = 1;
    const order = left ? [(d + 3) & 3, d, (d + 1) & 3, (d + 2) & 3] : [(d + 1) & 3, d, (d + 3) & 3, (d + 2) & 3];
    let moved = false;
    for (const nd of order) if (open(x + DX[nd], y + DY[nd])) { d = nd; x += DX[nd]; y += DY[nd]; moved = true; break; }
    if (!moved) return fail(steps, 1, { note: 'Boxed in.' });
    const v = y * W + x; steps++;
    if (visits[v]) { T.add(EV.BACK, v); T.add(EV.AGENT, v); } else T.add(EV.WALK, v);
    if (visits[v] < 65535) visits[v]++;
    trail.push(v);
    if (steps > cap) return fail(steps, 1, { aborted: true, walked: steps });
  }
  return { found: true, path: loopErase(trail, N), expanded: steps, peak: 1, walked: steps };
}

function tremaux(G, s, t, o, T) {
  const N = G.N, vis = new Uint8Array(N), marks = new Map();
  const nv = new Int32Array(G.ND), nc = new Float64Array(G.ND);
  const ek = (a, b) => (a < b ? a * N + b : b * N + a);
  const stack = [s]; vis[s] = 1; T.add(EV.WALK, s);
  let cur = s, steps = 0, exp = 0, peak = 1;
  const cap = (o && o.maxWalk) || Math.max(20000, N * 6);
  while (cur !== t) {
    const n = G.nbr(cur, nv, nc);
    let nxt = -1;
    for (let i = 0; i < n; i++) {
      const v = nv[i], k = ek(cur, v);
      if (marks.get(k)) continue;
      if (!vis[v]) { nxt = v; break; }
      marks.set(k, 2); // new passage into a marked junction: turn back, passage is dead
    }
    if (nxt !== -1) {
      marks.set(ek(cur, nxt), 1); vis[nxt] = 1; stack.push(nxt); cur = nxt; steps++; exp++; T.add(EV.WALK, nxt);
      if (stack.length > peak) peak = stack.length;
    } else {
      if (stack.length <= 1) return fail(exp, peak, { walked: steps });
      stack.pop(); const prev = stack[stack.length - 1];
      marks.set(ek(cur, prev), 2); T.add(EV.BACK, cur); cur = prev; steps++; T.add(EV.AGENT, cur);
    }
    if (steps > cap) return fail(exp, peak, { aborted: true, walked: steps });
  }
  return { found: true, path: stack.slice(), expanded: exp, peak, walked: steps };
}

function deadEnd(G, s, t, o, T) {
  const N = G.N, deg = new Uint8Array(N), filled = new Uint8Array(N), q = new Int32Array(N);
  const nv = new Int32Array(G.ND), nc = new Float64Array(G.ND);
  let qh = 0, qt = 0;
  for (let u = 0; u < N; u++) {
    if (G.wall[u]) continue;
    deg[u] = G.nbr(u, nv, nc);
    if (deg[u] <= 1 && u !== s && u !== t) q[qt++] = u;
  }
  let fills = 0;
  while (qh < qt) {
    const u = q[qh++]; if (filled[u]) continue;
    filled[u] = 1; fills++; T.add(EV.FILL, u);
    const n = G.nbr(u, nv, nc);
    for (let i = 0; i < n; i++) {
      const v = nv[i]; if (filled[v]) continue;
      if (--deg[v] === 1 && v !== s && v !== t) q[qt++] = v;
    }
  }
  // what is left holds every simple route; finish with Dijkstra on it
  const g = new Float64Array(N).fill(INF), parent = new Int32Array(N).fill(-1), closed = new Uint8Array(N), heap = new Heap(256);
  g[s] = 0; heap.push(s, 0, 0); T.add(EV.OPEN, s);
  let exp = 0, open = 1, peak = 1;
  while (heap.n) {
    const u = heap.pop(); if (closed[u]) continue;
    closed[u] = 1; open--; T.add(EV.CLOSE, u); exp++;
    if (u === t) return { found: true, path: walkParents(parent, t, N), expanded: fills + exp, peak, filled: fills };
    const n = G.nbr(u, nv, nc);
    for (let i = 0; i < n; i++) {
      const v = nv[i]; if (closed[v] || filled[v]) continue;
      const ng = g[u] + nc[i];
      if (ng < g[v] - EPS) { if (g[v] === INF && ++open > peak) peak = open; g[v] = ng; parent[v] = u; heap.push(v, ng, -ng); T.add(EV.OPEN, v); }
    }
  }
  return fail(fills + exp, peak, { filled: fills });
}

function randomMouse(G, s, t, o, T) {
  const N = G.N, r = rng(((o && o.seed) || 1) * 7919 + 13);
  const nv = new Int32Array(G.ND), nc = new Float64Array(G.ND), tmp = new Int32Array(G.ND);
  const visits = new Uint16Array(N);
  const cap = (o && o.maxWalk) || Math.min(600000, Math.max(50000, N * 40));
  let cur = s, prev = -1, steps = 0;
  const trail = [s]; visits[s] = 1; T.add(EV.WALK, s);
  while (cur !== t) {
    const n = G.nbr(cur, nv, nc);
    if (n === 0) return fail(steps, 1, { note: 'Boxed in.' });
    let m = 0; for (let i = 0; i < n; i++) if (nv[i] !== prev) tmp[m++] = nv[i];
    const nxt = m ? tmp[rint(r, m)] : prev;
    prev = cur; cur = nxt; steps++;
    if (visits[cur]) { T.add(EV.BACK, cur); T.add(EV.AGENT, cur); } else T.add(EV.WALK, cur);
    if (visits[cur] < 65535) visits[cur]++;
    trail.push(cur);
    if (steps > cap) return fail(steps, 1, { aborted: true, walked: steps, note: 'Still wandering after ' + cap.toLocaleString('en-US') + ' steps.' });
  }
  return { found: true, path: loopErase(trail, N), expanded: steps, peak: 1, walked: steps };
}

/* ================================================================== registry */
const ALGOS = [
  { id: 'bfs', name: 'Breadth-first search', short: 'BFS', group: 'Uninformed', opt: 'steps', mem: 'O(V)', time: 'O(V + E)', fn: bfs },
  { id: 'dfs', name: 'Depth-first search', short: 'DFS', group: 'Uninformed', opt: 'no', mem: 'O(V)', time: 'O(V + E)', fn: dfs },
  { id: 'bibfs', name: 'Bidirectional BFS', short: 'Bi-BFS', group: 'Uninformed', opt: 'steps', mem: 'O(V)', time: 'O(b^(d/2))', fn: bibfs },
  { id: 'dijkstra', name: "Dijkstra's algorithm", short: 'Dijkstra', group: 'Uninformed', opt: 'yes', mem: 'O(V)', time: 'O((V + E) log V)', fn: (G, s, t, o, T) => bestFirst(G, s, t, o, T, 'dijkstra') },
  { id: 'bidijkstra', name: 'Bidirectional Dijkstra', short: 'Bi-Dijkstra', group: 'Uninformed', opt: 'yes', mem: 'O(V)', time: 'O((V + E) log V)', fn: (G, s, t, o, T) => biSearch(G, s, t, o, T, false) },
  { id: 'iddfs', name: 'Iterative deepening DFS', short: 'IDDFS', group: 'Uninformed', opt: 'steps', mem: 'O(d)', time: 'O(b^d)', slow: true, fn: (G, s, t, o, T) => idaCore(G, s, t, o, T, true) },
  { id: 'spfa', name: 'Bellman–Ford (SPFA queue)', short: 'Bellman–Ford', group: 'Uninformed', opt: 'yes', mem: 'O(V)', time: 'O(V·E) worst', slow: true, fn: spfa },
  { id: 'greedy', name: 'Greedy best-first', short: 'Greedy', group: 'Heuristic', opt: 'no', mem: 'O(V)', time: 'O(E log V)', needs: ['h'], fn: (G, s, t, o, T) => bestFirst(G, s, t, o, T, 'greedy') },
  { id: 'astar', name: 'A*', short: 'A*', group: 'Heuristic', opt: 'yes', mem: 'O(V)', time: 'O(E log V)', needs: ['h'], fn: (G, s, t, o, T) => bestFirst(G, s, t, o, T, 'astar') },
  { id: 'wastar', name: 'Weighted A*', short: 'Weighted A*', group: 'Heuristic', opt: 'bounded', mem: 'O(V)', time: 'O(E log V)', needs: ['h', 'w'], fn: (G, s, t, o, T) => bestFirst(G, s, t, o, T, 'wastar') },
  { id: 'biastar', name: 'Bidirectional A*', short: 'Bi-A*', group: 'Heuristic', opt: 'yes', mem: 'O(V)', time: 'O(E log V)', needs: ['h'], fn: (G, s, t, o, T) => biSearch(G, s, t, o, T, true) },
  { id: 'idastar', name: 'IDA* (iterative deepening A*)', short: 'IDA*', group: 'Heuristic', opt: 'yes', mem: 'O(d)', time: 'O(b^d)', slow: true, needs: ['h'], fn: (G, s, t, o, T) => idaCore(G, s, t, o, T, false) },
  { id: 'fringe', name: 'Fringe search', short: 'Fringe', group: 'Heuristic', opt: 'yes', mem: 'O(V)', time: 'O(b^d)', needs: ['h'], fn: fringe },
  { id: 'beam', name: 'Beam search', short: 'Beam', group: 'Heuristic', opt: 'no', complete: false, mem: 'O(k)', time: 'O(k·d)', needs: ['h', 'beam'], fn: beam },
  { id: 'alt', name: 'ALT (A* + landmarks)', short: 'ALT', group: 'Speed-ups', opt: 'yes', mem: 'O(kV)', time: 'O(E log V)', needs: ['h', 'lm'], fn: null },
  { id: 'jps', name: 'Jump point search', short: 'JPS', group: 'Speed-ups', opt: 'uniform', mem: 'O(V)', time: 'O(E log V)', needs: ['h'], uniform: true, fn: jps },
  { id: 'theta', name: 'Theta* (any-angle)', short: 'Theta*', group: 'Any-angle', opt: 'anyangle', mem: 'O(V)', time: 'O(E log V)', uniform: true, fn: (G, s, t, o, T) => thetaStar(G, s, t, o, T, false) },
  { id: 'lazytheta', name: 'Lazy Theta*', short: 'Lazy Theta*', group: 'Any-angle', opt: 'anyangle', mem: 'O(V)', time: 'O(E log V)', uniform: true, fn: (G, s, t, o, T) => thetaStar(G, s, t, o, T, true) },
  { id: 'dstarlite', name: 'D* Lite', short: 'D* Lite', group: 'Incremental', opt: 'yes', mem: 'O(V)', time: 'O(E log V)', fn: dstarlite },
  { id: 'wall', name: 'Wall follower', short: 'Wall follower', group: 'Maze solvers', opt: 'no', mem: 'O(1)', time: 'O(V)', only2D: true, needs: ['hand'], fn: wallFollower },
  { id: 'tremaux', name: "Trémaux's algorithm", short: 'Trémaux', group: 'Maze solvers', opt: 'no', mem: 'O(E)', time: 'O(E)', fn: tremaux },
  { id: 'deadend', name: 'Dead-end filling', short: 'Dead-end fill', group: 'Maze solvers', opt: 'yes', mem: 'O(V)', time: 'O(V)', fn: deadEnd },
  { id: 'mouse', name: 'Random mouse', short: 'Random mouse', group: 'Maze solvers', opt: 'no', mem: 'O(1)', time: 'unbounded', slow: true, fn: randomMouse },
];
const ALGO = {}; for (const a of ALGOS) ALGO[a.id] = a;

function stepLen(grid, u, v, climb) {
  if (grid.Z[u] !== grid.Z[v]) return climb || 1;
  return (grid.X[u] !== grid.X[v] && grid.Y[u] !== grid.Y[v]) ? SQRT2 : 1;
}
function trueCost(grid, path, climb) {
  let c = 0;
  for (let i = 1; i < path.length; i++) c += stepLen(grid, path[i - 1], path[i], climb) * grid.cost[path[i]];
  return c;
}
function euclidLength(grid, pts) {
  let c = 0;
  for (let i = 1; i < pts.length; i++) {
    const a = pts[i - 1], b = pts[i];
    const dx = grid.X[a] - grid.X[b], dy = grid.Y[a] - grid.Y[b], dz = grid.Z[a] - grid.Z[b];
    c += Math.sqrt(dx * dx + dy * dy + dz * dz);
  }
  return c;
}

/* run one algorithm on a grid. opts: diag, climb, metric, weight, beamWidth, hand, landmarks(prep), seed, maxExpand */
function run(id, grid, opts, trace) {
  const A = ALGO[id];
  opts = opts || {};
  const G = makeGraph(grid, { diag: opts.diag, climb: opts.climb, metric: opts.metric, uniform: !!A.uniform });
  const T = trace || NOTRACE;
  const s = grid.start, t = grid.goal;
  const t0 = now();
  let res;
  if (id === 'alt') {
    const prep = opts.landmarks;
    const h = prep && prep.L.length ? altHeuristic(prep, G, t) : (v) => G.h(v, t);
    res = bestFirst(G, s, t, opts, T, 'astar', h);
    res.landmarks = prep ? prep.L : [];
    res.prepMs = prep ? prep.ms : 0;
  } else res = A.fn(G, s, t, opts, T);
  res.ms = now() - t0;
  res.id = id;
  if (res.found) {
    res.cost = res.anyAngle ? euclidLength(grid, res.path) : trueCost(grid, res.path, G.climb);
    res.steps = res.anyAngle ? res.path.length - 1 : res.path.length - 1;
  } else { res.cost = INF; res.steps = 0; }
  res.admissible = G.admissible;
  return res;
}

/* exact optimum for the current movement rules (Dijkstra on true costs) */
function optimum(grid, opts) {
  const G = makeGraph(grid, { diag: opts.diag, climb: opts.climb, metric: 'zero' });
  const r = bestFirst(G, grid.start, grid.goal, { maxExpand: 1e9 }, NOTRACE, 'dijkstra');
  return r.found ? trueCost(grid, r.path, G.climb) : INF;
}

/* ================================================================== MAZE GENERATORS
   Mazes live on a voxel lattice: cells at odd coordinates, walls between them at even ones.
   Every carve/close is recorded so the UI can animate the build. */
function lattice(cw, ch, cd) {
  const W = 2 * cw + 1, H = 2 * ch + 1, D = cd > 1 ? 2 * cd + 1 : 1;
  const grid = new Grid(W, H, D);
  grid.wall.fill(1);
  grid.cells = { cw, ch, cd };
  const NC = cw * ch * cd, ops = [];
  const cx = (c) => c % cw, cy = (c) => ((c / cw) | 0) % ch, cz = (c) => (c / (cw * ch)) | 0;
  const vz = (c) => (cd > 1 ? 2 * cz(c) + 1 : 0);
  const vox = (c) => grid.idx(2 * cx(c) + 1, 2 * cy(c) + 1, vz(c));
  const between = (a, b) => (vox(a) + vox(b)) >> 1; // midpoint of two odd-coordinate voxels on one axis
  function cnbrs(c, out) {
    const x = cx(c), y = cy(c), z = cz(c); let n = 0;
    if (y > 0) out[n++] = c - cw;
    if (x < cw - 1) out[n++] = c + 1;
    if (y < ch - 1) out[n++] = c + cw;
    if (x > 0) out[n++] = c - 1;
    if (cd > 1) { if (z < cd - 1) out[n++] = c + cw * ch; if (z > 0) out[n++] = c - cw * ch; }
    return n;
  }
  const open = (i) => { if (grid.wall[i]) { grid.wall[i] = 0; ops.push(i << 1); } };
  const close = (i) => { if (!grid.wall[i]) { grid.wall[i] = 1; ops.push((i << 1) | 1); } };
  const carve = (a, b) => { open(vox(a)); open(between(a, b)); open(vox(b)); };
  return { grid, NC, cw, ch, cd, cx, cy, cz, vox, between, cnbrs, open, close, carve, ops, init: null };
}

function genBacktracker(S, r) {
  const vis = new Uint8Array(S.NC), st = new Int32Array(S.NC), nb = new Int32Array(6), cand = new Int32Array(6);
  let sp = 0; const c0 = rint(r, S.NC); vis[c0] = 1; st[sp++] = c0; S.open(S.vox(c0));
  while (sp) {
    const c = st[sp - 1], n = S.cnbrs(c, nb); let m = 0;
    for (let i = 0; i < n; i++) if (!vis[nb[i]]) cand[m++] = nb[i];
    if (!m) { sp--; continue; }
    const d = cand[rint(r, m)]; vis[d] = 1; S.carve(c, d); st[sp++] = d;
  }
}
function genPrim(S, r) {
  const st = new Uint8Array(S.NC), fr = [], nb = new Int32Array(6), cand = new Int32Array(6);
  const add = (c) => { st[c] = 1; S.open(S.vox(c)); const n = S.cnbrs(c, nb); for (let i = 0; i < n; i++) if (!st[nb[i]]) { st[nb[i]] = 2; fr.push(nb[i]); } };
  add(rint(r, S.NC));
  while (fr.length) {
    const i = rint(r, fr.length), c = fr[i]; fr[i] = fr[fr.length - 1]; fr.pop();
    const n = S.cnbrs(c, nb); let m = 0;
    for (let j = 0; j < n; j++) if (st[nb[j]] === 1) cand[m++] = nb[j];
    S.carve(cand[rint(r, m)], c); add(c);
  }
}
function genKruskal(S, r) {
  const { cw, ch, cd, NC } = S, edges = [];
  for (let c = 0; c < NC; c++) {
    if (S.cx(c) < cw - 1) edges.push(c, c + 1);
    if (S.cy(c) < ch - 1) edges.push(c, c + cw);
    if (cd > 1 && S.cz(c) < cd - 1) edges.push(c, c + cw * ch);
  }
  const E = edges.length / 2, order = new Int32Array(E);
  for (let i = 0; i < E; i++) order[i] = i;
  shuffle(r, order);
  const par = new Int32Array(NC); for (let i = 0; i < NC; i++) par[i] = i;
  const find = (x) => { while (par[x] !== x) { par[x] = par[par[x]]; x = par[x]; } return x; };
  for (let k = 0; k < E; k++) {
    const e = order[k], a = edges[2 * e], b = edges[2 * e + 1];
    const ra = find(a), rb = find(b);
    if (ra !== rb) { par[ra] = rb; S.carve(a, b); }
  }
}
function genWilson(S, r) {
  const inT = new Uint8Array(S.NC), nxt = new Int32Array(S.NC), nb = new Int32Array(6);
  const first = rint(r, S.NC); inT[first] = 1; S.open(S.vox(first));
  const order = shuffle(r, Array.from({ length: S.NC }, (_, i) => i));
  for (const c0 of order) {
    if (inT[c0]) continue;
    let c = c0;
    while (!inT[c]) { const n = S.cnbrs(c, nb), d = nb[rint(r, n)]; nxt[c] = d; c = d; }
    c = c0;
    while (!inT[c]) { inT[c] = 1; S.carve(c, nxt[c]); c = nxt[c]; }
  }
}
function genAldous(S, r) {
  const vis = new Uint8Array(S.NC), nb = new Int32Array(6);
  let c = rint(r, S.NC); vis[c] = 1; S.open(S.vox(c));
  let rem = S.NC - 1, guard = 0;
  while (rem > 0 && guard++ < 40000000) {
    const n = S.cnbrs(c, nb), d = nb[rint(r, n)];
    if (!vis[d]) { vis[d] = 1; S.carve(c, d); rem--; }
    c = d;
  }
  if (rem > 0) huntRest(S, r, vis);
}
function huntRest(S, r, vis) { // attach any cell still outside the tree (safety net)
  const nb = new Int32Array(6);
  let changed = true;
  while (changed) {
    changed = false;
    for (let c = 0; c < S.NC; c++) {
      if (vis[c]) continue;
      const n = S.cnbrs(c, nb);
      for (let i = 0; i < n; i++) if (vis[nb[i]]) { S.carve(nb[i], c); vis[c] = 1; changed = true; break; }
    }
  }
}
function genHuntKill(S, r) {
  const vis = new Uint8Array(S.NC), nb = new Int32Array(6), cand = new Int32Array(6);
  let c = rint(r, S.NC); vis[c] = 1; S.open(S.vox(c));
  let scan = 0;
  for (;;) {
    let n = S.cnbrs(c, nb), m = 0;
    for (let i = 0; i < n; i++) if (!vis[nb[i]]) cand[m++] = nb[i];
    if (m) { const d = cand[rint(r, m)]; vis[d] = 1; S.carve(c, d); c = d; continue; }
    while (scan < S.NC && vis[scan]) scan++;
    let found = -1;
    for (let i = scan; i < S.NC && found < 0; i++) {
      if (vis[i]) continue;
      n = S.cnbrs(i, nb); m = 0;
      for (let j = 0; j < n; j++) if (vis[nb[j]]) cand[m++] = nb[j];
      if (m) { S.carve(cand[rint(r, m)], i); vis[i] = 1; found = i; }
    }
    if (found < 0) break;
    c = found;
  }
}
function genGrowingTree(S, r) {
  const vis = new Uint8Array(S.NC), nb = new Int32Array(6), cand = new Int32Array(6), list = [];
  const c0 = rint(r, S.NC); vis[c0] = 1; S.open(S.vox(c0)); list.push(c0);
  while (list.length) {
    const idx = r() < 0.5 ? list.length - 1 : rint(r, list.length);
    const c = list[idx], n = S.cnbrs(c, nb); let m = 0;
    for (let i = 0; i < n; i++) if (!vis[nb[i]]) cand[m++] = nb[i];
    if (!m) { list[idx] = list[list.length - 1]; list.pop(); continue; }
    const d = cand[rint(r, m)]; vis[d] = 1; S.carve(c, d); list.push(d);
  }
}
function genBinary(S, r) {
  const { cw, ch, cd, NC } = S, opts = new Int32Array(3);
  for (let c = 0; c < NC; c++) {
    S.open(S.vox(c));
    let m = 0;
    if (S.cy(c) > 0) opts[m++] = c - cw;
    if (S.cx(c) < cw - 1) opts[m++] = c + 1;
    if (cd > 1 && S.cz(c) < cd - 1) opts[m++] = c + cw * ch;
    if (m) S.carve(c, opts[rint(r, m)]);
  }
}
function genSidewinder(S, r) {
  const { cw, ch } = S;
  for (let y = 0; y < ch; y++) {
    let run = [];
    for (let x = 0; x < cw; x++) {
      const c = y * cw + x; S.open(S.vox(c)); run.push(c);
      const atEast = x === cw - 1, atNorth = y === 0;
      if (atEast || (!atNorth && r() < 0.5)) {
        if (!atNorth) { const m = run[rint(r, run.length)]; S.carve(m, m - cw); }
        run = [];
      } else S.carve(c, c + 1);
    }
  }
}
function genEller(S, r) {
  const { cw, ch } = S;
  let set = new Int32Array(cw), nextId = 1;
  for (let x = 0; x < cw; x++) set[x] = nextId++;
  for (let y = 0; y < ch; y++) {
    const last = y === ch - 1;
    for (let x = 0; x < cw; x++) S.open(S.vox(y * cw + x));
    for (let x = 0; x < cw - 1; x++) {
      if (set[x] !== set[x + 1] && (last || r() < 0.5)) {
        const old = set[x + 1], nw = set[x];
        for (let k = 0; k < cw; k++) if (set[k] === old) set[k] = nw;
        S.carve(y * cw + x, y * cw + x + 1);
      }
    }
    if (last) break;
    const next = new Int32Array(cw), groups = new Map();
    for (let x = 0; x < cw; x++) { if (!groups.has(set[x])) groups.set(set[x], []); groups.get(set[x]).push(x); }
    for (const [id, xs] of groups) {
      shuffle(r, xs);
      const k = 1 + rint(r, Math.ceil(xs.length / 2));
      for (let i = 0; i < k; i++) { next[xs[i]] = id; S.carve(y * cw + xs[i], (y + 1) * cw + xs[i]); }
    }
    for (let x = 0; x < cw; x++) if (!next[x]) next[x] = nextId++;
    set = next;
  }
}
function genDivision(S, r) {
  const g = S.grid, { cw, ch, cd } = S, W = g.W, H = g.H, D = g.D;
  for (let z = 0; z < D; z++) for (let y = 1; y < H - 1; y++) for (let x = 1; x < W - 1; x++) {
    if (D > 1 && (z === 0 || z === D - 1)) continue;
    g.wall[g.idx(x, y, z)] = 0;
  }
  S.init = g.wall.slice();
  const stack = [[0, cw - 1, 0, ch - 1, 0, cd - 1]];
  const vc = (c) => 2 * c + 1;
  while (stack.length) {
    const R = stack.pop();
    const size = [R[1] - R[0] + 1, R[3] - R[2] + 1, R[5] - R[4] + 1];
    const axes = [0, 1, 2].filter((a) => size[a] >= 2);
    if (axes.length < 2) continue;
    let tot = 0; for (const a of axes) tot += size[a];
    let pick = r() * tot, ax = axes[axes.length - 1];
    for (const a of axes) { pick -= size[a]; if (pick < 0) { ax = a; break; } }
    const lo = R[2 * ax], w = lo + rint(r, size[ax] - 1); // wall between cell w and w+1
    const hole = [R[0] + rint(r, size[0]), R[2] + rint(r, size[1]), R[4] + rint(r, size[2])];
    const rng0 = [[vc(R[0]), vc(R[1])], [vc(R[2]), vc(R[3])], D > 1 ? [vc(R[4]), vc(R[5])] : [0, 0]];
    rng0[ax] = [2 * w + 2, 2 * w + 2];
    const hv = [vc(hole[0]), vc(hole[1]), D > 1 ? vc(hole[2]) : 0];
    hv[ax] = 2 * w + 2;
    for (let z = rng0[2][0]; z <= rng0[2][1]; z++)
      for (let y = rng0[1][0]; y <= rng0[1][1]; y++)
        for (let x = rng0[0][0]; x <= rng0[0][1]; x++) {
          if (x === hv[0] && y === hv[1] && z === hv[2]) continue;
          S.close(g.idx(x, y, z));
        }
    const A = R.slice(), B = R.slice();
    A[2 * ax + 1] = w; B[2 * ax] = w + 1;
    stack.push(A, B);
  }
}
function addLoops(S, r, pct) {
  if (!(pct > 0)) return;
  const g = S.grid, { cw, ch, cd, NC } = S, cand = [];
  for (let c = 0; c < NC; c++) {
    if (S.cx(c) < cw - 1) { const b = S.between(c, c + 1); if (g.wall[b]) cand.push(b); }
    if (S.cy(c) < ch - 1) { const b = S.between(c, c + cw); if (g.wall[b]) cand.push(b); }
    if (cd > 1 && S.cz(c) < cd - 1) { const b = S.between(c, c + cw * ch); if (g.wall[b]) cand.push(b); }
  }
  shuffle(r, cand);
  const k = Math.round(cand.length * Math.min(100, pct) / 100);
  for (let i = 0; i < k; i++) S.open(cand[i]);
}

/* ---------------- open maps (2D) */
function largestComponent(grid) {
  const N = grid.N, comp = new Int32Array(N).fill(-1), q = new Int32Array(N);
  const G = makeGraph(grid, {}), nv = new Int32Array(G.ND), nc = new Float64Array(G.ND);
  let best = -1, bestSize = 0, id = 0;
  for (let s = 0; s < N; s++) {
    if (grid.wall[s] || comp[s] >= 0) continue;
    let qh = 0, qt = 0; q[qt++] = s; comp[s] = id;
    while (qh < qt) { const u = q[qh++], n = G.nbr(u, nv, nc); for (let i = 0; i < n; i++) if (comp[nv[i]] < 0) { comp[nv[i]] = id; q[qt++] = nv[i]; } }
    if (qt > bestSize) { bestSize = qt; best = id; }
    id++;
  }
  return { comp, best, size: bestSize };
}
function farthest(grid, from) {
  const G = makeGraph(grid, {}), N = grid.N, d = new Int32Array(N).fill(-1), q = new Int32Array(N);
  const nv = new Int32Array(G.ND), nc = new Float64Array(G.ND);
  let qh = 0, qt = 0; q[qt++] = from; d[from] = 0; let last = from;
  while (qh < qt) { const u = q[qh++]; last = u; const n = G.nbr(u, nv, nc); for (let i = 0; i < n; i++) if (d[nv[i]] < 0) { d[nv[i]] = d[u] + 1; q[qt++] = nv[i]; } }
  return last;
}
function placeEnds(grid, r) {
  const { comp, best } = largestComponent(grid);
  if (best < 0) { grid.wall[0] = 0; grid.start = grid.goal = 0; return; }
  for (let i = 0; i < grid.N; i++) if (!grid.wall[i] && comp[i] !== best) grid.wall[i] = 1;
  let any = -1;
  for (let k = 0; k < 200 && any < 0; k++) { const i = rint(r, grid.N); if (!grid.wall[i]) any = i; }
  if (any < 0) for (let i = 0; i < grid.N; i++) if (!grid.wall[i]) { any = i; break; }
  const a = farthest(grid, any), b = farthest(grid, a);
  const ab = grid.X[a] + grid.Y[a] <= grid.X[b] + grid.Y[b];
  grid.start = ab ? a : b; grid.goal = ab ? b : a;
}
function nearestOpen(grid, x, y) {
  for (let rad = 0; rad < Math.max(grid.W, grid.H); rad++)
    for (let dy = -rad; dy <= rad; dy++) for (let dx = -rad; dx <= rad; dx++) {
      if (Math.max(Math.abs(dx), Math.abs(dy)) !== rad) continue;
      if (grid.isOpen(x + dx, y + dy)) return grid.idx(x + dx, y + dy);
    }
  return 0;
}
function valueNoise(W, H, r, scale) {
  const gw = Math.ceil(W / scale) + 2, gh = Math.ceil(H / scale) + 2, lat = new Float32Array(gw * gh);
  for (let i = 0; i < lat.length; i++) lat[i] = r();
  const out = new Float32Array(W * H), sm = (t) => t * t * (3 - 2 * t);
  for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
    const fx = x / scale, fy = y / scale, ix = Math.floor(fx), iy = Math.floor(fy), tx = sm(fx - ix), ty = sm(fy - iy);
    const a = lat[iy * gw + ix], b = lat[iy * gw + ix + 1], c = lat[(iy + 1) * gw + ix], d = lat[(iy + 1) * gw + ix + 1];
    out[y * W + x] = (a + (b - a) * tx) + ((c + (d - c) * tx) - (a + (b - a) * tx)) * ty;
  }
  return out;
}
function genCaves(W, H, r) {
  const g = new Grid(W, H); let a = new Uint8Array(W * H);
  for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) a[y * W + x] = (x === 0 || y === 0 || x === W - 1 || y === H - 1) ? 1 : (r() < 0.45 ? 1 : 0);
  for (let it = 0; it < 5; it++) {
    const b = new Uint8Array(W * H);
    for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
      if (x === 0 || y === 0 || x === W - 1 || y === H - 1) { b[y * W + x] = 1; continue; }
      let n = 0;
      for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) if ((dx || dy) && a[(y + dy) * W + x + dx]) n++;
      b[y * W + x] = a[y * W + x] ? (n >= 4 ? 1 : 0) : (n >= 5 ? 1 : 0);
    }
    a = b;
  }
  g.wall.set(a); placeEnds(g, r); return g;
}
function genRooms(W, H, r) {
  const g = new Grid(W, H); g.wall.fill(1);
  const rooms = [], tries = 60 + ((W * H) / 40) | 0, maxR = Math.max(3, Math.min(14, (Math.min(W, H) / 4) | 0));
  for (let k = 0; k < tries; k++) {
    const w = 3 + rint(r, maxR - 2), h = 3 + rint(r, maxR - 2);
    const x = 1 + rint(r, Math.max(1, W - w - 2)), y = 1 + rint(r, Math.max(1, H - h - 2));
    if (x + w >= W - 1 || y + h >= H - 1) continue;
    if (rooms.some((q) => x <= q.x + q.w + 1 && x + w + 1 >= q.x && y <= q.y + q.h + 1 && y + h + 1 >= q.y)) continue;
    rooms.push({ x, y, w, h });
    for (let yy = y; yy < y + h; yy++) for (let xx = x; xx < x + w; xx++) g.wall[yy * W + xx] = 0;
  }
  rooms.sort((a, b) => (a.x + a.w / 2) - (b.x + b.w / 2));
  const ctr = (q) => [q.x + (q.w >> 1), q.y + (q.h >> 1)];
  const dig = (x0, y0, x1, y1) => {
    const hFirst = r() < 0.5;
    let x = x0, y = y0;
    const stepX = () => { while (x !== x1) { g.wall[y * W + x] = 0; x += Math.sign(x1 - x); } };
    const stepY = () => { while (y !== y1) { g.wall[y * W + x] = 0; y += Math.sign(y1 - y); } };
    if (hFirst) { stepX(); stepY(); } else { stepY(); stepX(); }
    g.wall[y * W + x] = 0;
  };
  for (let i = 1; i < rooms.length; i++) { const [a, b] = ctr(rooms[i - 1]), [c, d] = ctr(rooms[i]); dig(a, b, c, d); }
  for (let k = 0; k < rooms.length / 4; k++) { const p = rooms[rint(r, rooms.length)], q = rooms[rint(r, rooms.length)]; if (p !== q) { const [a, b] = ctr(p), [c, d] = ctr(q); dig(a, b, c, d); } }
  if (!rooms.length) for (let i = 0; i < g.N; i++) g.wall[i] = (g.X[i] === 0 || g.Y[i] === 0 || g.X[i] === W - 1 || g.Y[i] === H - 1) ? 1 : 0;
  placeEnds(g, r); return g;
}
function genForest(W, H, r) {
  const g = new Grid(W, H);
  const n1 = valueNoise(W, H, r, Math.max(6, W / 7)), n2 = valueNoise(W, H, r, Math.max(3, W / 18)), n3 = valueNoise(W, H, r, Math.max(4, W / 10));
  for (let i = 0; i < g.N; i++) {
    const v = n1[i] * 0.7 + n2[i] * 0.3;
    g.cost[i] = v < 0.42 ? 1 : v < 0.55 ? 2 : v < 0.66 ? 4 : 8;
    if (n3[i] > 0.8 && r() < 0.85) g.wall[i] = 1;
  }
  const { comp, best } = largestComponent(g);
  for (let i = 0; i < g.N; i++) if (!g.wall[i] && comp[i] !== best) g.wall[i] = 1;
  const midY = H >> 1;
  g.start = nearestOpen(g, 1, midY); g.goal = nearestOpen(g, W - 2, midY);
  return g;
}
function genScatter(W, H, r) {
  const g = new Grid(W, H);
  for (let i = 0; i < g.N; i++) g.wall[i] = r() < 0.3 ? 1 : 0;
  placeEnds(g, r); return g;
}
function genEmpty(W, H) {
  const g = new Grid(W, H), y = H >> 1;
  g.start = g.idx(Math.max(1, (W / 5) | 0), y); g.goal = g.idx(Math.min(W - 2, W - 1 - ((W / 5) | 0)), y);
  return g;
}

const GENS = [
  { id: 'backtracker', name: 'Recursive backtracker', kind: 'maze', fn: genBacktracker, note: 'Long winding corridors, few branches.' },
  { id: 'prim', name: "Prim's algorithm", kind: 'maze', fn: genPrim, note: 'Many short dead ends radiating out.' },
  { id: 'kruskal', name: "Kruskal's algorithm", kind: 'maze', fn: genKruskal, note: 'Even texture, joined by random edges.' },
  { id: 'wilson', name: "Wilson's algorithm", kind: 'maze', fn: genWilson, note: 'Uniform spanning tree: every maze equally likely.' },
  { id: 'aldous', name: 'Aldous–Broder', kind: 'maze', fn: genAldous, note: 'Uniform spanning tree by pure random walk.' },
  { id: 'huntkill', name: 'Hunt-and-kill', kind: 'maze', fn: genHuntKill, note: 'Random walks; hunts for a new start when stuck.' },
  { id: 'growing', name: 'Growing tree', kind: 'maze', fn: genGrowingTree, note: 'Half newest, half random cell: a backtracker–Prim mix.' },
  { id: 'binary', name: 'Binary tree', kind: 'maze', fn: genBinary, note: 'Each cell opens north or east (or up): strong diagonal bias.' },
  { id: 'sidewinder', name: 'Sidewinder', kind: 'maze', only2D: true, fn: genSidewinder, note: 'Row runs that each open once to the north.' },
  { id: 'eller', name: "Eller's algorithm", kind: 'maze', only2D: true, fn: genEller, note: 'Row by row, tracking sets; constant memory per row.' },
  { id: 'division', name: 'Recursive division', kind: 'maze', fn: genDivision, note: 'Splits open space with walls, each with one gap.' },
  { id: 'caves', name: 'Caves (cellular automaton)', kind: 'map', only2D: true, fn: genCaves, note: 'Organic open caverns: good for any-angle and JPS.' },
  { id: 'rooms', name: 'Rooms and corridors', kind: 'map', only2D: true, fn: genRooms, note: 'Dungeon rooms linked by corridors.' },
  { id: 'forest', name: 'Forest (weighted terrain)', kind: 'map', only2D: true, fn: genForest, note: 'Vegetation that slows you down: costs 1, 2, 4 and 8.' },
  { id: 'scatter', name: 'Random obstacles', kind: 'map', only2D: true, fn: genScatter, note: '30% random blocks.' },
  { id: 'empty', name: 'Empty field', kind: 'map', only2D: true, fn: genEmpty, note: 'Blank sheet: draw your own.' },
];
const GEN = {}; for (const g of GENS) GEN[g.id] = g;

/* generate a maze or map. dims: {W,H} (2D, odd) or {cw,ch,cd} (3D). */
function generate(id, dims, seed, loops) {
  const r = rng(seed), def = GEN[id] || GEN.backtracker;
  if (def.kind === 'map') {
    const g = def.fn(dims.W, dims.H, r);
    return { grid: g, init: null, ops: null };
  }
  const cw = dims.cw || (dims.W - 1) >> 1, ch = dims.ch || (dims.H - 1) >> 1, cd = dims.cd || 1;
  const S = lattice(cw, ch, cd);
  def.fn(S, r);
  addLoops(S, r, loops || 0);
  const g = S.grid;
  g.start = S.vox(0);
  g.goal = S.vox(S.NC - 1);
  const init = S.init || new Uint8Array(g.N).fill(1);
  return { grid: g, init, ops: Int32Array.from(S.ops) };
}

const PF = {
  EV, Trace, NOTRACE, Grid, Heap, IHeap, makeGraph, rng, shuffle,
  ALGOS, ALGO, GENS, GEN, run, optimum, generate, altPrepare, lineOfSight, trueCost, euclidLength,
  DStarLite, ReplanSim, bestFirst, expandLine, now, INF,
};
if (typeof module === 'object' && module.exports) module.exports = PF; else root.PF = PF;
})(typeof self !== 'undefined' ? self : this);
