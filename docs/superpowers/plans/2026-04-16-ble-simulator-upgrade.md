# BLE Coverage Simulator Upgrade — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Upgrade the single-file BLE simulator into a modular, physically accurate planning tool with ray-traced wall attenuation, manual editing, placement optimization, and export.

**Architecture:** ES modules with importmap; no build step. RF field computed once on param change (cached Float32Array at 4× downsample), animation loop overlays simplex noise cheaply per-frame. All wall geometry (detected, virtual, manual) lives in a shared `wall-store` in metre coordinates; changes invalidate the RF cache and trigger room re-detection.

**Tech Stack:** Vanilla JS ES modules, Three.js 0.160.0 (CDN importmap), Canvas 2D API, Node.js ≥18 for unit tests.

**Dev server:** `python3 -m http.server 8080` from project root (ES module imports require HTTP).

---

## File Map

| File | Role |
|---|---|
| `index.html` | Thin shell: importmap, panel HTML, canvas element, bootstraps `ui.js` |
| `js/noise.js` | Simplex noise — extracted as-is, exported as `makeSimplex(seed)` |
| `js/wall-store.js` | Wall segment store in metre coords; WAF table; segment intersection |
| `js/room-detector.js` | GLB binarise → run scan → flood-fill → room mask; populates wall-store |
| `js/rf-engine.js` | Ray-cast RSSI + WAF sum + P(coverage) confidence at 4× downsample |
| `js/optimizer.js` | Greedy coverage-maximization sensor placement |
| `js/renderer.js` | Canvas compositing: GLB plan → heatmap/confidence → walls → sensors |
| `js/ui.js` | Panel controls, canvas mouse modes, state coordination |
| `tests/test-wall-store.mjs` | Node.js unit tests for wall-store pure functions |
| `tests/test-rf-engine.mjs` | Node.js unit tests for rf-engine pure functions |
| `tests/test-room-detector.mjs` | Node.js unit tests for room-detector pure functions |
| `tests/test-optimizer.mjs` | Node.js unit tests for optimizer |

---

## Phase 1 — Modularise

Zero behaviour change. Extract the existing 1000-line `index.html` into focused modules. Verify the simulator works identically after each task.

---

### Task 1: Scaffold + git init

**Files:**
- Create: `js/.gitkeep`
- Create: `tests/.gitkeep`

- [ ] **Step 1: Create directories and initialise git**

```bash
cd /Users/gamarakone/Projects/coverage_similator
mkdir -p js tests
touch js/.gitkeep tests/.gitkeep
git init
git add .
git commit -m "chore: scaffold js/ and tests/ directories"
```

- [ ] **Step 2: Start dev server and verify simulator works**

```bash
python3 -m http.server 8080
# Open http://localhost:8080
# Expected: heatmap renders, sliders respond, noise animates
```

---

### Task 2: Extract `js/noise.js`

**Files:**
- Create: `js/noise.js`
- Modify: `index.html` (replace inline SimplexNoise block with import)

- [ ] **Step 1: Create `js/noise.js`**

```js
// js/noise.js
export function makeSimplex(seed) {
  const grad3 = [
    [1,1,0],[-1,1,0],[1,-1,0],[-1,-1,0],
    [1,0,1],[-1,0,1],[1,0,-1],[-1,0,-1],
    [0,1,1],[0,-1,1],[0,1,-1],[0,-1,-1],
  ];
  const p = new Uint8Array(256);
  for (let i = 0; i < 256; i++) p[i] = i;
  let s = (seed | 0) || 1;
  for (let i = 255; i > 0; i--) {
    s = (s * 1664525 + 1013904223) | 0;
    const j = (s >>> 0) % (i + 1);
    const tmp = p[i]; p[i] = p[j]; p[j] = tmp;
  }
  const perm = new Uint8Array(512);
  for (let i = 0; i < 512; i++) perm[i] = p[i & 255];
  function dot(g, x, y, z) { return g[0]*x + g[1]*y + g[2]*z; }
  function noise3(x, y, z) {
    const F3 = 1/3, G3 = 1/6;
    const sv = (x + y + z) * F3;
    const i = Math.floor(x + sv), j = Math.floor(y + sv), k = Math.floor(z + sv);
    const t = (i + j + k) * G3;
    const X0=i-t, Y0=j-t, Z0=k-t;
    const x0=x-X0, y0=y-Y0, z0=z-Z0;
    let i1,j1,k1,i2,j2,k2;
    if (x0>=y0) {
      if (y0>=z0)      {i1=1;j1=0;k1=0;i2=1;j2=1;k2=0;}
      else if (x0>=z0) {i1=1;j1=0;k1=0;i2=1;j2=0;k2=1;}
      else             {i1=0;j1=0;k1=1;i2=1;j2=0;k2=1;}
    } else {
      if (y0<z0)       {i1=0;j1=0;k1=1;i2=0;j2=1;k2=1;}
      else if (x0<z0)  {i1=0;j1=1;k1=0;i2=0;j2=1;k2=1;}
      else             {i1=0;j1=1;k1=0;i2=1;j2=1;k2=0;}
    }
    const x1=x0-i1+G3, y1=y0-j1+G3, z1=z0-k1+G3;
    const x2=x0-i2+2*G3, y2=y0-j2+2*G3, z2=z0-k2+2*G3;
    const x3=x0-1+3*G3, y3=y0-1+3*G3, z3=z0-1+3*G3;
    const ii=i&255, jj=j&255, kk=k&255;
    function gi(a,b,c){return perm[ii+a+perm[jj+b+perm[kk+c]]]%12;}
    let n0=0,n1=0,n2=0,n3=0;
    let t0=0.6-x0*x0-y0*y0-z0*z0; if(t0>=0){t0*=t0;n0=t0*t0*dot(grad3[gi(0,0,0)],x0,y0,z0);}
    let t1=0.6-x1*x1-y1*y1-z1*z1; if(t1>=0){t1*=t1;n1=t1*t1*dot(grad3[gi(i1,j1,k1)],x1,y1,z1);}
    let t2=0.6-x2*x2-y2*y2-z2*z2; if(t2>=0){t2*=t2;n2=t2*t2*dot(grad3[gi(i2,j2,k2)],x2,y2,z2);}
    let t3=0.6-x3*x3-y3*y3-z3*z3; if(t3>=0){t3*=t3;n3=t3*t3*dot(grad3[gi(1,1,1)],x3,y3,z3);}
    return 32*(n0+n1+n2+n3);
  }
  return { noise3 };
}
```

- [ ] **Step 2: In `index.html`, replace the SimplexNoise IIFE**

Remove the block from `const SimplexNoise = (function() {` through `const simplex = SimplexNoise(42);` (lines 208–264) and replace the top of the `<script type="module">` with:

```html
<script type="module">
import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { makeSimplex } from './js/noise.js';

const simplex = makeSimplex(42);
```

- [ ] **Step 3: Reload http://localhost:8080 — noise animation must still work**

- [ ] **Step 4: Commit**

```bash
git add js/noise.js index.html
git commit -m "refactor: extract SimplexNoise into js/noise.js"
```

---

### Task 3: Create `js/wall-store.js` with tests

**Files:**
- Create: `js/wall-store.js`
- Create: `tests/test-wall-store.mjs`

- [ ] **Step 1: Write failing tests**

```js
// tests/test-wall-store.mjs
import { makeWallStore, WAF_DB, segIntersect } from '../js/wall-store.js';

let passed = 0, failed = 0;
function test(name, fn) {
  try { fn(); console.log(`✓ ${name}`); passed++; }
  catch(e) { console.error(`✗ ${name}: ${e.message}`); failed++; }
}
function assert(cond, msg) { if (!cond) throw new Error(msg || 'assertion failed'); }
function assertClose(a, b, tol = 0.01) {
  if (Math.abs(a - b) > tol) throw new Error(`${a} ≠ ${b} (±${tol})`);
}

// WAF_DB
test('WAF_DB has all five materials with correct values', () => {
  assert(WAF_DB.drywall  ===  3);
  assert(WAF_DB.glass    ===  2);
  assert(WAF_DB.brick    ===  8);
  assert(WAF_DB.concrete === 15);
  assert(WAF_DB.metal    === 25);
});

// segIntersect
test('segIntersect: perpendicular crossing at centre', () => {
  // horizontal (0,5)→(10,5) crosses vertical (5,0)→(5,10)
  assert(segIntersect(0,5, 10,5, 5,0, 5,10));
});

test('segIntersect: parallel horizontal segments do not cross', () => {
  assert(!segIntersect(0,0, 10,0, 0,2, 10,2));
});

test('segIntersect: non-overlapping collinear segments do not cross', () => {
  assert(!segIntersect(0,0, 3,0, 5,0, 10,0));
});

test('segIntersect: ray starting exactly on wall endpoint does not register (t≈0)', () => {
  // ray from (5,0) going down, wall is horizontal at y=0 — t=0 at start
  assert(!segIntersect(5,0, 5,10, 0,0, 10,0));
});

test('segIntersect: diagonal crossing', () => {
  // (0,0)→(10,10) crosses (10,0)→(0,10) at (5,5)
  assert(segIntersect(0,0, 10,10, 10,0, 0,10));
});

// makeWallStore
test('add returns a numeric id', () => {
  const ws = makeWallStore();
  const id = ws.add({ x1:0, y1:0, x2:10, y2:0, material:'drywall', source:'manual' });
  assert(typeof id === 'number');
});

test('getAll returns added segment with id', () => {
  const ws = makeWallStore();
  const id = ws.add({ x1:0, y1:0, x2:10, y2:0, material:'drywall', source:'manual' });
  const all = ws.getAll();
  assert(all.length === 1);
  assert(all[0].id === id);
  assert(all[0].material === 'drywall');
});

test('remove deletes segment by id', () => {
  const ws = makeWallStore();
  const id = ws.add({ x1:0, y1:0, x2:5, y2:0, material:'drywall', source:'manual' });
  ws.remove(id);
  assert(ws.getAll().length === 0);
});

test('clearSource removes only matching source', () => {
  const ws = makeWallStore();
  ws.add({ x1:0, y1:0, x2:5, y2:0, material:'drywall', source:'detected' });
  ws.add({ x1:0, y1:1, x2:5, y2:1, material:'drywall', source:'manual' });
  ws.clearSource('detected');
  const all = ws.getAll();
  assert(all.length === 1);
  assert(all[0].source === 'manual');
});

test('crossings: no walls → 0 dB', () => {
  const ws = makeWallStore();
  assertClose(ws.crossings(0,5, 10,5), 0);
});

test('crossings: one drywall → 3 dB', () => {
  const ws = makeWallStore();
  // vertical wall at x=5
  ws.add({ x1:5, y1:0, x2:5, y2:10, material:'drywall', source:'detected' });
  assertClose(ws.crossings(0,5, 10,5), 3);
});

test('crossings: concrete wall → 15 dB', () => {
  const ws = makeWallStore();
  ws.add({ x1:5, y1:0, x2:5, y2:10, material:'concrete', source:'detected' });
  assertClose(ws.crossings(0,5, 10,5), 15);
});

test('crossings: two walls sum correctly', () => {
  const ws = makeWallStore();
  ws.add({ x1:3, y1:0, x2:3, y2:10, material:'drywall', source:'detected' }); // 3 dB
  ws.add({ x1:7, y1:0, x2:7, y2:10, material:'glass',   source:'detected' }); // 2 dB
  assertClose(ws.crossings(0,5, 10,5), 5);
});

test('crossings: parallel wall not crossed → 0 dB', () => {
  const ws = makeWallStore();
  // horizontal wall at y=8; ray is from (0,5) to (10,5) — same direction, no crossing
  ws.add({ x1:0, y1:8, x2:10, y2:8, material:'concrete', source:'detected' });
  assertClose(ws.crossings(0,5, 10,5), 0);
});

test('onChange fires on add and remove', () => {
  const ws = makeWallStore();
  let count = 0;
  ws.onChange(() => count++);
  const id = ws.add({ x1:0, y1:0, x2:1, y2:0, material:'drywall', source:'manual' });
  ws.remove(id);
  assert(count === 2, `expected 2 notifications, got ${count}`);
});

test('getAll returns a copy (mutation does not affect store)', () => {
  const ws = makeWallStore();
  ws.add({ x1:0, y1:0, x2:1, y2:0, material:'drywall', source:'manual' });
  const copy = ws.getAll();
  copy.push({ fake: true });
  assert(ws.getAll().length === 1);
});

console.log(`\n${passed} passed, ${failed} failed`);
if (failed > 0) process.exit(1);
```

- [ ] **Step 2: Run — verify failure (module not found)**

```bash
node tests/test-wall-store.mjs
# Expected: Error: Cannot find module '../js/wall-store.js'
```

- [ ] **Step 3: Create `js/wall-store.js`**

```js
// js/wall-store.js

export const WAF_DB = {
  drywall:  3,
  glass:    2,
  brick:    8,
  concrete: 15,
  metal:    25,
};

// 2D line-segment intersection.
// Returns true iff segment AB strictly crosses segment CD
// (t ∈ (ε, 1-ε) so endpoints on the source segment don't register).
export function segIntersect(ax, ay, bx, by, cx, cy, dx, dy) {
  const rx = bx - ax, ry = by - ay;
  const sx = dx - cx, sy = dy - cy;
  const denom = rx * sy - ry * sx;
  if (Math.abs(denom) < 1e-10) return false;          // parallel
  const t = ((cx - ax) * sy - (cy - ay) * sx) / denom;
  const u = ((cx - ax) * ry - (cy - ay) * rx) / denom;
  return t > 1e-6 && t < 1 - 1e-6 && u >= 0 && u <= 1;
}

export function makeWallStore() {
  let _segs = [];
  let _nextId = 1;
  const _listeners = [];

  function notify() { _listeners.forEach(cb => cb()); }

  return {
    add(seg) {
      const s = { ...seg, id: _nextId++ };
      _segs.push(s);
      notify();
      return s.id;
    },

    remove(id) {
      const before = _segs.length;
      _segs = _segs.filter(s => s.id !== id);
      if (_segs.length < before) notify();
    },

    clearSource(source) {
      const before = _segs.length;
      _segs = _segs.filter(s => s.source !== source);
      if (_segs.length < before) notify();
    },

    getAll() { return _segs.slice(); },

    onChange(cb) { _listeners.push(cb); },

    // Returns total WAF (dB) accumulated along the ray from (x1,y1) to (x2,y2).
    crossings(x1, y1, x2, y2) {
      let waf = 0;
      const rMinX = Math.min(x1, x2), rMaxX = Math.max(x1, x2);
      const rMinY = Math.min(y1, y2), rMaxY = Math.max(y1, y2);
      for (const s of _segs) {
        // AABB pre-filter avoids full intersection math on distant walls
        const sMinX = Math.min(s.x1, s.x2), sMaxX = Math.max(s.x1, s.x2);
        const sMinY = Math.min(s.y1, s.y2), sMaxY = Math.max(s.y1, s.y2);
        if (sMaxX < rMinX || sMinX > rMaxX || sMaxY < rMinY || sMinY > rMaxY) continue;
        if (segIntersect(x1, y1, x2, y2, s.x1, s.y1, s.x2, s.y2)) {
          waf += WAF_DB[s.material] || 0;
        }
      }
      return waf;
    },
  };
}
```

- [ ] **Step 4: Run — verify all tests pass**

```bash
node tests/test-wall-store.mjs
# Expected: 15 passed, 0 failed
```

- [ ] **Step 5: Commit**

```bash
git add js/wall-store.js tests/test-wall-store.mjs
git commit -m "feat: add wall-store with WAF table, segment intersection, and tests"
```

---

### Task 4: Extract `js/room-detector.js`

Extract the pure functions and `detectRooms` from `index.html`. The function now accepts and populates a `wallStore`.

**Files:**
- Create: `js/room-detector.js`
- Create: `tests/test-room-detector.mjs`
- Modify: `index.html`

- [ ] **Step 1: Write failing tests for pure functions**

```js
// tests/test-room-detector.mjs
import {
  dilate1, scanRuns, mergeCollinear, dedupePoints, rayHitWall, drawLine
} from '../js/room-detector.js';

let passed = 0, failed = 0;
function test(name, fn) {
  try { fn(); console.log(`✓ ${name}`); passed++; }
  catch(e) { console.error(`✗ ${name}: ${e.message}`); failed++; }
}
function assert(cond, msg) { if (!cond) throw new Error(msg || 'assertion failed'); }

// dilate1
test('dilate1: isolated wall pixel spreads to 4 neighbours', () => {
  const W = 5, H = 5;
  const src = new Uint8Array(W * H);
  src[2 * W + 2] = 1; // centre pixel
  const out = dilate1(src, W, H);
  assert(out[2*W+2] === 1, 'centre');
  assert(out[1*W+2] === 1, 'up');
  assert(out[3*W+2] === 1, 'down');
  assert(out[2*W+1] === 1, 'left');
  assert(out[2*W+3] === 1, 'right');
  assert(out[0*W+0] === 0, 'far corner unchanged');
});

test('dilate1: does not modify source', () => {
  const W = 3, H = 3;
  const src = new Uint8Array(W * H);
  src[4] = 1;
  dilate1(src, W, H);
  assert(src[3] === 0, 'source left unchanged');
});

// scanRuns
test('scanRuns horizontal: detects single run meeting minLen', () => {
  const W = 10, H = 3;
  const bin = new Uint8Array(W * H);
  // row 1, cols 2-7 → run of 6
  for (let x = 2; x <= 7; x++) bin[1*W+x] = 1;
  const runs = scanRuns(bin, W, H, 'h', 5);
  assert(runs.length === 1);
  assert(runs[0].y === 1 && runs[0].x1 === 2 && runs[0].x2 === 7);
});

test('scanRuns horizontal: skips run shorter than minLen', () => {
  const W = 10, H = 3;
  const bin = new Uint8Array(W * H);
  for (let x = 2; x <= 4; x++) bin[1*W+x] = 1; // len=3, minLen=5
  const runs = scanRuns(bin, W, H, 'h', 5);
  assert(runs.length === 0);
});

test('scanRuns vertical: detects single run', () => {
  const W = 5, H = 10;
  const bin = new Uint8Array(W * H);
  for (let y = 1; y <= 7; y++) bin[y*W+3] = 1;
  const runs = scanRuns(bin, W, H, 'v', 5);
  assert(runs.length === 1);
  assert(runs[0].x === 3 && runs[0].y1 === 1 && runs[0].y2 === 7);
});

// mergeCollinear
test('mergeCollinear: merges two close parallel h-runs', () => {
  const runs = [
    { y: 5, x1: 0, x2: 8 },
    { y: 6, x1: 0, x2: 8 }, // within mergeGap=2
  ];
  const merged = mergeCollinear(runs, 'h', 2, 2);
  assert(merged.length === 1, `expected 1 merged run, got ${merged.length}`);
});

test('mergeCollinear: joins collinear h-runs separated by small gap', () => {
  const runs = [
    { y: 5, x1: 0, x2: 5 },
    { y: 5, x1: 7, x2: 12 }, // gap of 2, joinGapPx=3
  ];
  const merged = mergeCollinear(runs, 'h', 0, 3);
  assert(merged.length === 1);
  assert(merged[0].x1 === 0 && merged[0].x2 === 12);
});

// dedupePoints
test('dedupePoints: removes point within radius', () => {
  const pts = [
    { x:10, y:10, kind:'endpoint' },
    { x:12, y:10, kind:'endpoint' }, // within radius 5
  ];
  const out = dedupePoints(pts, 5);
  assert(out.length === 1);
});

test('dedupePoints: promotes to junction if any input is junction', () => {
  const pts = [
    { x:10, y:10, kind:'endpoint' },
    { x:11, y:10, kind:'junction' },
  ];
  const out = dedupePoints(pts, 5);
  assert(out.length === 1);
  assert(out[0].kind === 'junction');
});

// rayHitWall
test('rayHitWall: detects wall ahead', () => {
  const W = 20, H = 20;
  const bin = new Uint8Array(W * H);
  // horizontal wall at y=10 across full width
  for (let x = 0; x < W; x++) bin[10*W+x] = 1;
  // ray from (5,5) going down (+y direction)
  const hit = rayHitWall(bin, W, H, 5, 5, 0, 1, 15);
  assert(hit === 10, `expected hit at y=10, got ${hit}`);
});

test('rayHitWall: returns -1 when no wall in range', () => {
  const W = 20, H = 20;
  const bin = new Uint8Array(W * H);
  const hit = rayHitWall(bin, W, H, 5, 5, 0, 1, 15);
  assert(hit === -1);
});

// drawLine
test('drawLine: horizontal line sets all pixels', () => {
  const W = 10, H = 5;
  const buf = new Uint8Array(W * H);
  drawLine(buf, W, H, 2, 3, 7, 3);
  for (let x = 2; x <= 7; x++) assert(buf[3*W+x] === 1, `pixel (${x},3) should be 1`);
  assert(buf[3*W+1] === 0, 'pixel before should be 0');
  assert(buf[3*W+8] === 0, 'pixel after should be 0');
});

test('drawLine: vertical line sets all pixels', () => {
  const W = 5, H = 10;
  const buf = new Uint8Array(W * H);
  drawLine(buf, W, H, 2, 1, 2, 6);
  for (let y = 1; y <= 6; y++) assert(buf[y*W+2] === 1, `pixel (2,${y}) should be 1`);
});

console.log(`\n${passed} passed, ${failed} failed`);
if (failed > 0) process.exit(1);
```

- [ ] **Step 2: Run — verify failure**

```bash
node tests/test-room-detector.mjs
# Expected: Error: Cannot find module '../js/room-detector.js'
```

- [ ] **Step 3: Create `js/room-detector.js`**

Extract all pure functions from `index.html` and add a `detectRooms` orchestrator that accepts a `wallStore`. Walls stored in **metre coordinates**.

```js
// js/room-detector.js
import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';

// ── Pure functions (testable with Node.js) ────────────────────────────────

export function dilate1(src, W, H) {
  const out = new Uint8Array(W * H);
  for (let y = 0; y < H; y++) {
    for (let x = 0; x < W; x++) {
      const i = y * W + x;
      if (src[i] ||
          (x > 0     && src[i - 1]) ||
          (x < W - 1 && src[i + 1]) ||
          (y > 0     && src[i - W]) ||
          (y < H - 1 && src[i + W])) out[i] = 1;
    }
  }
  return out;
}

export function scanRuns(bin, W, H, axis, minLen) {
  const runs = [];
  if (axis === 'h') {
    for (let y = 0; y < H; y++) {
      let x = 0;
      while (x < W) {
        if (bin[y * W + x]) {
          const start = x;
          while (x < W && bin[y * W + x]) x++;
          if (x - start >= minLen) runs.push({ y, x1: start, x2: x - 1 });
        } else x++;
      }
    }
  } else {
    for (let x = 0; x < W; x++) {
      let y = 0;
      while (y < H) {
        if (bin[y * W + x]) {
          const start = y;
          while (y < H && bin[y * W + x]) y++;
          if (y - start >= minLen) runs.push({ x, y1: start, y2: y - 1 });
        } else y++;
      }
    }
  }
  return runs;
}

export function mergeCollinear(runs, axis, mergeGap, joinGapPx) {
  if (axis === 'h') {
    runs.sort((a, b) => a.y - b.y || a.x1 - b.x1);
    const groups = [];
    for (const r of runs) {
      let g = groups.find(G => Math.abs(G.y - r.y) <= mergeGap);
      if (!g) { g = { y: r.y, items: [] }; groups.push(g); }
      g.items.push(r);
    }
    const out = [];
    for (const g of groups) {
      g.items.sort((a, b) => a.x1 - b.x1);
      let cur = { x1: g.items[0].x1, x2: g.items[0].x2, y: g.y };
      for (let i = 1; i < g.items.length; i++) {
        const it = g.items[i];
        if (it.x1 - cur.x2 <= joinGapPx) cur.x2 = Math.max(cur.x2, it.x2);
        else { out.push(cur); cur = { x1: it.x1, x2: it.x2, y: g.y }; }
      }
      out.push(cur);
    }
    return out;
  } else {
    runs.sort((a, b) => a.x - b.x || a.y1 - b.y1);
    const groups = [];
    for (const r of runs) {
      let g = groups.find(G => Math.abs(G.x - r.x) <= mergeGap);
      if (!g) { g = { x: r.x, items: [] }; groups.push(g); }
      g.items.push(r);
    }
    const out = [];
    for (const g of groups) {
      g.items.sort((a, b) => a.y1 - b.y1);
      let cur = { y1: g.items[0].y1, y2: g.items[0].y2, x: g.x };
      for (let i = 1; i < g.items.length; i++) {
        const it = g.items[i];
        if (it.y1 - cur.y2 <= joinGapPx) cur.y2 = Math.max(cur.y2, it.y2);
        else { out.push(cur); cur = { y1: it.y1, y2: it.y2, x: g.x }; }
      }
      out.push(cur);
    }
    return out;
  }
}

export function dedupePoints(points, radius) {
  const out = [];
  for (const p of points) {
    const near = out.find(q => Math.hypot(q.x - p.x, q.y - p.y) < radius);
    if (near) { if (p.kind === 'junction') near.kind = 'junction'; continue; }
    out.push({ x: p.x, y: p.y, kind: p.kind });
  }
  return out;
}

export function rayHitWall(bin, W, H, x, y, dx, dy, maxSteps) {
  const skip = 3;
  for (let i = 1; i <= maxSteps; i++) {
    const nx = x + dx * i, ny = y + dy * i;
    if (nx < 0 || ny < 0 || nx >= W || ny >= H) return -1;
    if (i <= skip) continue;
    if (bin[ny * W + nx]) return dx !== 0 ? nx : ny;
  }
  return -1;
}

export function drawLine(buf, W, H, x1, y1, x2, y2) {
  if (y1 === y2) {
    const y = y1;
    if (y < 0 || y >= H) return;
    const a = Math.max(0, Math.min(x1, x2));
    const b = Math.min(W - 1, Math.max(x1, x2));
    for (let x = a; x <= b; x++) buf[y * W + x] = 1;
  } else if (x1 === x2) {
    const x = x1;
    if (x < 0 || x >= W) return;
    const a = Math.max(0, Math.min(y1, y2));
    const b = Math.min(H - 1, Math.max(y1, y2));
    for (let y = a; y <= b; y++) buf[y * W + x] = 1;
  }
}

// ── GLB loading (browser-only) ────────────────────────────────────────────

let _glbScene = null;
let _glbBBoxSize = null;
let _glbLayer = document.createElement('canvas');
let _glbRenderer = null;

export function loadGLB(file) {
  return new Promise((resolve, reject) => {
    const url = URL.createObjectURL(file);
    const loader = new GLTFLoader();
    loader.load(url, (gltf) => {
      URL.revokeObjectURL(url);
      const scene = gltf.scene;
      scene.updateMatrixWorld(true);
      const box = new THREE.Box3().setFromObject(scene);
      const size = new THREE.Vector3();
      box.getSize(size);
      const center = new THREE.Vector3();
      box.getCenter(center);
      scene.position.sub(center);
      scene.updateMatrixWorld(true);
      _glbScene = scene;
      _glbBBoxSize = size;
      _rasterize();
      resolve({ glbScene: scene, glbBBoxSize: size, glbLayer: _glbLayer });
    }, undefined, reject);
  });
}

function _rasterize() {
  if (!_glbScene || !_glbBBoxSize) return;
  const W = 1024;
  const aspect = _glbBBoxSize.x / _glbBBoxSize.z;
  const H = Math.round(W / aspect);
  if (!_glbRenderer) {
    _glbRenderer = new THREE.WebGLRenderer({
      canvas: _glbLayer, antialias: true, alpha: true, preserveDrawingBuffer: true,
    });
    _glbRenderer.setClearColor(0x000000, 0);
    _glbRenderer.localClippingEnabled = true;
  }
  _glbRenderer.setSize(W, H, false);
  const floor = -_glbBBoxSize.y / 2;
  const clipLow  = floor + _glbBBoxSize.y * 0.15;
  const clipHigh = floor + _glbBBoxSize.y * 0.85;
  _glbRenderer.clippingPlanes = [
    new THREE.Plane(new THREE.Vector3(0,  1, 0), -clipLow),
    new THREE.Plane(new THREE.Vector3(0, -1, 0),  clipHigh),
  ];
  const halfX = _glbBBoxSize.x / 2, halfZ = _glbBBoxSize.z / 2;
  const cam = new THREE.OrthographicCamera(-halfX, halfX, halfZ, -halfZ, 0.1, _glbBBoxSize.y * 10 + 10);
  cam.position.set(0, _glbBBoxSize.y * 2 + 5, 0);
  cam.up.set(0, 0, -1);
  cam.lookAt(0, 0, 0);
  const renderScene = new THREE.Scene();
  renderScene.add(_glbScene);
  renderScene.add(new THREE.AmbientLight(0xffffff, 0.9));
  const dir = new THREE.DirectionalLight(0xffffff, 0.8);
  dir.position.set(0, 10, 0);
  renderScene.add(dir);
  _glbRenderer.render(renderScene, cam);
}

// ── Room detection (browser-only: reads canvas pixels) ─────────────────────
// Populates wallStore with detected + virtual walls in metre coordinates.
// Returns { roomMask: Uint16Array, rooms: [{id,minX,maxX,minY,maxY,area}] }

export function detectRooms({ canvasW, canvasH, wallStore, mPerPxX, mPerPxY }) {
  wallStore.clearSource('detected');
  wallStore.clearSource('virtual');

  if (!_glbScene || !_glbLayer.width) return { roomMask: null, rooms: [] };

  const W = canvasW, H = canvasH;
  const off = document.createElement('canvas');
  off.width = W; off.height = H;
  const octx = off.getContext('2d');
  octx.drawImage(_glbLayer, 0, 0, W, H);
  const data = octx.getImageData(0, 0, W, H).data;
  const bin = new Uint8Array(W * H);
  for (let i = 0; i < W * H; i++) bin[i] = data[i*4 + 3] > 30 ? 1 : 0;

  const binClosed = dilate1(bin, W, H);

  const minLen = Math.max(8, Math.round(Math.min(W, H) * 0.025));
  const hRaw = scanRuns(binClosed, W, H, 'h', minLen);
  const vRaw = scanRuns(binClosed, W, H, 'v', minLen);
  const hSegs = mergeCollinear(hRaw, 'h', 4, 6);
  const vSegs = mergeCollinear(vRaw, 'v', 4, 6);

  // Populate wallStore with detected walls (metre coords)
  for (const s of hSegs) {
    wallStore.add({ x1: s.x1*mPerPxX, y1: s.y*mPerPxY, x2: s.x2*mPerPxX, y2: s.y*mPerPxY, material: 'drywall', source: 'detected' });
  }
  for (const s of vSegs) {
    wallStore.add({ x1: s.x*mPerPxX, y1: s.y1*mPerPxY, x2: s.x*mPerPxX, y2: s.y2*mPerPxY, material: 'drywall', source: 'detected' });
  }

  // Corners + virtual wall healing
  const junctionThresh = 3;
  const corners = [];
  for (const s of hSegs) {
    corners.push({ x: s.x1, y: s.y, kind: 'endpoint' });
    corners.push({ x: s.x2, y: s.y, kind: 'endpoint' });
  }
  for (const s of vSegs) {
    corners.push({ x: s.x, y: s.y1, kind: 'endpoint' });
    corners.push({ x: s.x, y: s.y2, kind: 'endpoint' });
  }
  for (const h of hSegs) for (const v of vSegs) {
    if (v.x >= h.x1 - junctionThresh && v.x <= h.x2 + junctionThresh &&
        h.y >= v.y1 - junctionThresh && h.y <= v.y2 + junctionThresh) {
      corners.push({ x: v.x, y: h.y, kind: 'junction' });
    }
  }
  const dedupedCorners = dedupePoints(corners, 5);

  const maxExt = Math.round(Math.min(W, H) * 0.35);
  const atJunction = (x, y) =>
    dedupedCorners.some(c => c.kind === 'junction' && Math.hypot(c.x - x, c.y - y) < junctionThresh * 2);

  for (const s of hSegs) {
    for (const ex of [s.x1, s.x2]) {
      if (atJunction(ex, s.y)) continue;
      const up   = rayHitWall(binClosed, W, H, ex, s.y, 0, -1, maxExt);
      const down = rayHitWall(binClosed, W, H, ex, s.y, 0, +1, maxExt);
      const pick = (up !== -1 && (down === -1 || (s.y - up) <= (down - s.y))) ? up : down;
      if (pick === -1) continue;
      wallStore.add({ x1: ex*mPerPxX, y1: Math.min(s.y,pick)*mPerPxY, x2: ex*mPerPxX, y2: Math.max(s.y,pick)*mPerPxY, material: 'drywall', source: 'virtual' });
    }
  }
  for (const s of vSegs) {
    for (const ey of [s.y1, s.y2]) {
      if (atJunction(s.x, ey)) continue;
      const lf = rayHitWall(binClosed, W, H, s.x, ey, -1, 0, maxExt);
      const rt = rayHitWall(binClosed, W, H, s.x, ey, +1, 0, maxExt);
      const pick = (lf !== -1 && (rt === -1 || (s.x - lf) <= (rt - s.x))) ? lf : rt;
      if (pick === -1) continue;
      wallStore.add({ x1: Math.min(s.x,pick)*mPerPxX, y1: ey*mPerPxY, x2: Math.max(s.x,pick)*mPerPxX, y2: ey*mPerPxY, material: 'drywall', source: 'virtual' });
    }
  }

  // Flood-fill on closed binary map
  const closed = new Uint8Array(binClosed);
  for (const s of hSegs) drawLine(closed, W, H, s.x1, s.y, s.x2, s.y);
  for (const s of vSegs) drawLine(closed, W, H, s.x, s.y1, s.x, s.y2);

  const visited = new Uint16Array(W * H);
  const queue = new Int32Array(W * H);
  let nextId = 0;
  const found = [];
  for (let y = 0; y < H; y++) {
    for (let x = 0; x < W; x++) {
      const idx = y * W + x;
      if (closed[idx] || visited[idx]) continue;
      nextId++;
      let qh = 0, qt = 0;
      queue[qt++] = idx;
      visited[idx] = nextId;
      let minX=x, maxX=x, minY=y, maxY=y, count=0, touchesEdge=false;
      while (qh < qt) {
        const p = queue[qh++];
        const pxv = p % W, pyv = (p / W) | 0;
        count++;
        if (pxv < minX) minX=pxv; if (pxv > maxX) maxX=pxv;
        if (pyv < minY) minY=pyv; if (pyv > maxY) maxY=pyv;
        if (pxv===0||pyv===0||pxv===W-1||pyv===H-1) touchesEdge=true;
        const valid = [pxv>0, pxv<W-1, pyv>0, pyv<H-1];
        const neigh = [p-1, p+1, p-W, p+W];
        for (let k = 0; k < 4; k++) {
          if (!valid[k]) continue;
          const np = neigh[k];
          if (visited[np] || closed[np]) continue;
          visited[np] = nextId;
          queue[qt++] = np;
        }
      }
      found.push({ id: nextId, minX, maxX, minY, maxY, area: count, touchesEdge });
    }
  }

  const minArea = Math.max(50, W * H * 0.0015);
  const kept = found.filter(r => !r.touchesEdge && r.area >= minArea);
  const remap = new Uint16Array(nextId + 1);
  kept.forEach((r, i) => { remap[r.id] = i + 1; });
  for (let i = 0; i < visited.length; i++) visited[i] = remap[visited[i]];

  const rooms = kept.map((r, i) => ({ ...r, id: i + 1 }));
  return { roomMask: visited, rooms };
}

export function getGLBInfo() {
  return { glbScene: _glbScene, glbBBoxSize: _glbBBoxSize, glbLayer: _glbLayer };
}
```

- [ ] **Step 4: Run tests — verify all pass**

```bash
node tests/test-room-detector.mjs
# Expected: all tests pass, 0 failed
```

- [ ] **Step 5: Update `index.html`** — replace inline room-detector code with import

Remove all these functions from the inline `<script type="module">` in `index.html`:
`dilate1`, `scanRuns`, `mergeCollinear`, `dedupePoints`, `rayHitWall`, `drawLine`, `onGLBFile`, `setGLBScene`, `rasterizeGLB`, `detectRooms`, `renderRoomsList`

And the module-level GLB state variables:
`glbScene`, `glbBBoxSize`, `glbLayer`, `glbRenderer`, `roomMask`, `rooms`, `detectedWalls`, `virtualWalls`, `detectedCorners`

Add at the top of the script:
```js
import { loadGLB, detectRooms, getGLBInfo } from './js/room-detector.js';
```

Wire the file input:
```js
$('glb').addEventListener('change', async (e) => {
  const file = e.target.files && e.target.files[0];
  if (!file) return;
  $('glb-info').textContent = `Loading ${file.name}…`;
  try {
    const { glbBBoxSize } = await loadGLB(file);
    $('glb-info').textContent =
      `${file.name}: ${glbBBoxSize.x.toFixed(1)} × ${glbBBoxSize.z.toFixed(1)} × ${glbBBoxSize.y.toFixed(1)} (model units)`;
    $('room-block').style.display = 'none';
    $('rooms-list').style.display = '';
    onChange();
  } catch(err) {
    console.error(err);
    $('glb-info').textContent = 'Failed to load GLB.';
  }
});
```

Replace the inline `detectRooms()` call in `sizeCanvas()` with:
```js
const mPerPxX = state.X / canvas.width;
const mPerPxY = state.Y / canvas.height;
const { roomMask, rooms } = detectRooms({ canvasW: canvas.width, canvasH: canvas.height, wallStore, mPerPxX, mPerPxY });
```

- [ ] **Step 6: Verify in browser — upload a GLB, check rooms are still detected**

- [ ] **Step 7: Commit**

```bash
git add js/room-detector.js tests/test-room-detector.mjs index.html
git commit -m "refactor: extract room-detector into js/room-detector.js"
```

---

### Task 5: Create `js/renderer.js`

Extract canvas compositing from `index.html`. The renderer receives all data as arguments — no global state.

**Files:**
- Create: `js/renderer.js`
- Modify: `index.html`

- [ ] **Step 1: Create `js/renderer.js`**

```js
// js/renderer.js

export function rssiToColor(rssi, targetRSSI) {
  const lo = targetRSSI - 10;
  const hi = -40;
  let t = (rssi - lo) / (hi - lo);
  if (t < 0) t = 0; else if (t > 1) t = 1;
  const stops = [
    [0.00,   0,   0,   0],
    [0.15, 120,   0,   0],
    [0.35, 255, 106,   0],
    [0.55, 245, 208,   0],
    [0.80,  38, 194, 129],
    [1.00,   0, 255, 136],
  ];
  for (let i = 1; i < stops.length; i++) {
    if (t <= stops[i][0]) {
      const a = stops[i-1], b = stops[i];
      const k = (t - a[0]) / (b[0] - a[0]);
      return [a[1]+(b[1]-a[1])*k, a[2]+(b[2]-a[2])*k, a[3]+(b[3]-a[3])*k];
    }
  }
  return [0, 255, 136];
}

export function confToColor(p) {
  // p in [0,1]: blue (no coverage) → green (full coverage)
  const r = 0;
  const g = Math.round(p * 220);
  const b = Math.round((1 - p) * 200);
  return [r, g, b];
}

// Bilinear sample from a Float32Array field of size downW × downH.
function bilinearSample(field, fx, fy, downW, downH) {
  const x0 = Math.floor(fx), y0 = Math.floor(fy);
  const x1 = Math.min(x0 + 1, downW - 1), y1 = Math.min(y0 + 1, downH - 1);
  const tx = fx - x0, ty = fy - y0;
  const v00 = field[y0 * downW + x0], v10 = field[y0 * downW + x1];
  const v01 = field[y1 * downW + x0], v11 = field[y1 * downW + x1];
  return (v00*(1-tx)*(1-ty) + v10*tx*(1-ty) + v01*(1-tx)*ty + v11*tx*ty);
}

export function render({
  canvas, ctx, imageData,
  rfCache,           // { rssiField, confField, downW, downH } or null
  sensors,
  wallStore,
  roomMask,
  state,
  viewMode,          // 'rssi' | 'confidence'
  showWalls,
  noiseZ,
  simplex,
  glbLayer,          // HTMLCanvasElement or null
}) {
  const W = canvas.width, H = canvas.height;
  const buf = imageData.data;

  if (rfCache) {
    const { rssiField, confField, downW, downH } = rfCache;
    const noiseScale = 0.6;
    const NOISE_AMPL = 8;

    for (let py = 0; py < H; py++) {
      for (let px = 0; px < W; px++) {
        const idx = (py * W + px) * 4;

        if (roomMask && roomMask[py * W + px] === 0) {
          buf[idx] = 0; buf[idx+1] = 0; buf[idx+2] = 0; buf[idx+3] = 0;
          continue;
        }

        const fx = (px / W) * downW;
        const fy = (py / H) * downH;

        let r, g, b;
        if (viewMode === 'confidence') {
          const conf = bilinearSample(confField, fx, fy, downW, downH);
          [r, g, b] = confToColor(conf);
        } else {
          const rssiMean = bilinearSample(rssiField, fx, fy, downW, downH);
          const mx = (px + 0.5) * (state.X / W);
          const my = (py + 0.5) * (state.Y / H);
          const ns = simplex.noise3(mx * noiseScale, my * noiseScale, noiseZ);
          const rssi = rssiMean + ns * NOISE_AMPL;
          [r, g, b] = rssiToColor(rssi, state.target);
        }
        buf[idx] = r; buf[idx+1] = g; buf[idx+2] = b; buf[idx+3] = 255;
      }
    }
  } else {
    // No sensors placed — clear to black
    buf.fill(0);
  }

  // Composite: GLB → heatmap → walls → sensors
  if (glbLayer && glbLayer.width > 0) {
    ctx.clearRect(0, 0, W, H);
    ctx.drawImage(glbLayer, 0, 0, W, H);
    const tmp = render._tmp || (render._tmp = document.createElement('canvas'));
    if (tmp.width !== W || tmp.height !== H) { tmp.width = W; tmp.height = H; }
    tmp.getContext('2d').putImageData(imageData, 0, 0);
    ctx.globalAlpha = state.opacity;
    ctx.drawImage(tmp, 0, 0);
    ctx.globalAlpha = 1;
  } else {
    ctx.putImageData(imageData, 0, 0);
  }

  // Wall overlay
  if (showWalls) {
    const all = wallStore.getAll();
    const mToCanvasX = W / state.X;
    const mToCanvasY = H / state.Y;

    const bySource = { detected: [], virtual: [], manual: [] };
    for (const s of all) (bySource[s.source] || bySource.manual).push(s);

    const drawSegs = (segs, style, dash = []) => {
      if (!segs.length) return;
      ctx.setLineDash(dash);
      ctx.strokeStyle = style;
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      for (const s of segs) {
        ctx.moveTo(s.x1 * mToCanvasX, s.y1 * mToCanvasY);
        ctx.lineTo(s.x2 * mToCanvasX, s.y2 * mToCanvasY);
      }
      ctx.stroke();
    };

    drawSegs(bySource.detected, 'rgba(0,229,255,0.9)');
    drawSegs(bySource.virtual,  'rgba(255,64,200,0.8)', [5,4]);
    drawSegs(bySource.manual,   'rgba(255,220,0,0.95)');
    ctx.setLineDash([]);
  }

  // Sensor markers
  ctx.lineWidth = 2;
  for (const sp of sensors) {
    const cx = (sp.x / state.X) * W;
    const cy = (sp.y / state.Y) * H;
    ctx.beginPath();
    ctx.arc(cx, cy, 5, 0, Math.PI * 2);
    ctx.fillStyle = sp.manual ? '#ffffff' : '#4a9eff';
    ctx.fill();
    ctx.strokeStyle = '#000';
    ctx.stroke();
  }
}
```

- [ ] **Step 2: Update `index.html`** — remove `rssiToColor` and `render` functions, add import:

```js
import { render, rssiToColor } from './js/renderer.js';
```

Pass `imageData`, `rfCache: null` (Phase 1 still uses the old RSSI path), `viewMode: 'rssi'`, `showWalls: true`, `wallStore`, `roomMask`, `glbLayer` from `getGLBInfo()`.

- [ ] **Step 3: Verify in browser — heatmap renders correctly**

- [ ] **Step 4: Commit**

```bash
git add js/renderer.js index.html
git commit -m "refactor: extract renderer into js/renderer.js"
```

---

### Task 6: Create `js/ui.js` — thin orchestrator

Move remaining state and orchestration out of `index.html`.

**Files:**
- Create: `js/ui.js`
- Modify: `index.html` (becomes a thin shell)

- [ ] **Step 1: Create `js/ui.js`**

```js
// js/ui.js
import * as THREE from 'three';
import { makeSimplex } from './noise.js';
import { makeWallStore } from './wall-store.js';
import { loadGLB, detectRooms, getGLBInfo } from './room-detector.js';
import { render } from './renderer.js';

const simplex = makeSimplex(42);
export const wallStore = makeWallStore();

// ── State ─────────────────────────────────────────────────────────────────
const state = {};
let sensors = [];
let roomMask = null;
let rooms = [];
let rfCache = null;     // populated in Phase 2
let viewMode = 'rssi'; // 'rssi' | 'confidence'
let showWalls = true;
let noiseZ = 0;
let rfDirty = true;

const canvas = document.getElementById('canvas');
const ctx = canvas.getContext('2d');
let imageData = ctx.createImageData(1, 1);

const $ = id => document.getElementById(id);

// ── Input reading ─────────────────────────────────────────────────────────
function readInputs() {
  state.X       = +$('width').value;
  state.Y       = +$('length').value;
  state.target  = +$('target').value;
  state.A       = +$('ref').value;
  state.nBase   = +$('env').value;
  state.traffic = +$('traffic').value;
  state.scale   = +$('scale').value;
  state.opacity = +$('opacity').value / 100;
  state.sigma   = 7; // Phase 2 adds a slider
  $('v-width').textContent   = state.X;
  $('v-length').textContent  = state.Y;
  $('v-target').textContent  = state.target;
  $('v-ref').textContent     = state.A;
  $('v-traffic').textContent = state.traffic;
  $('v-scale').textContent   = state.scale.toFixed(2);
  $('v-opacity').textContent = Math.round(state.opacity * 100);
}

// ── Sensor grid ───────────────────────────────────────────────────────────
function computeSensorGrid() {
  const n = state.nBase + (state.traffic / 100) * 0.7;
  state.nEff = n;
  const d = Math.pow(10, (state.A - state.target) / (10 * n));
  const s = d * Math.SQRT2;
  state.d = d; state.s = s;

  sensors = sensors.filter(sp => sp.manual); // keep manual sensors
  const { glbScene } = getGLBInfo();

  if (glbScene && rooms.length && roomMask) {
    const W = canvas.width, H = canvas.height;
    const mPerPxX = state.X / W, mPerPxY = state.Y / H;
    for (const room of rooms) {
      const roomW = (room.maxX - room.minX + 1) * mPerPxX;
      const roomH = (room.maxY - room.minY + 1) * mPerPxY;
      const cols  = Math.max(1, Math.ceil(roomW / s));
      const rowsN = Math.max(1, Math.ceil(roomH / s));
      const stepX = roomW / cols, stepY = roomH / rowsN;
      const baseXm = room.minX * mPerPxX, baseYm = room.minY * mPerPxY;
      for (let r = 0; r < rowsN; r++) {
        for (let c = 0; c < cols; c++) {
          const x = baseXm + stepX * (c + 0.5);
          const y = baseYm + stepY * (r + 0.5);
          const px = Math.round(x / mPerPxX), py = Math.round(y / mPerPxY);
          if (px < 0 || py < 0 || px >= W || py >= H) continue;
          if (roomMask[py * W + px] !== room.id) continue;
          sensors.push({ x, y, roomId: room.id, manual: false });
        }
      }
    }
  } else {
    const cols  = Math.max(1, Math.ceil(state.X / s));
    const rowsN = Math.max(1, Math.ceil(state.Y / s));
    const stepX = state.X / cols, stepY = state.Y / rowsN;
    for (let r = 0; r < rowsN; r++) {
      for (let c = 0; c < cols; c++) {
        sensors.push({ x: stepX*(c+0.5), y: stepY*(r+0.5), roomId: null, manual: false });
      }
    }
  }

  $('m-count').textContent = sensors.length;
  $('m-d').textContent = d.toFixed(2);
  $('m-s').textContent = s.toFixed(2);
  $('coords').textContent = sensors
    .map((p, i) => `#${i+1}  (${p.x.toFixed(1)}, ${p.y.toFixed(1)})`)
    .join('\n');

  rfDirty = true;
}

// ── Canvas sizing ─────────────────────────────────────────────────────────
function sizeCanvas() {
  const { glbScene, glbBBoxSize } = getGLBInfo();
  if (glbBBoxSize) {
    state.X = glbBBoxSize.x * state.scale;
    state.Y = glbBBoxSize.z * state.scale;
  }
  const stage = document.getElementById('stage');
  const pad = 40;
  const maxW = stage.clientWidth - pad, maxH = stage.clientHeight - pad;
  const ratio = state.X / state.Y;
  let w = maxW, h = maxW / ratio;
  if (h > maxH) { h = maxH; w = maxH * ratio; }
  const renderW = Math.max(200, Math.min(900, Math.round(w)));
  const renderH = Math.round(renderW / ratio);
  canvas.width  = renderW;
  canvas.height = renderH;
  canvas.style.width  = w + 'px';
  canvas.style.height = h + 'px';
  imageData = ctx.createImageData(renderW, renderH);

  if (glbScene) {
    const mPerPxX = state.X / renderW, mPerPxY = state.Y / renderH;
    ({ roomMask, rooms } = detectRooms({ canvasW: renderW, canvasH: renderH, wallStore, mPerPxX, mPerPxY }));
    renderRoomsList();
  }
}

function renderRoomsList() {
  const W = canvas.width, H = canvas.height;
  const mPerPxX = state.X / W, mPerPxY = state.Y / H;
  const all = wallStore.getAll();
  const detected = all.filter(s => s.source === 'detected').length;
  const virtual  = all.filter(s => s.source === 'virtual').length;
  const header = `walls ${detected}  (virtual ${virtual})   rooms ${rooms.length}\n`;
  if (!rooms.length) { $('rooms-detail').textContent = header + 'No rooms inferred.'; return; }
  const lines = rooms.map(r => {
    const w = (r.maxX - r.minX) * mPerPxX;
    const h = (r.maxY - r.minY) * mPerPxY;
    const areaM2 = r.area * mPerPxX * mPerPxY;
    return `#${r.id}  ${w.toFixed(1)}×${h.toFixed(1)} m   area ${areaM2.toFixed(1)} m²`;
  });
  $('rooms-detail').textContent = header + lines.join('\n');
}

// ── Animation loop ────────────────────────────────────────────────────────
let lastT = performance.now();
function loop(now) {
  const dt = (now - lastT) / 1000;
  lastT = now;
  const speed = 0.05 + (state.traffic / 100) * 0.8;
  noiseZ += dt * speed;

  const { glbLayer } = getGLBInfo();
  render({
    canvas, ctx, imageData,
    rfCache,
    sensors,
    wallStore,
    roomMask,
    state,
    viewMode,
    showWalls,
    noiseZ,
    simplex,
    glbLayer,
  });

  requestAnimationFrame(loop);
}

// ── Event wiring ──────────────────────────────────────────────────────────
function onChange() {
  readInputs();
  sizeCanvas();
  computeSensorGrid();
}

['width','length','target','ref','env','traffic','scale','opacity'].forEach(id =>
  $(id).addEventListener('input', onChange)
);

$('glb').addEventListener('change', async (e) => {
  const file = e.target.files && e.target.files[0];
  if (!file) return;
  $('glb-info').textContent = `Loading ${file.name}…`;
  try {
    const { glbBBoxSize } = await loadGLB(file);
    $('glb-info').textContent =
      `${file.name}: ${glbBBoxSize.x.toFixed(1)} × ${glbBBoxSize.z.toFixed(1)} × ${glbBBoxSize.y.toFixed(1)} (model units)`;
    $('room-block').style.display = 'none';
    $('rooms-list').style.display = '';
    onChange();
  } catch(err) {
    console.error(err);
    $('glb-info').textContent = 'Failed to load GLB.';
  }
});

window.addEventListener('resize', sizeCanvas);

// Bootstrap
readInputs();
computeSensorGrid();
sizeCanvas();
requestAnimationFrame(loop);
```

- [ ] **Step 2: Reduce `index.html` to a thin shell**

Replace the entire `<script type="module">` block with:

```html
<script type="module" src="./js/ui.js"></script>
```

- [ ] **Step 3: Verify in browser — full parity with original**

Test: sliders respond, heatmap animates, GLB upload works, room detection runs, sensor count correct.

- [ ] **Step 4: Commit**

```bash
git add js/ui.js index.html
git commit -m "refactor: extract ui.js; index.html is now a thin shell"
```

---

## Phase 2 — RF Engine

Add physically accurate ray-traced propagation and coverage confidence. Replace the per-pixel RSSI loop with a cached `rfCache`.

---

### Task 7: Create `js/rf-engine.js` with unit tests

**Files:**
- Create: `js/rf-engine.js`
- Create: `tests/test-rf-engine.mjs`

- [ ] **Step 1: Write failing tests**

```js
// tests/test-rf-engine.mjs
import { normalCDF, computeRSSI, computeConfidence } from '../js/rf-engine.js';
import { makeWallStore } from '../js/wall-store.js';

let passed = 0, failed = 0;
function test(name, fn) {
  try { fn(); console.log(`✓ ${name}`); passed++; }
  catch(e) { console.error(`✗ ${name}: ${e.message}`); failed++; }
}
function assert(cond, msg) { if (!cond) throw new Error(msg || 'assertion failed'); }
function assertClose(a, b, tol = 0.5) {
  if (Math.abs(a - b) > tol) throw new Error(`${a} ≠ ${b} (±${tol})`);
}

// normalCDF
test('normalCDF(0) = 0.5', () => { assertClose(normalCDF(0), 0.5, 0.001); });
test('normalCDF(1.645) ≈ 0.95', () => { assertClose(normalCDF(1.645), 0.95, 0.005); });
test('normalCDF(-1.645) ≈ 0.05', () => { assertClose(normalCDF(-1.645), 0.05, 0.005); });
test('normalCDF(large positive) ≈ 1', () => { assertClose(normalCDF(5), 1.0, 0.001); });
test('normalCDF(large negative) ≈ 0', () => { assertClose(normalCDF(-5), 0.0, 0.001); });

// computeRSSI — no walls
test('computeRSSI: sensor at same point → clamped to 0.3m → A - 10n·log10(0.3)', () => {
  const ws = makeWallStore();
  const A = -59, n = 3.3, target = -85;
  // pixel at (0,0)m, sensor at (0,0)m → d=0 → clamped to 0.3m
  const result = computeRSSI(0, 0, [{ x:0, y:0 }], ws, A, n);
  const expected = A - 10 * n * Math.log10(0.3);
  assertClose(result, expected, 0.01);
});

test('computeRSSI: sensor at 1m → A dBm (no walls, n any)', () => {
  const ws = makeWallStore();
  const A = -59, n = 3.3;
  const result = computeRSSI(0, 0, [{ x: 1, y: 0 }], ws, A, n);
  assertClose(result, A, 0.01);
});

test('computeRSSI: sensor at 10m no walls → A - 10n dBm', () => {
  const ws = makeWallStore();
  const A = -59, n = 2.0;
  const result = computeRSSI(0, 0, [{ x: 10, y: 0 }], ws, A, n);
  const expected = A - 10 * n * Math.log10(10); // log10(10)=1 → A - 10n
  assertClose(result, expected, 0.01);
});

test('computeRSSI: concrete wall reduces RSSI by 15 dB', () => {
  const ws = makeWallStore();
  // wall at x=5
  ws.add({ x1:5, y1:-1, x2:5, y2:11, material:'concrete', source:'detected' });
  const A = -59, n = 2.0;
  const noWall = computeRSSI(0, 5, [{ x: 10, y: 5 }], makeWallStore(), A, n);
  const withWall = computeRSSI(0, 5, [{ x: 10, y: 5 }], ws, A, n);
  assertClose(noWall - withWall, 15, 0.01);
});

test('computeRSSI: returns best of two sensors', () => {
  const ws = makeWallStore();
  const A = -59, n = 2.0;
  // sensor1 at 1m, sensor2 at 10m
  const result = computeRSSI(0, 0, [{ x:1, y:0 }, { x:10, y:0 }], ws, A, n);
  assertClose(result, A, 0.01); // best is the near sensor = A
});

// computeConfidence
test('computeConfidence: RSSI far above threshold → near 1.0', () => {
  const conf = computeConfidence(-59, -85, 7);
  assert(conf > 0.99, `expected >0.99, got ${conf}`);
});

test('computeConfidence: RSSI far below threshold → near 0.0', () => {
  const conf = computeConfidence(-120, -85, 7);
  assert(conf < 0.01, `expected <0.01, got ${conf}`);
});

test('computeConfidence: RSSI = threshold → 0.5', () => {
  const conf = computeConfidence(-85, -85, 7);
  assertClose(conf, 0.5, 0.01);
});

console.log(`\n${passed} passed, ${failed} failed`);
if (failed > 0) process.exit(1);
```

- [ ] **Step 2: Run — verify failure**

```bash
node tests/test-rf-engine.mjs
# Expected: Error: Cannot find module '../js/rf-engine.js'
```

- [ ] **Step 3: Create `js/rf-engine.js`**

```js
// js/rf-engine.js

// Abramowitz & Stegun approximation — error < 7.5e-8
export function normalCDF(z) {
  const t = 1 / (1 + 0.2316419 * Math.abs(z));
  const d = 0.3989423 * Math.exp(-z * z / 2);
  const p = d * t * (0.3193815 + t * (-0.3565638 + t * (1.7814779 + t * (-1.8212560 + t * 1.3302744))));
  return z > 0 ? 1 - p : p;
}

// RSSI at (px, py) metres from a set of sensors, with WAF from wallStore.
// Returns the best (highest) RSSI across all sensors.
export function computeRSSI(px, py, sensors, wallStore, A, n) {
  let best = -Infinity;
  for (const sensor of sensors) {
    const dx = px - sensor.x, dy = py - sensor.y;
    const d = Math.max(Math.sqrt(dx*dx + dy*dy), 0.3);
    const waf = wallStore.crossings(px, py, sensor.x, sensor.y);
    const rssi = A - 10 * n * Math.log10(d) - waf;
    if (rssi > best) best = rssi;
  }
  return best;
}

// P(RSSI_actual > threshold) given mean RSSI and shadow fading std-dev sigma.
export function computeConfidence(rssiMean, threshold, sigma) {
  return normalCDF((rssiMean - threshold) / sigma);
}

// Compute the RF field for the full canvas at `downsample` stride.
// Returns { rssiField: Float32Array, confField: Float32Array, downW, downH }.
export function computeField({ sensors, wallStore, state, canvasW, canvasH, downsample = 4 }) {
  const downW = Math.ceil(canvasW / downsample);
  const downH = Math.ceil(canvasH / downsample);
  const rssiField = new Float32Array(downW * downH).fill(-Infinity);
  const confField = new Float32Array(downW * downH).fill(0);

  if (!sensors.length) return { rssiField, confField, downW, downH };

  const { X, Y, A, nEff: n, target: T, sigma = 7 } = state;
  const mPerPxX = X / canvasW;
  const mPerPxY = Y / canvasH;

  for (let dpy = 0; dpy < downH; dpy++) {
    const py = dpy * downsample + downsample * 0.5;
    const my = py * mPerPxY;
    for (let dpx = 0; dpx < downW; dpx++) {
      const px = dpx * downsample + downsample * 0.5;
      const mx = px * mPerPxX;

      const rssi = computeRSSI(mx, my, sensors, wallStore, A, n);
      const idx = dpy * downW + dpx;
      rssiField[idx] = rssi;
      confField[idx] = rssi === -Infinity ? 0 : computeConfidence(rssi, T, sigma);
    }
  }

  return { rssiField, confField, downW, downH };
}

// Area-weighted mean coverage probability (for panel readout).
export function meanCoverage(confField) {
  if (!confField.length) return 0;
  let sum = 0;
  for (let i = 0; i < confField.length; i++) sum += confField[i];
  return sum / confField.length;
}
```

- [ ] **Step 4: Run tests — verify all pass**

```bash
node tests/test-rf-engine.mjs
# Expected: 12 passed, 0 failed
```

- [ ] **Step 5: Commit**

```bash
git add js/rf-engine.js tests/test-rf-engine.mjs
git commit -m "feat: add rf-engine with ray-traced RSSI, WAF, and confidence map"
```

---

### Task 8: Wire rf-engine into ui.js + add confidence panel

**Files:**
- Modify: `js/ui.js`
- Modify: `index.html` (add σ slider + confidence readout + view toggle)

- [ ] **Step 1: Add σ slider and view toggle to `index.html` panel**

After the `<h2>RF Parameters</h2>` block, add:

```html
<div class="field">
  <label>Shadow fading σ (dB) <span class="val" id="v-sigma">7</span></label>
  <input type="range" id="sigma" min="4" max="12" value="7" step="0.5">
</div>
```

After `<h2>Result</h2>`, add a view toggle and coverage readout:

```html
<div style="display:flex;gap:6px;margin-bottom:10px">
  <button id="btn-rssi"  style="flex:1;padding:5px;font-size:11px;background:#2f81f7;color:#fff;border:none;border-radius:4px;cursor:pointer">RSSI</button>
  <button id="btn-conf"  style="flex:1;padding:5px;font-size:11px;background:#0d1117;color:#8b949e;border:1px solid #30363d;border-radius:4px;cursor:pointer">Confidence</button>
</div>
<div id="metrics">
  <div>Sensors required</div>
  <div class="big" id="m-count">0</div>
  <div style="color:var(--muted)">Coverage <span id="m-coverage">—</span></div>
  <div style="color:var(--muted)">Effective radius d = <span id="m-d">0</span> m</div>
  <div style="color:var(--muted)">Grid spacing s = <span id="m-s">0</span> m</div>
  <div id="coords"></div>
</div>
```

- [ ] **Step 2: Update `js/ui.js` — import rf-engine and wire recompute**

Add to the import block at the top:
```js
import { computeField, meanCoverage } from './rf-engine.js';
```

Add `sigma` to `readInputs()`:
```js
state.sigma = +$('sigma').value;
$('v-sigma').textContent = state.sigma;
```

Add `sigma` to the input listener list:
```js
['width','length','target','ref','env','traffic','scale','opacity','sigma'].forEach(id =>
  $(id).addEventListener('input', onChange)
);
```

Replace the `rfDirty` check in the animation loop. In `loop()`, before calling `render()`:
```js
if (rfDirty && sensors.length) {
  rfCache = computeField({
    sensors, wallStore, state,
    canvasW: canvas.width, canvasH: canvas.height,
  });
  const cov = meanCoverage(rfCache.confField);
  $('m-coverage').textContent = `${Math.round(cov * 100)}%`;
  rfDirty = false;
}
```

Add view mode toggle wiring at the end of the event section:
```js
$('btn-rssi').addEventListener('click', () => {
  viewMode = 'rssi';
  $('btn-rssi').style.background = '#2f81f7';  $('btn-rssi').style.color = '#fff'; $('btn-rssi').style.border = 'none';
  $('btn-conf').style.background = '#0d1117';  $('btn-conf').style.color = '#8b949e'; $('btn-conf').style.border = '1px solid #30363d';
});
$('btn-conf').addEventListener('click', () => {
  viewMode = 'confidence';
  $('btn-conf').style.background = '#2f81f7';  $('btn-conf').style.color = '#fff'; $('btn-conf').style.border = 'none';
  $('btn-rssi').style.background = '#0d1117';  $('btn-rssi').style.color = '#8b949e'; $('btn-rssi').style.border = '1px solid #30363d';
});
```

Also set `wallStore.onChange(() => { rfDirty = true; });` near the top of `ui.js` (after `wallStore` is created).

- [ ] **Step 3: Verify in browser**

- Load simulator at http://localhost:8080
- Place the tool in a room (no GLB needed): heatmap should look identical to Phase 1
- Toggle to Confidence view: should show blue→green gradient
- Coverage % should appear in panel
- Adjust σ slider: confidence map updates
- Upload a GLB: walls visible in cyan/magenta; signal should be visibly attenuated in adjacent rooms

- [ ] **Step 4: Commit**

```bash
git add js/ui.js index.html
git commit -m "feat: wire rf-engine; add confidence map toggle and coverage % readout"
```

---

## Phase 3 — Interaction

---

### Task 9: Mode toolbar in panel

**Files:**
- Modify: `index.html`
- Modify: `js/ui.js`

- [ ] **Step 1: Add toolbar HTML to `index.html` panel — above the Floor plan section**

```html
<h2>Edit Mode</h2>
<div id="toolbar" style="display:grid;grid-template-columns:1fr 1fr;gap:6px;margin-bottom:4px">
  <button id="mode-select"  class="mode-btn active-mode">Select</button>
  <button id="mode-place"   class="mode-btn">Place Sensor</button>
  <button id="mode-drawwall" class="mode-btn">Draw Wall</button>
  <button id="mode-erase"   class="mode-btn">Erase Wall</button>
</div>
<div class="field" id="material-row" style="display:none">
  <label>Wall material</label>
  <select id="wall-material">
    <option value="drywall">Drywall (−3 dB)</option>
    <option value="glass">Glass (−2 dB)</option>
    <option value="brick">Brick (−8 dB)</option>
    <option value="concrete">Concrete (−15 dB)</option>
    <option value="metal">Metal (−25 dB)</option>
  </select>
</div>
```

Add to `<style>`:
```css
.mode-btn {
  padding: 5px; font-size: 11px; background: #0d1117; color: #8b949e;
  border: 1px solid #30363d; border-radius: 4px; cursor: pointer;
}
.active-mode { background: #2f81f7; color: #fff; border-color: #2f81f7; }
```

- [ ] **Step 2: Add mode management to `js/ui.js`**

Add near the top (after state declarations):
```js
let canvasMode = 'select'; // 'select' | 'place' | 'drawwall' | 'erase'
```

Add a helper function:
```js
function setMode(mode) {
  canvasMode = mode;
  document.querySelectorAll('.mode-btn').forEach(b => b.classList.remove('active-mode'));
  $(`mode-${mode}`).classList.add('active-mode');
  canvas.style.cursor = mode === 'select' ? 'default' : mode === 'place' ? 'crosshair' : 'crosshair';
  $('material-row').style.display = mode === 'drawwall' ? '' : 'none';
}
```

Wire toolbar buttons in event section:
```js
['select','place','drawwall','erase'].forEach(m =>
  $(`mode-${m}`).addEventListener('click', () => setMode(m))
);
```

- [ ] **Step 3: Verify toolbar renders and buttons toggle correctly**

- [ ] **Step 4: Commit**

```bash
git add index.html js/ui.js
git commit -m "feat: add mode toolbar (Select / Place Sensor / Draw Wall / Erase Wall)"
```

---

### Task 10: Place Sensor + Select/Drag modes

**Files:**
- Modify: `js/ui.js`

- [ ] **Step 1: Add canvas mouse event handlers to `js/ui.js`**

Add state for drag:
```js
let dragSensor = null;  // { sensor, offsetX, offsetY }
let wallDrawStart = null; // { mx, my } for Draw Wall mode
```

Add after toolbar event wiring:
```js
canvas.addEventListener('mousedown', onCanvasMouseDown);
canvas.addEventListener('mousemove', onCanvasMouseMove);
canvas.addEventListener('mouseup',   onCanvasMouseUp);
canvas.addEventListener('contextmenu', onCanvasContextMenu);
document.addEventListener('keydown', onKeyDown);
```

Add the handler functions:
```js
function canvasMToWorld(e) {
  const rect = canvas.getBoundingClientRect();
  const px = (e.clientX - rect.left) * (canvas.width  / rect.width);
  const py = (e.clientY - rect.top)  * (canvas.height / rect.height);
  return { mx: px * (state.X / canvas.width), my: py * (state.Y / canvas.height), px, py };
}

function nearestSensor(mx, my, thresholdM = 1.0) {
  let best = null, bestD = Infinity;
  for (const sp of sensors) {
    const d = Math.hypot(sp.x - mx, sp.y - my);
    if (d < bestD && d < thresholdM) { bestD = d; best = sp; }
  }
  return best;
}

function onCanvasMouseDown(e) {
  e.preventDefault();
  const { mx, my } = canvasMToWorld(e);

  if (canvasMode === 'select') {
    const sp = nearestSensor(mx, my);
    if (sp) {
      dragSensor = { sensor: sp, offsetX: sp.x - mx, offsetY: sp.y - my };
      sensors.forEach(s => s.selected = false);
      sp.selected = true;
    } else {
      sensors.forEach(s => s.selected = false);
    }
    rfDirty = true;
  }

  if (canvasMode === 'place') {
    sensors.push({ x: mx, y: my, roomId: null, manual: true, selected: false });
    $('m-count').textContent = sensors.length;
    rfDirty = true;
  }

  if (canvasMode === 'drawwall') {
    wallDrawStart = { mx, my };
  }

  if (canvasMode === 'erase') {
    eraseNearestWall(mx, my);
  }
}

function onCanvasMouseMove(e) {
  if (canvasMode === 'select' && dragSensor) {
    const { mx, my } = canvasMToWorld(e);
    dragSensor.sensor.x = mx + dragSensor.offsetX;
    dragSensor.sensor.y = my + dragSensor.offsetY;
    rfDirty = true;
  }
}

function onCanvasMouseUp(e) {
  if (canvasMode === 'drawwall' && wallDrawStart) {
    const { mx, my } = canvasMToWorld(e);
    const material = $('wall-material').value;
    // Snap to 5° increments
    const dx = mx - wallDrawStart.mx, dy = my - wallDrawStart.my;
    const angle = Math.round(Math.atan2(dy, dx) / (Math.PI/36)) * (Math.PI/36);
    const len   = Math.hypot(dx, dy);
    const ex = wallDrawStart.mx + Math.cos(angle) * len;
    const ey = wallDrawStart.my + Math.sin(angle) * len;
    wallStore.add({ x1: wallDrawStart.mx, y1: wallDrawStart.my, x2: ex, y2: ey, material, source: 'manual' });
    wallDrawStart = null;
    // Re-detect rooms with updated walls
    redetectRooms();
  }
  dragSensor = null;
}

function onCanvasContextMenu(e) {
  e.preventDefault();
  if (canvasMode === 'select') {
    const { mx, my } = canvasMToWorld(e);
    const sp = nearestSensor(mx, my);
    if (sp) {
      sensors = sensors.filter(s => s !== sp);
      $('m-count').textContent = sensors.length;
      rfDirty = true;
    }
  }
}

function onKeyDown(e) {
  if ((e.key === 'Delete' || e.key === 'Backspace') && canvasMode === 'select') {
    const before = sensors.length;
    sensors = sensors.filter(s => !s.selected);
    if (sensors.length < before) { $('m-count').textContent = sensors.length; rfDirty = true; }
  }
  if ((e.key === 'z' || e.key === 'Z') && (e.ctrlKey || e.metaKey)) {
    // Undo last manual wall
    const manuals = wallStore.getAll().filter(s => s.source === 'manual');
    if (manuals.length) {
      wallStore.remove(manuals[manuals.length - 1].id);
      redetectRooms();
    }
  }
}

function eraseNearestWall(mx, my) {
  const all = wallStore.getAll();
  let best = null, bestD = Infinity;
  const THRESH_M = 1.5;
  for (const s of all) {
    // Distance from point to segment
    const dx = s.x2 - s.x1, dy = s.y2 - s.y1;
    const lenSq = dx*dx + dy*dy;
    const t = lenSq > 0 ? Math.max(0, Math.min(1, ((mx-s.x1)*dx + (my-s.y1)*dy) / lenSq)) : 0;
    const d = Math.hypot(mx - (s.x1 + t*dx), my - (s.y1 + t*dy));
    if (d < bestD && d < THRESH_M) { bestD = d; best = s; }
  }
  if (best) { wallStore.remove(best.id); redetectRooms(); }
}

function redetectRooms() {
  const { glbScene } = getGLBInfo();
  if (!glbScene) return;
  const mPerPxX = state.X / canvas.width, mPerPxY = state.Y / canvas.height;
  ({ roomMask, rooms } = detectRooms({ canvasW: canvas.width, canvasH: canvas.height, wallStore, mPerPxX, mPerPxY }));
  renderRoomsList();
  rfDirty = true;
}
```

- [ ] **Step 2: Verify in browser**

- Switch to "Place Sensor" mode → click on canvas → white circle appears, count increments, heatmap updates
- Switch to "Select" → click sensor → drag to new position → RSSI updates
- Right-click sensor → it disappears
- Select sensor and press Delete → it disappears
- Switch to "Draw Wall" → click start, release at end → yellow wall segment appears, rooms re-detected
- Press Ctrl+Z → last manual wall removed
- Switch to "Erase Wall" → click near a wall → it is removed

- [ ] **Step 3: Commit**

```bash
git add js/ui.js
git commit -m "feat: place sensor, select/drag, draw wall, erase wall, undo"
```

---

## Phase 4 — Optimizer + Export

---

### Task 11: Create `js/optimizer.js` with tests

**Files:**
- Create: `js/optimizer.js`
- Create: `tests/test-optimizer.mjs`

- [ ] **Step 1: Write failing tests**

```js
// tests/test-optimizer.mjs
import { greedyOptimize } from '../js/optimizer.js';
import { makeWallStore } from '../js/wall-store.js';

let passed = 0, failed = 0;
function test(name, fn) {
  try { fn(); console.log(`✓ ${name}`); passed++; }
  catch(e) { console.error(`✗ ${name}: ${e.message}`); failed++; }
}
function assert(cond, msg) { if (!cond) throw new Error(msg || 'assertion failed'); }

function makeState(overrides = {}) {
  return { X:10, Y:10, A:-59, nEff:3.3, target:-85, sigma:7, ...overrides };
}

// Build a simple 100×100 walkable mask (all floor, no walls)
function makeWalkable(W, H) {
  const mask = new Uint16Array(W * H);
  mask.fill(1); // room id = 1 everywhere
  return mask;
}

test('returns an array', () => {
  const ws = makeWallStore();
  const result = greedyOptimize({
    roomMask: makeWalkable(20, 20), canvasW: 20, canvasH: 20,
    wallStore: ws, lockedSensors: [], state: makeState(),
    targetCoverage: 0.9, maxSensors: 10,
  });
  assert(Array.isArray(result), 'should return array');
});

test('places at least one sensor for non-trivial room', () => {
  const ws = makeWallStore();
  const result = greedyOptimize({
    roomMask: makeWalkable(50, 50), canvasW: 50, canvasH: 50,
    wallStore: ws, lockedSensors: [], state: makeState({ X:10, Y:10 }),
    targetCoverage: 0.5, maxSensors: 20,
  });
  assert(result.length >= 1, `expected ≥1 sensor, got ${result.length}`);
});

test('respects maxSensors cap', () => {
  const ws = makeWallStore();
  const result = greedyOptimize({
    roomMask: makeWalkable(100, 100), canvasW: 100, canvasH: 100,
    wallStore: ws, lockedSensors: [], state: makeState({ X:50, Y:50 }),
    targetCoverage: 1.0, maxSensors: 3,
  });
  assert(result.length <= 3, `expected ≤3 sensors, got ${result.length}`);
});

test('locked sensors count toward coverage (fewer auto placed)', () => {
  const ws = makeWallStore();
  const baseResult = greedyOptimize({
    roomMask: makeWalkable(50, 50), canvasW: 50, canvasH: 50,
    wallStore: ws, lockedSensors: [], state: makeState({ X:10, Y:10 }),
    targetCoverage: 0.8, maxSensors: 20,
  });
  const withLocked = greedyOptimize({
    roomMask: makeWalkable(50, 50), canvasW: 50, canvasH: 50,
    wallStore: ws, lockedSensors: [{ x:5, y:5 }], state: makeState({ X:10, Y:10 }),
    targetCoverage: 0.8, maxSensors: 20,
  });
  assert(withLocked.length <= baseResult.length,
    `locked sensor should reduce auto count (${withLocked.length} ≤ ${baseResult.length})`);
});

test('all returned sensors have x and y in metres', () => {
  const ws = makeWallStore();
  const result = greedyOptimize({
    roomMask: makeWalkable(30, 30), canvasW: 30, canvasH: 30,
    wallStore: ws, lockedSensors: [], state: makeState({ X:6, Y:6 }),
    targetCoverage: 0.5, maxSensors: 5,
  });
  for (const s of result) {
    assert(typeof s.x === 'number' && s.x >= 0 && s.x <= 6, `x out of range: ${s.x}`);
    assert(typeof s.y === 'number' && s.y >= 0 && s.y <= 6, `y out of range: ${s.y}`);
  }
});

console.log(`\n${passed} passed, ${failed} failed`);
if (failed > 0) process.exit(1);
```

- [ ] **Step 2: Run — verify failure**

```bash
node tests/test-optimizer.mjs
# Expected: Error: Cannot find module '../js/optimizer.js'
```

- [ ] **Step 3: Create `js/optimizer.js`**

```js
// js/optimizer.js
import { computeRSSI, computeConfidence } from './rf-engine.js';

// Greedy coverage-maximization sensor placement.
// Parameters:
//   roomMask    Uint16Array (canvasW × canvasH) — 0=wall, ≥1=room id
//   canvasW/H   canvas pixel dimensions
//   wallStore   wall geometry for WAF computation
//   lockedSensors  [{ x, y }] in metres — treated as already placed
//   state       { X, Y, A, nEff, target, sigma }
//   targetCoverage  fraction [0,1]
//   maxSensors  hard cap on returned sensors (excludes locked)
//
// Returns array of new sensors [{ x, y, manual:false }] in metres.

export function greedyOptimize({
  roomMask, canvasW, canvasH,
  wallStore, lockedSensors,
  state, targetCoverage = 0.95, maxSensors = 100,
}) {
  const { X, Y, A, nEff: n, target: T, sigma = 7 } = state;
  const mPerPxX = X / canvasW, mPerPxY = Y / canvasH;

  // Candidate grid: every 2 pixels on the walkable mask
  const STRIDE = 2;
  const candidates = [];
  for (let py = 0; py < canvasH; py += STRIDE) {
    for (let px = 0; px < canvasW; px += STRIDE) {
      if (roomMask[py * canvasW + px] > 0) {
        candidates.push({
          mx: (px + 0.5) * mPerPxX,
          my: (py + 0.5) * mPerPxY,
        });
      }
    }
  }

  // Pixel-level evaluation grid (every 4px for speed)
  const EVAL_STRIDE = 4;
  const evalPixels = [];
  for (let py = 0; py < canvasH; py += EVAL_STRIDE) {
    for (let px = 0; px < canvasW; px += EVAL_STRIDE) {
      if (roomMask[py * canvasW + px] > 0) {
        evalPixels.push({ mx: (px+0.5)*mPerPxX, my: (py+0.5)*mPerPxY });
      }
    }
  }

  const totalPixels = evalPixels.length;
  if (!totalPixels) return [];

  // Coverage state per eval pixel: best RSSI seen so far from any placed sensor
  const bestRSSI = new Float32Array(totalPixels).fill(-Infinity);

  // Pre-apply locked sensors
  for (const ls of lockedSensors) {
    for (let i = 0; i < evalPixels.length; i++) {
      const { mx, my } = evalPixels[i];
      const waf = wallStore.crossings(mx, my, ls.x, ls.y);
      const dx = mx - ls.x, dy = my - ls.y;
      const d = Math.max(Math.sqrt(dx*dx + dy*dy), 0.3);
      const rssi = A - 10 * n * Math.log10(d) - waf;
      if (rssi > bestRSSI[i]) bestRSSI[i] = rssi;
    }
  }

  const isCovered = (rssi) => computeConfidence(rssi, T, sigma) >= 0.5;
  const coveredCount = () => { let c = 0; for (let i = 0; i < bestRSSI.length; i++) if (isCovered(bestRSSI[i])) c++; return c; };

  const placed = [];

  while (placed.length < maxSensors) {
    // Check current coverage
    if (coveredCount() / totalPixels >= targetCoverage) break;

    // Find candidate that covers the most currently uncovered pixels
    let bestCand = null, bestGain = -1;
    for (const cand of candidates) {
      let gain = 0;
      for (let i = 0; i < evalPixels.length; i++) {
        if (isCovered(bestRSSI[i])) continue; // already covered
        const { mx, my } = evalPixels[i];
        const waf = wallStore.crossings(mx, my, cand.mx, cand.my);
        const dx = mx - cand.mx, dy = my - cand.my;
        const d = Math.max(Math.sqrt(dx*dx + dy*dy), 0.3);
        const rssi = A - 10 * n * Math.log10(d) - waf;
        if (isCovered(rssi)) gain++;
      }
      if (gain > bestGain) { bestGain = gain; bestCand = cand; }
    }

    if (!bestCand || bestGain === 0) break;

    // Place the best candidate and update bestRSSI
    placed.push({ x: bestCand.mx, y: bestCand.my, manual: false });
    for (let i = 0; i < evalPixels.length; i++) {
      const { mx, my } = evalPixels[i];
      const waf = wallStore.crossings(mx, my, bestCand.mx, bestCand.my);
      const dx = mx - bestCand.mx, dy = my - bestCand.my;
      const d = Math.max(Math.sqrt(dx*dx + dy*dy), 0.3);
      const rssi = A - 10 * n * Math.log10(d) - waf;
      if (rssi > bestRSSI[i]) bestRSSI[i] = rssi;
    }

    // Remove placed candidate from future consideration
    const idx = candidates.indexOf(bestCand);
    if (idx !== -1) candidates.splice(idx, 1);
  }

  return placed;
}
```

- [ ] **Step 4: Run tests — verify all pass**

```bash
node tests/test-optimizer.mjs
# Expected: 5 passed, 0 failed
```

- [ ] **Step 5: Commit**

```bash
git add js/optimizer.js tests/test-optimizer.mjs
git commit -m "feat: greedy coverage-maximization optimizer with tests"
```

---

### Task 12: Wire optimizer into UI

**Files:**
- Modify: `index.html`
- Modify: `js/ui.js`

- [ ] **Step 1: Add optimizer controls to `index.html` panel — before `<h2>Result</h2>`**

```html
<h2>Optimizer</h2>
<div class="field">
  <label>Target coverage % <span class="val" id="v-covtarget">95</span></label>
  <input type="range" id="covtarget" min="50" max="100" value="95" step="1">
</div>
<div class="field">
  <label>Max sensors</label>
  <input type="number" id="maxsensors" value="50" min="1" max="500" style="width:100%">
</div>
<div style="display:flex;gap:6px;margin-bottom:4px">
  <button id="btn-optimize"   style="flex:1;padding:6px;font-size:11px;background:#26c281;color:#fff;border:none;border-radius:4px;cursor:pointer">Run Optimizer</button>
  <button id="btn-clearauto"  style="flex:1;padding:6px;font-size:11px;background:#0d1117;color:#8b949e;border:1px solid #30363d;border-radius:4px;cursor:pointer">Clear Auto</button>
</div>
```

- [ ] **Step 2: Update `js/ui.js` — import and wire optimizer**

Add import:
```js
import { greedyOptimize } from './optimizer.js';
```

Add listener for `covtarget` slider in the `readInputs` section:
```js
$('covtarget').addEventListener('input', () => {
  $('v-covtarget').textContent = $('covtarget').value;
});
```

Add optimizer button handlers in the event section:
```js
$('btn-optimize').addEventListener('click', () => {
  if (!roomMask) { alert('Load a floor plan first.'); return; }
  const lockedSensors = sensors.filter(s => s.manual);
  const newSensors = greedyOptimize({
    roomMask, canvasW: canvas.width, canvasH: canvas.height,
    wallStore, lockedSensors,
    state,
    targetCoverage: +$('covtarget').value / 100,
    maxSensors: +$('maxsensors').value,
  });
  // Replace auto sensors
  sensors = [...lockedSensors, ...newSensors];
  $('m-count').textContent = sensors.length;
  rfDirty = true;
});

$('btn-clearauto').addEventListener('click', () => {
  sensors = sensors.filter(s => s.manual);
  $('m-count').textContent = sensors.length;
  rfDirty = true;
});
```

- [ ] **Step 3: Verify in browser**

- Load a GLB, switch to Confidence mode
- Click "Run Optimizer" — auto sensors (blue dots) appear, coverage % updates
- Manually place a sensor (Place mode), then run optimizer — white manual sensor stays, blue auto sensors fill remaining coverage
- "Clear Auto" removes blue sensors, leaves white manual sensor

- [ ] **Step 4: Commit**

```bash
git add index.html js/ui.js
git commit -m "feat: wire optimizer into UI with Run/Clear Auto controls"
```

---

### Task 13: Export (JSON, CSV, PNG)

**Files:**
- Modify: `index.html`
- Modify: `js/ui.js`

- [ ] **Step 1: Add export buttons to `index.html` — below `<h2>Result</h2>` block**

```html
<h2>Export</h2>
<div style="display:flex;gap:6px">
  <button id="btn-json" style="flex:1;padding:5px;font-size:11px;background:#0d1117;color:#8b949e;border:1px solid #30363d;border-radius:4px;cursor:pointer">JSON</button>
  <button id="btn-csv"  style="flex:1;padding:5px;font-size:11px;background:#0d1117;color:#8b949e;border:1px solid #30363d;border-radius:4px;cursor:pointer">CSV</button>
  <button id="btn-png"  style="flex:1;padding:5px;font-size:11px;background:#0d1117;color:#8b949e;border:1px solid #30363d;border-radius:4px;cursor:pointer">PNG</button>
</div>
```

- [ ] **Step 2: Add export handlers to `js/ui.js`**

```js
function downloadBlob(blob, filename) {
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url; a.download = filename; a.click();
  URL.revokeObjectURL(url);
}

$('btn-json').addEventListener('click', () => {
  const coverage = rfCache ? Math.round((rfCache.confField.reduce((s,v)=>s+v,0)/rfCache.confField.length)*100) : null;
  const payload = {
    generated: new Date().toISOString(),
    rfParams: { A: state.A, nBase: state.nBase, nEff: state.nEff, target: state.target, sigma: state.sigma },
    roomDimensions: { widthM: state.X, heightM: state.Y },
    coveragePercent: coverage,
    sensors: sensors.map((s, i) => ({
      id: i + 1,
      x: parseFloat(s.x.toFixed(3)),
      y: parseFloat(s.y.toFixed(3)),
      manual: !!s.manual,
      floorIndex: 0,
    })),
  };
  downloadBlob(new Blob([JSON.stringify(payload, null, 2)], { type: 'application/json' }), 'ble-coverage.json');
});

$('btn-csv').addEventListener('click', () => {
  const rows = [
    'id,x_m,y_m,manual,floor_index',
    ...sensors.map((s, i) =>
      `${i+1},${s.x.toFixed(3)},${s.y.toFixed(3)},${s.manual ? 1 : 0},0`
    ),
  ];
  downloadBlob(new Blob([rows.join('\n')], { type: 'text/csv' }), 'ble-coverage.csv');
});

$('btn-png').addEventListener('click', () => {
  canvas.toBlob(blob => {
    if (blob) downloadBlob(blob, 'ble-coverage.png');
  });
});
```

- [ ] **Step 3: Verify in browser**

- Click JSON → file downloads; open and confirm sensor coords, RF params, coverage % are present
- Click CSV → file downloads; open and confirm one row per sensor with correct values
- Click PNG → file downloads; open and confirm it matches the current canvas view

- [ ] **Step 4: Commit**

```bash
git add index.html js/ui.js
git commit -m "feat: export JSON, CSV, and PNG"
```

---

### Task 14: Multi-floor stub + final cleanup

**Files:**
- Modify: `index.html`
- Modify: `js/ui.js`

- [ ] **Step 1: Add floor index to sensor data model and panel stub**

Add to panel in `index.html` (below export section):
```html
<h2>Floors</h2>
<div style="font-size:11px;color:var(--muted)">Floor 1 of 1
  <button disabled style="margin-left:8px;font-size:10px;opacity:0.4">+ Add Floor</button>
</div>
```

- [ ] **Step 2: Ensure all sensor objects carry `floorIndex: 0`**

In `js/ui.js`, update every place sensors are created to include `floorIndex: 0`:

In `computeSensorGrid()`:
```js
sensors.push({ x: stepX*(c+0.5), y: stepY*(r+0.5), roomId: null, manual: false, floorIndex: 0 });
// and the GLB path:
sensors.push({ x, y, roomId: room.id, manual: false, floorIndex: 0 });
```

In `onCanvasMouseDown` place mode:
```js
sensors.push({ x: mx, y: my, roomId: null, manual: true, selected: false, floorIndex: 0 });
```

In optimizer result spread: the `greedyOptimize` return already has `manual: false`; add spread:
```js
sensors = [...lockedSensors, ...newSensors.map(s => ({ ...s, floorIndex: 0 }))];
```

- [ ] **Step 3: Verify nothing is broken**

Full smoke test:
1. Load simulator at http://localhost:8080
2. Default rectangle: sliders update heatmap, sensors count correct
3. Switch to Confidence: blue→green gradient appears, coverage % shown
4. Upload a GLB: walls detected, rooms listed, sensors placed per-room
5. Draw a manual wall → rooms re-detected, RF updates
6. Erase a wall → rooms re-detected, RF updates
7. Place sensor manually → Ctrl+Z removes last wall (not sensor, as designed)
8. Run Optimizer → blue sensors appear, coverage reaches target %
9. Export JSON/CSV/PNG → files download with correct content

- [ ] **Step 4: Final commit**

```bash
git add index.html js/ui.js
git commit -m "feat: multi-floor data stub; floorIndex:0 on all sensors"
```

---

## Self-Review

### Spec coverage check

| Spec requirement | Covered by |
|---|---|
| ES modules, no build step | Task 1–6 (importmap, python dev server) |
| Wall-store in metre coords | Task 3 |
| WAF_DB with 5 materials | Task 3 |
| Ray casting with segment intersection | Task 3 (`segIntersect`), Task 7 (`computeRSSI`) |
| RSSI = A − 10n·log10(d) − ΣWAF | Task 7 (`computeRSSI`) |
| Coverage confidence P(coverage) = Φ(...) | Task 7 (`normalCDF`, `computeConfidence`) |
| AABB pre-filter for performance | Task 3 (`wallStore.crossings`) |
| 4× downsample with bilinear interp | Task 7 (`computeField`), Task 5 (`bilinearSample`) |
| Confidence map (blue→green) | Task 5 (`confToColor`), Task 8 |
| σ slider (default 7, range 4–12) | Task 8 |
| Coverage % panel readout | Task 8 (`meanCoverage`) |
| Room detector: extracted + wall-store integration | Task 4 |
| Manual walls trigger room re-detection | Task 10 (`redetectRooms`) |
| Select / Place / Draw Wall / Erase modes | Tasks 9–10 |
| Wall snap to 5° increments | Task 10 (mouseup handler) |
| Ctrl+Z undo last manual wall | Task 10 (`onKeyDown`) |
| Delete key removes selected sensor | Task 10 (`onKeyDown`) |
| Drag sensors to reposition | Task 10 (`onCanvasMouseMove`) |
| Wall colour by source (cyan/magenta/yellow) | Task 5 (`render` wall overlay) |
| Manual sensors white, auto sensors blue | Task 5, Task 10 (`manual: true`) |
| Greedy optimizer with locked anchors | Task 11 |
| Target coverage % and max sensors UI | Task 12 |
| Run Optimizer / Clear Auto buttons | Task 12 |
| Export JSON with metadata | Task 13 |
| Export CSV | Task 13 |
| Export PNG | Task 13 |
| Multi-floor stub (data model, disabled UI) | Task 14 |

All spec requirements covered. ✓

### Type consistency check

- `wallStore.crossings(x1,y1,x2,y2)` — used consistently in `rf-engine.js` and `optimizer.js` ✓
- `sensor` shape `{ x, y, manual, floorIndex, roomId?, selected? }` — consistent across `ui.js`, `optimizer.js`, export handlers ✓
- `rfCache` shape `{ rssiField, confField, downW, downH }` — produced by `computeField`, consumed by `renderer.js` ✓
- `state` always includes `{ X, Y, A, nEff, target, sigma, opacity }` before `computeField` is called ✓
- `detectRooms` returns `{ roomMask: Uint16Array, rooms: [{id,minX,maxX,minY,maxY,area}] }` — consumed in `ui.js` ✓
