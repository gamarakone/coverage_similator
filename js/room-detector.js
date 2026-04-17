// js/room-detector.js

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
let _glbLayer = null;
let _glbRenderer = null;
let _THREE = null;

function _getGlbLayer() {
  if (!_glbLayer) _glbLayer = document.createElement('canvas');
  return _glbLayer;
}

async function _getThree() {
  if (_THREE) return _THREE;
  _THREE = await import('three');
  return _THREE;
}

export async function loadGLB(file) {
  const THREE = await _getThree();
  const { GLTFLoader } = await import('three/addons/loaders/GLTFLoader.js');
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
      _rasterize(THREE);
      resolve({ glbScene: scene, glbBBoxSize: size, glbLayer: _getGlbLayer() });
    }, undefined, reject);
  });
}

function _rasterize(THREE) {
  if (!_glbScene || !_glbBBoxSize) return;
  const W = 1024;
  const aspect = _glbBBoxSize.x / _glbBBoxSize.z;
  const H = Math.round(W / aspect);
  if (!_glbRenderer) {
    _glbRenderer = new THREE.WebGLRenderer({
      canvas: _getGlbLayer(), antialias: true, alpha: true, preserveDrawingBuffer: true,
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

// ── Room detection (browser-only) ─────────────────────────────────────────
// Clears 'detected' and 'virtual' entries from wallStore, then re-populates
// from the GLB render. Walls stored in METRE coordinates.
// Returns { roomMask: Uint16Array, rooms: [{id,minX,maxX,minY,maxY,area}] }

export function detectRooms({ canvasW, canvasH, wallStore, mPerPxX, mPerPxY }) {
  wallStore.clearSource('detected');
  wallStore.clearSource('virtual');

  if (!_glbScene || !_getGlbLayer().width) return { roomMask: null, rooms: [] };

  const W = canvasW, H = canvasH;
  const off = document.createElement('canvas');
  off.width = W; off.height = H;
  const octx = off.getContext('2d');
  octx.drawImage(_getGlbLayer(), 0, 0, W, H);
  const data = octx.getImageData(0, 0, W, H).data;
  const bin = new Uint8Array(W * H);
  for (let i = 0; i < W * H; i++) bin[i] = data[i*4 + 3] > 30 ? 1 : 0;

  // Two dilation passes close wall gaps better for complex buildings
  const binClosed = dilate1(dilate1(bin, W, H), W, H);

  const minLen = Math.max(6, Math.round(Math.min(W, H) * 0.015));
  const hRaw = scanRuns(binClosed, W, H, 'h', minLen);
  const vRaw = scanRuns(binClosed, W, H, 'v', minLen);
  const hSegs = mergeCollinear(hRaw, 'h', 6, 10);
  const vSegs = mergeCollinear(vRaw, 'v', 6, 10);

  for (const s of hSegs) {
    wallStore.add({ x1: s.x1*mPerPxX, y1: s.y*mPerPxY, x2: s.x2*mPerPxX, y2: s.y*mPerPxY, material: 'drywall', source: 'detected' });
  }
  for (const s of vSegs) {
    wallStore.add({ x1: s.x*mPerPxX, y1: s.y1*mPerPxY, x2: s.x*mPerPxX, y2: s.y2*mPerPxY, material: 'drywall', source: 'detected' });
  }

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

  const minArea = Math.max(50, W * H * 0.0005);
  // Only filter the largest edge-touching region (exterior space).
  // Interior rooms against outer walls still touch the edge and must be kept.
  const edgeCandidates = found.filter(r => r.touchesEdge);
  const exterior = edgeCandidates.length
    ? edgeCandidates.reduce((max, r) => r.area > max.area ? r : max)
    : null;
  const kept = found.filter(r => r.id !== exterior?.id && r.area >= minArea);
  const remap = new Uint16Array(nextId + 1);
  kept.forEach((r, i) => { remap[r.id] = i + 1; });
  for (let i = 0; i < visited.length; i++) visited[i] = remap[visited[i]];

  const rooms = kept.map((r, i) => ({ ...r, id: i + 1 }));
  return { roomMask: visited, rooms };
}

export function getGLBInfo() {
  return { glbScene: _glbScene, glbBBoxSize: _glbBBoxSize, glbLayer: _getGlbLayer() };
}
