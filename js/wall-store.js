// js/wall-store.js

export const WAF_DB = Object.freeze({
  drywall:  3,
  glass:    2,
  brick:    8,
  concrete: 15,
  metal:    25,
});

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

    onChange(cb) {
      _listeners.push(cb);
      return () => { _listeners.splice(_listeners.indexOf(cb), 1); };
    },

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
          const loss = WAF_DB[s.material];
          if (loss === undefined) { console.warn(`wall-store: unknown material "${s.material}", treating as 0 dB`); }
          waf += loss || 0;
        }
      }
      return waf;
    },
  };
}
