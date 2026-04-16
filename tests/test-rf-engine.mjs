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
  const A = -59, n = 3.3;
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
  const expected = A - 10 * n * Math.log10(10);
  assertClose(result, expected, 0.01);
});

test('computeRSSI: concrete wall reduces RSSI by 15 dB', () => {
  const ws = makeWallStore();
  ws.add({ x1:5, y1:-1, x2:5, y2:11, material:'concrete', source:'detected' });
  const A = -59, n = 2.0;
  const noWall = computeRSSI(0, 5, [{ x: 10, y: 5 }], makeWallStore(), A, n);
  const withWall = computeRSSI(0, 5, [{ x: 10, y: 5 }], ws, A, n);
  assertClose(noWall - withWall, 15, 0.01);
});

test('computeRSSI: returns best of two sensors', () => {
  const ws = makeWallStore();
  const A = -59, n = 2.0;
  const result = computeRSSI(0, 0, [{ x:1, y:0 }, { x:10, y:0 }], ws, A, n);
  assertClose(result, A, 0.01);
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
