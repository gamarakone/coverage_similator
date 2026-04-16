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
  src[2 * W + 2] = 1;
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
  for (let x = 2; x <= 7; x++) bin[1*W+x] = 1;
  const runs = scanRuns(bin, W, H, 'h', 5);
  assert(runs.length === 1);
  assert(runs[0].y === 1 && runs[0].x1 === 2 && runs[0].x2 === 7);
});

test('scanRuns horizontal: skips run shorter than minLen', () => {
  const W = 10, H = 3;
  const bin = new Uint8Array(W * H);
  for (let x = 2; x <= 4; x++) bin[1*W+x] = 1;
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
    { y: 6, x1: 0, x2: 8 },
  ];
  const merged = mergeCollinear(runs, 'h', 2, 2);
  assert(merged.length === 1, `expected 1 merged run, got ${merged.length}`);
});

test('mergeCollinear: joins collinear h-runs separated by small gap', () => {
  const runs = [
    { y: 5, x1: 0, x2: 5 },
    { y: 5, x1: 7, x2: 12 },
  ];
  const merged = mergeCollinear(runs, 'h', 0, 3);
  assert(merged.length === 1);
  assert(merged[0].x1 === 0 && merged[0].x2 === 12);
});

// dedupePoints
test('dedupePoints: removes point within radius', () => {
  const pts = [
    { x:10, y:10, kind:'endpoint' },
    { x:12, y:10, kind:'endpoint' },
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
  for (let x = 0; x < W; x++) bin[10*W+x] = 1;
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
