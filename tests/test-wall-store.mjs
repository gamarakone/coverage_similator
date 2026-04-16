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
  assert(segIntersect(0,5, 10,5, 5,0, 5,10));
});

test('segIntersect: parallel horizontal segments do not cross', () => {
  assert(!segIntersect(0,0, 10,0, 0,2, 10,2));
});

test('segIntersect: non-overlapping collinear segments do not cross', () => {
  assert(!segIntersect(0,0, 3,0, 5,0, 10,0));
});

test('segIntersect: ray starting exactly on wall endpoint does not register (t≈0)', () => {
  assert(!segIntersect(5,0, 5,10, 0,0, 10,0));
});

test('segIntersect: diagonal crossing', () => {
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
  ws.add({ x1:3, y1:0, x2:3, y2:10, material:'drywall', source:'detected' });
  ws.add({ x1:7, y1:0, x2:7, y2:10, material:'glass',   source:'detected' });
  assertClose(ws.crossings(0,5, 10,5), 5);
});

test('crossings: parallel wall not crossed → 0 dB', () => {
  const ws = makeWallStore();
  ws.add({ x1:0, y1:8, x2:10, y2:8, material:'concrete', source:'detected' });
  assertClose(ws.crossings(0,5, 10,5), 0);
});

test('onChange fires on add and remove', () => {
  const ws = makeWallStore();
  let count = 0;
  const unsub = ws.onChange(() => count++);
  const id = ws.add({ x1:0, y1:0, x2:1, y2:0, material:'drywall', source:'manual' });
  ws.remove(id);
  assert(count === 2, `expected 2 notifications, got ${count}`);
  // verify disposer works
  unsub();
  ws.add({ x1:0, y1:0, x2:1, y2:0, material:'drywall', source:'manual' });
  assert(count === 2, `listener should not fire after unsubscribe, got ${count}`);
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
