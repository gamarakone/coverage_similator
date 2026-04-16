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

function makeWalkable(W, H) {
  const mask = new Uint16Array(W * H);
  mask.fill(1);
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

test('all returned sensors have x and y in metres within bounds', () => {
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
