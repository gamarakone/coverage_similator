// js/optimizer.js
import { computeConfidence } from './rf-engine.js';

// Greedy coverage-maximization sensor placement.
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
        candidates.push({ mx: (px + 0.5) * mPerPxX, my: (py + 0.5) * mPerPxY });
      }
    }
  }

  // Pixel-level evaluation grid (every 4px for speed)
  const EVAL_STRIDE = 4;
  const evalPixels = [];
  for (let py = 0; py < canvasH; py += EVAL_STRIDE) {
    for (let px = 0; px < canvasW; px += EVAL_STRIDE) {
      if (roomMask[py * canvasW + px] > 0) {
        evalPixels.push({ mx: (px + 0.5) * mPerPxX, my: (py + 0.5) * mPerPxY });
      }
    }
  }

  const totalPixels = evalPixels.length;
  if (!totalPixels) return [];

  const bestRSSI = new Float32Array(totalPixels).fill(-Infinity);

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
    if (coveredCount() / totalPixels >= targetCoverage) break;

    let bestCand = null, bestGain = -1;
    for (const cand of candidates) {
      let gain = 0;
      for (let i = 0; i < evalPixels.length; i++) {
        if (isCovered(bestRSSI[i])) continue;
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

    placed.push({ x: bestCand.mx, y: bestCand.my, manual: false });
    for (let i = 0; i < evalPixels.length; i++) {
      const { mx, my } = evalPixels[i];
      const waf = wallStore.crossings(mx, my, bestCand.mx, bestCand.my);
      const dx = mx - bestCand.mx, dy = my - bestCand.my;
      const d = Math.max(Math.sqrt(dx*dx + dy*dy), 0.3);
      const rssi = A - 10 * n * Math.log10(d) - waf;
      if (rssi > bestRSSI[i]) bestRSSI[i] = rssi;
    }

    const idx = candidates.indexOf(bestCand);
    if (idx !== -1) candidates.splice(idx, 1);
  }

  return placed;
}
