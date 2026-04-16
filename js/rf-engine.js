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
  if (sigma <= 0) return rssiMean >= threshold ? 1 : 0;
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
