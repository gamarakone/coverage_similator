// js/renderer.js
let _tmp = null;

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
  const r = 0;
  const g = Math.round(p * 220);
  const b = Math.round((1 - p) * 200);
  return [r, g, b];
}

function bilinearSample(field, fx, fy, downW, downH) {
  const x0 = Math.floor(fx), y0 = Math.floor(fy);
  const x1 = Math.min(x0 + 1, downW - 1), y1 = Math.min(y0 + 1, downH - 1);
  const tx = fx - x0, ty = fy - y0;
  const v00 = field[y0 * downW + x0], v10 = field[y0 * downW + x1];
  const v01 = field[y1 * downW + x0], v11 = field[y1 * downW + x1];
  return (v00*(1-tx)*(1-ty) + v10*tx*(1-ty) + v01*(1-tx)*ty + v11*tx*ty);
}

// Main render function.
// imagePrefilled=true: skip pixel loop, imageData is already filled by caller.
// imagePrefilled=false (default): fill pixels from rfCache or clear to black.
export function render({
  canvas, ctx, imageData,
  rfCache,
  sensors,
  wallStore,
  roomMask,
  state,
  viewMode = 'rssi',
  showWalls = true,
  noiseZ = 0,
  simplex,
  glbLayer,
  imagePrefilled = false,
}) {
  const W = canvas.width, H = canvas.height;
  const buf = imageData.data;

  if (!imagePrefilled) {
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
            const ns = simplex ? simplex.noise3(mx * noiseScale, my * noiseScale, noiseZ) : 0;
            const rssi = rssiMean + ns * NOISE_AMPL;
            [r, g, b] = rssiToColor(rssi, state?.target ?? -70);
          }
          buf[idx] = r; buf[idx+1] = g; buf[idx+2] = b; buf[idx+3] = 255;
        }
      }
    } else {
      buf.fill(0);
    }
  }

  // Composite: GLB plan → heatmap → walls → sensors
  if (glbLayer && glbLayer.width > 0) {
    ctx.clearRect(0, 0, W, H);
    ctx.drawImage(glbLayer, 0, 0, W, H);
    if (!_tmp) _tmp = document.createElement('canvas');
    const tmp = _tmp;
    if (tmp.width !== W || tmp.height !== H) { tmp.width = W; tmp.height = H; }
    tmp.getContext('2d').putImageData(imageData, 0, 0);
    ctx.globalAlpha = state.opacity;
    ctx.drawImage(tmp, 0, 0);
    ctx.globalAlpha = 1;
  } else {
    ctx.putImageData(imageData, 0, 0);
  }

  // Wall overlay
  if (showWalls && wallStore) {
    const all = wallStore.getAll();
    const mToCanvasX = W / state.X;
    const mToCanvasY = H / state.Y;
    const bySource = { detected: [], virtual: [], manual: [] };
    for (const s of all) (bySource[s.source] || bySource.manual).push(s);

    const drawSegs = (segs, style, dash = []) => {
      if (!segs.length) return;
      ctx.setLineDash(dash);
      ctx.strokeStyle = style;
      ctx.lineWidth = 2;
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
    ctx.arc(cx, cy, 6, 0, Math.PI * 2);
    ctx.fillStyle = sp.manual ? '#ffffff' : '#4a9eff';
    ctx.fill();
    ctx.strokeStyle = '#000';
    ctx.stroke();
    ctx.fillStyle = '#fff';
    ctx.font = '10px sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText(sp.label ?? '', cx, cy - 9);
  }
}
