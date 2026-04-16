import * as THREE from 'three';
import { makeSimplex } from './noise.js';
import { makeWallStore } from './wall-store.js';
import { loadGLB, detectRooms, getGLBInfo } from './room-detector.js';
import { render, rssiToColor } from './renderer.js';

const simplex = makeSimplex(42);
export const wallStore = makeWallStore();

const state = {};
let sensors = [];
let roomMask = null;
let rooms = [];
let rfCache = null;      // Phase 2 stub
let viewMode = 'rssi';   // 'rssi' | 'confidence'
let showWalls = true;
let noiseZ = 0;
let rfDirty = true;

const canvas = document.getElementById('canvas');
const ctx = canvas.getContext('2d');
let imageData = ctx.createImageData(1, 1);

const $ = id => document.getElementById(id);

function readInputs() {
  state.X       = +$('width').value;
  state.Y       = +$('length').value;
  state.target  = +$('target').value;
  state.A       = +$('ref').value;
  state.nBase   = +$('env').value;
  state.traffic = +$('traffic').value;
  state.scale   = +$('scale').value;
  state.opacity = +$('opacity').value / 100;
  $('v-width').textContent   = state.X;
  $('v-length').textContent  = state.Y;
  $('v-target').textContent  = state.target;
  $('v-ref').textContent     = state.A;
  $('v-traffic').textContent = state.traffic;
  $('v-scale').textContent   = state.scale.toFixed(2);
  $('v-opacity').textContent = Math.round(state.opacity * 100);
}

function computeSensorGrid() {
  const n = state.nBase + (state.traffic / 100) * 0.7;
  state.nEff = n;

  const d = Math.pow(10, (state.A - state.target) / (10 * n));
  const s = d * Math.SQRT2;
  state.d = d;
  state.s = s;

  sensors = sensors.filter(sp => sp.manual);

  if (getGLBInfo().glbScene && rooms.length && roomMask) {
    const W = canvas.width, H = canvas.height;
    const mPerPxX = state.X / W, mPerPxY = state.Y / H;
    for (const room of rooms) {
      const roomW = (room.maxX - room.minX + 1) * mPerPxX;
      const roomH = (room.maxY - room.minY + 1) * mPerPxY;
      const cols = Math.max(1, Math.ceil(roomW / s));
      const rowsN = Math.max(1, Math.ceil(roomH / s));
      const stepX = roomW / cols;
      const stepY = roomH / rowsN;
      const baseXm = room.minX * mPerPxX;
      const baseYm = room.minY * mPerPxY;
      for (let r = 0; r < rowsN; r++) {
        for (let c = 0; c < cols; c++) {
          const x = baseXm + stepX * (c + 0.5);
          const y = baseYm + stepY * (r + 0.5);
          const px = Math.round(x / mPerPxX);
          const py = Math.round(y / mPerPxY);
          if (px < 0 || py < 0 || px >= W || py >= H) continue;
          if (roomMask[py * W + px] !== room.id) continue;
          sensors.push({ x, y, roomId: room.id });
        }
      }
    }
  } else {
    const cols = Math.max(1, Math.ceil(state.X / s));
    const rowsN = Math.max(1, Math.ceil(state.Y / s));
    const stepX = state.X / cols;
    const stepY = state.Y / rowsN;
    for (let r = 0; r < rowsN; r++) {
      for (let c = 0; c < cols; c++) {
        sensors.push({ x: stepX * (c + 0.5), y: stepY * (r + 0.5), roomId: null });
      }
    }
  }

  $('m-count').textContent = sensors.length;
  $('m-d').textContent = d.toFixed(2);
  $('m-s').textContent = s.toFixed(2);
  const coordText = sensors
    .map((p, i) => `#${i + 1}  (${p.x.toFixed(1)}, ${p.y.toFixed(1)})`)
    .join('\n');
  $('coords').textContent = coordText;
}

function sizeCanvas() {
  const { glbBBoxSize } = getGLBInfo();
  if (glbBBoxSize) {
    state.X = glbBBoxSize.x * state.scale;
    state.Y = glbBBoxSize.z * state.scale;
  }

  const stage = document.getElementById('stage');
  const pad = 40;
  const maxW = stage.clientWidth - pad;
  const maxH = stage.clientHeight - pad;
  const ratio = state.X / state.Y;
  let w = maxW, h = maxW / ratio;
  if (h > maxH) { h = maxH; w = maxH * ratio; }

  const renderW = Math.max(200, Math.min(900, Math.round(w)));
  const renderH = Math.round(renderW / ratio);
  canvas.width = renderW;
  canvas.height = renderH;
  canvas.style.width = w + 'px';
  canvas.style.height = h + 'px';
  imageData = ctx.createImageData(renderW, renderH);

  if (getGLBInfo().glbScene) {
    const mPerPxX = state.X / canvas.width;
    const mPerPxY = state.Y / canvas.height;
    ({ roomMask, rooms } = detectRooms({ canvasW: canvas.width, canvasH: canvas.height, wallStore, mPerPxX, mPerPxY }));
    renderRoomsList();
    computeSensorGrid();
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

function _legacyRender() {
  const W = canvas.width, H = canvas.height;
  const pxToM_x = state.X / W;
  const pxToM_y = state.Y / H;
  const n = state.nEff;
  const A = state.A;
  const noiseScale = 0.6;
  const NOISE_AMPL_DB = 8;
  const buf = imageData.data;

  const useMask = !!(roomMask && rooms.length);
  let sensorsByRoom = null;
  if (useMask) {
    sensorsByRoom = new Map();
    for (const s of sensors) {
      if (!sensorsByRoom.has(s.roomId)) sensorsByRoom.set(s.roomId, []);
      sensorsByRoom.get(s.roomId).push(s);
    }
  }

  for (let py = 0; py < H; py++) {
    const y = (py + 0.5) * pxToM_y;
    for (let px = 0; px < W; px++) {
      const idx = (py * W + px) * 4;
      const x = (px + 0.5) * pxToM_x;

      let roomSensors = sensors;
      if (useMask) {
        const rId = roomMask[py * W + px];
        if (!rId) {
          buf[idx]=0; buf[idx+1]=0; buf[idx+2]=0; buf[idx+3]=0;
          continue;
        }
        roomSensors = sensorsByRoom.get(rId) || [];
      }

      let best = -Infinity;
      for (const sp of roomSensors) {
        const dx = x - sp.x, dy = y - sp.y;
        const d = Math.max(Math.sqrt(dx*dx + dy*dy), 0.3);
        const r = A - 10 * n * Math.log10(d);
        if (r > best) best = r;
      }
      if (best === -Infinity) {
        buf[idx]=0; buf[idx+1]=0; buf[idx+2]=0; buf[idx+3]=0;
        continue;
      }
      const ns = simplex.noise3(x * noiseScale, y * noiseScale, noiseZ);
      const rssiVal = best + ns * NOISE_AMPL_DB;
      const [r, g, b] = rssiToColor(rssiVal, state.target);
      buf[idx]=r; buf[idx+1]=g; buf[idx+2]=b; buf[idx+3]=255;
    }
  }
}

let lastT = performance.now();
function loop(now) {
  const dt = (now - lastT) / 1000;
  lastT = now;
  const speed = 0.05 + (state.traffic / 100) * 0.8;
  noiseZ += dt * speed;
  _legacyRender();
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
    imagePrefilled: true,
  });
  requestAnimationFrame(loop);
}

function onChange() {
  readInputs();
  sizeCanvas();
  if (!getGLBInfo().glbScene) computeSensorGrid();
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

readInputs();
computeSensorGrid();
sizeCanvas();
requestAnimationFrame(loop);
