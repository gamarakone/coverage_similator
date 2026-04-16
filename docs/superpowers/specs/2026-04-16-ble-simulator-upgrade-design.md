# BLE Coverage Simulator — Upgrade Design

**Date:** 2026-04-16  
**Status:** Approved  
**Goal:** Upgrade the single-file BLE simulator into a modular, state-of-the-art BLE planning tool with physically accurate RF propagation, manual editing, placement optimization, and export.

---

## Architecture

**Approach:** ES Modules with importmap — no build step. A local HTTP server (e.g. `python -m http.server`) is required for development due to CORS restrictions on ES module imports.

### File Structure

```
coverage_similator/
├── index.html          ← thin shell + importmap + panel HTML
├── js/
│   ├── noise.js        ← Simplex noise (extracted as-is)
│   ├── wall-store.js   ← single source of truth for all wall geometry
│   ├── room-detector.js← binarise → run scan → flood-fill → room mask
│   ├── rf-engine.js    ← ray casting, WAF, RSSI, P(coverage)
│   ├── optimizer.js    ← greedy coverage maximization
│   ├── renderer.js     ← canvas compositing only
│   └── ui.js           ← panel controls, canvas mouse modes, state glue
```

### Data Flow

```
UI events → state update → rf-engine recomputes pixel buffer → renderer draws frame
Wall edits → wall-store → room-detector re-runs flood-fill → rf-engine invalidated
```

---

## RF Physics

### RSSI Model

```
RSSI = A − 10·n·log₁₀(d) − Σ WAF(materialᵢ)
```

- **A** = reference power at 1 m (dBm), user-configurable
- **n** = path loss exponent, user-configurable + traffic adjustment (+0.7 max)
- **d** = Euclidean distance in metres
- **WAF** = wall attenuation factor, summed over all walls crossed by the ray

### Wall Attenuation Factors

| Material | Loss (dB) | Source |
|---|---|---|
| Drywall / partition | −3 | IEEE 802.11 |
| Glass / window | −2 | Empirical |
| Brick / CMU | −8 | ITU-R P.1238 |
| Concrete | −15 | ITU-R P.1238 |
| Metal / elevator | −25 | Empirical |

Default material for auto-detected walls: **Drywall**. User can assign material per segment.

### Coverage Confidence Map

Shadow fading is modelled as log-normal. Per-pixel coverage probability:

```
P(coverage) = Φ( (RSSI_mean − T) / σ )
```

- **T** = target RSSI threshold (dBm)
- **σ** = shadow fading standard deviation (default 7 dB, user-adjustable 4–12 dB)
- **Φ** = standard normal CDF
- Output rendered as blue→green gradient; panel shows area-weighted mean coverage %

### Ray Casting Implementation

- For each canvas pixel, cast a 2D line segment to each sensor
- Test against all wall segments in wall-store using 2D line-segment intersection
- Each crossed segment contributes its WAF
- **Performance:** runs on a 4× downsampled grid, bilinear interpolation fills gaps — targets <100 ms for 900×600 canvas, ≤20 sensors, ≤50 wall segments
- **Fallback:** if wall count > 200, switch to pixel-space wall mask lookup instead of per-ray segment intersection
- Full-resolution recompute runs on demand (export / explicit user trigger)

---

## Wall Store (`wall-store.js`)

Single source of truth for all wall geometry. Each segment:

```js
{ x1, y1, x2, y2, material: 'drywall'|'glass'|'brick'|'concrete'|'metal', source: 'detected'|'virtual'|'manual' }
```

- Exposes a spatial index for fast ray intersection (segment bucketed by bounding box)
- Observable: notifies rf-engine and renderer on any change
- Detected and virtual walls populated by room-detector; manual walls added by ui.js

---

## Room Detector (`room-detector.js`)

Extracted from current `index.html` with one addition: accepts manual wall segments from wall-store before running flood-fill. Pipeline unchanged:

1. Binarise GLB render → wall pixels
2. Dilate 1px to close gaps
3. Scan axis-aligned runs → merge collinear → detected wall segments
4. Infer virtual wall closures for dangling endpoints
5. Rasterise all walls + flood-fill → room mask (Uint16Array)
6. Discard edge-touching and sub-minimum-area components

Manual segments are rasterised into the wall map before step 5, so hand-drawn corrections influence room detection directly.

---

## Optimizer (`optimizer.js`)

**Algorithm:** Greedy coverage maximization

1. Build candidate point grid at ½-sensor-radius spacing across walkable pixels
2. Compute coverage contribution of each candidate (pixels newly above threshold)
3. Place sensor at highest-contributing candidate; mark its pixels covered
4. Repeat until target coverage % reached or max sensor count hit
5. Manual ("locked") sensors are pre-applied before step 1 — their coverage is subtracted from the uncovered set

Manual sensors are rendered as white circles; optimizer-placed sensors as blue circles.

Panel controls:
- **Target coverage %** slider (default 95%)
- **Max sensors** numeric input (optional hard cap)
- **Run Optimizer** button
- **Clear Auto** button (removes optimizer sensors, preserves manual)

---

## Interaction Modes

Four exclusive canvas mouse modes, toggled from a toolbar in the panel:

| Mode | Behaviour |
|---|---|
| **Select** | Click sensor to select; drag to reposition; Delete key removes; right-click → context menu |
| **Place Sensor** | Click anywhere on floor to place a manual sensor |
| **Draw Wall** | Click start → click end; snaps to 5° increments; material chosen from dropdown before drawing; Ctrl+Z undoes |
| **Erase Wall** | Click near any wall segment (detected, virtual, or manual) to delete it; re-runs flood-fill |

---

## View Toggles (Panel)

- **RSSI Heatmap** / **Confidence Map** (mutually exclusive)
- **Show Walls** — overlay detected (cyan), virtual (magenta dashed), manual (yellow)
- **Show Rooms** — colour-tint each flood-fill region
- **Animate Noise** — enable/disable simplex noise drift

---

## Export

Triggered from panel buttons:

- **Export JSON** — sensor list with coords (metres), room ID, RF params, mean coverage % as metadata
- **Export CSV** — sensor list compatible with common deployment tools
- **Export PNG** — full-resolution canvas snapshot of current view (heatmap or confidence)

---

## Multi-Floor Stub

Data model accepts a `floorIndex` field on sensors and wall segments. UI displays "Floor 1 of 1" with a disabled floor switcher. No multi-floor propagation logic implemented. Adding a second floor in a future phase requires: per-floor wall stores, floor-to-floor attenuation model, and floor switcher UI.

---

## Implementation Phases

| Phase | Scope | Deliverable |
|---|---|---|
| 1 | Modularise — extract current code into ES modules, zero behaviour change | Same simulator, clean module boundaries |
| 2 | RF Engine — ray casting, WAF, confidence map | Walls visibly block signal; coverage % in panel |
| 3 | Interaction — click-to-place, drag, draw/erase walls, material picker | Full manual editing |
| 4 | Optimizer + Export + σ slider + multi-floor stub | Complete state-of-the-art tool |

---

## Out of Scope

- Multi-floor propagation (stubbed only)
- 3D antenna patterns
- BLE advertisement interval / packet loss modelling
- Build toolchain (Vite, webpack, etc.)
- Backend / server-side computation
