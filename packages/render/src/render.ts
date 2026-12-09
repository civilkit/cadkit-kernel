// Public render entry: mesh + view + highlighted face ids -> PNG + legend.
// The legend maps chip numbers to persistent face names (the mapping the
// viewer and agents share); chips are drawn on the image, names live in data.
import type { MeshData } from './mesh.js';
import {
  ISO_ELEVATION_DEG as ISO_ELEVATION_DEG_LOCAL, PALETTE, cameraAt, renderTriangles, turntableFit,
  type CameraAngles, type FitBox, type RGB, type ViewFit, type ViewName,
} from './raster.js';

export {
  cameraAt, cameraFor, ISO_ELEVATION_DEG, turntableFit,
  type CameraAngles, type FitBox, type ViewFit, type ViewName,
} from './raster.js';
import { encodePng } from './png.js';

// 3x5 digit glyphs.
const DIGITS: Record<string, string[]> = {
  '0': ['111', '101', '101', '101', '111'],
  '1': ['010', '110', '010', '010', '111'],
  '2': ['111', '001', '111', '100', '111'],
  '3': ['111', '001', '111', '001', '111'],
  '4': ['101', '101', '111', '001', '001'],
  '5': ['111', '100', '111', '001', '111'],
  '6': ['111', '100', '111', '101', '111'],
  '7': ['111', '001', '010', '010', '010'],
  '8': ['111', '101', '111', '101', '111'],
  '9': ['111', '101', '111', '001', '111'],
};

function drawDigit(rgb: Uint8Array, w: number, h: number, d: string, x0: number, y0: number, color: RGB): void {
  const g = DIGITS[d];
  if (!g) return;
  for (let gy = 0; gy < 5; gy++) {
    for (let gx = 0; gx < 3; gx++) {
      if (g[gy][gx] !== '1') continue;
      const xx = x0 + gx, yy = y0 + gy;
      if (xx < 0 || yy < 0 || xx >= w || yy >= h) continue;
      rgb[(yy * w + xx) * 3] = color[0];
      rgb[(yy * w + xx) * 3 + 1] = color[1];
      rgb[(yy * w + xx) * 3 + 2] = color[2];
    }
  }
}

function drawNumber(rgb: Uint8Array, w: number, h: number, n: number, x: number, y: number, color: RGB): void {
  const s = String(n);
  s.split('').forEach((d, i) => drawDigit(rgb, w, h, d, x + i * 4, y, color));
}

export interface RenderOpts {
  width?: number;
  height?: number;
  /** a named view, or camera angles (see cameraAt); default 'iso' */
  view?: ViewName | CameraAngles;
  /** persistent face ids to highlight (unknown ids are ignored) */
  highlights?: string[];
  /** frame this world box instead of the whole mesh (a close-up) */
  fitBox?: FitBox;
  /** fixed framing (centre + span); overrides fitBox and the mesh fit */
  viewFit?: ViewFit;
}

export interface LegendEntry {
  n: number;
  face: string;
  color: RGB;
}

export interface RenderResult {
  png: Buffer;
  width: number;
  height: number;
  legend: LegendEntry[];
}

export function renderMesh(mesh: MeshData, opts: RenderOpts = {}): RenderResult {
  const w = opts.width ?? 640;
  const h = opts.height ?? 480;
  const colors = new Map<number, RGB>();
  const legend: LegendEntry[] = [];
  for (const id of (opts.highlights ?? []).slice(0, 20)) {
    const fi = mesh.faceIds.indexOf(id);
    if (fi < 0 || colors.has(fi)) continue;
    const color = PALETTE[legend.length % PALETTE.length];
    colors.set(fi, color);
    legend.push({ n: legend.length + 1, face: id, color });
  }
  const frame = renderTriangles(mesh, opts.view ?? 'iso', w, h, colors, opts.fitBox, opts.viewFit);

  // Legend strip along the bottom: chip + number per highlight.
  if (legend.length) {
    const y0 = h - 20;
    for (let x = 0; x < w; x++) {
      for (let y = y0; y < h; y++) {
        frame.rgb[(y * w + x) * 3] = 10;
        frame.rgb[(y * w + x) * 3 + 1] = 14;
        frame.rgb[(y * w + x) * 3 + 2] = 20;
      }
    }
    legend.forEach((e, i) => {
      const x0 = 8 + i * 64;
      for (let y = 0; y < 12; y++) {
        for (let x = 0; x < 12; x++) {
          const xx = x0 + x, yy = y0 + 4 + y;
          frame.rgb[(yy * w + xx) * 3] = e.color[0];
          frame.rgb[(yy * w + xx) * 3 + 1] = e.color[1];
          frame.rgb[(yy * w + xx) * 3 + 2] = e.color[2];
        }
      }
      drawNumber(frame.rgb, w, h, e.n, x0 + 16, y0 + 6, [255, 255, 255]);
    });
  }
  return { png: encodePng(w, h, frame.rgb), width: w, height: h, legend };
}

export interface TurntableOpts extends Omit<RenderOpts, 'view' | 'viewFit'> {
  /** number of frames in one full turn; an integer >= 1 */
  frames: number;
  /** camera elevation for every frame, -90..90 (default: the iso elevation) */
  elevationDeg?: number;
  /** azimuth of frame 0 (default 45, the iso azimuth) */
  startAzimuthDeg?: number;
  /** 'ccw' (default): the camera azimuth increases, i.e. the camera orbits
   *  counter-clockwise seen from above and the model appears to turn
   *  clockwise. 'cw' the reverse. */
  direction?: 'ccw' | 'cw';
}

export interface TurntableFrame extends RenderResult {
  /** frame index, 0..frames-1 */
  index: number;
  /** camera azimuth of this frame, normalised to [0, 360) */
  azimuthDeg: number;
  elevationDeg: number;
  /** the framing shared by every frame of the sequence */
  fit: ViewFit;
}

/** Azimuths of a turntable: frame k is start +- 360*k/frames, so the loop
 *  has no duplicate end frame (frame `frames` would repeat frame 0). */
export function turntableAzimuths(opts: Pick<TurntableOpts, 'frames' | 'startAzimuthDeg' | 'direction'>): number[] {
  const { frames } = opts;
  if (typeof frames !== 'number' || !Number.isInteger(frames) || frames < 1) {
    throw new RangeError(`turntable: frames must be an integer >= 1, got ${String(frames)}`);
  }
  const start = opts.startAzimuthDeg ?? 45;
  if (typeof start !== 'number' || !Number.isFinite(start)) {
    throw new RangeError(`turntable: startAzimuthDeg must be a finite number, got ${String(start)}`);
  }
  const dir = opts.direction ?? 'ccw';
  if (dir !== 'ccw' && dir !== 'cw') {
    throw new RangeError(`turntable: direction must be 'ccw' or 'cw', got ${String(dir)}`);
  }
  const sign = dir === 'ccw' ? 1 : -1;
  const out: number[] = [];
  for (let k = 0; k < frames; k++) {
    const a = (start + (sign * 360 * k) / frames) % 360;
    out.push(a < 0 ? a + 360 : a);
  }
  return out;
}

/** Render a 360-degree spin about +Z. The framing is computed once
 *  (turntableFit) so scale and centre are identical in every frame. All
 *  input is validated before any frame is drawn. */
export function renderTurntable(mesh: MeshData, opts: TurntableOpts): TurntableFrame[] {
  const elevationDeg = opts.elevationDeg ?? ISO_ELEVATION_DEG_LOCAL;
  cameraAt({ azimuthDeg: 0, elevationDeg }); // validates elevation
  const azimuths = turntableAzimuths(opts);
  const fit = turntableFit(mesh, elevationDeg, opts.fitBox);
  const { frames: _f, elevationDeg: _e, startAzimuthDeg: _s, direction: _d, ...base } = opts;
  return azimuths.map((azimuthDeg, index) => ({
    ...renderMesh(mesh, { ...base, view: { azimuthDeg, elevationDeg }, viewFit: fit }),
    index,
    azimuthDeg,
    elevationDeg,
    fit,
  }));
}
