// Part-document model v1 — shapes observed from the bundled web-app JS
// (app/v/<hash>/app.js) and the repo README. Units: mm.
// This package holds pure types + defaults. No kernel / DOM / Node APIs.
//
// NOTE: the 'ck-part' format tag below is an opaque wire-protocol
// constant required by the kernel — it is not a brand reference.

export type FeatureId = `F${number}`;
export type PlaneId = 'front' | 'top' | 'right';
// front = XY (normal +Z), top = XZ, right = ZY (see README + app.js Ot table).
export interface StdPlane { kind: 'std'; id: PlaneId }
export type SketchPlane = StdPlane | { kind: string; id: string };

export interface SketchPoint { id: string; x: number; y: number; fixed?: boolean }

export type SketchEntity =
  | { id: string; type: 'line'; p1: string; p2: string }
  | { id: string; type: 'circle'; c: string; r: number }
  | { id: string; type: 'arc'; c: string; p1: string; p2: string }
  | { id: string; type: 'ellipse'; c: string; p: string; r: number }
  | { id: string; type: 'point'; p: string }
  | { id: string; type: 'spline'; pts: string[]; closed?: boolean; tangents?: SplineTangent[] }
  | { id: string; type: 'cvspline'; pts: string[]; degree?: number; knots?: number[]; weights?: number[]; closed?: boolean }
  | SketchText;

/**
 * A tangent handle on a fit point of a `spline` (book/src/format/sketches.md "Spline tangent handles").
 * `d` is the first derivative of the curve at point `p` with respect to the chord-length parameter s, in sketch
 * units (|d| = 1 is natural speed). The curve passes through `p` with exactly this derivative from both sides
 * (C1 there, C2 elsewhere); closed splines honour it at every point, the seam included. Kept as a vector when
 * points move (never rescaled). Set data: adds no solver unknowns. Refused (sketch error) when `p` is not in
 * `pts`, a point has two entries, or `d` is zero / non-finite: `splineTangentBad`; when the built curve fails the
 * independent check: `splineTangentCheck`.
 */
export interface SplineTangent { p: string; d: [number, number] }

/**
 * `sketches[i][1].fitTangents` of a regen reply with `sketchStatus` / `solveSketches` (only for a sketch with a
 * spline): per spline id, the effective first derivative (w.r.t. the chord-length parameter) at every fit point in
 * `pts` order, a handle's `d` exactly where one is set; null when the spline does not build.
 */
export type SplineFitTangents = Record<string, Array<[number, number]> | null>;

/** Lettering (docs/text.md): fixed geometry, outlines of a baked-in font as closed loops. */
export interface SketchText {
  id: string;
  type: 'text';
  string: string;
  /** 'gauge' (condensed sans, default) or 'engrave' (serif), or the name of a font registered with `loadFont`; not loaded: `textFontNotLoaded` */
  font?: 'gauge' | 'engrave' | (string & {});
  /** pins a loaded font by content: a prefix of the SHA-256 of its file (`loadFont` reply `hash`); another file under the name: `textFontMismatch` */
  fontHash?: string;
  /** cap height in sketch units (mm) */
  height: number;
  /** anchor position; `p` (a sketch point id) wins when given so the position can be constrained */
  at?: [number, number];
  p?: string;
  /** [horizontal, vertical]; horizontal refers to the ink box. Default ['left','baseline'] */
  anchor?: [('left' | 'center' | 'right')?, ('baseline' | 'middle' | 'top')?];
  /** degrees, counter-clockwise about the anchor */
  angle?: number;
  /** letter pitch factor (default 1) */
  spacing?: number;
  mirror?: boolean;
  /** lines within a chord tolerance instead of B-spline edges */
  polyline?: boolean;
  /** lay the letters along a circle: outside = tops away from the centre, reads clockwise */
  /** lay the letters along another entity of the sketch (line, arc, circle, ellipse, spline; construction or not): each letter turns to the tangent, tops on the left of travel. Wins over `arc`. */
  path?: string;
  /** slide along the path (mm), added to the default place of the anchor: the start / middle / end of the path for a left / centre / right anchor */
  pathOffset?: number;
  /** travel the path the other way */
  pathFlip?: boolean;
  arc?: { centre?: [number, number]; c?: string; radius: number; angleCentre?: number; side?: 'outside' | 'inside' };
}

export interface SketchConstraint {
  id: string;
  type:
    | 'horizontal' | 'vertical' | 'distance' | 'equal' | 'coincident'
    | 'tangent' | 'parallel' | 'perpendicular' | 'concentric'
    | 'collinear' | 'symmetric' | 'midpoint' | 'fix'
    | 'radius' | 'diameter' | 'angle' | 'arclength';
  refs?: string[];
  /** Dimensions: the driving value (mm, degrees for `angle`). A `driven` one has it written back as the measured value. */
  value?: number;
  /** A measured (reference) dimension: ignored by the solver, `value` is the measurement of the solved sketch. */
  driven?: boolean;
}

export interface SketchFeature {
  type: 'sketch';
  id: string;
  name?: string;
  plane: SketchPlane;
  points: SketchPoint[];
  entities: SketchEntity[];
  constraints: SketchConstraint[];
}

/** `newBody` makes a separate body (lump) instead of uniting; name it with `body` (docs/adr/0004-multiple-bodies-in-one-part.md). `intersect` keeps only the volume the tool shares with the body (no overlap: `intersectNoOverlap`). */
export type ExtrudeOp = 'add' | 'cut' | 'newBody' | 'intersect';
export type ExtrudeEnd = 'blind' | 'mid' | 'throughBoth';

export interface ExtrudeFeature {
  type: 'extrude';
  id: string;
  name?: string;
  op: ExtrudeOp;
  /** the name of the body this feature makes (with `op: 'newBody'`) */
  body?: string;
  sketch: string; // FeatureId of a sketch feature
  end: ExtrudeEnd;
  depth?: number; // required unless end === 'throughBoth'
  flip?: boolean;
  draft?: number;
  draftOut?: boolean;
  /** optional: sketch entity ids selecting which closed regions to sweep (default all) */
  regions?: string[];
}

/** Every other feature the app's table knows (README §Feature defaults).
 *  Kept open — copy the shape, change the values; sketch/faces/edges refer to ids. */
export interface GenericFeature {
  type: string;
  id: string;
  name?: string;
  [key: string]: unknown;
}

export type Feature = SketchFeature | ExtrudeFeature | KnownFeature | GenericFeature;

import type { KnownFeature } from './features.js';
export type { KnownFeature, SubdFeature, FeatureTypeName, EdgeRef, GeomRef, Expr, SketchSolverStatus, SketchProblem, ControlNet } from './features.js';
export { FEATURE_TYPES } from './features.js';
export * as subd from './subd.js';
export type { SubdCage, SubdData, SubdCrease } from './subd.js';

export type Material = 'steel' | 'aluminium' | string;

export interface PartDoc {
  format: 'ck-part';
  version: 1;
  /** Body naming rules the document was written under (kernel `BODY_RULES`). 2: a body is the set of lumps carrying its
   *  name (a combine union of a tool that touches nothing joins it; every piece of a cut keeps the name). Absent: the
   *  older rules, so a file written before them regenerates unchanged. New documents carry `BODY_RULES`; never add it to
   *  an existing document (that changes how it regenerates). */
  bodyRules?: number;
  name: string;
  features: Feature[];
  /** next feature id counter — ids are F1, F2, … */
  seq: number;
  /** regenerate only the first N features (a number); null = all. A string rollback is ignored by the kernel. */
  rollback: number | string | null;
  material: Material;
  counters: Record<string, unknown>;
  /** Data that features name by key: the STEP text of an `importStep`, by the SHA-256 (lower-case hex) of the text. */
  blobs?: Record<string, string>;
  /** Intent expectations (check grammar): verified by default, Survives round-trips. */
  expect?: Array<Record<string, unknown>>;
}

export function isSketchFeature(f: Feature): f is SketchFeature {
  return f.type === 'sketch';
}

/** The kernel's current body rules (`ck_model::BODY_RULES`); see `PartDoc.bodyRules`. */
export const BODY_RULES = 2;

export function emptyPart(name = 'Part1', material: Material = 'steel'): PartDoc {
  return { format: 'ck-part', version: 1, bodyRules: BODY_RULES, name, features: [], seq: 1, rollback: null, material, counters: {} };
}
