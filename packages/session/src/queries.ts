// Typed client for the kernel's agent queries (docs/agent-queries.md):
// check, resolve, describe, validate, heal, massProps, importStep, importBrep, importSat.
// Every wrapper throws on trap / envelope error / null result so callers only
// handle real replies. This finishes the spec's tool table alongside Session
// (open/read/edit/history/undo) and verify.
import type { KernelTransport } from '../../driver/src/verify.js';
import { meshFromBody, type MeshData } from '../../render/src/mesh.js';
import type { ControlNet } from '../../part-model/src/index.js';
import { F3D_DECODER_MISSING, F3dDecoderMissingError, loadF3dDecoder, type F3dDecoder, type F3dFeaturesResult } from '../../kernel-client/src/f3d-decoder.js';

export interface QueryOpts {
  tag?: string;
  tol?: number;
}

async function call<T>(kernel: KernelTransport, msg: Record<string, unknown>): Promise<T> {
  const r = await kernel.request(msg);
  if (r.trap) throw new Error(`trap: ${r.trap}`);
  if (!r.ok) throw new Error(typeof r.error === 'string' ? r.error : 'request failed');
  if (r.result === undefined || r.result === null) throw new Error(`empty result for ${msg.type}: the part has no solid body to answer it (a feature failed or none builds one), so read the last edit's errors first`);
  return r.result as T;
}

export interface CheckItem {
  index: number;
  id?: string;
  kind: string;
  pass: boolean;
  measured?: unknown;
  expected?: unknown;
  detail?: string;
}

export interface CheckReport {
  passed: number;
  failed: number;
  results: CheckItem[];
  measured?: Record<string, unknown>;
}

/** Expectations: array form or the shorthand object ({volume:1000, faces:7}). */
export async function check(
  kernel: KernelTransport,
  expect: Array<Record<string, unknown>> | Record<string, unknown>,
  opts: QueryOpts = {},
): Promise<CheckReport> {
  const msg: Record<string, unknown> = { type: 'check', tag: opts.tag ?? 'main', expect };
  if (opts.tol !== undefined) msg.tol = opts.tol;
  const res = await call<{ passed: number; failed: number; results: CheckItem[]; measured?: Record<string, unknown> }>(kernel, msg);
  return { passed: res.passed ?? 0, failed: res.failed ?? 0, results: res.results ?? [], measured: res.measured };
}

export interface ResolveMatch {
  description: unknown;
  status: 'unique' | 'ambiguous' | 'none' | 'invalid' | string;
  count?: number;
  matches?: unknown[];
  hint?: string;
  error?: string;
}

export async function resolveDescriptions(
  kernel: KernelTransport,
  descriptions: Array<Record<string, unknown>>,
  opts: QueryOpts = {},
): Promise<ResolveMatch[]> {
  const res = await call<{ results: ResolveMatch[] }>(kernel, { type: 'resolve', tag: opts.tag ?? 'main', descriptions });
  return res.results ?? [];
}

export interface DescribeItem {
  found: boolean;
  text?: string;
  error?: string;
  [key: string]: unknown;
}

export async function describe(
  kernel: KernelTransport,
  names: unknown[],
  opts: QueryOpts = {},
): Promise<DescribeItem[]> {
  const res = await call<{ items: DescribeItem[] }>(kernel, { type: 'describe', tag: opts.tag ?? 'main', names });
  return res.items ?? [];
}

export interface ThreadSize {
  size: string;
  standard: string;
  major: number;
  pitch: number;
  tpi: number;
  minorInternal: number;
  minorExternal: number;
  pitchDiameter: number;
  angle: number;
  tapDrill: number;
  tapDrillName?: string;
  classInternal: string;
  classExternal: string;
  tapered: boolean;
}

export interface ThreadStandardInfo {
  id: string;
  description: string;
  count: number;
  sizes: string[];
}

/** Thread tables for dropdowns (stateless). No standard: the standards; with one: its sizes with all numbers (mm). */
export async function threadData(kernel: KernelTransport, standard?: string, size?: string): Promise<{ standards?: ThreadStandardInfo[]; standard?: string; units: string; sizes?: ThreadSize[] }> {
  const msg: Record<string, unknown> = { type: 'threadData' };
  if (standard !== undefined) msg.standard = standard;
  if (size !== undefined) msg.size = size;
  return call(kernel, msg);
}

export interface TextMetrics {
  /** pen advance of the whole string */
  advance: number;
  /** ink box relative to the pen start on the baseline: [xmin, ymin, xmax, ymax] */
  bbox: [number, number, number, number];
  width: number;
  capHeight: number;
  chars: number;
  advances: number[];
  warnings: Array<{ code: string; detail: string }>;
}

/** Advance width and ink box of a string, to centre and size lettering (stateless; docs/text.md). */
export async function textMetrics(kernel: KernelTransport, string: string, opts: { font?: string; height: number; spacing?: number }): Promise<TextMetrics> {
  return call(kernel, { type: 'textMetrics', string, ...opts });
}

export interface TextOutline {
  regions: Array<{ outer: Array<[number, number]>; holes: Array<Array<[number, number]>> }>;
  bbox: [number, number, number, number];
  area: number;
  warnings: Array<{ code: string; detail: string }>;
}

/** The loops of a text entity as polylines, for a viewport preview (stateless; docs/text.md). `spec` = the entity fields. */
export async function textOutline(kernel: KernelTransport, spec: Record<string, unknown>): Promise<TextOutline> {
  return call(kernel, { type: 'textOutline', ...spec });
}

export interface FontInfo {
  name: string;
  /** SHA-256 of the file (hex); an entity may pin a prefix of it as `fontHash` */
  hash: string;
  builtin: boolean;
  family: string | null;
  bytes: number;
  glyphs: number;
  /** number of mapped characters */
  chars: number;
  unitsPerEm: number;
  capHeight: number;
  outlines: 'glyf' | 'cff';
  /** Unicode blocks with at least one mapped character */
  supported: string[];
  coverage: Array<{ block: string; mapped: number; of: number }>;
  warnings: Array<{ code: string; detail: string }>;
  /** loaded fonts only: the same name already held the same file / another file that was replaced */
  alreadyLoaded?: boolean;
  replaced?: boolean;
}

/** Register a TTF / OTF (base64) under `name` for the session; docs/text.md "Loading fonts". Errors: fontNameConflict, fontReserved, fontBadName, fontBadData, fontTooLarge, fontTooMany. */
export async function loadFont(kernel: KernelTransport, name: string, data: string, opts: { replace?: boolean } = {}): Promise<FontInfo> {
  return call(kernel, { type: 'loadFont', name, data, ...opts });
}

export async function unloadFont(kernel: KernelTransport, name: string): Promise<{ name: string; unloaded: boolean }> {
  return call(kernel, { type: 'unloadFont', name });
}

/** The built-in fonts, then the loaded ones. */
export async function listFonts(kernel: KernelTransport): Promise<{ fonts: FontInfo[] }> {
  return call(kernel, { type: 'listFonts' });
}

/** A plain TrueType font (base64 in `data`) with just the glyphs of `text` (for embedding in a document). */
export async function subsetFont(kernel: KernelTransport, name: string, text: string): Promise<{ name: string; hash: string; bytes: number; glyphs: number; data: string; warnings: Array<{ code: string; detail: string }> }> {
  return call(kernel, { type: 'subsetFont', name, text });
}

export interface ProfileIssue {
  rule: string;
  severity: 'error' | 'warn' | 'info';
  message: string;
  /** Persistent face names (heat-map / highlight targets). */
  faces: string[];
  /** Persistent edge keys. */
  edges: string[];
  value: number | null;
  limit: number | null;
  unit: string;
  /** A point on the part to focus the viewport on. */
  at?: [number, number, number];
}

export interface ProfileReport {
  profile: { id: string; name: string; rules?: unknown[] };
  ok: boolean;
  issues: ProfileIssue[];
  summary: {
    errors: number; warnings: number; infos: number; total: number;
    rules: Array<{ rule: string; severity: string; issues: number; passed: boolean }>;
    truncated: Array<{ rule: string; total: number; shown: number }>;
    skippedFaces: string[];
    samples: number;
  };
}

export interface ProfileInfo {
  id: string;
  name: string;
  description: string;
  rules: Array<{ id: string; title: string; description: string; severity: string; params: Array<{ name: string; type: 'number' | 'vec3'; default: unknown; value: unknown; unit: string; min?: number; max?: number; description: string }> }>;
}

/** Built-in design-rule profiles and the rule catalogue (stateless). */
export async function profiles(kernel: KernelTransport): Promise<{ profiles: ProfileInfo[]; rules: ProfileInfo['rules'] }> {
  return call(kernel, { type: 'profiles' });
}

/** Run a profile (built-in id or inline `{rules:[{id, params?, severity?}]}`) on the tag's body. Read-only. */
export async function checkProfile(
  kernel: KernelTransport,
  profile: string | Record<string, unknown>,
  opts: QueryOpts & { opts?: { samples?: number; maxIssues?: number } } = {},
): Promise<ProfileReport> {
  const msg: Record<string, unknown> = { type: 'checkProfile', tag: opts.tag ?? 'main', profile };
  if (opts.opts) msg.opts = opts.opts;
  return call(kernel, msg);
}

export interface ValidateIssue {
  code: string;
  entity: string;
  detail: string;
}

export async function validate(kernel: KernelTransport, opts: QueryOpts = {}): Promise<{ ok: boolean; issues: ValidateIssue[] }> {
  const msg: Record<string, unknown> = { type: 'validate', tag: opts.tag ?? 'main' };
  if (opts.tol !== undefined) msg.tol = opts.tol;
  const res = await call<{ ok: boolean; issues: ValidateIssue[] }>(kernel, msg);
  return { ok: res.ok, issues: res.issues ?? [] };
}

export interface HealReport {
  fixed: unknown[];
  remaining: unknown[];
  volume?: { before: number; after: number };
  [key: string]: unknown;
}

export async function heal(kernel: KernelTransport, opts: QueryOpts & { damage?: string; dryRun?: boolean } = {}): Promise<HealReport> {
  const msg: Record<string, unknown> = { type: 'heal', tag: opts.tag ?? 'main' };
  if (opts.tol !== undefined) msg.tol = opts.tol;
  if (opts.damage !== undefined) msg.damage = opts.damage;
  if (opts.dryRun !== undefined) msg.dryRun = opts.dryRun;
  const res = await call<HealReport>(kernel, msg);
  return { ...res, fixed: res.fixed ?? [], remaining: res.remaining ?? [] };
}

export interface MassReport {
  volume?: number;
  area?: number;
  com?: number[];
  /** principal moments of inertia (ascending, unit density) and their unit axes */
  principal?: number[];
  axes?: number[][];
  /** integral of x dV about the origin (volume times com; mass times com in byMass) */
  firstMoment?: number[];
  /** full 3x3 inertia tensor (rows, world axes, unit density) about the centre of mass and about the origin */
  inertia?: number[][];
  inertiaOrigin?: number[][];
  bodies?: Array<{ volume: number; area: number; com: number[] }>;
  [key: string]: unknown;
}

export async function massProps(
  kernel: KernelTransport,
  opts: QueryOpts & { bodies?: boolean; densities?: number[] } = {},
): Promise<MassReport> {
  const msg: Record<string, unknown> = { type: 'massProps', tag: opts.tag ?? 'main' };
  if (opts.bodies !== undefined) msg.bodies = opts.bodies;
  if (opts.densities !== undefined) msg.densities = opts.densities;
  return call<MassReport>(kernel, msg);
}

export type SectionEdge =
  | { type: 'line'; from: [number, number]; to: [number, number]; face: string }
  | { type: 'arc'; centre: [number, number]; radius: number; start: [number, number]; end: [number, number]; startAngle: number; sweep: number; ccw: boolean; face: string }
  | { type: 'polyline'; pts: Array<[number, number]>; face: string };

export interface SectionLoop {
  kind: 'outer' | 'inner';
  closed: true;
  area: number;
  edges: SectionEdge[];
  pts: Array<[number, number]>;
}

export interface SectionReport {
  loops: SectionLoop[];
  frame: { o: number[]; x: number[]; y: number[]; z: number[] };
  /** Signed sum of the loop areas: outer minus inner. */
  area: number;
  bbox2d: [number, number, number, number];
  openChains?: number;
}

/** Exact cross-section loops of the tag's body at a plane. */
export async function section(
  kernel: KernelTransport,
  plane: { origin: number[]; normal: number[] },
  opts: QueryOpts = {},
): Promise<SectionReport> {
  return call<SectionReport>(kernel, { type: 'section', tag: opts.tag ?? 'main', plane });
}

// ---- motion studies (docs/spec-motion-studies.md) --------------------------------------------------------------------------------------

/** A mate a slider can drive: angles in degrees, distances in mm; `value` is the assembled value. */
export interface MotionDriver {
  mate: string;
  kind: 'angle' | 'distance';
  unit: 'deg' | 'mm';
  value: number;
  /** Gear, screw, rackPinion: the drivers that move the parts of refs `a` and `b` (in that order); absent when a side has none. */
  couples?: [string, string];
  /** With `couples`: change of the second driver's value per unit change of the first's (deg/deg, mm/deg, ...), signed. */
  ratio?: number;
  /** Screw: signed lead, mm per turn (left hand negative). */
  pitch?: number;
  /** Slide: the world direction a positive value moves its part (unit vector). */
  axis?: [number, number, number];
}
/** The first thing a pose touches: `contact` when two components' surfaces cross, `near` when closer than the clearance. */
export interface MotionContact { a: string; b: string; kind: 'contact' | 'near'; distance: number; at: number[] }
/** The display-only stretch of a part at a pose (`stretch` mate): draw the part as `place * T(about) * S(axis, s) * T(-about)`, a scale
 *  by `s` along `axis` about the point `about`, both in the part's own frame. Contact, mass, measurements, sweeps and exports keep the
 *  rigid part. `freeLength` is the part's length along the axis when the mate was made (mm). */
export interface MotionStretch { axis: [number, number, number]; about: [number, number, number]; s: number; freeLength: number; displayOnly: true }
export interface MotionPose {
  ok: boolean;
  places: Array<{ id: string; place: { o: number[]; x: number[]; y: number[]; z: number[] }; stretch?: MotionStretch }>;
  /** On ok poses: the value of every hinge and slider mate at this pose (degrees / mm, the sign and turn convention of a request),
   *  measured from the placed parts, whether or not the pose drove it. A hinge value past 180 that was asked for comes back as asked;
   *  a hinge that only followed may continue from the pose before by less than half a turn. A mate that cannot be measured is left out. */
  values?: Record<string, number>;
  contact?: MotionContact;
  /** Why the mates could not hold at this pose (`mateConflict`, `outOfRange`, `coupleNotInvertible`, ...) and the driver last set
   *  (the couple for a couple refusal). */
  error?: string;
  mate?: string;
  /** With `mateConflict` when the pose holds both sides of a gear, rackPinion or screw at values it cannot join: the two drives (the
   *  side the coupling leads from first; the coupling itself when its own drive or a fixed part holds that side), the coupling, a reason.
   *  With `mateConflict` on a closed loop that cannot close at this pose (no `coupling`): up to three mates that miss most, worst first.
   *  With a `couple` refusal (`coupleNotInvertible`, `outOfRange` of a table, `mateConflict` of a couple): `[leader, follower]`,
   *  `coupling` the couple.
   *  With a `stretch` refusal (`mateStretchScaleOutOfBand`, `mateStretchCheckFailed`, `mateStretchPartMoved`, `mateStretchInLoop`,
   *  `mateStretchTargetsNotParallel`, `mateStretchOffFace`, `mateStretchTwice`, `mateStretchStacked`): the stretch mate first, then the mates involved; `mate` is the stretch mate, `detail` the reason.
   *  With `motionSolveBudgetExceeded` (the pose's work budget ran out before its mates settled; the pose is refused): the mates of
   *  the part that was still moving (or the worst mates of the loop), `detail` naming it and the budget. */
  mates?: string[];
  coupling?: string;
  detail?: string;
}
export interface SolvePosesReport { drivers: MotionDriver[]; poses: MotionPose[] }
export interface SweepReport {
  driver: string;
  from: number;
  to: number;
  /** The farthest value reached freely. */
  reached: number;
  stop: {
    reason: 'range' | 'limit' | 'contact' | 'solver' | 'branchJump';
    value: number;
    mate?: string;
    bound?: 'min' | 'max';
    bound_value?: number;
    a?: string;
    b?: string;
    near?: boolean;
    distance?: number;
    at?: number[];
    error?: string;
    component?: string;
    /** A `solver` stop that is a coupling held from both sides, or a `couple` refusal: as `MotionPose.mates` / `coupling` / `detail`.
     *  A `solver` stop with `error: 'motionSolveBudgetExceeded'`: the mates of what was still moving and `detail`, as in `MotionPose`. */
    mates?: string[];
    coupling?: string;
    detail?: string;
  };
  /** Pairs of components that already touched where the sweep started (ignored by it). */
  startContacts: string[][];
  posesSolved: number;
  /** Present (true) only when the bisection near the stop ran out of `bisectTimeMs`: `reached` is still a value that solved, but the
   *  true stop may lie farther than `tol` beyond it (at most one coarse step), and a solver stop is not classified further (no `limit`). */
  bisectCapped?: true;
}

/** Solve poses of the tag's assembly (`[{mateId: value}]`, degrees / mm; a driver a pose does not list keeps its value); read only. Contact is checked unless `contact: false`.
 *  `poseTimeMs` (default 10000) and `requestTimeMs` (default 600000) bound the wall-clock time of one pose and of the request (0 = unlimited);
 *  a pose past them is refused with `motionSolveBudgetExceeded`, as is a pose whose solve takes more than its work budget (600 units per
 *  part, at least 3000); after 3 such poses in a row (or the request's time) the rest are refused unsolved, `detail` starting `Not solved:`.
 *  A refused pose carries the last good pose's `places`; the next pose starts from there. */
export async function solvePoses(
  kernel: KernelTransport,
  req: { poses: Array<Record<string, number>>; contact?: boolean; clearance?: number; chord?: number; poseTimeMs?: number; requestTimeMs?: number },
  opts: QueryOpts = {},
): Promise<SolvePosesReport> {
  const r = await call<SolvePosesReport & { error?: string; mate?: string }>(kernel, { type: 'solvePoses', tag: opts.tag ?? 'main', ...req });
  if (r.error) throw new Error(r.mate ? `${r.error}: ${r.mate}` : r.error);
  return r;
}

/** Walk one driver from `from` (default 0) toward `to` and find where and why it stops: a `limits` mate, contact with a named part, the solver, a closed-loop flip, or the end of the range. Read only.
 *  `bisectTimeMs` (default 5000, 0 = unlimited) bounds the wall-clock time spent bisecting near the stop; see `SweepReport.bisectCapped`. */
export async function sweepDriver(
  kernel: KernelTransport,
  req: { driver: string; from?: number; to: number; clearance?: number; contact?: boolean; steps?: number; tol?: number; hold?: Record<string, number>; chord?: number; bisectTimeMs?: number; poseTimeMs?: number; requestTimeMs?: number },
  opts: QueryOpts = {},
): Promise<SweepReport> {
  const r = await call<SweepReport & { error?: string; mate?: string }>(kernel, { type: 'sweepDriver', tag: opts.tag ?? 'main', ...req });
  if (r.error) throw new Error(r.mate ? `${r.error}: ${r.mate}` : r.error);
  return r;
}

type Vec3 = [number, number, number];

export type MbdJoint =
  | { type: 'ball'; a: number | null; b: number | null; at: Vec3 }
  | { type: 'hinge'; a: number | null; b: number | null; at: Vec3; axis: Vec3 }
  | { type: 'link'; a: number | null; pa: Vec3; b: number | null; pb: Vec3 }
  | { type: 'drive'; body: number; at: Vec3; dir: Vec3 }
  /** A drive on a hinge angle, in degrees; `joint` is a hinge listed earlier. */
  | { type: 'drive'; joint: number }
  | { type: 'slider'; a: number | null; b: number | null; at: Vec3; axis: Vec3 }
  | { type: 'universal'; a: number | null; b: number | null; at: Vec3; pinA: Vec3; pinB: Vec3 }
  /** Couples two earlier hinges with the same `b`: by the pitch point `at`, or by `ratio` (second angle per first). */
  | { type: 'gear'; jointA: number; jointB: number; at: Vec3 }
  | { type: 'gear'; jointA: number; jointB: number; ratio: number }
  | { type: 'rack'; pinion: number; slider: number; at: Vec3 }
  /** One cable through point pulleys (docs/mbd.md): only pulls; `length` mm, default the path as assembled (taut). */
  | { type: 'cable'; points: Array<{ body: number | null; at: Vec3 }>; length?: number };

/** A mechanism and its sweep (docs/mbd.md): mm, N, degrees; points are world coordinates as assembled; `null` is the ground. */
export interface MbdRequest {
  /** `mass` kg; with `dynamics`: `centre` (world, default `origin`), `inertia` kg mm^2 about it [xx, yy, zz, xy, xz, yz] (tensor entries, default 0), start `velocity` mm/s and `angularVelocity` deg/s. */
  bodies?: Array<{ name?: string; origin: Vec3; mass?: number; centre?: Vec3; inertia?: [number, number, number, number, number, number]; velocity?: Vec3; angularVelocity?: Vec3 }>;
  joints?: MbdJoint[];
  loads?: Array<{ body: number | null; at: Vec3; force: Vec3 }>;
  springs?: Array<{ a: number | null; pa: Vec3; b: number | null; pb: Vec3; rate: number; preload?: number; bumpStop?: { gap: number; rate: number }; droopStop?: { gap: number; rate: number } }>;
  dampers?: Array<{ a: number | null; pa: Vec3; b: number | null; pb: Vec3; damping?: number }>;
  /** `rate` in N mm per degree. */
  antiRollBars?: Array<{ a: number | null; b: number | null; axis: Vec3; rate: number; preload?: number }>;
  rollCentres?: Array<{ left: number; right: number }>;
  probes?: Array<{ type: 'wheel'; body: number; centre: Vec3; axis: Vec3; lower: Vec3; upper: Vec3; contact?: Vec3; drive?: number }>;
  sweep?: Array<{ joint: number; from: number; to: number } | { joint: number; groundFrom: Vec3; groundTo: Vec3 } | { load: number; from: Vec3; to: Vec3 }>;
  steps?: number;
  /** With `dynamics`: a drive (mm, or degrees on a hinge angle) follows these samples over time (s). */
  /** `startRate` / `endRate`: the rate at the first and last sample (per s), default 0; kept up outside the samples. */
  road?: Array<{ joint: number; times: number[]; values: number[]; startRate?: number; endRate?: number }>;
  /** A motion over time (docs/mbd.md): no `sweep` or `steps`; frames every `output` s; `gravity` mm/s^2. */
  dynamics?: { duration: number; output?: number; maxStep?: number; tolerance?: number; gravity?: Vec3; start?: 'assembled' | 'rest' };
  /** With `dynamics` (docs/mbd.md): Magic Formula tyres, every field required. `axis` to the left of the heading,
   * `valid.slipAngle` in degrees. */
  tyres?: Array<{ body: number; centre: Vec3; axis?: Vec3; radius: number; stiffness: number; damping: number; lowSpeed: number;
    /** N s/mm at a standstill, fading out by `lowSpeed`. */
    lowSpeedDamping: number;
    /** Relaxation lengths of the transient slips, mm. */
    relaxation: { longitudinal: number; lateral: number };
    longitudinal: MbdTyreCurve; lateral: MbdTyreCurve; valid: { load: [number, number]; slipAngle: number; slipRatio: number } }>;
  /** Road height `z` at stations `x` (the same across y), or a level road at `height`; default level at 0. */
  surface?: { x: number[]; z: number[] } | { height: number };
  /** Hold a body centre's speed (mm/s) along `dir` (turning with the body) to a time history. */
  speeds?: Array<{ body: number; dir: Vec3; times: number[]; values: number[]; startRate?: number; endRate?: number }>;
  /** A torque (N mm) about a hinge's axis on its end `a`, minus it on `b`, over time. */
  torques?: Array<{ joint: number; times: number[]; values: number[]; startRate?: number; endRate?: number }>;
}

export interface MbdFrame {
  t: number;
  /** With `dynamics`: `centre`, `velocity` mm/s, `acceleration` mm/s^2 (of the centre), `angularVelocity` deg/s, `angularAcceleration` deg/s^2. */
  bodies: Array<{ pos: Vec3; rot: [number, number, number, number]; determined?: boolean; sprung?: boolean;
    centre?: Vec3; velocity?: Vec3; acceleration?: Vec3; angularVelocity?: Vec3; angularAcceleration?: Vec3 }>;
  /** `determined` false: the joints leave this pose free, so the values are one of many. */
  probes: Array<{ camber: number; toe: number; caster: number; centre: Vec3; determined?: boolean; sprung?: boolean; contact?: Vec3;
    motionRatio?: number[] | null; damperMotionRatio?: number[] | null; wheelRate?: number | null; barRate?: number | null }>;
  springs?: Array<{ length: number; force: number }>;
  /** With `dynamics` also the closing `speed` (mm/s) and `force` (N, pushing apart). */
  dampers?: Array<{ length: number; speed?: number; force?: number }>;
  antiRollBars?: Array<{ twist: number; torque: number }>;
  rollCentres?: Array<{ at: Vec3 | null }>;
  /** By joint type (docs/mbd.md): `angle` of a hinge in degrees, `travel` of a slider or rack in mm. */
  /** A cable: `tension` N, `slack` (null: not balanced, undecided), `path` the length along its points now, `length` its own. */
  joints: Array<{ tension?: number; reaction?: Vec3; effort?: number; moment?: Vec3; angle?: number; travel?: number; force?: number; torque?: number; ratio?: number;
    slack?: boolean | null; path?: number; length?: number }>;
  /** With `dynamics` also `damper`, `gravity` and `inertia` (by body): with inertia every body's entries add to zero. */
  forces?: Array<{ body: number; at: Vec3; force: Vec3; moment: Vec3; from: { joint?: number; load?: number; spring?: number; antiRollBar?: number; damper?: number; gravity?: number; inertia?: number; tyre?: number; speed?: number; torque?: number } }>;
  /** With `tyres`: `force` is [along `forward`, across to the left, `load` along `normal`]; `slipRatio` and
   * `slipAngle` (degrees) the wheel's own slips from its motion, `transientSlipRatio` and `transientSlipAngle` those
   * the curves read (from the contact's deflections, at most 1 and 45); `outside` the limits of the tyre's fit passed
   * now. */
  tyres?: Array<{ inContact: boolean; contact: Vec3; normal: Vec3; forward: Vec3; deflection: number; load: number; force: Vec3; slipRatio: number; slipAngle: number;
    transientSlipRatio: number; transientSlipAngle: number; outside: MbdTyreLimit[] }>;
  /** Per speed held: the force (N) along its `dir` that holds it. */
  speeds?: Array<{ force: number }>;
  torques?: Array<{ torque: number }>;
  /** With `dynamics`, N mm: the total `kinetic + potential + dissipated + contact - input` stays put but for the
   * integration's error; `contact` is what went into the tyres' contact deflections (it may come back). */
  energy?: { kinetic: number; potential: number; dissipated: number; contact: number; input: number };
  /** With `dynamics`: the worst joint equation at the frame, mm. */
  residual?: number;
  /** At, or since the last frame through, a singular position: branch and forces there are not reliable. With
   * `dynamics`: some time step since the last frame passed or came near one (the joints' conditioning below 0.03), or
   * the frame is near one. */
  singular?: boolean;
  /** The resting position broke (snap-through) between the last frame and this one. */
  jumped?: boolean | null;
  /** `balanced` and `determined`. */
  held: boolean;
  /** The joints carry the loads; the forces are given. */
  balanced?: boolean;
  /** The joints fix every body. */
  determined?: boolean;
}

/** A Magic Formula curve: `D sin(C atan(B x - E (B x - atan(B x))))`, `D = mu * load`. */
export interface MbdTyreCurve { B: number; C: number; E: number; mu: number }
export type MbdTyreLimit = 'load' | 'slipAngle' | 'slipRatio' | 'speed' | 'twoPoints';

export interface MbdReport {
  frames: MbdFrame[];
  /** With `dynamics`: how the integration went; `drift` mm, `energyError` N mm. */
  dynamics?: { method: string; steps: number; rejected: number; evaluations: number; shortestStep: number; longestStep: number; drift: number; energyError: number;
    /** The largest change (mm/s) the starting velocities needed to meet the joints and held speeds. */
    startChange: number;
    /** Per tyre over the whole run, after every time step: `load` [least, most] while on the road. */
    tyres: Array<{ load: [number, number]; slipAngle: number; slipRatio: number; leftRoad: boolean; outside: MbdTyreLimit[] }>;
    /** Per cable: how often it went slack and was taken taut again, and what its snaps took (N mm). */
    cables?: Array<{ joint: number; slackened: number; tightened: number; snapLoss: number }> };
  error: { code: 'unsolved' | 'badInput'; frame: number; message: string } | null;
}

/** Run a mechanism simulation (stateless). A sweep that cannot be solved is not thrown: see `MbdReport.error`. */
export async function mbdRun(kernel: KernelTransport, req: MbdRequest): Promise<MbdReport> {
  return call<MbdReport>(kernel, { ...req, type: 'mbdRun' });
}

/** A joint of `mbdFromMates`: an `MbdJoint` (passed to `mbdRun` as it is; the other fields are ignored there) and the mates it stands for. */
export type MbdMateJoint = MbdJoint & {
  /** The driver of the joint, else its first mate. */
  mate: string;
  mates: string[];
  /** The document's drivers of this joint: joint coordinate (hinge angle deg, slider travel mm, 0 as assembled) = `scale * (value - zero)`. */
  drivers?: Array<{ mate: string; zero: number; scale: number }>;
  /** Range in the joint's coordinate (the drivers' own ranges and `limits` mates); for a sweep, not read by mbdRun. */
  min?: number;
  max?: number;
  /** What the export holds that the pose solver leaves to a closed loop. */
  note?: string;
};

/** The open assembly's mates as mbdRun bodies and joints (docs/mbd-mates.md). */
export interface MbdFromMatesReport {
  /** Fixed components and those rigid with them; `null` ends of joints. */
  ground: string[];
  groundMates: string[];
  /** `mass` kg, `centre`, `inertia` kg mm^2 [xx, yy, zz, xy, xz, yz] only when every component has a density. */
  bodies: Array<{ name: string; components: string[]; mates: string[]; origin: Vec3; mass?: number; centre?: Vec3; inertia?: [number, number, number, number, number, number] }>;
  joints: MbdMateJoint[];
  unmapped: Array<{ mate: string; reason: string }>;
  notes: string[];
}

/** Export the assembly's mates for `mbdRun`. `densities`: kg/m^3 by component id. */
export async function mbdFromMates(kernel: KernelTransport, req: { densities?: Record<string, number> } = {}, opts: QueryOpts = {}): Promise<MbdFromMatesReport> {
  const r = await call<MbdFromMatesReport & { error?: string }>(kernel, { type: 'mbdFromMates', tag: opts.tag ?? 'main', ...req });
  if (r.error) throw new Error(r.error);
  return r;
}

export interface SectionsReport {
  axis: number[];
  range: [number, number];
  rule: 'midpoint' | 'trapezoid';
  positions: number[];
  areas: number[];
  loops: number[];
  /** Volume integrated from the areas, the exact massProps volume and their relative difference. */
  volume: number;
  /** Absent with `exact: false` (massProps skipped). */
  exactVolume?: number;
  volumeError?: number;
}

/** A stack of sections along an axis (default 21 cell centres) and the volume they integrate to. */
export async function sections(
  kernel: KernelTransport,
  opts: QueryOpts & { axis?: 'x' | 'y' | 'z' | number[]; n?: number; positions?: number[]; exact?: boolean } = {},
): Promise<SectionsReport> {
  const msg: Record<string, unknown> = { type: 'sections', tag: opts.tag ?? 'main' };
  if (opts.axis !== undefined) msg.axis = opts.axis;
  if (opts.n !== undefined) msg.n = opts.n;
  if (opts.positions !== undefined) msg.positions = opts.positions;
  if (opts.exact !== undefined) msg.exact = opts.exact;
  return call<SectionsReport>(kernel, msg);
}

export interface ProbePointResult {
  inside: boolean | 'boundary';
  /** Signed distance to the nearest face (negative inside). */
  distance: number | null;
  face: string | null;
  nearest: number[] | null;
}

export interface ProbeRayHit {
  t: number;
  point: number[];
  face: string;
  entering: boolean;
  tangent?: boolean;
}

export interface ProbeReport {
  points?: ProbePointResult[];
  rays?: Array<{ hits: ProbeRayHit[] }>;
}

/** Point containment / signed distance and ray hit lists (at most 2000 of each per call). */
export async function probe(
  kernel: KernelTransport,
  q: { points?: number[][]; rays?: Array<{ origin: number[]; dir: number[] }> },
  opts: QueryOpts = {},
): Promise<ProbeReport> {
  return call<ProbeReport>(kernel, { type: 'probe', tag: opts.tag ?? 'main', ...q });
}

// ---------------------------------------------------------------- measurement and analysis (read-only)

/** An entity: face id | edge key | `V<n>` | `lump:<n>` | `body` | [x, y, z] | `{face|edge|vertex|lump|point}`. */
export type MeasureEntity = string | number[] | Record<string, unknown> | Array<string | number[] | Record<string, unknown>>;

export interface EntityRef {
  kind: 'face' | 'edge' | 'vertex' | 'point';
  id?: string;
}

export interface DistanceReport {
  /** Minimum distance (0 when the entities touch or one solid lies inside the other). */
  distance: number;
  pointA: number[];
  pointB: number[];
  /** The face / edge / vertex the closest point lies on. */
  a: EntityRef;
  b: EntityRef;
  intersects: boolean;
  intersection?: { kind: 'point' | 'curve' | 'area' | 'containment' };
  /** Unit vector A to B, null when the distance is 0. */
  direction: number[] | null;
  boundaryDistance?: number;
}

/** Minimum distance of two entities of the tag's body (or `b` in another tag via `tagB`). */
export async function distance(
  kernel: KernelTransport,
  a: MeasureEntity,
  b: MeasureEntity,
  opts: QueryOpts & { tagB?: string; samples?: number } = {},
): Promise<DistanceReport> {
  const msg: Record<string, unknown> = { type: 'distance', tag: opts.tag ?? 'main', a, b };
  if (opts.tagB !== undefined) msg.tagB = opts.tagB;
  if (opts.samples !== undefined) msg.opts = { samples: opts.samples };
  return call<DistanceReport>(kernel, msg);
}

export interface MaxDistanceReport {
  maxDistance: number;
  location: number[];
  nearest: number[];
  /** The true one-sided distance is at most `maxDistance + errorBound`. */
  errorBound: number;
  upperBound: number;
  rms: number;
  samples: number;
  face?: string;
}

export interface HausdorffReport {
  hausdorff: number;
  errorBound: number;
  aToB: MaxDistanceReport;
  bToA: MaxDistanceReport;
}

/** One-sided maximum of the minimum distance from `a` to `b` (default: whole bodies), by dense sampling. */
export async function maxDistance(
  kernel: KernelTransport,
  q: { a?: MeasureEntity; b?: MeasureEntity; tagB?: string; samples?: number; both?: false },
  opts?: QueryOpts,
): Promise<MaxDistanceReport>;
export async function maxDistance(
  kernel: KernelTransport,
  q: { a?: MeasureEntity; b?: MeasureEntity; tagB?: string; samples?: number; both: true },
  opts?: QueryOpts,
): Promise<HausdorffReport>;
export async function maxDistance(
  kernel: KernelTransport,
  q: { a?: MeasureEntity; b?: MeasureEntity; tagB?: string; samples?: number; both?: boolean } = {},
  opts: QueryOpts = {},
): Promise<MaxDistanceReport | HausdorffReport> {
  const msg: Record<string, unknown> = { type: 'maxDistance', tag: opts.tag ?? 'main' };
  if (q.a !== undefined) msg.a = q.a;
  if (q.b !== undefined) msg.b = q.b;
  if (q.tagB !== undefined) msg.tagB = q.tagB;
  const o: Record<string, unknown> = {};
  if (q.samples !== undefined) o.samples = q.samples;
  if (q.both !== undefined) o.both = q.both;
  if (Object.keys(o).length) msg.opts = o;
  return call<MaxDistanceReport | HausdorffReport>(kernel, msg);
}

export interface ThicknessSample {
  thickness: number;
  point: number[];
  farPoint: number[];
  face: string;
  farFace: string;
  direction: number[];
}

export interface ThicknessReport {
  method: 'ray' | 'sphere';
  samples: number;
  noExit: number;
  minThickness: number | null;
  location?: ThicknessSample;
  meanThickness?: number;
  clusterRadius?: number;
  /** The thinnest places, thinnest first, at least `clusterRadius` apart. */
  thin: ThicknessSample[];
}

/** Minimum wall thickness (ray cast along the inward normal; `method: 'sphere'` refines with inscribed balls). */
export async function thickness(
  kernel: KernelTransport,
  q: { samples?: number; top?: number; radius?: number; below?: number; method?: 'ray' | 'sphere'; sphereSamples?: number } = {},
  opts: QueryOpts = {},
): Promise<ThicknessReport> {
  return call<ThicknessReport>(kernel, { type: 'thickness', tag: opts.tag ?? 'main', opts: q });
}

export type ThicknessAtReport =
  | { distanceToSurface: number; result: ThicknessSample }
  | { min: ThicknessSample; max: number; mean: number; samples: number };

/** Thickness at the surface point nearest to `point`, or min / max / mean over a face. */
export async function thicknessAt(
  kernel: KernelTransport,
  q: { point: number[] } | { face: string; samples?: number },
  opts: QueryOpts = {},
): Promise<ThicknessAtReport> {
  return call<ThicknessAtReport>(kernel, { type: 'thicknessAt', tag: opts.tag ?? 'main', ...q });
}

/** One option of the Fillet / Chamfer panel: whether the kernel builds it for the picked edges, and when not, why (a plain sentence). */
export interface BlendOptionSupport {
  ok: boolean;
  reason?: string;
  /** fullRound only, when ok: the faces to give the feature as side1 / center / side2 */
  side1?: string;
  center?: string;
  side2?: string;
}

export interface BlendOptionsReport {
  edgeKinds: { straight: number; circle: number; ellipse: number; spline: number; other: number };
  /** two of the picked edges share a vertex */
  adjacent: boolean;
  /** the picks close a smooth ring of free-form edges (the rim of a closed spline) */
  closedSmoothRing: boolean;
  /** present unless kind is 'chamfer' */
  fillet?: Record<'circular' | 'conic' | 'chordal' | 'curvature' | 'variableRadius' | 'fullRound', BlendOptionSupport>;
  /** present unless kind is 'fillet' */
  chamfer?: Record<'equal' | 'distances' | 'angle' | 'variable', BlendOptionSupport>;
}

/** Which round and chamfer options the kernel takes for the picked edges (cheap: no blend is built). `ok: true` means no known
 *  structural reason against it; a size that is too large still fails when built. */
export async function blendOptions(
  kernel: KernelTransport,
  picks: { faces: string[]; at?: number[] }[],
  q: { kind?: 'fillet' | 'chamfer' } = {},
  opts: QueryOpts = {},
): Promise<BlendOptionsReport> {
  return call<BlendOptionsReport>(kernel, { type: 'blendOptions', tag: opts.tag ?? 'main', picks, ...(q.kind ? { kind: q.kind } : {}) });
}

export interface ClosestPointResult {
  distance: number;
  point: number[];
  entity: EntityRef & { face?: string };
  uv?: number[];
  t?: number;
  /** `on: 'body'` only: signed distance (negative inside) and the unwrapped nearest hit. */
  signedDistance?: number;
  inside?: boolean;
  nearest?: ClosestPointResult;
}

export interface ClosestPointReport {
  on: 'body' | 'face' | 'edge' | 'vertex';
  results: Array<ClosestPointResult | ClosestPointResult[] | null>;
}

/** Closest face / edge / vertex of the body to many points (at most 2000). `k` > 1 lists the k nearest entities. */
export async function closestPoint(
  kernel: KernelTransport,
  points: number[][],
  q: { on?: 'body' | 'face' | 'edge' | 'vertex'; ids?: MeasureEntity; k?: number } = {},
  opts: QueryOpts = {},
): Promise<ClosestPointReport> {
  return call<ClosestPointReport>(kernel, { type: 'closestPoint', tag: opts.tag ?? 'main', points, ...q });
}

export interface EdgeAngle {
  edge: string;
  faces: string[];
  /** Interior dihedral angle in degrees, through the material (90 for a box edge, 270 for a re-entrant one). */
  angle: number;
  normalAngle: number;
  type: 'convex' | 'concave' | 'smooth';
  min: number;
  max: number;
  at: number[];
}

export interface DraftFace {
  face: string;
  draft: number;
  min: number;
  max: number;
  class: 'ok' | 'vertical' | 'undercut' | 'parting';
}

export interface AnglesReport {
  edges?: EdgeAngle[];
  between?: { angle?: number; normalAngle: number; type?: string; sharedEdge?: string; distance?: number; parallel?: boolean };
  draft?: DraftFace[];
  violations?: string[];
}

/** Dihedral angles of edges (`'all'` or keys), the angle between two faces, and draft angles against a pull direction. */
export async function angles(
  kernel: KernelTransport,
  q: { edges?: 'all' | string[]; faces?: [string, string]; draft?: { pull: number[]; faces?: 'all' | string[]; min?: number } },
  opts: QueryOpts = {},
): Promise<AnglesReport> {
  return call<AnglesReport>(kernel, { type: 'angles', tag: opts.tag ?? 'main', ...q });
}

export interface ClearancePair {
  a: string;
  b: string;
  distance: number;
  /** `gap`: air between the faces; `wall`: material between them (a thin wall); `contact`. */
  kind: 'gap' | 'wall' | 'contact';
  pointA: number[];
  pointB: number[];
}

export interface ClearanceReport {
  min: number;
  count: number;
  pairsTested: number;
  truncated: boolean;
  pairs: ClearancePair[];
}

/** Face pairs closer than `min` (non-adjacent), sorted by distance. */
export async function clearance(
  kernel: KernelTransport,
  q: { min: number; a?: MeasureEntity; b?: MeasureEntity; include?: 'gap' | 'wall' | 'both'; limit?: number },
  opts: QueryOpts = {},
): Promise<ClearanceReport> {
  const { include, limit, ...rest } = q;
  const msg: Record<string, unknown> = { type: 'clearance', tag: opts.tag ?? 'main', ...rest };
  const o: Record<string, unknown> = {};
  if (include !== undefined) o.include = include;
  if (limit !== undefined) o.limit = limit;
  if (Object.keys(o).length) msg.opts = o;
  return call<ClearanceReport>(kernel, msg);
}

export interface SymmetryPlane {
  origin: number[];
  normal: number[];
  basis: string;
  maxDeviation: number;
  rmsDeviation: number;
  symmetric: boolean;
  worstPoint: number[];
}

export interface SymmetryReport {
  tol: number;
  samples: number;
  symmetric: SymmetryPlane[];
  best: SymmetryPlane | null;
  planes: SymmetryPlane[];
}

/** Mirror symmetry: candidate planes (coordinate and principal axes through the centre of mass, or `planes`) with the sampled deviation of the mirrored surface. */
export async function symmetry(
  kernel: KernelTransport,
  q: { planes?: Array<{ origin: number[]; normal: number[] }>; samples?: number; tol?: number } = {},
  opts: QueryOpts = {},
): Promise<SymmetryReport> {
  const msg: Record<string, unknown> = { type: 'symmetry', tag: opts.tag ?? 'main' };
  if (q.planes !== undefined) msg.planes = q.planes;
  const o: Record<string, unknown> = {};
  if (q.samples !== undefined) o.samples = q.samples;
  if (q.tol !== undefined) o.tol = q.tol;
  if (Object.keys(o).length) msg.opts = o;
  return call<SymmetryReport>(kernel, msg);
}

export interface ExtremeEnd {
  /** Signed position along `direction` (dot product of the point with the unit direction). */
  value: number;
  point: number[];
  /** The face / edge / vertex the extreme lies on (faces first, then edges, then vertices). */
  entity: EntityRef | null;
  /** Everything that attains the extreme (at most 20). */
  at: EntityRef[];
}

export interface ExtremaReport {
  /** The unit direction measured along. */
  direction: number[];
  min: ExtremeEnd;
  max: ExtremeEnd;
  /** `max.value - min.value`: the extent of the entity along `direction`. */
  extent: number;
  /** `vertices`: exact (planar faces, straight edges); `sampled+refined`: curved faces / edges, see docs. */
  method: 'vertices' | 'sampled+refined';
  exact: boolean;
  samples: number;
  truncated: boolean;
  elapsedMs: number;
}

/** Lowest and highest point of the body (or the entity `of`) along `dir`, with what they lie on. */
export async function extrema(
  kernel: KernelTransport,
  q: { dir: number[]; of?: MeasureEntity; samples?: number },
  opts: QueryOpts = {},
): Promise<ExtremaReport> {
  const msg: Record<string, unknown> = { type: 'extrema', tag: opts.tag ?? 'main', dir: q.dir };
  if (q.of !== undefined) msg.of = q.of;
  if (q.samples !== undefined) msg.opts = { samples: q.samples };
  return call<ExtremaReport>(kernel, msg);
}

export interface ImportReport {
  errors: Array<[string, { code: string; params: Record<string, unknown> }]>;
  /** Non-fatal findings of the import, same `[feature, {code, params}]` shape as `errors` (e.g. `importStepParts`: what each
   *  solid / surface of a multi-part file became). Always an array; empty when the kernel sent none. */
  warnings: Array<[string, { code: string; params: Record<string, unknown> }]>;
  body?: { faces?: unknown[]; edges?: unknown[]; box?: { min: number[]; max: number[] } } | null;
  [key: string]: unknown;
}

/** What an export asks of the mesh: a preset and/or an absolute chord height (the largest distance of a facet from the true surface, mm). */
export interface ExportMeshOpts {
  /** `coarse` (about ten times the viewer's chord), `normal` (the viewer's, the default) or `fine` (a quarter of it). */
  quality?: 'coarse' | 'normal' | 'fine';
  /** replaces the preset's chord; raised to a millionth of the part's size when smaller (`chordRaised`) */
  chord_mm?: number;
}
export interface ExportMeshReport {
  /** the chord height and angle (radians) the mesh was made with */
  chord: number;
  angle: number;
  chordRaised: boolean;
  triangles: number;
  /** ids of the faces that could not be meshed (left out of the mesh) */
  failed: string[];
  /** positions (9 floats per triangle), triFace (the face index of each triangle) and faceIds (the ids those indices name); normals are not sent */
  mesh: MeshData;
}

/** The tag's body meshed at an export tolerance (nothing is changed in the session). Throws on a refused option (`quality`, `chord_mm`) or no body. */
export async function exportMesh(kernel: KernelTransport, o: ExportMeshOpts = {}, opts: QueryOpts = {}): Promise<ExportMeshReport> {
  const msg: Record<string, unknown> = { type: 'exportMesh', tag: opts.tag ?? 'main' };
  if (o.quality !== undefined) msg.quality = o.quality;
  if (o.chord_mm !== undefined) msg.chord_mm = o.chord_mm;
  const r = await call<Record<string, unknown>>(kernel, msg);
  const faces = (r.faces as string[] | undefined) ?? [];
  return {
    chord: r.chord as number,
    angle: r.angle as number,
    chordRaised: r.chordRaised === true,
    triangles: r.triangles as number,
    failed: (r.failed as string[] | undefined) ?? [],
    mesh: meshFromBody({ faces: faces.map((id) => ({ id })), mesh: { positions: r.positions as never, triFace: r.triFace as never } }),
  };
}

/** STEP export of the tag's body as text. */
export async function step(kernel: KernelTransport, name: string, opts: QueryOpts = {}): Promise<string> {
  const res = await call<string>(kernel, { type: 'step', tag: opts.tag ?? 'main', name });
  if (typeof res !== 'string') throw new Error('step did not return text');
  return res;
}

/** Import STEP/SAT text into a fresh tag; reply is regen-shaped. */export async function importStep(
  kernel: KernelTransport,
  data: string,
  opts: { name?: string; tag?: string } = {},
): Promise<ImportReport> {
  const res = await call<ImportReport>(kernel, { type: 'importStep', tag: opts.tag ?? 'imp', name: opts.name ?? 'import', data });
  return { ...res, errors: res.errors ?? [], warnings: res.warnings ?? [] };
}

/** A face of the BRep file, in OCCT's map order (`index` is FreeCAD's `Face<index>`). `id` is its face id in the body (`I<part>.F<index>`). */
export interface BrepSourceFace {
  index: number;
  id: string;
  /** the part (solid or surface body) of the file the face was read into, from 1 */
  part: number;
  /** the surface kind in the file: plane, cylinder, cone, sphere, torus, extrusion, revolution, spline, offset */
  kind: string;
  status: 'built' | 'refused';
  /** why a refused face was left out */
  reason?: string;
}
/** An edge of the BRep file, in OCCT's map order (`index` is FreeCAD's `Edge<index>`), found again by the faces that use it and its midpoint. */
export interface BrepSourceEdge {
  index: number;
  /** `index` of the faces that use the edge (one or two) */
  faces: number[];
  mid: number[];
  start: number[];
  end: number[];
  kind: string;
  length: number;
  /** a pole or apex edge: it has no curve and no counterpart in the body */
  degenerate: boolean;
}
export interface BrepImportReport extends ImportReport {
  import?: {
    format: 'brep';
    /** what the root shape of the file is: solid, compound, compsolid, shell, face */
    root: string;
    /** wires, edges and vertices of the file that belong to no face (left out) */
    freeCurves: number;
    sourceIndex: { faces: BrepSourceFace[]; edges: BrepSourceEdge[] };
    [key: string]: unknown;
  };
}

/**
 * Import OCCT BRep text (a `.brp` member of a FreeCAD FCStd document) into a fresh tag; reply is regen-shaped like importStep, plus
 * `import.sourceIndex` with the file's own numbering of faces and edges: FreeCAD's `Face5` is the face whose `index` is 5 (id `I<part>.F5`).
 * Valid solids come in the tag's body, anything else in `surfaces`. `unit` is only ever millimetres (the text has no units).
 */
export async function importBrep(
  kernel: KernelTransport,
  data: string,
  opts: { name?: string; tag?: string; heal?: boolean | 'off' | Record<string, unknown>; unit?: 'mm' } = {},
): Promise<BrepImportReport> {
  const msg: Record<string, unknown> = { type: 'importBrep', tag: opts.tag ?? 'imp', name: opts.name ?? 'import', data };
  if (opts.heal !== undefined) msg.heal = opts.heal;
  if (opts.unit !== undefined) msg.unit = opts.unit;
  const res = await call<BrepImportReport>(kernel, msg);
  return { ...res, errors: res.errors ?? [], warnings: res.warnings ?? [] };
}

/** Import a SolidWorks .SLDPRT part (base64 of the file bytes) into a fresh tag; reply is regen-shaped like importStep. */
export async function importSldprt(
  kernel: KernelTransport,
  data: string,
  opts: { name?: string; tag?: string } = {},
): Promise<ImportReport> {
  const res = await call<ImportReport>(kernel, { type: 'importSldprt', tag: opts.tag ?? 'imp', name: opts.name ?? 'import', data });
  return { ...res, errors: res.errors ?? [], warnings: res.warnings ?? [] };
}

/** Import a bare Parasolid file (.x_t or .x_b; base64 of the file bytes) into a fresh tag; reply is regen-shaped like importStep. */
export async function importXt(
  kernel: KernelTransport,
  data: string,
  opts: { name?: string; tag?: string } = {},
): Promise<ImportReport> {
  const res = await call<ImportReport>(kernel, { type: 'importXt', tag: opts.tag ?? 'imp', name: opts.name ?? 'import', data });
  return { ...res, errors: res.errors ?? [], warnings: res.warnings ?? [] };
}

/** One component of a SolidWorks assembly tree (`sldasmTree`, book/src/io/sldprt.md). Lengths in mm. */
export interface SldasmComponent {
  name: string;
  model: string;
  part: string | null;
  kind: 'part' | 'assembly' | null;
  configuration: string;
  /** 4x4 row-major, column vectors, mm, relative to the parent assembly. */
  transform: number[];
  suppressed: boolean;
  hidden: boolean;
  virtual: boolean;
  excludeFromBom: boolean;
  flexible: boolean;
  bbox: number[] | null;
  children: SldasmComponent[];
}

export interface SldasmMateOperand {
  component: string | null;
  ref: string | null;
  kind: 'plane' | 'face' | 'named' | 'component';
}

/** What became of a mate with `joints: true`: converted into a joint, or skipped with the reason. */
export type SldasmMateOutcome =
  | { status: 'converted'; joint: string; components?: [string, string]; residual?: { distance: number; angle: number } }
  | { status: 'skipped'; reason: string; components?: [string, string]; residual?: { distance: number; angle: number } };

export interface SldasmMate {
  type: string;
  name: string;
  id: number;
  class: string | null;
  a: SldasmMateOperand | null;
  b: SldasmMateOperand | null;
  more: SldasmMateOperand[];
  suppressed: boolean;
  /** Side records found in the mate's record. */
  sides: number;
  check: { status: 'holds' | 'violated' | 'unchecked'; reason: string | null; residual: number | null };
  outcome?: SldasmMateOutcome;
}

export interface SldasmFrame { o: number[]; x: number[]; y: number[]; z: number[] }

/** A connector joint written for a pair of rigid bodies (`component` = the `insertPart` feature id). */
export interface SldasmJoint {
  id: string;
  kind: 'fastened' | 'revolute' | 'slider' | 'cylindrical' | 'planar';
  a: { component: string; name: string; connector: string };
  b: { component: string; name: string; connector: string };
  /** Names of the mates it stands for. */
  mates: string[];
  /** The joint frame in the assembly (mm). */
  frame: SldasmFrame;
  /** The kernel's residual of the joint at the stored placements (mm, rad). */
  residual: { distance: number; angle: number };
}

export interface SldasmTreeOk {
  ok: true;
  name: string;
  configuration: string;
  configurations: { name: string; active: boolean; id: number | null }[];
  count: number;
  components: SldasmComponent[];
  /** The component taken as grounded: the first one not suppressed (the file stores no fixed flag that was confirmed). */
  grounded: { name: string; by: 'first-component' } | null;
  notes: string[];
  mates?: SldasmMate[];
  matesStream?: string | null;
  mateSummary?: { total: number; suppressed?: number; folders?: number; byType?: Record<string, number>; holds?: number; violated?: number; unchecked?: number; converted?: number; skipped?: number };
  mateNotes?: string[];
  /** With `asPart`: the assembly as a part document of `insertPart` features (and connectors and mates with `joints`). */
  part?: Record<string, unknown>;
  /** With `asPart`: referenced part files that were not supplied. */
  unresolved?: string[];
  /** With `asPart`: every document the components refer to, and whether it was supplied. */
  referenced?: { file: string; kind: 'part' | 'assembly' | null; supplied: boolean }[];
  partNotes?: string[];
  suppressedSkipped?: number;
  mateMapping?: { mapped: number; skipped?: number; joints?: SldasmJoint[]; reason: string };
}

export interface SldasmTreeFailed { ok: false; code: string; reason: string }

export type SldasmTreeResult = SldasmTreeOk | SldasmTreeFailed;

export interface SldasmTreeOpts {
  /** Configuration of the top assembly (default: the one the file was saved in). */
  configuration?: string;
  /** Also answer `part`, a part document of `insertPart` features. */
  asPart?: boolean;
  /** The parts' documents by referenced file name (case-insensitive), e.g. from `sldprtAsPart`; others stay empty stand-ins. */
  parts?: Record<string, unknown>;
  /** `nested` keeps each rigid sub-assembly as one component (default `flatten`). */
  subassemblies?: 'flatten' | 'nested';
  /** Decode the mates (default true). */
  mates?: boolean;
  /** With `asPart`: convert the mates that give an exact connector joint (each checked at the stored placements). */
  joints?: boolean;
}

/**
 * The component tree of a SolidWorks .SLDASM file (base64 of the bytes), its mates and, with `asPart`, a part document that
 * places the supplied parts; with `joints` the mates become connector joints where that is exact, each mate's `outcome` saying
 * what became of it. Read only. A file that is not a readable assembly answers `{ok:false, code, reason}`.
 */
export async function sldasmTree(kernel: KernelTransport, data: string, opts: SldasmTreeOpts = {}): Promise<SldasmTreeResult> {
  const msg: Record<string, unknown> = { type: 'sldasmTree', data };
  for (const k of ['configuration', 'asPart', 'parts', 'subassemblies', 'mates', 'joints'] as const) {
    if (opts[k] !== undefined) msg[k] = opts[k];
  }
  return call<SldasmTreeResult>(kernel, msg);
}

/**
 * Import a SketchUp .skp file (base64 of the file bytes; both the 2021+ and the classic containers) into a fresh tag.
 * The body is a surface model of planar faces (holes kept); `import.faceMaterials[n]` is the index into `import.materials`
 * (colour, opacity) of face `skp.F<n>`. Hidden geometry is skipped unless `opts.hidden`.
 */
/** Orientation of an imported SketchUp model: 'z' as in the file (Z up, kernel default), 'y' Z becomes Y, (x,y,z) -> (x,z,-y), 'yFlip' upside down variant of 'y', (x,y,z) -> (-x,-z,-y). */
export type SkpUp = 'z' | 'y' | 'yFlip';

export async function importSkp(
  kernel: KernelTransport,
  data: string,
  opts: { name?: string; tag?: string; hidden?: boolean; maxFaces?: number; up?: SkpUp } = {},
): Promise<ImportReport> {
  const msg: Record<string, unknown> = { type: 'importSkp', tag: opts.tag ?? 'imp', name: opts.name ?? 'import', data };
  const o: Record<string, unknown> = {};
  if (opts.hidden !== undefined) o.hidden = opts.hidden;
  if (opts.maxFaces !== undefined) o.maxFaces = opts.maxFaces;
  if (opts.up !== undefined) o.up = opts.up;
  if (Object.keys(o).length) msg.opts = o;
  const res = await call<ImportReport>(kernel, msg);
  return { ...res, errors: res.errors ?? [], warnings: res.warnings ?? [] };
}

/**
 * Import a Fusion 360 .f3d / .f3z file, or one .smb body blob (base64 of the bytes), into a fresh tag (docs/f3d.md). The valid
 * solids are the tag's body, every other ASM body a surface body `import.P<k>`; `import.report` says in plain English what was
 * read and what was left out. By default only the design's own bodies are read (the top-level bodies of the history blob, or of the
 * plain blobs of a document without one); `opts.allBodies` reads every body of every blob, and with it `opts.history` also reads the
 * history bodies that are twins of plain ones.
 */
export async function importF3d(
  kernel: KernelTransport,
  data: string,
  opts: { name?: string; tag?: string; history?: boolean; allBodies?: boolean } = {},
): Promise<ImportReport> {
  const msg: Record<string, unknown> = { type: 'importF3d', tag: opts.tag ?? 'imp', name: opts.name ?? 'import', data };
  if (opts.history !== undefined || opts.allBodies !== undefined) msg.opts = { history: opts.history, allBodies: opts.allBodies };
  const res = await call<ImportReport>(kernel, msg);
  return { ...res, errors: res.errors ?? [], warnings: res.warnings ?? [] };
}

/**
 * `importF3d` with the decoder loaded on demand (docs/f3d-lazy.md): the main kernel wasm has no .f3d decoder, so the bytes are
 * decoded by the separate `ck_f3d.wasm` (kernel-client `loadF3dDecoder`, fetched the first time) and the main kernel gets the
 * decoded bodies as `importF3d`'s `decoded`. The reply is the one `importF3d` gives. A file that cannot be read answers
 * `errors` (as `importF3d` does) and leaves the tag alone; no decoder at all throws `F3dDecoderMissingError` (code
 * `f3d.decoderMissing`), unless the kernel itself can decode (a native service built with it), which is tried first as a fallback.
 */
export async function importF3dLazy(
  kernel: KernelTransport,
  bytes: Uint8Array,
  opts: { name?: string; tag?: string; history?: boolean; allBodies?: boolean } = {},
): Promise<ImportReport> {
  const name = opts.name ?? 'import';
  let decoder: F3dDecoder;
  try {
    decoder = await loadF3dDecoder();
  } catch (e) {
    if (!(e instanceof F3dDecoderMissingError)) throw e;
    // no second wasm: a kernel that carries the decoder inline still answers
    const res = await importF3d(kernel, bytesToBase64(bytes), opts);
    const missing = res.errors.find(([, err]) => err.code === F3D_DECODER_MISSING);
    if (missing) throw e;
    return res;
  }
  const d = decoder.decode(bytes, { name, history: opts.history, allBodies: opts.allBodies });
  if (d.errors) return { errors: d.errors, warnings: [], body: null };
  const msg: Record<string, unknown> = { type: 'importF3d', tag: opts.tag ?? 'imp', name, decoded: d.decoded };
  const res = await call<ImportReport>(kernel, msg);
  return { ...res, errors: res.errors ?? [], warnings: res.warnings ?? [] };
}

/**
 * The timeline of a Fusion 360 file as a ck-part feature list per design (docs/f3d-lazy.md): the lazily loaded decoder wasm reads the
 * design dump (`f3dDump`), the MAIN kernel maps it (`f3dFeatures`; the mapping regenerates the history so far to find the edges and
 * faces it names, which only the kernel can do) and checks the history against the imported body. Each design's `check.verdict` says
 * whether the history is the design's. Throws `F3dDecoderMissingError` when no decoder wasm is configured.
 */
export async function f3dFeatures(kernel: KernelTransport, bytes: Uint8Array, opts: { name?: string } = {}): Promise<F3dFeaturesResult> {
  const decoder = await loadF3dDecoder();
  const d = decoder.dump(bytes, { name: opts.name });
  if (d.errors) return { errors: d.errors };
  return call<F3dFeaturesResult>(kernel, { type: 'f3dFeatures', designs: d.designs });
}

/** Options of `meshToSolid` (docs/spec-agent-interface.md, "Mesh to solid"); lengths in mm, `undefined` = the kernel's default. */
export interface MeshToSolidOpts {
  /** vertices closer than this are one (default 1e-6 of the bounding-box diagonal) */
  weldTol?: number;
  /** largest distance (mm) and angle (degrees) of a triangle from the plane of the face it is merged into */
  planeTol?: number;
  angleTolDeg?: number;
  /** limits: refused with meshTooLarge above */
  maxTriangles?: number;
  maxFaces?: number;
  /** refit cylinders, cones and spheres (default true) */
  analytic?: boolean;
  /** chord sag of a facet from a fitted surface, and largest distance of a facet corner from it */
  tol?: number;
  fitTol?: number;
  /** measure the result against the mesh (default true) */
  deviation?: boolean;
  /**
   * Close an open mesh before the watertight check: `true` for the defaults. Off by default (an open mesh is refused with
   * meshNotWatertight). The reply's `closing` lists what was welded, stitched and filled.
   */
  close?: boolean | MeshCloseOpts;
  /**
   * Quadric decimation within a deviation tolerance, run right after the weld (docs/spec-agent-interface.md, "Decimation of
   * scans"): the way to convert a scan that would be refused as meshTooLarge. The reply's `import.decimation` is the report.
   */
  decimate?: MeshDecimateOpts;
}

/** Options of `meshDecimate` and of `meshToSolid`'s `decimate` (lengths in mm). */
export interface MeshDecimateOpts {
  /** largest distance of the result from the input surface (required) */
  tol: number;
  /** stop at this many triangles (default: as far as `tol` allows) */
  targetTriangles?: number;
  /** keep edges whose faces meet at more than this angle (degrees) as creases (default none) */
  keepAngleDeg?: number;
}

/** The report of a decimation (`meshDecimate` reply without the buffers; `import.decimation` of `meshToSolid`). */
export interface MeshDecimateReport {
  triangles: number;
  vertices: number;
  inputTriangles: number;
  inputVertices: number;
  collapses: number;
  tol: number;
  /** the tolerance the collapses were held to in the run that was kept */
  internalTol: number;
  attempts: number;
  /** `target`, `tolerance` (no further collapse stays within tol) or `verification` (the mesh is unchanged) */
  stoppedBy: 'target' | 'tolerance' | 'verification';
  watertight: boolean;
  boundaryEdges: number;
  creaseEdges: number;
  refused: { topology: number; flip: number; deviation: number; clearance: number };
  /** measured on the finished mesh, both ways (`max` is at most `tol`) */
  deviation: { max: number; rms: number; samples: number; inputToResult: number; resultToInput: number };
  selfIntersections: number;
  inputSelfIntersections?: number;
}

/** The reply of `meshDecimate`: the report, the mesh (`positions` x y z per vertex, `indices` three per triangle) and the refusals. */
export interface MeshDecimateResult extends MeshDecimateReport {
  positions: Float32Array;
  indices: Uint32Array;
  /** `[["import", {code, params:{message, hint, ...}}]]` when the mesh was refused (then there is no mesh) */
  errors: unknown[];
}

/** Options of `meshToSolid`'s `close` (lengths in mm). */
export interface MeshCloseOpts {
  /** vertices on gaps closer than this are one, a boundary vertex this close to an open edge splits it (default 1e-4 of the diagonal) */
  tolerance?: number;
  /** fill the holes that remain (default true; false: only weld and stitch) */
  fill?: boolean;
  /** a hole is filled when it has at most this many edges (default 500) ... */
  maxHoleEdges?: number;
  /** ... and at most this fraction of the mesh's surface area (default 0.25) */
  maxHoleArea?: number;
  /** a hole loop is planar (planar cap) within this fraction of its diameter of its best-fit plane (default 1e-3) */
  planarTol?: number;
}

/** A triangle mesh: x y z per vertex, and three vertex indices per triangle (without indices: three vertices a triangle). */
export interface MeshInput {
  positions: Float32Array | Float64Array | number[];
  indices?: Uint32Array | number[];
}

function bytesToBase64(b: Uint8Array): string {
  let s = '';
  for (let i = 0; i < b.length; i += 0x8000) s += String.fromCharCode(...b.subarray(i, i + 0x8000));
  return btoa(s);
}

/** Little-endian bytes of a typed array (every platform the kernel runs on is little endian). */
function typedBase64(a: Float32Array | Float64Array | Uint32Array): string {
  return bytesToBase64(new Uint8Array(a.buffer, a.byteOffset, a.byteLength));
}

/**
 * Turn a triangle mesh into a valid solid in a fresh tag (import-shaped reply: `body`, `errors`, `import` = the conversion
 * report). Typed arrays travel as base64 (`positionsF32` / `positionsF64`, `indicesU32`), plain arrays as numbers. A refused
 * mesh answers `errors: [["import", {code, params:{message, hint, ...}}]]` with code meshNotWatertight, meshNonManifold,
 * meshDegenerate, meshTooLarge or meshBadInput (with `close`: also meshHoleTooLarge, meshHoleSelfIntersects, meshGapAmbiguous), and
 * leaves the tag alone.
 */
export async function meshToSolid(
  kernel: KernelTransport,
  mesh: MeshInput,
  opts: { name?: string; tag?: string } & MeshToSolidOpts = {},
): Promise<ImportReport> {
  const { name, tag, ...o } = opts;
  const msg: Record<string, unknown> = { type: 'meshToSolid', tag: tag ?? 'imp', name: name ?? 'mesh' };
  const p = mesh.positions;
  if (p instanceof Float32Array) msg.positionsF32 = typedBase64(p);
  else if (p instanceof Float64Array) msg.positionsF64 = typedBase64(p);
  else msg.positions = p;
  const ix = mesh.indices;
  if (ix instanceof Uint32Array) msg.indicesU32 = typedBase64(ix);
  else if (ix) msg.indices = ix;
  const kopts = Object.fromEntries(Object.entries(o).filter(([, v]) => v !== undefined));
  if (Object.keys(kopts).length) msg.opts = kopts;
  const res = await call<ImportReport>(kernel, msg);
  return { ...res, errors: res.errors ?? [], warnings: res.warnings ?? [] };
}

/**
 * Reduce a triangle mesh (a scan) to fewer triangles within a deviation tolerance; stateless (no tag). The result stays within
 * `opts.tol` mm of the input (`deviation.max`, measured), is manifold with the input's winding and does not pull close sheets
 * together. A refused mesh (meshBadInput, meshNonManifold, meshDegenerate) answers `errors` and empty arrays.
 */
export async function meshDecimate(kernel: KernelTransport, mesh: MeshInput, opts: MeshDecimateOpts & { weldTol?: number }): Promise<MeshDecimateResult> {
  const msg: Record<string, unknown> = { type: 'meshDecimate' };
  const p = mesh.positions;
  if (p instanceof Float32Array) msg.positionsF32 = typedBase64(p);
  else if (p instanceof Float64Array) msg.positionsF64 = typedBase64(p);
  else msg.positions = p;
  const ix = mesh.indices;
  if (ix instanceof Uint32Array) msg.indicesU32 = typedBase64(ix);
  else if (ix) msg.indices = ix;
  msg.opts = Object.fromEntries(Object.entries(opts).filter(([, v]) => v !== undefined));
  const res = await call<Record<string, unknown> & { positions?: { data: Float32Array }; indices?: { data: Uint32Array } }>(kernel, msg);
  const { positions, indices, ...rest } = res;
  return { ...(rest as unknown as MeshDecimateReport), errors: (rest.errors as unknown[]) ?? [], positions: positions?.data ?? new Float32Array(0), indices: indices?.data ?? new Uint32Array(0) };
}

export async function importSat(
  kernel: KernelTransport,
  data: string,
  opts: { name?: string; tag?: string } = {},
): Promise<ImportReport> {
  const res = await call<ImportReport>(kernel, { type: 'importSat', tag: opts.tag ?? 'imp', name: opts.name ?? 'import', data });
  return { ...res, errors: res.errors ?? [], warnings: res.warnings ?? [] };
}

/** A refused query record: the code, the developer / agent text, and the registry's plain sentences. */
export interface QueryRefusal {
  error: string;
  detail: string;
  hint?: string;
  cause?: string;
  action?: string;
  severity?: string;
  face?: string;
  /** surfaceNetNotExact: the face's surface kind */
  kind?: string;
  /** invalidValue (freeformNet): the request field that is not a whole number of at least 1 */
  field?: string;
  /** surfaceNetMismatch: the largest distance found between net and face (mm), where, and the tolerance */
  maxDeviation?: number | null;
  at?: [number, number, number];
  tol?: number;
}

/** The control net of a face (`surfaceNet`), checked against the face at many points before it is returned. */
export interface SurfaceNetReport extends ControlNet {
  face: string;
  /** the surface body's id when the face is not on the solid */
  body?: string;
  kind: string;
  /** false only for a fit (`fit: true` on a screw, offset, sweep or blend face) */
  exact: boolean;
  /** an angle direction is a rational arc: the net's inner parameters are not the face's (`loops` are in the net's) */
  reparametrised: boolean;
  /** a B-spline face cut down to its window by knot insertion */
  cut: boolean;
  periodic: [boolean, boolean];
  closed: [boolean, boolean];
  seam: Array<{ dir: 'u' | 'v'; at: number }>;
  /** boundary lines of the net that collapse to one point */
  poles: Array<'u0' | 'u1' | 'v0' | 'v1'>;
  /** control points that are one point (a seam pair, a pole line), as [i, j] */
  ties: Array<Array<[number, number]>>;
  weights: number[] | null;
  domain: [[number, number], [number, number]];
  /** the face's uv window in its surface's own parameters */
  window: [[number, number], [number, number]];
  /** the face's normal is the opposite of the net's Su x Sv */
  reversed: boolean;
  /** the face's boundary is not the window's rectangle */
  trimmed: boolean;
  /** the face's boundary loops as uv polylines in the net's parameters */
  loops: Array<Array<[number, number]>>;
  maxDeviation: number;
  samples: number;
  tol: number;
}

/** The control net of any face of the solid or a surface body. Without `fit`, screw / offset / sweep / blend faces are refused. */
export async function surfaceNet(
  kernel: KernelTransport,
  face: string,
  opts: QueryOpts & { fit?: boolean } = {},
): Promise<SurfaceNetReport | QueryRefusal> {
  const msg: Record<string, unknown> = { type: 'surfaceNet', tag: opts.tag ?? 'main', face };
  if (opts.fit !== undefined) msg.fit = opts.fit;
  if (opts.tol !== undefined) msg.tol = opts.tol;
  return call<SurfaceNetReport | QueryRefusal>(kernel, msg);
}

/** The net the Freeform feature would rebuild a face as (`freeformNet`), checked against the face before it is returned. */
export interface FreeformNetReport extends ControlNet {
  face: string;
  /** the surface body's id when the face is not on the solid */
  body?: string;
  /** the face's surface kind before the rebuild */
  kind: string;
  /** [spansU, spansV] */
  spans: [number, number];
  /** the refit is polynomial: always null */
  weights: null;
  /** [[0, spansU], [0, spansV]] */
  domain: [[number, number], [number, number]];
  /** the face's uv window in its surface's own parameters; net parameter t maps linearly onto it */
  window: [[number, number], [number, number]];
  /** the face's normal is the opposite of the net's Su x Sv */
  reversed: boolean;
  /** the face's boundary is not the window's rectangle */
  trimmed: boolean;
  /** the face's boundary loops as uv polylines in the net's parameters */
  loops: Array<Array<[number, number]>>;
  /** the rebuild's check: a proved bound on the distance between net and face over the window (mm), and the number of
   *  Bezier cells it was proved on */
  maxDeviation: number;
  cells: number;
  tol: number;
}

/** The control net a `freeform` feature with these settings would rebuild `face` as (defaults 3, 3, 2, 2), without
 *  building it. Refused like the feature: rebuildTooFine, rebuildPeriodicFace, rebuildFailed; plus notFound and
 *  invalidValue. */
export async function freeformNet(
  kernel: KernelTransport,
  face: string,
  opts: { tag?: string; degreeU?: number; degreeV?: number; spansU?: number; spansV?: number } = {},
): Promise<FreeformNetReport | QueryRefusal> {
  const msg: Record<string, unknown> = { type: 'freeformNet', tag: opts.tag ?? 'main', face };
  for (const k of ['degreeU', 'degreeV', 'spansU', 'spansV'] as const) {
    if (opts[k] !== undefined) msg[k] = opts[k];
  }
  return call<FreeformNetReport | QueryRefusal>(kernel, msg);
}

/** Exact curvature of a bare net on a grid (`netCurvature`); arrays are row by row, sample `[i, j]` at `i * size[1] + j`. */
export interface NetCurvatureReport {
  size: [number, number];
  domain: [[number, number], [number, number]];
  u: number[];
  v: number[];
  points: Array<[number, number, number] | null>;
  /** unit normal Su x Sv; null where the sample is singular or refused */
  normals: Array<[number, number, number] | null>;
  /** principal curvatures k1 >= k2, positive where the surface bends away from the normal */
  k1: Array<number | null>;
  k2: Array<number | null>;
  gaussian: Array<number | null>;
  mean: Array<number | null>;
  d1: Array<[number, number, number] | null>;
  d2: Array<[number, number, number] | null>;
  /** samples where the tangent plane degenerates (pole, apex, collapsed edge) */
  singular: number[];
  /** samples on a knot line where the curvature may jump: the values of the span to the right / above */
  knot: number[];
  refused: Array<{ i: number; j: number; error: 'curvatureUnconfirmed'; detail: string }>;
  confirmed: number;
}

/** Stateless: no tag. A malformed net (netInvalid, netKnotsInvalid, netSizeMismatch, netNotFinite, netWeightInvalid, netTooLarge) is refused. */
export async function netCurvature(kernel: KernelTransport, net: ControlNet, grid?: [number, number]): Promise<NetCurvatureReport | QueryRefusal> {
  const msg: Record<string, unknown> = { type: 'netCurvature', degree: net.degree, knots: net.knots, size: net.size, points: net.points };
  if (net.weights) msg.weights = net.weights;
  if (grid) msg.grid = grid;
  return call<NetCurvatureReport | QueryRefusal>(kernel, msg);
}
