// Versioned authoring guide served to the agent (spec §Authoring guidance).
// Error codes render from verify's fix table, so guidance and repair hints
// cannot drift apart. Bump GUIDE_VERSION when the guidance changes.
import { FEATURE_TYPES } from '../../part-model/src/index.js';
import { listFixes } from '../../driver/src/verify.js';

export const GUIDE_VERSION = 'ck-guide/1';

const FIELD_TABLE = `| type | key fields |
|---|---|
| sketch | plane(front=top XY, top=XZ, right=ZY), points[{id,x,y}], entities[line(p1,p2),circle(c,r),arc], constraints[{type,id,refs,value?}; dimensions distance/hdist/vdist/pldist/radius/diameter/raddiff/angle/arclength (arc length in mm, one arc; a circle = circumference), driven:true = measured only] |
| extrude | op(add/cut), sketch, end(blind/mid/throughBoth), depth, flip |
| revolve | op, sketch, axis(sketch line id, defaults to first line), end, angle |
| fillet | radius, edges[{faces:[a,b],at:[x,y,z]}], startOffset/endOffset (round stops short of the edge ends; start = the end nearer the pick; not with propagate), setback (distance each round runs before the corner patch at a vertex where three rounds meet); cornerStyle mitre (default) or smooth (a round of a whole rim of an extruded profile with a sharp corner: the two rim rounds meet in a patch tangent to both and the walls, not in a crease; a chamfer refuses smooth); profile circular/conic/chord/curvature, filletType variable/fullRound; query blendOptions {kind fillet/chamfer, picks[{faces,at}]} says which of these and which chamfer types the picked edges take now, each refusal with a one-sentence reason |
| chamfer | chamferType(equal/angleDistance/distanceDistance/vertex/variable), distance, distance2, angle, edges, startOffset/endOffset, variable: startDistance (at the pick end) and endDistance |
| shell | faces[] (empty = whole body), thickness, outward |
| hole | sketch of point entities (sk.point(x,y) -> {type:"point",p}), kind(simple/cbore/csink), diameter, end(blind/through/upToNext/upToFace/offsetFromFace), depth (blind only), endRef (face, upToFace/offsetFromFace), offset, tip. OR on a face instead of a sketch: face (name), at ([x,y,z] or a list, snapped to the face) and for a cylinder face around (deg) / alongAxis (mm); the hole drills along the local surface normal (planes, cylinders, cones, spheres, free-form faces) |
| draft | neutral, faces[], angle |
| rib | sketch(open chain), thickness |
| lip | kind, faces[], edges[], width, height |
| thread | face (cylindrical hole wall or shaft, e.g. "F3.S.e2"), standard(metric/metric-fine/UNC/UNF/BSP/NPT/Tr/Acme), size ("M6", "1/4-20", "G1/4"; list them with the threadData tool), class, length(number or "full"), hand, start, modeled(bool; false = cosmetic callout + diameter check), end("plain" default | "chamfer": modeled only, 45 degree lead chamfer on a shaft end or countersink at a hole mouth, at each open end the thread reaches; a failed cut keeps the plain end with a threadEndFallback warning) |
| helix | sketch, definedBy(pitchRevs), pitch, revolutions, height |
| sweep/loft | op, sketch(+path) / sketches[] |
| lpattern/cpattern | seeds[], dir/axis, spacing/count, angle, equal, reverse |
| mirror | seeds[], plane, body |
| plane | mode(offset, angle, perpendicular or mid), base(std plane), offset (in angle mode: along the tilted normal, after the rotation about axis), axis, angle, base2 (mid) |
| moveFace | faces[], mode(offset: distance along the outward normal, + adds material; translate: translate [x,y,z], planar faces), flip. Neighbours extend, tangent fillets travel, names survive |
| pressPull | faces[] (flat), continue "straight", distance (+ joins, - cuts, not 0), taper {type none/draft/scale, angle deg outward +, endScale}. The face continued as an extrude; moved end keeps the name, walls \`<id>.S.<tag>\`; query faceRun {faces} gives centre, normal, reach, endOf |
| moveBody | bodies[]({face}/{surface}, default whole solid), translate [x,y,z], rotate {axis, origin, angle deg}, copy |
| dome/splitLine/scale/axis/mate/deleteBody/deleteFace | see @ck-cad/part-model |
| sheetRules | name, thickness, kFactor, bendRadius, relief*, cornerRelief, hemGap, gap, active; optional bendTable [{radiusRatio (inside radius / thickness), angle? (deg; every row or none), k}] = k-factor by bend, linear between rows, no extrapolation; a bend outside it is refused bendOutsideTable {radiusRatio, angleDeg, detail, hint}; the flat pattern, export, unfold use the per-bend k |
| sheet features | surfaceExtrude/Revolve/Planar/Offset, trimSurface, knit, fill, thicken, extend |
| wrap | sketch, profiles[], face (CYLINDER faces only), op(add/cut), depth, method(auto/wrap; project is not built yet: wrapFaceUnsupported), alongAxis, around, rotation, taper, flip. Walls stand radial: use a face hole for a round clearance hole |
| projectCurve | sketch \| curve (earlier curve feature), faces[] (empty = all), degree 2..9 (3), tolerance (0.001 mm), direction both/forward/reverse. One fitted curve in \`curves[]\`; several pieces = projectCurveSeveral |
| freeform/editCurve/pipeCut/cutWithSurface | see @ck-cad/part-model |
| insertPart/patterns | nested part, placement dx/dy/dz/axis/angle |`;

const RECIPES = `### plate with hole pattern
\`\`\`js
const s = p.sketch('Outline', 'front', (sk) => sk.rect(0, 0, 100, 60));
p.extrude({ sketch: s, op: 'add', end: 'blind', depth: 10 });
const h = p.sketch('Holes', 'front', (sk) => { for (const [x, y] of [[10,10],[90,10],[10,50],[90,50]]) sk.circle(x, y, 4); });
p.extrude({ sketch: h, op: 'cut', end: 'throughBoth' });
\`\`\`
### revolve profile
Revolve needs an axis: a sketch line id. The builder defaults to the sketch's
first line. Keep the profile on one side of the axis.
### hole feature (not an extrude-cut)
Hole centres are point entities, not circles or bare points. The hole drills
away from the sketch plane by default; flip it to drill into the body:
\`\`\`js
const c = p.sketch('Centres', 'front', (sk) => { sk.point(50, 30); });
p.hole({ sketch: c, diameter: 8, flip: true });
\`\`\`
### hole on a curved face (along the surface normal)
Skip the sketch plane: name the face and say where. Each hole drills along the local normal; a counterbore floor is flat across the hole axis.
\`\`\`js
p.add({ type: 'hole', id: 'H1', face: 'F2.S.e2', around: 15, alongAxis: 15, size: 'M3', end: 'blind', depth: 15 });
// six radial holes round the cylinder wall (cpattern accepts a hole as a seed)
p.add({ type: 'cpattern', id: 'C1', seeds: ['H1'], axis: { kind: 'face', id: 'F2.S.e2' }, count: 6, angle: 150, equal: true });
// any face: a curve lying on it (projectCurve), copies turned to the local normal
p.add({ type: 'curvepattern', id: 'C2', seeds: ['H1'], path: { kind: 'curve', id: 'P1' }, face: 'F2.S.e2', orientation: 'normal', count: 6, equal: true });
\`\`\`
### shell
Shell faces[] empty hollows the whole body; list faces to keep them open.
Thickness must stay below the thinnest wall (else shellTooThick).
faceThickness: [{ face: 'F2.C1', thickness: 5 }] gives a face its own wall (inward shells; not an open face).
### numeric expressions
A numeric field may be a number, a string such as "20+20" or "=w*2" (variables
by name), or "1in" (units cm, m, in). A string with a comma is refused
(badExpression); write 1.5, not "1,5".`;

export function getGuide(): { version: string; text: string } {
  const fixes = listFixes()
    .map((f) => `- ${f.code}: ${f.sample.replace(/^Fn:? ?/, '')}`)
    .join('\n');
  const text = `# Agent authoring guide (${GUIDE_VERSION})

## Document
Units mm. Features F1, F2, … in creation order; seq is the next id. Every
change is an edit to this document (ADR 0001). Batches are atomic: a failing
batch leaves the document unchanged. Undo reverts whole batches.
A document may carry intent: top-level "expect" with check expectations
([{kind:"volume",min:1000}]). verify checks them by default and edits flag
breaks automatically (ADR 0003 item 5).

## Features (${FEATURE_TYPES.length} wire types)
${FIELD_TABLE}

## Frames and traps (read before writing sketches)
- Sketch planes: front = XY (normal +Z), top = XZ, right = ZY. A sketch on
  **top** maps local y to **-z** in the body: a point at y=+15 lands at z=-15.
  A cut that misses the body fails with cutNoEffect; flip the sign of local y.
- Extrude and cut run along the plane normal; a cut sketched on a plane inside
  the body goes the other way from what a CadQuery reader expects, so check the
  floor and wall positions with query/describe or render.
- Revolve: axis is a sketch line id. Add a **construction** line for the axis
  (\`{type:"line", construction:true}\`); otherwise the first profile edge is
  used and the solid is wrong with no error.
- edit returns ok:false with errors/hints (it is not a protocol error). The
  document is unchanged then. Check ok and read hints before the next call.
- Omit "id" on an added feature and it is assigned; the reply lists them in
  "added". Reference features by those ids in later ops.
- A sketch's entities reference point ids; circle needs {c: pointId, r}.

## Naming (ADR 0002)
Cap faces: F2.C0. Side faces from sketch entities: F2.S.e10. Edges:
{faces:[a,b], at:[x,y,z]}. Prefer referencing caps and sketch-entity sides
over positions; positions go stale, names persist. refDiff warns when an edit
re-points a reference.

## Recipes
${RECIPES}

## Error codes and usual fixes
Each error and warning is [featureId, {code, params}]. params.detail and params.hint are for you (ids, field
names, the largest size that builds); params.cause and params.action are the plain sentences a person sees, with
params.values (numbers), params.severity (error, warning, info), params.where (entity ids) and params.fields
(fields to change). Act on detail and hint; do not repeat cause and action to the user as your own diagnosis.
The registry of every code and its texts is docs/error_codes.json.
${fixes}

## Design rules (manufacturability)
checkProfile runs a named profile of rules on the body: fdm-print (3D printing),
cnc-3axis, injection. profiles lists them with each rule's parameters. Every
issue has rule, severity (error/warn/info), an actionable message with numbers,
faces / edges (persistent names, feed them to resolve / describe or highlight
them), value and limit. Pass an inline profile to change a limit:
{rules:[{id:"minWall", params:{min:2}, severity:"error"}]}. Sampled rules
(walls, gaps, undercut) are estimates; planes, cylinders and edges are exact.

## Loop
edit → read the diff (did anything unintended change?) → verify (regen +
validate + check). Fix the smallest responsible feature first; hints name it.
`;
  return { version: GUIDE_VERSION, text };
}
