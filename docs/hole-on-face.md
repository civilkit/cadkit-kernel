# Hole on a face

A `hole` can sit ON a face instead of on a sketch plane (crates/ck-model/src/features/hole_face.rs). Each place is a point of the
face with the local surface normal there; the hole is drilled along the inward normal (planes, cylinders, cones, spheres,
free-form faces).

```json
{"type":"hole","id":"H5","face":"F2.S.e2","around":25,"alongAxis":15,"size":"M3","fit":"normal","end":"blind","depth":15}
{"type":"hole","id":"H6","face":"W2.S.e1","at":[-48,3.1,15],"diameter":3.4,"end":"blind","depth":12}
```

* `face`: the face name (no `sketch`). A stale name (`F2.S.e2` after a fillet made it `F2.S.e2~2`) finds the faces of its family;
  the hole lands on the member that holds the place and says so with warning `holeFaceRelinked {from, to}`.
* Places: `at` (a world point `[x,y,z]` or a list; `points` is the same), each snapped to the nearest point of the face's surface,
  which must lie inside the trimmed face (`holePointOffFace {at, nearest, face, hint}`). On a cylinder face `around` (degrees,
  right-handed about the axis whose largest world component is positive) and `alongAxis` (mm) move `at`, or, without `at`, are
  absolute: `around` is counted from the radial direction of the first world axis (x, then y, then z) not parallel to the axis;
  `alongAxis` is the world coordinate along the axis (default: the middle of the face).
* `depth`, `end: through` / `upToNext` count along the normal; `flip` drills outwards. A counterbore floor and a countersink cone
  are perpendicular to the hole axis. Diameters, faces (`H.S.h0` ...) and errors are those of the sketch hole.
* The tool starts a little above the surface (0.1 mm or a tenth of the head radius, more where the surface rises under the head)
  on every face that is not a plane, so it never touches the surface along one point (a crest) or leaves a skin over the hole
  (a trough). Planes are drilled exactly as before.
* Warning `holeNearEdge {point, distance, hint}`: the head reaches an edge of its face, where the normal changes.
* A face hole tries a bounded perturbation (<= 1e-4 mm, reported as `booleanPerturbed`) when its boolean meets a degenerate
  contact; `retryPerturb: false` turns that off.

## Arrays that follow the face

* Surface of revolution: `cpattern` with `axis: {kind:"face", id}` accepts the hole as a seed (6 copies over 150 degrees, equal:
  the 30 degree pitch).
* Any face: `curvepattern` with `path` a curve lying on the face (a sketch line `projectCurve`d onto it), `face` the face name and
  `orientation: "normal"`. Copy k is carried to the path point at its distance and turned about it by the least turn that takes
  the seed's axis onto the face normal there. The seed's own place and axis are the reference when it is a drilled hole. Each
  copy is cut on its own (with the bounded perturbation retry), so one copy that meets the face badly does not stop the others.
  Editing the face (the wave amplitude) re-projects the path and the copies follow.

## Stale face names

A `missingReference` from any feature whose fields name a face that no longer exists, and that carries no hint of its own, gets
`stale` (the names), `candidates` (the faces of the same family now, `F2.S.e2~1`, `F2.S.e2~2`) and a `hint` saying so.

## Not built

A sketch that lives on a curved face (the Mitcad notes: cylinders and cones) does not exist: sketch planes are planes (a planar
face, a plane feature). Points to drill come from `at`, `around` / `alongAxis`, or a curve on the face.
`wrap` method `project` is not built (`wrapFaceUnsupported`).
