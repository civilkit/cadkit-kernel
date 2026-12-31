# Mates to mechanism (`mbdFromMates`)

The open assembly's mates as the bodies and joints of the mechanism simulator (`mbdRun`, docs/mbd.md), at the assembled
position, in mm and degrees. The app passes `bodies` and `joints` straight into `mbdRun` and adds its own drives, loads,
springs and probes.

```json
{ "type": "mbdFromMates", "tag": "main", "densities": { "F2": 7850 } }
```

`densities` (optional): kg/m^3 by component id (the insertPart feature id). Without them no mass is given.

```json
{ "ground": ["F1"],
  "groundMates": [],
  "bodies": [{ "name": "F2", "components": ["F2"], "mates": [], "origin": [100,17,3],
               "mass": 0.0123, "centre": [100,17,3], "inertia": [1.2,0.15,1.2,0,0,0] }],
  "joints": [{ "type": "hinge", "a": 0, "b": null, "at": [100,17,3], "axis": [0,1,0],
               "mate": "F3", "mates": ["F3"], "drivers": [{ "mate": "F3", "zero": 0, "scale": 1 }],
               "min": -30, "max": 75 },
             { "type": "gear", "jointA": 0, "jointB": 1, "ratio": -0.667, "mate": "F7", "mates": ["F7"] },
             { "type": "rack", "pinion": 0, "slider": 1, "at": [0,0,-5], "mate": "F5", "mates": ["F5"] }],
  "unmapped": [{ "mate": "F9", "reason": "mbdRun has no screw joint (...)" }],
  "notes": [] }
```

Any failure (a bad `densities`) is `{ "error": "..." }`.

## Bodies and ground

- A body is a group of components that mates hold rigidly together: `fastened`, `lock`, or any set of mates between two
  groups that together leave them no freedom (a concentric, a coincident and a parallel, say). Groups are merged until no
  pair is rigid. `mates` lists the mates inside the body (they do nothing in mbdRun).
- `ground` is every fixed component and what is rigid with one; joints to it have `null` ends. Mates inside it are
  `groundMates`. When nothing is fixed `ground` is empty and `notes` says so.
- `name` is the component ids joined with `+` (the app knows the display names). `origin` is the centre of the body's box.
- `mass` (kg), `centre` (the centre of mass, world, as assembled) and `inertia` (kg mm^2 about the centre, world axes,
  `[xx, yy, zz, xy, xz, yz]`, the entries of the tensor, so the off-diagonal ones are minus the products of inertia, as mbdRun
  reads them) are given only when every component of the body has a density, from the exact solid.

## Joints

Between two bodies (or a body and the ground) the mates' own constraint records, the ones the pose solver meets, are
differentiated at the assembled position, and the motion they leave is read off:

| motion left | joint |
|---|---|
| one turn about a fixed line | `hinge` (`at` on the axis, nearest the pair's centre) |
| one slide, no turning | `slider` (`at` the centre of `a`'s box) |
| every turn about one point, no slide | `ball` |
| none | the two are one body |
| anything else | every mate between them in `unmapped`, with what is left (e.g. "a turn and a slide along one axis, as on a cylindrical joint") |

A hinge, slider or ball is also checked by moving it far (turns to 180 degrees, slides of the pair's size): a motion that
exists only to first order is not a joint. Each joint lists every mate it stands for (`mates`); `mate` is its driver, else
the first.

The mate kinds decide two things the records do not, as the pose solver does:

- A `hinge` mate only turns and a `slide` only slides (their drive places the part completely). So a hinge without an axial
  stop is held along its axis and a slide is held from turning. On a closed loop the pose solver leaves that slide or turn to
  the loop (nothing in it moves the part that way); the joint then has a `note` saying what is held here.
- A `slot` off a closed loop is held as its drive holds it (it slides along the slot only); on a closed loop only its records
  count (the pin turns and slides as the loop takes it).

A joint whose `a` would be the ground is turned round (`a` and `b` swapped, `axis` reversed: the coordinate is the same).

### Drivers: the document's values in the joint's coordinate

`drivers` names the document's drivers (the mates `solvePoses` takes values for) that move this joint:
`joint coordinate = scale * (value - zero)`, the coordinate being mbdRun's (a hinge's `angle` in degrees, a slider's
`travel` in mm, both 0 as assembled), `zero` the driver's value as assembled (as `solvePoses` reports it in `values`).

- `hinge`, `revolute`: the joint's axis is the way the mate's value grows, so `scale` is 1. Likewise `slide`, `slider` and a
  `slot` held as above. A drive of mbdRun on that hinge (`{type: "drive", joint}`, swept `from`/`to`) is then the document's
  driver value minus `zero`.
- A driven `distance` between planes on a slider: `scale` = 1 / (the plane normal along the axis), signed.
- A driven `angle` between two directions square to a hinge's axis: `scale` is +1 or -1 (the angle is unsigned: it grows one
  way or the other from where it is).
- A driven `distance` or `angle` that does not measure its joint's coordinate one for one is a constraint like any other
  (its value held), not a driver.

### Ranges

`min` and `max` (in the joint's coordinate) come from the driver's own range (`min`/`max` of a hinge, revolute, slide, slider,
slot or driven distance, mapped through `zero` and `scale`) and from `limits` mates between the two bodies, the tightest of
them. An angle `limits` counts when it reads the hinge's angle one for one (the signed reading the pose solver uses, about a
hinge or revolute between its parts, faces square to the axis); note that the pose solver reads a missing `min` of an angle
limit as 0 and a missing `max` as 180, so both are given. A distance `limits` counts on a slider whose axis crosses its
planes. Otherwise the limit is in `unmapped`. mbdRun ignores `min` and `max`; they are the range to sweep.

### Gears, racks and couples

These come after the joints they name, as mbdRun requires.

- `gear` mate: `{type: "gear", jointA, jointB, ratio}`, `jointA` the hinge of the mate's driving wheel, `jointB` the
  follower's, `ratio` the second hinge's angle per the first's, sign included, exactly as the pose solver turns them. The
  document's gear relates the wheels' turns in space, mbdRun's their turns on the common part: they are the same only when
  that part is the ground, so each wheel must turn on the ground by one hinge; otherwise the gear is in `unmapped`.
- `rackPinion` mate: `{type: "rack", pinion, slider, at}`: the pinion's hinge and the rack's slider, both on the ground (same
  reason); `at` is the point at the mate's radius from the pinion's axis whose motion along the slider gives the travel the
  pose solver gives (radius x angle, with its sign), so mbdRun's rack reproduces it.
- `couple` mate (a driver's value tied to another's by `ratio` and `offset`): two hinges give a `gear` by ratio, a hinge
  and a slider a `rack`, both on the joints' common part (the values are relative, so any common part). The assembled values
  must satisfy the couple. A table, two sliders, or drivers that are not the drivers of exported joints: `unmapped`.

The joints a gear, rack or couple names are turned round, if need be, so that their wheels are `a` and the common part `b`.

## What is not exported

`unmapped` lists every mate that is not part of a joint or a body, with the reason. Nothing is approximated:

- `screw` (mbdRun has no screw joint); every other mate between the same two bodies is listed too, as their joint cannot be
  exported without it.
- Sets of mates that leave a motion mbdRun has no joint for (cylindrical, planar, pin in a slot on a loop, ...).
- A mate whose faces are on a third body, or that cannot be read.
- `limits` that do not read a joint's coordinate one for one (an unsigned angle, a distance limit on a hinge).
- `gear`/`rackPinion`/`couple` as above; `stretch` (display only).
- Mates the document rejected at rebuild (conflicts): the pose solver leaves them out too.

Suppressed mates and mates whose feature failed are not in the assembly at all (the pose solver does not see them either);
the app has them from the rebuild's feature list and errors.

## Check

`crates/ck-wasm/tests/mbd_from_mates.rs` builds a hinge, a slider-crank (a closed loop of connector joints), gear pairs (both
senses and two ratios), racks (both senses, two radii), a couple, a fastened pair and the unmapped cases, exports each, and
runs mbdRun with a drive on the driver's hinge over the export: every body lands where `solvePoses` puts its components for
the same driver values (1e-5 mm).
