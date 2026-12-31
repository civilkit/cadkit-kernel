# Mechanism simulation (ck-mbd)

Units: mm, N, kg, s, degrees. Axes: x forward, y left, z up.

## Request `mbdRun` (protocol and wasm)

Stateless: the whole mechanism goes in, frames come out. Points are world coordinates at the assembled position.
`body` is an index into `bodies`, or `null` for the ground.

```json
{ "type": "mbdRun",
  "bodies":  [{ "name": "upright", "origin": [0,600,300], "mass": 0 }],
  "joints":  [{ "type": "ball",  "a": 0, "b": null, "at": [0,0,0] },
              { "type": "hinge", "a": 0, "b": null, "at": [0,0,0], "axis": [1,0,0] },
              { "type": "link",  "a": 0, "pa": [0,0,0], "b": null, "pb": [0,0,0] },
              { "type": "drive", "body": 0, "at": [0,600,300], "dir": [0,0,1] }],
  "loads":   [{ "body": 0, "at": [0,600,0], "force": [0,0,3000] }],
  "probes":  [{ "type": "wheel", "body": 0, "centre": [0,600,300], "axis": [0,1,0],
                "lower": [0,550,200], "upper": [0,550,400] }],
  "sweep":   [{ "joint": 3, "from": 260, "to": 340 },
              { "joint": 4, "groundFrom": [120,190,300], "groundTo": [120,210,300] }],
  "steps": 41 }
```

Every `sweep` entry moves together from start to end over `steps` frames (`from`/`to` for a drive,
`groundFrom`/`groundTo` for a link's ground end). One step gives the assembled position.

```json
{ "frames": [{ "t": 0.0,
               "bodies": [{ "pos": [0,0,0], "rot": [1,0,0,0] }],
               "probes": [{ "camber": 0, "toe": 0, "caster": 0, "centre": [0,0,0] }],
               "joints": [{ "tension": 0 }, { "reaction": [0,0,0] }, { "effort": 0 }],
               "forces": [{ "body": 0, "at": [0,0,0], "force": [0,0,0], "moment": [0,0,0], "from": { "joint": 1 } }],
               "held": true }],
  "error": null }
```

`rot` is (w, x, y, z) and applies to a body about its `origin`. A frame that cannot be solved ends the run: the
frames before it are returned and `error` is `{ "code": "unsolved" | "badInput", "frame": n, "message": "..." }`.

`joints` and `probes` follow the request's order. A link gives `tension` (compression negative), a drive `effort`
(the force along `dir` that it supplies to its body), a ball or hinge `reaction`: the force the joint puts on its end
`a`, whatever that end is. With `a` a body it is the force on that body. With `a` `null` it is the force on the
ground, that is, minus the force on body `b`. (A body pulled down by 100 and held by a ball joint reads `[0,0,100]`
with `a` the body and `[0,0,-100]` with `a` the ground.)

`forces` is every point force and moment on each body, in world axes: `force` acts at the point `at`, `moment` is a
pure couple (from hinges, sliders, universals, drives on a hinge angle and gears by ratio; it does not include `at` x `force`). `from` is `{ "joint": i }` (index into
`joints`) or `{ "load": i }` (index into `loads`). A joint between two bodies gives one entry on each, equal and
opposite; the ground gets none. On each body of a held frame the forces add to zero, and so do
`moment + at x force`.

`balanced` is false when the joints cannot carry the loads (the mechanism would move). Then `forces` is empty and
every `tension`, `reaction` and `effort` is zero. Where joints are redundant (statically indeterminate) the forces
are one of the balancing sets, the one of least size.

`determined` (on the frame, and on each entry of `bodies` and `probes`) is false when the joints leave that pose
free to move: the values are then one of many and must not be shown as results. A body is free if it can move or
turn at all; a probe only if its `camber`, `toe`, `caster` or `centre` can change (a wheel that only spins on its
axle leaves the probe determined). Bodies with no joint are free. `held` is `balanced` and `determined`; with
`balanced` true and `determined` false the forces are still given.

Neither body origins nor the size of the coordinates change the results.

### Rules

- `t` is the sweep fraction, 0 at `from` to 1 at `to` (0 when `steps` is 1). In a motion over time (`dynamics`, below) it is seconds.
- With `steps` 1 (the default) the sweep is checked but not applied. With more, the first frame is at `from`, which
  need not be the assembled value: the solver walks there in small increments.
- A drive's value is the coordinate of its point along the unit vector of `dir`, so `from` and `to` are absolute.
- A swept link has exactly one end on the ground; a joint is swept at most once; unswept joints keep their
  assembled values.
- `mass` is checked and not used in a sweep (no weight is applied: give it as a load); a motion over time uses it.
- `camber` is the inclination of the wheel plane from vertical (SAE J670): asin of the unit `axis`'s vertical
  component, so it does not grow with steer angle. Negative with the top inboard, on both sides.
- `toe` is the angle of `axis` seen from above, positive with the wheel's front pointing inboard, on both sides.
  `caster` is positive with the top of `lower` to `upper` leaning back. `axis` is the wheel's outward axis.
- All lists and `steps` may be left out. `a` and `b` of a joint and `body` of a load must be present (`null` is the
  ground); a load on the ground does nothing.

### Errors

The reply is always `ok`, with any failure in `error`; `message` is for people.

- `badInput`: `frames` empty, `frame` 0. Wrong types or indices, numbers that are not finite or exceed 1e7, axes
  of no length, a link of no length, a joint from a body to itself, or past a limit: 64 bodies, 200 each of
  `joints`, `loads`, `probes` and `sweep`, 300 joint equations (ball 3, hinge 5, link 1, drive 1, slider 5, universal 4, gear 1, rack 1), `steps` 2001, and
  `steps` x equations^3 at most 2e9, and a reply of at most about 3 million numbers (`steps` x (10 per body + 24
  per probe + 9 per joint + 14 per force entry)).
- `unsolved`: the joints cannot all be met at frame `frame` (out of reach, or joints that contradict each other);
  `frames` holds the `frame` frames before it. It is only found by moving, so with `steps` 1 it cannot happen. The
  same code, with a message saying so, ends a run that spends the limit on arithmetic (iterations included).

## Springs, dampers, anti-roll bars

```json
{ "springs": [{ "a": 0, "pa": [0,250,0], "b": null, "pb": [0,250,-300], "rate": 40, "preload": 500,
                "bumpStop": { "gap": 30, "rate": 200 }, "droopStop": { "gap": 10, "rate": 100 } }],
  "dampers": [{ "a": 0, "pa": [0,250,0], "b": null, "pb": [0,250,-300], "damping": 3 }],
  "antiRollBars": [{ "a": 1, "b": 2, "axis": [0,1,0], "rate": 2000, "preload": 0 }],
  "probes": [{ "type": "wheel", "...": "...", "contact": [0,600,0], "drive": 3 }],
  "rollCentres": [{ "left": 0, "right": 1 }],
  "sweep": [{ "load": 0, "from": [0,0,0], "to": [0,0,4000] }] }
```

- A spring is linear about its assembled length. With compression `c` (assembled length minus present length) it
  pushes with `preload + rate c` (N/mm; negative pulls), plus `bumpStop.rate (c - gap)` once `c > gap`, minus
  `droopStop.rate (-c - gap)` once `-c > gap`. `preload` and the stops may be left out; `rate` may be 0.
- In a sweep a damper carries no force (nothing moves in time); it is reported for its length and motion ratio.
  `damping` (N s/mm) is used in a motion over time.
- An anti-roll bar is a torsion spring turning body `a` against body `b` (or the ground) about `axis`, `rate` in
  N mm per degree, `preload` in N mm. Model each end as an arm body on a hinge about that axis with a drop link.
- A sweep entry `{ "load": i, "from": force, "to": force }` moves load `i`; a load is swept at most once.

Each frame adds `springs: [{ "length", "force" }]`, `dampers: [{ "length" }]`,
`antiRollBars: [{ "twist", "torque" }]` (degrees, N mm) and `rollCentres: [{ "at": [x,y,z] | null }]`, in request
order. `forces[].from` may also be `{ "spring": i }` or `{ "antiRollBar": i }`; a bar's entries are pure moments.

### Resting position

With any spring or bar, every frame (also with `steps` 1) is moved to where the springs, bars and loads are at
rest: the nearest minimum of stored energy, with every joint and drive met. Directions nothing pushes on stay put.
Without springs and bars nothing is moved. If no rest is found (nothing stops a body, or the search does not
converge in 100 corrections) the run ends with `unsolved` at that frame, `message` saying the springs and loads
come to rest nowhere near.

A body or probe that the joints leave free but the springs hold is `determined: true` and `sprung: true`: its
pose depends on the spring rates and loads. One that no spring holds either is `determined: false`.

### Wheel probes with `drive` and `contact`

`contact` is the contact patch point on the body; `drive` is the joint that raises this wheel. Such a probe adds
`contact` (moved) and, per unit rise of the contact point (else the centre), with the other drives held:

- `motionRatio`: one per spring, compression per unit rise; `damperMotionRatio`: one per damper.
- `wheelRate` (N/mm): the slope of the vertical force at the wheel that the springs' stored energy asks for,
  `sum(force x ratio)`, so it includes the change of the ratio. `barRate`: the same for the anti-roll bars.

All four are `null` when the joints do not fix every spring, damper and bar, or the probe, or the wheel cannot
rise. At the exact gap of a stop `wheelRate` is the mean of the two sides.

A roll centre needs two probes, each with `contact` and `drive` (at most 8 of each with a drive, 8 roll centres).
Seen from the front, each wheel's instant centre lies on the line through its contact point square to that
point's velocity; the roll centre is where the two lines cross. Where they are one line (level parallel arms) it
is taken midway between the wheels; `null` if they do not meet. `x` is the mean of the contact points'.

With springs or bars `steps` x (6 per body + equations)^3 is at most 1e9.

### Singular positions and jumps

Every frame has two more flags; neither changes `held`.

- `singular`: the position is at a singular point (a dead centre, or where two ways of moving cross, such as a
  parallelogram linkage lying flat), or the sweep passed through one since the frame before. There the linkage may
  have gone either way, so the branch from here on, and the forces near it, are not to be relied on. A probe's
  `motionRatio`, `damperMotionRatio`, `wheelRate` and `barRate` are `null` on a frame that is at one. A crossing
  between two frames is found from the increments walked, so it can be missed if the solver steps wide of it.
- `jumped` (springs or bars only): between the frame before and this one the resting position does not change
  continuously (a snap-through, or a rest that vanished): the frames on the two sides are on different branches.
  It is looked for when a body moved more than 0.2 rad (or 0.2 of the mechanism's size) between the frames,
  on an arithmetic allowance of its own; `null` when that has run out.

## Sliding, universal, gear and rack joints

```json
{ "joints": [
  { "type": "slider",    "a": 0, "b": null, "at": [0,0,0], "axis": [1,0,0] },
  { "type": "universal", "a": 0, "b": 1, "at": [0,0,0], "pinA": [0,1,0], "pinB": [0,0,1] },
  { "type": "drive",     "joint": 3 },
  { "type": "gear",      "jointA": 1, "jointB": 2, "at": [30,0,0] },
  { "type": "gear",      "jointA": 1, "jointB": 2, "ratio": -1.5 },
  { "type": "rack",      "pinion": 1, "slider": 0, "at": [0,0,-20] } ] }
```

A joint that names other joints (`joint`, `jointA`, `jointB`, `pinion`, `slider`) may only name ones listed before
it.

| type | what it holds | its `joints` entry in a frame |
|---|---|---|
| `slider` | `a` moves along `axis` (fixed in `b`) without turning against `b` | `{ "reaction", "moment", "travel" }` |
| `universal` | a Cardan joint at `at`: `pinA` (fixed in `a`) stays square to `pinB` (fixed in `b`) | `{ "reaction", "moment" }` |
| `drive` with `joint` | the angle of hinge `joint` | `{ "effort" }` |
| `gear` | the angles of two hinges together | `{ "force" or "torque", "ratio" }` |
| `rack` | a slider's travel to a hinge's angle | `{ "force", "travel" }` |

- `reaction` is the force and `moment` the couple on end `a` (on the ground when `a` is `null`), at the joint's
  point as `a` carries it. `travel` is how far `a` has moved along the axis since assembly.
- `pinA` and `pinB` are the two arms of the cross as assembled, square to each other (within 1e-6). The usual
  choice: `pinA` square to the first shaft, `pinB` square to `pinA` and to the second shaft. Which of them lies in
  the plane of the shafts sets the phase of the speed ripple.
- **Hinge angle.** Every hinge entry also has `angle`: degrees that `a` has turned against `b` about `axis`
  (right-handed) since assembly, counted through whole turns.
- A `drive` with `joint` sets that angle. Its sweep is `{ "joint": i, "from": degrees, "to": degrees }`, at most
  36000 in size; `effort` is the torque about the axis (N mm) that it supplies to the hinge's `a`. A wheel probe's
  `drive` may name it.
- **Gears** couple two hinges with the same `b` (the carrier: ground, a case or a planet arm); the wheels are the
  hinges' ends `a`, which must differ. A fixed ring gear is a hinge with `a` `null` and `b` the arm.
  - With `at`, the point where the teeth meet: the radii are its distances from the two axes, `ratio` (second
    angle per first) follows, negative for external wheels, positive for an internal one. It also takes bevel
    wheels. `force` is the tooth force on the first wheel at `at`, positive the way that wheel's hinge angle grows;
    the second wheel gets the opposite. The bearing reactions include it. There is no separating force (no pressure
    angle).
  - With `ratio` (0.01 to 100 in size, either sign; belt, chain, worm): only torque passes. `torque` is the couple
    about its axis on the second wheel; the first gets `-ratio` times it. Belt tension on the bearings is not
    included.
- **Rack**: `pinion` is a hinge and `slider` a slider with the same `b`; the pinion's teeth at `at` must move along
  the slider. `travel` is the slider's, and equals the pinion's radius times its angle (sign from the geometry).
  `force` is the tooth force on the rack along the slider's `axis`; the pinion gets the opposite at `at`.
- `force` and `torque` are zero when the frame is not `balanced`. In `forces`, a gear by pitch point and a rack
  give point forces at the teeth, a gear by ratio pure couples.
- A universal joint between two shafts that each run in a full hinge is over-constrained, so the bearing forces
  are one balancing set (the least); the torques are fixed.
- An anti-roll bar measures its twist within one turn: do not put one with a `rate` on a body that spins further
  (a `rate` of 0 with a `preload` gives a constant torque at any angle).

## Motion over time (`dynamics`)

A request with a `dynamics` object is a motion over time; without one everything above holds unchanged (the new body
fields below are checked but not used). A motion over time takes no `sweep` or `steps`.

```json
{ "type": "mbdRun",
  "bodies": [{ "origin": [0,0,300], "mass": 250, "centre": [0,0,310], "inertia": [9e6,8e6,1.2e7,0,0,0],
               "velocity": [0,0,0], "angularVelocity": [0,0,0] }],
  "dampers": [{ "a": 0, "pa": [0,0,300], "b": 1, "pb": [0,0,0], "damping": 1.5 }],
  "road": [{ "joint": 2, "times": [0, 0.2, 0.3, 3], "values": [0, 0, 20, 20] }],
  "dynamics": { "duration": 3, "output": 0.01, "maxStep": 0.01, "tolerance": 1e-6,
                "gravity": [0,0,-9806.65], "start": "rest" } }
```

**Bodies.** `mass` in kg (default 0). `centre`, the centre of mass, a world point as assembled (default `origin`).
`inertia` in kg mm^2 about the centre, world axes as assembled: `[xx, yy, zz, xy, xz, yz]`, the entries of the inertia
tensor (so the off-diagonal ones are minus the products of inertia, `xy` = -sum m x y); default all zero, a point
mass. It must be one a body can have (no principal moment negative or more than the other two together); each entry at
most 1e13 in size.
`velocity` (mm/s, of the centre) and `angularVelocity` (degrees/s, world axes) at the start, default zero.

Nothing is made up: no mass or inertia is invented. Where the joints leave a body free to move in a way that has no
mass or inertia behind it and something pushes it that way (a load on a massless lever), the run ends with `unsolved`
naming the body. Where nothing pushes that way (a light link body free to spin about its own axis), that motion is
left where it is.

**`dynamics`.** `duration` (s, required, more than 0). `output` (s): frames at 0, `output`, 2 `output`, ... and at
`duration` (default `duration`/100; at most 2001 frames). `maxStep` (s): the longest time step (default and at most
`output`). `tolerance`: the local error allowed per step (default 1e-6, from 1e-12 to 1e-2), relative: of the
mechanism's size for positions, radians for turns, of the fastest speed so far for velocities. `gravity` (mm/s^2,
default `[0,0,-9806.65]`, z up). `start`: `assembled` (default) starts from the assembled position; `rest` first lets
the springs and bars settle under gravity and the loads (as the resting position above; without springs or bars
nothing moves).

**Road input.** `road` entries make a drive follow a time history: `joint` is a drive (on a body point: mm; on a hinge
angle: degrees), `times` in s rising strictly, `values` absolute like a sweep's `from` and `to`. Between samples the
value is a cubic, so the value and its rate are continuous; the slope at a sample comes from its neighbours, cut back
so that the cubic makes no bump or dip that is not in the samples (level next to a level interval). At the first and
last sample the rate is `startRate` and `endRate` (per second, default 0, so level), and outside the samples the value
goes on at those rates: a drive can start, or end, moving. Time steps end on every sample. At most 100000 samples in
all. A drive with no `road` holds its assembled value. Before the start every drive is walked to its value at t = 0 as
a sweep would.

The rate's rate (the drive's acceleration) is linear on each interval and jumps at the samples, so the `effort` a
drive takes jumps there too and follows the samples only to first order between them: sample a smooth input densely,
or give samples where the acceleration may jump (the start and end of a ramp).

**Loads** are constant forces in world axes. **Dampers** push their ends apart with `damping` times the speed at which
they close (N s/mm times mm/s).

**Frames** have the same fields as in a sweep, with `t` in seconds and:

- each `bodies` entry adds `centre` (the centre of mass now), `velocity` and `acceleration` (of the centre, mm/s and
  mm/s^2), `angularVelocity` and `angularAcceleration` (world axes, degrees/s and degrees/s^2);
- `joints` and `forces` are those of the motion: what the joints carry while the bodies accelerate;
- `dampers` entries are `{ "length", "speed", "force" }`: `speed` how fast it closes (mm/s), `force` pushing apart (N);
- `energy`: `{ "kinetic", "potential", "dissipated", "input" }` in N mm. `potential` is springs, bars, gravity and the
  loads (minus force dot position); `dissipated` what the dampers have taken since the start; `input` the work the
  drives have done since the start. `kinetic + potential + dissipated - input` stays what it was at the start but for
  the integration's error;
- `residual`: the worst joint equation at the frame (mm; ~1e-12 of the size after every step);
- probes give `camber`, `toe`, `caster`, `centre` and `contact` only; `rollCentres` entries are `{ "at": null }`;
- `balanced` is true (inertia balances the forces). `determined`, on the frame and on each body, is false where the
  joints leave a body a motion with no mass or inertia behind it (a light link between two ball joints can spin about
  its line, a point mass on a ball joint can turn): that motion is left where it is (it is not made up), so that part
  of the pose is one of many. `held` is `determined`. `jumped` is null.
- `singular` is true when some time step since the frame before passed through a singular position or came near one
  (the joints' smallest pivot below 0.03 of the largest), or the frame is near one. The steps are shortened as the
  joints near one so that the dip is seen. There the motion may go on along either branch (a parallelogram linkage
  may cross over), so the frames after it are not to be relied on.
- Frames are samples at their times: a peak of a force between two frames is not in the reply. Use a shorter `output`
  where peaks matter.

**Forces with inertia.** `forces[].from` may also be `{ "damper": k }`, `{ "gravity": body }` (the weight, at the
centre) or `{ "inertia": body }`: at the centre, `force` is minus mass times the centre's acceleration and `moment` is
minus the rate of change of the angular momentum about the centre (minus `I alpha + omega x I omega`, world axes).
With the inertia entry, the forces on each body add to zero, and so do `moment + at x force`, as in a held frame of a
sweep (d'Alembert). For stress analysis apply every other entry as a load; the inertia entry is the resultant of the
body's own inertia loads, which on the body's mass are distributed as minus the acceleration of each point
(`acceleration + alpha x r + omega x (omega x r)` with `r` from the centre), so an FE model applies that field to the
body's material (inertia relief) and gets the same resultant.

**Method.** Each body moves by Newton's and Euler's equations about its centre of mass. The joints are exact
constraints on the accelerations; the accelerations are solved in the motions the joints leave free (a basis
orthonormal in the mass) and the joint forces from the same factorisation as a sweep's, so that the joints carry the
least set where they are redundant. Time steps: the explicit Runge-Kutta pair of Dormand and Prince, orders 5 and 4,
the step size held so that the local error estimate stays within `tolerance`, never longer than `maxStep` or than half a
radian of the fastest spin. After each accepted step the positions are put back onto the joints (the Newton solve of
the sweep) and the velocities projected onto them with the least change of kinetic energy, so the joints do not drift.
No numerical damping is added: the energy account shows the integration's error.

The reply adds `dynamics`: `{ "method": "dormandPrince54", "steps", "rejected", "evaluations", "shortestStep",
"longestStep", "drift", "energyError" }`: `drift` is how far (mm) any step had moved off the joints before they were met
again, `energyError` the largest change (N mm) of the energy account's total.

**Failures** end the run with `unsolved` at the frame that could not be reached, the frames before it kept: a motion
with no inertia that something pushes (above); a step the error control would cut below a billionth of `maxStep` (a
stop or damper too stiff for the masses, so the motion is too sudden); the joints not met after a step even with
shorter steps; the arithmetic limit (the same as a sweep's) or 2 million step attempts. With `start` `rest`, no
resting position is the same error as in a sweep. `badInput` as for a sweep, and: `road` without `dynamics`, `sweep`
or `steps` with it, a `road` joint that is not a drive or is given twice, times that do not rise, inertia no body can
have, `output` giving more than 2001 frames, `tolerance` or `maxStep` out of range.

Not covered yet: contact (a stop is a stiff spring, not an impact), tyres and the road surface, friction in the
joints, loads that change over time, snap-through detection (`jumped`), motion ratios and roll centres in a motion
over time.

## Later stages (add fields, keep these)

- Tyre model, road surface, whole vehicle.
- Joint and link forces handed to the FEA solver.
