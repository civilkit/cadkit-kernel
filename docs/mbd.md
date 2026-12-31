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
  `joints`, `loads`, `probes` and `sweep`, 300 joint equations (ball 3, hinge 5, link 1, drive 1, slider 5, universal 4, gear 1, rack 1, cable 1), `steps` 2001, and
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
- `energy`: `{ "kinetic", "potential", "dissipated", "contact", "input" }` in N mm. `potential` is springs, bars,
  gravity and the loads (minus force dot position); `dissipated` what the dampers have taken since the start (it never
  falls); `contact` what has gone into the tyres' contact deflections (below; 0 without tyres); `input` the work the
  drives have done since the start. `kinetic + potential + dissipated + contact - input` stays what it was at the start
  but for the integration's error;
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
"longestStep", "drift", "energyError", "startChange" }`: `drift` is how far (mm) any step had moved off the joints before they were met
again, `energyError` the largest change (N mm) of the energy account's total.

**Running it.** A run is one call that returns when the whole motion is done: nothing reports progress and nothing
stops it before its arithmetic limit (up to about a minute in wasm, above). The app must run motions over time in a
worker of their own, not the shared kernel worker that answers the modelling requests, or the model waits that long;
to stop a run, end that worker.

**Failures** end the run with `unsolved` at the frame that could not be reached, the frames before it kept: a motion
with no inertia that something pushes (above); a step the error control would cut below a billionth of `maxStep` (a
stop or damper too stiff for the masses, so the motion is too sudden); the joints not met after a step even with
shorter steps; the arithmetic limit (three times a sweep's: about a minute of a four-corner vehicle at speed, which
takes some 160 steps a second; some 17 s native and a minute in wasm) or 2 million step attempts. A parked vehicle
takes some 50 steps a second. With `start` `rest`, no
resting position is the same error as in a sweep. `badInput` as for a sweep, and: `road` without `dynamics`, `sweep`
or `steps` with it, a `road` joint that is not a drive or is given twice, times that do not rise, inertia no body can
have, `output` giving more than 2001 frames, `tolerance` or `maxStep` out of range.

Not covered yet: contact other than tyres (a stop is a stiff spring, not an impact), friction in the joints, loads
that change over time other than hinge torques, snap-through detection (`jumped`), motion ratios and roll centres in a
motion over time.

## Tyres, road surface, speeds and torques (with `dynamics`)

```json
{ "tyres": [{ "body": 7, "centre": [1200,750,310], "axis": [0,1,0], "radius": 310,
              "stiffness": 250, "damping": 0.3, "lowSpeed": 500, "lowSpeedDamping": 1,
              "relaxation": { "longitudinal": 300, "lateral": 400 },
              "longitudinal": { "B": 12, "C": 1.65, "E": 0.1, "mu": 1.1 },
              "lateral": { "B": 10, "C": 1.3, "E": -0.6, "mu": 0.95 },
              "valid": { "load": [500, 9000], "slipAngle": 12, "slipRatio": 0.2 } }],
  "surface": { "x": [0, 5000, 5100, 20000], "z": [0, 0, 20, 20] },
  "speeds": [{ "body": 0, "dir": [1,0,0], "times": [0, 10], "values": [20000, 20000] }],
  "torques": [{ "joint": 12, "times": [0, 1], "values": [0, 4e5], "endRate": 0 }] }
```

All four need `dynamics` (a `badInput` without it). Every tyre field is required: nothing about a tyre is made up.

**Tyre.** A wheel of `radius` (mm, unloaded) on `body`, centre `centre` and spin axis `axis` (world, as assembled; the
axis points to the left of the wheel's heading, so for a wheel rolling along +x it is +y; turned the other way the
forces are the same and the reported `forward`, slips and `force` change sign). The axis is the wheel's: where the
body turns on a hinge, `axis` may be left out and is the hinge's, and given it must be the hinge's and `centre` on it
(`badInput` otherwise: a tyre that turns about another axis than its wheel scrubs). An axis more than 45 degrees from
level is refused (the wheel would lie on the road). Single point contact,
the wheel a circle in the plane square to its axis: the contact is the point of the road's section by that plane
nearest the wheel centre (found at 64 points across the circle and at the road's stations that could be nearer: between
two stations the road is no higher than the higher of them, so the road is halved, from the whole down, by the highest
station of each stretch, nearest stretch first, and every stretch that cannot come nearer than the nearest point found
so far is left out; the nearest hollow is then refined, and another only where it could be nearer or reach the road;
on a measured road of 200000 stations this looks at a few hundred points, and what it looks at counts towards the
arithmetic limit). Where it is
nearer than `radius`, the rim reaches past the road there by `depth` (along the road's normal at that point), and the
tyre pushes along that normal with `load = stiffness * depth + damping * (rate the depth grows)` (N/mm, N s/mm), never
pulling (the load is at least 0); where it is not, the tyre is off the road and gives no force (loss of contact,
flight). On a level road this is the lowest point of the rim. Running into a kerb or a bump, the contact moves ahead of
the wheel and up its face, and the push turns to come from it, as the rim meets it. Where the rim reaches the road in
two places at once (the corner of a step and the road before it, both edges of a pothole) only the nearer acts, and
`outside` says `twoPoints`: a single point cannot carry both; the load is then too low. The tyre has no width: across,
the road is felt where the wheel's plane meets it.

Along and across the road the forces are Pacejka's Magic Formula in its basic form (Bakker, Nyborg and Pacejka 1987;
Pacejka, *Tyre and Vehicle Dynamics*), one curve each way:

    F(x) = D sin(C atan(B x - E (B x - atan(B x)))),   D = mu * load

- along (`longitudinal`): `x` is the slip ratio `kappa`, positive when driven (the material slides back); in a steady
  state `kappa = -(velocity of the tyre's material at the contact, along the heading) / |forward speed|`, so a wheel
  spinning at `omega` on a centre `R` above the road has `kappa = omega R / V - 1`; `R` is the loaded radius;
- across (`lateral`): `x` is `tan(alpha)`, `alpha` the slip angle, positive when the heading points left of the
  motion (a positive angle pushes to the left); in a steady state `tan(alpha) = -(sideways speed of the contact) /
  |forward speed|`;
- with both slips at once: each slip is taken as a part of the slip at its own curve's peak, `s = |(kappa / kappa_peak,
  tan(alpha) / tan(alpha)_peak)|`, each curve is read at `s` times its peak slip and the force shared in proportion
  (normalised slip). On one slip alone this is the pure curve; the resultant is never more than the larger peak.

`B`, `C`, `E`, `mu` are the curve's stiffness factor, shape factor, curvature factor and peak friction. The slope at
nothing, the slip stiffness, is `B C mu load` (N per unit slip). A curve must have one peak and stay above nothing
past it: `B > 0`, `mu > 0`, `1 < C < 2`, `E < 1` (else `badInput`). `D` is in proportion to the load and `B`, `C`, `E`
do not change with it: this is the basic form, not the full load-dependent model; fit the factors near the working
load.

**Transient slip.** The slips are not taken from the motion at once: they come from the deflection of the tyre's
contact, by Pacejka's single contact point transient model with relaxation lengths (*Tyre and Vehicle Dynamics*,
chapter 7). The contact's deflections `u` (along) and `v` (across) follow

    du/dt = -Vsx - |Vx| u / sigma_x,    dv/dt = -Vsy - |Vx| v / sigma_y,    kappa = u / sigma_x,  tan(alpha) = v / sigma_y

with `Vs` the slip velocity of the tyre's material at the contact (along and across), `Vx` the forward speed and
`sigma` the `relaxation` lengths (mm, required, more than 0). At speed the slips follow their steady values over the
relaxation length (time `sigma / |Vx|`); at a standstill the contact is a spring of `B C mu load / sigma` per mm (along,
and across) that holds the wheel where it stands, as grip does, so a parked or crawling vehicle runs in a few dozen
steps a second. A deflection grows no further once its slip is 1 (the tyre slides). Below `lowSpeed` (mm/s, more than
0) forward speed a damping of `lowSpeedDamping` (N s/mm, required, may be 0) times `(1 + cos(pi |Vx| / lowSpeed)) / 2`
acts against the slip velocity, to settle that spring (MF-Tyre's low-speed damping); with none the parked spring rings.
Off the road the deflections relax over their lengths at the speed (at least `lowSpeed`). The deflections are part of
the state the time steps carry.

The frames give both slips: `slipRatio` and `slipAngle` are the wheel's own, from its motion (`-Vsx / |Vx|` and
`atan(-Vsy / |Vx|)`, so a wheel spinning at `omega` on a loaded radius `R` has `omega R / V - 1`; below `lowSpeed`
the slip velocity is taken over `lowSpeed` instead of `|Vx|`, since a slip ratio means nothing at a standstill);
`transientSlipRatio` and `transientSlipAngle` are those the curves read (`u / sigma_x`, `atan(v / sigma_y)`). In a
steady state they are the same. Past a slip of 1 (a slip ratio of 1, a slip angle of 45 degrees) the deflection grows
no further: the force is then the curves' at 1, however far the wheel spins or slides (a wheel spinning at a slip ratio
of 20 pushes as at 1; the curves are read at no more than 1). The run's summary and `outside` count the larger of the
two.

What the slip forces put into the deflections (the curves' force times the rate of the deflection) is the energy
account's `contact`: it comes back as the deflection unwinds (a parked vehicle rocking on its tyres) or is lost as it
relaxes at speed, which then counts as `dissipated`. `contact` can fall, and can go below nothing, since the force a
deflection gives changes with the load: it is work done, not a stored energy. What slides past the curves (the
deflection held at 1) and the low-speed damping are `dissipated`.

`valid` says where the curves were fitted: `load` from least to most (N), slip angles up to `slipAngle` (degrees) and
slip ratios up to `slipRatio` in size. The formula is used outside it as well (it is defined everywhere), but each
frame and the run's summary say when a tyre is outside: below or above the loads, past the slips, or slower than
`lowSpeed` while on the road.

Not modelled: camber thrust, the self-aligning moment and overturning moment, rolling resistance, relaxation lengths
that change with the load or the slip, combined-slip weighting other than normalised slip, a contact patch of any size
(the road is felt at one point of the rim: an obstacle shorter than the patch is felt in full, and two contacts at
once are one), the tyre's lateral and longitudinal
compliance, load-dependent `B`, `C`, `E`, temperature and wear.

**Surface.** The road's height `z` (mm) at stations `x` (rising), a monotone cubic between them (as a road input in
time), the same across y, level beyond the ends at the end heights. `{ "height": h }` is a level road at `h`; no
`surface` is a level road at 0. At most 200000 stations. Gravity should be down the road's normal (-z).

**Speeds.** `speeds` entries hold the speed of `body`'s centre along `dir` (world, as assembled, turning with the
body) to a time history (`times`, `values` in mm/s, `startRate`, `endRate` as for `road`), by a force at the centre
along `dir`: a driver holding the speed, with no limit to the force. The force is in the frame. The body's other
motions are free. The force acts at the body's centre, as a tow at that height would, so a held speed moves no load
between the axles while it changes the speed (the vehicle's inertia and the hold's force are at the same height): for
load transfer drive or brake the wheels with `torques` instead.

**Starting velocities** must meet the joints, the drives and the held speeds: they are not quietly changed. Where a
body with mass would have to change by more than 1e-3 of the fastest starting speed (or of the mechanism's size over
the duration), the run is `badInput` naming the body and the change (give a body held at a speed that speed, and
every body joined to it its share). Smaller changes are made (the least change of kinetic energy) and the reply's
`dynamics.startChange` says the largest (mm/s; a spin counts times the mechanism's size). With no starting velocity
given on any body and no speed held above nothing at the start, the drives' starting rates (`startRate`) alone set the
starting velocities (the least kinetic energy that meets them), and `startChange` says how fast that is: nothing given
is contradicted. The energy account starts after them. A wheel's spin is not held by any joint: one that does not
match the speed over the loaded radius slips at first, and frame 0's `slipRatio` (the wheel's own) shows by how much,
while the curves' slip starts at nothing and builds over the relaxation length.

**Torques.** `torques` entries put a torque (N mm, a time history as above) about a hinge's axis on its end `a`, minus
it on `b`: a drive or brake torque on a wheel hinge. A torque is applied, not friction: a brake torque past what the
tyre can hold locks the wheel and then spins it backwards (it does not stop at a standstill of the wheel), and a brake
held on a vehicle that has stopped pushes it backwards. Give the torque history that the brake would give (ending
when the wheel would stop), and watch `slipRatio` near -1.

At most 32 tyres, 32 speeds and 32 torques.

**Rest on tyres.** With `start` `rest` each tyre, while the vehicle settles, is a spring along the road's normal where
its rim meets the road (as stiff as the tyre, pushing with the rim's depth there), and its contact is held along and
across the road where it first stood by springs as stiff as its grip at a standstill (`B C mu load / sigma`, at its
load). Each wheel's hinge that its joints still leave free to turn is held while it settles (as if braked hard; a hinge
a drive or rack already holds is left as it is, and of wheels geared together one is held and its partners with it
through the gear, so that nothing is held twice), and
the torques at the start act (on a wheel's hinge they then act within the held wheel). The springs
are taken again where the wheels then stand, and again, until the loads they carry are the ones the tyres give there
(the circle against the road, so on a road that curves under the vehicle or with cambered wheels the start is in
balance) to 1e-9 of the weight; up to 8 times, and if they are still more than 1e-6 of the weight apart there is no
rest (`unsolved`). So the vehicle rests where it was put, on a slope as well as on the level (it moves only by what its
suspension and tyres give). The run starts with the contacts deflected so that the tyres hold what those springs held
(the slips found from the curves), so at the start the vehicle as a whole is in balance; the wheels are then let go,
and turn under what the tyre and the torques put on them: on a slope a vehicle whose torques do not hold its wheels
rolls away from there. Where a tyre would have to hold more than its curves give (too steep a slope) there is no rest
and the run says so (`unsolved`, naming the tyre). A wheel on no hinge is not held while it settles. On a finely
textured road (a measured surface with sub-millimetre texture) the passes may not settle, the contacts moving between
the texture's peaks as the wheels move, and the rest is refused; start such a run `assembled` instead (with the wheels
just touching the road) and let it settle in the motion.

**Frames** add, with tyres:

- `tyres`: `{ "inContact", "contact", "normal", "forward", "deflection", "load", "force", "slipRatio", "slipAngle",
  "transientSlipRatio", "transientSlipAngle", "outside" }`: `contact` the point of the road the rim meets (the rim's
  point nearest the road when off it), `forward` the heading along the road, `deflection` the depth (negative: the
  clearance), `force` `[Fx, Fy, load]` along `forward`, across (to the left) and along `normal`, the slips the wheel's
  own and the curves' (above; angles in degrees), `outside` the limits passed now (`load`, `slipAngle`, `slipRatio`,
  `speed`, `twoPoints`);
- `speeds`: `{ "force" }` per speed held (N, along `dir`);
- `torques`: `{ "torque" }` per torque now;
- `forces[].from` may be `{ "tyre": k }`, `{ "speed": k }` or `{ "torque": k }`;
- `energy`: `potential` also holds what the tyres' radial springs store, `dissipated` what the tyres take (damping,
  relaxing and sliding), `contact` what went into their contact deflections, `input` also the work of the speeds held
  and the torques.

The reply's `dynamics` adds `tyres`: per tyre over the whole run, looked at at the start and after every time step
(not only at the frames): `{ "load": [least, most] (while on the road), "slipAngle" (degrees), "slipRatio" (largest in size), "leftRoad"
(left the road after touching it), "outside" (every limit passed at any step) }`.

**Checks** (crates/ck-mbd/tests/tyres.rs, crates/ck-wasm/tests/mbd_vehicle.rs, against closed forms worked out in the
tests): the curves and their combination against the formula (1e-9 of the load); a dropped wheel against free fall,
the swing on the tyre's spring and the flight off the road (2.7e-9 mm); slip angle and slip ratio on a wheel on a
carriage held at speed (1e-10 of the force); a sine road against the base-excited spring and damper (2.6e-4 of the
amplitude); a four-corner vehicle: static wheel loads against the lever rule (2e-10), steady cornering against the
nonlinear bicycle model with the tyres' curves (yaw rate 3e-4; the bicycle model leaves out the load moved across),
the load moved across against the roll moment of the side force (8.5e-4), driving and braking load transfer and the
acceleration (1e-7), the straight-line yaw response against the linear bicycle model with the relaxation lengths
(1.5e-2 of the disturbance: that model has no suspension or wheel spin); the side force building over the relaxation
length (6e-12); a kerb, a bump and a 4 mm spike among stations every half millimetre against the road's point
nearest the wheel centre (4e-9 mm); cambered wheels at rest against the lever rule (1.5e-6 at 6 degrees); a vehicle
parked and crawling (66 and 92 steps a second), resting on a 5 % slope where it was put (its weight's normal part to
1e-6, the whole not accelerating at the start to 1e-10 g) and rolling down it against
`g sin(theta) M / (M + sum I / R^2)` (1e-4), held there by brake torques, resting in balance on a road that climbs
under its front wheels, and refused rest on a 56-degree slope; a wheel spun to a slip ratio of 23 and one locked
reporting their own slips (to 1e-6) while the curves read at most 1; a parked vehicle shoved sideways giving back what
its contacts held (`dissipated` never falling).

## Cables

```json
{ "joints": [
  { "type": "cable", "points": [{ "body": 0, "at": [0,0,500] }, { "body": null, "at": [0,0,1000] },
                                { "body": 1, "at": [400,0,0] }], "length": 1577.03 } ] }
```

One cable runs through `points` in order (2 to 64; each on a body or on the ground, `null`, at least one on a body).
Every point is a point pulley: no wheel radius, no wrap, no friction, so the tension is the same all along the cable,
and each point is pulled along both its segments with it. Two points of one body in a row are a wheel's span of cable
(a fixed length). `length` (mm) is the cable's own length, at least the path through the points as assembled (default:
that path, so the cable starts taut); longer, it starts slack.

- A cable only pulls. While **taut** it holds the length along its points at `length` (one equation); while **slack**
  (shorter, or it would have to push) it holds nothing and puts nothing on the bodies.
- **Sweep frames.** In the position solve a taut cable holds its length, so a weight hanging on it follows it. Where
  the joints and drives cannot be met that way (a drive pushes a point towards its pulley) every cable is let go and
  only those then pulled past their lengths are held. A slack cable that the bodies pull past its length is taken taut.
  At each frame (after the springs come to rest) the cables that pull are found by non-negative least squares over
  the cables as long as their lengths: the forces that hold the loads best with every cable tension at or above
  nothing (an active set that adds a cable back as readily as it lets one go, so a redundant net of cables keeps the
  set that holds it). A cable as long as its length that the loads do not need reads slack (tension 0). With springs
  or bars the resting position and the cables are found again until the cables that pull no longer change (at most 8
  times, else `unsolved`). Where the joints are redundant the tensions are the least set's.
- **Motion over time.** Taut and slack are events. They are looked for at the end of each step, at its inner stages,
  and for a slack cable on the cubic through its gap and its rate at the two ends, so a cable taut (or slack) only
  for part of one step is seen. The step is cut back to where it happened (the cable's length, or no tension). A cable
  at its length when a step starts is taken up there only if it is lengthening there, and a taut one at no tension is
  let go there only if its tension is falling; heading back, it is switched later in the step, where it crosses again.
  One already beyond its tolerance at the start (a taut cable pushing, a slack one past its length) is switched there
  whichever way it heads.
  A taut cable whose tension falls below nothing goes slack: the step is cut back (by
  the secant) to where the tension reached nothing (1e-7 of the forces) and it is let go there; nothing else changes.
  A slack cable pulled past its length (1e-8 of the size) is cut to where it reached it and taken taut there with an
  inelastic snap: the velocities change by the least kinetic energy that stops it lengthening (no bounce). The snap's
  impulse may only pull on any cable: a taut cable the snap would have push is let go, one let go that would then
  lengthen is taken back, and the velocities found again (an active set). What the snap takes is in `dissipated`;
  what drives and held speeds put in through its impulse is in `input`, so the energy account still holds. The snap
  also puts the bodies onto the cable's length (it is found to within its tolerance past it); the potential energy
  that changes is booked with the snap's loss, so one snap's loss can be below nothing by that much (seen up to 3e-7
  of the energy scale) and `dissipated` can fall by as much between frames. A cable
  let go is taken up again only once it has been clearly slack (100 times the gap tolerance) or past its length by as
  much, so a release found a hair early does not chatter. At the start a cable as long as its length is taut unless the starting velocities
  shorten it, or the tension it would need is below nothing. Events are rejected steps in the reply's `rejected`.

Each frame's cable entry is `{ "tension", "slack", "path", "length" }`: `tension` N (0 when slack), `slack` true when it
does not pull, false when taut, `null` in a sweep frame that is not `balanced` with it taut (the mechanism moves, so
whether it pulls is not known), `path` the length along its points now, `length` its own. `forces` has one entry per
point on a body (`from: { "joint": i }`). A slack cable leaves the bodies it held free: `determined` false on them and
`balanced` false where the loads need it to push. A cable taken up or let go does not count as `singular`.

A motion over time adds to the reply's `dynamics` `cables`: `[{ "joint", "slackened", "tightened", "snapLoss" }]`,
how often each went slack and was taken taut again over the run and what its snaps took (N mm).

Refused: `badInput` for a cable with fewer than 2 points or more than 64, no point on a body, two points in a row at
the same place, or a `length` shorter than its path. `unsolved` (message `cable joints[i] would have to stretch`) where
the drives or joints pull a cable longer than its length (in a sweep; in a motion over time at the snap that cannot
stop it). A cable whose two points in a row come together (to a millionth of its length) or pass through each other
(the segment turns back through nothing) cannot be followed: a sweep ends `unsolved` at that frame and a motion at
that step, message `cable joints[i] reached the next point along it, or went through it`. The frames before stand.

Not covered: pulleys with a radius (wrap angle, the cable's line moving round the wheel), friction or belt capstan
effects, a cable's own stretch, mass or sag, a cable that wraps round a body, restitution at a snap.

**Checks** (crates/ck-mbd/tests/cables.rs, crates/ck-wasm/tests/mbd_cables.rs, closed forms worked out in the tests):
a weight over a pulley on a lever (tension the load, the drive the cable's moment, 1e-9); slack where the load would
have it push and taut again when it pulls; block and tackle with 2 and 4 falls (tension a half and a quarter, the block
rising a half and a quarter of the hand's travel, 1e-8); a spring that pushes the cable slack below its preload and
lets it take the rest above it (1e-6); a drive that would stretch a cable named; an Atwood machine and a 2:1 tackle
against counterweight over time (positions 1e-6 mm, tension 1e-6, energy); a mass thrown up flying slack and snapping
taut (`snapLoss` its kinetic energy to 1e-5, the account kept); a hanger accelerated down past gravity letting go when
the tension reaches nothing; a snap that jerks another taut cable slack (velocities and loss mB/(mA+mB) of the closed
form, 1e-3 and 1e-4); a cable taut only inside one step of 0.1 s (snap and release, the fall after it, 1e-6); a point
driven into its pulley refused in a sweep and in a motion; a net of three cables holding a load with two (tensions
1e-6); a bob looping on a cable letting go at 120 degrees and flying (1e-6); the reply budget counting each cable's
own points (three cables, 2001 frames); a mass on a cable at its length thrown up at 10 mm/s, slack and snapped taut
again inside the first step of 1 s (loss 1/2 m v^2, 1e-6); a bob at the top of its loop at the critical speed, the
tension nothing and rising, staying taut down to the bottom (v^2 = 5 g L, 1e-5); 40 random rigs of weights hung,
tied down, sprung and tied to each other over pulleys, some slack and some thrown, every frame checked: no taut cable
pushes beyond 1e-6 of the largest tension, no slack cable is past its length, the energy account closes to 1e-5.

## Later stages (add fields, keep these)

- Joint and link forces handed to the FEA solver.
