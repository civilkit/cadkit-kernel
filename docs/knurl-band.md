# `knurlBand`: diamond and pyramid knurls built as faces

A diamond or pyramid knurl cut groove set against groove set with booleans costs face pairs that grow with the square of the groove count
(24 + 24 diamond grooves: about 30 s, 1200 faces; dense ones fail with `booleanBudgetExceeded`). The knurled surface is a known function of the position on the band, so
`knurlBand` writes its facets directly and cuts them from the body in ONE boolean against the host cylinder. The facets never meet each other, so the
work is linear in the number of facets.

```json
{"type":"knurlBand","id":"F5","axis":"z","center":[0,0],"radius":10,"from":0,"to":12,
 "pattern":"pyramid","count":24,"depth":0.65,"angle":90,"ringPitch":2.6}
{"type":"knurlBand","id":"F6","axis":"x","center":[0,0],"radius":10,"from":0,"to":12,"pattern":"diamond","count":24,"helixAngle":30}
```

| field | meaning |
|---|---|
| `axis` | `x`, `y` or `z` (default `z`) |
| `center` | the two world coordinates of the axis line: `[x, y]` for z, `[x, z]` for y, `[y, z]` for x (default `[0,0]`) |
| `radius`, `from`, `to` | the cylinder being knurled and the axial range, world coordinates; `radius` is the radius at `from` |
| `radius2` | optional: the radius at `to`, for a cone or frustum (see below); absent or equal to `radius` is a cylinder |
| `pattern` | `diamond` (two crossed sets of V grooves, per-hand `count`, turning `helixAngle` degrees from the axis, default 30) or `pyramid` (axial V grooves crossed by ring V grooves; leaves square pyramids) |
| `count` or `pitch` | grooves round the circumference (per hand for a diamond), 6 to 2000 |
| `depth` | default pitch / 4 |
| `angle` | included angle of the V in degrees, default 90 |
| `ringPitch` | pyramid: ring spacing, default the groove pitch; the band holds a whole number of rings |
| `profile` | `v` (default) or `round`: a circular arc, `depth` deep and `width` wide at the surface |
| `width` | round: default 2 * `depth` (a half circle), which is also the least it can be (narrower, the walls would overhang: `invalidValue` on `width`) |

A round profile is built on cylinders only (`invalidValue` on `profile` with `radius2`); `angle` is not read for it. Grooves must leave a land
between them (2 half-width at most 0.9 of the pitch), else `invalidValue {field:"count", detail}` names the largest count that fits; grooves whose
widened lattice leaves no land (very wide grooves on few lands) are `knurlBandInvalid`.

## Cones and frustums

`radius2` makes the band conical: the radius runs linearly from `radius` at `from` to `radius2` at `to` (either end may be the small one; the
axis, centre and axial range are those of the cone, so a client reads the axis, the two radii at the band ends and the half angle `atan(|radius2 - radius| / (to - from))`
from the conical face). `count` grooves stay round the circumference, so the pitch narrows towards the small end, and the pattern is the
cylinder's pattern scaled with the local radius: `depth` (along the surface normal), `angle`, `ringPitch` and the default depth (pitch / 4) hold at the
`from` end, and groove width and depth shrink with the radius, so the V angle is the same everywhere and a diamond keeps its `helixAngle` all along
(its grooves are constant angle spirals; a pyramid's rings are evenly spaced in the same conformal coordinate, so they close up towards the small end).
Groove bottoms are placed radially, depth / cos(half angle) below the cone, which is the depth along the normal. The lands stay the host cone face.
`pitch` is read at the `from` radius.

Refused (`invalidValue` on `radius2`, no body change): `radius2` not positive (the detail gives the axial position of the apex); a small end
radius below 0.5 mm or a tenth of the large one; a half angle above 45 degrees (the detail gives the `radius2` that is just allowed). A groove too deep
for the lands is refused as on a cylinder, with `maxSize` on `depth` (judged at the `from` end, which is the same ratio everywhere), and a depth of
`radius / sec(half angle)` or more is refused.

## What is built

Per lattice cell (a groove crossing and the cell towards the next two crossings) the surface is five polygons: four flanks, each running from
one crossing to the next with the groove bottom as an edge, and the land between four crossings. A pyramid cell is therefore 5 faces (the flank
and land polygons are exactly planar); a diamond cell is 5 polygons that are split into triangles (10 faces), because a helical flank is not planar.
Cells are clipped to the band. Together with a closed polygonal envelope above the cylinder and two annular end walls they form a closed manifold
solid (the "tool"; faces named `<id>.K<n>`), which is cut from the body in one boolean. The land is lifted a few hundredths of a millimetre above the cylinder, and the lattice grows by the same ratio, so the chords of the land
facets never dip into the material and every flank still crosses the cylinder exactly where the ideal groove edge is: the land of the result is the
host cylinder face itself.

Accuracy: vertices are exact points of the ideal surface, except that the crossings are raised by part of the sagitta of the groove bottom between
two crossings (the bottoms are chords, deeper in the middle than the circle: 2/3 of it for a diamond, 1/2 for a pyramid, which also has straight
bottoms). When the sagitta would exceed 15 percent of the depth (few grooves on a shallow cut), each flank is cut into strips (up to 8) with extra
nodes on the groove bottom and the land edge, and the land becomes a fan of triangles round its middle. A diamond flank is a warped quad and is split
along the diagonal that comes out nearer the ideal surface. Against a numeric integral of the ideal surface the removed volume is within 1 percent for
12 to 36 grooves on a radius 10 cylinder, 3 percent for the coarsest pyramid tested (12 grooves of depth 0.5); the pyramid flanks and lands are exactly
planar when no strips are needed.

A round groove's arc is drawn as 2 to 6 chords per side (chord error up to 0.03 mm, the inner nodes set a little outside the arc so that the section
has the arc's area), and each flank is that many rows of facets. A V is the same construction with one chord per side.

## Checks and errors

The tool is verified closed and manifold with positive volume (`knurlBandInvalid {detail}` otherwise), the boolean's own checks judge the volume
(`booleanVolumeMismatch`), the result must not have more validity issues than the body had and must keep its lumps; on any failure the body is left as it was.
More than 60 000 facets is `knurlBandTooLarge`. `nothingToCut` without a body, `cutNoEffect` when the band is not on the body, and the boolean's
own errors (`booleanFailed`, `booleanBudgetExceeded`).

## Timing

Regeneration of the feature in the wasm kernel (node, radius 10, band 12 mm; the boolean method is the kit's twisted-sweep and ring cuts):

| case | knurlBand | boolean cuts |
|---|---|---|
| diamond 12 + 12, 22 degrees | 0.6 s, 434 faces | 2.2 s, 134 faces |
| diamond 16 + 16, 45 degrees | 1.2 s, 978 faces | 10.6 s, 562 faces |
| diamond 24 + 24, 30 degrees | 1.5 s, 1250 faces | 13.2 s, 722 faces |
| pyramid 24 x 8 | 2.7 s, 2186 faces | 5.0 s, 1034 faces |
| pyramid 12 x 4 | 0.7 s, 566 faces | 1.4 s, 278 faces |

Growth with the groove count (diamond at 30 degrees / pyramid with square cells): 12 grooves 0.44 s / 0.40 s, 24 grooves 1.4 s / 0.65 s, 48 grooves
6.3 s / 2.6 s (4850 / 2306 faces). The face count of such a lattice grows with the square of the groove count (cells are as many as there are
crossings); the time is about 1.3 ms per face of the result, and the dense diamonds that the boolean method refuses (`booleanBudgetExceeded`) build.
The tool itself takes 10 to 350 ms natively. A volume integral of the result is not taken: it costs three times the boolean.
