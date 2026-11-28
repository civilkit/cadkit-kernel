# Mesh to features (kernel issue 10, first slice)

An STL or any triangle mesh of a CAD part becomes an editable feature list: extrude or revolve, holes, and the fillets that were
rounded onto it. The chain is four small steps, each usable on its own.

| Step | Where | What it does |
|---|---|---|
| 1. torus fit | `ck-mesh` `analytic.rs` | A fillet along a circular edge (a round on a disc or a shaft step) is one torus face. The axis is the line that meets every facet normal line (smallest eigenvector of the 6 x 6 Plucker incidence form), the centre from a circle fit across it, the tube circle from a 3-point consensus in the (radius, height) half plane, then Levenberg-Marquardt. Only full rings with two coaxial circle boundaries are built (like cones); other torus patches go back to facets. `import.analytic.tori` counts them; a fitted torus reports `minorRadius`. |
| 2. blend classifier | `ck-recog` `blends.rs`; `recognize` reply key `blends` | A cylinder or torus face with two tangent analytic supports (plane, cylinder, cone) is a blend: `{type:"fillet", convex, radius, turnDeg, faces, supports}`. Rounded slot ends between parallel walls are not (turn above 175 degrees). Corner spheres join the chain of their radius. |
| 3. blend removal | `ck-recog` `defillet.rs`; request `removeBlends {tag, opts?:{minRadius, maxRadius}}` | Replaces a blend by the sharp corner of its supports: the triangle (sharp corner, two tangent points) is extruded (cylinder between two planes) or revolved (torus between a plane and a coaxial cylinder) and united to the body (convex) or cut from it (concave); coplanar faces are merged. The volume change is checked against r^2 (tan(t/2) - t/2) L for the cylinder case. Refusals come in `refused:[{faces, radius, reason}]` in plain language: several-face chains, vertex blends, non-planar supports. The sharp body is stored as `<tag>.sharp`. |
| 4. orchestration | `ck-wasm` `mesh_features.rs`; request `meshToFeatures {positions.., indices?, opts?:{volumeTol, maxUnexplained}}` | meshToSolid, recognize (extrude / revolve, holes, blends recorded as fillet features), rebuild, then accept only when the rebuilt volume is within `volumeTol` (default 1 %) of the mesh volume and at most `maxUnexplained` (default 2 %) of the area is unexplained. A refusal names the failed test. Stateless. |

What it does not do: the paper's own method (a per-triangle fillet label from Voronoi rolling-ball centres on a mesh whose fillets
do not survive the fit: coarse tessellations, scans) is not built; a mesh whose fillets are not recovered by the analytic refit
stays faceted. Vertex blends (corner spheres), chains of several faces and supports other than planes (and the coaxial cylinder of
a torus) are not removed yet. Credit and provenance: THIRD_PARTY.md.

## What was run (kernel worktree, local `fast` profile, 27 Nov 2026)

- `ck-mesh` stage2: 10 tests incl. a rounded disc (torus, valid body, volume 14173.8652 vs 14173.8650 true) and a boss with a concave
  foot fillet (torus, 27154.2960 vs 27154.2960 true); all of `ck-mesh` (79 tests incl. the perf and blob tests) green.
- `ck-recog` blends: 7 tests (classifier on four rounded corners, a plain box, a disc torus round, a concave foot fillet; removal gives the
  sharp box 24000 within 1e-6 relative, the sharp disc and boss within 1e-4).
- `ck-wasm` `meshToFeatures` on meshes from our own `exportMesh`: a plate with a bore (extrude + hole, rebuilt volume 23717.2567 vs 23717.2567,
  mesh 23720.0007) and a stepped shaft (revolve, 8545.1320 rebuilt vs 8519.8986 mesh, 0.30 %) and a rounded disc (sketch + extrude +
  fillet, 0.13 %); `removeBlends` through the server. The meshes are f32 triangle soups, not an STL file read back.
- Not run: the full gate, the crash fuzz, any box job; no real-world (scanned or third-party) meshes.
