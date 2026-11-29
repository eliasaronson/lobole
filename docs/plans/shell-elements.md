# Shell elements

Thin walls (sheet metal, a shelled housing, a wing's skin, a laminated or
sandwich panel) studied as shells: a surface with a thickness, six DOF a
node. The mesh estimate that refuses a solid model the instance cannot
hold, naming the wall, has landed
(docs/simulation/README.md#the-mesh-estimate); its refusal says shell
elements are not built yet, and B changes that sentence to point at
`set_sim_geometry {shells}`.

## The problem

- **A thin curved skin as tets is a big solid model.** Netgen meshes a
  thin wall one element through, but holds its elements to a curved
  face's curvature whatever the mesh size: the FS front wing (1.1-1.8 mm
  skin over 1.25 m²) is ~520 k tets at any size from 10 to 40 mm, and its
  static solve assembles ~16 GB, which ran an 8 GB instance out of memory
  (scratch friction-controls-aero, "Meshing a 1.2 mm skin"). The estimate
  now refuses that run up front; it does not make the wing solvable.
- **And a wall's answer is a shell's.** Even where a tet mesh fits, a skin
  one or two tets through is solved at its worst conditioning (the endplate
  case in the same file took a solver fix to converge), and a layup cannot
  be described at all: the FS EV wings and undertray are modelled as an
  "equivalent-stiffness" solid with the core shear left out
  (friction-bodywork, "No shells, no laminate"), and weighed by hand.

## The shape of the fix

Two pieces, each landing on its own: isotropic shells (B) and layups (C).

### B. Isotropic shells

- **What is a shell is the simulation's geometry step**, like a symmetry cut
  or a suppressed hole: an idealisation of the subject, never a change to it
  (docs/simulation/README.md#the-geometry-step). `SimGeometry` gains
  `shells: [{body, faces[], thickness_mm (+_expr), side}]`: the faces of ONE
  side of the wall, the wall's thickness, and which side they are
  (`outer`, `inner`, `mid`). Defaults are derived, not literal: a sheet-metal
  part's gauge thickness and the faces of its side away from the bend
  centres; a `Shell` feature's thickness and the faces it kept; any other
  body, the thickness measured across the picked faces. A stated thickness
  that the body does not have (measured across each face at sample points,
  off by more than a tenth) is refused naming the face and what was
  measured.
- **A body with shells is meshed as shells, all of it.** Its picked faces
  are meshed by Netgen's surface phase only (up to `MESHCONST_OPTSURFACE`,
  where `fem::Mesh` already stops between phases), as one conforming
  triangle mesh across shared edges; nodes are moved to the mid-surface
  along their averaged normals. What the faces do not cover is not
  modelled: the mesh report's volume row compares Σ area × thickness with
  the body's volume and names the difference (a web inside a skin, a
  trailing edge filled solid), and below half the body the model is
  refused. A wall joined to another at a T (a web meeting a skin) is not
  connected by this plan; the web is listed as left out, a lower bound on
  stiffness. Mixed shell and solid elements in one body are not built.
- **The element: MITC3+** (Lee, Lee & Bathe, Computers & Structures 2014):
  a three-node Reissner–Mindlin triangle, three translations and two
  rotations a node through the thickness, plus a small drilling stiffness
  so a node's sixth DOF is never singular. Mindlin rather than Kirchhoff
  because a sandwich's core shear (C) is transverse shear; MITC tying
  because a thin shell locks without it. Stresses are recovered at the top,
  mid and bottom surfaces.
- **The solve is direct, on the CPU.** A shell mesh is two-dimensional, so
  its factor fills in as n log n, and a thin shell's conditioning goes as
  (L/t)², which is what CG is worst at. The GPU path is a tet10 matrix-free
  product (30 DOF slots an element, `src/femgpu/TopoSpmv.h`) with a
  multigrid built on the tet mesh; it is not offered. Before the numeric
  factor, `SimplicialLDLT::analyzePattern` gives the factor's exact
  non-zeros, so its memory is refused against the mesh estimate's limit
  (`fem::kMeshRefuseShare` of `AvailableMemoryBytes`), exactly rather than
  estimated. The FS front wing at a 5 mm size is ~60 k
  triangles, ~180 k DOF.
- **Supports and loads are the faces' as now**: a fixed or held face holds
  its shell nodes (and rotations: `fixed` all six, `pinned` translations
  only on a shell edge); force, pressure and gravity integrate over the
  triangles; a load on an edge of the wall (a rim face, which a shell does
  not mesh) moves to the shell edge that face's rim lies on. Static, modal
  (consistent mass from the section) and load cases; buckling and the
  CalculiX-only kinds (contact, plasticity, nonlinear) on a shell model are
  refused naming what is accepted. Part studies, and an assembly study
  routed as its one meshed part; a shell body beside a bonded neighbour is
  refused.
- **Results** are per node at the top and bottom surfaces: `von_mises`,
  principals and `factor_of_safety` take `surface: top|bottom|worst`
  (`worst` the default, in the field and in `study_results`' maxima), plus
  displacement and the section's membrane and bending resultants. Drawn by
  `FieldRenderer` on the shell's triangles offset to the face it was picked
  on (`src/ui/SimulationView.cpp`, `BuildResultOverlay`), so the plot sits
  on the part where the user picked it.
- **CalculiX cross-check**: the deck writes `S3`/`S6` with `*SHELL SECTION`
  (and its `OFFSET`), so `solver: calculix` runs the same model.

### C. Layups: laminates and sandwich panels

- A shell region may carry `layup` instead of a thickness: plies bottom to
  top, each `{thickness_mm, angle_deg, material}` with `material` a ply's
  orthotropic constants stated in the study (`e1_gpa, e2_gpa, g12_gpa,
  nu12, g13_gpa, g23_gpa, density_kg_m3`, the way a study states its own
  isotropic material today); the library has no ply rows and this does not
  add them. Angles are measured from a `reference_direction` projected onto
  the surface at each element, and a direction square to the surface
  somewhere is refused naming where.
- **Section stiffness by classical laminate theory**: the A, B, D matrices
  and the transverse shear stiffness. A sandwich is a layup with a core ply
  (a honeycomb's G13, G23 and tiny in-plane moduli); its shear stiffness is
  the sandwich's (G_c d² / c), not the 5/6 a solid section takes, which is
  what puts the core shear the FS workaround left out back in.
- **Results per ply**: stresses and strains in the ply's axes at its top and
  bottom; a failure index (max stress and Tsai–Wu) only for a ply whose
  material states its strengths (`xt, xc, yt, yc, s12_mpa`), otherwise none,
  saying why. The section's mass per area weighs the model, and the result
  reports it, since the body's material density is not the panel's.

## Files

- `src/core/fem/FemMesher.{h,cpp}` (a surface-only `MeshShell` returning
  tri3 with each face's index), `src/core/fem/Calculix.{h,cpp}` (the S3/S6
  deck), `FemMeshReport.{h,cpp}` (the shell volume row, what is left out);
  `MeshMemoryRefusal`'s shell sentence.
- `src/core/fem/FemShell.{h,cpp}` (new): the shell model (its own structure
  beside the tet10-only `FemMesh`), MITC3+, the layup's ABD and shear,
  assembly, recovery, its result type; `FemSolver.cpp` dispatch and the
  factor's memory check; `FemFields.{h,cpp}` (surface, ply fields).
- `src/core/fem/SimGeometry.{h,cpp}` (`shells`, their defaults and
  refusals, `GeometryHash`), `SimStudy.cpp`, `FemStudy.{h,cpp}` (routing,
  the layup and ply material, refusals by analysis kind), `FemCheck.cpp`.
- `src/core/io/` simulation and study serialization: `geometry.shells`,
  `layup`; `kVersionPending`, goldens `vNEXT-shell-geometry.json` and
  `vNEXT-layup.json`, *Pending changes* rows.
- `src/remote/RemoteSimulation.cpp`: `set_sim_geometry {shells}`, result
  rows; `MethodDoc` rows with units. `RemoteRequirements.cpp`:
  `surface` on `study_probe`/`study_result`.
- `src/ui/SimulationView.cpp` and the simulation toolbar: a **Shell** tool
  in the geometry step (pick faces, thickness defaulted as above).
- `src/core/fem/FemReferenceCases.h`: `static shell`, `modal shell` and
  `laminate` procedures.
- Docs: docs/simulation/README.md (a *Shell studies* section; *Not done*), docs/sheetmetal/README.md, docs/roadmap.md.

## Verification

- **B, reference cases** (`tests/fem_reference/`, run through the RPC, on
  docs/simulation/reference-cases.md):
  - a simply supported square plate under pressure, w = 0.00406 q a⁴ / D,
    and the same plate clamped, 0.00126 q a⁴ / D (Timoshenko &
    Woinowsky-Krieger, Theory of Plates and Shells, tables 8 and 35);
  - the Scordelis–Lo roof, 0.3024 at the free edge's midpoint (MacNeal &
    Harder 1985);
  - the pinched cylinder with end diaphragms, 1.8248e-5 (the same);
  - the pinched hemisphere with an 18° hole, 0.094 (the same);
  - the twisted beam, in-plane 5.424e-3 and out-of-plane 1.754e-3 (the
    same);
  - a cantilever plate's first frequency (Blevins).
  The CalculiX column is the S6 deck. And one cross-check against the
  tet10 solver: a 2 mm sheet-metal bracket solved both ways, displacement
  within 2 %.
- **C**: a [0/90]s cross-ply simply supported plate under sinusoidal
  pressure against its Navier solution (Reddy, Mechanics of Laminated
  Composite Plates and Shells, 2nd ed., ch. 6), and a sandwich beam in
  three-point bending against Allen's δ = P L³/48D + P L/4S (Allen, Analysis
  and Design of Structural Sandwich Panels, 1969), whose second term a
  section without core shear misses.
- **The FS front wing**: its five load cases as one shell study (the 1.2 mm
  CFRP skin as a layup) run inside the 8 GB instance, compared with the
  generator's equivalent-stiffness solid, and the undertray's mass from its
  layup against the generator's hand weight.
- GUI: `simulation/shell_from_sheet_metal` picks a sheet part's side with
  the Shell tool, runs, and shows the top-surface field.

Size: B ~2.5 k
(element, mesh path, geometry step, display, six reference cases; one bump);
C ~1.2 k (one bump).
