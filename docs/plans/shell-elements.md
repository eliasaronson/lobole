# Shell elements: what is left

Isotropic shells (B) have landed: docs/simulation/README.md#shell-studies
describes them. What follows is not built yet: layups (C), and the parts of
B left out of the first round.

## C. Layups: laminates and sandwich panels

The FS EV wings and undertray are modelled as an equivalent-stiffness solid
with the core shear left out (friction-bodywork, "No shells, no laminate"),
and weighed by hand. A shell model of them needs the section a layup is.

- A shell region (`fem::ShellRegion`) may carry `layup` instead of a
  thickness: plies bottom to top, each `{thickness_mm, angle_deg,
  material}` with `material` a ply's orthotropic constants stated in the
  study (`e1_gpa, e2_gpa, g12_gpa, nu12, g13_gpa, g23_gpa,
  density_kg_m3`, the way a study states its own isotropic material); the
  library has no ply rows and this does not add them. Angles are measured
  from a `reference_direction` projected onto the surface at each element,
  and a direction square to the surface somewhere is refused naming where.
- **Section stiffness by classical laminate theory** into
  `fem::shell::Section`, which is already its A, B, D and S matrices (the
  element reads B): the A, B, D matrices and the transverse shear
  stiffness. A sandwich is a layup with a core ply (a honeycomb's G13, G23
  and tiny in-plane moduli); its shear stiffness is the sandwich's
  (G_c d^2 / c), not the 5/6 a solid section takes.
- **Results per ply**: stresses and strains in the ply's axes at its top
  and bottom, recovered from each element's membrane strain and curvature;
  a failure index (max stress and Tsai-Wu) only for a ply whose material
  states its strengths (`xt, xc, yt, yc, s12_mpa`), otherwise none, saying
  why. The section's mass per area weighs the model, and the result
  reports it.
- Files: `src/core/fem/FemShell.{h,cpp}` (a layup's ABD and shear),
  `FemShellStudy.cpp` (sections from a region's layup), `SimDocument.h`
  and the simulation serializer (`layup`; `kVersionPending`, golden
  `v247-layup.json`), `RemoteSimulation.cpp` (`set_sim_geometry`'s shell
  `layup`, ply rows in `study_results`), `FemReferenceCases.h`
  (`laminate`).
- Verification: a [0/90]s cross-ply simply supported plate under
  sinusoidal pressure against its Navier solution (Reddy, Mechanics of
  Laminated Composite Plates and Shells, 2nd ed., ch. 6), and a sandwich
  beam in three-point bending against Allen's delta = P L^3/48D + P L/4S
  (Allen, Analysis and Design of Structural Sandwich Panels, 1969), whose
  second term a section without core shear misses. The FS front wing's
  T 8.3 cases with its CFRP skin as a layup, and the undertray's mass from
  its layup against the generator's hand weight.

## Left out of B

- **CalculiX**: the deck writes `S3` with `*SHELL SECTION` (and its
  `OFFSET`), so `solver: calculix` runs the same model; refused today
  (`fem::ShellStudyRefusal`). Verification: the shell reference cases'
  CalculiX column.
- **A Shell tool** in the simulation toolbar's geometry step: pick faces,
  the wall defaulted as `fem::ResolveShells` defaults it, listed in the
  tree's Geometry group. GUI test `simulation/shell_from_sheet_metal`
  picks a sheet part's side, runs, and shows the top surface's field
  (`set_result_display {surface}` exists).
- **Point loads**, and with them the pinched cylinder and hemisphere as
  reference cases through the RPC (they are checked on structured meshes
  in `tests/test_fem_shell.cpp`).
- **The convergence check on a shell**: `SolveConverged` reports it not
  checked; `MeshShellFaces` already sizes a refined face.
- **Shell and solid elements in one body**: a filled root or a solid
  trailing fill is left out of a shell model (the result says how much,
  `over_fill`, `filled_volume_mm3`), and where the load goes through it
  the model is too soft by however much the fill carries. Solid elements
  for the fill, joined to the shells' nodes, would carry it.
- **Junctions at the mid-surfaces**: a wall that meets another through
  solid (a web's foot on a skin's far side, a skin's two sides at a filled
  trailing edge) is tied node to nearest node, rigidly; a junction node
  two faces share moves to the mean of their walls' offsets. Both are a
  few percent at worst on the cases measured
  (docs/simulation/README.md#shell-studies), and a T whose two walls'
  thicknesses differ most (an 8 mm pylon on a 1.2 mm skin) does not
  converge with the shell's mesh.
