# Shell elements: what is left

Isotropic shells (B) have landed: docs/simulation/README.md#shell-studies
describes them, and laminates since. What follows is not built yet: a
sandwich's core shear (C), and the parts of B left out of the first round.

## C. Sandwich panels

Laminates have landed (docs/simulation/README.md#laminates): a region's
`layup`, classical laminate theory, ply stresses and failure indices. What
a sandwich adds is its core's shear.

- A honeycomb core is a ply (its G13, G23 and tiny in-plane moduli), but
  the section takes 5/6 of the plies' transverse shear, which is a solid
  section's; a sandwich's is G_c d^2 / c. The section's S from the core's
  own when a ply is marked a core (`core: true`), the faces' shear left out.
- Verification: a sandwich beam in three-point bending against Allen's
  delta = P L^3/48D + P L/4S (Allen, Analysis and Design of Structural
  Sandwich Panels, 1969), whose second term a section without core shear
  misses. The FS front wing's T 8.3 cases with its CFRP skin as a layup,
  and the undertray's mass from its layup against the generator's hand
  weight.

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
  the model is too soft by however much the fill carries. A solid body
  tied to a shell is built (docs/simulation/README.md
  #a-shell-tied-to-a-solid); the fill of the same body meshed as tets and
  tied the same way is not.
- **A T whose walls differ most** (an 8 mm pylon on a 1.2 mm skin, tied
  node to nearest node) does not converge with the shell's mesh: a thick
  wall meets a thin one along a line. Spreading the tie over the thick
  wall's footprint (each skin node within it tied) would.
