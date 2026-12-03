# Shell elements: what is left

Isotropic shells (B) have landed: docs/simulation/README.md#shell-studies
describes them, and laminates and sandwich cores since. What follows is
not built yet: the parts of B left out of the first round.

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
