# Shell elements: what is left

Isotropic shells (B) have landed: docs/simulation/README.md#shell-studies
describes them, with laminates, sandwich cores, CalculiX's S6, forces at
points, the convergence check and the Shell tool since. What follows is
not built yet.

## Left out of B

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
- **CalculiX on what it is refused today**: a laminate (`*SHELL SECTION,
  COMPOSITE`), walls of different thickness meeting (their ties as
  `*EQUATION`s), a tied solid, and a modal study. Each is refused naming
  `in_house` (docs/simulation/README.md#a-shell-study-on-calculix).
