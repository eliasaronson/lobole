# Shells, round 2: laminates, junctions, shell to solid, coarse tet10

The FS car's wings, bodywork and accumulator met four limits of the shell
studies (docs/simulation/README.md#shell-studies): a carbon skin is a layup,
not an isotropic wall; one body's walls differ in thickness where they meet;
a panel is bonded to a machined bracket, which is a solid; and a thin wall
meshed as tet10 too coarsely is stiff without saying so.

## 1. Laminates

A shell region states `layup` instead of `thickness_mm`:

    layup: {reference_direction: [x, y, z],
            materials: {NAME: {e1_gpa, e2_gpa, g12_gpa, nu12, g13_gpa?,
                               g23_gpa?, density_kg_m3,
                               xt_mpa?, xc_mpa?, yt_mpa?, yc_mpa?, s12_mpa?}},
            plies: [{material: NAME, thickness_mm, angle_deg}, ...]}

Plies bottom (the far side) to top (the picked side). The library has no
orthotropic rows (its carbon is a quasi-isotropic plate), so a ply's
constants are stated, as a study states its own material; strengths come all
five or none. Refused: an unknown key or material name, a ply without a
positive thickness, nu12 that makes the ply's stiffness not positive, a
reference direction square to the surface (named where), a layup whose total
is more than a tenth off the wall measured under a face.

- `fem::shell::Section` carries its plies and the reference direction. Each
  element's A, B, D (classical laminate theory, z from the mid-surface) and
  transverse shear S (5/6 of the plies' sum) are built in that element's
  own axes: the ply angle plus the angle of the reference direction
  projected onto the element, measured from its first edge.
- Per ply, at its bottom and top, the stress in the ply's axes (sigma1,
  sigma2, tau12) from the element's membrane strain and curvature, and for a
  ply with strengths the max-stress index and Tsai-Wu's (as the inverse of
  the strength ratio, so it scales with the load; F12 = -1/2
  sqrt(F11 F22)). `study_results`' shell block reports each ply's peaks and
  where; saved with the result.
- Files: `src/core/fem/FemShell.{h,cpp}`, `FemShellStudy.cpp`,
  `SimDocument.h`, `src/core/io/SerializeSimulation.cpp` and
  `SerializeStudies.cpp`, `src/remote/RemoteSimulation.cpp` (parse, describe
  rows), `src/remote/RemoteShell.cpp` (ply rows).
- Verified: CLT's ABD and a ply's indices against hand numbers
  (`tests/test_fem_shell.cpp`); a [0/90]s simply supported square plate
  under uniform pressure against the Navier series of first-order shear
  deformation theory (Reddy, Mechanics of Laminated Composite Plates and
  Shells, 2nd ed., ch. 6), on a structured mesh and through the RPC as the
  `shell_laminate` reference case.

## 2. Thick-to-thin junctions

Today one shell a body, all its faces one entry, and each face takes its own
measured wall. Where two picked faces share an edge, Netgen merges their
nodes and each shared node moves in by the MEAN of its faces' walls: the
row of elements on either side of a step is tilted between the two
mid-surfaces. Two picked faces that do not share an edge but sit across the
solid from each other (the stepped side of a plate) are tied by the free-edge
ties, a rigid link between the mid-surfaces.

- Several shell regions may name one body, each with its own faces and its
  own wall or layup: zones of a skin. A face in two regions is refused.
- A node shared by faces of different walls (more than 1 % apart) is split:
  a copy on each wall's own mid-surface, every copy tied to the thickest
  wall's as a rigid link (`shell::Tie`). A held node is not split.
- Verified: a stepped strip with a flush side, cantilevered, pulled along its
  axis through the thin part's mid-surface (the step's eccentricity bends
  the thick part: M = P e) and pushed across its tip, against beam theory;
  the `shell_step` reference case. Measured before and after.

## 3. A shell tied to a solid

`ShellRegion.tie: [BODY, ...]`: solid bodies of the part bonded to the
shell where they touch. The tied bodies are meshed as tet10 as any solid,
and solved with the shell in one direct system (`fem::shell` gains solid
nodes with three DOF and tet10 elements). Every node of a solid's surface
within the shell body's reach (on a face the shell body touches) is tied to
the nearest shell node as a rigid link, so the shell's rotations reach the
solid as forces across the footprint: no hinge. A solid tied body carries
its own supports and loads (fixed, held; force, pressure, gravity) and its
own fields.

- Files: `FemShell.{h,cpp}` (solid elements in the model), new
  `FemShellSolid.cpp` if FemShellStudy.cpp grows past reading,
  `FemStudy.cpp` (the pair solved together), `FemShellStudy.cpp`,
  `SimDocument.h`, serializers, `RemoteSimulation.cpp`.
- Verified: a T joint (a strip's rim on a block's face, the block fixed,
  the strip's tip pushed) against the same part as a fine tet10 mesh
  (`[shells][slow]`) and, with translations only tied, the hinge it would
  be; through the RPC as `shell_solid_t`, against beam theory for the strip
  plus the block's measured share.

## 4. Coarse tet10 on a thin wall

A static, modal or buckling solid body whose thin wall is meshed one tet10
through and many walls long, on a curved face, reads stiff (measured: a
1.2 mm tube at R 20, 10 mm elements, half as soft as it is). After the
mesh, each face crossed by one element (the mesh report's thin walls) is
judged by h^2 / (R t) -- element length h on the face, its smallest
radius of curvature R, wall t -- the measure of a curved element's
membrane locking. Past the threshold the study's result and `run_study`'s
own response carry a `thin_walls` warning naming the face, its wall, the
element length and what would be trustworthy (a size, or
`set_sim_geometry {shells}`).

- Files: `FemStudy.cpp` (the measure after meshing, on StudyBodyResult),
  `FemSolver.h`, `RemoteSimulation.cpp`, serializer.
- Verified: the tube and a flat plate at several sizes in a unit test,
  each warned or not as its error says.

## Format

`ShellRegion.layup` and `.tie`, several regions a body, and the result's
ply peaks and thin-wall warnings: `kVersionPending`, the golden
`tests/golden/simulation/vNEXT-shell-layup.json` and its expect file,
format.md's Pending row, and the golden's action-matrix rows.
