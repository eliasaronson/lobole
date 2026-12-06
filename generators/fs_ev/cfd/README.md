# The car's aerodynamics in OpenFOAM

The app has no CFD and gets none: the car's aero surface is exported from
the app and solved by OpenFOAM (nixpkgs' `openfoam`, the ESI v2512
release). These scripts make the case from the export; every output is in
`scratch/fs_ev/cfd/` (untracked), and the summary the generator reads is
`aero_cfd.json` here (written by `post.py --commit`).

## Running it

```sh
port=$(python3 tools/scratch_port.py)
systemd-run --user --scope -p MemoryMax=8G tools/headless-preview.sh --start $port
tools/nix-run "python3 generators/fs_ev/cfd/geometry.py --port $port"
tools/headless-preview.sh --stop $port
systemd-run --user --scope -p MemoryMax=8G generators/fs_ev/cfd/all.sh   # ~3.5 h on 8 shared cores: COARSE ~15-18 min a case, FINE ~50
tools/nix-run "python3 generators/fs_ev/cfd/post.py --commit --ref-mesh fine --built diff12 c_diff12_20 c_flat_20 c_diff8_20 c_diff12_12 f_diff12_20 f_flat_20"
for c in f_diff12_20 f_flat_20; do
  generators/fs_ev/cfd/of.sh pvbatch --force-offscreen-rendering \
    generators/fs_ev/cfd/render.py scratch/fs_ev/cfd/runs/$c scratch/fs_ev/cfd/png/$c
done
```

| file | what it does |
|---|---|
| `of.sh` | runs one command in OpenFOAM's environment (mpirun, pvbatch with it) without a nix-shell: it applies the two lines nixpkgs' wrapper of each OpenFOAM binary runs |
| `objmesh.py` | reads the app's OBJ export into named bodies; writes ASCII STL in metres |
| `geometry.py` | exports the assembled car (`export_visual`, OBJ), sorts its bodies into patches by occurrence name, builds the undertray variants in the app (`fs_bodywork.build_undertray`), adds the driver, keeps the left half: `scratch/fs_ev/cfd/geom/<variant>/` |
| `case.py` | writes a case (blockMesh, snappyHexMesh, simpleFoam, the fields, a `forces` function object per patch) and runs it |
| `all.sh` | the round's cases, one after another |
| `post.py` | each case's forces as the whole car's: ClA, CdA, the front share, per patch; convergence; `--commit` writes `aero_cfd.json` |
| `render.py` | pvbatch pictures: Cp on the car and on the ground, the velocity on the centre plane |

## The model

- **Geometry**: the car as assembled (`car.lob`), exported at a 0.3 mm
  chord. Patches: `front_wing`, `rear_wing` (with its stays), `floor`
  (the undertray ahead of the rear plane), `diffuser` (the ramp and the
  fences), `body` (nose, sidepods, panels, floor closeout), `wheel_f`,
  `wheel_r` (tire, rim, centre, hub flange), `suspension`, `chassis`
  (frame, cockpit, accumulator, systems: the open rear bay is open) and
  `driver`. Left out: fasteners, tabs, hoses, cables and brake lines, and
  anything under 50 mm across (listed in `geom/manifest.json`). The
  driver is the CFD's: Percy's 300 mm head circle (T 4.3.2) as the helmet
  and an ellipsoid torso 440 mm across the shoulders on Percy's
  hip-shoulder line.
- **Domain**: the left half, x -4.0 to 10.1 m (the front axle at 0, the
  nose at -0.9), y 0 (symmetry) to 3.2, z 0 (the road) to 3.2: ~5 %
  blockage of the half section. Inlet a fixed velocity (0.5 %
  turbulence, eddy viscosity ten times the air's), outlet a fixed
  pressure, top and side slip.
- **Moving ground and turning wheels**: the road moves with the air; each
  wheel is a rotating wall at the rolling radius (197.2 mm), about its
  axle, so its contact patch moves with the road. The spokes turn in a
  fixed mesh (a wall velocity, not a moving mesh): the usual
  approximation, which gets the tire's surface right and the rim's
  pumping roughly.
- **Solver**: simpleFoam, k-omega SST, wall functions (no prism layers),
  second-order upwind for velocity, 1000 iterations, each case started
  from potential flow. y+ averages on FINE at 20 m/s: the wings 38-46,
  the floor 92, the diffuser 35, the body 78, the wheels ~200; the
  wings' minimum is 0.7-2.6, so their suction peaks and the slots' trailing
  flow are in the buffer layer, where wall functions are least sure: the
  wings' numbers are the model's weakest, and prism layers the next
  round's first refinement.
- **Meshes**: snappyHexMesh on a 160 mm block mesh, boxes stepping down
  to the car. COARSE: the wings' and the diffuser's skins 10 mm, their
  curvature and edges 5 mm, the floor's 36 mm gap 10 mm, the body and the
  wheels 20 / 10 mm, the chassis 40 / 20 mm: ~0.8 M cells in the half.
  FINE: one level more on the wings, the floor, the diffuser, the gap
  under the floor and the diffuser's wake (5 / 2.5 mm, the gap 5 mm),
  the rest as COARSE: ~2.5 M. The FINE pair is the mesh check of the
  decision's difference (`case.py` `SURF`, `BOXES`, `MESH_DELTA`).
- **What it does not model**: flow through the radiator (it is a solid
  block in the sidepod), the rear bay's internal flow only as resolved as
  10-20 mm cells allow, the car's own driver (the export took `Car`, not
  `Car with driver`: a helmet and torso stand in), no yaw or roll, no
  pitch or heave with speed (the static ride height), steady RANS.

## Results (2026-12, the car as built)

The whole car (the half doubled), 20 m/s, air 1.2 kg/m^3 (q 240 Pa);
`aero_cfd.json` holds every row. FINE is the reference mesh; COARSE
gave the angle variant and the speed check.

| case | mesh (half) | ClA m^2 | CdA m^2 | L/D | front share |
|---|---|---|---|---|---|
| **diffuser 12 deg (built)** | FINE 2.59 M | **1.761** | **1.220** | 1.44 | **33.8 %** |
| no diffuser (floor ends at the rear plane) | FINE 2.41 M | 1.668 | 1.197 | 1.39 | 36.1 % |
| diffuser 12 deg | COARSE 0.82 M | 1.763 | 1.167 | 1.51 | 39.7 % |
| no diffuser | COARSE 0.77 M | 1.704 | 1.145 | 1.49 | 41.3 % |
| diffuser 8 deg | COARSE 0.82 M | 1.762 | 1.170 | 1.51 | 39.3 % |
| diffuser 12 deg, 12 m/s | COARSE 0.82 M | 1.750 | 1.162 | 1.51 | 39.9 % |

Each component, FINE, the built car (ClA / CdA m^2; its downforce and drag
at 20 m/s):

| patch | ClA | CdA | downforce N | drag N |
|---|---|---|---|---|
| front wing | 0.825 | 0.112 | 198 | 27 |
| rear wing (with its stays) | 1.152 | 0.389 | 277 | 93 |
| floor | 0.164 | 0.003 | 39 | 1 |
| diffuser (ramp, fences) | 0.013 | 0.007 | 3 | 2 |
| body (nose, sidepods, panels) | -0.163 | 0.143 | -39 | 34 |
| front wheels | -0.098 | 0.089 | -24 | 21 |
| rear wheels | -0.086 | 0.088 | -21 | 21 |
| suspension | 0.003 | 0.061 | 1 | 15 |
| chassis (frame, rear bay, cockpit) | -0.025 | 0.355 | -6 | 85 |
| driver | -0.024 | -0.026 | -6 | -6 |

- **Convergence**: 1000 iterations a case; the last 200 iterations' mean
  ClA moves at most 0.018 m^2 (about 1 %) from the 200 before it, CdA
  0.012; initial residuals at the end 6e-3 to 1e-2 (p), 3e-4 to 3e-3 (U,
  k), 4e-5 to 9e-5 (omega). checkMesh fails only its skewness count
  (5-50 faces of 0.8-2.6 M).
- **Mesh**: the total ClA is the same on both meshes (1.761 / 1.763) but
  it moves between parts: FINE puts 11 % more on the rear wing and 30 %
  less on the floor, so the front share falls from 39.7 to 33.8 %, and
  CdA rises 4.5 %. The FINE numbers are the reference; the balance is
  the number the mesh moves most.
- **Speed**: 12 m/s (the skidpad's) against 20: ClA 0.7 % lower, the same
  balance: one coefficient serves the lap.
- **The diffuser** adds 0.093 m^2 ClA (FINE; 0.059 COARSE) for 0.023 m^2
  CdA and 0.78 kg of layup: L/D 4 at the margin, against the rear wing's 3.
  Most of it is not on the ramp (3 N) but on the floor ahead of it (39 N
  against 24 without) and the rear wing (+10 N): the ramp pulls the
  floor's flow. Its angle hardly matters (8 deg: the same ClA, COARSE).
- **Against the hand estimate** (stage_aero.hand_estimate, at 25 m/s): the
  front wing 309 N against 370 (0.84), the rear wing 432 against 543
  (0.80); the body, the wheels, the chassis and the driver lift 148 N and
  the floor and diffuser add 66.

The decision these feed (keep the diffuser; the balance) is in the car's
README, [Aero (CFD)](../README.md#aero-cfd).
