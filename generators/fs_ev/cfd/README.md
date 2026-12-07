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
tools/nix-run "python3 generators/fs_ev/cfd/geometry.py --port $port"   # every VARIANTS entry; --variants a,b for some
tools/headless-preview.sh --stop $port
# a case is <mesh>_<variant>_<speed>: c COARSE, u UNDER, f FINE
CASES="c_built_20 f_built_20" systemd-run --user --scope -p MemoryMax=8G generators/fs_ev/cfd/all.sh
tools/nix-run "python3 generators/fs_ev/cfd/post.py --commit --ref-mesh fine --built m2 <cases>"
# (a round's built car gets a variant name of its own, b3 / m2, so the
# cases of the rounds before stay; a finished case renamed is a link in
# runs/, and post.py reads the variant from the case's name)
for c in f_diff12_20 f_flat_20; do
  generators/fs_ev/cfd/of.sh pvbatch --force-offscreen-rendering \
    generators/fs_ev/cfd/render.py scratch/fs_ev/cfd/runs/$c scratch/fs_ev/cfd/png/$c
done
```

| file | what it does |
|---|---|
| `of.sh` | runs one command in OpenFOAM's environment (mpirun, pvbatch with it) without a nix-shell: it applies the two lines nixpkgs' wrapper of each OpenFOAM binary runs |
| `objmesh.py` | reads the app's OBJ export into named bodies; writes ASCII STL in metres |
| `geometry.py` | exports the assembled car (`export_visual`, OBJ), sorts its bodies into patches by occurrence name, builds each variant's undertray (`fs_bodywork.undertray`'s cfg) and wings (`fs_aero` element lists) in the app, adds the driver, keeps the left half: `scratch/fs_ev/cfd/geom/<variant>/` (`VARIANTS`) |
| `case.py` | writes a case (blockMesh, snappyHexMesh, simpleFoam, the fields, a `forces` function object per patch) and runs it |
| `all.sh` | the cases `CASES` names, one after another |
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
  UNDER: COARSE with FINE's levels under the car only (the floor, the
  diffuser, the gap under the floor, the diffuser's wake): ~1.5 M, the
  underbody's variants compared where they act (COARSE leaves 3-4 cells in
  the 36 mm gap and ranked them wrongly).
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

## Results (2026-12, round 3: the bulkhead raised, the balance)

`aero_cfd.json`'s `built` is now `m2`: the car with the front bulkhead
raised (its bottom at z 125) and the front wing's main element continuous
under the AIP, its flap at 28 deg, the rear flaps at 25 / 45. `r2` is
round 2's car (the split front wing, case `f_built_20`, linked as
`f_r2_20`: `post.py` names a case's variant by its case name), `diff12`
round 1's. The geometry was exported from that round's car
(`scratch/fs_ev/cfd/round3/car.lob`, variant `b3`); the wing variants are
`geometry.py` `_balance_variants`. The decisions are in the car's README,
[Aero (CFD)](../README.md#aero-cfd) "Round 3".

| case | mesh (half) | ClA m^2 | CdA m^2 | front share |
|---|---|---|---|---|
| **built (m2): front flap 28 deg, rear flaps 25 / 45** | FINE 2.59 M | **1.757** | **1.197** | **48.7 %** |
| m2 | COARSE 0.82 M | 1.758 | 1.154 | 51.0 % |
| m4: front flap 25 deg, rear 25 / 45 | COARSE 0.82 M | 1.592 | 1.153 | 46.7 % |
| b3: round 2's angles (flap 34, rear 22 / 42) | COARSE 0.83 M | 1.705 | 1.101 | 69.5 % |
| k1: flap 40, rear main 3 deg | COARSE 0.82 M | 1.706 | 1.076 | 85.1 % |

- **The continuous wing under the raised bulkhead** makes 290 N at round
  2's angles (COARSE), against round 1's 204 on the low bulkhead with the
  tested IA in front of it and round 2's 100 split: the main element's
  centre section in ground effect, the AIP and the IA now above it.
- **COARSE against FINE**: the front share reads 2.3 points lower on
  FINE for m2 (5.9 for round 1's car); the rear wing 7 % more, the floor
  21 % less. FINE took 58 min (8 ranks, 1000 iterations), COARSE 24.
- A front flap at 22 deg did not build (the app refused the wing's
  fuse); k2-k4 were stopped once b3 showed the front was too strong.

## Results (2026-12, round 2: the underbody, the standard IA, the balance)

Round 2's car is `aero_cfd.json`'s `r2` (FINE, 20 m/s); its `diff12` is
round 1's car (the continuous front wing); the COARSE and UNDER cases are
its `checks`. The decisions are in the car's README,
[Aero (CFD)](../README.md#aero-cfd) "Round 2".

| case | mesh (half) | ClA m^2 | CdA m^2 | front share |
|---|---|---|---|---|
| **built: front wing split 225 mm either side, main 5 deg, flap 225 at 34; rear flaps 22 / 42** | FINE 2.52 M | **1.288** | **1.100** | **21.4 %** |
| round 1 (continuous front wing, rear 25 / 45) | FINE 2.59 M | 1.761 | 1.220 | 33.8 % |
| split, round 1's flaps | COARSE 0.80 M | 1.272 | 1.092 | 12.5 % |
| split, main 5, flap 225 at 34; rear 22 / 38 (flap 2 155) | COARSE 0.80 M | 1.243 | 1.040 | 26.7 % |
| split, three elements, inner endplates | COARSE 0.85 M | 1.254 | 1.083 | 11.5 % |
| split, main 5, flap 225 at 34, inner endplates | COARSE 0.83 M | 1.266 | 1.076 | 8.4 % |
| round 1's car, its ramp | UNDER 1.44 M | 1.812 | 1.214 | 36.9 % |
| round 1's car, walled tunnels from x 1200 | UNDER 1.61 M | 1.657 | 1.145 | (the rear wing unsteady: 11 % drift) |
| round 1's car, walled tunnels from x 1140, 6 deg kick | UNDER 1.64 M | 1.833 | 1.204 | 36.9 % |

- **The front wing's centre section was half of it.** Split clear of the
  AIP in front view (T 3.19.4), the front wing makes 100-119 N at 20 m/s
  against 198-204 continuous, on both meshes; inner endplates on the
  halves cost more (they wall off the flow under the nose). The flatter
  flap and the steeper main win 19 N back.
- **The underbody**: on UNDER the walled tunnels add 6-10 N of floor and
  diffuser load (49 -> 55-59 N) and the best of them 0.021 m^2 of ClA
  for -0.010 of CdA and 0.87 kg of layup: +0.6 points, inside the CFD's
  spread; COARSE ranked them the other way round (3-4 cells in the 36 mm
  gap). The ramp stays.
- **Convergence**: the built FINE case's last 200 iterations move ClA
  0.1 % from the 200 before.
