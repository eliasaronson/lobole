# Verification corpora: accepted results, the NAFEMS set, the NIST STEP files

## Problem

Three suites check the app against answers from outside it, and each
misses something.

- **A FEM answer can drift with nothing failing.** The reference cases
  (docs/simulation/README.md#reference-cases, `-C fem_reference`) hold each
  quantity to its published value within a physics tolerance of 0.5-8 %.
  A change that moves LE1's 92.769 MPa to 93.5 passes. The only other
  check is `--check-page`, which compares the committed page with the
  run's page. The page prints `%.5g`, so that check misses a move under
  about 1e-5 and fails when a value of the same size crosses a rounding
  boundary. It also does not compare the CalculiX column when ccx is
  missing, and it never says the mesh changed. The kernel cases
  (docs/modeling/README.md#kernel-cases) have the same gap. A hull's
  `[min, max]` range, or a volume stated to three digits, passes any value
  inside it, and `status.json` records only `pass`.
- **The NAFEMS linear-elastic set is two cases long.** We run LE1 and
  FV32. The page's *Left out* gives LE10 up because "a support holds a
  face", but supports have taken `region` since v183
  (docs/simulation/README.md#loads-on-part-of-a-face). LE11 needs a
  temperature that varies with position, and no thermal load states one
  (docs/simulation/README.md#the-thermal-load-on-a-static-study). LE2, LE3,
  LE5 and LE6 are shell problems, and shell studies, point forces on shells
  and simply supported shell edges all exist
  (docs/simulation/README.md#shell-studies,
  docs/simulation/README.md#a-force-at-a-point). LE7 is axisymmetric, and
  a quarter solid of revolution on symmetry rollers states it exactly.
- **The NIST STEP corpus is an audit, not a test.**
  `tools/step-bakeoff.py` already pins NIST's 33 MBE PMI files
  (`tools/step-bakeoff-manifests/nist-pmi.json`), fetches them into
  `~/.cache/lobole/step-bakeoff/` and prints a row per file
  (docs/interchange/README.md#the-step-bake-off). It always exits 0.
  Nothing runs it on a schedule and nothing reads what it found. It checks
  only the volume, though seven of the files also state their surface
  area and centroid. The export-and-reimport round trip
  (docs/interchange/README.md#step-round-trip) has run only on our own
  three parts.

## Shape of the fix

### 1. Accepted results, and drift beyond numeric noise

**FEM reference cases.** Each case directory gets `accepted.json` beside
`expected.json`. It holds the last accepted run of each solver:

- every quantity's value at full precision;
- the mesh it was solved on (nodes and elements, read from the run's
  `study_results` by `common.solve`);
- the linear solver path the result names (`SimplicialLDLT`, CPU PCG,
  GPU: docs/simulation/README.md#the-solver);
- ccx's version, for the CalculiX run.

`fem_reference.py run` compares the run with `accepted.json` after it has
judged the run against the reference. Drift fails the run even when the
value is inside the physics tolerance, and the failure names the
quantity, the accepted and new values and the relative move. When the
mesh counts moved too, the failure says the mesher is the cause. Known
failures are frozen as well. Only the same solver is compared with
itself, so the drift band follows that solver's resolution:

| path | band (relative) | why |
|---|---|---|
| direct factor (LDLT, the modal and buckling eigensolvers on it) | 1e-7 | summation order only |
| iterative (CPU PCG to 1e-8, GPU to 1e-7) | 1e-5 | the stopping residual, carried through K's conditioning into a stress |
| CalculiX | 2e-5 | ccx prints its `.dat`/`.frd` to six or seven digits |

The following runs fail and name what to do:

- a run on another solver path than the accepted one;
- a CalculiX run on another ccx version than the accepted one.

Both cases say "bless after this change". When ccx is missing, the
CalculiX column is reported as not compared, as the page check does
today. A quantity that measures wider than its band states its own
`drift` and `drift_reason` in `expected.json`, and `check` refuses one
without a reason. Before any band is widened, the nondeterminism behind it
is investigated. `check` also refuses a case without `accepted.json`.

**Bless.** `tools/fem_reference.py bless [--case ID ...]` runs the cases
and prints old → new for every quantity that moved. It then writes their
`accepted.json` and, on a full run, the page. It refuses while any
quantity misses its physics tolerance and while a known failure has
changed state, because a miss is never accepted. The commit that blesses
says in its message why the numbers moved. `--check-page` stays and keeps
the page in step.

**Kernel cases.** `tools/kernel_cases.py bless` already writes
`status.json`. It will also write `tests/kernel_cases/accepted.json`, one
sorted line per `pass` case, with the measured `body_count`, `volume_mm3`,
`area_mm2`, the graded whole `faces` and, where the case states one,
`center_of_mass`. A passing case that moves more than 1e-9 relative
(1e-6 mm for a coordinate) fails as `drift`. That floor is the one the
grading already never goes below. The cases run single-threaded through
the same integrator, so they must reproduce to it. If a case does not, it
is investigated rather than given a band. The ladder runs this check in
the headless suite (`kernel_cases_ladder`) at no extra cost. The whole
corpus runs it under `-C kernel_cases`.

**A planted drift.** `fem_reference.py check --self-test` and
`kernel_cases_smoke.py --self-test` each judge a recorded run with one
quantity moved by twice its band and inside its tolerance. They fail
unless that run is reported as drift. Neither needs an app; both run in
seconds and belong in the headless suite.

### 2. The NAFEMS linear-elastic cases we can express

Each case is a directory of `tests/fem_reference/` with `case.py` and
`expected.json`, as LE1 is. The source is the one LE1 and FV32 cite:
NAFEMS, *The Standard NAFEMS Benchmarks*, TNSB Rev. 3 (1990). The
problems are restated in NAFEMS's *Background to Benchmarks* (1993). Both
are NAFEMS publications (https://www.nafems.org/publications/) and are
not fetched by any script. The targets below are the values solver
verification manuals reproduce. **Each one is checked against the TNSB
text before it goes into `expected.json`**, and so are the geometry, the
constants and the support set. Each case states its constants as the
study's own material
(docs/simulation/README.md#a-study-states-its-own-material) and reads its
target with `sample_study`. Every case runs `"calculix": true` unless it
gives a reason.

| case | model here | target | procedure |
|---|---|---|---|
| `le2` cylindrical shell patch test | shells of the 30 degree panel, the pressure load case, the edges held as TNSB holds them | sigma tangential at E, outer surface: 60.0 MPa | static shell |
| `le3` hemisphere with point loads | `shell_hemisphere`'s builder at TNSB's geometry and loads (R 10 m, t 0.04 m, E 68.25 GPa, nu 0.3, 2 kN in-plane at A and B) | u_x at A: 0.185 m | static shell |
| `le5` Z-section cantilever | shells of the web and flanges. The end torque is TNSB's two flange shears, put in as forces at points along each flange's end edge (docs/simulation/README.md#a-force-at-a-point). A is 2.5 m away, where Saint-Venant's principle makes the spread immaterial | sigma_xx at A, mid-surface: -108 MPa | static shell |
| `le6` skew plate under pressure | shells, 30 degree skew, simply supported as `shell_plate` is | max principal at E, bottom surface: 0.802 MPa | static shell |
| `le7` axisymmetric cylinder/sphere under pressure | a quarter of the body of revolution as tet10, rollers on the two cut planes (docs/simulation/README.md#rollers-held-directions-and-cylindrical-supports) | sigma_zz at D, outer surface: 25.86 MPa (confirm) | static tet10 |
| `le10` thick plate under pressure | LE1's quarter ellipse 600 mm thick. The outer face is held in x and y. The line support at its mid-plane is a support with `region` `{normal: z, from_mm, to_mm}` one element row wide, holding z. The `reason` covers the band's width against D's distance from it | sigma_yy at D, top surface: -5.38 MPa | static tet10 |
| `le11` solid cylinder, taper and sphere, temperature load | the quarter body as tet10 under the field below | sigma_zz at A: -105 MPa | static tet10 |

LE6 is a thin-plate element test that other suites carry as a known
failure. If it misses here, it becomes a `known_failure` with its cause,
and its tolerance is not widened. LE10 and LE11 come off the page's *Left
out* list (`fem_reference.py`'s `LEFT_OUT`). The new ids join their
procedures in `src/core/fem/FemReferenceCases.h`, which updates
`verified_by` on every receipt.

**LE11's one new capability: a temperature field of position.**
`fem::ThermalLoad` gains `Kind::Field`:

- It is set through `set_study {thermal_load: {field_c, stress_free_c}}`.
- `field_c` is an expression the expression engine parses, with `x_mm`,
  `y_mm` and `z_mm` bound to each node's coordinates in the part's frame.
- It is evaluated at the nodes, and `fem::NodalTemperature` interpolates
  it as it interpolates a thermal study's field.
- On CalculiX it is the per-node `*TEMPERATURE` the `from_study` path
  already writes.

Refusals follow the house rules. These are refused, naming the name or the
node, before the study changes:

- an expression that does not parse;
- a name in it other than those three variables or a document variable;
- a non-finite value at a node.

LE11's field, T = sqrt(x^2 + y^2) + z in degrees C with x, y and z in
metres, is written in mm as `(sqrt(x_mm^2 + y_mm^2) + z_mm) / 1000`. The
study's definition saves the expression, so it is in the input hash. It is
a format change written `vNEXT`
(docs/versioning/format.md#a-bump-takes-its-number-when-it-lands), with a
golden `vNEXT-thermal-field.json`. It also needs a `describe` row whose
unit is named (degrees C from mm), for `rpc_units_gate`.

**Cost target.** The seven cases together add at most 4 minutes to
`-C fem_reference` on this machine, in-house and CalculiX, with no case
over 90 s. They carry the configuration's existing `slow` label.

### 3. The NIST STEP corpus as a configured suite, nightly

The files stay where they are. `fetch` downloads them from NIST's archive,
https://www.nist.gov/system/files/documents/noindex/2024/06/19/NIST-PMI-STEP-Files.zip
(the page is
https://www.nist.gov/ctl/smart-connected-systems-division/smart-connected-manufacturing-systems-group/mbe-pmi-0),
into `~/.cache/lobole/step-bakeoff/`. The archive and every file are
pinned by SHA-256, and nothing is committed. A run never downloads:
fetching is a separate step a person takes. This machine's cache already
holds the set.

**What the manifest pins.** Each file keeps its stated volume. The
surface area and the centroid are added for the files that state them
(their `geometric_validation_property` entries; about seven files). The
cubic-inch files are converted as their volumes already are. A stated
value is never one our reader measured.

**What each file is held to.** These rows live in
`tests/step_corpus/nist-pmi.json`, one sorted row per file, in the
kernel-case form `pass` / `known: <class> (<known-bugs entry>)`:

- It opens. Its body count and solids equal the accepted ones. Every body
  is valid and closed (`check_geometry`).
- The stated volume and area are met within 1e-5 relative, and the stated
  centroid within 1e-5 of the bounding box's diagonal. The other writer
  integrated its own B-rep at its own precision, so these limits sit just
  above the observed spread. A file that misses one is a `known` row with
  its cause. The tolerance is not widened.
- Accepted values: the measured volume, area, centroid, whole-face count
  and solids are frozen. A drift beyond 1e-9 relative fails, as for the
  kernel cases.
- **The round trip.** The file is exported with `export_step` and read
  back with `keep_origin` in a new project. The re-import must have the
  same bodies, solids and whole faces, its volume and area within 1e-6
  relative and its centroid within 1e-6 of the diagonal, and be valid.
  The tessellated file imports as a mesh body. It is graded on being
  closed and on its triangle count. If `export_step` refuses a mesh body,
  its round-trip column says so.

**The tool.** `tools/step-bakeoff.py` gains `check MANIFEST --shard K/N`
and `bless MANIFEST`. `check` runs the rows above, one fresh instance per
file as `run` does. It exits non-zero in the same cases as the kernel
cases:

- a `pass` row that no longer passes;
- a `known` row that passes, or fails with another class;
- drift;
- a file with no row.

`bless` writes the accepted values and the `pass` rows. It refuses while a
failing file has no row. The configuration runs without the deep check,
as the kernel cases and the action matrix do. `run`, the audit, keeps the
deep check. With the cache missing or incomplete, `check` exits 77 and
names the `fetch` command, so ctest reports a skip and not a pass.

**ctest.** `step_corpus_<k>` runs four shards by a stable hash of the
file name, as `kernel_cases_full_<k>` does. Each shard has `CONFIGURATIONS
step_corpus`, labels `step_corpus;slow`, `SKIP_RETURN_CODE 77` and a
timeout of 900 s:

    tools/ctest -C step_corpus -L step_corpus -j4

`step_corpus_selftest` goes in the headless suite and needs no app and no
files. It runs the grading on planted rows: a moved volume, a re-import
with a face lost, a stated centroid missed. It also checks that every
manifest file has a row. **Cost target:** under 4 minutes wall at `-j4`,
and under 12 CPU-minutes.

**When it runs.** `tools/nightly-suites.sh` runs the configuration after
its three suites and counts it in the line. A skip (the cache missing)
makes the night `incomplete`. The other configured suites stay as they
are (docs/ui/testing.md#every-suite-runs-nightly).
`tools/merge-branch.sh` runs it when a merge touches the STEP reader or
writer (`src/cad/CADKernel.cpp` and its import/export units), the
OpenCASCADE overlay or its patches, `tools/step-bakeoff.py` or
`tests/step_corpus/`, and `--release` always runs it
(docs/ui/testing.md#what-a-merge-runs).

## Files

- tools/fem_reference.py (compare, `bless`, `--self-test`, `LEFT_OUT`),
  tests/fem_reference/common.py (mesh counts and solver path),
  tests/fem_reference/*/accepted.json, the new
  tests/fem_reference/{le2,le3,le5,le6,le7,le10,le11}/,
  src/core/fem/FemReferenceCases.h, docs/simulation/reference-cases.md
  (generated).
- tools/kernel_cases.py and tests/kernel_cases_smoke.py (accepted values,
  drift), tests/kernel_cases/accepted.json.
- LE11's field: src/core/fem/FemStudy.h, FemThermal.cpp and FemSolver.cpp
  (`NodalTemperature`), Calculix.cpp, src/core/io/SerializeStudies.cpp,
  src/remote/RemoteSimulation.cpp (the `set_study` row),
  src/core/io/SerializationInternal.h (`kVersionPending`),
  tests/golden/vNEXT-thermal-field.json + `.expect.json`, a
  tests/test_fem_*.cpp case, tests/refused_calls_smoke.py.
- tools/step-bakeoff.py (`check`, `bless`), tools/step-bakeoff-manifests/nist-pmi.json
  (area, centroid), tests/step_corpus/nist-pmi.json, tests/CMakeLists.txt
  (the shards, the self-tests), tools/nightly-suites.sh,
  tools/merge-branch.sh.
- Docs when it lands: docs/simulation/README.md#reference-cases and
  #the-thermal-load-on-a-static-study, docs/modeling/README.md#kernel-cases,
  docs/interchange/README.md#the-step-bake-off,
  docs/ui/testing.md#every-suite-runs-nightly and #what-a-merge-runs,
  docs/versioning/format.md's pending table, and the suite table in
  CLAUDE.md (a `step_corpus` row).

## Verification

- `-C fem_reference` run twice in a row on main: no drift, so every band
  holds on this machine. Then one blessed run is committed, with every
  `accepted.json`.
- The planted-drift self-tests fail when their check is disabled and pass
  with it. A run with the study's E changed by 1e-4 for one case
  (`--case le1`, by hand) passes its physics tolerance and fails as drift,
  naming the quantity.
- Each new NAFEMS case meets its TNSB target within a tolerance whose
  written reason is the element and the mesh, in-house and on CalculiX, or
  is a `known_failure` with its cause. `fem_reference_planted` is run once
  to see which of the new cases a wrong Gauss weight fails. Those that it
  fails say `"planted": "fails"`.
- LE11's field: a unit test where a linear field `a + b·z_mm` on a free
  bar gives the closed-form free expansion and zero stress, and one where
  a uniform field equals `uniform_c`'s answer to 1e-12. The golden
  round-trips the expression. Each refusal changes nothing
  (`refused_calls_smoke`).
- `-C kernel_cases` twice: no drift. Then a bless that adds
  `accepted.json` and changes no `status.json` row.
- `-C step_corpus` with the cache present: every file has a row. The
  round trip holds on every B-rep file, or the row names why. A second run
  shows no drift. With the cache moved aside, every shard reports SKIP,
  and `nightly-suites.sh --status` shows `incomplete`.
- The costs above are read off the runs' own timings. A target that is
  missed is investigated, not raised.
