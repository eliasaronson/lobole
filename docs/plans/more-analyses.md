# More analyses: harmonic response, transient heat, and what follows

## Problem

A study is `static`, `modal`, `buckling`, `thermal` or `topology`
([the model](../simulation/README.md#the-model)). That answers "how stiff,
how strong, how hot in the end, where does it ring", and leaves three
questions the projects ask with nothing to answer them:

- **What a bracket does at an engine order.** An engine's mounts shake at
  its firing order across its speed range, and an FS car's
  hub-motor/planetary corner turns from zero to its top speed. A modal study gives the
  frequencies and effective masses
  ([free-free modes](../simulation/README.md#free-free-modes)), but not
  the amplitude, the stress at resonance, or whether a mode outside the
  band still amplifies. A first frequency cannot even be a requirement:
  `study_result` has no frequency quantity
  ([measures](../requirements/README.md#measures)).
- **How hot a part gets in the time it runs.** A thermal study is steady
  ([the thermal study](../simulation/README.md#the-thermal-study)). A
  printed gearbox beside a motor that runs for ten minutes, a motor mount
  through an endurance stint, an accumulator bracket, a brake-side upright:
  steady state is a bound far past what the duty reaches, and the question
  is *when* PLA reaches 55 °C, if ever. Transient heat is in
  [not done](../simulation/README.md#not-done), and the material library
  holds no specific heat ([material data](../simulation/README.md#material-data)).
- **Random vibration, rotors, and members that do not fuse.** A spec given
  as an acceleration PSD; a rotor or carrier loaded the same in every
  sector, which nothing can load because there is no spin load; a bonded
  neighbour that must be meshed at its own size or sits a glue line away.

What exists to build on: in-house modal (`SolveModal`, shift-invert
Lanczos, consistent mass, effective mass by the base-excitation definition)
and steady heat (`fem::SolveHeat`, `K_T`, films, sources) on the same tet10
mesh; CalculiX as the cross-check of buckling and heat and the only solver
of contact and plasticity ([CalculiX](../simulation/README.md#calculix)).
A **solid's** modal study is not given to CalculiX at all
([the solver choice](../simulation/README.md#the-solver-choice)): only a
shell's is, so `modal_beam` and `fv32` have no second answer. An assembly
study's bonded group is already one conforming mesh fused with a fuzzy
boolean ([assembly studies](../simulation/README.md#assembly-studies)),
which ties touching members more exactly than a `*TIE` would.

The house pattern stays: the answer is in-house, on the code a static or
heat result already goes through, and CalculiX solves the same study as a
second answer held to our matrices. Every analysis below is a few hundred
lines on top of solves that are already verified, not a new solver.

## v1

### 0. A solid's modes on CalculiX

The prerequisite of every dynamic cross-check. `fem::ModesOnCalculix`
writes the static deck's mesh, materials and holds with `*DENSITY` and one
`*FREQUENCY` step, reads frequencies and effective masses from the `.dat`
and U per mode, and holds each mode to our K and M (`‖K φ − λ M φ‖ / ‖λ M
φ‖` plus the seven-digit floor, as [reading the answer
back](../simulation/README.md#reading-the-answer-back) does for U). A
free-free study stays in-house (ccx's rigid modes are not ours to label).
`modal_beam` and `fv32` become `"calculix": true`.

### 1. Harmonic response (`type: harmonic`)

A supported study under a load that varies as `cos ω t` over a band, solved
by **modal superposition on the in-house modes** with a static correction
for the modes left out, so the answer at 0 Hz *is* the static answer.

Study parameters (`set_study`, each refused off a harmonic study):

- `band`: exactly one of `{f_min_hz, f_max_hz}` or `{speed_rpm: [lo, hi],
  orders: [...]}` (an engine's or a motor's: each order × rpm / 60, the
  union of the bands). Both, or neither, is refused.
- `damping_ratio` (modal, ζ, the same for every mode). **No default**: it
  is not derivable from the part, so it is refused without one, and the
  refusal quotes a published range with its source, as a film coefficient's
  quotes Incropera ([the thermal study](../simulation/README.md#the-thermal-study)).
- `points` (frequencies across the band, log-spaced) is derived from the
  band and the modes in it: a cluster of points about every natural
  frequency inside it, so a peak is never sampled past its half-power width.
- Modes: found up to twice `f_max_hz` (the count is derived, never typed),
  under the memory refusal `SolveModal` already makes.

Excitation, exactly one kind per study:

- **Base motion** (`base: {direction, acceleration_m_s2 | displacement_mm}`):
  every held support moves together; the load is `−M r a`, r the unit
  translation. A displacement amplitude is `ω² d` at each frequency.
  Refused with supports that do not all move together (a pin, a contact, a
  roller's free direction along r).
- **Loads** (`loads`: the study's force, pressure, torque, remote and
  bearing loads as amplitudes, in phase): the nodal forces of
  `fem::NodalForces`, as a static study takes them.

The response is `u(ω) = Σ φ_i (φ_iᵀ F) / (ω_i² − ω² + 2 i ζ ω_i ω) +
(K⁻¹ F − Σ φ_i φ_iᵀ F / ω_i²)`, the second term one static solve on the
factor the modal solve already holds. Code:
`src/core/fem/FemHarmonic.{h,cpp}`.

**Refused** (`fem::HarmonicRefusal`, by `set_study`, the panel, the reader
and the run, naming what is accepted): a free-free, topology, beam, shell or
nonlinear study; a contact or a plastic material (not linear); a symmetry
cut (only the symmetric modes would be found); load cases (one excitation);
gravity or a thermal load (a mean state the amplitude does not add to); a
body with no density; a band below 0 or empty.

**Results** (`StudyBodyResult::Harmonic`, saved, a format change: `vNEXT`,
[pending changes](../versioning/format.md#pending-changes)):

- **The curve**: per frequency, the peak displacement amplitude, the peak
  von Mises amplitude, and each `watch` point's (`watch: [{at_mm}]`, read
  as `sample_study` reads). Von Mises of a complex stress is its largest
  over the phase, which has a closed form (the quadratic in `cos`, `sin`
  of the phase), not a sample.
- **The fields at each peak**: the amplitude of displacement and stress at
  every resonance inside the band, and at the band's worst frequency;
  `set_result_display {frequency_hz}` picks one, which must be a stored
  one (another is refused, naming them).
- **Per mode**: frequency, in or out of the band, its share of the peak.
  `factor_of_safety` is yield over the peak amplitude and says it is an
  amplitude, not fatigue (fatigue is [not done](../simulation/README.md#not-done)).
- **The panel** draws the curve (`ImGui::PlotLines`, as topology's
  compliance history is drawn in `StudyPanel.cpp`), the band shaded and
  each natural frequency marked; clicking a peak shows its field.

Requirements gain `first_frequency` (Hz, a modal study's lowest elastic
mode) and `response_stress` (MPa, a harmonic study's peak amplitude).

**On CalculiX**: the frequency step of step 0, then `*STEADY STATE
DYNAMICS` over the same frequencies with `*MODAL DAMPING`, the base as
`*BASE MOTION, TYPE=ACCELERATION` with an `*AMPLITUDE`, or the loads as
`*CLOAD`. Its U (real and imaginary) at each frequency is compared with
the in-house modal sum **without** the static correction (ccx's has none),
and reported as `in_house_agreement`; its modes are held to K and M as in
step 0.

### 2. Transient heat (`type: thermal` with `time`)

A thermal study gains `time: {duration_s, initial_c}`; without it the
study is steady, as now. `C Ṫ + K_T T = Q(t)`, C the tet10 consistent
capacity `∫ ρ c_p N Nᵀ dV` at the four Gauss points, integrated by
Crank–Nicolson after two backward-Euler start steps (which damp the jump a
step load puts in at t = 0). Code: `src/core/fem/FemThermal.{h,cpp}`
(`fem::SolveHeatTransient`), one factor of `C/Δt + K_T/2` for the run.

- **The step is derived**, never typed: from the duration and the mesh's
  diffusion time, then halved until the peak temperature rise and the time
  it reaches its limit each change under 1 % (the settle rule of [a peak
  that has settled](../simulation/README.md#a-peak-that-has-settled),
  on time instead of space). A run that does not settle in the steps the
  memory allows says so.
- **Loads in time**: each heat load (`heat_flux`, `heat_generation`, a
  `temperature`) takes an optional `schedule: [[t_s, factor], ...]`,
  piecewise linear, held after its last point: a motor's duty, an
  endurance stint's power trace. A schedule on a steady study, or one not
  starting at 0, is refused.
- **Material**: `CADMaterials::MaterialProperties` and `fem::Material` gain
  `specificHeatJkgK`, each cited beside it in `src/cad/CADMaterials.cpp`:
  steel's from EN 1993-1-2 §3.4.1.2, 6061/6082 from EN 1999-1-2 §3.3.1.2
  (both at 20 °C, the clauses the conductivities already cite), the
  plastics from their makers' sheets where one states it. A transient study
  on a body whose material has none, or no density, is refused by name,
  listing the materials that have it (`ThermalMaterialRefusal` grows a
  `needSpecificHeat`).
- **Refused besides**: `thermal_load {from_study}` naming a transient
  study (a stress at a time follows, below); a symmetry cut keeps working
  as the steady one does; `initial_c` below −273.15.

**Results**: per body, the history (peak, lowest and each `watch` point's
temperature at every step), the field at output times (a derived count
across the duration, `set_result_display {time_s}` picks a stored one),
`time_to_limit_s` (when the body's hottest node first reaches its
material's `serviceMaxC`; absent when it never does in the duration), and
the energy balance over the run: heat in less heat out equals the stored
`∫ ρ c_p (T − T₀) dV`, held to 1e-6 of the throughput as the steady balance
is ([what a thermal result says](../simulation/README.md#what-a-thermal-result-says)).
Requirements gain `time_to_limit` (s, `at_least`). The panel draws the
history curve and the time slider.

**On CalculiX**: `*HEAT TRANSFER, DIRECT` with our fixed increment and
duration, `*SPECIFIC HEAT`, `*INITIAL CONDITIONS, TYPE=TEMPERATURE`, each
schedule an `*AMPLITUDE`, NT printed every increment; compared at every
output time with the in-house history at the same increment, and its final
energy balance held as the steady deck's is
([on CalculiX](../simulation/README.md#on-calculix)).

## Follow-up, in this order

3. **Random vibration** on the harmonic transfer functions: `psd:
   [[f_hz, g2_per_hz], ...]` (log–log interpolated) along a base direction;
   the RMS of displacement and of each stress component, von Mises RMS by
   Segalman's method, a 3σ peak. ccx's `*RANDOM RESPONSE` as the cross-check.
   Reference: the cantilever below under a flat PSD against Miles' equation
   with its participation factor.
4. **A spin load, then cyclic symmetry.** `spin: {speed_rpm, axis}` as a
   body load `ρ ω² r` at the Gauss points (ccx `*DLOAD, CENTRIF`),
   reference: a rotating annular disc's bore hoop stress (Timoshenko and
   Goodier). Then `geometry.cyclic {axis, sectors}` beside [the symmetry
   cut](../simulation/README.md#the-symmetry-cut): one sector kept, its two
   cut faces tied by the rotation (each slave node to the master face's
   triangle it projects into, as `fem::Tie` equations, written to ccx as
   the chains [the deck](../simulation/README.md#the-deck) already writes),
   refused when the body is not N-fold symmetric to half a percent, and a
   load accepted only if it is `per_sector: true` by the caller's word or
   is the spin, a pressure or a thermal load on whole revolved faces. A
   tooth force picked on one tooth is one tooth's, never copied round.
   Cyclic modes by nodal diameter (`*CYCLIC SYMMETRY MODEL`) after that.
5. **A tied member of an assembly study** that is meshed apart, at its own
   size, and joined across a gap up to `tie_gap_mm` by the same
   non-matching-face equations as the cyclic tie. It closes what bonding
   cannot: a member meshed through its interior at its own size (bonding
   applies a member's size to its faces only) and a glue line. Touching
   members stay bonded: the fused mesh is the better tie.
6. **A thermal stress at a time** (`thermal_load {from_study, at_s}`), and
   transient heat on an assembly once steady heat is.

## Files

- `src/core/fem/FemStudy.{h,cpp}`: `AnalysisType::Harmonic`, the harmonic
  and time parameters, the refusals, `ReferenceProcedureOf`.
- `src/core/fem/FemHarmonic.{h,cpp}` (new); `FemThermal.{h,cpp}`;
  `FemSolver.{h,cpp}` (the factor `SolveModal` keeps for the static
  correction; `Material::specificHeatJkgK`).
- `src/core/fem/Calculix.{h,cpp}`: the frequency, steady-state-dynamics and
  transient heat decks and their readers.
- `src/cad/CADMaterials.cpp`: specific heats, cited.
- `src/core/io/SerializeStudies.cpp`, `FemInputKey.cpp` (the input hash
  takes the new parameters only on the studies that have them, so every
  existing result keeps its hash), a `vNEXT` golden.
- `src/remote/RemoteSimulation.cpp` (`set_study`, `add_load`'s `schedule`,
  `study_results`, `set_result_display`, and their `MethodDoc` rows with
  unit suffixes), `src/remote/results/SimulationResults.h`,
  `src/core/Requirements.cpp`.
- `src/ui/StudyPanel.cpp`, `SimulationView.cpp`: the curve, the
  frequency and time pickers, the empty-until-typed damping field
  ([defaults and refusals](../ui/tool-sessions.md#defaults-and-refusals)).
- `src/core/fem/FemReferenceCases.h`: `harmonic tet10`, `transient thermal
  tet10`; `modal tet10` gains its CalculiX column.
- `docs/simulation/README.md` (a section each, the RPC rows, not done),
  `docs/requirements/README.md`, `docs/simulation/reference-cases.md`
  (regenerated).

## Verification

Each through the real pipeline (RPC, Netgen mesh, supports), as `case.py` in
`tests/fem_reference/`, run by `tools/ctest -C fem_reference -L
fem_reference` ([reference cases](../simulation/README.md#reference-cases)):

- **`harmonic_beam`**: `modal_beam`'s steel cantilever (100 × 10 × 10,
  clamped) under base acceleration across its first mode, ζ = 0.02. The
  peak's dynamic amplification `|w_tip,rel| ω_peak² / a` against `Γ₁ φ₁(L)
  / 2ζ = 1.566 / 0.04 = 39.15`, Γ₁φ₁(L) from the clamped-free mode shape
  of Blevins (*Formulas for Natural Frequency and Mode Shape*, ch. 8), read
  at the study's own peak so the beam theory's frequency error does not
  enter it; the peak's frequency against `modal_beam`'s closed form; and
  the lowest point's tip against the cantilever under its own weight scaled
  to `a`, `ρ A a L⁴ / 8 E I` (which only the static correction makes
  right). CalculiX: true.
- **`heat_lumped`**: a 10 mm 6061 cube from 100 °C in 20 °C air at
  25 W/(m²·K) (Biot 2e-4): T at t = τ against `T∞ + (T₀ − T∞)/e`, τ = ρ c V
  / h A (Incropera, *Fundamentals of Heat and Mass Transfer*, §5.2).
- **`heat_slab`**: a steel bar, one end stepped to 100 °C, the rest
  insulated: the far end at two Fourier numbers against the plane wall's
  series solution (Carslaw and Jaeger, *Conduction of Heat in Solids*,
  §3.3). CalculiX: true on both.

In-house tests (`tests/test_fem_harmonic.cpp` `[harmonic]`,
`test_fem_thermal.cpp` `[thermal]`, `test_fem_calculix.cpp`), each on the
outcome: a harmonic study's response at its lowest point equals a static
study of the same loads to 1e-6; the base-motion reactions at resonance
balance the inertia of the moving mass; a transient run held long equals
the steady study of the same loads; a run's stored heat equals its net
inflow; a mode or a heat deck 0.1 % off in stiffness, mass, conductivity or
capacity refused by the CalculiX check; every refusal above, by name. A
GUI test (`sim/harmonic_curve_and_peak_field`) adds a harmonic study in the
panel, refuses Run until a damping ratio is typed, and shows a peak's field
from the curve.
