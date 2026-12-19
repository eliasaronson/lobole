# A part's load cases from a motion

## Problem

Most of the path from a mechanism to a part's stress is built.
`mate_reactions` answers what each mate carries at a pose, and with
`study` at every sample of a motion study's stored run, its `worst`
naming per mate the sample where the force is largest
(docs/assemblies/README.md#mate-reactions). A reaction case keeps a
request at one pose: where the assembly stands, or `motion_study` with a
`sample` (docs/assemblies/README.md#reaction-cases).
`load_cases_from_reactions` turns cases into a part study's load cases
(docs/simulation/README.md#a-load-from-a-reaction-case), a `mate_reaction`
requirement checks the largest over cases
(docs/requirements/README.md#mate-reactions), and a bolt group's share is
the statics' least-norm split over fastened mates (a plate on four bolts
in tests/test_mate_reactions.cpp) or a beam study's `spread` load
(docs/simulation/README.md#a-spread-load). Two things are missing:

- **The worst instant is a number typed in.** To load a part where its
  mechanism loads it hardest, the caller reads `worst` and types its
  sample into a case. The index is kept as it was: when a variable moves
  the linkage and the peak moves to another sample, the case still
  solves, the study and the requirement stay current, and both answer for
  an instant that is no longer the worst. That is a stale answer that
  does not say so. One instant per part is not enough either: a part's
  mates peak at different instants, and the largest moment is often not
  at the largest force.
- **A mechanism at speed carries no inertia.** A motion study is
  kinematic: a driver value per sample, no time. A case's only inertia is
  `acceleration_g`, one uniform acceleration of the whole assembly. A
  crank at 3000 rpm loads its rod and pins mostly through the parts'
  accelerations, which change around the turn, and nothing puts them in.
  `check_followers` already reads the same derivatives from neighbouring
  samples for a cam's follower at `speed_rpm`
  (docs/assemblies/relations.md#contact-forces), but only for that one
  DOF.

docs/plans/linkage-reactions.md moves the FS car's hand statics onto the
reaction cases that exist. It needs neither piece, because its cases are
tyre forces at a stated pose. This plan adds the two pieces to the app,
and that plan's cases can use them later without changing them.

## Shape of the fix

**1. A case at the run's worst instant.** A `ReactionCase` on a motion
study holds either `sample` or `worst: {mate, quantity}`. `quantity` uses
the `mate_reaction` requirement's words: `force`, `shear`, `axial`,
`moment`, `bending`, `torque`, `hold`. There is one parser, the one in
src/core/Requirements.cpp, and it refuses an unknown word naming those.
A worst case is solved at every solved sample of the study's current run,
and it stands at the sample where that mate's quantity is largest. The
first of equal samples wins. The solve answers which sample it chose
(`sample`, and the driver value in `driver_deg`/`driver_mm`), so
`list_reaction_cases`, `mate_reactions {case}` and the panel all show it.
The memo `ui::SolvedReactionCase` keys on content as it does now, so the
whole-run solve is paid once per edit. A run with an unsolved sample
refuses the case and names the sample, because the peak could be there.
A study load and a requirement read a worst case unchanged. The study's
reaction digest (`fem::SimReactionDigest`) and the requirement's input
hash already cover the wrench that was read. When a moved pickup moves
the peak, the wrench changes and both go stale. That is exactly the case
a fixed sample misses.

`reactions::WorstSample(prepared, run, mate, quantity)`
(src/core/MateReactions.{h,cpp}) computes this. `mate_reactions {study}`'s
`worst` comes from the same function, with `quantity` added to each row
(`force` by default, `quantities` for others).

**2. Inertia at a driver speed.** A request gains `speed_rpm` (a rotation
study's driver) or `speed_mm_s` (an offset study's): a steady driver
speed. It is meaningful only at a motion study's sample, so on a case
where the assembly stands it is refused, and so is the unit that is not
the study's. At each sample, every moving body's placement is
differentiated in the driver value from its neighbours in the run, using
the samples' own driver values (spacing need not be even): central
differences inside the run, one-sided three-point ones at its ends, and
wrapped across the ends of a study that spans a full turn. With q′ and q″
per unit of driver and the speed w:

- the centre of mass's acceleration is `a = c″ w²`;
- the body's angular velocity is `ω = ω_q w` and its angular acceleration
  `α = ω_q′ w²`, where `ω_q` is read off `R′ Rᵀ`;
- the load is `−m a` at the centre of mass plus the moment
  `−(I α + ω × I ω)`. `I` is the occurrence's inertia (`OccurrenceMass`),
  carried into its placement's axes once, in `Prepare`, and turned with
  the body at each sample.

These go into the `Problem` as loads beside gravity. The driver's mate
must be held: the inertial loads do work on it, and the existing refusal
of a free DOF under load names it. Its `held` is then the torque or force
that drives the mechanism at that speed. A sample whose neighbour is
unsolved, or was re-solved finer after a branch jump
(docs/assemblies/README.md#branch-jumps), is refused and named: a
difference across a jump is not an acceleration. Starting and stopping
(driver acceleration) are not modelled. The part study gets its
neighbours' wrenches, which include what the inertia does to them. The
part's own inertia is not a body load in the study, so its supports take
it, as they take its weight today. The case's answer lists each moving
body's `inertial_n`/`inertial_n_mm`, so that share can be seen.

**3. One call that makes the cases.** `add_worst_reaction_cases {assembly,
motion_study, occurrence, quantities?, name?, loads?, gravity?,
acceleration_g?, hold?, speed_rpm? | speed_mm_s?}` adds, for every mate
of the occurrence (the mates `load_cases_from_reactions` would load) and
each quantity (default `force` and `moment`), one worst case named
`<name>: <quantity> at <mate>`. Each holds the same request. Before
anything is added, every case is solved: a refusal adds none, and the
whole call is one undo step. The reply lists the cases with the sample
each chose and which of them share an instant. Cases at one instant are
all kept, because a later edit can move them apart.
`load_cases_from_reactions {study, assembly, cases}` then makes the load
cases as it does today. Each load case is one instant, so all the part's
interfaces in it come from one balanced pose.

The RPC goes in src/remote/RemoteReactions.cpp, with its `MethodDoc` row.
`speed_rpm`/`speed_mm_s` are added to the rows of `mate_reactions`,
`add_reaction_case` and `set_reaction_case`, and `worst` to the two case
rows. Units go in the keys (tests/rpc_units_gate.py).

## Format

`ReactionCase` gains `worst {mate, quantity}`, which excludes `sample`.
`reactions::Request` gains the speed, saved as `speed_rpm` or
`speed_mm_s`. The reader refuses both keys, and `sample` beside `worst`,
naming what it takes. The version goes to `vNEXT`: raise
`kVersionPending`, add the golden `tests/golden/assembly/vNEXT-reaction-case-worst.json`
with its `.expect.json`, and add a row in docs/versioning/format.md's
*Pending changes*
(docs/versioning/format.md#a-bump-takes-its-number-when-it-lands).

## Files

src/core/Occurrence.h (`ReactionCase`, `Request`),
src/core/MateReactions.{h,cpp} (`WorstSample`, the inertial loads,
inertia in `Prepared::PBody`), src/core/io/SerializeAssembly.cpp,
src/core/io/SerializationInternal.h, src/ui/ReactionActions.cpp (solving
over the run), src/remote/RemoteReactions.cpp,
src/remote/results/ReactionResults.h, the reaction-case row text in
src/ui/OccurrencePanel.cpp, python/lobole for the new keys and the RPC.

## Verification

- tests/test_mate_reactions.cpp:
  - A slider-crank at `speed_rpm`: the piston's force against
    `m r w² (cos θ + (r/l) cos 2θ)` and the crank's holding torque
    against the rate of change of kinetic energy, at every sample. A
    spinning disc on a revolute, balanced, carries no radial load, and
    off-centre by e it carries `m e w²` turning with it.
  - A worst case chooses the sample `mate_reactions {study}`'s `worst`
    names, per quantity. Moving the crank's radius variable moves the
    chosen sample.
  - The refusals: speed without a motion study, the wrong unit, an
    unheld driver, a neighbour across a branch jump, an unsolved sample,
    an unknown quantity, `sample` beside `worst`.
- tests/test_follower_check.cpp: on a cam and follower at `speed_rpm`,
  the contact relation's reaction equals `check_followers`' contact force
  at every sample. These are two ways of reading the same derivatives.
- The golden and the reader's refusals (tests/test_golden.cpp,
  `format_version_gate`).
- tests/reaction_loads_smoke.py, through the real pipeline: a slider-crank
  assembly whose rod is a part. `add_worst_reaction_cases` on the rod at
  a speed, then `load_cases_from_reactions` on a static study of the rod.
  The study's largest stress is in the worst force case and equals what
  a remote load typed in with `mate_reactions`' wrench at that sample
  gives. Raising the speed makes the study stale and the rerun's stress
  grows by about `w²`. Changing the crank radius makes the study stale,
  the case chooses another sample, and the rerun answers for it.
  Renaming a mate leaves it current. A `mate_reaction` requirement on the
  rod's pin reads the worst case and goes stale with it.
- tests/mate_reactions_smoke.py: the cases are saved, reopened and
  undone as one step, and a refused call adds none
  (`refused_calls_smoke`).

## Docs

docs/assemblies/README.md ("Mate reactions": speed and the inertial
loads; "Reaction cases": worst cases and `add_worst_reaction_cases`; the
RPC list), docs/simulation/README.md#a-load-from-a-reaction-case (a case
per instant, and that the part's own inertia goes to its supports),
docs/requirements/README.md#mate-reactions (a worst case's staleness),
docs/assemblies/relations.md#contact-forces (the cross-check), and
docs/versioning/format.md.
