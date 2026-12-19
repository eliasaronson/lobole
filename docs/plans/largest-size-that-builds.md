# Every size-driven refusal names the size that builds

## Problem

A Fillet, Chamfer or Shell that does not build at the size asked already
says the size that does, as a sentence, as a structured field and as a
button ([the size that fits](../modeling/README.md#the-size-that-fits)).
The other features whose failure a smaller (or larger) number cures still
say "too large?" and leave the caller to bisect by hand, one build and one
round trip a guess. What each says today:

| feature, field | what a failing size says | a size that builds? |
|---|---|---|
| Fillet / Chamfer `radius` | "the largest radius that fits is 7.49 mm", `FitHint`, `does_not_fit`, `fit: "reduce"`, the **Use** button | yes: bounds from the picked edges seed a search of at most nine builds (`fit::LargestThatBuilds`, `src/core/BlendFit.h`); past a [bound that refuses](../modeling/README.md#bounds-that-refuse) the asked size is not built; kept in `FilletFeature::fitMemo` |
| Shell `thickness` | "the largest wall that fits is 1.41 mm", all of the above | yes: `WallObjection` refuses a wall through an open face first; a builder failure is searched from half the thinnest wall, four steps, in three times the failing build's CPU and not at all past 4 s ([a Shell's wall](../modeling/README.md#a-shells-wall)) |
| sketch fillet (a corner in a sketch) | "3 mm does not fit this corner; 2.41 mm is the largest that does" | yes, by bisection (`sketch::LargestFillet`), in the sentence only: no structured field |
| Extrude `taper_deg` | "so the taper must be under 45 degrees" | a closed-form limit from the profile's inradius ([tapered extrudes](../modeling/README.md#tapered-extrudes)), never built, not structured; a profile that fails in the kernel below it ("the taper could not be built on this profile") gets no number |
| Draft `angle_deg` | "draft failed (angle too large for the geometry?)", "a smaller angle … usually builds" | no |
| Offset Face `distance_mm` | inward through the body: "consumes the body: it is 20 mm thick there"; a builder or volume-check failure: no number | a number in the sentence only, and not one that builds (20 is refused, as is anything within 1e-6 of it) |
| Rib `thickness` | "rib slab is invalid (thickness too large for the profile?)" | no |
| Edge Flange `radius`, `length`; Jog `height` | "(minimum 1.000000 mm)", "the bend alone needs more than that", "they alone climb 2.866025 mm" | closed-form minimums from the rules, in the sentence only, printed by `std::to_string`, never built, the length's exclusive |

Loböle has no Thicken feature: a Base Flange takes its thickness from the
sheet's rules, which are not a feature field. Move Face (a vector and an
angle, not one size), Pipe's wall (refused closed-form against its
radius) and Thread and Hole sizes (from tables) are not covered.

`FitHint` (`src/core/Feature.h`) and its row (`FitHintRow`,
`src/remote/results/CommonResults.h`) carry `asked_mm`/`fits_mm` only: an
angle has nowhere to go without breaking the
[unit-in-the-key rule](../conventions.md#units-and-angles), and nothing says
whether the sizes that build lie below the number or above it.

## The shape of the fix

### One search, out of BlendFit

The search is not blend-specific. `fit::Answer`, `SearchOptions`,
`LargestThatBuilds`, `ProbeOutside`, `Stopped`, `Memo`, `RoundDown3` and
`Mm` move from `src/core/BlendFit.{h,cpp}` to `src/core/SizeFit.{h,cpp}`;
BlendFit keeps the blend bounds and sentences and includes it. Added there:

- **`RoundUp3`**, for a search whose sizes that build lie above a minimum:
  every candidate is rounded away from the failing side, so the number
  reported is a number that was built.
- **`fit::Budget`**, the Shell's rule made the default: a search spends at
  most three times the CPU the failing build at the asked size cost (at
  least 0.5 s), none when that build cost more than 4 s
  (`kShellSearchShare`, `kShellSearchMaxDrawS` move here), checked through
  the search's `stop` before each candidate, a builder that takes a
  progress range given a deadline as Shell's offset is. Blends keep their
  fixed nine builds, which are measured already. A search stopped part way
  reports the bracket it has, as today ("a wall of 0.5 mm builds and 1 mm
  does not (the search ran out of time)").
- **Signed fields search the magnitude**: an inward offset of -20 mm, a
  draft or taper leaning out. The size reported keeps the asked sign.
- **`fit::StoppingElements`**, today's `StoppingEdges` over any element
  kind: where nothing builds on several faces of one Draft or Offset Face,
  which of them stop it, named.

Every candidate is built by the same function `Execute` builds with,
which already builds on a topology copy
([kernel calls build on a copy](../modeling/README.md#kernel-calls-build-on-a-copy-of-the-cached-body));
a candidate counts as built only when every check the feature applies to
its own result passes. `fit::Memo` keeps the answer per feature, keyed by
an op per feature (`kShellOp` beside new `kDraftOp`, `kOffsetOp`,
`kTaperOp`, `kRibOp`), so a size dragged further past the limit searches
once. A failure no size cures (an unresolved face, a face square to the
pull, a tangent neighbour, the edges' own objections) runs no search and
carries no hint.

### The hint says its unit and its side

`FitHint` gains `unit` (`mm` | `deg`) and `side` (`at_most` | `at_least`:
whether the sizes that build lie below the number or above it).
`FitHintRow` answers a length as now, `asked_mm`, `fits_mm`, `fails_mm`, and
an angle as `asked_deg`, `fits_deg`, `fails_deg`, with `side` beside them;
the `_mm` keys become optional in the schema, present on every length hint.
The `does_not_fit` diagnostic's `expected` is `{max_mm}`, `{max_deg}`,
`{min_mm}` or `{min_deg}` by the same two fields, and its `path` is the
feature's field (`/params/feature/angle_deg`). The SDK's
`lobole.DoesNotFit` gains `fits_deg`. `basis` keeps its two values:
`built`, or `bound` where the asked size was refused unbuilt past a bound
that holds. `element` is the face or edge a bound or `StoppingElements`
named. `rpc.py` and `rpc-surface.json` are remade.

### The features

1. **Draft `angle_deg`**, `at_most`. A build that is not done, a caught
   kernel fault, an invalid result or a loose gap is searched; "no effect"
   (too small) is not. The first guess is the Draft tool's default for the
   body (`DefaultDraftAngleDeg`, [draft default](../modeling/README.md#draft-default)),
   not a bound: where it builds the search goes on above it.
2. **Offset Face `distance_mm`**, `at_most` on the magnitude. Inward, the
   thickness under the face (`directedit::ThicknessUnder`) becomes a bound
   that refuses: the asked size past it is not built, the first candidate
   sits just under it, and the sentence keeps its fact ("…: it is 20 mm
   thick there; the largest offset that builds is 19.9 mm"). A cells or
   builder failure, or the volume check's, is searched with no seed.
3. **Extrude `taper_deg`**, `at_most`. The inradius limit becomes a bound
   that refuses in the same way; its candidate is built, and where the
   kernel fails under it (a cam lobe's nose narrower than the taper's
   offset) the search goes on below. Extrude with `taper_deg` other than 0
   joins `trial::TriedOnACopy` (`src/core/FeatureTrial.cpp`), so
   `add_feature` refuses it with the document unchanged as it does a Draft.
4. **Rib `thickness`**, `at_most`, searched with no seed; `RibFeature`
   joins `TriedOnACopy`.
5. **Edge Flange `radius` and `length`, Jog `height`**, `at_least`. The
   rule minimums already computed become the hint: the minimum rounded up
   (a flange's length a hair over the bend's, since a wall of zero is
   refused), built once to confirm. Their sentences print with `fit::Mm`.
6. **Sketch fillet**: the number `LargestFillet` already finds goes into
   the sketch RPC's refusal as a `does_not_fit` diagnostic with `fits`, so
   an agent reads it as it reads a feature's.

Nothing is applied by itself
([refuse, don't substitute](../conventions.md#refuse-dont-substitute)):
regeneration never changes a stored size, and the size that builds reaches
the document only through `fit: "reduce"` on the call or the **Use**
button, as now.

### Where it appears

- **RPC**: `regen.failed[].fits` and the refusal's diagnostic, as for a
  blend ([structured errors](../scripting/rpc.md#structured-errors)).
  `fit: "reduce"` ([reducing on the call](../modeling/README.md#reducing-on-the-call))
  is accepted on every feature with a hint field and refused on the rest,
  naming them from the same list; its `reduced` gains `asked_deg` /
  `built_deg` for an angle. The `add_feature` and `modify_feature`
  `MethodDoc` rows name the features.
- **GUI**: `Feature::FitField(param)` (virtual, null by default) returns
  the `ExprValue` a hint is about, so `DrawFitButton`
  (`src/ui/FeatureEditor.cpp`) needs no list of feature types; its label
  carries the unit ("Use 0.75°"). The tool window's call
  (`src/ui/PreviewFeature.cpp`) already reads any feature's hint; the
  committed editors of Draft, Offset Face, Extrude, Rib, Edge Flange and
  Jog draw the error and the button as Fillet's and Shell's do. A size
  bound to an expression has no button, as now.

## Files

- `src/core/SizeFit.{h,cpp}` (new), `src/core/BlendFit.{h,cpp}`,
  `src/core/Feature.h` (`FitHint`, `FitField`): one header batch.
- `src/core/features/`: DraftFeature, OffsetFaceFeature, ExtrudeFeature,
  RibFeature, EdgeFlangeFeature, JogFeature, ShellFeature (its budget
  constants move), SketchFeature.
- `src/core/FeatureTrial.cpp`.
- `src/remote/RemoteHelpers.h`, `src/remote/results/CommonResults.h`,
  `src/remote/RemoteModeling.cpp` (diagnostic, `ReduceRequested`, describe
  rows), the sketch RPC's refusal; `python/lobole/errors.py`, `rpc.py`,
  `rpc-surface.json`.
- `src/ui/FeatureEditor.cpp`.
- `tools/action_matrix.py`.
- Tests below; on landing, docs/modeling/README.md#the-size-that-fits,
  docs/scripting/rpc.md#structured-errors,
  docs/ui/tool-sessions.md#the-tool-window and docs/sheetmetal/README.md.

## Verification

- **By what the number is for** (`tests/test_size_fit.cpp`, new, beside
  `test_blend_fit.cpp`): for each feature, a case with a closed-form
  limit, where the size reported builds a valid solid of the closed-form
  volume and 2 % past it does not: a 20 mm square tapered over 10 mm (the
  limit 45°, a frustum's volume); a 20 mm block offset inward (the limit
  its thickness); a draft of a box's walls that runs a wall into a 2 mm
  pocket beside it (the limit atan(2/h)); a flange and a jog at their
  minimums. Rib and the kernel-only cases: the size reported builds and
  the hint's `fails` does not. One case per feature where nothing builds
  names the stopping faces.
- **The cached body is unchanged by a search**: its serialised BREP before
  and after a refused Draft, Offset Face and Taper is byte-identical.
- **The budget is a COST check**
  ([tests that time things](../ui/testing.md#tests-that-time-things)): the
  helper, driven by a builder that reports a fixed CPU cost, never spends
  past three times the failing build and spends nothing past 4 s; on a
  real body, a refused Draft and Offset Face cost at most four times the
  failing build alone in CPU.
- **The action matrix** ([action matrix](../modeling/README.md#action-matrix)):
  for `edge.fillet`, `edge.chamfer`, `face.shell`, `face.draft`,
  `face.offset_in` and `face.offset_out`, a `does_not_fit` refusal must
  carry a size, and the matrix applies it (`add_feature` at that size,
  judged as any action, then `undo`): one that is not a pass is a finding,
  `fits_does_not_build`. Under `--deep`, a refusal of these actions with no
  size is tried again at a tenth of the size, and a pass there is a
  finding, `size_cures_unnamed`: a refusal a size cures that names none.
  `run --profile` before and after says what the searches cost the run.
- **Through the RPC**: `fit_reduce_smoke` and `refused_calls_smoke` gain a
  Draft and an Offset Face (the stored value is the size built, a save and
  reopen gives the same body, a refused call changes nothing);
  `tests/rpc_units_gate.py` passes the `_deg` keys; the SDK raises
  `DoesNotFit` with `fits_deg` for a draft.
- **GUI**: `draft/too_steep_offers_the_angle_that_builds` and
  `offset_face/too_deep_offers_the_offset_that_builds`, as
  `fillet/too_large_offers_the_size_that_fits` does: the button types the
  size, the preview builds, Accept commits one undo step.
