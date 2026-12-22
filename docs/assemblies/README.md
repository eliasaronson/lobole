# Assemblies

An assembly is a document that places parts (and other assemblies) in space
and constrains them to each other. It sits in the same project as the parts it
places, as another tab.

Two topic pages carry the detail:

- [solver.md](solver.md) — connector frames, the mate types and their
  maths, the placement pass, and the numeric pass that closes mate loops.
- [relations.md](relations.md) — couplings between mates' degrees of
  freedom: gear (external or internal), chain, rack, screw, linear, cam,
  freewheel, click, worm, intermittent (a carry, a Geneva), contact (a
  follower solved from its cam's shape), over several mates linear_n,
  epicyclic and planet, and with two inputs sum and table_2d; and the
  follower check.
- [routing.md](routing.md) — routes: hard lines, hoses, cables and
  branching looms with their wires run between parts, following them,
  written as parts of their own; the route-type library.

## Projects and documents

A project holds several documents — parts, assemblies, drawings, CAM jobs —
each a tab. `project.json` lists them as typed `documents` entries, each with
a stable id; an assembly lives under `assemblies/<name>/`, a part under
`parts/<name>/`. Every document RPC acts on the active tab (`set_active_part`
switches it; `list_parts` lists every tab with its `type`, not only parts).

## The assembly document

`AssemblyDocument` (`src/core/Occurrence.h`) holds, in one id space (a single
never-reused counter, so "id 7" names exactly one thing in an RPC, a file or
an error):

| list | what it is |
|---|---|
| occurrences | placed parts or sub-assemblies |
| mates | joints between two occurrences ([solver.md](solver.md)); a mate carrying a `joint` says what holds them ([below](#joints-and-attachment)) |
| relations | couplings between mates' DOFs ([relations.md](relations.md)) |
| exploded views | named display offsets |
| motion studies | one mate DOF driven over a range, clash-checked |
| routes | hard lines, hoses, cables and looms run between parts, each writing a part of its own ([routing.md](routing.md)) |
| configurations | occurrence/mate/relation suppression and held mate DOFs ([../configurations/README.md](../configurations/README.md)) |
| FEM studies | studies on the assembly ([../simulation/README.md](../simulation/README.md)) |

An assembly is its own document kind, not a feature list: a `Feature`
regenerates from earlier features of the *same* document, and an occurrence
references another document. So an assembly regenerates by a placement pass
(the solve), not by executing features.

On disk it shares the one `designer-document` format and `kVersion` with parts
(discriminated by `kind: "assembly"`), one file per item under
`occurrences/`, `mates/`, `exploded/`, `relations/`, `motion/`,
`routes/` and `studies/`, so disjoint edits merge without conflict. Field-level detail
is in [../versioning/format.md](../versioning/format.md).

## Occurrences

An `Occurrence` references a document by its stable slot id (`part_id`) —
never by name, so renaming or moving a part cannot break an assembly — with a
`ref_kind` of `part` or `assembly`. The kind is stored rather than inferred so
a dangling reference still knows what it was looking for.

Its placement is `position` + `orientation` (a quaternion): diffable and
shear-free. **An occurrence always stores an explicit transform — its last
solved placement** — so any file, or one whose mates were deleted, opens at
sane positions without running the solve; mates re-place non-`fixed`
occurrences on top of that. `fixed` grounds an occurrence (the solve's
anchor); `visible` hides it. `part_version` is reserved for a version pin and
is unused.

**Attachments.** An occurrence may ride on another (`attached_to`, with
`attach_offset` / `attach_rotation` in the parent's frame, or in its seat's,
below). This is how placed fasteners follow their plate and the hole they
sit in. It is a composition, not a mate: no solver sees
it, `ApplyAttachments` recomputes the rider's `position`/`orientation` after
the solve, it goes one level deep only, and the gizmo will not drag a rider
(its pose is derived). Deleting an occurrence deletes what rides on it.
`attach_occurrence` attaches one occurrence to another, or frees it. A
rider may also be SEATED on two named faces of its parent (`attach_seat`,
v157: a face it bears on and the cylinder or cone centring it — a
fastener's hole); its offset is then in the seat's frame, so it follows a
hole that moves inside its part, and a seat that no longer resolves is an
`attach_error` on the rider
([attached, and mated](../parts/README.md#attached-and-mated)).

### Attaching in the GUI

**Attach** (`assembly.attach`, unbound; `###tb_asm_attach` on the assembly
toolbar beside Cut; **Attach to…**, `###occ_attach`, in an occurrence's
menu in the Model panel and the viewport; an **Attach to…** button in the
occurrence's editor) opens a session in the tool window
(`src/ui/AttachTool.cpp`, sentinel `kAttachToolSlot`):

1. **The rider** is the row the menu was opened on, else the first
   selected occurrence; with nothing selected the session asks for it
   first. With two occurrences selected, the second is what it rides on and
   no click is left but Attach.
2. **The seat** is a choice in the window: *Where it stands* (its offset in
   the parent's frame), *On two faces* (the flat face it bears on and the
   cylinder or cone centring it), *On the hole under it* (`findHole`, as a
   placed fastener is seated).
3. **The pick**: where it stands or on the hole, one click on the part it
   rides on — in the viewport, where the whole part lights on hover, or on
   its row in the Model panel, which an armed session takes as the pick. On
   two faces, two face clicks on that part, in either order: each face's
   geometry (`Measure::Describe`) says which it is, and the first names the
   parent. The window names each in words ("flat face of 'Plate'", "round
   face of 'Plate'", the element's name on hover), and both light on the
   parent while the session is open (`SyncSelectionHighlights`). A click on
   the rider, or a face neither flat nor round, is said under the picks,
   still armed.
4. **Attach** (`###attach_apply`, or Enter) is `ui::AttachOccurrence`: one
   undo step, nothing moves, and the session closes with the rider selected.
   While the picks stand refused, the window shows the reason —
   asked through `ui::AttachRefusal`, the same checks on a copy, worded for
   the window (`AttachWording::Gui`: a fixed rider is to have its **Fixed
   (grounded)** box unticked, where the RPC names `set_occurrence_fixed`)
   — and Attach is disabled: a fixed rider, a parent
   that rides on something, a rider something rides on, a route's or
   spring's part, a seat that does not resolve. **Esc** or Cancel closes it
   with nothing changed; a tab switch ends it.

While it picks, the rider is selected (so it is lit) but has no drag
gizmo, as during a mate: its rings would take the click meant for the part
under them.

A rider's row in the Model panel reads `on <parent>` (or `hole lost`), its
tooltip naming the parent and whether it is seated; its editor says the
same with a **Detach** button. **Detach from its part** stays in the menu.

Rendering is instanced: every occurrence of a part draws the part's one
tessellation with its own transform -- one per configuration and material it
is placed in (below).

### Mirrored occurrences

`transform.mirror: true` (v246) places the part's OPPOSITE HAND: the
right-hand upright is the left-hand part placed again, mirrored, rather than
a second part made of a Derived copy and a mirror Pattern. The reflection is
one constant, S = diag(1, -1, 1), about the part's own XZ plane -- any
reflection about any plane is a rotation and a translation times S -- and it
lives in the GEOMETRY, never in a matrix:

- **The placement stays rigid.** `position` / `orientation` are the
  occurrence's ordinary placement; the solver, the loop solver, the gizmo,
  attachments, flexible poses, explode and playback blends move it as they
  move any other, and no `quat_cast` is ever handed a reflection.
  `Occurrence::Rigid()` is the one matrix builder (every other copy of
  `translate(position) * mat4_cast(orientation)` is gone, and
  `tests/test_conventions.cpp` keeps it so), and `assembly::DecomposeRigid`,
  the one write-back, throws on a det -1 matrix: that class of bug is loud.
- **The bodies are reflected, once per part.** `Document::Mirrored()` is
  the part's opposite hand: a copy whose bodies are reflected by S through a
  copying transform that keeps every sub-shape's order, so every face, edge
  and element name is the same name. It is cached on the part until it
  regenerates, and carries the part's `Version`, so every stamp restales
  with the source. `assembly::Flatten` (`FlatInstance::part`, with
  `FlatInstance::mirrored`) and `ui::OccurrencePartDoc` hand it out in the
  part's place, so every consumer of placed geometry -- clash, contact and
  interference, the measures, mass properties, assembly studies, the
  renderers and picking, STEP and mesh export, drawings -- reads the true
  mirror image at a rigid placement and needs to know nothing about
  reflections. Volume and mass are the part's; the centre of mass and the
  inertia come out reflected (S I S) because the bodies are. The keys that
  cache by part (the render cache, the in-context ghosts, a pick's
  `DocumentRenderMesh::leafMirrored`) take the hand too.
- **Connector frames are made proper.** A connector frame F of the part,
  on the mirror image, is S F -- left-handed -- so it is handed out with X
  negated: `hand::MirroredFrame(F) = S F diag(-1, 1, 1)`. The origin and Z
  (every mate's axis) are the reflected ones exactly. `ConnectorLocalFrame`
  resolves the face, Frame or origin on the part as modelled and applies it,
  so the solver, a seat (`SeatFrame`), `frame {occurrence}` and `add_mate
  {derive}` compose proper frames only. The physics follows: a revolute on
  a mirrored part reads opposite in sense -- the right-hand corner, hung on
  the mirrored rail, steers to -10 deg where the left steers to +10.
- **Riders keep their hand.** A screw seated on a mirrored plate sits in the
  reflected hole, its pose the seat's frame made proper; its own geometry is
  as modelled. A standard part (fastener, bearing, rod end, ring) cannot be
  mirrored (a right-hand thread is never left-hand by placement): refused
  at every entry point, naming why. A placed sub-assembly can, whole
  ([mirrored sub-assemblies](#mirrored-sub-assemblies)).
- **Placing one.** `add_occurrence {mirror_of: {occurrence, plane}}` copies
  an occurrence's part, configuration and material as the other hand,
  standing where its reflection about `plane` stands (`"XY"`, `"XZ"`,
  `"YZ"`, or `{origin_mm, normal}`): P' = R World(src) S, a rotation. It
  places once and does not follow the source (steering is not symmetric);
  mates place it from then on. `transform.mirror` on `add_occurrence` and
  `set_occurrence_transform` sets the hand where an occurrence stands, and
  `list_occurrences` reports it. In the GUI: **Mirror copy** in an
  occurrence's context menu (about one of the assembly's three planes), a
  **Mirrored** checkbox in the occurrence editor, and `mirrored` on its row.
- **Names.** A part may declare its two hands' names (`hand_names`
  {`as_modelled`, `mirrored`}, `set_hand_names`: "upright LH" / "upright
  RH"), which the BOM, balloons, STEP products and the drawing note use;
  without them the mirrored hand reads `<part> (mirrored)`.
- In-context editing of a mirrored occurrence is refused (its context would
  be the mirror image of the assembly): edit the part through an occurrence
  of it as modelled.

### Mirrored sub-assemblies

`mirror` on an occurrence of an ASSEMBLY places the whole unit as the other
hand: a car's right corner is its left corner placed again, mirrored. The
reflection is still in the geometry, pushed down the tree. A placement L
inside a mirrored unit composes as S L S, a rotation (`hand::Conjugated`),
and each leaf's hand is the PARITY of the mirrors on its path: the upright
is the upright's opposite hand, and a part already placed mirrored inside
the corner comes back as modelled. A standard part keeps its hand: placed
at S L S times a half turn about its Z (`hand::KeptHandTurn`), which is
S L diag(-1, 1, 1) -- its frame reflected and made proper, as a connector's
(`hand::MirroredFrame`) and a rider's on a mirrored plate are. Its origin
and axis are the mirror image; the bearing and the screw are the parts the
shop buys.

`assembly::HandedStep` is that one step -- the placement to compose and the
child's parity -- and every walk down the tree takes it: `Flatten`
(`FlatInstance::mirrored`, and `FlatInstance::Level::mirrored`, so STEP
export writes a mirrored corner as a product of its own, "Corner (mirrored)",
holding the other hand's parts), `ResolvePath` (`PathHit::mirrored`, which a
measure or a frame by path reads), `ConnectorLocalFrame`'s inner path (a mate
to a face inside the mirrored corner reads it as the mirror image, made
proper), the flexible expansion, and the GUI's inner display matrices.

A flexible mirrored unit moves as the mirror image: `ExpandFlexible` hands
the solver its moving parts at their handed placements, each `mirror` its
parity, and `CollapseFlexible` writes the poses back in the unit's own
frame -- so the mirror image of a pose IS the same pose, and only the
placement reflects. Its inner mates read opposite in sense, as a mirrored
part's do: the mirror image of a hinge at +0.5 rad is the mirrored unit's
hinge at -0.5.

`add_occurrence {mirror_of}` copies a sub-assembly (its configuration, and
a flexible unit's poses) as well as a part; `transform.mirror` on
`add_occurrence` and `set_occurrence_transform` takes one; the panel's
**Mirror copy** menu and a **Mirrored** checkbox in the sub-assembly
placement's settings do the same. The drawing's "opposite hand" note reads
the hand from `Flatten`, so a part inside a mirrored corner gets it too.

### Mirroring a unit

A part and what fastens it mirror together as a sub-assembly: gather the
panel, its screws and its nuts in a unit and place that unit's other hand
with `add_occurrence {mirror_of}`. Every screw and nut lands on the
reflected seat, keeping its hand, and the BOM counts the panel's two
hands and the screws as the same screws. There is no separate placement
for this; the unit is the recipe.

**Paths read the hand.** Inside a mirrored unit a part that declares its
hand names (`set_hand_names`) is named by its mirrored hand in every path
`Flatten` builds (`assembly::HandedName`): "Corner FR/Upright RH", where
the unit placed as modelled has "Corner FL/Upright". Findings,
`list_occurrences`, interference rows and the drawing read that path, and
it is an address: `ResolvePath` takes it (and the occurrence's own name,
for a path written before the hand names were). A part placed mirrored
inside the unit is the as-modelled hand again and keeps its name, and a
part with no hand names, or a standard part, keeps its own.

**One unit at a time.** `check_fasteners {occurrences: [ids or names]}`
judges only the fasteners in those top-level placements (and their lost
seats), so a unit is checked without the whole assembly. The SDK's
`Asm.mirror_of(occurrence, plane="YZ", name=None)` places the other hand.

`tests/test_assembly_mirror.cpp` ("a part that declares its hands reads
by its mirrored hand's name").

### Configurations per placement

`configuration_id` says which configuration of the placed document an
occurrence uses; 0 is whatever that document has active. For a sub-assembly
that is a suppression set; for a part (v135) it is a different geometry: the
part regenerated in that configuration, a cached copy
(`ui::ConfiguredPartDocument`, the one drawing views and Derived features
read). `assembly::PartResolver` takes `(part, configuration)`, so `Flatten`,
mate connectors and the solve see each placement as placed, and
`FlatInstance::configurationId` says which. Every other read of a placed
part's geometry goes through `ui::OccurrencePartDoc` -- never
`PartDocById(occ.partId)`, which is the active configuration whatever the
placement asked for. A configuration the part does not have, or does not
build in, is refused when it is chosen, saying which feature fails.

`material` (v135) makes a placement of a part a material other than its
part's, every body of it: mass, the BOM, the renderers and STEP export read
it (`set_occurrence_material {id, material: slug | ""}`; `""` is the part's
own). One chess piece part placed as pawns and rooks, in maple and walnut, is
one part. A per-placement *appearance* override does not exist.

Keys follow: the renderer's tessellation cache and the in-context ghosts are
keyed by (part, configuration, material), a motion study copies each (part,
configuration) once, and staleness stamps fold in the part's configurations
revision -- editing a configuration a placement uses regenerates its copy
without moving the part's `Version`, and a configured copy carries the live
part's `Version`, so a key or a stamp on the part alone drew one
configuration as another.

## Sub-assemblies

An occurrence may place another assembly. By default the placement is
**rigid**: one solid unit at whatever placements its own document stores, and
the parent's solve never recurses into it. A placement can instead be
[flexible](#flexible-sub-assemblies), when the sub-assembly's own mechanism
moves in the parent. Mates, exploded views and the drag gizmo operate between
top-level occurrences either way, and on a flexible placement also reach its
moving parts.

`assembly::Flatten` (`src/core/AssemblySolve.h`) is the one tree walk. Every
consumer that wants geometry — render sync, BOM, mass, contact/interference,
export, drawings, ray tracing, section caps, in-context ghosts, auto-explode,
camera bounds — takes its leaf parts from it, each with a composed world
transform, a display path (`"Gangway/Board 03"`) and the top-level occurrence
it belongs to. Visibility and configuration suppression compose down the tree.
Flatten fails on a reference cycle (naming it) and past a depth of 8, and
skips a dangling reference rather than failing.

- A sub-assembly is a live reference: the parent shows whatever that document
  currently is. `set_occurrence_configuration` chooses which of its assembly
  configurations a placement uses (0 = its active one), so two placements of
  one assembly can differ -- as two placements of one part can
  ([above](#configurations-per-placement)).
- A top-level occurrence is one node for contact, one explode step, one
  drawing reference. The interference sweep pairs every level of the tree
  and names the leaf pairs under a flagged sub-assembly pair
  ([clashes](../inspect/README.md#clashes-contact-and-floating-parts)).
- A mate may anchor on a face, a frame or the origin of something *inside* a
  placed sub-assembly: the connector's `inner_path` names the occurrence chain
  down to it. On a rigid placement the mate positions the top-level
  occurrence; on a flexible one, a path that enters at a moving part mates
  that part.
- Paths are read-only. `assembly::ResolvePath` takes an id chain (`"12/47"`)
  or an unambiguous [path of names](#paths-of-names); `interference`,
  `measure` and `frame` accept one, so a question can cross the boundary.
  Editing a sub-assembly's contents happens on its own tab.
- `add_occurrence` refuses a reference that would close a cycle
  (`WouldCycle`); `delete_part` refuses while any assembly places the
  document.
- Staleness is transitive: `SubtreeVersions` stamps every document version in
  the subtree, so an edit inside a sub-assembly re-solves and resyncs the top.

### Paths of names

A path's steps are separated by `/`, and a name may hold a `/` itself: an
inch thread is written `7/16-20`, and a fastener's occurrence is named by
its designation (`1/4-20 x 3/4`). So a step is matched as a WHOLE name
against the text, ending where the path does or at a `/`, and every reading
of the path is tried: `Sub/Eye bolt 7/16-20` reaches the eye bolt inside
`Sub` and `Sub/Eye bolt 7` its neighbour of that name. A step of digits is
also an id. A path that reads two ways (a top-level `A/B` beside `B`
inside `A`) is refused, naming both id chains, as a name shared by two
occurrences is; the ids always reach one. `check_attachment`'s
`ground`/`occurrences` paths compare level by level the same way, never as
a string prefix. Names are not restricted: refusing a `/` would refuse the
designations the app writes itself.

### Flexible sub-assemblies

A placement with `flexible` set (v129; `add_occurrence {flexible: true}`,
`set_occurrence_flexible`, or the Flexible checkbox in its editor) brings its sub-assembly's occurrences, mates and
relations into the parent's solve and motion studies, instanced for that
placement. An engine's chain then drives the injection pump's own camshaft
mate, and the pump is one occurrence rather than seventy.

**The state lives on the parent's occurrence.** A sub-assembly document is
shared by every placement of it, so nothing is written into it. The
occurrence keeps `inner_poses` (where each MOVING occurrence of the
sub-assembly stands, in the placement's frame) and `inner_mate_dofs` (every
inner mate's values as this placement has them); `list_occurrences` answers
both, an occurrence edit only `inner_mate_dofs`, and its `solve.flexible`
the inner mates not satisfied with a count of the rest
(`satisfied_mates`). Two placements pose
independently, the parent's undo covers both, and the file re-solves the same
way. `Flatten`, `ResolvePath` and `ConnectorLocalFrame` place what is inside a
flexible placement at those poses, so render, contact, export, measurement
and mate connectors all see the unit as it stands.

**The solver is wrapped, not changed** (`src/core/AssemblyFlexible.cpp`).
`ExpandFlexible` copies the parent and, per flexible placement, adds:

- its moving occurrences, under synthetic ids from a range no document
  reaches. An occurrence moves when a mate chain reaches it from one that is
  fixed in the sub-assembly, or it rides on one that does;
- its mates and relations, remapped. A mate on anything else (the housing,
  what is bolted to it) lands on the root with an `inner_path`: it cannot
  move relative to the unit, so it folds in;
- **an occurrence a parent mate lifts out**: one neither fixed in the
  sub-assembly nor reached by its mates, that a mate of the PARENT names by
  `inner_path`, moves as that mate places it, with what its own mates
  carry from it -- a fitting in one unit fastened, from the parent, to an
  upright in another goes where the upright goes. Only while the placement
  is held some other way (fixed, or a parent mate through a part its own
  mates hold); otherwise that mate places the whole placement, as before.
  `solve_assembly`'s `flexible[].lifted` lists them (by their ids in the
  sub-assembly);
- **riders on a moving part**: a parent occurrence attached to the
  placement with a seat whose `inner_path` starts at a moving part (a screw
  `fit_fastener` placed into a hole of the wheel hub), or with no seat but
  that part's `attach_inner_path` (one put down off any hole: [attached,
  and mated](../parts/README.md#attached-and-mated)), rides on that part's
  copy, so it moves with it at every sample and in the solve;
- the holds of the configuration the placement runs under.

`Solve` runs on that copy, and `CollapseFlexible` writes back the
placements, the inner poses, the inner mate values and the errors.
`Solve` skips all of this when nothing is flexible. `motion::Run` expands
once and runs every sample on the expanded copy.

**Naming an inner mate.** A mate is `{path, mate}`: the path is the flexible
placement (one occurrence id), the id is the sub-assembly's. Empty means this
document. A relation's sides (`add_relation {a_path, b_path}`, saved as
`mate_a_path`/`mate_b_path`), a motion study's driver (`driver_path`) and
`set_mate {id, path}` take it. `set_mate` with a path sets this placement's
pose of the mate and nothing else. `solve_assembly` reports every flexible
placement under `flexible`, with its mates by path, and what is in error
inside it in `errors` ([below](#errors-inside-a-flexible-placement)).

**Configurations.** A flexible placement runs its mechanism under its own
`configuration_id` (0 = the sub-assembly's active one): that configuration
holds and suppresses its mates. The parent's configuration cannot, and
`set_configuration` refuses a `path` in `suppressed_mates` or
`mate_overrides`. The pump arrives with its rack held at full load.

**Refused, naming why.** A placement stays rigid, and says so on the solve
(`flexible[].error`) and at `set_occurrence_flexible`, when:

- its sub-assembly has nothing fixed to move against;
- it holds a freewheel or a click, whose history (`lead`) would be
  per-placement state. A relation into a flexible placement cannot be one
  either;
- it places something flexible itself, or the assembly is itself placed
  flexibly somewhere. Only one level moves.

**What sees the moving parts.** A motion study's samples carry a pose per
moving inner occurrence, keyed by its path `[placement, occurrence]`, and
inner mate values with their `path`. Clash checks key a flexible placement's
bodies per inner occurrence, so a plunger is checked against its barrel and
against the engine, and the rigid-pair rule compares those leaves' own
transforms. A clearance, seal or containment requirement over a study moves
each body as its leaf does
([over a motion](../requirements/README.md#over-several-studies)),
`motion_clearance` measures the leaves
([nearest approach](#nearest-approach-over-a-motion)), and a motion value
names a moving part by `path`
([motion values](../requirements/README.md#motion-values)). The GLB export writes one node per moving inner occurrence, and
live playback moves each one. A clearance requirement's input hash reads
the inner poses (the occurrence as saved). An exploded view moves the unit by its own step, and a moving part by
a step of its own on top (below).

**In the GUI** ([panels](../ui/panels.md#assembly-tab-the-model-panel)). The
occurrence's editor has the Flexible checkbox and the configuration picker;
both call `ui::SetOccurrenceFlexible` / `ui::SetOccurrenceConfiguration`
(`src/ui/FlexibleActions.cpp`), which is also what the two RPCs are, so a
refusal reads the same in the panel as over the socket, one undo step each.
The tree lists a flexible placement's moving parts and its mates that turn
or slide under its row, read-only. The study driver combo and the relation
editor's sides list those mates as "Pump / camshaft" (`ui::DofMateChoices`),
stored by path as the RPC stores them.

A moving part is selected ON ITS OWN, from its tree row or by clicking it in
the viewport: an occurrence selection item whose `id` is the placement and
whose `innerPath` is `[part]` (`get_state` reports it as `{kind:
"occurrence", id, path}`). The rest of the unit -- its housing, what is
bolted to it -- still selects the placement. `SelectedOccurrenceId(s)` skip
such an item, so Delete, Hide and the unit's gizmo never act on the whole
unit for a click on its crank. The selected part's gizmo is the ring or arrow
of the sub-assembly mate that places it (`ui::InnerMateDriving`): a drag
writes this placement's pose of that mate (`SetMateDofAt`, the write
`set_mate {id, path}` makes) and solves holding it, so the unit's mechanism
and whatever the parent chains to it follow, one undo step per drag. A turn
snaps as a top-level joint's does; a DOF the placement's configuration holds
does not move. Only what `set_mate` with a path can pose drags -- a turn and
a slide -- so a planar mate's in-plane slide and a ball show no handle.

**Exploded views** (v130). An explode step may name a moving part inside a
flexible placement as a mate is named: `{occurrence: <the sub-assembly's
id>, path: [placement]}`. Its offset adds to the placement's own step, so a
crank lifts out of a pump that has itself moved aside. `set_explode_step`
takes `path`, refusing a placement that is not flexible; with such a part
selected the explode gizmo writes that step. A path is ignored while the
placement is rigid (its parts explode as one block), and auto-explode stays
top-level.

### Errors inside a flexible placement

What the solve leaves in error inside a flexible placement is named by the
placement's path and the sub-assembly's OWN ids, never the expanded copy's.
`CollapseFlexible` keeps it on the placement as `innerErrors` (transient,
never saved, as a mate's `error` is): each inner mate and relation in error,
and the placement itself (id 0) when it could not move at all -- a
sub-assembly that places something flexible, two levels deep, is one. An
error text written on the copy names synthetic ids; they are put back as the
sub-assembly's (`relation 'lift' ... input y (mate 7)` is the pump's mate 7).

Every answer reads that record:

- **`errors`** beside every non-zero `errored_mates` -- `solve_assembly`,
  `set_mate`, `add_mate`, `add_occurrence`, an occurrence edit's `solve`,
  `set_motion_pose` -- `[{kind: mate | relation | placement, id, name,
  error, path?}]`: what the count counts, this assembly's own with no path
  (`assembly::SolveErrorsOf`, put there by the dispatcher beside
  `errored_routes`);
- **a motion study's samples**: each with errored mates carries the same
  `errors`, and the verdict's "does not solve at sample N" names the first;
- **`list_mates {path}` and `list_relations {path}`**: the placement's
  sub-assembly as THAT placement runs it -- its configuration's
  suppressions and holds, its pose of each mate, its errors;
- **the regen honesty answer**: a call that left one broken (a variable a
  hold reads, a part an inner mate is on) names it in
  `regen.assemblies[].failed` with its `path`, as it names the assembly's
  own.

Change what caused it -- the configuration's hold, the placement's
configuration, the mate -- and the next solve's record is empty.

## Mates and the solve

A mate joins two **connector frames**, one on each occurrence, with one mate
type: fastened, revolute, slider, cylindrical, planar or ball. The frame is
derived from the part at solve time (a face, a named Frame feature or datum,
a [hole pattern](#pattern-mates), or the part origin), never stored, so a part edit that moves a hole moves the bolt mated to
it. The mate stores its DOF values, so a file re-solves to identical
placements.

The solve is closed-form for mate trees (direct frame alignment from the
anchors) and numeric only for components that contain a loop, where it closes
the loop in the mates' own joint coordinates and reports remaining DOF,
redundant-but-consistent mates, and how far a loop that cannot close misses.
All of it is in [solver.md](solver.md).

Units on the wire: `add_mate` and `set_mate` take a mate's angle as
`rotation_deg` only (a bare `rotation` is refused by name); answers carry
`rotation`, in radians, beside it. `offset`, `dx`, `dy` are mm.

Re-anchoring in place: `set_mate` accepts optional `a` and `b` connectors in the
same shape as `add_mate`, replacing one or both sides while keeping the mate's
`id`. Relations, motion studies, and configurations that name that mate id stay
wired and continue driving; any parameter edits in the same call (`rotation_deg`,
`offset`, limits, `joint`) land with the new connectors in one undo step. Each
supplied connector is resolved against its leaf occurrence before anything is
changed — an unresolvable occurrence, `inner_path`, `frame`, `face`,
`snap_edge`, `snap_edge2`, or `pattern`, or a same-placement / mismatched
joint/pattern pair, is refused with zero mutation and names the anchors and
bodies the part actually has. (A flexible placement's `{path, id}` call edits
only that placement's pose and refuses `a`, `b`, and `joint`.)

**Re-solve triggers**, all through `ui::SolveActiveAssembly`: any mate or
occurrence edit, opening a project, a project-variable edit, a part-scope
`set_variable` or a gate's link update that changed a part it places
([below](#assemblies-follow-their-parts)), activating an
assembly tab whose parts changed (`AssemblyPartsStale` compares per-document version stamps taken at
the last solve, so this works headless too), and every part regeneration
while editing in context. A mated, non-fixed occurrence's own transform is
overwritten by the next solve. A solve that moves no occurrence bumps only
the renderers' version (`AssemblyDocument::BumpRenderVersion`), not the
save stamp: opening a project and reading an assembly tab -- the stamps are
one map, so every switch between assemblies re-solves -- left the project
unsaved, and the next `--fresh` stage refused to replace it
(`tests/import_store_smoke.py` opens, reads and asserts it saved).

### Assemblies follow their parts

A project variable can move what a mate names: a part's Frame at
`[px, 0, 0]`, a hole a variable sizes, a face it offsets. Every assembly
that places a part the variable changed is solved again in the same edit,
open or not, so what is fastened to that Frame follows without a
`solve_assembly` or a tab switch. `ui::SyncProjectScope`
(`src/ui/VariableActions.cpp`) notes each part whose regeneration changed
its result -- its `Document::TipChainHash`, the regeneration cache's key for
the whole feature list, moved; a part regenerated to the same answer
changes nothing -- and solves each assembly whose tree places one, directly
or through a sub-assembly (`assembly::SubtreeVersions`), beside those whose
own expressions moved ([numbers that are expressions](#numbers-that-are-expressions)).
Sub-assemblies are solved first, deepest first, and one that was solved
counts as changed for the assemblies placing it. The open assembly is solved
through `SolveActiveAssemblyReport`, so its stamps are current and showing
it solves nothing more; one on another tab is solved in place and its routes
follow, as for its own values. The log says how many assemblies followed.
An open does not count: the parts it regenerates come out as they were
saved, so their hashes do not move. `tests/test_assembly_exprs.cpp` ("An
assembly follows a Frame a project variable moved") holds both cases and
the undo.

The same function, `ui::SolveAssembliesPlacing`, runs after a gate
(`ui::RefreshLinks`, [derived.md](../modeling/derived.md#copies-that-keep-up))
updates a part -- a hole-pattern copy that took its source's moved hole
moves the part a [pattern mate](#pattern-mates) places -- and after a
part-scope `set_variable` that changed its part. `set_variable` runs the
gate itself once the edit has regenerated, its cause, and answers what it
took as `links_updated` (not inside a `batch`, whose own gate runs before
each read).

**A part still building waits the solve out.** An assembly that places a
part whose regeneration stopped at a heavy feature building off the frame
([heavy features](../ui/long-operations.md#heavy-features)) is not solved
then: that part's bodies are those before the feature, so a mate on a face
made at or after it would read as broken ("the body ... no longer exists"),
or not, as the build had landed or not. `SolveAssembliesPlacing` leaves it
waiting, and `PollDeferredAssemblySolves` (called by `PollFeatureBuilds`)
solves it once no part it places builds; the log says both. The call whose
edit made the follow-up wait answers when that solve has run, its `regen`
then saying what the solve left broken (`AssemblySolveWait`,
`RemoteUiActions.cpp`): the FS car's open rebuilt a rim's import off the
frame, and a `set_variable` on another part of the same suspension failed
on the rim's mate while it built. The solve an open or a tab switch runs
on the assembly in front waits the same way
(`SolveActiveAssemblyUnlessBuilding`), and so does a call that reads the
assembly meanwhile -- `solve_assembly`, `list_mates`, a move
([calls while features build](../ui/long-operations.md#calls-while-features-build)).
`heavy_feature_smoke.py` (`placed_while_building`, `reads_while_building`)
holds it.

The answer's `regen` names what the follow-up solve left wrong: every mate
carrying an error (a loop that does not close, holes that no longer line up, a
joint `held_apart`), every broken relation, and every occurrence whose
attachment seat is gone is a row of `regen.assemblies` (`{assembly, failed:
[{owner: "mate 'Pattern'", id, error}]}`) beside expression problems, and
`regen.ok` is false, as for a part's broken feature (`ProjectExprProblemsOf`,
`src/remote/RemoteProject.cpp`).

### Pattern mates

A real assembly is located by its holes. A **pattern mate** places a part
that way: a mate whose two connectors stand on
[hole patterns](../modeling/holes-and-threads.md#hole-patterns)
(`ConnectorAnchor::patternId`, written `anchor: {pattern: id}`), one on
each part. Each anchor's frame is its pattern's joint frame, resolved from
the part at solve time like a Frame (`assembly::ResolveConnectorPattern`,
src/core/PatternMate.cpp); a suppressed or errored pattern errors the mate
naming it. The mate is an ordinary fastened, flipped one with rotation 0:
the two joint frames face to face, every hole on its hole. `offset` (mm)
stands it off for a gasket or a shim.

`add_mate {patterns: [{a: {occurrence, inner_path?, pattern}, b: {...}},
...], offset?, replace_fastener_mates?, name?}` makes one mate per pair, in
one undo step and one solve -- a list, because a panel is often located by
the holes of two brackets. A pattern is named by id or by name. Everything
is checked before the first mate is made (`ui::PlanPatternMates`,
src/ui/PatternMateActions.cpp, which the GUI tool shares):

- **The layouts must match.** The two layouts are compared in their joint
  frames, b's turned over about X onto a's (`assembly::ComparePatterns`):
  another hole count, or a hole more than `assembly::kPatternAlignMm`
  (0.05 mm) from its partner, refuses the pair naming the hole and the
  distance ("hole 1 is 1.20 mm off"). A copy that is behind its source says
  so ("'Panel/Panel holes' is behind 'Tab/Tab holes'") and that
  `update_derived` takes it.
- **Linked or not.** A pattern drawn to match a bought part's holes mates if
  it matches. Holes pair by id when one pattern is a copy of the other, by
  nearest position (both ways round) otherwise.
- **Two holes.** One hole fixes a point and not the turn about it: refused
  when the part located (b's, unless b is fixed and a is not) would be
  located by one hole in all, counting the pairs named and the pattern mates
  it already has; the refusal says to name a second pair or use a revolute
  mate on the hole. Two holes or more ON ONE AXIS -- every hole's axis
  parallel and every hole on the one line along it, as two single-hole
  mates at the two ends of one pin are -- fix that line and not the turn
  about it, and are refused the same way, naming the axis (a point of it
  and its direction, in the assembly).
- **Existing fastener mates.** A fastener mate (`fit_fastener`'s, marked
  `bolted`, [below](#fasteners)) on the same two leaves that holds them somewhere the pattern would not put them
  -- its relative placement against the pattern mate's, measured at b's
  holes, more than 0.05 mm apart -- refuses the call naming it and the
  distance. `replace_fastener_mates: true` removes those in the same undo
  step (answered as `replaced`); consistent ones stay, and the solve finds
  them redundant.
- `a`/`b`, `rotation_deg`, `dx`, `dy`, `ball_rotation`, `flipped`, limits,
  `derive`, `joint` and a type other than fastened are refused with
  `patterns`; a pair within one top-level placement is refused as a joint
  mate's is (`ui::SamePlacementRefusal`). A connector `pattern` given to a
  plain `add_mate` is refused pointing at `patterns`, so every pattern mate
  passes these checks.

The answer is the first mate as `add_mate` answers one, plus `patterns`
[{id, holes, error?}] and `replaced`. In the solve nothing is new in the
placement pass: a pattern mate places a side and joins the rigid cluster,
and a second one into the same cluster, or a fastener mate on the same
joint, is judged in closed form -- `redundant`, or `loop does not close
(off by 0.500 mm)` when the second bracket is not where the panel's second
pattern is ([solver.md](solver.md#pattern-mates)). After write-back each
pattern mate's layouts are compared again; one that no longer lines up
carries `holes do not line up: hole 1 is 1.20 mm off ('Panel/Panel holes'
is behind 'Tab/Tab holes')` and the placement stands. A mirrored occurrence
compares its layout as placed (u negated).

`list_mates` reports `pattern` on each connector's anchor, `holes` (the
count) and `misaligned_mm` when the layouts do not line up. `list_patterns
{occurrences?}` lists each pattern the active assembly places: `path`,
`occurrence` and `inner_path`, `part` and `part_name`, `feature` and
`name`, its `holes` in the assembly's frame each with `fastener` (a placed
screw's axis runs through it), `axis`, `thread`, a copy's `source`, its
`copies` in the project's parts, the pattern `mate` on it, and `error`.

A pattern mate PLACES; it does not hold: `check_attachment` credits the
screws, so a panel placed by its pattern with no screws reads floating.

**In the GUI**, **Fasten by pattern** (`###tb_mate_pattern`, beside the mate
buttons, its own glyph) draws a ring at every hole of every placed pattern
while it is open. A click on a part names its side (the pattern on the
clicked face, else its first), or the window's two lists choose one; further
pairs are added with Add another pair. The window says how many holes line
up or what is wrong, and Add is disabled saying it. When the second part has
no pattern and the two stand in contact, **Copy the pattern into <part>**
makes the copy on the face where they touch, from where they stand
(`ui::PatternFromPlacement`, on the part's tab), and then the mate: two undo
steps, the part's and the assembly's. In the Model panel a pattern mate has
the Fasten by pattern glyph and its hole count in the row's tail, and a broken-link
glyph with the distance in the tooltip when its holes do not line up.

`tests/test_pattern_mate.cpp` places a copy's part and measures every bore
on its bore (an offset, a mirrored occurrence), refuses each case above,
names a copy left behind and clears it with `update_derived`, follows a gate
that updated the copy, and judges a second pattern mate into one rigid
cluster redundant, then a loop that does not close;
`tests/joint_pattern_smoke.py` drives it over the RPC (`links_updated` and
`regen` on the moving `set_variable`, a get_state row sent back, disk); the
GUI test `assembly/fasten_by_pattern_places_the_part` clicks it.

### Mate limits

A mate's free values may carry a **range**: how far a hinge opens before
its stop, how far a vise jaw travels, how far the anchor swings. Unset is
free, as every mate was before; a limit is intent written down, so it can
be refused against, stopped at and proved
([a requirement](../requirements/README.md#a-mates-whole-range)).

**What a type takes** (`RangedValuesFor`, in `src/core/MateLimits.cpp`):

| type | ranges |
|---|---|
| revolute | rotation |
| slider | offset |
| cylindrical | rotation, offset |
| planar | rotation (its spin), dx, dy, offset (its gap) |
| ball | a cone: the half-angle b's Z may tilt from its seat (0..180°) |
| fastened | none |

On the wire `add_mate` and `set_mate` take `rotation_range_deg`,
`offset_range_mm`, `dx_range_mm`, `dy_range_mm` as `[min, max]` and
`cone_deg`; `null` clears one. Inside, and in the file (`limits`, v218),
radians and mm, as the mate's own values are. `list_mates` answers each
mate's `limits` in degrees and mm. Bounds are inclusive; `min == max` is a
lock. Refused, naming what the type frees: a range on a value the type does
not free (a revolute's offset is its seat, not a freedom), a min above its
max after the units are converted, a cone outside 0..180°.

**Refused, never clamped.** Every place a value is SET checks it, and a
value past its range is refused naming the range (`RangeRefusal`, one
wording everywhere):

- `set_mate` and `add_mate` (a starting value outside the range given). A
  range that excludes where the mate stands is refused naming where it
  stands, unless the same call also moves it inside. The edit is made on a
  copy and checked before anything changes.
- An edit whose **relations** would drive another mate past its limit (a
  gear turning its partner past a stop): tried on a copy, refused naming
  the follower. In a mate tree nothing else could stop it there.
- `set_mate` with a path (an inner mate of a flexible placement) against
  the sub-assembly's own range; a configuration's held value
  (`set_configuration` `mate_overrides`).
- A sequence's pose step (`set_assembly_sequence`), and the check
  (`check_assembly_sequence`) for a sequence stated before the limit was;
  playing and filming read the check, so they refuse with it.
- A motion study whose `from`..`to` crosses its driver's limit: `why_not`
  at `add_motion_study`, refused by `run_motion_study` before it runs.
  Driving exactly to a limit is the mate's whole travel and runs.

A value already outside (a file edited by hand, a relation in an
unprompted solve) is placed where it says and **said**: the solve puts
"rotation 120° is outside its range -5° .. 95°" on the mate, counts it in
`errored_mates` and lists it in `SolveReport::limits`.

**Loops.** Inside a loop the followers are unknowns, and the solve keeps
them inside their ranges with a bounded step: an unknown the step would
take past a bound is held at it and the step solved again for the others;
one held is let go where the model does better moving it back inside. It
is not a projection after the step -- that spreads the motion over every
unknown, the ones at a limit cannot take their share, and a loop resting
on a limit creeps and stalls
([solver.md](solver.md#limits-in-a-loop)). A loop that cannot close inside
its ranges says which limit holds it, on that mate ("held at its rotation
max 95°: the loop cannot close inside its range"), beside the closure
error the cut mate carries. The branch is kept: a limit that makes the
current branch unreachable says so rather than jumping to the other one.
`set_mate` answers `limits_held` [{mate, name, value, held, limit_deg |
limit_mm, at_deg | at_mm}] when a loop it moved is held.

**Dragging** stops at the limit. The gizmo and a drag within a mate hold
the value to its range before it is written (`ClampToRange`,
`ClampToCone`), and a frame whose move made a follower reach its limit --
a loop held, or a relation driving past -- puts every mate back where the
last frame left it: the drag stops where the first limit binds, not past
it and not snapping back to the grab. The cursor says what holds it
("'hinge' held at its rotation limit 95°", `gizmoDrag.heldBy`). The Edit
Mate window's DOF fields stop the same way.

**Motion studies.** A follower that reaches its limit -- held in a loop,
or driven past in a tree -- **stops the run** at that sample: it is the
last sample, unsolved, and the result's `stopped_by` {reason: `limit`,
mate, name, path?, value, limit, at (the driver value), sample} says which
mate stopped it and where; the table ends "STOPPED AT A LIMIT" and the
verdict names it. A run that carried on would draw poses the mechanism
never reaches.

**In the GUI** the Edit Mate window has a **Limits** row per value the type
frees ([panels](../ui/panels.md#assembly-tab-the-model-panel)): a new
range starts closed at where the mate stands -- the one bound derived from
the mate itself -- and is widened from there. While a mate is selected or
edited, the viewport draws its limits where they act
(`AppendMateLimitOverlay`): an arc about the axis between the two stops for
a rotation, a span along it for an offset, a box in the plane for a planar
slide, a cone for a ball, and a tick where the mate stands.

**First users**: the clock's anchor (and the pendulum fastened to it)
swings ±kappa, the amplitude and its play; the hinge box's lid 0..180°;
the Strandbeest's and the engine's crank state that they turn freely
(`rotation_range_deg: null`).

Not this: **contact** -- parts stopped by their geometry touching rather
than by a stated range -- needs collision inside the solve, and comes after
a mesh collision engine exists.

### Finding a mate's range

Where the stop is, the geometry already says: `mate_range` finds it
(`motion::FindRange`, `src/core/MateRange.{h,cpp}`), so a range is read off
the parts rather than guessed. It drives one DOF of a revolute, slider or
cylindrical mate (`dof: rotation | offset`, which a cylindrical must name)
each way from where it stands, on a copy, re-solving the assembly at every
step with the real solve -- what a relation or a loop moves, moves -- until
a pair of parts the motion moved first touches. The driver's own range is
cleared on the copy: it is what is being found. It drives one value at a
time: a planar and a ball move in more than one (a ball's cone is set by
hand) and a fastened mate in none, so they are refused, naming the three it
takes; so is anything that keeps a motion study from driving the mate
(`motion::WhyNot`).

**Each step** asks only the pairs whose relative pose has changed since the
start (rigid pairs cannot be made to collide), and those as cheaply as it
can: their world boxes first, then the collision meshes
(`collide::Mesh::Classify`, built once per shape and placed by matrix), and
the exact boolean (`Measure::ContactBetween`, non-destructive) only for a
pair the meshes call overlapping. Touching is not a clash, as everywhere
([touching](../inspect/README.md#touching-is-not-a-clash)). The first exact
clash brackets the first touch between that step and the one before --
checked exactly there too, and stepped back over the last few poses when
the meshes missed an overlap shallower than their deflection -- and the
bracket is bisected on the exact check alone: the limit is the last value
found clear, `clash_at_*` the first found clashing, and the pair is named
with the overlap's volume and centroid there.

**An end** is one of: `collides` (the pair, where), `free` (nothing within a
full turn, or within the travel that takes the fastest moving point across
the box of everything visible -- past it a moving part has left the rest),
`locked` (the solve fails first: a loop that cannot close, bisected to the
last value that solves and named by the mates in error) or `limit`
(another mate reaches its own range first, named).

**Pairs already clashing where the mate stands** -- a pin modelled
through its bore, a press fit asked by meshes -- are checked exactly once,
the first time the meshes put them up, left out of the rest of the search
and listed (`excluded`), so a standing clash does not end the range at
zero.

**The defaults are derived from the parts**: a probe a hair each way finds
what moves and the fastest point's travel per unit of the DOF (`rate_mm`,
per degree or mm). The step keeps that point under half the thinnest body
that moves or that the moving ones can reach (`thin_mm`, the least side of
each body's box) -- so no part passes through another between two steps --
and is at least the bound over 2000 steps; the bisection stops when the
point moves less than a thousandth of that thinnest body
(`resolution_*`). `step_deg` / `step_mm` state the step instead.

**Apply.** `apply: true` writes the range found as the mate's limits,
each end pulled in by `margin_deg` / `margin_mm`, as one undo step
(`ui::ApplyMateRange`, checked like any range edit first); an end that is
free has no value to write, and is refused naming it. Without `apply`
nothing changes. **In the GUI** the Edit Mate window's Limits section has
**Find range** (a cylindrical's **Find angle range** and **Find offset
range**): a `mate_range` job off the frame whose bar and Cancel stand in
for the button while it runs; then each end and what it hits, the pairs
left out, and **Set as limits**, the same write with no margin.

**One search at a time.** The search is a `mate_range` job: its worker
reads copies of the documents whose shapes are its own
([below](#background-motion-copies-share-no-shape)), and the collision
meshes it needs are built on the frame, on those copies, before it starts
(`ui::StartMateRange`). A second `mate_range` while one runs is refused,
saying so -- a `batch`'s too (`ui::MateRangeNow`). It searches the assembly as
it was asked: when the assembly or a part it reads changed meanwhile
(another client, the GUI, an undo), `apply` is refused writing nothing,
and an answer without it says so (`overtaken`)
([a landing that was overtaken](../ui/long-operations.md#a-landing-that-was-overtaken)).

**Cost**: the answer counts its `solves`, the pairs screened by their
boxes, the mesh checks, the exact checks, the pairs a seat answered
(`exact_reused`, [below](#a-seat-is-asked-once)) and the seconds. Each
pose's meshes are classified on every core and its booleans run on the
kernel's boolean workers, as a motion run's are. On the FS car's front
suspension (`suspension.lob`, 185 occurrences, 28 ball mates), when it was
first run:

| mate | moves | found |
|---|---|---|
| `rack` (slider) | 21 parts | ±25.75 mm: the rack's end met its own housing, inside its 36.07 mm stop |
| `lca_L` (revolute, under `heave`) | 51 parts | +0.00° (the damper's shaft into its spring's solid stand-in) .. −5.25° (the rocker meets `chassis_front`) |
| `rocker_L` | 51 parts | −0.02° .. +21.2°, the same two contacts |

The car's README states 34.8 mm of rack to lock and ±12° of wishbone
(T 2.5.1's ±30 mm); its studies run kinematics only, so neither contact
had been checked, and `interference` confirms both (clear at the limit, a
clash 0.05° or 0.05 mm past it). Every DOF of the corner finds the same
rocker contact at the same place, as a coupled mechanism should. The
damper's body and shaft, modelled overlapping, are left out as standing
clashes.

Each contact was then fixed in the car and the search run again, one
contact at a time, until the stated travel was clear (the car's README,
[mate ranges](../../generators/fs_ev/README.md#mate-ranges)): the
housing shortened, the spring made the app's `Spring` (a range search
leaves its part out, as a clash sweep does), and behind them a pivot
bolt's head on the rocker's outrigger, the pushrod's nut on the frame and
the damper's packer, each hidden until the one before it was gone. The
car's suspension stage now writes the ranges it finds into the mates as
their limits: `rack` ±38.82 mm (its stop at ±36.07 kept), `lca_L` −5.26°
.. +4.61° (the packer), `rocker_L` −18.87° .. +21.24°.

As an RPC it is a job like `motion_clearance`: the documents are copied and
every collision mesh built on the frame, the search runs on a worker, and
the call answers when it lands; inside a `batch` it runs in place.

#### A seat is asked once

A pair seated by design -- a pin in its bore, a rocker on its bearing, a
spherical bearing's inner ring in its race, a rod end's ring in its eye --
has meshes that pierce at every pose (a tessellated bore's facets cross
the cylinder in it), so the meshes send it to the boolean at every step,
and only the boolean tells the seat from a clash. On the car's suspension
that was nearly all of the search: ten bearing pairs took 98% of the
booleans of `lca_L` and none of them ever clashed. What the bodies' own
geometry proves now answers them instead (`src/core/MotionSeats.{h,cpp}`,
read-only on the shapes, asked on the search's own thread; an exact motion
study reads the same rules, [below](#clash-sweeps-what-a-check-costs)):

- **The same pose up to turns.** A solid of revolution is unchanged by a
  turn about its axis (`seats::RevolutionOf`: every face a plane square to
  one axis or a cylinder, cone, torus, sphere or surface of revolution
  about it, and every edge a circle about it, a seam or degenerate -- a
  face that is part of a turn ends on some other edge, and fails; a mesh
  body and a snap nose fail; thread regions, ring grips and fit bands are
  coaxial spans of a face, and turn with it). Each pose a pair's boolean
  found clear is kept (B's frame in A's); a later pose is the same
  question when B's axis -- B's frame, B not one -- lands where it stood at
  a kept pose after one turn about A's axis (none, A not one), to 1e-9 mm,
  the exact cache's tolerance on a relative pose (`seats::SameUpToTurns`).
  A rocker turning on its bearing is the first pose at every step.
- **A ball in its socket.** A spherical bearing's ring tilts as well as
  turns, so no turn makes one pose another. But the ring lies within its
  sphere's radius of the sphere's centre (`seats::BallOf`, bounded face by
  face, never sampled: a spherical face about that centre reaches its
  radius, a plane, cylinder or cone face lies within the hull of its edges
  and vertices, a circle's furthest point is closed-form), and the race
  keeps out of that ball (`seats::SocketClear`: its distance from the
  centre, `BRepExtrema_DistShapeShape`, at least the radius less the
  kernel's confusion, and the centre outside it), so about that centre it
  turns any way and never clashes. Asked once per pair, the first time it
  needs a boolean; from then on a pose that keeps the ring's centre within
  1e-4 mm of the socket's is clear. Not the 1e-9 of a pose: a ball mate's
  centre is solved to 1.3e-5 mm on the car's rod ends, and every step
  missed; off by a tenth of the exact check's fuzz (1e-3 mm, which it
  calls touching) the ring reaches no deeper, and the test holds the
  boolean to calling it seated there, tilted three ways.

A pair a seat answers is clear with no boolean, and, once its seat is
known, with no mesh check either; it is counted in `exact_reused`. A clash
is never reused (its centroid is in world space). Nothing else changes --
the steps, the step-back, the bisection, the pairs they ask -- and a pair
that is neither (a damper's shaft sliding in its body) is asked as
before, so the stops are the ones the booleans find: on the car's 13
ranges (the suspension stage's plan, limits cleared) every end's value,
`clash_at` and pair came out bit for bit the same, at 834 CPU-s and 126 s
of wall where it was 3566 and 718; `lca_L` 253 → 47 CPU-s, 2670 booleans
→ 124. What is left is the meshes of the pairs a seat does not answer and
the solves. `test_mate_range.cpp` holds a pin turning in its bore to the
bare hinge's booleans plus the one that found it seated, a D-pin (a flat
ground on it: no solid of revolution) to a boolean a step, and the seat
geometry to its answers on primitives.

### A mate on an imported face

An imported part names its faces and edges by their place in the file
(`<id>/b<k>/faceN`). A changed file, or a mesh recognised instead of kept
as facets ([interchange](../interchange/README.md#recognising-a-faceted-mesh)),
renumbers them. A mate resolved by name alone then landed, silently, on
whichever face held the number.

**The print.** A connector's face and snap edges carry the print a sketch's
projection of an imported element carries
([sketching](../sketching/README.md#projecting-an-imported-part)): its kind,
area or length, and centroid (`ConnectorAnchor::facePrint`, `snapPrint`,
`snap2Print`; v201, `fingerprint` beside the element in the file).
- **Taken.** A connector made now (`add_mate`, the Mate tool, a re-pick)
  takes the prints of the imported elements it names at its first solve
  (`TakePrints`). A face that is not an imported file's own (a feature made
  or moved it) needs none; its name follows its history as before.
- **Checked** every time the connector is resolved (`ConnectorLocalFrame`):
  - the element under the name is the one printed, and the mate solves;
  - **moved**: the one element of the import that matches is used instead,
    so the mate follows the face to wherever the file put it;
  - **gone**, or matched by **several** alike (two copies of a part in one
    file): the mate is refused, and its error names the element and what
    it was ("its face '1/b1/face6' is not the one it was picked on, a
    cylinder face of 47.12 mm² at (-50, -30, 3): the imported file has no
    such face now -- re-pick the connector").
- **What it costs.** A print is an OCC surface or curve analysis. Both what
  the element under a name is now and where a print went are cached per
  (part instance, part version), which only a regeneration moves, so a
  drag's solves pay a map lookup each. `test_mate_import_print.cpp` holds
  the solve of 24 printed mates to 1.25 times the same chain without prints.
- **Older files.** A connector read from a file older than prints has none,
  and takes none (`takePrints` false): its face may already have slipped,
  and printing it would bless that. It resolves by name as it always did
  until it is re-picked.

## Numbers that are expressions

An assembly's numbers may be expressions of the **project's** variables,
as a part feature's are ([variables](../variables/README.md#numbers-that-are-expressions)):
"the hinge opens to `lid_open`", a slide's travel `stroke / 2`, a limit of
`-swing .. swing`. `AssemblyDocument::VisitExprs` (in
`src/core/AssemblyExprs.cpp`) hands every one out as an `ExprSlot` with
its owner (`mate 'Hinge'`) and its path in the assembly's JSON
(`mates/2/limits/rotation/1`); evaluation, rename, the delete refusal and
the literals lint walk that one hook.

**What takes one.**

| owner | numbers |
|---|---|
| mate | `rotation` (its text in degrees, the value radians), `offset`, `dx`, `dy`; each limit's `min` and `max` (degrees for a rotation range) and the ball's `cone` |
| occurrence | each coordinate of `position`, on an occurrence nothing else places (a fixed one, or one no mate reaches; a mated one is where its mates put it, and binding it is refused); a flexible placement's pose of an inner mate, `rotation` and `offset` |
| relation | `ratio` (where it is the relation's own: not one made from teeth, a thread or a worm's hand, nor a cam's, a contact's or an intermittent relation's), `phase` (in b's unit, its text in degrees for a turn), each lift table entry's angle and lift, an intermittent relation's `step`, `period_deg`, `duration_deg` (not a Geneva's, which its slots set) and `start_deg`, a linear_n's `constant` and term `coefficient`s (a sum's and a table_2d's numbers are literal) |
| exploded view | each step's offset coordinates |
| motion study | `from`, `to` (degrees for a rotation), `samples` (a count: a fractional one is refused), `clash_deflection_mm` |
| sequence | `allowance_mm`, a step's `distance_mm` and `turn_deg`, a pose value |
| configuration | a mate override's held `rotation` (degrees as a text) and `offset` |
| FEM study | what [its own visitor](../simulation/README.md) visits |

Not bindable, each for its reason: ids; quaternions (an orientation, a
ball's rotation -- a ball's cone is); a rider's attach offset, derived
from its seat on every solve; a flexible placement's inner poses, which
its solve writes; tooth counts and the ratios they derive (the next
stage's); a freewheel's `lead`, which is history; a Geneva's slots; an
intermittent law's table; a sequence step's direction and path origin;
a motion study's `max_refine`; the clearance assertions an old file
holds, which open as requirements. `tests/test_assembly_exprs.cpp` writes
a sentinel through every slot and fails on a number in the file that is
neither visited nor on that list, so a new field has to choose.

**Scope.** Every assembly resolves against the project's variables; it
has none of its own. A lone assembly outside a project resolves against
an empty table, so an expression there is its owner's problem, naming
the variable it could not find, and an RPC that sets one is refused.

**Recompute.** `ui::SyncProjectScope` regenerates the parts, then runs
`assembly::EvaluateExprs` on every open assembly and re-solves one whose
values or problems changed, or that places a part the regeneration changed
([assemblies follow their parts](#assemblies-follow-their-parts)). A text that does not evaluate keeps its last
good value. A mate whose values then cannot stand -- a range upside down,
a value outside its range, a range that excludes where the mate stands --
keeps **all** its last good values and carries the reason as
`exprError`, which every solve puts into its `error`; a motion study
whose samples come out fewer than 2, or fractional, or whose deflection
cannot stand, the same. `set_variable`, `delete_variable`,
`rename_variable` and `set_table` answer them in their own `regen`:
`assemblies: [{assembly, failed: [{owner, id, error}]}]`, with `ok`
false while any stands. The texts are kept, so widening the variable
again applies them.

**Edits.** A solve that moves a mate writes the value and leaves the
text; the next evaluation applies it again. A value set by hand -- a
viewport drag, a field typed with a plain number, Rotate 90°, `derive`,
`set_mate` with a number alone -- is a number again: its text goes.

## Relations

A relation couples mates' degrees of freedom — `dof_b = ratio · dof_a +
phase` for gear, chain, rack, screw and linear; a lift table for a cam (or
the motion a CamProfile feature was cut for); the cam's own shape for a
contact relation, the follower standing where it first touches; a
one-way drive for a freewheel; a pawl for a click; one step a turn, standing
still between, for an intermittent relation (a carry); Σ cᵢ · dofᵢ = constant
over several mates for linear_n and an epicyclic train (Willis, and each
planet's turn on its carrier); and a third DOF driven from two, by a sum
or a table over both (a delivery valve following the camshaft and the
rack). In a mate tree it is enforced by propagation
before placement; inside a loop it is a residual row in the loop solve.
Dragging or `set_mate` on a member moves the others. The occurrence panel
lists, edits and makes them (Add relation). See
[relations.md](relations.md).

## Motion studies

A `MotionStudy` drives ONE mate DOF from `from` to `to` in `samples` steps
(default 48), solves at each sample, and checks every occurrence pair for a
clash (`clash_mode` `mesh`, the default, or `exact`). The definition is
document state; the samples and the collision table are its result, saved
beside it and keyed by the run's inputs (below). A study may
name the configuration it runs under (`configuration`: an id, 0 = base,
omitted = whichever is active).

A study starts with every part already seated, so it says nothing about
whether a part could be put there: that is `check_insertion` and the
`insertion` requirement ([insertion](../inspect/README.md#insertion)),
which slide a part from clear to its seat along its mate's axis, and the
assembly's [sequence](#assembly-sequences), which puts the whole assembly
together in order.

- The range is stored in the DOF's own unit (radians / mm); the RPC takes
  degrees for a rotation and converts once.
- The mesh check meshes each body at 0.2% of its bounding diagonal unless
  the study states `clash_deflection_mm` (v167). A running gap finer than
  that — print-in-place gears at 0.1 mm a side, where a 100 mm ring meshes
  at about 0.2 mm — has triangles coarser than the gap they decide, and can
  read either way; state a deflection under the gap. The stated one is what
  the triangles are cut to, on a copy of each shape so the document's own
  triangulation is untouched ([mesh mode](../inspect/README.md#mesh-mode)),
  and the run's `deflection_mm` reports the coarsest mesh it decided on.
  It belongs to the mesh check only: on an `exact` study it is refused, and
  `set_motion_study {clash_deflection_mm: null}` derives it again. The
  Motion window's Validate always checks exactly, so it has no field there.
- The mesh check calls two faces seated on each other, no triangle
  piercing another, `touching`: listed per sample under `touching` (and
  kept with a stored result, v180), not a clash, as exact mode calls the
  same pair
  ([touching is not a clash](../inspect/README.md#touching-is-not-a-clash)).
  Any overlap is still a clash, with one exception: a `contact`
  relation's cam and follower. They stand tangent by design, and on a
  curved flank the tessellations pierce at the tangency whatever the
  deflection (a concave flank's chords lie outside it: the woodcutter's
  bird cam read as a clash at 0.05 mm and at 0.001). Where the mesh calls
  that pair overlapping, the follower check's cuts across the width they
  share decide at the sample's cam angle and follower value: `touching`
  when the follower enters none of them by more than the contact
  tolerance, a clash when it does
  ([the follower check](relations.md#the-follower-check)). The two can only
  meet within that width, which is what the cuts span. An exact study
  asks the boolean, as for any pair.
- Samples are walked in order, each solve starting from the last, so a closed
  loop stays on the branch it is on — and the first sample is WALKED to from
  wherever the document has the driver, at the study's own spacing, as the
  scrub walks: a jump from a crank left at 180 degrees to 0 landed a
  slider-crank on its mirrored branch, and the whole run followed it there.
  Between samples every free joint is watched, and a step too coarse for
  its seed is re-solved finer ([branch jumps](#branch-jumps)). A sample
  that does not solve is reported unsolved with its residual, never drawn
  in the last good pose.
- A joint mate the motion pulls apart -- a weld between a part the
  mechanism moves and one it does not -- is reported per sample as a clash
  is: `joints_held_apart` and `held_apart` (the mate ids), with
  `samples_with_joints_held_apart` over the run. It is a check, not a
  failed solve ([holding mates](solver.md#holding-mates)): the sample is
  solved, and the study's `clean` does not count it.
- Pairs rigid to each other over the whole study — fastened, or carried by
  the same moving part — cannot be made to collide by the motion, so they are
  checked once, at the first sample, and skipped at every later one. The
  run solves every sample once, recording the placements, and that record
  decides which pairs move (the relative transform of two top-level
  occurrences changes at some sample); then every sample's checks run in
  one batch ([what a check costs](#clash-sweeps-what-a-check-costs)).
  The rigid check is always EXACT, whatever `clash_mode` says: a bolted
  joint's engaged thread and press fit are relieved only by an exact check.
  A clash
  found there is a standing clash: reported at sample 0 with `rigid: true`,
  listed again in `rigid_clashes`, left out of `seated_contacts` and
  `appeared`, and the study is not clean. The result says where the rigid
  pairs were checked (`rigid_checked_at_sample`), how many body pairs that
  cost (`pairs_rigid_checked`) and how many later checks were skipped
  (`pairs_rigid`); the table's last line says the same.
- Every clash says where it is, in the names `interference` uses: an exact
  check gives the overlap's `volume_mm3`, `centroid_mm` and
  `bbox_min_mm`/`bbox_max_mm`; a mesh check knows only that two bodies
  overlap and gives `within_min_mm`/`within_max_mm`, the region their boxes
  share.
- A mesh body (a scan, an imported STL) is matter like any other part, read
  off its triangles in both modes; an exact study weighs its overlaps by
  manifold to the tolerance `deflection_mm` reports, and a clash with an
  open scan has no volume
  ([mesh bodies in the contact checks](../inspect/README.md#mesh-bodies-in-the-contact-checks)).
- An exact check relieves what is meant to overlap — an engaged thread, a
  ring in its groove, a press fit
  ([designed overlaps](../inspect/README.md#designed-overlaps)) — and the
  run lists its press fits once per pair, the first sample that found them,
  as `press_fits` [{a, b, a_name, b_name, fit, interference_mm,
  max_interference_mm, volume_mm3}], saved with the result (v159). A mesh
  check relieves none and says so (`relieves`), except on a rigid pair,
  which is always checked exactly. A pair whose answer depends on more than
  its two shapes (a thread, a grip, a band on each side) is asked directly
  rather than from the [contact cache](#exact-contact-reuse-across-motion-runs),
  and the bands are inputs of the run's hash, so a tolerance edit makes a
  stored run stale.
- `run_motion_study` runs on a copy of the assembly, so the document is left
  where it was; `leave_at` (`"start"`, `"last"` or a sample index) poses
  the live assembly at a sample afterwards so the far end of the travel can
  be measured: the placements and moving mate values the run recorded there
  are written in and solved ONCE (`ui::ApplyMotionSample`; the reply's
  `left_solves` counts them), not walked to. `leave_at_deg` (a rotation
  study) or `leave_at_mm` (an offset study) leaves it at a driver VALUE
  between samples instead: the nearest sample's pose, then the one solve
  steps to the value from it, so a slider-crank lands on the branch the run
  found. A value outside the study's range, the other unit, `leave_at`
  beside it, or `leave_at` with `async` (there are no samples yet) is
  refused; a sample that did not solve has no pose to leave it in.
  `set_motion_pose {t}` scrubs (no undo step). `include_poses`
  returns every occurrence's placement and every moving mate's value per
  sample; a [mirrored](#mirrored-occurrences) occurrence's pose says
  `mirrored: true` (its bodies are S times its part's before the rigid
  placement).
- A run is answered from a stored one when its inputs hash the same
  (`motion::InputKey`: the definition, every occurrence and placement,
  every mate with its current value, relations, configurations and the
  placed parts' geometry, materials and size bands): `reused: true`,
  nothing computed,
  `recompute: true` to run anyway. So `run_motion_study {leave_at}` after
  a run costs one solve -- and so does every one after it: a pose left from
  the result's own samples re-keys the result to that pose
  ([studies as jobs](../simulation/README.md#studies-as-jobs)), so measuring
  at a dozen samples does not run the study a dozen times, while a scrub,
  a drag or any edit is an input again. The result is saved with the project
  (`motion/<id>-<slug>.result.json` with its placements in `.result.bin`,
  v153/v154) and read back when the assembly
  is opened or its tab comes up: current when its inputs hash as they did,
  stale otherwise, so a reopened project's exact run is not paid for again
  ([studies as jobs](../simulation/README.md#studies-as-jobs)). Within a
  session what makes it stale is likewise the content it reads
  (`motion::AssemblyDigest` of the assembly and each sub-assembly, the parts'
  versions, the study itself): another study, a route's setting or a label
  added to the assembly is not an input, and the runs stored stay current.
  `async: true` runs it as a job with an id
  (`job`), reported by `study_status {job}` and `motion_status`
  (`job`, `fraction`) and stopped by `cancel_study {job}`; it is cancelled
  when the connection that started it closes, unless `outlive_client: true`
  ([studies as jobs](../simulation/README.md#studies-as-jobs)).
- `export_motion` writes an animated GLB (metres, Y-up, 24 fps) and refuses
  when any sample is unsolved.
- `check_followers` reads a stored run for each contact relation: whether
  the follower stays on its cam, its pressure angle, the motion against the
  cam's design, the speed gravity loses it at, and at a speed the force at
  each contact and the torque the shaft needs
  ([the follower check](relations.md#the-follower-check),
  [contact forces](relations.md#contact-forces)).

Code: `src/core/MotionStudy.{h,cpp}`, `src/remote/RemoteMotion.cpp`,
`src/ui/MotionActions.cpp`.

### Holding a second mate

A study drives one mate; `holds` (v289) holds others at a value for its
run: `add_motion_study` / `set_motion_study {holds: [{mate, path?:
[placement], value_deg | value_mm}]}` -- a rack at full lock while the
wheel heaves, with no configuration made for it. Each hold is written and
held on the run's copy as a configuration's hold is (on the study's
configuration, or one made for the run), so the samples are the ones a
configuration holding the same mate gives, and the document is not
touched. `holds: []` holds none. Refused, each naming what can be held
(`motion::WhyNotHold`, also checked when the run starts):

- a mate that is gone or has no such DOF (`value_mm` on a revolute);
- the study's driver;
- a mate that does not move in the run: both its sides fixed, out of the
  configuration, or inside a placement that is not flexible or folded into
  it;
- a DOF the study's configuration, or the placement's own, already holds;
- the same DOF held twice.

**In the Motion window** each hold is a row under the driver: the mate by
name ("Pump / camshaft" inside a flexible placement), its value in its
own unit (deg or mm, an expression allowed), and Remove. **Hold** adds
any mate that turns or slides -- a cylindrical as its turn or its slide --
held where it stands now. Every change goes through `ui::SetMotionHolds`
(`src/ui/MotionActions.cpp`), one undo step, checked by `WhyNotHold` as
`set_motion_study` checks it: a refusal changes nothing and its words stay
under the rows until the next change, and a hold that no longer stands
(its mate deleted) says why on its own row.

A check over several such studies takes them all
([over several studies](../requirements/README.md#over-several-studies)).

### Nearest approach over a motion

`motion_clearance {study | studies, within_mm, of?, against?, except?,
mode?: mesh|exact, limit?}` answers what comes nearest to what over a
run, with the gap in mm, where a study's clash check says only clash or
clear (`src/core/MotionClearance.{h,cpp}`). `of` and `against` are
lists of occurrences, each an id or an id chain (`12`, `"2/17"`): `of`
defaults to every leaf that
moves over the runs, `against` to every visible leaf; `except` is a list
of chain pairs left out. A leaf is a part at the end of its chain, a
moving part inside a flexible placement included, placed where each
sample put it (`motion::MovesOver`: `route::PosedAt` then `Flatten`).

- **Rigid pairs drop out**: a pair whose relative transform never
  changes over the samples is not measured, by the rule the clash check
  uses (`pairs_rigid`).
- **Broad phase**: each leaf's box at each sample; a pair is measured
  when its boxes come within `within_mm` at some sample.
- **Narrow phase**: the meshes' distance at the samples nearest first,
  each bounded by the pair's best so far; `exact` asks the kernel at the
  samples whose mesh floor can still hold the minimum, as a clearance
  requirement does. A pair that overlaps is a clash with its volume, never
  a negative gap.

The answer is `pairs [{a, b, a_name, b_name, gap_mm | clash +
volume_mm3, study, sample, driver_deg | driver_mm}]`, clashes first then
nearest first, up to `limit` (10), with `pairs_within`, `pairs_screened`,
`pairs_measured`, `pairs_rigid` and, in mesh mode, `deflection_mm`.

**It is a job** (`motion_clearance`, `ui::StartMotionClearance`), and the
call waits for it parked, the frame running on
([requests that wait](../architecture.md#requests-that-wait)): a study
whose result is missing or stale is run first, each as a `motion` job of
its own (kept as the study's result, as `run_motion_study` keeps it),
then the leaves are gathered on the main thread -- the bodies copied --
and measured on a worker. Cancelled (`cancel_background_job`, or the
bar's Cancel), nothing is answered and a study run it started is
cancelled too. Inside a `batch` it runs in place. The Motion window's
**Nearest approach** is the same job for the study in front, asking what
the controls above its button say (`AppState::motionNearest`): Of and
Against (every moving part and every visible part, or one occurrence
each), Within (a tenth of the visible assembly's size until a distance is
typed; Auto goes back to it, `ui::MotionNearestWithinMm`), Pairs (5) and
Exact. It measures at the study's samples, which the window's Samples
field sets (one undo step, the run dropped, as `set_motion_study
{samples}` does). Its bar stands in place of the button while it runs, and
the nearest pairs (gap or clash, the sample and the driver) are under it
once it lands (GUI test `assembly/nearest_approach_asks_what_the_window_says`).

Refused: a study it
does not have, one that cannot run, an unsolved sample, a chain that does
not resolve or places no visible matter, and a request where nothing named
moves relative to what it is measured against. An occurrence that places no
matter but a [reference envelope](#reading-an-envelope) is measured as that
envelope when named in `of` or `against`, and is never in either default;
`exact` mode refuses a mesh body, naming it. The `motion_clearance`
requirement kind holds the same measure with a bound
([nearest approach](../requirements/README.md#nearest-approach-over-a-motion)).

### Branch jumps

Each sample's solve starts from the last, and a step too large for that
seed can land on a mirror branch that closes every loop exactly: the Jansen
leg at 45 degrees a step does, at 360 degrees
([coupled loops](solver.md#coupled-loops)). Its residual is zero, so the
solve cannot tell. So the run watches every coordinate the loop solve
CHOOSES (each moving mate's rotation and offset, `motion::Run`'s
`BranchWatch`) -- not the driver's, and not one a relation sets as a
function of another (a gear, a cam, an intermittent, a screw, a member of a
relation over several mates, the driven DOF of a sum or a table_2d), walked outward from the driver as
propagation walks it. Those have no branch to flip to: a tangent cam's
follower leaving its base circle after a dwell changes its rate at once,
and that is the lift table, not a jump (`tests/test_motion.cpp`, a cam
follower at 22.5 degrees a step).

- **The rate.** Along a branch a coordinate's rate, its move per unit of
  the driver, changes smoothly. A step whose rate for some coordinate moves
  by more than half that coordinate's largest rate so far (or of a tenth of
  the fastest coordinate's, for one that has barely moved) is re-solved
  from where it started at half the step, then halved again where needed,
  down to the study's `max_refine` halvings (default 6: a 64th of the
  step; 0 refines nothing). Where the rates hold again the steps grow back.
  The sample is the continued pose, marked `refined`, and the run counts
  them (`refined_samples`). The first step of a run, with no rate yet, is
  taken from the finest step up.
- **The jump that stays.** At the finest step the change is asked again
  scale by scale: the rate over the step against the rate over the same
  step back from where it started, and the same at twice the step. Along a
  branch the change is the curvature times the step and halves with it (a
  knee near straight, a slider at its dead centre); across a flip it
  doubles; at a kink, where the linkage passes a singular pose, it keeps
  two thirds or more in one of the steps either side. A change that keeps
  more than 0.6 of itself is a jump: the sample carries `branch_jump`
  {mate, name, path?, dof, its move and the move its rate gave, the driver
  value and the step}, the run counts `branch_jumps`, the table says
  `BRANCH JUMP`, the verdict says "Jumps branch at sample N", and the study
  is not clean, as an unsolved sample is not.
- **What it finds**: the Jansen leg at 45 degrees a step comes back on its
  built branch at every sample, with 6 of its 9 samples refined; at 2
  degrees nothing is refined. A parallelogram four-bar driven through its
  dead point, where all four links lie in line, leaves it as an
  anti-parallelogram, and the sample there says so: a mate that turned at
  the crank's rate stops (`tests/test_motion.cpp`, "A four-bar driven
  through its dead point reports the branch jump").
- **What it cannot find**: a linkage passing a singular pose where the two
  branches cross with the same rates (a Grashof change point whose knee
  goes straight through) changes branch without a change of rate. A
  generator that cares which branch it is on still checks it, as the
  Strandbeest checks its knees' signs.
- **What it lets pass.** A coordinate whose change of move over the step is
  within what a loop's solve leaves open -- 1e-3 mm (the loop's closing
  tolerance) for a slide, 1e-4 rad for a turn -- is the solve's leftover,
  not a branch: a link moved by a cam's rise starting from rest moves by
  less than that over the first fine steps. And where a coordinate a
  relation sets changes its rate at once over the step -- a cam's
  follower dropping off a snail's step and landing, an intermittent's
  window opening -- the loop it drives changes rate with it: that is the
  input's kink, not a branch, and the step neither jumps nor raises the
  loop's largest rates (generators/woodcutter: the axe's lever, swung down
  by its rod's drop; `tests/contact_loop_smoke.py`).

### Tracing a point

What a linkage is for is usually a PATH: a walker's foot, a coupler point,
a follower's tip. `run_motion_study {study, trace: [{name, occurrence,
point_mm}]}` follows each named point, given in its occurrence's own (part)
coordinates, through every sample, from the poses the run already solved
(`motion::TracePoints`); inside a flexible placement the point's occurrence
is `path: [placement, occurrence]`, a moving one. The reply's `trace` gives
each its `points_mm` (world mm, one per sample), `min_mm`, `max_mm` and
`extent_mm` over the solved samples, and `unsolved_samples`. A sample that
did not solve has `null` there, never the last good point. `motion_status
{study, trace}` traces a stored run, which is how an `async` run is traced
(`trace` with `async` is refused: there are no samples yet).

The trace is asked for, not stored: it costs no format and no rerun, since
a stored run with the same inputs answers it. It is checked before the run
(an unknown occurrence, an empty or repeated name, a path into a placement
that is not flexible, each refused naming what there is), and an inner
occurrence that does not move inside its placement, which the run records
no pose for, is refused after the run and before `leave_at` moves
anything. The hinge box, the carburettor and the Strandbeest read their
paths this way (`tests/test_motion.cpp`, `tests/motion_smoke.py`). The
Motion window does not draw a path: a trace is a request parameter with no
definition in the document for the window to show.

A number read off the run — an angle between two links, a distance, a
point's coordinate, a mate's value, as a function of the driver or of
another such reading, and its value, slope or span — is `motion_value`
over a stored run, and the requirement kind of that name holds one so it
is read again whenever the mechanism changes
([motion values](../requirements/README.md#motion-values)).

### Motion video

`export_motion_video {study, path, format?, width?, height?, fps?, frames?,
quality?, async?}` films a study: the file to put in a README, send to
someone or attach to an issue. `export_assembly_video` films an assembly
sequence the same way ([playing and filming a sequence](#playing-and-filming-a-sequence)):
the capture, the encoder and the job are one, and only the poses differ
(`VideoPoses`: a study's run, or a sequence's timeline).

- **Formats.** `mp4` (H.264), `webm` (VP9) and `gif` (one palette for the
  whole animation, from ffmpeg's palette pass) are encoded by **ffmpeg**, run
  as an external program found on PATH (`ffmpeg.exe` on Windows); `png`
  writes `frame_0000.png`… into a FOLDER and needs nothing. Omitted, the
  format is the path's extension.
- **Refused, never substituted**: an unknown format or quality, a path whose
  extension disagrees with `format`, `png` given a file rather than a folder,
  an odd width or height for mp4/webm (4:2:0 colour), fewer than two frames,
  a study that cannot pose (`why_not`) or whose run of its poses does not
  solve, no renderer to be had (a `--headless` instance refuses it as
  `no_renderer`), and a
  missing ffmpeg — "export_motion_video format mp4 needs ffmpeg on PATH;
  install it, or use format png". `ping`'s `features.ffmpeg` says whether it
  is there, so a test or an agent can gate on it. When ffmpeg itself fails,
  the refusal carries the last lines it wrote on stderr.
- **Poses: what Play shows.** The video plays the study as the Motion
  window's Play does: the run's samples at 24 a second
  (`kPlaybackSamplesPerSecond`), each frame the playback's own blend between
  the two samples either side (positions lerped, orientations slerped), so a
  49-sample study is a two-second video. The poses are the stored run when
  playback could show it (fresh, solved, not cancelled); without one the
  export makes its own — the study run without collision checks, on a
  worker, and NOT stored as the study's result (`PosesToPlay`). It needs no
  run, and the document is never posed: the frames are shown through the
  playback's pinned poses (`ShowMotionPoses`), which is display-only, so the
  assembly is where it was afterwards and an edit made during an async
  export survives it. Playback is stopped first; the viewport shows the film
  going by and returns to the document's placements at the end.
- **Frames: what the viewport draws.** Each frame is the viewport's own
  render of the model (`AppState::beginFrameCapture`): the mesh, field and
  outline renderers at the viewport's settings — MSAA, shadow map, SSAO,
  outline widths — and none of the overlays (sketches, datums, gizmos,
  handles, selection or hover tints, panels), from the current camera at
  `width` x `height`. It is NOT supersampled: a 2x capture averaged down drew
  the outlines lighter and the ambient occlusion at four times the pixels,
  which is the picture the app does not show. Headless, a frame on a sample
  is the screenshot of the assembly posed there, pixel for pixel
  (`motion_video_smoke`); windowed, it is the viewport re-rendered as the
  frame loop draws it, apart from the SSAO noise tiling from another origin
  (`assembly/motion_video_frames_are_the_view`, `captureViewport`).
- **Streaming.** A job of kind `motion-video` in `background_jobs`. Showing a
  pose and capturing it need the renderers, so they are the job's main-thread
  slice (its `finish`): each slice aims the renderers at the video's size,
  streams frames for up to 100 ms and aims them back, so the windowed app
  keeps drawing its progress. The readback is PIPELINED
  (`render::FrameStream`): one target made once, three slots each with its
  own command buffer, fence and host-cached readback buffer, and the slot is
  the frame index the renderers record with — frame N+1 is posed and
  recorded while N renders, and N is read back only when its slot is needed
  again. An encoder thread turns each frame into RGB and writes it — into
  ffmpeg's stdin, or a PNG — behind a queue six frames deep (counting those
  on the GPU). No temporary frames are written for a video. Cancel stops
  after the frames in hand and deletes the partial file. Synchronous by
  default (the answer is the file's `bytes`, `frames`, `fps`, size and
  `seconds`); `async: true` returns at once and `motion_video_status` reads
  the outcome.
- **Encoding.** mp4 is x264 (`-preset medium -profile:v high`, `+faststart`),
  webm VP9 (`-b:v 0 -row-mt 1`), both 4:2:0 converted with the BT.709 matrix
  and tagged BT.709, limited range — what a player assumes of an HD video
  (ffmpeg's own default converts with BT.601 and tags nothing). `quality`
  `low|medium|high` is x264 CRF 23/18/14, VP9 CRF 36/30/24, a GIF palette of
  64/128/256 colours.
- **Defaults** come from what is exported: the size is the viewport's in the
  pixels it is drawn with (its size times the framebuffer scale, rounded
  down to even for mp4/webm), `fps` 60, `frames` as many as Play takes at
  that rate (`(samples - 1) / 24` seconds, both ends included), `quality`
  medium. `frames` given spreads the study over that many frames.
- **Speed.** On the OM615 (332 occurrences, 49 samples, 1280 x 720) the
  export is about 3.3 s for 121 frames, of which about 2.4 s is the
  collision-free run of its poses; the frames themselves stream at over a
  hundred a second. It was 49 frames in about 21 s, each a scrub solve and a
  one-shot capture.
- **GUI.** "Export animation…" in the Motion window, under "Export GLB…",
  opens a save dialog whose file type picks the format (a `.png` pick writes
  the frames into a folder named after the file); while it runs the button is
  its progress bar and Cancel.

Code: `src/ui/MotionVideo.cpp`, `src/render/FrameStream.{h,cpp}`, the
capture in `src/app/main.cpp` (`ViewportFrameCapture`),
`src/common/ChildProcess.{h,cpp}` (PATH lookup and a child fed on stdin:
`posix_spawn`, or `CreateProcessW` on Windows).

## Display poses

`set_display_pose` draws the active assembly at mate values and placements
the caller gives, without touching the document: no edit, no undo step,
not dirty, nothing saved. It is what a film made of stills wants -- each
frame a steering angle, four suspension travels, a body's place and the
wheels' turn -- where posing the document with `set_mate` and
`set_occurrence_transform` costs an undo snapshot, a solve, every route
re-solved and the document dirtied, per frame.

```
set_display_pose {
  occurrences?: [{path: [ids], transform: {position (mm), orientation | rotate}}],
  mates?:       [{path?: [ids], mate: id, rotation_deg | offset_mm}],
  spins?:       [{path: [ids], angle_deg, axis: "x"|"y"|"z", about?: [ids]}],
  clear?: true }
```

- **Paths** start at the active assembly. A mate's `path` is `set_mate`'s:
  empty for the active assembly's own mate; ending at a flexible placement,
  that placement's pose of a mate inside it; through a rigid sub-assembly it
  reaches into it -- from a scene that places the car rigid, `[car,
  susp_front]` names the steering rack inside the car's flexible front
  suspension. An occurrence's `path` ends at it; only one nothing mates, or
  a fixed one, is placed (what its mates place is posed through them).
- **Solved on copies.** Each assembly a value reaches is copied and solved
  once (`ui::SetDisplayPose`, `src/ui/DisplayPose.cpp`), deepest first so a
  host solves against its posed insides, with every value given pinned
  while the loops close (`assembly::Driven::more`; `set_mate` pins the one
  it sets). The active assembly is then flattened against the copies and every
  leaf's world kept in `AppState::displayPose`. An assembly asked exactly
  what the pose shown asked of it takes that solve
  ([below](#a-pose-that-repeats-a-solve)).
- **Drawn everywhere a leaf is drawn**: `DrawnLeafWorld` (the raster sync),
  `PushOccurrenceLive` (matrices only, no re-tessellation),
  `DisplayMatrix`, and the path tracer's scene, so a quick and a path still
  both show it. The first pose resyncs once; the next ones push matrices.
- **Spins** turn a placed part about an axis of its own part frame (or of
  `about`'s) through that frame's origin, after the solve: how a wheel
  fastened to its upright turns. What [rides on](../parts/README.md#attached-and-mated)
  a spun part turns with it, so a leaf turned by two spins (named, and
  riding another named) is refused rather than turned twice. On the Formula
  Student car the rim, wheel centre, tyre, hub and disc share one frame with
  the axle along its Z, and the wheel bolts and nuts ride them: a wheel is
  five spins of one angle about `z`.
- **Relations still speak.** A value a relation disagrees with is settled
  as `set_mate`'s solve settles it, and the relation's error is in the
  answer's `solved[].errors`, counted in `errored_mates`.
- **Routes are drawn, never written.** A hose or cable is a part written
  from its solve; a pose moves only what is drawn of it
  ([below](#routes-at-a-display-pose)). The answer's `stale_routes` names
  each route whose nodes the pose moved against the assembly holding it,
  how far (`moved_mm`), and how it is drawn.
- **Springs follow it.** A spring or damper whose ends the pose moves is
  drawn stretched between them ([below](#springs-at-a-display-pose)); the
  answer's `springs` names each.
- **Where it draws a thing** is `frame {occurrence, displayed: true}`: the
  frame of a top-level occurrence, or of a part at any depth by its path
  (with `frame` or an element, that anchor's), where the pose draws it. With
  no pose shown it is refused rather than answered from the document.
- **How long it lasts**: until the next `set_display_pose` (each replaces
  the pose whole), `{clear: true}`, a tab switch, or any document's version
  moving (`DropStaleDisplayPose`, called by every renderer sync): an edit is
  drawn as the document has it, never under an old pose.
- **Refused, changing nothing**: no assembly tab, an unknown path (naming
  what the level holds), mate (naming the mates with a value) or part, a DOF
  the mate lacks, a value outside its range or held by a configuration, a
  placement its mates decide or inside a flexible placement, a route's
  part, two paths reaching one shared sub-assembly document, an unknown
  key, `clear` beside anything.

`tests/display_pose_smoke.py` holds a display pose to `set_mate`'s pose
pixel for pixel, from the assembly's tab and from a tab above it, and checks
the document, its dirty flag and its undo are untouched.

### Routes at a display pose

`routes` says how the routes a pose moves are drawn
(`ui::DisplayPoseRoutes`, `src/core/RouteCarry.h`); none of them changes a
route, its run or its part, and nothing that checks a route -- its
clearance, bend and length rows, `route_report`, a `route` requirement --
reads what is drawn.

- **`carried`, the default.** The route's last run carried by its nodes.
  Each node's placement in the document and at the pose (the frame its
  stop or via is held in, resolved on the document and on the posed copy)
  gives a rigid move, and each point of the run takes a blend of the moves
  of the nodes either side of it along its branch: the rotations slerped
  and the moved points mixed by a smoothstep of the arc length between
  them. A stop's end and its stub move rigidly with the stop, a clip on
  the frame holds, and the span between bends smoothly; the length is not
  held. The route part's tessellation is moved with it: each vertex bound
  once to its nearest point of the run, its offset turned as the run turns
  there, so the tube keeps its section. The binding is kept while the run
  and the tessellation are the same, so a frame pays only the move.
- **`solving`.** Carried, and each such route solved at the pose off the
  frame (`ui::RouteLiveSolver`, as the [live re-route of a
  drag](routing.md#in-the-gui): the posed copy resolved; a route keeping a
  clearance against the posed bodies, with the routes before it as their
  document runs). When a run lands for the pose still shown, the
  tessellation is carried onto it instead: each point to the same share of
  the new run's length, its section turned by parallel transport from the
  first node's move. A run asked for a pose since replaced is dropped (the
  solver is cleared at each pose, and a result is taken only for the
  resolution asked for the pose shown). Runs land at the next renderer
  sync -- before every frame and every capture -- or for a waiting call.
- **`solved`.** The same, the call answering once every run has landed:
  parked ([requests that wait](../architecture.md#requests-that-wait)),
  in place inside a `batch`. Refused, the pose left shown, when another
  pose replaces it meanwhile.
- **`kept`.** The last run, where the document has it.

Each row of `stale_routes` says `drawn` (`kept`, `carried` or `solved`),
`solving` while a solve is still coming, and `end_gap_mm`: the farthest a
stop of the run as drawn stands from where the pose puts it. A route
without a run (in error) is drawn as kept and has no gap. Not carried: a
node on a part a [spin](#display-poses) turns (the spin comes after the
solve). A spring's or damper's part is not a route: it is
[stretched](#springs-at-a-display-pose).

On the FS car, posed as a race video poses it (the car placed, the rack
and four lower arms set), 18 routes move up to 83 mm. Kept, their stops
stood up to 83 mm off what they attach to; carried, within 0.03 mm (the
offset the document's own run has at one stop), and solved within
0.002 mm. A carried pose took 0.18-0.19 s where a kept one took
0.12-0.14 s, and the still after it no longer: the first pose binds the
routes' tessellations (in chunks over the cores) and places every leaf; a
pose after it moves only the route tessellations and swaps their
instances onto them (`MeshRenderer::SetInstanceAsset`), each copy taking
the outline's edge adjacency its tessellation was given once, with its
triangles' normals and centres anew. Solved, a pose took 0.19-0.23 s
after the first (3.9 s: the posed bodies flattened and meshed for the
routes keeping a clearance); at full lock or full travel two to four of
the 18 do not build at the pose (a fold) and stay carried.

`tests/test_route_carry.cpp` holds the carry and the binding;
`tests/test_display_pose_routes.cpp` a hose's moved end on its stop,
carried and solved, with the document untouched, and a solve overtaken by
another pose never drawn; `tests/display_pose_smoke.py` the same over RPC.

### Springs at a display pose

A [spring](#springs) writes its part at the length its ends stand at in
the document, and the part's occurrence is fixed in the assembly holding
it. A pose that moves the ends -- a suspension's travel moving a coilover's
rocker -- draws the part stretched instead, as motion playback does: placed
at end a with Z toward end b where the pose puts them, and scaled along Z
by the length there over the length the part is built at (read off its
features, `ui::SpringPartLength`). `StretchSprings` in
`src/ui/DisplayPose.cpp` does it after the flatten, for every spring of
every assembly the pose draws -- the active one and each sub-assembly,
flexible or rigid -- from the posed leaves' and placements' worlds; only
the leaf's matrix changes, so the next pose pushes matrices as before and
nothing is written: the spring, its part and its placement stay as the
document has them. The coil's wire is scaled with it (thinner along the
axis when stretched, as in playback), and a damper's body stretches with
its rod.

The answer's `springs` names each spring whose drawing changed: `path`
(the assembly holding it), `id`, `name`, `length_mm` at the pose,
`built_length_mm`, `drawn` (`stretched`; a torsion spring's coil
`turned` with its hinge's a side) and `error` when it stands solid or past
its maximum there -- it is drawn at that length all the same. Kept, as the
document has it, with `error` saying why: one under a mirrored
sub-assembly, one whose end does not resolve or is not drawn. Not
followed: an end on a part a [spin](#display-poses) turns (the spin comes
after).

On the FS car (four coilovers in the two suspensions, posed through the
car's flexible placements of them) the stretch takes 1.5 ms of a pose
(3.2 ms at most, over sixty poses of a film's shape at 0.33 s each), and
the still after it costs the same.
`tests/test_display_pose_springs.cpp` holds a spring stretched at the
active assembly and inside a flexible sub-assembly, the document, the
part and its placement untouched.

### A pose that repeats a solve

Nearly all of a pose's cost is its solves and the routes they move: on
the FS car, posed as a film poses it, 0.29-0.31 s with the rack's and the
four arms' values and 0.014 s with only the car's placement and the
wheels' spins. A pose that asks an assembly exactly what the pose shown
asked of it -- the same values and placements, the same of every assembly
inside it, and no document changed since (the key is hashed in
`PrepareDisplayPose` and kept with the pose, `DisplayPose::solved`) -- takes
that solve instead of solving again, and its row in `solved` says
`reused: true`. Its routes are drawn as the pose before drew them, their
moved tessellations and GPU assets kept, when `routes` is the same and
none was still solving. What changes around it is posed as usual: the
placements and spins of the assemblies above it, and the camera.

So the sub-frames of a film frame, which move the car and turn its wheels
but keep its suspension's values, cost a still each and almost no pose: on
the car a reused pose takes about 0.03 s, and a frame of four sub-frames,
each with a 960x540 quick still, 1.02 s against 0.46 s for one.
`render_still {sub_frames}` takes a whole frame's poses in one call and
writes their mean ([motion blur](../rendering/still-render.md#motion-blur)).
A cleared pose, a tab switch and any edit drop the kept solves with the pose.
`tests/test_display_pose_springs.cpp` holds a repeated value reused while
the machine holding it moves, and a new one solved;
`tests/test_display_pose_routes.cpp` a repeated value's route drawn with
the tessellation the pose before moved.

## Swept volumes

The space moving parts pass through, as geometry to design against: a
panel's opening round a suspension, a housing round a crank, a keep-out
round a steering wheel. A `SweptVolume` feature in a part
(`add_feature {type: SweptVolume, assembly, studies, of, frame?,
clearance_mm?, resolution_mm?, reference?}`) makes one mesh body: the union,
over the runs of the assembly's motion `studies`, of the occurrences `of`
(ids or id chains `"2/17"`, as requirements name them) at their poses.

- **The frame.** By default the assembly's: the body stands where the
  motion is, so the part is placed at the assembly's origin to see it there.
  With `frame` an occurrence (an id or a chain), every pose is taken
  relative to it: the sweep of a crank in its housing's frame is the space
  the housing must leave free, and with `frame` the occurrence that places
  this part the body lands in the part's own coordinates, ready to cut from
  or sketch against. A frame that is, or holds, a swept occurrence is
  refused: in its own frame it does not move.
- **Between samples.** The relative motion from one sample to the next is
  one screw; poses are added along it until no point of the body's box
  moves more than a cell (`motion::ScrewStepCount`), so three samples of a
  quarter turn sweep what nineteen do. Several studies are their union;
  poses are never interpolated from one run into the next. A sample that
  did not solve is refused, naming it: an unsolved pose is not the
  mechanism.
- **The field.** At each grid node, the least signed distance to the body
  over the poses -- the node carried into the body's frame per pose and
  asked of one `mesh::Bvh` within a band, signed by the winding number --
  and the envelope is its level set at `clearance_mm` (default 0, the swept
  surface), contoured by `mesh::Contour` as the
  [Cradle's](../modeling/README.md#cradle) pocket is. `resolution_mm`
  defaults to a hundredth of the envelope's box diagonal; a grid past the
  memory bound a Cradle's is held to (2 GB, `mesh::PocketBytes`) is refused,
  naming the resolution that fits. The report states `deviation_mm`, the
  worst the envelope stands off the true swept surface: the grid's
  (half a cell's diagonal), half a step between poses and the coarsest
  body tessellation. It is a bound; on a smooth sweep the surface lands
  within a tenth of a cell of the true one.
- **A reference body by default**: drawn and measured, left out of mass,
  BOM, FEM and export. `reference: false` makes it the part's matter (a
  keep-out to cut with a mesh Boolean).

It crosses a document boundary as a [Derived](../modeling/derived.md) copy
does. Regeneration never reads the assembly: the swept bodies' triangles
(each at its own derived deflection) and their poses relative to the frame
are a SNAPSHOT, a document asset `swept-<key>.bin`
(`motion::EncodeSwept`), taken by `add_feature`, by `modify_feature` when
what it sweeps changes, and at the project's
[gates](../modeling/derived.md#copies-that-keep-up) (`ui::RefreshLinks`),
which retake it when what a take reads has moved -- the studies' input
keys, which cover every mate value, the study's range and every placed
part -- and answer `links_updated` when the snapshot changed. A study whose
stored result is not current is run there, on the main thread, without its
clash check (the poses are all a sweep reads; the run is kept in the
session by its inputs, never installed as the study's own). A take that is
refused fails the feature with the reason rather than keep an envelope of
a motion that is no longer the assembly's; a sweep of the part it lives in
is refused, since its envelope would be swept the next time. Execute builds
the field from the snapshot -- a [heavy
feature](../ui/long-operations.md#heavy-features): off the frame past its
estimate, with progress and cancel, keyed by the snapshot so an unchanged
motion rebuilds nothing.

The farthest reach without a body is a number: `motion_value`'s `extent`
reading ([motion values](../requirements/README.md#motion-values)).

### Reading an envelope

An envelope is read where it is placed: a part holding a swept volume,
placed in the assembly at the frame it was taken in, is the space the
motion needs, and the assembly's checks measure against it.

- **Clearance.** A `clearance` requirement, `contained_in`,
  `check_containment` and `motion_clearance` take a mesh body on a side in
  mesh mode: the gap is `mesh::Bvh`'s distance between the two sets of
  triangles (`collide::MeshBodyDistance`; a B-Rep side as its cached
  tessellation, whose deflection is the answer's tolerance), 0 when one
  lies inside the other, and a containment in a closed mesh is decided by
  its winding number (`meshmeasure::Containment`). `exact` mode refuses a
  mesh body by name (`meshmeasure::ExactRefusal`): its triangles are its
  geometry, there is no B-Rep to be exact about.
- **Clashes.** `interference` and `contact_report` read a mesh body off its
  triangles, and so does a motion study's clash check
  ([mesh bodies in the contact checks](../inspect/README.md#mesh-bodies-in-the-contact-checks)):
  an envelope made matter (`reference: false`) clashes with what enters it,
  to `tolerance_mm`.
- **Named, never by default.** A reference envelope is not matter: an
  occurrence that places none is measured as its reference envelopes (hulls
  and mesh bodies, `assembly::IsReferenceEnvelope`) when a side names it
  (`interference` too),
  and no default -- "everything that moves", "every visible leaf" -- takes
  one, so an arm is never measured against its own envelope.
- **`reference: false`** makes the envelope matter, so a mesh Boolean cuts
  it from a block: the sweep of a pin in the block's frame, grown by a
  clearance, leaves the slot the pin runs in.
- **On a sheet** a mesh body draws as its outline, in the phantom line
  type ([drawings](../drawings/README.md#mesh-bodies)).
- **The tool.** *Swept volume* on the part toolbar opens on the first
  assembly with a motion study, all its studies, what their driving mates
  move (not this part, not a fixed occurrence) and the assembly's frame;
  the window picks each, and the frame among the occurrences. The
  clearance defaults to the part's print gap a side (half its `Gap`
  allowance at the swept bodies' size) when the part has a print process,
  else none. With no assembly the window says so and Accept stays off
  ([defaults](../ui/tool-sessions.md#defaults-and-refusals)).

Tests: `tests/test_motion_sweep.cpp` (a mesh box's distance to a B-Rep, to
another mesh and from inside; containment and its open-mesh refusal; a
mesh's outline), `tests/swept_clearance_smoke.py` (the slotted block, a
clearance requirement reading `measure`'s gap, exact refused, the arm in
its envelope, the defaults leaving it out, the sheet's outline), the
`defaults/swept_volume` GUI case.

Code: `src/core/MotionSweep.{h,cpp}` (collecting, the screw, the plan, the
field, the snapshot's bytes), `src/core/features/SweptVolumeFeature.{h,cpp}`,
`TakeSweep` and the gate's `RefreshSweeps` in `src/ui/DerivedActions.cpp`.
Tests: `tests/test_motion_sweep.cpp` (a sphere on a turning arm against
the torus segment, Pappus and the distance to its arc; a block on a slider
against the stretched block, nine samples and three; a still part in a
moving occurrence's frame; the refusals; the snapshot's bytes; the feature
from its file form; `extent` against a turning bar),
`tests/swept_volume_smoke.py` (an arm's sweep through the solver, the gate
retaking a changed range and taking nothing when nothing moved, the
refusals).

## Mate reactions

What a mechanism carries where it stands: `mate_reactions` puts loads on
the posed assembly and answers, per mate, the force and moment it carries,
so a part study or a bolt check reads its loads from the document rather
than from statics done by hand at one pose (`src/core/MateReactions.{h,cpp}`,
the RPC in `src/remote/RemoteReactions.cpp`). It changes nothing.

- **Bodies.** Every top-level occurrence is a rigid body; the fixed ones
  are ground, and an assembly with nothing fixed is refused (nothing reacts
  the loads). A mate between two fixed occurrences carries nothing the
  statics can know and is not listed. A suppressed occurrence or mate is
  out, in the configuration the request is solved under (`configuration`;
  by default a motion study's over its run, else the active one:
  [a case's configuration](#a-cases-configuration)); a mate in error, a
  flexible placement and a mate of one are refused.
- **What a mate carries** is what its type does not leave free, in its a
  side's connector axes at b's connector origin (the joint point): a ball
  three forces, a revolute five components (no torque about Z), a slider
  five (no force along Z), a cylindrical four, a planar three (the force
  along Z, the moments about X and Y), a fastened mate or a
  [joint](#joints-and-attachment) six. A joint's (a weld's) joint point
  is the middle of its toe lines (`attach::WeldToes`, what a drawing's
  weld note points at), where the weld is: its connector stands where the
  part's origin projects onto the face, which on a tube is wherever the
  axis passes the origin, and a frame's beam study lands the load where
  the joint point is (a side mirrored or inside a sub-assembly, or no toe
  found, keeps the connector's origin).
- **Loads.** `loads: [{occurrence, point_mm | anchor, force_n?,
  moment_n_mm?, frame?, name?}]`: a point in the part's coordinates (the
  part as modelled, on a mirrored placement) or a mate anchor's origin,
  the vectors in the assembly's frame, or with `frame: 'part'` in the
  part's, turning with it over a study. `gravity: true` puts each moving
  part's weight (9.81 m/s² down −Z) at its centre of mass;
  `acceleration_g: [x, y, z]` puts each moving part's mass against the
  assembly accelerating, `m (g − a)` together: the inertial cases a rule
  states (braking, cornering, bump). Masses come from
  [mass properties](#mass-items) (a mass item on or through an occurrence
  rides with it; one at a point of the assembly is on the ground); a moving
  part whose mass is unknown is refused, naming it. A load on a fixed
  occurrence is refused: it would go straight to ground.
- **What holds a free DOF.** A free DOF carries no load along it. `hold:
  [{mate}]` holds a mate's free DOFs for the case (a damper's slide, a
  motor's shaft), and its answer's `held` is the force or torque that holds
  it. A linear relation (gear, rack, screw, linear, chain, worm, linear_n,
  epicyclic, planet, sum) carries load between the mates it ties, by its
  ratio: an ideal coupling of the DOFs, so the mate's `relation` is what it
  passes along them, while a gear mesh's separating force is not modelled
  (the bearings carry no tooth load). A contact relation does too, linear
  at the pose by its table's slope, and refuses a case where its follower
  would lift off ([contact in a reaction case](relations.md#contact-in-a-reaction-case)),
  and a table_2d, linear at the pose by its partial derivatives
  ([a table over two inputs](relations.md#a-table-over-two-inputs)).
  Any other relation (a cam, a freewheel) is refused, naming it; a cam's
  contact forces are [`check_followers`'](relations.md#contact-forces). A free DOF the loads
  do work on is refused, naming the mate and the generalised force on it
  ("mate 'pin' (revolute) turns under them about its connector's Z with
  6000 N*mm on it").
- **The solve.** Six equations a moving body (moments about the loads'
  and joints' centre, divided by their spread so every row is in newtons),
  the unknowns the mates' components and one per relation, solved by SVD;
  parts of the assembly the ground separates are solved apart, and one no
  load reaches is not solved (its rows are `unloaded`, zero). Each is
  solved block by block: the graph of bodies and mates (the ground one
  node, the mates of a relation tied together) falls into parts that meet
  in one body, all the load beyond that body crosses it, so a block is
  solved with it held and hands it the sum of its loads. The answer is the
  whole system's, the least-norm one included, and the cost is the largest
  closed loop's, not the assembly's: 99 parts on 491 mates take 1 ms of CPU
  where one matrix took 2.3 s, on the main thread at every `run_study` that
  reads a case. Where the
  mates over-constrain the bodies -- two revolutes on one axis, a plate on
  four bolts, any planar loop in 3D (its out-of-plane rows) -- rigid
  statics cannot split the load: the answer is the least-norm one (moments
  weighed at the assembly's size), each component the null space reaches
  makes its mate `indeterminate: true`, and `shared_among` lists them. The
  residual of every body's balance is answered (`residual_n`,
  `residual_n_mm`), and `applied` (the loads on moving parts) and `ground`
  (what the ground puts on them), each a force and a moment about the
  origin, balance.
- **The answer**, per mate: `force_n` and `moment_n_mm` (what a puts on b,
  at `point_mm`, world), their magnitudes, `axial_n` and `torque_n_mm`
  along a's connector Z, `shear_n` and `bending_n_mm` across it (a bolt's
  shear, a pin's bending), and `on_a`/`on_b`: the same wrench on each side
  in that part's own coordinates, opposite -- what a part study of it
  loads. `held` and `relation` are in a's connector axes, the free
  components only, and so is `spring`: what a
  [torsion spring](#torsion-springs) on the mate passes from a to b about
  its axis (`moment_n_mm[2]`), which is put on the two parts as a load and
  so is in neither `moment_n_mm` nor `held`.
- **Over a motion study.** `study` with `sample` or `samples` (omitted:
  every sample) answers at a stored, current run's poses (a stale or
  missing run is refused, as `motion_value` refuses one): a load on a
  moving part moves with it, each pose carries its `sample` and `driver`
  (deg or mm, `driver_unit`), and `worst` names per mate and quantity the
  sample where it is largest, the first of equal ones, with its `value`
  (`quantities`, default `force`; the words a
  [`mate_reaction` requirement](../requirements/README.md#mate-reactions)
  takes, `hold` only for the mates held). It is the sample a
  [worst case](#worst-cases) chooses: both read `reactions::PickWorst`.

#### Inertia at a driver speed

A motion study is kinematic: a driver value per sample, no time. A request
on a study's samples may say how fast the driver turns, `speed_rpm` for a
rotation study's driver or `speed_mm_s` for an offset study's, a steady
speed w; the inertia of the moving parts at that speed is then part of the
loads (`reactions::AtSample`, `src/core/MateReactions.cpp`). At each
sample, each moving body's placement is differentiated in the driver value
from its neighbours in the run, by the quadratic through three samples at
their own driver values (so the spacing need not be even): centred inside
the run, one-sided at its ends, and across them when the run ends in the
pose it started in a whole number of turns on (a crank's full turn). With
c′, c″ the centre of mass's derivatives and R′, R″ the rotation's, per
unit of driver:

- the centre of mass accelerates at `a = c″ w²`;
- the body turns at `ω = ω_q w` and accelerates at `α = ω_q′ w²`, `ω_q`
  read off the skew part of `R′ Rᵀ` and `ω_q′` off that of `R″ Rᵀ`;
- the load is `−m a` at the centre of mass and the moment
  `−(I α + ω × I ω)` about it. `I` is the body's inertia from
  [mass properties](#mass-items) (its parts' and the mass items riding on
  it, about its centre), carried into its placement's axes once in
  `Prepare` and turned with it at each sample.

These are loads like gravity, so the driver's mate must be held: the
inertia does work on it, and the refusal of a free DOF under load names
it. Its `held` is then the torque or force that drives the mechanism at
that speed (the rate of change of the parts' kinetic energy over w). Each
pose answers `inertia`, every moving body's `inertial_n` and
`inertial_n_mm` at its centre of mass, so that share can be seen. Refused:
a speed where the assembly stands (nothing moves there), the unit that is
not the study driver's, both speeds, a run of fewer than three samples,
and a sample whose difference reads a neighbour that did not solve, or a
step the run re-solved finer or across a
[branch jump](#branch-jumps) -- a difference across a jump is not an
acceleration. Starting and stopping (the driver's own acceleration) are
not modelled, nor is a part's elasticity: the bodies are rigid.

Tests: `tests/test_mate_reactions.cpp` -- a slider-crank at 3000 rpm, its
piston's force against m x″ w² from the closed form (and the textbook m r
w² (cos θ + (r/l) cos 2θ) to its next term) and the crank's holding torque
against the rate of the parts' kinetic energy at every sample, across the
run's ends too; a disc on a revolute that carries nothing balanced, m e w²
turning with it off-centre and w² (I_a − I_d) sin β cos β tilted by β;
the refusals. `tests/test_follower_check.cpp`: on a cam and its follower at
60 rpm the contact relation's reaction is check_followers' contact force
at every sample ([contact forces](relations.md#contact-forces)), the same
derivatives read two ways.

### Reaction cases

A request worth keeping is kept: the assembly holds named **reaction
cases** (`ReactionCase` in `src/core/Occurrence.h`), each a `mate_reactions`
request -- `loads`, `gravity`, `acceleration_g`, `hold` -- with a name and
an optional pose, `motion_study` with `sample` (that sample of the study's
stored run; omitted, where the assembly stands), and the
[configuration](#a-cases-configuration) it is solved under. `add_reaction_case`,
`set_reaction_case`, `remove_reaction_case`, `list_reaction_cases` and
[`add_worst_reaction_cases`](#worst-cases) edit and list them, each edit one undo step, and `mate_reactions {case}` answers
one (beside the request's own keys it is refused: that would be a second
request). A case is solved when something reads it and never stored: the
solve is memoised in the app on the project's content
(`ui::SolvedReactionCase`, `src/ui/ReactionActions.cpp`), so a frame that
reads a case twice solves it once and any edit solves it again. A case
that does not solve is refused by `add_reaction_case` and
`set_reaction_case`, naming why; one that stops solving later (a mate
removed, a motion run gone stale) says so wherever it is read --
`list_reaction_cases` answers its `refused`, a study load reading it is
refused at the run, a requirement is unresolved. A case at a motion
sample needs that study's run to be current, as `mate_reactions {study}`
does. Removing a case a study load reads is refused, naming the studies.

They are what a part study's [`mate_reaction` load](../simulation/README.md#a-load-from-a-reaction-case)
and a [`mate_reaction` requirement](../requirements/README.md#mate-reactions)
read. Saved in the assembly's index as `reaction_cases` (format v285;
`src/core/io/SerializeAssembly.cpp`), a key it does not know refused
naming those it does. A case's request carries a
[speed](#inertia-at-a-driver-speed) as `speed_rpm` or `speed_mm_s`, and a
case on a motion study stands at its `sample` or at its `worst` (format
v306); `sample` beside `worst`, both speeds, a speed with no motion study
and an unknown quantity are refused.

#### A case's configuration

A kinematic model and a load path are often not the same mates. A
suspension drives each wishbone on an ideal revolute to the frame, and its
rod ends, bolted to the frame's tabs, are a second path for the same load:
the statics share it between them by least norm, so the tabs see some
share of it and the revolute's stand-in the rest. And a model meant to
move carries relations (one side's travel tied to the other's) that would
pass load across the car. So a case names the `configuration` it is
solved under, an id or 0 for the base: that configuration's suppressed
mates, relations and occurrences are out of its statics, whichever
configuration the tab has active (`reactions::CaseConfiguration` and
`UnderConfiguration`, `src/core/MateReactions.cpp`; `ui::SolvedReactionCase`
solves the case on a copy of the assembly with it active).

- **Unset**, a case on a motion study is solved under the configuration
  the study runs under (its own, else the active one), so its statics take
  out what the run took out; a case where the assembly stands, under the
  active one -- where it stands is that configuration's pose.
- **Where it stands** under another configuration, the copy is solved
  first, from the pose the assembly has, so a configuration that only takes
  mates out leaves it where it is; one that does not solve there is
  refused, naming the mates in error. At a motion sample the pose is the
  run's, whatever the case's configuration.
- **Refused**: a configuration the assembly does not have (naming those it
  has), a `hold` on a mate the configuration takes out.

A study load and a requirement key on the wrench read, so a case that
names its configuration stays current when the tab switches
configurations, and one that follows the active configuration goes stale
when the switch moves what it reads. `mate_reactions` takes
`configuration` beside a request, `add_worst_reaction_cases` gives it to
every case it makes and skips the mates it takes out, and
`set_reaction_case {configuration: null}` unsets it. Saved as
`configuration` (format v307).

Tests: `tests/test_mate_reactions.cpp` -- the blocks' answer against the whole
system's in one matrix, the cost of a frame with 99 parts on it, a lever
on a pin and a strut,
braced to the ground besides: indeterminate under the base, the closed
form's 40 N and 60 N under the configuration that takes the brace out,
whichever is active; a case at a sample of a study run under another
configuration held at its run's torque; the refusals and the golden
(`v307-reaction-case-configuration`). `tests/reaction_loads_smoke.py` --
a frame under two axles: the front arm bolted to it and on a kinematic
revolute to a stand-in, its case under the configuration that takes the
revolute out putting the whole load on the bolt, both axles' cases in one
load case of the frame's beam study (`join`) against the same loads typed
in, current when the tab's configuration switches, and a case following
the active configuration stale after it.

#### Worst cases

A case at a fixed sample answers for that instant after an edit has moved
the peak somewhere else: it still solves, and the study and the
requirement that read it stay current about the wrong instant. So a case
on a motion study may stand at the run's worst instant instead:
`worst: {mate, quantity}` in place of `sample`, `quantity` one of the
`mate_reaction` requirement's words (`force`, `shear`, `axial`, `moment`,
`bending`, `torque`, `hold`; `reactions::ParseQuantity` is the one parser
for both). Each time it is solved, the case is solved at every sample of
the study's current run and stands at the sample where that mate's
quantity is largest, the first of equal ones (`reactions::PickWorst`, the
same function `mate_reactions {study}`'s `worst` reads). The whole run is
solved once for every case on the same request (`ui::SolvedReactionCase`
shares it). What it chose is answered: `sample` and `driver_deg` |
`driver_mm` in `add_reaction_case`'s and `mate_reactions {case}`'s pose
and in `list_reaction_cases`' row, and the panel's row tail and tooltip.
A run with an unsolved sample refuses the case, naming the sample, since
the peak could be there; `hold` on a mate the case does not hold is
refused. A study load and a requirement read a worst case as any other:
they key on the wrench read, so when a moved pickup or a longer crank
moves the peak, the wrench changes and both go stale -- the case a fixed
sample misses.

`add_worst_reaction_cases {motion_study, occurrence, quantities?, name?,
loads?, gravity?, acceleration_g?, hold?, speed_rpm? | speed_mm_s?}` makes
a part's cases from a motion: for every mate of the occurrence (the mates
`load_cases_from_reactions` loads: one side on it) and each quantity
(default `force` and `moment`), one worst case named
`<name>: <quantity> at <mate>` (`name` the occurrence's by default), each
with the same request. Every case is solved before any is added: one that
does not solve, or a name the assembly has, refuses the call and adds
none, and the whole call is one undo step. A mate between two fixed
occurrences, a suppressed one and `hold` on a mate not held are listed in
`skipped`. The reply gives each case's sample, driver and value, and
`shared_instants`, the cases standing at one sample: all are kept,
because a later edit can move them apart. `load_cases_from_reactions`
then makes a load case per case, so all the part's interfaces in one load
case come from one balanced instant.

Tests: `tests/test_mate_reactions.cpp` -- a worst case stands at the
sample a sweep of every sample names, per quantity, and a longer crank
moves it; its refusals and the golden (`v306-reaction-case-worst`).
`tests/reaction_loads_smoke.py` -- a slider-crank's rod loaded by its
worst cases at 3000 rpm answers the stress of remote loads typed in from
`mate_reactions` at that sample, goes stale and grows by w² when the speed
doubles, chooses another instant when the crank grows, its pin's
requirement with it, and stays current when a mate is renamed.
`tests/mate_reactions_smoke.py` -- the cases added, undone and redone as
one step, saved and reopened, and refused calls that add none.

### Reaction cases in the GUI

The assembly's Model panel lists the cases under **Reaction cases**, each
row saying whether it balances with every split the statics' own
(`balanced`), how many mates share a load the statics cannot split
(`shared by N`, their shares least-norm) or that it is `refused`, with the
reason in its tooltip. Opening a case lists what each mate carries (force,
moment, `least-norm` where it is shared) and what is left of the balance,
and draws each mate's force in the viewport as an arrow at its joint point
along what a puts on b -- teal where the split is determined, amber where
it is least-norm -- with the largest a fixed share of the view and the
handles' arrow shape (`AppendReactionCaseArrows`). A case is deleted there
(one undo step) unless a study load reads it. The panel adds none: a load
is never assumed, so `add_reaction_case` states them.

A [spring](#springs) puts its force on its two ends; a damper carries
none in statics (a held DOF stands in for it). Not here: friction,
dynamics beyond a stated acceleration and a steady
[driver speed](#inertia-at-a-driver-speed), and reactions inside a flexible
placement (ask in its own assembly).

Tests: `tests/test_mate_reactions.cpp` -- a lever on a pin and a strut
against the closed form, its hold; a slider; a four-bar with its crank held,
the holding torque against virtual work read from neighbouring samples of a
motion study at every sample; a double-wishbone corner (two-force upper
legs, a rigid lower arm on two pivots, tie rod, push rod, rocker and a held
damper) against the seven-unknown statics written by hand for four tyre
forces; a plate on four bolts (`indeterminate`, the four summing to the
load); a tab welded on a bar, its weld's joint point the middle of its toe
lines, carrying a press through it with no moment; `acceleration_g` and gravity on a steel block at its centre of
gravity; a gear relation's torque by virtual work; the request's
refusals; a case solved where it stands and at a motion sample, and its
refusals; the reaction cases' golden
(`tests/golden/assembly/v285-reaction-cases.json`) and the reader's
refusals. `tests/mate_reactions_smoke.py` drives the RPC, the cases
included (saved, reopened, undone); the GUI test
`assembly/reaction_cases_panel` opens a case and counts its arrows.

## Springs

A return spring, a gas strut or a coilover is an assembly object, `Spring`
(`src/core/Occurrence.h`, the law in `src/core/Spring.{h,cpp}`), between
two ends on two occurrences: a Frame of a part (`{occurrence, frame,
inner_path?}`, the mate connector, `frame` the Frame's id) or a point in a
part's coordinates (`{occurrence, point_mm, inner_path?}`). An end inside a
flexible placement is refused, since a run does not pose its inner motion
per sample, and so are an end on a route's or a spring's own part and two
ends on one occurrence. `kind` is `spring`, `damper` or `torsion`;
anything else is refused naming the three.

- **A spring** states `free_length_mm`, then `rate_n_per_mm` or a force
  `table` [{length_mm, force_n}] (lengths increasing; a length outside it
  is refused at the pose), one of the two. `preload_n` (with a rate) is
  the force at the free length, a close-wound extension spring's initial
  tension. The force is `preload + rate (free - length)`, positive pushing
  the ends apart. Its coil: `wire_d_mm`, `coil_d_mm` (mean), `coils`; it is
  solid at `coils x wire_d_mm`, and a free length no longer than that is
  refused.
- **A damper** states `damping_n_s_per_mm` and its body: `body_d_mm`,
  `body_length_mm`, `rod_d_mm`. It bottoms at the body's length and its
  rod leaves the body at twice it. A spring's fields on a damper, or a
  damper's on a spring, are refused. In statics it carries nothing; over a
  motion its force is the damping times the stroke speed, against it.
- **Either** may state `max_length_mm` (a damper's at most twice its body)
  and `material`, a known slug.
- **A torsion spring** has no ends: it acts at a mate. See
  [torsion springs](#torsion-springs).

**Its part.** As a [route](routing.md) does, a spring writes an ordinary
part, filed in a `Springs` folder and stamped with its owner (the part's
`spring: {assembly, spring}`), placed once by a fixed occurrence standing
at end a with Z toward end b. A spring's part is a helix `Curve3D` and a
`Pipe` of the wire; a damper's is two straight `Pipe`s, body and rod.
After every solve `ui::SyncSprings` (after `SyncRoutes`) resolves each
spring's ends, places its occurrence and rewrites the part in place (its
feature ids kept) only when the length moved, so a rigid move only
re-places it. A spring that does not stand -- an end gone, or it stands
solid or past its maximum -- keeps its part at its last good length and
says why in `list_springs`' `error`. Motion playback stretches the drawn
part along its axis between the two ends' played positions
(`ui::SpringPlaybackWorld`, in `DisplayMatrix`), so it follows a run with
no rebuild, and a [display pose](#springs-at-a-display-pose) draws it the
same way; a scrub or `leave_at` solves and rewrites it. A clash sweep
and a range search leave the part out (they check copies of the
documents, which keep whose output the part is), and `check_attachment`
credits it as held by the parts its ends are on. A mate to the part, an edit of it, drilling it,
importing it, and moving, fixing or removing its occurrence are refused
naming the spring; undo puts the part back with the spring.

**Over a motion.** `run_motion_study`'s answer carries `springs`: per
spring its length and force range, the samples where it is solid
(`solid_at`) or past its maximum (`over_max_at`), and `refused`, the first
of them worded. A spring refused at any sample makes the run not `clean`,
and the Motion window writes the reason under the run's verdict.
`spring_report {study, driver_speed?}` reads the stored, current run and
answers per sample the length, `length_per_driver` (mm per degree or per mm
of the driver, by central differences), the force and its state (`ok`,
`solid`, `over_max`). A damper's force needs `driver_speed` (deg/s or
mm/s); without it the force is null, saying why. The rows are computed at
answer time from the run's stored poses, so a spring edit does not stale a
run.

**In mate reactions.** [`mate_reactions`](#mate-reactions) and a reaction
case put each spring's force on its two ends as loads along the line
between them (none on a fixed end), and a pose answers `springs`
[{spring, name, length_mm, force_n}]. A spring solid or past its maximum
at the pose is refused, naming it. A slide held against a return spring
holds exactly the spring's force.

### Torsion springs

A lever's return spring, a hinge's closer: a moment about a mate's axis
(v298). `kind: "torsion"` states `mate` (its id, or its name over the
RPC) instead of ends `a` and `b`, which it refuses beside it; the mate is a
revolute or a cylindrical, and any other type is refused naming the two.

- **Its law**, in the linear kind's style: `rate_n_mm_per_rad` (N*mm per
  radian, zero or more), `free_angle_deg`, `preload_n_mm?`. The moment is
  `preload + rate (free_angle - angle)`, N*mm about the mate's axis (a's
  connector Z), turning b about it, positive driving the mate's rotation
  up and putting its opposite on a. `angle` is the mate's rotation, the
  value `set_mate` reads in degrees: read off the two connector frames, b's
  X turned about a's Z, on the turn nearest the mate's own value
  (`spring::AngleAt`).
- **Its limits**, optional: `min_angle_deg`, `max_angle_deg`, where it is
  wound solid or its legs meet a stop. Past one it is refused as a linear
  spring past solid is (`under_min`, `over_max`). A limit is not a stop
  [the rest pose](#the-rest-pose) may lean on: a rest that would lie past
  one is refused, naming the spring, the angle and the limit, rather than
  settled at it -- standing there, the spring would carry a stop's
  reaction it was never sized for. A real stop is a
  [mate limit](#mate-limits).
- **Its coil**, `wire_d_mm`, `coil_d_mm` (mean), `coils`, as the linear
  kind's: its part is a helix about the mate's axis, centred on the hinge
  and wound a tenth of a wire apart, which turns with the mate's a side
  and does not change with the angle (its legs are not drawn). The BOM's
  designation is "torsion spring, wire 2 mm, coil 16 mm, 5 coils, free at
  -15 deg, 120 N*mm/rad".
- **Where it reads.** `list_springs` answers its `angle_deg` and
  `moment_n_mm` where it stands; `spring_report` and a run's `springs` per
  sample its `angle_deg`, `angle_per_driver` (degrees per degree or per mm
  of the driver) and `moment_n_mm`, the range of each, and `under_min_at`;
  mate reactions put the moment on its mate's two parts and answer the
  pose's `springs` with `kind`, `mate`, `angle_deg` and `moment_n_mm`, and
  its mate's row `spring`; [the rest pose](#the-rest-pose) takes its
  moment's virtual work through the mate's turn. A mate removed or
  suppressed leaves it not standing, saying so.

Checked by hand through the real pipeline
(`tests/test_spring_equilibrium.cpp`): a steel lever hinged at its end
rests where `k (t - t0) - preload = m g r cos t` (the root bisected to the
last bit, against the lever's pose, to 1e-6 rad), with its stiffness `k +
m g r sin t` and the spring's moment the weight's; held there the hinge
holds nothing and passes `preload + k (t0 - t)`; held at another angle
with no weight it holds exactly `k (t - t0)`.

**Interchange.** The part is an ordinary part: the [BOM](#bill-of-materials)
has its row with a `designation` ("coil spring, wire 3 mm, coil 20 mm, 10
coils, free 80 mm, 2 N/mm", or the damper's body, rod and damping), and
STEP and renders take it where the assembly stands. `list_occurrences`
marks its occurrence `spring`, and `get_state` on its part names the
spring that owns it.

### The rest pose

A motion study is kinematic: the driver and the mates place every part, and
a spring moves nothing it joins. `spring_equilibrium` is the step that lets
one: the assembly's **free degrees of freedom** settle where the springs,
`gravity` (each moving part's weight, -Z), `acceleration_g` and stated
`loads` balance -- a suspension corner's sag under the car's weight, a
sprung lever's rest. The request is [mate_reactions](#mate-reactions)'
(`loads`, `gravity`, `acceleration_g`, `hold`); `leave: true` stands the
assembly at rest as one undo step. The model is
`src/core/SpringEquilibrium.{h,cpp}`.

- **The coordinates** are the mate solver's own joint coordinates: the
  rotation and offset of each revolute, slider and cylindrical mate that
  moves something and that no study driver, `hold`, configuration or
  relation sets. A candidate is kept when holding it, with those already
  kept, and moving it a little still lets every loop close, so round a
  [loop](solver.md#closing-loops) one coordinate stands for each freedom
  the loop leaves: of a four-bar's four revolutes the first is kept and the
  others follow. A ball or planar mate that moves and is not held is
  refused, naming it.
- **A pose** is the ordinary solve with each coordinate held as a
  configuration holds a mate, on a copy of the document.
- **The generalised force** on each coordinate is the virtual work of every
  load [mate reactions](#mate-reactions) collects -- each body's weight at
  its centre of mass, each stated load (its moment through its body's
  turn), each spring's force along its line, each torsion spring's moment
  through its mate's turn -- per unit of the coordinate, read off the poses
  a small step either side.
- **The rest** is the potential energy's minimum: a damped Newton
  iteration on those forces, the stiffness their central differences. Each
  curvature is taken by its size, so a step never climbs toward a maximum,
  and a step the energy does not fall over (the trapezoid rule along it) is
  halved. A coordinate is held inside its [limits](#mate-limits). A
  balance the start stands on that is a maximum (a lever balanced upright)
  is left the way the energy falls, and the search goes on to the rest
  below.
- **Dampers** carry nothing at rest -- a damper's force needs a speed -- so
  they take no part; the answer counts them and says so.

The answer, per coordinate: the mate, `dof`, `start` and `value` (deg or
mm), `force_left` (the generalised force at rest, N*mm about a turn or N
along a slide) and `stiffness` there (N*mm/deg or N/mm); each spring's
`kind`, `length_mm` and `force_n` (a torsion spring's `angle_deg` and
`moment_n_mm`); every occurrence the rest moved, with its
position and how far it moved; and `residual`, the worst force left as a
fraction of the loads' own scale (each load's size times its reach).

**Refusals**, each naming the coordinate or spring:

- no free degree of freedom (everything that moves is driven, held, set by
  a configuration or by a relation);
- nothing acting on the free ones (no spring, weight or load);
- **neutral**: a coordinate nothing stiffens -- a weight turning about a
  vertical axis has no one rest;
- **unstable**: a balance that is a maximum, and no stable rest found from
  it;
- **unbounded**: a slide that runs away with no spring or limit to stop it;
- **a load the springs can't hold**: the rest drives a coordinate onto its
  limit (naming the force it presses with), or leaves a spring solid, past
  its maximum or outside its table, or a torsion spring wound past its
  `min_angle_deg` or `max_angle_deg` (refused, not settled at the limit:
  [torsion springs](#torsion-springs));
- what mate reactions refuses (nothing fixed, a flexible placement, a mate
  in error, a relation that is not linear), and a relation over several
  mates, which the rest pose does not settle through yet (a sum's and a
  table_2d's driven DOF is set from its inputs, which settle).

**Over a study.** With `study`, the rest at every sample: the driver held at
the sample's value (the study's holds and configuration as a run applies
them), the free coordinates settling from the last sample's rest -- the
sprung part follows the motion. The first sample is walked to from where
the assembly stands at the study's step. Each sample carries its `rest` or
the reason it has none (`refused`), and the next starts from the last rest
found; `refused_samples` counts them.

Checked against hand calculations through the real pipeline
(`tests/test_spring_equilibrium.cpp`): a steel block on a sprung vertical
slide rests at `x = m g / k` below the spring's free length; a lever lifted
by a spring rests at the angle where the spring's moment balances its
weight's, and one on a [torsion spring](#torsion-springs) where `k (t -
t0) - preload = m g r cos t`; a four-bar with a spring and a load rests where a motion study's
own poses show the energy flat and least, and mate reactions hold its
crank there with no torque.

### Springs in the GUI

The Route tool has a Spring kind (`###route_kind_spring`): drag from a
Frame to another Frame, or onto a part for a point end there, and the
spring is made with defaults derived from what it spans -- free at the
length it spans now, the coil a quarter of that, the wire an eighth of
the coil, coils to a pitch of three wires, and the rate a steel coil's
(`G d^4 / (8 D^3 n)`, G = 79.3 GPa). The Model panel's Springs section
lists each with its length and force where it stands (a torsion spring's
angle and moment, its kind first in the tooltip; or `refused`, the reason
in its tooltip), edits the free length, rate and preload (a damper's
damping; a torsion spring's rate, free angle and preload) as one undo step
each, and removes it.

A mate row's menu in the Mates section has **Add torsion spring**
(`###mate_add_torsion`, `ui::MakeTorsionSpringOn`): one undo step, and the
Springs section opens on it to set its rate, free angle and preload. Its
defaults are derived from what it acts on: free where the mate stands now
(no moment until it turns), no preload, the mean coil half the smallest
extent of the thinner of the two parts, the wire an eighth of the coil,
five coils, and the rate a spring-steel coil's (`E d^4 / (64 D n)`, E =
207 GPa). The menu is on every mate, so one that does not turn -- a
slider, a fastened mate -- refuses it under its row, naming the mate and
the two types that turn; neither side a part with a solid to size it by
is refused the same way.

### The rest pose in the GUI

The Motion window, on an assembly with a spring, has **Settle under
springs** (`###motion_settle`) and **Weight** beside it
(`###motion_settle_weight`, on by default): the free mates settle as
[the rest pose](#the-rest-pose) does, with each moving part's weight or
without, and the assembly is left at rest as one undo step. Under it the
window says what it came to -- each free mate's value and each spring's
kind, length and force (a torsion spring's angle and moment) -- or, in
red, why it has no rest. A spring refused over a run is named with its
kind under the run's verdict.

## Assembly sequences

How the parts go together, in order: a document object on the assembly
(`set_assembly_sequence`, `get_assembly_sequence`; saved in the index from
v187, groups and poses from v188, one undo step). Each step is one of:

- `occurrence`: the top-level occurrence it places, along its **path**
  (below);
- `occurrences`: a **group** of two or more that moves as one, rigidly,
  along one path, checked against everything placed before it and never
  against itself. Two parts that block each other one at a time go in
  together this way -- the clock's stage-2 third and escape arbors with
  their wheels meshed, the engine's piston, rod and wrist pin down a bore,
  the jar's lid with its gasket in it. A group goes in as it is assembled
  (no turn about the path is tried). Its default path is its members'
  **common seat axis**: each member's own cylinder at its mate to
  something placed before it (members seated only on each other give
  none), refused by name when those axes are not parallel and no
  `direction` is given;
- `pose`: [{`mate`, `rotation_deg` | `offset_mm`}], a step that places
  nothing. Those mate values (a revolute's or cylindrical's angle, a
  slider's or cylindrical's travel: the mate's own value, as `set_mate`
  sets it) are held and the assembly solved there by the mate solver,
  walked in strides of 10° or 2 mm so a linkage stays on its branch; every
  later step is checked at that pose (`at_pose` in its row; the pose
  step's row says what it `moved`). Poses accumulate. A mate without that
  freedom is refused when the sequence is set; a pose that does not
  solve, or that the solve moves off (a relation or a closed loop drives
  the mate), is refused naming the mate when it is checked. A mate has no
  limits in the model, so there is none to refuse a value past. The
  engine's cap pins for cylinders 1 and 4 go in with the crank turned half
  a turn (at rest they are forced 26 mm through the block's bulkheads),
  the Strandbeest's back pivot cap with the crank at 15°.

A placing step's path:

- `direction`: the way it moves going home, in the assembly's frame. A part
  given one goes on as it is placed (no turn about the path is tried).
  Without one the path is the axis of the part's **own cylinder** that its
  mate seats -- the cylinder whose axis passes nearest the mate frame's
  origin on its side (within 2 % of its size, half a millimetre at least)
  -- not the mate frame's Z, which a fastened mate need not put along the
  part (the engine's wrist pins and pulleys were swept the wrong way by
  it); both ways along it are tried, and turns about it as
  `check_insertion` tries them. The mate is `mate`, else the one mate
  joining the occurrence to one placed before it.
- `origin_mm`: a point on the path's line (default the cylinder's axis, or
  the part's centre with a direction); `distance_mm`: from its seat to
  where it starts (default: clear of everything placed before it);
  `turn_deg`: turned about the path over that distance, a bayonet, read
  step by step at the turn each step has; `thread`: it goes on by its
  thread. A **modelled** thread (`modeled` on its Thread feature) turns by
  its helix as it goes -- a turn a pitch of its offset from the seat, from
  whichever side it comes (right hand: clockwise seen from behind it) --
  and the sections judge its flanks along it, read at a 24th of a turn;
  the thread it goes into must have its pitch and hand. A cosmetic thread
  meeting one placed before it, coaxial with the path, is judged by the
  pair's own fit (one external, one internal, the same major diameter and
  pitch), not read as interference. With neither the step fails naming
  why.

`check_assembly_sequence` slides each step's occurrence (or group) home
along its path against **every occurrence placed before it**, not only
its mate partner, at the pose the steps before it set, by the insertion
check's sections with one exact boolean confirming each step
([insertion](../inspect/README.md#insertion)). The first placing step is
the base. It runs as an `assembly_sequence` job, off the frame. A step
that cannot be checked -- its occurrence gone or placing no matter, no
mate to a placed part and no direction, no cylinder at its mate, a group
with no common seat axis, a pose that does not solve -- is refused naming
it; an occurrence with matter that no step places is listed in `missing`
and fails the sequence. A hidden occurrence places none: the
Strandbeest's leg pair put together hides its whole frame and crankshaft,
which still carry the crank and the pivots, and places the pieces they
are pressed from, each fastened where it sits. The answer: `pass`,
`seconds`, `sections`, and per step `against` (what it was checked
against), `worst_against` (the occurrence it meets worst), its `path`
(`from`, `moves`, `origin_mm`, `either_way`), the insertion's reading
(`press_mm`, `interfering_mm`, `excess_mm`, `deeper_mm`, `confirm`, any
`threads`), `solids` and `seconds`.

**Sections are cut once a run** and moved between steps: a placed part's
bands are kept per path direction (and its reverse) and slice thickness,
and carried to each later step's axis and reach -- and with a pose, when
it only turned about the path -- rather than cut again; a step that sweeps
a short stretch of a long part cuts only that stretch
([insertion](../inspect/README.md#insertion) says how; `sections`
{`reused`, `cut`, `evicted`} solids in the answer, a step's `solids`).
The requirement kind `assembly_sequence` states it checked
([requirements](../requirements/README.md#measures)).

### A check answered again

The check's answer is kept under everything it reads
(`remote::SequenceInputKey`, the same key the `assembly_sequence`
requirement's staleness reads): the assembly's occurrences, mates,
relations and configurations and every sub-assembly's, every placed
part's bodies -- shapes, thread marks, face names, materials -- with the
tolerances and print process a fit is judged by, and the sequence as
saved, its steps and allowance. `check_assembly_sequence`, the
requirement and Play all run the check through `remote::RunSequenceCheck`,
which answers a check whose key matches one of the last eight answered in
the session with that answer, `reused: true` added (its `seconds` are the
run's it kept). The clock's generator checks each stage and then states it
as a requirement and checks that: the second check was another 80 s at
stage 1 and 165 s at stage 2, and is now a fraction of a second -- reading
the check and hashing the assembly. A cancelled check keeps nothing.

What `assembly_sequence_smoke` holds it to: a pin through a lug and a fork
passes last, and put in before the fork the fork fails, blocked by the
pin's head -- an earlier part, not its mate partner; a bearing cap slid
along its bore is stopped by the shaft's collars, and lowered along its
bolts goes home; a missed occurrence fails the sequence by name. Two
wheels whose disks overlap in plan at two heights each block the other
one at a time and go home as a group along their common axis, the plate's
sections reused from the first wheel's step; a group with a member seated
along another axis is refused; a cap on a crank's pin under a bar fails
with the crank at rest and goes home after a pose step turns it; a pose
of a mate with no such freedom is refused; groups and poses survive
saving and opening again. A second check of the same is reused and answers
the same, the requirement after it too; an occurrence added, the order
changed, or the pin's head cut away each checks again -- the last now
passing -- and the occurrence removed again is the assembly answered
before.

### Playing and filming a sequence

A sequence is shown going together: in the Motion window (**Play**, a
**Time** scrub, **Stop**, under the studies) and as a video,
`export_assembly_video` -- `export_motion_video`'s request, job (kind
`motion-video`, `motion_video_status`) and answer, with the sequence's
timeline as what is filmed.

- **What it shows comes from the check.** Play and the export run
  `check_assembly_sequence` (on a worker; the panel shows it as a bar with
  Cancel, the export inside its job) and lay the timeline out from its
  answer: each step's line (`path.origin_mm`), its way home
  (`path.moves`, the side the check found it goes on from) and its
  distance from clear (`travel_mm`) -- so the film and the check cannot
  disagree. A sequence that does not pass is **refused**, naming its first
  failing step and what it was forced against, or what no step places.
  The timeline is kept while the assembly and its parts are unchanged
  (their versions), so Play again or an export after Play does not check
  again; an edit ends playback. A Play after an edit undone, or after
  `check_assembly_sequence`, is answered from the check's kept answer
  ([a check answered again](#a-check-answered-again)).
- **The timeline** (`core/SequenceTimeline.h`). Each step's occurrences
  appear at its turn, stand where they start for 0.35 s, travel home in a
  straight line along the path and stay there; the base is put in place.
  A part not yet put in is hidden: its mesh, its outlines and its section
  caps (and so its shadow and its ambient occlusion, which draw the
  visible set). A step's
  `turn_deg` is turned over the path, right hand about the way it moves,
  from where it starts to its seat; a step going on by its `thread` turns
  a turn a pitch (its modelled thread's pitch and hand, else any thread
  its part carries) -- the check's own rule for a modelled thread. One
  speed for the whole film, from the assembly's size: its bounds'
  diagonal in 3 s, a move at least 0.4 s so a short press is still seen,
  a thread at most 3 turns a second; 1.5 s home at the end. A turned try
  the check found (`rotation_deg`) is not shown: the part goes on as
  placed. A **group** moves as one, rigidly. A **pose** step is solved
  on a copy of the assembly the way the check solves it (the same 10° /
  2 mm strides, poses accumulating), every placement kept at each stride,
  and played by blending between them (positions lerped, orientations
  slerped); it takes as long as its largest turn of a part already shown
  at 120° a second, or its largest slide at the one speed, and no time
  when it moves nothing shown yet. Every later step goes home to where the
  poses so far put its seat, as the check checked it there.
- **Display-only**, as motion playback is: `DisplayMatrix` and the
  renderer sync read the pose (`SequencePlaybackWorld`,
  `SequencePlaybackHides`), the solved placements never move, Stop puts
  the display back, and the two playbacks stop each other. Play stops at
  the end, put together (an assembly does not go round as a mechanism
  does); Play again starts from the base.
- **In section.** Section caps are cut at a resync and baked in world
  space, and a playback moves parts without one, so after each pose both
  playbacks call `FollowPlaybackCaps`: a leaf's caps move with it when the
  move keeps every section plane (a piston down a bore the cut runs
  along), are cut again where it now stands when it does not (the crank's
  half turn across the cut; the cap cache makes a repeated pose cheap), and
  a part not yet put in has none.
- **The moving part highlighted.** From appearing to seated, a step's
  occurrences are drawn in the selection's amber (every mesh and cap of
  them), and in their own colour once home; a pose step lights what its
  solve moves of what is shown (`sequence::MovingAt`). Part of the
  selection projection while Play shows it, and of each frame of the film,
  whose capture otherwise draws no tint. On by default: the Motion
  window's "Highlight the moving part", `highlight: false` on the export.
- **Pace.** A speed, a ratio of the timeline's own (the Motion window's
  Speed, 0.25x to 8x; `speed` on the export, which then takes that many
  times fewer frames). The timeline's rule -- one speed from the
  assembly's size -- is unchanged; the pace only plays it faster or
  slower. Play runs on the interface's clock: the wall clock, except
  while a demo scene records, when it is 1/60 s a frame.
- **The film** is the motion video's capture, encoder and job
  ([motion video](#motion-video)) with a different pose source; its length
  is the timeline's at the fps and pace asked, known once the check has run (an
  async answer says `frames: null` until then).

What holds it: `test_sequence_timeline.cpp` (hidden before its step and
home after, half way at its midpoint, a group moved rigidly, a thread's
turn a turn a pitch, the speed scaling with the size, a pose reaching its
value with a later part going home to the posed seat, a pose of nothing
shown taking no time, what is moving at each moment);
`assembly_video_smoke.py` (a pin films appearing after the lug alone,
held at its start, travelling down the picture and staying home; the
assembly unmoved; a sequence that does not check refused naming the
fork; a crank put in turned a quarter, turned on to a half by a pose and
capped, whose film ends pixel for pixel where the film of the assembly
solved at the half turn ends; the moving pin redder than the same film
with `highlight: false` and home in its own colour, `speed: 2` half the
frames; in section, the first frame the lug alone, as a film of the lug
alone has it, the pin held at its start the screenshot of it put there,
and the last frame the screenshot of the assembly); the GUI test
`assembly/a_sequence_plays_and_stops` (lit on its way, played on at the
panel's speed it stops at the end, put together). The demo's `assembly`
scene plays the printed engine's (tools/demo/README.md#the-assembly-scene). The clock films both stages with
`--video` ([clock](../../generators/clock/README.md)).

## Exploded views

Named, persistent explode states: one world-space offset per occurrence,
scaled by a transient factor (0..1). **Pure view state** — applied to the
rendered instance transform only, never to occurrence transforms, mates or the
solve, so a saved exploded view cannot corrupt placements. A top-level
offset moves its whole subtree; a moving part of a flexible placement may have
a step of its own, by path (v130,
[flexible sub-assemblies](#flexible-sub-assemblies)).

With a view active the gizmo shows translate arrows at the displayed position
and writes the step's offset (a fixed occurrence explodes too). Auto-explode
seeds offsets radially from the assembly centroid, scaled by its size, spacing
sub-assemblies by their subtree bounds. The active view and factor are
session state (`set_explode`), not saved.

## Bill of materials

Derived every time, never stored. `ComputeBom` (`src/ui/Bom.cpp`) groups the
flattened leaf parts by part, configuration, material and hand -- a pawn and a
rook of one piece part are two lines, named `piece (pawn)`, and a part placed
as modelled and [mirrored](#mirrored-occurrences) is a left and a right, each
row's `hand` (`as_modelled` / `mirrored`) and `pair` (the other row's index)
saying so; placements an [assembly cut](#assembly-cuts) cuts are a row of
their own, named "<part> (cut in assembly)" with `cut_in_assembly` -- so a
sub-assembly placed twice doubles its parts' quantities; hidden or suppressed occurrences (at any level) are left
out. A row carries `configuration` (its name, `""` for the part's active
one) and `configuration_id`, quantity, material, unit and total mass (null
when a body has no density; a body's
[mass override](../inspect/README.md#mass-overrides) counts, and the row
names those bodies in `overridden`, the panel starring its mass), and for a
generated standard part its
`standard` and `designation`; the CSV has a `configuration` column after
`part` and a `hand` column after that. A printed part's row also weighs it as it prints (`printed`
{unit_mass_g, total_mass_g}, or {why}: its walls, shells and infill, as
`mass_properties` weighs it, [printed mass](../tolerances/README.md#printed-mass))
and names its `plates`: each printed part holding Derived copies of it,
with how many (`plate 1 x16`); the total's `made_mass_g` is the whole as
made, printed rows printed and the rest solid. The CSV carries them as
`printed_unit_mass_g`, `printed_total_mass_g` and `plates`, and a drawing's
parts list writes the mass as made. The per-unit BOM of a sub-assembly is the same function on its
own tab. Each row also says where its part comes from -- `source`, `vendor`,
`part_number`, `process` and `output` ([part sources](#part-sources)) -- and
the CSV carries them after `designation`. `bom` / `export_bom {path}` (CSV);
in the GUI a floating window from the assembly toolbar, with a Source column,
listing bought, made and unsourced rows in that order until a header is
clicked. `bom` also lists `weldments`
([joints and attachment](#joints-and-attachment)). `assembly::MassProperties` aggregates mass, volume and world centre
of mass by the same visibility rule.

A part a simulation lays up -- a sandwich skin modelled as a thick solid,
with a [laminate](../simulation/README.md#laminates) on its shell faces --
is weighed as laid up: the row's mass is the laminate's
([laid-up mass](../simulation/README.md#laid-up-mass)), and `laid_up`
{bodies, simulation} says which bodies and whose layup.

### Not in the BOM

A stand-in that is no part of the product -- a driver dummy, a fixture, a
test load -- is placed with `in_bom` false (`set_occurrence_in_bom`,
`add_occurrence {in_bom}`, the occurrence panel's **In BOM** checkbox;
`Occurrence::inBom`, saved as `in_bom: false`). It leaves the BOM, its
CSV, a drawing's parts list (a balloon on it is unresolved, saying so) and
so [`check_sources`](#part-sources) and the `sourced` requirement, which are
built from the BOM. It still weighs in `mass_properties` (mass, centre of
gravity), clashes, attaches, renders and moves: only hiding it takes it out
of those. On a sub-assembly it takes everything inside out, composed down
the tree as visibility is (`FlatInstance::inBom`). The BOM's total is then
the product's mass and `mass_properties`' the assembly's, with the stand-in.
A mirrored copy of one is one too.

### Reference parts

A master skeleton or keep-out envelope marked **Reference part** on the part
itself (`set_part_reference`, Variables > **Source**;
[derived.md#reference-parts](../modeling/derived.md#reference-parts)) differs
from an `in_bom: false` stand-in: every body produced at regeneration is stamped
`reference`, and a 0-body Frame-only skeleton still counts as a reference part.
Its occurrences are omitted not only from the BOM and `check_sources`, but also
from assembly `mass_properties`, clash and contact sweeps (`clash`,
`contact_report`, `interference`), `check_attachment`, FEM studies,
STEP/STL/`export_visual`, drawing views, and `render_still`. In the assembly
viewport while **Show Reference Geometry** is enabled
(`view.toggle_reference_geometry`, `Ctrl+Shift+G`, default on), its bodies draw
translucent without outlines (still pickable for mates) and its active `Frame`
features draw as RGB triads.

## Part sources

Every part is BOUGHT or MADE, and the project says which
(`partsource::Source`, `src/core/PartSource.{h,cpp}`, held by the part
document and saved as its `source`):

- `bought`: `vendor` and `part_number`, both required (what a purchase
  order is written from), `url?` and `catalogue_mass_g?` (over 0). A
  standard part -- one Fastener, Bearing, spherical bearing, rod end or
  retaining ring ([../parts/README.md](../parts/README.md#bom-and-drawings))
  -- is bought under its designation without being told, derived like the
  row's `standard`; a source set on it replaces that.
- `made`: a `process` from a fixed list: `tube` (cut and welded or bent),
  `sheet` (laser-cut and bent), `machined`, `turned`, `printed`, `layup`,
  `cast`, `weldment`. An unknown one is refused naming the list.
- Unset is **unsourced**, and it is never defaulted -- not from a print
  process, sheet rules or an import, since the substitute is always
  plausible and a part nobody can buy or make would then pass. An imported
  part is a part document like any other and is sourced the same way; a body
  is not a BOM line, so there is no per-body source.

Setting it is a command in that part's undo history and moves no Version: it
drives no geometry. The mirrored hand of a part shares its source.

**What makes a made part is found, not stored** (`ui::FindOutput`,
`src/ui/PartSources.cpp`): a stored reference would dangle the day the job or
drawing is deleted.

| process | its output | checked | not checked |
|---|---|---|---|
| `sheet` | sheet rules and a FlatPattern on every body with bends (a body with none is its own blank) | each FlatPattern unfolds: its own result when it is active, else a COPY of the folded body unfolded with `sheet::Unfold` (a boolean writes onto its arguments), kept per document version | bend rules (`check_sheet_metal`) |
| `tube` | every body a member of the cut list (`tube::MemberBodies`) | | formers and straights (`check_tube`) |
| `machined`, `turned` | a CAM job holding the part with an operation, or a drawing with a view of the part | | whether the job cuts it right (`cam_verify`) |
| `printed` | a print process on the part, or on a plate holding a Derived copy of it | | printability (`check_print`) |
| `layup`, `cast`, `weldment` | a drawing with a view of the part | | the mould, pattern or jig |
| bought | a part number (or a standard designation) | a catalogue mass, when given, within 2 % of the row's mass (`partsource::kCatalogueMassTolerance`; a mass override makes an envelope exact) | that the vendor stocks it; the mass when no catalogue mass is given |

A drawing of an assembly the part is in is not its drawing: a part is made
from its own. **`check_sources {assembly?}`** (`ui::CheckSources`) answers
per BOM row: its source, vendor, part number, process, the output found, and
`checks` [{`what`, `state`: pass | fail | not_checked, `why`}]. Unsourced
fails, and `suggest` names the source the part looks like (a print process,
sheet rules, a CAM job, tube rules, an Import as its first feature)
without assuming it. `ok` only when every row passes; `failing` names the
rows. The [`sourced` requirement](../requirements/README.md#measures) reads
it, keyed on the assembly and every part's source, print process and recipe
(its chain hash: a session's instance and version counters made the row
stale on every reopen) and every job's and drawing's parts
(`ui::SourcesStamp`).

`set_part_source {part?, source, vendor?, part_number?, url?,
catalogue_mass_g?, process?}` sets it (a key of the other kind is refused,
and so is the same source again as an edit: no undo step);
`get_part_source {part?}` reads it with the `effective` source and the
output found. In the GUI it is the **Source** section of a part's Variables
panel, under Print process (`src/ui/SourcePanel.cpp`): a process is declared
as it is picked; Bought fills a draft that Apply declares once it names a
vendor and a part number; a made part shows what makes it, or what is
missing. A drawing's parts list says `BOUGHT`, the process (`SHEET`,
`PRINTED`, ...) or `UNSOURCED` in its KIND column.

## Mass items

A design's mass is more than what is modelled: a gearbox not yet drawn,
the wiring not routed, the paint. A **mass item** is mass with no body,
held by an assembly beside its occurrences (`MassItem`,
`src/core/Occurrence.h`, in the assembly's id space and its undo, saved as
its `mass_items`): a `name`, `mass_g`, a `basis` (`measured`, `datasheet`,
`estimate`; [where a number came from](../inspect/README.md#where-a-number-came-from))
and a `note`, and where it is, one of:

- `at {position_mm}`: a point of the assembly;
- `at {occurrence, position_mm?, frame?}`: riding on a part's occurrence
  (an id or an id chain "2/17" into a sub-assembly): a point of its part
  (`position_mm`), or a Frame of the part (`frame`, its id or name, kept as
  the id), its origin plus `position_mm` along its axes. It moves with the
  occurrence: a mate, a motion study, and a mirrored occurrence, on which
  it lands at the mirror image;
- `spread_over [occurrences]`: mass that lies along things already
  modelled (paint on the bodywork, wire not routed): each named
  occurrence's mass (a sub-assembly's, every leaf under it) is scaled by
  the same factor, so their centres stay where they were and their
  inertias carry it.

A position is required for the first two forms and never assumed: a mass
with no place cannot move a centre, and putting it at the centre of mass
would make it invisible there. `inertia_g_mm2` (3x3, about its own point,
in the frame it rides: the assembly's, or the part's or the Frame's) is
optional; without it the item is a point.

`assembly::MassProperties` adds the items after the leaves: the total's
mass, centre, inertia and `by_source` include them; a sub-assembly's items
come through each of its placements (reflected in a mirrored one, as its
parts are), so a sub-assembly placed twice counts its items twice. The
answer lists them in `items` [{`id`, `name`, `mass_g`, `basis`, `note`?,
`place`, `center_of_mass_mm` (world; for a spread item the centre of what
it is spread over), `path` (the sub-assembly placement it came through),
`factor`? (a spread item's), `hidden`? (on a hidden occurrence),
`why`? (unresolved)}], so a reader sees what
was not modelled. `mass_properties {items: false}` leaves them out: the
measured design alone. They are not in the BOM (nothing is bought under
them), not in a clash and not in a study. An item riding on an occurrence
that is gone, or spread over one, is **unresolved**: named in the item's
`why` and the total's `unknown`, and the total's mass is unknown, as it is
for a body with no material. An item on a hidden or suppressed occurrence
weighs nothing, as that occurrence does. Each occurrence row a spread item
is on weighs it (its mass and inertia scaled, its centre kept); two items
spread over one occurrence add, they do not compound.

RPCs (`src/remote/RemoteAssembly.cpp`), each on the active assembly, each
one undo step: `add_mass_item {name,
mass_g, basis?, note?, at | spread_over, inertia_g_mm2?}`, `set_mass_item
{id, ...}` (the fields given replace those; `at` and `spread_over` replace
each other), `delete_mass_item {id}`,
`list_mass_items` (each with where it is now). Refused: both places or
neither, a position missing from `at`, an occurrence that is not a part's
or does not resolve, a Frame the part does not have, an empty
`spread_over`, a mass that is not positive, an unknown basis, an inertia
that is not a symmetric 3x3.

In the GUI they are rows of a **Mass items** section of the assembly's
occurrence panel (`DrawMassItemsSection`, `src/ui/OccurrencePanel.cpp`),
each with its mass and basis; the open one's name, mass, basis and note are
edited in place and it can be deleted, each an undo step. There is no "add"
there: an item is added by the RPC, which says where, since a position is
never assumed. Each item at a point is drawn as a small violet octahedron
where it stands, through the parts (`AppendMassItemMarkers`,
`src/ui/SceneOverlays.cpp`).

## Mass groups

A budget is read in groups: the frame, the accumulator, the driver. An
assembly holds **mass groups** (`MassGroup`, `src/core/Occurrence.h`, saved
as its `mass_groups`): an `id` (in the assembly's id space), a `name` and
its members, each an occurrence by id chain ("2/17"; a sub-assembly takes
every leaf under it) or one of the assembly's own mass items `{item: id}`.
A leaf belongs to the group naming the occurrence **nearest it up the
tree**, so a group can hold a sub-assembly while another holds one part
inside it; an occurrence or an item held twice is refused. What no group
holds is **`ungrouped`**, so the groups and it always sum to the total, and
a part added to the design shows up there as unbudgeted instead of nowhere.
A mass item named by no group belongs where it rides: an item on an
occurrence, or a sub-assembly's item, to that occurrence's group; a spread
item to the groups of the leaves it is spread over (its mass is in them).

`set_mass_groups {groups: [{id?, name, members}]}` replaces them all, one
undo step; a group keeps its id by naming it, or its name (a requirement
names the id); `get_mass_groups` reads them back with each member's name.
Refused before anything changes: a group with no name, two with one, the
name `ungrouped`, a group holding nothing, a member that is gone, an id
that is not one of the assembly's groups, an occurrence or an item held
twice. `delete_mass_item` refuses an item a group holds.

`mass_properties` on an assembly with groups answers `groups` and
`ungrouped` (`assembly::GroupShares`, read off the same
`assembly::MassProperties` as the total): each {`id`, `name`, `mass_g`,
`center_of_mass_mm`, `inertia_g_mm2` (about its own centre, world axes),
`by_source`, `bought_g`, `made_g`, `unsourced_g` (the leaves' mass by
each one's part source, a standard part bought; a mass item is no part,
so it is in none of the three), `leaves`, `items`, `unknown`?}. A group
with a leaf of unknown mass, an unresolved item, or a member that is gone
has an unknown mass, and `unknown` names why, rather than reading smaller.

Without groups, **`mass_properties {occurrences?, excluding?}`** weighs a
stated selection (`selection`, the same row): the leaves under any of
`occurrences` (every leaf when absent) and under none of `excluding`, with the
mass items riding on or placed through them. A mass item at a point of the
assembly itself rides on nothing, so it is in a selection only when
`occurrences` is absent. The car without its driver is
`{excluding: [<driver>]}`. Every occurrence named is checked first.

## Assembly cuts

A hole drilled through a stack of plates once they are bolted together, a
slot cut through a housing and its cover at once: one cut through several
parts, made where they stand. An assembly holds **assembly cuts**
(`AssemblyCut`, `src/core/AssemblyCut.h`, saved in its `cuts`), in its id
space beside the occurrences, mates and openings, and taken back by
assembly undo. Each is

- `kind`: `hole` (a diameter, stated or derived from the clearance `fit
  {thread, kind: close|normal|loose}` it is drilled for, at one or more
  points on its plane) or `extrude` (closed outlines on its plane:
  circles and polygons; a rectangle given by its size is a polygon);
- its plane, an origin, a normal and an x direction, in the assembly's
  frame or riding an occurrence (`on`), in that occurrence's frame. A cut
  drawn on a part's face rides that part;
- its extent: `through_all` (the default; with `both_sides` it cuts both
  ways) or `depth_mm`, along the normal into the material (-normal);
- `targets`, the occurrences it cuts (a sub-assembly placement: every part
  under it); none, every part it passes through.

**It is the assembly's, and the parts stay as designed.** What a cut cuts
is a copy of the placed part with its bodies cut
(`Document::CutByAssembly`, cached on the part as the [mirrored
copy](#mirrored-occurrences) is, keyed by the tools in the part's frame),
made by `assembly::Flatten`, which every geometry consumer reads: the
viewport, picking, `mass_properties`, the BOM, the STEP export, drawing
views, sections, clash and contact checks. Mates, connectors and the solve
read the part as designed (`PlacedPartOf`), so a cut never feeds the solve
that places it, and a face the cut made is not a mate's. A sub-assembly's
own cuts cut its parts wherever it is placed, in its frame. A cut reaches
the part documents only when it is [pushed into
them](#pushing-a-cut-into-the-parts), on purpose: a hole the part should
carry everywhere, its own Hole (`fit_fastener {holes: drill}` writes those
per part too).

**It follows the parts.** A cut is made where the occurrences stand now:
move a target and it is cut where the tool now is; move the occurrence the
cut is drawn on and the tool goes with it, so a match-drilled stack keeps
its holes lined up. The copy is keyed by the tool in each part's frame (a
round hole by its axis), so a part that turns about a hole's axis is not
cut again. A motion study's poses are cut the same way, at each pose.

**What follows it.** Mass and volume are the cut bodies'. In the BOM a
part cut in the assembly is a row of its own, named "<part> (cut in
assembly)", `cut_in_assembly` naming the cuts; placements cut alike in
their own frames share one. In the STEP export a cut placement is its own
product, named as that row. Drawings, sections, clashes and contact read
the cut bodies.

**Refused, nothing changed.** A cut that would remove nothing from what
it names (or, with no targets, from any part) is refused when added or
changed, naming the targets. Afterwards, when a target moved away, was
deleted or its part changed, the cut keeps its definition and carries an
`error` in `list_assembly_cuts`, the answers of the cut RPCs and the Model
panel's row. An unknown kind or key, a hole with no size, an extrude with
no outline, a target or `on` that is not an occurrence of the assembly, a
`tapped` fit (an assembly drills clearance holes) and both a diameter and a
fit are refused naming what is accepted.

The RPCs (`src/remote/RemoteAssemblyCuts.cpp`): **`add_assembly_cut`**
`{name?, kind, face {occurrence, point_mm} | plane {origin_mm, normal,
x_dir?}, on?, profile? [{circle {center_mm, diameter_mm}} | {rect
{center_mm?, width_mm, height_mm, angle_deg?}} | {polygon {points_mm}}],
diameter_mm? | fit?, points_mm?, through_all?, both_sides?, depth_mm?,
targets?}` (a hole's points default to the plane's origin),
**`set_assembly_cut`** `{id, ...}`, **`delete_assembly_cut`** `{id}` and
**`list_assembly_cuts`**. Each answers the cut with its plane where it is
now and `cuts`, per part it cut, its `path`, `occurrence`, `part_id` and
`removed_mm3`. `assembly_cut_smoke` drives them, reads the exported STEP
back and checks its volume.

### Pushing a cut into the parts

When the designer decides the hole belongs to the part -- in every drawing
of it, every other assembly it goes into -- **`push_assembly_cut`** `{id,
targets?, all_placements?}` makes the cut the parts' own
(`ui::PushAssemblyCut`, `src/core/AssemblyCutPush.h`). `targets` are the
top-level part placements the cut cuts; none, every one it cuts.

**What each part gets.** The cut placed in the part's frame as Flatten
places it (`assemblycut::ToolIn`), at the end of the part's history: a
sketch on the cut's own plane in that frame (a hair out of it, as the
assembly's prism starts) and

- for a hole, a Point at each hole centre that drills this part (the
  others are another part's) and a Hole of the cut's diameter or `fit
  {thread, kind}`, `through` for a through-all cut, otherwise as deep as
  the cut with a flat floor (`drill_point_deg` 180), as the assembly's
  prism is. A through Hole's `depth` is read by nothing: it is the Hole
  tool's blind default, twice the diameter (what shows once Through all
  is unticked), not the cut's length;
- for an extrude, its outlines as lines and circles and an Extrude cut into
  the material: `through_all`, `through_all_both` for a `both_sides` cut,
  or as deep.

**It means what the cut meant when the part changes.** The features say
what the cut said, not where the part stood at the push: a through cut is
the part's own through-all, so a part made longer or thicker afterwards is
still cut through (one way from the plane, or both ways), and a blind cut
keeps its depth from the cut's plane. Flatten keys a through cut from past
the part's far side so that placements cut alike share one copy; the push
does not start there, since a part grown past that point would keep the
material it grew. Two placements of a part sharing one copy with the plane
at different heights above them get the farthest of those planes. **A hole
through all both sides is refused**: a part's Hole drills one way from its
sketch, so it would stop where the part ends now; draw it from the face
it is drilled from, or cut it as an outline. A part placed mirrored gets
the cut reflected back into its own hand. Both features are named after
the cut. The call answers the `parts` it wrote, each with its `occurrences` and
the `features` it added.

**The assembly side.** The pushed placements leave the cut's `targets`; a
cut that cut everything it passes through is left naming the rest; a cut
with nothing left is removed (`removed`, else the cut as it is now).
**One undo step** takes the cut and every part's features back: the part
commands are recorded on the assembly's step, as `fit_fastener`'s holes are
(`AssemblyHistory::partSteps`, `ui::AssemblyPartEdit`).

**The outcome is checked.** After the push every pushed placement must be
the solid the assembly cut made of it: if its volume differs (1e-6 of it,
or 0.001 mm^3), nothing is pushed and the call says by how much.
`push_assembly_cut_smoke` weighs every placement with `mass_properties`
before and after, centre included.

**Every placement of the part gets it.** The hole is now the part's, so a
placement the cut did not cut -- in this assembly, a sub-assembly or
another assembly of the project -- would be drilled too: refused, naming
those placements, unless `all_placements: true`. So are two pushed
placements of one part cut in different places, since each would carry the
other's hole too. A placement the cut already cuts the same way in its
frame is covered by the push and leaves the cut with the pushed ones.
**Configurations:** the features are new, so no configuration suppresses
them: they are in every configuration of the part, and a configuration
that suppresses a feature by id never names them. A configuration whose
parameters move the material is cut where the hole sits in the part's
frame; the tool is placed from the pushed placement's own configuration.

**Refused, nothing changed:** a cut with an `error`; a hole through all
`both_sides`; a target that is not
an occurrence, is named twice or is one the cut does not cut; a
sub-assembly placement (push it from the sub-assembly's tab, where every
placement of it gets it); a part that is not the project's to cut -- a
standard, route or spring part, a bought one, or one with a mesh body.
`NotInBatch`: it edits the part documents, which a batch's rollback does
not hold.

### Assembly cuts in the GUI

**Cut** on the assembly toolbar (`###tb_asm_cut`, `assembly.cut`,
`src/ui/AssemblyCutTool.cpp`) opens the tool window: click a face of a
placed part and a hole (or a rectangle) is put there, its outline drawn on
the face before it is added; another click moves it. Its size is a tenth
of the clicked part's smallest extent until one is typed. Through all or a
depth, every part it passes through or the ones listed; Add is disabled
with the reason while it would remove nothing. The Model panel lists the
assembly's cuts under **Cuts**, each with how many parts it cuts or its
error; a click opens one in the tool, the menu pushes it into the parts
(**Push into the parts**, every target) or removes it. A push refused says
why under the row, and when what stopped it is the part's other
placements, offers **Push into every placement**. `assembly.push_cut` in
the command table pushes the cut open in the Cut tool, its refusal and the
same button in the tool window. The refusal speaks the GUI's terms -- it
points at that button, and for two placements cut in different places at
unticking **Every part it passes through** -- where the RPC's names
`all_placements` (`ui::PushCutWording`).

## In-context editing

Double-clicking an occurrence (or "Edit in context", or `edit_in_context`)
switches to the part's tab with the rest of the assembly drawn around it as
ghosts. The part stays at identity and each ghost is placed at
`OccMatrix(edited)⁻¹ · OccMatrix(other)`, so no part tooling (sketch planes,
picking, previews, sections) has to know about the assembly. Ghosts come from
the flattened tree, are alpha-blended, unpickable and outline-free, and the
context re-solves after each part regeneration so mated ghosts track live.
Activating any other tab exits; the edits were ordinary part edits with
ordinary undo. Referencing assembly geometry from the part is not supported.
What the context offers is copies made once from where the parts stand,
after which they are the part's own numbers: `derive_occurrence` (a
[Derived](../modeling/derived.md#verbs) copy of a neighbour, placed where its
ghost is) and `derive_pattern` (a
[copy of a neighbour's hole pattern](../modeling/holes-and-threads.md#a-copy-from-another-part)
on the face that touches it, its origin and turn read off the placement).
The one exception is written by the assembly, not read by the part: an
[opening](routing.md#openings) cuts a panel where a route or a part passes
through it, as an `Opening` feature the assembly keeps current and the part
holds as a snapshot.

## Fasteners

`add_fastener` / `fit_fastener` place standard hardware as ordinary
occurrences of generated parts (one part per distinct spec, named by its BOM
designation). The screw, nut and washers ride on the parts they sit on
(attachments above), following the holes they sit in. `fit_fastener` also
adds a fastened mate across every interface the bolt spans, once per bolt, anchored at that bolt's hole, with
the DOFs read off where the parts already are so the solve moves nothing; the
extra mates of a bolt pattern are redundant-but-consistent loop mates
([solver.md](solver.md#closing-loops)). `check_fasteners` re-derives every
placed fastener against its current stack and the holes it runs through
([checking placed fasteners](../parts/README.md#checking-placed-fasteners)),
and under a load -- stated, or read off a solved assembly study's bonded
interfaces -- says whether each bolt holds, row by row, against its
property class and preload
([what a bolt carries](../parts/README.md#what-a-bolt-carries));
`set_fastener_preload` states how a placed screw is tightened, and a
`fasteners` requirement holds the verdict
([fasteners](../requirements/README.md#fasteners)).
The standards and sizing are in [../parts/README.md](../parts/README.md).

A bolt does not need its holes first. `fit_fastener {through}` bolts through
whatever stack lies under a point on a face, reusing the holes it finds and,
with `holes: "drill"`, match-drilling each layer that has none;
`fit_fastener {along}` lays a row of them along a panel's edge or a flange,
as a hole pattern on the panel copied into every part the row crosses
([deriving a fastener](../parts/README.md#deriving-a-fastener-from-a-hole)).
Either is one undo step, holes and hardware together, and a call that fails
part way leaves no hole behind
([placing is one undo step](../parts/README.md#placing-is-one-undo-step)).

A **fastener mate** is marked: `Mate::bolted`, saved as `bolted: true`
(v274) and listed as `bolted` by `list_mates`. It is named "Bolted", but
the name is a label -- a renamed one is still the one a pattern mate's
conflict check replaces. A file older than the mark reads its fastened,
non-joint, non-pattern mates named "Bolted ..." as marked, once, on load
(`BoltedFromNames`, src/core/io/Serialization.cpp); a marked joint or
pattern mate is refused (golden `assembly/v274-bolted-mate`).

### Fasteners in a pattern

`fit_fastener {pattern: {occurrence, inner_path?, feature_id}, standard?,
nut?, washer_under_head?, washer_under_nut?, washer?, name?, dry_run?}`
fills every hole of a [hole pattern](../modeling/holes-and-threads.md#hole-patterns)
where `occurrence` places it (`ui::FitFastenersToPattern`,
src/ui/FastenerActions.cpp). The head goes on that part. Each hole's rim is
the mouth of the Hole drilled on the pattern on the side away from the
joint frame -- the circular edge of its bore (a countersink's, on a
countersunk hole) lowest along the joint frame's Z, found from the faces the
Holes name by the pattern's hole ids (`ui::RimOfPatternHole`) -- and each
joint is the one the rim path derives from it, with the pattern's `thread`
as `size` (checked against the hole as ever; another `size` is refused).

- **Where a nutted joint ends.** The parts a joint clamps are the ones the
  pattern mates join along its axis: this pattern, the pattern mated to it,
  the one mated to that (a spacer between panel and tab), in order. With a
  `nut`, each hole's joint ends at the far rim of the last of them -- what a
  `far_end` pick says on the rim path -- so an axis that carries on into
  another part past the joint (a tab screw's line meeting a panel 28 mm
  further down) no longer reads as a blind hole with its nut refused. A hole
  whose derivation fails so ended is derived without it, as before.
- Every hole is derived dry first; one refusal refuses the call naming the
  hole ("hole 2 of 'Panel/Panel holes': ..."), and nothing is placed.
- Refused for a pattern with no Hole on it in that part ("'Tab/Tab holes'
  has no Hole: the part is not drilled"), for a hole a placed screw already
  runs through (list_patterns' `fastener`), with `far_end` (one axis's),
  and for an id that is no pattern of the part (naming its patterns).
- Placed, the joints are one undo step. The answer is `pattern` (its path),
  `fits` [{hole, ...each the rim path's keys}] and `located_by`; `name`
  names hole k's screw "<name> k" and its nut and washers after it.

**Only hardware.** On either path, `pattern` or `rim`, an interface whose
two leaves a pattern mate joins, with a hole of its patterns on the bolt's
axis, gets no fastener mate: the pattern mate is the joint, and a mate held
where the parts happen to stand would only fight it. Its `mates` is empty
and the fit names the pattern mate as `located_by`. An interface no pattern
mate covers is mated as before; seats and attachments are unchanged. A
pattern mate added later over fastener mates finds the consistent ones
redundant and refuses the others until `replace_fastener_mates` removes them
([pattern mates](#pattern-mates)).

**In the GUI**, a click on a hole of a pattern in the Fastener tool offers
**Fill the pattern (N)** (`###fastener_fill_pattern`) beside Place, with the
ghost joint in every hole (`ui::PatternOfRim` finds the pattern: a
HolePattern of the leaf's part, with a Hole on it, one of whose holes lies
on the picked rim's axis). It is disabled saying why when a hole refuses.

The SDK's verbs are `part.hole_pattern(on, points=..., thread=...,
drill=...)`, `part.copy_pattern(source, anchor, ...)`,
`asm.fasten_by_pattern(pairs)` and `asm.fill_pattern(occurrence, pattern)`
(docs/scripting/sdk.md).

`tests/test_pattern_fastener.cpp` fills a pattern and compares each joint
with the rim path's on the same hole, ends a nutted joint at the mated
part's far face with a plate on the axis past it, refuses each case above
with nothing placed, gives a pattern-located interface no fastener mate on both paths,
finds fastener mates redundant under a pattern mate added later, judges
`no_hole` and `misaligned`, and reads the mark from the golden and from an
older file's name; `tests/joint_pattern_smoke.py` fills one over the RPC
(the screws following a moved hole and riding with the panel, the check
clean); `tests/fastener_stack_smoke.py` and `tests/test_actions.cpp` cover
`fit_fastener {through}` and `fit_fastener {along}` (stack traversal, match
drilling, edge/opening skipping, pattern creation and copying); the GUI tests
`parts/fill_the_pattern_places_every_screw` and
`parts/a_bolt_through_a_point_drills_its_stack` click them.

## Joints and attachment

A mate PLACES a part; it does not hold it. An assembly placed perfectly by
fastened mates (or `derive: pose`) can have nothing physical holding half
of it — a seat with no bolts, a firewall that only touches the frame — and
`fixed` does not say otherwise: it anchors an occurrence for the solve.
The attachment check is the question that is left: what holds each part to
the ground?

**Joints are mates.** A mate carrying a `joint` (`Mate::joint`,
`src/core/Occurrence.h`) says what holds its two parts where no fastener
does: `weld`, `braze`, `bond`, `press`, `clamp` or `clip` (an unknown kind
is refused naming the six). Each side is a connector anchored on a FACE (an
origin or a frame is refused: a joint joins material), with `inner_path`
reaching a part inside a placed sub-assembly. `add_mate {joint: {kind,
weld?}, a, b}` adds one: fastened (a press fit or a clip may take a moving
type; a weld, a braze or a bond does not move), its pose read off where the
parts stand (`derive: pose`), so adding it moves nothing; the numbers and
limits a mate otherwise takes are refused with it. It refuses faces more
than 0.1 mm apart, naming the gap. `set_mate {joint}` changes a joint (its
weld included) or makes a mate one, and `joint: null` makes it a plain mate
again; a fastened mate reads its pose again then, since a joint's connector
frame differs. `list_mates` reports `joint`; `remove_mate` removes one. A
weld across three parts is pairwise joint mates.

A joint mate HOLDS rather than drives ([holding
mates](solver.md#holding-mates)): it places a side only when nothing else
does -- the held part follows the part it is held on -- and is taken after
every other mate, so it never anchors a mechanism; with both sides placed by
something else it is a check, `holding` or `held_apart` (its faces more than
0.1 mm apart, both sides named; not an error). Fasteners stay as they are:
`fit_fastener` makes plain fastened mates, which sit beside joint mates on
the same parts.

**Where a joint lives.** A mate whose two sides lie in the same top-level
placement -- one occurrence, two inner paths -- can place nothing there:
that placement is placed whole. `add_mate` (and the Joint tool) refuse it,
saying to author it in the lowest sub-assembly that holds both parts, in its
own document. So a joint lives in that document, and every reader reads it
through every placement of it (`attach::JointMates`): its path is the
placement ids down to that document, then the mate's id, which is how a
drawing's weld note names it.

A face a later feature MODIFIES -- a hole drilled
through a welded floor, a chamfer on its edge -- is followed to the one
face its name became through whole, unsplit `;M<tag>` steps, as a
fastener's seat is (`assembly::FollowedFace`,
[toponaming](../modeling/toponaming.md#resolution-and-failure)); a face
split in pieces names no one face, and the joint is refused naming the
feature that split it. A joint mate's connector frame stands on its face's
surface, not at its centroid, so the hole moves nothing the weld holds.
A [fastener mate](#fasteners)'s faces are followed the same way (a hole
drilled through the plate its screw clamps after `fit_fastener` made
it); a mate of no such kind still names the one face it meant. A
face named with the id of the feature that MADE
it (`list_elements`' `made_by`) where its body was created by another is
refused naming the id to use ("reference it as {feature_id: N}"), as a
Fillet's and a Shell's references are.

One feature can make several bodies -- an import one per solid of the file,
its faces named by body (`12/b3/...`), a cope its tube's two pieces -- so a
connector's face is looked for on each body that feature made, and resolves
on the one whose names hold it (`assembly::ConnectorLocalFrame`). It looked
on the first only, so every face of an imported part's second and later
solids was refused as a joint was added, though `add_mate {dry_run}` had
found the pair touching. A joint that is refused as it is added names the
side, its face and the resolver's reason ("side a's face '12/b2/face5' on
'Kit' does not resolve to a connector frame: face ... not found on its
part").

**Connectors at a point (`at_mm`).** Any mate connector (`add_mate`,
`set_mate`) may pass `{occurrence, at_mm: [x, y, z], toward?: [dx, dy, dz],
inner_path?}` in assembly coordinates instead of `{face}` (`ui::FaceAtPoint`,
`attach::NamedFacesAtPoint`). It resolves through `inner_path` to the
named face of that leaf's part within `0.1 mm` (`attach::kJointTouchMm`),
taking a printed reference on imported parts and always addressing faces
through the body's creator feature id (`body.createdBy`) so cope-split tubes
name a valid face. If `at_mm` falls on an edge or corner touching multiple
faces, `toward` (or facing the other side on a joint mate) breaks the tie;
otherwise the call refuses naming all touching faces. If no named face is
within reach, it refuses naming the nearest named face and its distance.

**Joined where they touch.** `add_mate {joint}` with no `face` on a side finds
the faces itself (`attach::TouchingFaces`): every pair of NAMED faces of
the two parts within 0.1 mm whose normals face each other where they meet
-- a box's side standing on a plate along its bottom edge is not a pair --
with the contact each holds (the smaller face's area times the share of
a grid over it within 0.1 mm of the other; 0 for a line contact, a tab's
end on a tube). A face named on one side keeps the pairs on it. One pair,
or one holding four times the contact of the next, is joined; `all: true`
joins each pair; several alike (a bar across two rails) are refused
naming them, and two parts apart are refused with the gap. The answer
carries the `faces` found (and, with `all`, `joints`: one mate a pair).
`ui::PlanJointWhereTouching` is the one rule:
the RPC and the Joint tool's **Where they touch** mode both read it.
Body pair by body pair, only the pairs whose boxes come within the touch
(and a millimetre) are meshed, and of their face pairs only those whose
meshes are within the touch and both deflections are measured exactly;
only when none touches is every pair walked to its nearest faces, for the
gap the refusal names. A tab welded to the car's frame, 82 tube
bodies, walked every tube to its nearest point and collected every face
pair of the far ones: 2-4 s a joint, the car's five such welds 13.6
s, then 2.4 s with the same answers. A clip's spacer on the same frame
still meshed all 99 tubes the first time and measured 34 face pairs on
the curved tubes near it every time, 2.3 s a placement; it meshes the
two or three tubes it is near and measures the pairs that touch
(`test_attachment.cpp`).

**Joining sets.** `add_mate {joint, a: [...], b?: [...], all?: bool,
per_body?: bool, dry_run?: bool}` runs off the frame as a cancellable
`join` job (`attach::PlanJoinSets`, `ui::StartJoinSetsJob`), sharing leaf
and body bounding-box pruning, `BodyWithin` collision-mesh filtering, and
exact touching-face detection with `attach::Check`: each leaf under `a`
is paired with each leaf under `b` (or `a` with itself when `b` is
omitted). With `per_body: true`, every body of each leaf in `a` must touch
something in `b` (otherwise the uncovered body's nearest neighbour and gap
land in `apart`). Without `all: true`, leaf pairs with multiple alike faces
stay unjoined and are reported under `alike`. Pairs whose two leaves lie
inside one top-level placement refuse the call before adding any mate,
naming the sub-assembly document; `dry_run: true` returns the full plan
(`mates`, `apart`, `alike`, `same_placement`, job `work`) without mutating
the assembly. Added mates land in one undo step. The plan names leaves by
their place in the assembly as it was flattened, so when the assembly or a
part changed while the job ran, or another tab came to the front, the
call is refused, joining nothing
([a landing that was overtaken](../ui/long-operations.md#a-landing-that-was-overtaken)).

**The graph** (`attach::Check`, `src/core/Attachment.{h,cpp}`): one node
per visible leaf part of `assembly::Flatten`, an edge for each thing that
holds two of them, each credited only when the geometry agrees:

- a **joint** mate whose two faces, placed, are within 0.1 mm — read from
  every document of the tree, each side's path prefixed by the placement it
  is read through, so a weld inside a placed frame holds there (a mate the
  configuration suppresses is not there);
- a **screw** (a fastener whose profile is a screw) and every leaf its shank
  passes through or into, from under the head to its length, probed at the
  widest clearance radius as `check_fasteners` probes — nuts and washers
  are leaves on that list, so a bolt and its nut are a chain;
- a **seat part** (a bearing, a spherical bearing, a rod end, a spherical
  inner ring) and every leaf it touches within 0.05 mm: a press fit, a ball
  in its ring at the drawn clearance;
- a **kinematic mate** (revolute, slider, cylindrical, ball) with a seat part
  on one side, while its two sides lie within 0.5 mm: a wishbone through a
  spherical bearing is attached, moving;
- a **route** that builds (its part held by the parts its stops are on:
  [routing](routing.md#the-route-part)) and a **spring** that stands (its
  part held by the parts its two ends are on, as a coilover's coil is
  between its collar and its seat: [springs](#springs)).

Touching alone and mates alone are not attachment: the report says that is
all a part has.

**Ground** is what `ground` names: top-level occurrence ids or paths of
names (`"Frame (car)/Frame"`; a sub-assembly's path takes everything in
it). Without it, the parts fixed at every level — and when those are more
than one held piece the check is refused, naming the pieces, because which
of them is the ground is the question `fixed` cannot answer.

`check_attachment {ground?, occurrences?}` answers `ok`, the ground, and
`floating`: the parts with no path to the ground, grouped by the piece they
form (a panel and its screws, held together and not to anything), each
with its mates by kind, the parts it touches, its nearest neighbour and
the gap, and one line to read. `refused` lists what would hold if its
geometry agreed: a joint mate whose faces are apart, a screw that holds one part
to nothing (with the next part past its end and the gap), a mate through a
seat whose sides are apart. `occurrences` limits which parts must reach the
ground, and the work: the graph is built out from those parts, a round
at a time -- the joints of the leaves reached first, then their screws,
seats and mates -- and a leaf whose piece already reaches the ground is
not looked at further. So a system is checked for what it reaches, and
`refused` and `credited` are what was met on the way (`limited: true`).
An `attached` requirement holds it
([attached](../requirements/README.md#attached)).

A **weld or a braze makes the pair one piece**: `bom` lists each set of
parts welds join as a `weldment` (`{parts}`; the parts stay rows of their
own), and an assembly study refuses a welded neighbour as a `contact`
participant (a weld does not lift off; it is `bonded`).

What a floating part touches and how far its nearest neighbour is are read
off the tessellations (a lower bound, within their deflections: a report,
not a measurement); every credited hold is exact.

**What it costs.** Two bodies are judged by their collision meshes first
-- triangles further apart than the limit and both deflections are apart
-- and then exactly, but FACE AGAINST FACE: the face pair the meshes found
nearest, then each face pair whose triangles come within the limit and
both deflections, nearest first, until one is within. Extrema between
whole bodies (a bearing against its upright) were seconds a pair, and a
net of face pairs two deflections of a metre-long tube wide was most of
the rest. A screw is traversed against only the bodies whose oriented
boxes its shank passes; a seat is judged against only the leaves whose
boxes come within 0.05 mm of it. The pieces of work run in parallel
(`parallel::For`, the shapes warmed first, `core/Parallel.h`). Bodies and
answers are kept between checks (`attach::Cache`): each body's deep copy
and mesh by the shape it was taken of, each answer by exactly the bodies
and placements it read, so a second check after a small edit measures
only what moved, and `work` in the answer says how much was measured and
how much `reused`. On the FS car's 840 leaves the check took about 250 s
on the frame, and one system as long; it is now a job ([long
operations](../ui/long-operations.md#the-attachment-check)) holding the
frame 0.2 s to copy the bodies, and took 10 s for the whole car, 1.3 s for
the cockpit's 48 parts, 0.1 s for a second check and 2.4 s after moving
one part (measured 2026-12 on 22 threads) — `check_attachment`'s log line
says where the time went and what was measured.

**Where it still goes.** On the car, half the workers' time is screws:
`parts::TraverseAxis` classifies points against the solid
(`BRepClass3d_SolidClassifier`, whose ray is tested against every B-spline
edge near it by a global optimisation), now only once per material
interval where the crossings alternate cleanly in and out
([deriving a fastener](../parts/README.md#deriving-a-fastener-from-a-hole)). The other half is
seats against the frame's tubes: a tube a metre long is meshed to 2 mm, so
"within 0.05 mm" asks its triangles within 2 mm of a bearing's.

In the GUI, Joint on the assembly toolbar (`###tb_joint`) opens a tool
window: the kind as buttons, a face on each part, the gap, and Add
(disabled, with the reason, while the faces are apart). **Where they
touch** (`###joint_mode_touch`, beside **Picked faces**) picks a PART or a
set of parts on each side (`Pick`, `+ Add`, `Use selection`, `Ctrl+click`,
`Clear`, and `Per body`) and finds the touching faces as `add_mate {joint}`
without faces does: for one pair, the window says which face pair Add
joins or why none (the gap, no named faces touching), and when several
pairs touch alike it lists them and offers **Join each pair**; for sets
(off-frame `join` job), it displays `pairs to join`, `apart` with gaps,
and `alike` pairs before adding all planned mates in one undo step. The
mode stays chosen for the next joint. The BOM window's
Check attachment runs the check with the default ground, as a job (the
bar and a Cancel in its place while it runs); the Model panel
then marks each top-level occurrence holding a floating part with a dot
and `floating`, its tooltip saying why, until the assembly changes. The
tool adds joint mates (one undo step, one solve), refuses a second side in
the first side's placement, and they are listed among the Model panel's
mates: a flame glyph and the kind in the row's tail, a broken-link glyph
while held apart, and the verdict in the tooltip; Delete on a row's menu.

### A weld's size

A weld joint may say its weld (`MateJoint::weld`, a `WeldSpec`): its `form`
(`fillet`, `butt` -- a square butt --, `v` and `bevel` -- the single-V and
single-bevel butts --, `plug` or `spot`, ISO 2553's elementary welds), a
fillet's throat `a_mm` (ISO 2553's `a`), its
`length_mm` (none: all along the joint) and `both_sides`. All optional: a
weld nobody has sized is still a weld. `add_mate {joint: {kind: weld,
weld}}` states it, `set_mate {joint: {kind: weld, weld}}` changes it (no
`weld` unstates it), `list_mates` reports it. Refused on any other kind, for a size that is not positive and
for a throat on any form but a fillet. Nothing in the attachment check reads it; a
drawing's [weld notes](../drawings/README.md#weld-notes) write it.

## Clearance assertions

A declared clearance between two top-level occurrences is a project
requirement ([requirements](../requirements/README.md#clearance-assertions)):
`add_assertion {name, a, b, min_mm, mode?, why?}` states one on the active
assembly, `verify_assertions` measures them (in mesh mode the tessellation
tolerance is subtracted from the measured gap), `list_assertions` reports
without measuring (`stale` when either occurrence, or what it places, has
changed since), and an assembly saved with `assertions/` loads them as
requirements.

## Opening a big assembly

What opening an assembly costs, measured on the Formula Student car (9
sub-assemblies, 2009 placements of 317 part bodies, baked geometry; RTX
4060, under other load, so each figure is a range):

| | headless | windowed |
|---|---|---|
| `open_project` | 1.1-1.4 s | 0.38-0.46 s (1.32-1.65 s before the fit left the frame) |
| first projection | 2.0 s (the first capture) | no frame waits: the parts appear over 2-4 s |
| after it | idle | 2 ms of UI a frame |

- **Loading the files** is under 0.1 s: every part reads its baked geometry
  ([versioning](../versioning/README.md#baked-geometry)).
- **The camera fit** bounds every visible part body by its tight box
  (`FitCameraToDocument`). `VisibleSceneBounds` warms the boxes on every
  core first (`CADShape::WarmTightBoxes`,
  [modeling](../modeling/README.md#bounding-boxes-are-memoized-on-the-shape));
  one body at a time it was 98% of the open, 3-7 s, and warmed it was still
  most of the open's own frame, about 1 s windowed.
- **Windowed, the exact boxes are a job.** An open whose assembly has 48 or
  more visible bodies without an exact box (`FitCameraOnOpen`,
  `src/ui/ViewActions.cpp`) frames it at once on the boxes that cost
  nothing (a B-spline by its control points: a little generous, about
  60 ms on the car) and starts a `fit-warm` job that bounds the exact ones,
  each on a deep copy as the tessellation's workers mesh one, on a quarter
  of the cores: the tessellation job has half of them and the frame needs
  one, and on every core the two starved the main thread into 0.5 s
  frames. When it lands (1634 bodies in 3.6-3.8 s on the car) the boxes are
  remembered on the DOCUMENTS' shapes, found by identity and placement, and
  the assembly is framed again on them, unless the camera was moved
  meanwhile, when the framing is the user's. Remembered only on the job's
  own handles they reached the documents through the shared memo, which
  holds 1024 boxes: the car has 2137 bodies, and the finish bounded the
  rest again on the frame, 2.1 s with the routes' saved runs and 5.3-6.5 s
  without. A body that appeared while the job ran (a route the open
  left to its own job rewrites its part) is bounded by another round of the
  job, up to three; past that the finish frames such a body on its cheap
  box. The finish computes no box: the GUI test counts them
  (`CADShape::TightBoxesComputedOnThisThread`) with the shared memo made
  smaller than the test's assembly
  (`CADShape::SetSharedTightBoxCapacityForTest`).
  Measured windowed under Xvfb, three opens each, the machine otherwise
  busy (load 3-6): `open_project` 1.32-1.65 s before, 0.38-0.46 s after;
  the slowest ping in the 8 s after it 0.10-0.15 s before, 0.08-0.11 s
  after. `--headless` frames on the cheap boxes too and bounds nothing on
  the open: the exact fit waits for the first look, which makes it before
  it draws
  ([rendering](../rendering/README.md#the-camera-fit-waits-for-a-look)),
  and where nothing can draw (`LOBOLE_RENDERER=none`, a renderer that
  could not be started) no look comes. The exact fit held the FS car's
  open on the frame 4 s on an idle machine (7.6 s loaded), and tripled the
  OM615's on every agent instance, for no image. A
  worker's box is `ExactBoxUnmemoized`, the same face-by-face bound
  `GetBoundingBox(tight)` makes (it was `AddOptimal`, which bounds a
  trimmed elementary face by its UV rectangle). The GUI test
  `assembly/a_big_assembly_is_framed_off_the_open` holds the job, the
  refit and the kept camera. The first visit to a tab is framed the same
  way (`SetActivePart`): the first `set_active_part` to an assembly of
  three of the cars held the main thread 5 s bounding them
  (`assembly/a_big_assembly_is_framed_off_its_first_visit`).
- **The first projection** tessellates each part body once, in parallel,
  and uploads it into pooled buffer memory
  ([rendering](../rendering/README.md#buffer-memory)); a device allocation
  per buffer was 10-22 s of driver time, and the windowed first frames a
  6.5 s stall more. Headless this runs at the first capture
  ([lazy projection](../rendering/README.md#headless-mode-and-lazy-projection)),
  and waits for every part: a capture shows the whole assembly.
- **Windowed, the tessellation is a job.** A frame's sync
  (`SyncDocumentRenderers(state, ProjectionWait::Frame)`) whose missing
  parts add up to `AppState::tessellationJobMinBodies` (48) bodies starts a
  `TessellationJob` (`src/ui/TessellationCache.cpp`) and draws what is
  cached; the job meshes on worker threads, grouped by TShape as the
  prewarm is, and each frame places the parts that have finished
  (`LandFinishedTessellations`, `RendererSync.cpp`) into the projection as
  it stands -- upload, outline asset, instances and pick meshes -- one part
  at a time for up to 8 ms of the frame. Fewer bodies (a part edit, a small
  assembly) are meshed before the frame draws, as before
  (`PrewarmTessellations`), so they appear whole in the frame that asked.
  - Measured with `tools/profile.sh --app ... --gui` on the car first: the
    1.65 s first frame was the prewarm (1.17 s, the main thread waiting on
    it), the outline adjacency (about 0.17 s, `BuildEdgeAdjacency`), the
    pick meshes (0.08 s) and the uploads; the open's own frame before it,
    1 s of camera fit. The adjacency is now built on the worker with the
    mesh ([rendering](../rendering/README.md#outline-adjacency-is-built-with-the-mesh)).
  - Now (windowed under Xvfb, the RTX 4060, three runs): the first
    projection's frame 2-4 ms; the job 2.0-2.3 s on 8 threads; the parts
    placed over 37-42 frames, 0.64-0.74 s of main thread in all and at most
    55-71 ms in one frame (one big part's upload and placements); `ping`
    answers within 0.16 s throughout, where it waited 1.9-2.6 s.
  - The landing's own line says where its time went (`Assembly: N parts
    (M instances) placed as they finished meshing ... [build, instances,
    picking, upload flush, tree walk; on the CPU]`). On the car as it is
    now (492 parts, 3570 placements, under Xvfb on the RTX 4060) it was
    1.5-2.2 s: build 0.6-1.2 s, of which allocating and freeing each
    frame's staging was most (now kept: [rendering](../rendering/README.md#buffer-memory)),
    the upload wait 0.6-0.9 s, and the pick 0.33 s, a copy and a walk of
    the triangles per placement (now one per body:
    [rendering](../rendering/README.md#picking)). After both, 0.3 s over
    57 frames, at most 37 ms in one: build 0.13 s, upload wait 0.12 s,
    picking 3 ms.
  - **A worker meshes a deep copy** of its body (`BRepBuilderAPI_Copy`,
    no triangulation), taken on the frame when the job starts
    (`StartTessellationJob`): the frames run meanwhile, and the document's
    shape may be meshed on the main thread too (a Derived copy on another
    tab, an in-context ghost, `LookupOrBuildTessellation`'s fallback) or be
    a boolean's argument, which writes to it
    ([inspect](../inspect/README.md#query-booleans-are-non-destructive)).
    A copy READS every face and edge it copies, so taken on the worker it
    read them while the frame could be writing onto them; the workers now
    never hold the document's shape (`TessellationJobReads`,
    `tests/test_tessellation_job.cpp`). One copy per shape, however many
    parts place it, taken on every core while the frame waits (a copy only
    reads, and nothing writes to the shape while the frame is there): on the
    FS car's windowed open (2472 bodies of 560 parts) 0.2 s of the frame,
    where one thread took 1.1 s.
    Every RPC but `ping`, `frame_stats`, `background_jobs` and
    `cancel_background_job` (`ui::WaitsForTessellation`) waits for the
    jobs before it runs (`FinishTessellationJobs`), so a call that runs the
    kernel never meets a worker reading the shape. It waits PARKED while
    the workers mesh (`JobGate`,
    [requests that wait](../architecture.md#requests-that-wait)), not on
    the frame: a `background_jobs` poll right after the FS car's windowed
    open held the frame 10 s waiting for them.
  - **A reader finishes it.** `SyncRenderersToDocument` (every capture,
    every RPC that resolves a render mesh) waits for the jobs and places
    everything; `RenderMeshesCurrent` is false while a job is pending, and
    a remote `screenshot` is held until it is not
    ([rendering](../rendering/README.md#screenshots)).
  - A part edited while it was meshed is dropped when it lands (its
    `PartStamp` moved) and meshed again by the next sync; leaving the
    assembly, or replacing the project, cancels the jobs (each worker stops
    at the body it is on). A `set_active_part` that leaves the assembly
    cancels them BEFORE the gate would park it (`remote::LeaveAssemblyMeshing`):
    what they mesh has nowhere to go once the tab is left, and parked behind
    them the switch lasted as long as the car's whole meshing.
- **After it**, the hover pick runs once per ray and scene, and not at all
  with the cursor off the window ([picking](../rendering/README.md#picking));
  both swept every triangle each frame, 21-45 ms. A MOVING cursor is a
  new ray each frame, and walks the tree of each B-Rep body its ray
  crosses rather than its every triangle
  ([picking](../rendering/README.md#picking)). Re-measured on the car
  (windowed under Xvfb, sampled by `tools/profile.sh --app --gui` over
  a sweep of the cursor to 28 places across it, 337 frames): the
  main thread spent 8 ms in `FaceSelector::PickFace` in all, at most
  0.3 ms a move, where the sweep of every triangle was 20 ms a frame.

The attachment check, requirement and clash checks and autosave do not run
on an open. `tests/open_big_assembly_smoke.py` opens a generated assembly of
the same shape (240 torus parts, 600 placements, sub-assemblies) in a fresh
headless instance with its renderer up and holds the first capture's device allocations and
main-thread CPU (cost) and `open_project`'s wall clock (responsiveness,
under `host_load`). The GUI test `assembly/a_big_assemblys_parts_land_as_they_mesh`
drives the job on a small assembly (threshold one body): the starting frame
draws nothing, later frames place the same instances a whole sync makes, a
reader's sync finishes it, and leaving the tab lets it go.

## Importing an assembly

`import_assembly {path, assembly, prefix?, rows?}`, and File > Import Assembly
from Project... (`file.import_assembly`), copy an assembly out of another
saved project into the open one, with everything it needs to work as it did
there. [`import_parts`](../modeling/README.md#importing-parts) is the same
code for parts on their own (`src/ui/ProjectImport.{h,cpp}`). (A STEP file's
assembly is [another import](../interchange/README.md#importing-an-assembly).)
What comes is a copy: it keeps no link to the file, and shares nothing with
what is here or with another import of the same file. Three imports of one
car are three cars, each with its own variables and its own pose.

The tab in front stays in front. Place the assembly with `add_occurrence`
(in the SDK, `app.assembly(r["assembly"]["id"])` opens it),
and move it, its mates and what is inside it with
[display poses](#display-poses) or [flexible placements](#flexible-sub-assemblies).

**What comes** is every document the assembly reaches by a document id:

| from | to |
|---|---|
| an occurrence, a route, a spring | the part or sub-assembly it places or writes |
| a relation | the part whose thread or cam profile it reads |
| a Derived copy, a hole pattern's copy | its source part, placed or not |
| an Opening feature, a swept volume, a route's or spring's part | the assembly that writes it or that it reads |

`docrefs::Visit` (`src/core/DocumentRefs.h`) is the one walk over those ids;
a new field that holds one is added there, and
`tests/test_import_assembly.cpp` scans the headers for one that was not. A
document that came for another reason than a placement is in the answer's
`not_placed`, with `because`: importing a panel whose opening the car's
assembly cuts brings the car. Each document comes whole: features, baked
bodies, materials, looks, assets, configurations, mates with their values
and limits, relations, routes with their solved runs, springs, motion
studies and their results, exploded views, mass items, reaction cases, cuts,
the assembly sequence. An imported file is kept in the part
([the file is kept in the document](../interchange/README.md#the-file-is-kept-in-the-document)),
so the source may move or go.

With them come the project's own things they read: its variables, and those
these read; its tables; its route types. **What stays** is answered by kind in
`left_behind`: the other parts and assemblies, drawings, CAM jobs,
simulations, requirements (clearance assertions of an older file with them),
studies of an older file, unread variables, templates and catalogs.

**Names never merge.** When any tab, variable, table or route type brought
has a name that is taken here, every name brought gets one number behind it,
the lowest that frees them all: `rim 2`, `rail_len_2`. The answer's `suffix`
and `variable_suffix` say which, so a name there is found here without a
table. `prefix` puts words before every name instead (`"Car A: "`, and
`Car_A_` for a variable), and is refused when a name is still taken.
Expressions, configurations' overrides and lookups follow. Two things may be
shared, and neither carries a machine's state: a tab folder, which is only a
grouping, and a route type that is here already with the same content, which
is a stock item's datasheet (`shared_route_types`). A generated part whose
component (`claim_component`) a part here already is comes without its
stamp, listed in `unclaimed`: the generator goes on finding its own.

**Ids** are renumbered as [`import_parts`](../modeling/README.md#importing-parts)
renumbers them. A motion result that was current reads stale where the ids
moved, since its input hash names them; run the study again.

**A rename builds nothing.** A feature's chain hash holds the variable names
and document ids in its recipe, so a renamed part would miss its saved
geometry. `Document::RenameInPlace` makes the edits and files each evaluation
under the key the recipe now has, provided every expression still gives the
value it gave. A route's saved run is re-keyed the same way when it read
current where it came from. `rebuilt` counts the parts built all the same: no
usable saved geometry. An Opening feature's own key is not re-keyed, so the
first solve of an assembly with openings solves them once and, finding the
same outlines, writes nothing.

**Refused, changing nothing:**

- a path that is not a project, and an assembly it does not hold (naming those
  it does);
- a document in it that does not read whole
  ([a lossy load](../versioning/README.md#a-lossy-load)) or is of a newer
  format. An older one is migrated as an open migrates it;
- a reference to a document its project no longer has;
- a name one of its expressions reads that its own project does not define and
  this one does: it would take a value nobody gave it;
- a feature that builds there and would not here;
- a project whose tabs, variables, tables or route types change here while the
  file is read.

A feature that was broken there comes broken, in `failed_features`. Work
autosaved and never saved in the source, or unsaved changes when the source is
the open project itself, does not come, and `warnings` says so.

**Off the frame.** The read, the renames and every check run on the
`import_project` job
([long operations](../ui/long-operations.md#importing-from-a-project)).

### Undoing an import

An import is one step on the project's history, beside the
[project variables](../variables/README.md#undo): undo takes its tabs,
variables, tables, route types and folders out together, and redo puts them
back under the same ids, with any edit made in them meanwhile. While
something outside still uses one of them -- an occurrence, a copy, a drawing,
a simulation, an expression, a requirement -- the undo is refused, naming it
(`undo`'s error; a window in the GUI), and the redo while another tab has
taken one of its names.

## Clash sweeps: what a check costs

- `Measure::ContactBetween(..., wantDistance)` runs an exact boolean (overlap
  volume) and, only when asked, an exact distance pass. A motion study passes
  `wantDistance = false`; the reply then carries `distanceKnown = false`
  instead of a 0.0 that would read as contact.
- A distance test cannot replace the boolean: one solid entirely inside
  another has its boundaries far apart.
- Parallelism is across pairs: `motion::Run` uses `parallel::For`; `RunSweep`
  (`RemoteContact.cpp`) runs its own pool sized by `parallel::Workers()`.
  Both run exact checks on `cad::BooleanWorkers` threads: half the machine
  where the kernel queues its booleans on one lock
  ([performance](../performance/README.md#the-kernels-error-handler-lock)).
  A motion run solves every sample first (in order: each solve starts from
  the last) and then checks EVERY sample's candidate pairs in one batch, so
  a pair that costs seconds at every pose -- a worm against its wheel --
  runs on all the cores at once instead of one sample's check waiting for
  the last one's. The pan/tilt head's exact pan study (48 samples, 1294
  pair checks) went from 144 s to 54 s by that alone. A cancel during the
  batch keeps the leading samples whose every check landed; one during the
  solves keeps none (a sample is finished when it is checked), except on a
  kinematics-only run, whose sample is its solve.
- A pair at a relative pose an earlier sample of the same run already found
  CLEAR (the same two bodies, B in A's frame equal to within 1e-9 per matrix
  entry: a dwell, a full turn come round) takes that answer instead of a
  second boolean (`pairs_repeated`); a clash is asked again, since where it
  is is in world space.
- **An exact study asks a boolean only where one can answer.** Two more
  kinds of pair are answered without one, with the answer the boolean gives:
  - **A seat**, by the range search's rules
    ([a seat is asked once](#a-seat-is-asked-once)): a pose the same up to
    the two bodies' own turns, or a ball whose centre its socket holds, takes
    the answer of the earlier sample it repeats, and counts in
    `pairs_repeated`. Only within one pair of occurrences, so the press fit a
    clear answer lists is that pair's own; not when that sample clashed or
    could not be checked; and not for a pair with a snap hook's nose, whose
    depth is a measure of each pose.
  - **A pair the two meshes prove apart** (`Measure::ProvenApart`, the rule
    [a named pair](../inspect/README.md#threads) skips its boolean by): the
    tessellations further apart than both deflections and the contact fuzz,
    and neither solid inside the other. A wishbone's end stands inside the
    rim's box at every sample, 30 mm from the rim. Each body is meshed once,
    on a copy (`collide::MeshOf`), and the answer goes into the contact
    cache as the boolean's would. A rigid pair, one boolean a run, meshes
    nothing of its own, and mesh mode is as it was.

  Every link from one sample to another is made on the run's own thread
  before the booleans start; what the workers share is read-only.
  `exact_checks` says how many booleans ran (absent on a run read back from
  its file). The car's twelve suspension studies validated: 96,086 booleans
  became 7,888 and 6,570 CPU-s became 420, with the same answers.
- Shapes are warmed single-threaded first, and every query boolean is
  non-destructive ([inspect](../inspect/README.md#query-booleans-are-non-destructive)).
- Pairs are box-pruned before the exact check, and pairs rigid to each other
  across the motion are checked once, at the first sample, then skipped
  (`pairsRigidChecked`, `pairsRigid`).
- Exact queries on spline-heavy bought parts (imported STEP motors, drivers)
  dominate sweep time.
- SDK: `Asm.check_clashes()` (`python/lobole/sdk.py`) is the whole-assembly,
  exact, volume-only gate (`interference`; refuses mesh mode or a named-pair
  restriction). `Asm.check()` is the contact, connectivity and near-miss report
  (`contact_report`, `near_tol` default 1.0). `interference` takes
  `mode: exact|mesh`; the motion RPCs call it `clash_mode`.

## Exact contact reuse across motion runs

`collide::ExactContactCache` (`src/core/CollisionCache.h`) is owned by
`AppState::motionContacts` and passed to the motion runner. It holds up to
50,000 exact pair results, FIFO eviction, keyed on both geometry identities,
both placement ids and the exact bits of both world matrices — no pose
rounding. Only successful answers are cached, clashes included; an unknown or
failed boolean is not clearance. A CLEAR answer is also found by the pair's
relative pose, to within 1e-9 per matrix entry (OpenCASCADE's confusion
distance is 1e-7 mm), so two bodies carried together, or a `recompute` whose
solve landed a hair away from the last run's, is a hit; a clash is matched
only at its exact world poses. Motion replies separate `pairs_cached` and
`pairs_repeated` from `pairs_executed`, and `exact_checks` is how many of
those ran a boolean. The cache is not serialized.

## Background motion copies without regenerating

A background motion run copies every document under the assembly
(`ui::CopySubtree`) so the worker shares nothing with the tab -- each (part,
configuration) placed once (`assembly::SubtreePartConfigurations`), however
many occurrences place it. The copy is
`Document::CopyWithGeometry`, not the plain copy constructor, which ends in
`Regenerate()`: it hands the copy the source's bodies as baked geometry, and
the tip-hash comparison an opened project uses decides whether they still
describe the feature list. It returns `std::unique_ptr<Document>` on purpose —
`Document` declares a copy constructor, so it has no implicit move, and
`make_unique<Document>(CopyWithGeometry(...))` would run the full-regenerating
copy on top. `tests/test_document_copy.cpp` asserts identical saved
bytes and `LastRegenStats().executed == 0`. The GUI panel shows the run's
fraction and a Cancel (`OccurrencePanel.cpp`); `motion_status` reports the
running job's id and fraction.

## Background motion copies share no shape

The bodies `CopyWithGeometry` hands its copy are the source's own: the copy
holds the same TShapes, and with them everything OpenCASCADE writes onto a
shape. While a job's worker reads its copies the frame goes on with the
live documents -- the renderer meshes a body it has not drawn yet
(`PrewarmTessellations`, `LookupOrBuildTessellation`), an export meshes one
at its own tolerance (`CADKernel::SaveSTL`, `MeshExport`), an edit's
feature cuts the body it was handed (`CADShape::Difference`, a destructive
boolean) -- and each writes a triangulation, polygons or p-curves onto the
faces and edges the worker's booleans and bounds are reading at that
moment. That is the race the [boolean rule](../architecture.md#threading)
is about, between the frame and a job instead of two workers; a stand-alone
program meshing a shape on one thread while another runs non-destructive
booleans on a shape holding the same TShape faulted (SIGSEGV) in each of
three 15 s runs, and ran clean with a deep copy.

So the copies a motion job takes (`ui::MotionWorkerCopy`, through
`ui::CopySubtree`: `motion` runs, `mate_range`, a video's poses) pass every
body through `Document::CopyWithGeometry(other, shapeOf)`, and the shape
each gets is a deep copy (`CADShape::DetachedUnlocated(withMesh)`, at the
live body's location, its triangulation carried so a shape the frame has
meshed is not meshed again). `PrebuildMeshes` meshes those copies, a
mirrored hand and an assembly-cut copy too (a cut shares the faces it did not
cut with the shape it was cut from), on the frame before the worker
starts. `motion_clearance` already measured on deep copies of its own
(`motion::PrepareNearest`, `copies`).

The deep copies are KEPT, by live shape (`AppState::motionShapeCopies`):
the next job over the same assembly reads the same copies, so what is
remembered by shape identity still answers it -- the
[exact contacts](#exact-contact-reuse-across-motion-runs), the face frames a
mate's connector asks for, the collision meshes -- and only a body that
changed is copied again. What a run did not read goes when it is taken, and
a closed project's go with it (`MarkProjectOpened`). A part placed
mirrored is read as its opposite hand, and that is kept the same way:
`CopySubtree` flattens the live assembly first, which builds each mirrored
leaf's hand on its live part (`Document::Mirrored`, cached there until the
part regenerates), and `CopyWithGeometry(other, shapeOf)` carries a current
hand into the copy through `shapeOf`, so its bodies are kept copies of the
live hand's. A copy left to reflect its own bodies made new shapes on every
run, which the collision meshes meshed again and no memo kept by shape
knew. The collision meshes built on kept copies are kept beside them
(`MotionShapeCopies::meshes`, by copy and deflection; an assembly cut's
copy, new every run, is not), and go with them. On the FS car's front
suspension (`mate_range` on a lower wishbone, 92 parts, 36 of the 313 kept
shapes the mirrored hands') a repeated run spent 0.85-0.87 s of the frame
rebuilding the mirrored hands and every collision mesh; keeping the hands
took that to 0.63-0.71 s, and keeping the meshes to 1 ms. A run that reads them
holds a token (`MotionRun::holdsKept`); while any run holds it its worker
may be reading them, and preparing a run meshes its copies on the frame,
so a job started then (a `mate_range` beside a `motion` run) gets copies
of its own, kept by nobody. A synchronous run (`RunMotionNow`, a `batch`'s
`mate_range`) reads the live documents it is blocking, so its contacts are
remembered under the live shapes and a background run's under the copies:
the two do not answer each other.

On the FS car's front suspension (`susp_front` of `car.lob`, 291
occurrences of 92 parts, configuration "heave", headless, once the open's
own builds had landed) the first job deep-copied 277 shapes in 72 ms
(`motion copies:` in the log), every later one copied none in 17-20 ms, and
the calls took what they took before, two passes each:

| call | before | with the deep copies |
|---|---|---|
| `mate_range` `lca_L` | 6.3-7.9 s | 6.4-8.1 s |
| `mate_range` `rocker_L` | 19.7-20.0 s | 19.4-19.5 s |
| `run_motion_study` `front heave`, `recompute`, async | 1.24-1.30 s | 1.24-1.29 s |
| `motion_clearance` over it, mesh | 18.0-18.2 s | 18.0-18.3 s |

The kept copies cost memory instead: the instance ended 80 MB higher
(1.80 GB RSS before, 1.88 GB after). The first job meshes its copies where
the frame had not meshed the live shapes (2.3 s here, headless); the 0.8 s
every later `mate_range` still spends meshing is the mirrored hands, whose
copies are a run's own.

`tests/test_motion_copies.cpp` shows the hazard without threads (an
export's mesh and a cut on the tab's body are on a `CopyWithGeometry`
copy's shape) and that a job's copies share no face, edge or vertex with
the tab, are kept for the next job, are a job's own while another holds
them, and go with a closed project.

## Snap points while hovering

Hovering the mate tool resolves a face's snap points with one call,
`CADShape::FaceSnapPoints`, which walks the body's edges once; three separate
per-edge lookups would cost O(face edges × body edges) every frame.
`FaceSnapPoints stays linear on a drilled plate` gates it.

## Sections during motion

With a section on, scrubbing a motion study re-caps only the parts that moved:
`Measure::SectionCapCache` keys on `PlacementId` plus the planes. A part that
moves still pays an OCC boolean per step.

## Deriving a mate from the placement

A fastened mate between two frames has eight outcomes (which side, which
quarter turn), and none is predictable from the call, so without help a
caller can only try them and test the result. `add_mate {derive}` (fastened
mates only) reads the numbers off the parts' current placement instead
(`assembly::DeriveMateDofs`, `ui::DeriveMateFromPlacement`), so a mate added
to parts already where they belong keeps them there: `"twist"` reads
`flipped` and `rotation` (anchors coincident), `"pose"` all five DOFs, holding
the parts exactly where they are. A pose holds ANY two frames: where they are
not square to one axis, the turn that `flipped` and `rotation` cannot say goes
into the mate's `ball_rotation` (the adjust is `T · Rz · B · [Rx(π)]` for
every mate type), so a part placed right is fastened where it lies without a
frame built to match its partner's. Squareness matters only where a twist is
READ: `"twist"` refuses frames that are not square to one axis, because no
turn about the connector axis seats them and the nearest quarter turn would
look like a fit. A refused derive leaves no mate behind.

## A placement keeps its free DOFs

A mate stores its free values (a ball's rotation, a revolute's turn, a
slider's offset), and the solve places the parts from them, so a part placed
by hand used to be put back where the mate's stored values said: a rod end's
ball turned onto a bolt that is not square to its link returned to its
housing's orientation. `set_occurrence_transform` now writes the new
placement into the mates on that occurrence first
(`ui::KeepFreeDofsOfPlacement`): each reads the two connector frames' pose
as `T · Rz · B · [Rx(π)]` with its own flip and takes only what its type
frees -- a ball's `B`; a revolute's, a cylindrical's and a planar's turn
(the one nearest the turn it had, so a wound joint stays wound); a slider's
and a cylindrical's offset; a planar's dx and dy -- each held to its limit
or cone, as a gizmo drag writes them, and drives its relations. What the
type holds the solve puts back, and a value an expression or the active
configuration drives is left to them. `solve.kept_in_mates` lists the mates
that took it (`tests/test_spherical.cpp`, "A swivel's ball turned by hand
stays turned through the solve").

## Undo

An assembly tab has its own snapshot undo (`AssemblyHistory`, full copies of
the `AssemblyDocument`): `SnapshotAssembly` before a mutation, `undo`/`redo`
and Ctrl+Z route to it on an assembly tab. Everything above — mates,
relations (including a freewheel's `lead`), views, studies — lives in the
document and is snapshotted with it. A gizmo drag or a panel drag is one undo
step.

## GUI

- **Assembly toolbar** (`src/ui/Toolbar.cpp`, commands in
  `src/ui/Commands.cpp`): Insert (part or sub-assembly), one button per mate
  type (`###tb_mate_*`), Fastener, Route, Opening, Cut ([assembly
  cuts](#assembly-cuts-in-the-gui)), Attach ([attaching in the
  GUI](#attaching-in-the-gui)), Exploded view, Motion study, Simulation,
  BOM — the viewport modes open a floating tool window, one at a time.
- **Mate tool** (`src/ui/MateActions.cpp`): pick a face or a Frame on each
  occurrence; hovering shows the snap candidate a click would take (face
  centre, hole centre, edge midpoint, corner — nearest wins) and the toolbar
  names it. Every Frame of every placed part is a connector -- the part's
  own and those its Template instances publish ([published
  frames](../modeling/templates.md#published-frames)) -- drawn as its triad
  only while the cursor is near it, as the Route command's ports are (a car
  has a hundred), and named in a tooltip ("Engine: Barb / seat"); a click on
  the triad is the connector `{frame}`, the mate as designed. A placed
  Template instance that publishes nothing now (suppressed, or not built)
  is named in red in the tool's window with the Frames that are therefore
  not connectors (`ui::UnofferedConnectorNotes`), as the Route window
  names them. After the
  second pick the mate previews live; Accept, Flip, Rotate (all but ball) or
  Cancel. An unnamed face cannot be mated.
- **Occurrence panel** (`src/ui/OccurrencePanel.cpp`): occurrences, mates
  (status, Flip, Rotate 90°, DOF fields, re-pick connector), relations (ratio,
  phase, a freewheel's `lead` read-only, a contact relation's sense; Add
  relation makes a gear, internal gear, linear, epicyclic, Geneva carry,
  cam contact or sum of two), right-click a row to open what it references.
- **Joint tool** (`src/ui/JointTool.cpp`): a weld, braze, bond, press
  fit, clamp or clip joint mate by picking a face on each part
  ([joints and attachment](#joints-and-attachment)).
- **Gizmo** (`src/ui/GizmoInput.cpp`): on a selected, non-fixed, non-riding
  occurrence. A free occurrence gets world translate arrows and rotate arcs; a
  mated one only its mate's free DOF, and the drag writes the mate's DOF and
  re-solves (drag-within-mate). Snapshot at grab, cheap per-frame instance
  transform updates, solve at release. Rotation snaps to 45° within 5° unless
  Ctrl is held — the absolute mate angle for a mate, the turn for a free
  occurrence or a ball mate; translation does not snap.

## Listing occurrences

`list_occurrences` answers the active assembly's own occurrences, each
sub-assembly with the paths of its `leaves`. `bounds: true` adds each one's
world box (`bbox_min`, `bbox_max`): a part's from its bodies where it sits,
a sub-assembly's the union of its leaves', since a sub-assembly has no part
document to measure. The box is EXACT, each body's tight box off its
surfaces, never OCC's conservative one (grown by tolerances, a B-spline
face bounded by its control points): on the opposite hand it is the part's
own tight box reflected about its XZ plane and placed, exactly when the
placement turns by quarter turns, so the two hands of a mirrored pair
report boxes that are each other's reflection. `mirror_smoke` holds a
lofted lever and its mirror copy to the part's measured box. The leaves are bounded only then. The listing bounded
every leaf of every sub-assembly on every call and read the boxes only when
asked: a generator lists an assembly for its ids and names many times over,
and the Formula Student car's stage spent 17 s of its 428 listings bounding
1500 leaves each time. `tests/test_actions.cpp` counts the boxes a plain
listing computes: none. A box is kept once it is computed, so only the first
bounded listing costs more, and a clock cannot tell the later ones apart.

## RPCs

In `src/remote/RemoteAssembly.cpp` and `src/remote/RemoteMotion.cpp`; the
`describe` rows there are the reference for parameters.

- Tabs: `add_assembly`, `add_part`, `list_parts`, `set_active_part`,
  `delete_part`; `import_assembly` and `import_parts` bring them from another
  project ([importing an assembly](#importing-an-assembly)), in
  `src/remote/RemoteProject.cpp`.
- Occurrences: `add_occurrence`, `remove_occurrence`, `list_occurrences`
  (`bounds: true` adds world bboxes), `set_occurrence_transform` (orientation
  as a quaternion or `rotate {axis, angle_deg}`), `set_occurrence_visible`,
  `set_occurrence_fixed`, `rename_occurrence`,
  `set_occurrence_configuration`, `set_occurrence_material`,
  `set_occurrence_flexible`, `select_occurrence`; `set_display_pose`
  draws a pose without editing ([display poses](#display-poses)). `add_occurrence` takes
  `configuration` and `material` too, and `mirror_of`; `transform.mirror`
  and `set_hand_names` are the [mirrored occurrences](#mirrored-occurrences).
- Mates: `add_mate` (`derive: twist|pose` reads a fastened mate's numbers
  off the current placement; `joint` makes a joint mate; `a`/`b` connectors
  accept `at_mm` + optional `toward` in assembly coordinates, or `a: [...]` /
  `b?: [...]` with `all`, `per_body`, `dry_run` to join sets as a `join` job;
  `patterns` makes [pattern mates](#pattern-mates)), `set_mate` (edits
  parameters and/or re-anchors `a`, `b` in place including `at_mm`, keeping
  `id`),
  `remove_mate`, `list_mates`, `list_patterns`,
  `select_mate`, `solve_assembly`; `mate_range` (in `RemoteMotion.cpp`,
  [finding a mate's range](#finding-a-mates-range)). On the wire a mate's `type` is its kind
  (`revolute`, `slider`, …), the word `add_mate` takes; the file stores the
  same kind as `mate_type` ([format](../versioning/format.md)).
- Relations: `add_relation`, `set_relation`, `remove_relation`,
  `list_relations`.
- Motion: `add_motion_study`, `set_motion_study`, `remove_motion_study`,
  `list_motion_studies`, `run_motion_study`, `motion_status`,
  `motion_clearance` ([nearest approach](#nearest-approach-over-a-motion)),
  `check_followers`, `set_motion_pose`, `export_motion`, `export_motion_video`,
  `motion_video_status`.
- Statics: `mate_reactions` ([mate reactions](#mate-reactions)), in
  `src/remote/RemoteReactions.cpp`.
- Springs: `add_spring`, `set_spring`, `remove_spring`, `list_springs`,
  `spring_report` ([springs](#springs)), in `src/remote/RemoteSprings.cpp`.
- Exploded views: `add_exploded_view`, `remove_exploded_view`,
  `list_exploded_views`, `set_explode_step`, `auto_explode`, `set_explode`.
- Sequences: `set_assembly_sequence`, `get_assembly_sequence`;
  `check_assembly_sequence` is in `src/remote/RemoteContact.cpp`;
  `export_assembly_video` in `src/remote/RemoteMotion.cpp`.
- BOM and hardware: `bom`, `export_bom`, `add_fastener`, `fit_fastener`,
  `check_fasteners`.
- Part sources: `set_part_source`, `get_part_source`, `check_sources`, in
  `src/remote/RemoteSources.cpp`.
- Mass: `add_mass_item`, `set_mass_item`, `delete_mass_item`,
  `list_mass_items` ([mass items](#mass-items)), `set_mass_groups`,
  `get_mass_groups` ([mass groups](#mass-groups)); `set_part_mass` is in
  `src/remote/RemoteSources.cpp`.
- Attachment: `check_attachment` (joints are mates: `add_mate {joint}`).
- Cuts: `add_assembly_cut`, `set_assembly_cut`, `delete_assembly_cut`,
  `list_assembly_cuts` ([assembly cuts](#assembly-cuts)),
  `push_assembly_cut` ([pushed into the parts](#pushing-a-cut-into-the-parts)), in
  `src/remote/RemoteAssemblyCuts.cpp`.
- Clearances: `add_assertion`, `list_assertions`, `remove_assertion`,
  `verify_assertions` (requirements, in
  `src/remote/RemoteRequirements.cpp`).
- `edit_in_context`.

The Python SDK (`python/lobole/sdk.py`) wraps these on `Asm`: `gear`,
`chain`, `rack`, `screw`, `cam`, `contact`, `freewheel`, `click`, `worm`,
`intermittent`, `epicyclic`, `linear_n`, `sum`, `table_2d`, `motion`, `check`
(connectivity, declared clearances and clashes, with an `allow` map of exact
pairs and volume ceilings for intended contact). `Occurrence.frame(name)`
reads where a part's named frame sits in the world; `Part.frame(...)` creates
one.

## Code

| path | what |
|---|---|
| `src/core/Occurrence.{h,cpp}` | the model: occurrences, connectors, mates, relations, views, studies, the clearance assertions an old file carries; `CamLift` |
| `src/core/AssemblySolve.{h,cpp}` | connector frames, relation propagation, the placement pass, attachments, `Flatten`, `ResolvePath`, `WouldCycle`, `SubtreeVersions`, `MassProperties` |
| `src/core/DocumentRefs.{h,cpp}`, `src/ui/ProjectImport.{h,cpp}`, `src/ui/ProjectImportJob.{h,cpp}` | [importing an assembly](#importing-an-assembly): every document id a part or an assembly stores; the read, the landing and the undo; the job and its window |
| `src/core/PatternMate.{h,cpp}` | [pattern mates](#pattern-mates): a pattern connector resolved (`ResolveConnectorPattern`), two layouts compared (`ComparePatterns`, `kPatternAlignMm`), the check after write-back (`CheckPatternMates`) |
| `src/core/AssemblyFlexible.cpp` | flexible sub-assemblies: `ExpandFlexible`, `CollapseFlexible`, `FlexibleRefusal`, mates named `{path, mate}` |
| `src/core/AssemblyLoopSolve.{h,cpp}` | the loop solve (its bounded step); `MateAdjustFor`, `DeriveMateDofs` |
| `src/core/Attachment.{h,cpp}` | the attachment graph: joint mates, screws, seats and seated mates credited against the geometry; ground; `Weldments`; `JointMates` (every joint mate of the tree, by path) |
| `src/core/MateLimits.cpp` | mate limits: what a type takes, `MateRangeProblem`, `RangeRefusal`, `ClampToRange`, `ClampToCone` |
| `src/core/MotionStudy.{h,cpp}` | running a motion study |
| `src/core/MotionPairs.h` | the pair checks a run and a range search share: bodies placed with their boxes, the mesh and exact checks |
| `src/core/MateRange.{h,cpp}` | [finding a mate's range](#finding-a-mates-range): the search, its refusals; the job and the write are `src/ui/MotionActions.cpp`'s (`StartMateRange`, `ApplyMateRange`) |
| `src/core/MotionSeats.{h,cpp}` | [a seat is asked once](#a-seat-is-asked-once), for a range search and a motion study: a body's axis of revolution, its ball, a socket's clearance, two poses the same up to turns |
| `src/core/MateReactions.{h,cpp}` | [mate reactions](#mate-reactions): the request, the problem at a pose, the statics |
| `src/core/Spring.{h,cpp}` | [springs](#springs): the law, the states, the ends resolved, a spring over a run; its part is written by `src/ui/SpringActions.{h,cpp}` |
| `src/core/SpringEquilibrium.{h,cpp}` | [the rest pose](#the-rest-pose): the free coordinates, the generalised forces, the search, its refusals, a rest per sample |
| `src/core/ContactFollower.{h,cpp}` | the contact relation: sections, the first touch, the table and its cache |
| `src/core/FollowerCheck.{h,cpp}` | the follower check: the cuts across the width, pressure angle, deviation, gravity and drops |
| `src/core/SequenceTimeline.{h,cpp}` | an assembly sequence's timeline: each step's parts in time along their path |
| `src/core/io/SerializeAssembly.cpp`, `Serialization.cpp` | JSON and the directory layout |
| `src/ui/AssemblyActions.{h,cpp}` | solve/undo/selection glue, staleness, in-context entry, explode |
| `src/ui/MateActions.cpp`, `GizmoInput.cpp`, `OccurrencePanel.cpp`, `Bom.cpp`, `MotionActions.cpp`, `MotionVideo.cpp`, `FastenerActions.cpp` | GUI tools |
| `src/ui/PatternMateActions.{h,cpp}` | `PlacedPatterns`, `PlanPatternMates` and `AddPatternMates` (what `add_mate {patterns}` and the tool share), the Fasten by pattern tool and its marks |
| `src/ui/JointTool.{h,cpp}` | the Joint tool window, `AddJointMates` (what the RPC and the tool add through), the panel's attachment check and its marks, the BOM's weldments |
| `src/ui/SequencePlayback.{h,cpp}` | a sequence's timeline resolved from its check, played (the Motion window's section) and filmed |
| `src/ui/FlexibleActions.{h,cpp}` | flexible placements from the panel and the RPC alike: Flexible, the configuration, inner mates as choices, a moving part as a selection |
| `src/ui/RendererSync.cpp` | instanced assembly render sync, in-context ghosts |
| `src/core/PartSource.{h,cpp}`, `src/ui/PartSources.{h,cpp}`, `src/ui/SourcePanel.cpp`, `src/remote/RemoteSources.cpp` | [part sources](#part-sources): the model, the output found and the check, the Variables section, the RPCs |
| `src/remote/RemoteAssembly.cpp`, `RemoteMotion.cpp` | RPCs |

## Tests

- Assembly cuts (`tools/ctest -L assembly_cut`): `test_assembly_cut.cpp`
  (a hole through a stack takes the bore's volume from each plate and none
  from the part; mass, the BOM row, the STEP export read back; the cut
  following the plate it is drawn on and staying put when drawn in the
  assembly's frame; a blind hole and a slot; the refusals; round trip and
  golden `v296-assembly-cuts`), `assembly_cut_smoke.py` (the RPCs end to
  end), and the GUI test `assembly/cut_through_a_stack`.
- Importing an assembly (`tools/ctest -L import_assembly`):
  `test_import_assembly.cpp` (what comes and what is named as staying; one
  assembly three times, each posed alone, one's variable moving one; names
  taken by other content; undo, redo and what refuses them; the refusals
  changing nothing; saved and opened again with nothing built; the headers
  scanned for a document id the visitor does not know),
  `import_assembly_smoke.py` (the RPC off the frame, a cancel) and the GUI
  test `file/an_assembly_imported_from_a_project`.
- Attaching (`attach_occurrence_smoke.py`, the RPC end to end) and the GUI
  tests `assembly/attach_by_menu_and_picks` (each seat by the menu, the
  toolbar and picks in the viewport and the tree: parent, offset, nothing
  moved, one undo step), `assembly/attach_refusals_show_their_reason` (a
  fixed rider, a chain, two faces that are no seat; a pick of the rider
  itself; Esc) and `defaults/attach`.
- Unit (`tools/ctest -L assembly`, `-L motion`): `test_assembly.cpp` (model,
  serialization, `set_mate {a?, b?}` re-anchoring keeping mate id across
  relations, studies, and configurations, single undo step, refusal naming part
  connectors), `test_assembly_solve.cpp` (mate types, offset sign, the
  part-edit-moves-the-mate payoff, dangling refs), `test_assembly_loops.cpp`
  (four-bar DOF, branch keeping, redundant bolts, conflicting loops,
  partitioning, driven DOF held, which tilted connector keeps a loop open —
  `-L diagnose`; a limit holding a four-bar, a branch a limit makes
  unreachable, a ball's cone, a study stopped by a follower's limit, and
  what limits cost — `-L limits`), `test_mate_limits.cpp` (what each type
  takes, the refusals, a relation driving past a limit, a study refused
  across its driver's limit and stopped by a follower's, save and reopen;
  golden `v218-mate-limits.json`), `test_mate_range.cpp` (`-L
  mate_range`: a hinge's leaf against its stop and a slider in its slot,
  each end clear at the value found and clashing just past it; an arm that
  turns freely; a pair clashing where the mate stands left out; a four-bar
  crank whose loop locks; the refusals; a pin in its bore asked once, a
  D-pin at every pose, and the seat geometry on primitives), `test_assembly_relations.cpp` (every
  relation kind, propagation order, freewheel/reverser/click, loop rows),
  `test_contact_relation.cpp`, `test_follower_check.cpp`,
  `test_assembly_flatten.cpp`, `test_motion.cpp`, `test_attachment.cpp`
  (`-L attachment`: a bolted bracket held and floating without its bolt,
  a bolt short of a plate refused with the gap, a weld held and refused a
  millimetre off, a wishbone through a spherical bearing on a bolt in a
  welded tab reaching the frame, ground by id and path through a
  sub-assembly's weld, joint mates' file form and an old file's joints read
  as joint mates, a weld's face followed through
  a hole drilled after it, and past an opening's wall named from it, the faces two parts touch on found (and the
  gap, and two pairs alike), `occurrences` limiting the work it counts, a
  second check reusing the first's answers, one thread against many, and
  the cost on 402 bolted leaves, a weld's weld and its refusals, a v269
  file with `joints` refused, point connectors `at_mm` / `toward` on a box,
  edge, imported STEP print, and cope-split tube, and set joins with
  `apart`, `per_body`, `alike`, `same_placement`, and single-undo commit;
  goldens `assembly/v250-joints.json`,
  `assembly/v254-joint-weld.json`, `assembly/v269-joint-mates.json`),
  `test_pattern_mate.cpp` (`-L pattern`: [pattern mates](#pattern-mates),
  bores measured where the solve put them, the refusals, a stale copy, a
  gate followed, two pattern mates into one cluster; golden
  `assembly/v273-pattern-mate.json`),
  `test_solver_clusters.cpp` (`-L clusters`: rigid clusters -- a bolted
  frame's closing mates judged in closed form, the mechanisms on it
  closing, the split at anchors, the big frame's time -- and joint mates: one places the part nothing else does,
  one on a fixed part held apart as the mechanism moves, judged by its
  faces and not its connectors, a hole through a welded face moving
  nothing, welds closing a loop never loop or redundant mates, the part
  inside a sub-assembly named),
  `test_flexible_subassembly.cpp` (a parent relation into an inner mate,
  two placements posed apart, a configuration per placement, clashes per
  leaf, the refusals), `test_assembly_mirror.cpp` (`-L mirror`: a
  mirrored part's bodies, mass and connector frames, a revolute's sense, a
  rider's hand, the symmetric touch; a mirrored corner whose every leaf is
  the left corner's mirror image with its bearing and screw as modelled, a
  mate into it, a flexible mirrored corner, two mirrors cancelling; golden
  `assembly/v253-mirrored-subassembly.json`; the four-bar of mirrored parts
  is in `test_assembly_loops.cpp`, the study parity in `test_fem.cpp`, the
  render parity in `render_pixel_smoke.py`, the wire in `mirror_smoke.py`),
  `test_assembly_exprs.cpp` (a mate bound to a
  variable turning with it, a limit narrowed past the mate and kept, every
  owner's units, a lone assembly's unknown variable, rename and delete
  across a part, an assembly and a study, and the probe that every number
  the file writes is a slot or says why not; golden
  `v220-assembly-expressions.json`; the wire half is
  `assembly_exprs_smoke.py`, the Edit Mate window's
  `assembly/a_mate_limit_takes_an_expression`). `test_part_sources.cpp`
  (`-L sources`: a standard part bought as its designation, an unsourced
  part failing with what it looks like, a sheet part without and then with a
  flat pattern that unfolds, a catalogue mass held, a machined part's
  drawing, the refusals and the saved form, the CSV columns; golden
  `v249-part-source`). Goldens in
  `tests/golden/assembly/` (`v135-part-configurations.json`: part
  placements in a configuration and a material).
- Headless smokes: `assembly_smoke.py`, `assembly_mates_smoke.py`,
  `assembly_loops_smoke.py`, `assembly_relations_smoke.py`,
  `contact_relation_smoke.py`, `follower_check_smoke.py` (a pin on a snail
  cam: turned the wrong way it jams, the right way it stays on),
  `assembly_propagation_smoke.py`, `nested_assembly_smoke.py`,
  `bom_smoke.py`, `part_sources_smoke.py` (the BOM's source columns,
  `check_sources` naming the unsourced rows, the refusals, a catalogue mass,
  the `sourced` requirement failing then passing, undo), `exploded_smoke.py`, `motion_smoke.py`,
  `study_jobs_smoke.py` (job ids, a run cancelled with its client, reuse,
  `leave_at` in one solve, and a later `leave_at` reused),
  `fastener_stack_smoke.py`, `attachment_smoke.py` (add_mate {joint}'s
  refusals, a weld mate holding a tab, the `attached` requirement,
  `weldments`, a weld held apart said by the move and the solve, the ground
  refused and named, joined where they touch -- found, apart, two alike,
  `all` -- and the check as a job, listed while it waits and cancelled),
  `drawing_assembly_smoke.py`,
  `flexible_subassembly_smoke.py`, `part_configuration_smoke.py` (one part
  placed in two configurations and two materials: BOM lines, mass, STEP
  products, a job part in a configuration, the refusals).
  `mate_limits_smoke.py` (refusals past a hinge's swing, a study refused
  across it and one stopped by a geared follower's limit, a sequence pose
  refused, `motion_clean whole_range` passing and failing),
  `mate_range_smoke.py` (a door's range both ways into a post, checked by
  `interference`; a stated step; `apply` with a margin as one undo step; the
  refusals) and the GUI test `assembly/mate_find_range_sets_limits` (Find
  range as a job, Set as limits as one undo step),
  `regen_honesty_smoke.py` (`set_variable` reporting errored and `held_apart`
  assembly mates in its own `regen.assemblies`, `set_mate {a?, b?}` re-anchoring
  and refusal over RPC).
  `motion_video_smoke.py` (renderer, label
  `pygui`): every video format read back by ffprobe, the refusals including
  a PATH without ffmpeg, the pose put back, an async cancel;
  `assembly_video_smoke.py` (the same label): a sequence filmed.
- GUI (`src/app/guitests/GuiTestsAssembly.cpp`, category `assembly`): mate
  hover marker and snaps, re-pick connector, mate tool rotate,
  `a_mate_takes_a_published_frame` (in `GuiTestsRoutes.cpp`: a template
  instance's Frame drawn near the cursor only, named, and picked as
  connector A), `a_failed_instances_frames_are_not_connectors` (the mate
  window names the Frames of an instance that did not build), sub-assembly
  insert/open/drag, relation and mate rows, BOM through a sub-assembly, motion
  scrub, a sequence played and stopped, `add_relation_cam_contact`,
  `a_weld_is_added_by_picking_two_faces` (Check attachment marks the tab,
  the Joint tool refuses a face in the air and adds the weld mate, listed in
  the panel, placing the tab where it stands, holding and held apart once
  the tab is fixed, the mark goes, Ctrl+Z takes it back),
  `in_bom_unticked_keeps_a_stand_in_out` (the occurrence editor's In BOM
  takes the row's quantity down in one undo step),
  `a_weld_is_added_where_two_parts_touch` (the touch mode refuses a part
  40 mm away with the gap, finds the faces from a click on a face that
  touches nothing, and the joint it adds holds faces within 0.1 mm),
  `joint/where_they_touch_joins_a_selection` (multi-selection on Side A
  joined onto Side B in one undo step with `apart` reported),
  `dragging_a_limited_revolute_stops_at_its_limit`, and `motion_video_frames_are_the_view` (a filmed frame is the
  viewport, not the window). `GuiTestsFlexible.cpp` (category `flexible`):
  tick Flexible (and the refusal for a unit with nothing fixed), pick a
  configuration, a relation side and a study driver inside the unit and run
  the study, click and drag the crank within its mate, explode it on its
  own; each undone with Ctrl+Z. `properties/part_source_from_the_panel`
  (`GuiTestsModeling.cpp`): a process picked, Bought declared once it names
  a vendor and a part number, each one undo step.
- Springs: `tests/test_spring.cpp` (`-L spring`): the law (a rate with
  preload, a table, a damper, solid and past the maximum, the definitions
  refused), a slide's spring at every sample of a motion study against its
  closed form, a damper's force at a driver speed, refusal at solid height
  and past the maximum over a run, a held slide holding the spring's force
  in mate reactions, and the golden (`assembly/v294-springs.json`) with
  the reader's refusals. `tests/spring_smoke.py`: the RPCs on a slide, the
  BOM row, a run that goes solid (`springs`, `spring_report`),
  `mate_reactions`, STEP, undo, save and reopen. GUI test
  `assembly/spring_from_ports` (`GuiTestsRoutes.cpp`): the Route tool's
  Spring kind between two Frames and onto a part, one undo step each.

## Not built

- An imported assembly that keeps a link to the file it came from, or is
  updated from it: import it again.
- The rest of an assembly's project with it: its drawings, simulations, jobs
  and requirements.
- A joint on EDGES (a fillet weld named by its toe line), and several faces
  a side; a joint names one face on each part. A weld's strength from its
  size; the U and J butts.

- An assembly cut other than a prism or a round hole (a counterbore, a
  revolved groove, a fillet across parts).
- References from a part to assembly geometry while editing in context.
- Editing into a sub-assembly from its parent.
- A per-occurrence appearance override (a placement's `material` exists).
- A gear relation's phase derived from the gears' geometry; creating the
  kinds other than gear, internal gear, linear, epicyclic, a Geneva carry,
  a cam contact and a sum of two from the GUI.
- Contact dynamics: gears and cams are kinematic relations, checked for
  clash statically and over motion studies. A contact relation's follower
  check adds gravity and a steady drive speed (`check_followers`), not
  springs, friction or impact.
- A spring's force acting in a motion study: a study is kinematic, so a
  spring is measured over it and refuses it, but does not move it (the
  dynamics are reached outside the app, by exporting the mechanism to
  MuJoCo: [MJCF and
  URDF](../interchange/README.md#exporting-mjcf-and-urdf)); a
  spring's force in `check_followers`; a spring or damper end inside a
  flexible placement; a nonlinear damper (a force table against speed); a
  spring's buckling or its stress (`spring_report` gives the force, not
  the wire's shear).
- A follower in free fall in a study, its Play or its film (an MJCF
  export lets it fall in MuJoCo, its cam held only by the two parts'
  convex hulls). A study is kinematic: over a cam's drop its follower comes down the step face with
  the cam, which is not how fast it falls. The woodcutter's axe lands 58
  ms early in a film at 60 rpm, against the 108 ms `check_followers` times
  its fall at (generators/woodcutter/README.md#the-films).
- A version pin on an occurrence's part (`part_version`).
- A source per occurrence or per configuration (a part bought in one size
  and made in another), and an explicit output named on a source (a drawing
  held outside the project): the output is only found.
- More than one level of flexibility; a GUI drag of a flexible unit's
  planar or ball mates (`set_mate` with a path poses a turn and a slide
  only).
