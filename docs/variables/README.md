# Variables and expressions

A number in a document can be an expression over named variables
(`depth = width * 2`). Expressions are evaluated on every regeneration, so
changing a variable updates the model. Humans and agents use the same
machinery: the Variables panel and every numeric field for people, and the
`*_variable` RPCs plus an `expr` / `<field>_expr` on each numeric parameter
for agents.

## Concepts

- **Variable (parameter).** A variable is `{name, expression, comment}`. It
  lives in one of two scopes:
  - **Project** variables are shared by every part in the project. They are
    stored in the project envelope (`project.json`, key `"parameters"`).
  - **Part** (local) variables belong to one part document. They are stored
    under `"parameters"` in the part's JSON, or in its directory `index.json`.

  The struct is `Parameter` in `src/core/Document.h`. Its `value` field holds
  the last successful evaluation. Its `error` field is transient and is not
  serialized.
- **Resolution** looks in the part's local variables first, then the
  project's. A local variable shadows a project variable of the same name.
  Project variables are evaluated without the part scope, so they cannot
  refer to part-local names.
- **Expression field.** A numeric parameter keeps its value and,
  optionally, an expression text beside it: an `ExprValue`
  ([below](#numbers-that-are-expressions)). An empty text means a plain
  literal. In JSON the text is `"<field>_expr"` next to the number (for
  example `distance_expr`), and it is omitted when empty. Sketches have two
  kinds of expression field:
  - a dimension constraint's `valueExpr`, stored as the `"expr"` key;
  - driven entity coordinates in `SketchFeature::entityExprs`: Line
    `ax ay bx by`, Circle `cx cy r`, Arc `cx cy r` and its angles
    `start_angle_deg end_angle_deg` (degrees), Point `x y`, and a spline's
    poles `p<k>x p<k>y` (k from 0), so a spline outline scales with the
    variable that sizes the rest of the part; a text label's anchor
    `x y`, `height`, `angle_deg` (degrees) and `spacing`. They are stored as
    `<field>_expr` keys on the entity. Ellipses cannot be
    driven (an ellipse's radius is a distance from its centre to an axis
    end, which can: [../sketching/README.md](../sketching/README.md#ellipses-and-splines)). An `_expr` key the entity does not have (`radius_expr` on a
    circle, whose field is `r`) is refused naming the ones it takes, not
    dropped: dropped, the dimension would silently freeze at its literal.

## Numbers that are expressions

One type and one hook carry every expression-capable number, in
`src/core/ExprValue.h`:

- **`ExprValue`** is `{value, expr}`: the evaluated number geometry reads
  (it converts to `double`), and the text that drives it, empty for a
  literal. Assigning a `double` sets the value and leaves the text, which is
  what evaluation and a computed default do; unbinding is clearing `expr`.
  **`ExprInt`** is a count: a result that is not a whole number is
  refused, never rounded. **`ExprAngle`** is stored in radians and written,
  read and evaluated in degrees. Feature angles (`angle_deg`, `twist_deg`)
  are stored in degrees, so they are `ExprValue`s whose quantity is an
  angle.
- **`WriteExpr` / `ReadExpr`** write and read `<key>` and `<key>_expr`
  together (`WriteExprText` / `ReadExprText` the text alone, for a value
  written under a condition of its own, and for the few keys whose text is
  not `<key>_expr`: an extrude's `twist_deg` beside `twist_expr`). An
  `_expr` that is not text is refused where it is read, naming the key. One
  that is text but does not parse is **kept**: a file with one bad
  expression still opens, and the feature (or study) that holds it is
  marked broken with the parse error, as one naming a variable that does
  not exist is. Every reader of a document's own JSON -- a load, an undo, a
  copy -- has to take what the document can hold. The **RPC** refuses such
  a text where it arrives (`ReadExprParam`, and `RefuseUnreadableExpr` over
  a feature spec's slots in `add_feature` / `modify_feature`), so a call
  never stores one that can only fail.
- **`VisitExprs(ExprVisitor)`** hands each number to the visitor as an
  `ExprSlot`: its text, its value in the expression's units (degrees for a
  radian-stored angle), what it measures (`ExprQuantity`: length, angle,
  count, other) and where it lives (`distance`, `origin/2`,
  `loads/0/magnitude`). `Feature`, `fem::Study`, a requirement's `Bound`,
  `AssemblyDocument`, `cam::JobDocument` and `DrawingDocument` implement
  it; the assembly's hands each slot out
  with its owner ("mate 'Hinge'") and its path in the assembly's JSON
  (`mates/2/limits/rotation/1`): mates and their limits, occurrence
  positions, relations, exploded steps, motion studies, the sequence,
  configurations' mate overrides and the studies an assembly held before
  they moved into simulations
  ([what takes one](../assemblies/README.md#numbers-that-are-expressions)).
  A job's and a drawing's do the same: a CAM job's setups, tools,
  operations, placements and fixtures
  ([CAM](../cam/README.md#numbers-that-are-expressions)), a drawing's view
  scales, positions, turns, section points, detail circles and frame
  tolerances ([drawings](../drawings/README.md#numbers-that-are-expressions)).
  A part's walk (`Document::VisitDocumentExprs`) is its features and
  studies, then its own numbers outside them, each with its owner: the
  [sheet-metal rules](../sheetmetal/README.md#rules-that-are-expressions)
  ("sheet-metal rules"), the
  [tube rules](../tube/README.md#rules-that-are-expressions) ("tube
  rules") and an explicit tolerance's
  [limits](../tolerances/README.md#limits-that-are-expressions)
  ("tolerance 12"). Those are evaluated at the start of every regeneration
  (`Document::EvaluateDocumentExprs`); an owner whose new values do not
  evaluate, or that its own validation refuses, keeps its last good values
  and is listed in `Document::ExprProblems()`, which every mutating call's
  `regen` answers as `owners: [{owner, error}]` (and `ok: false`). A number the geometry reads as part of a vector (a
  Frame's origin, a MoveFace's translation) and a sketch dimension stay a
  value and a text of their own, and are visited as slots on that pair. A
  pattern's count is an `ExprInt`: `n / 2` of an odd `n` is the pattern's
  error naming the value, and a count below 1 is refused, not made 1. An
  integer field in the GUI refuses a typed fraction the same way.
- **What a part's features take**, beyond each feature's dimensions: a
  Hole's counterbore and countersink sizes, fit pitch and drill point; a
  Thread's pitch, minimum engagement and flank angle; a Worm's starts,
  pressure angle, backlash and length and a WormWheel's teeth, starts,
  worm diameter and pressure angle (`starts` and `teeth` are `ExprInt`s); a
  RetainingRing's size; a Curve3D's points, a control polygon's degree, a
  bent path's radius and a helix's origin; a Cradle's direction; a
  DatumPlane's and a DatumAxis's points and a through Frame's (a point on
  a Frame has none: [datums on
  datums](../modeling/README.md#datums-on-datums)); a Derived copy's position; a Box's
  position and a Sphere's and a Cylinder's centre; an Import's turn,
  placement and scale (an alignment writes the placement whole and unbinds
  it: [placing an import](../interchange/README.md#placing-an-import)); a
  CamProfile's lift table, segments and follower
  ([cam profiles](../modeling/cam-profiles.md)); a custom axis's origin
  (Revolve, Pattern, MoveFace, an angled DatumPlane); and a sketch's linked
  pattern ops ([sketching](../sketching/README.md#patterns-that-are-expressions)).
  A vector is a slot per coordinate (`Vec3Exprs`, written as
  `<key>_expr: [x, y, z]` texts, or one such triple per point of a list).
  They come over the RPC as keys of the feature JSON, like every other
  feature number. What a part writes that takes no expression -- ids,
  directions, quaternions, a cam profile's law, an Import's appearance and
  how it reads a mesh, derived outputs -- is listed with its reason in
  `tests/test_part_exprs.cpp`'s probe, which fails on a number that is
  neither a slot nor listed.

Everything that walks expressions walks that hook:

- evaluation: `EvaluateSlot` in the regeneration loop, and
  `fem::EvaluateStudyExprs` when a study meshes;
- rename: `Document::RenameParameter` and `RewriteProjectVarRefs` rewrite
  the features' and the studies' slots and the configurations' overrides;
  a project rename does every assembly's, job's and drawing's slots too;
- the refusal to delete a variable something reads
  (`Document::FindParameterReferences`, `ui::ProjectVarReferences`);
- the literals lint ([below](#literals-that-should-be-expressions)), which
  takes each field's quantity from its slot.

**Scope.** A part's features, studies, rules and tolerances resolve
against the part's variables, then the project's. An assembly resolves against the
project's, and has none of its own; a lone assembly outside a project
resolves against an empty table, so an expression there fails naming
the variable it could not find. A CAM job and a drawing resolve against
the project's the same way, never one part's: either can hold several.
`ui::SyncProjectScope` re-evaluates every open assembly after the parts
and re-solves one whose values changed
([recompute](../assemblies/README.md#numbers-that-are-expressions)), then
every open job, which is then edited and its toolpaths made again, and
every drawing, which re-projects; a job's or a drawing's owner that cannot
stand is in the variable edit's `regen` as `jobs` / `drawings`.

## The expression language

`BuiltinExpressionEngine` (`src/core/Expression.{h,cpp}`) is a hand-written
recursive-descent evaluator. The document only talks to it through the
`ExpressionEngine` interface (`Compile`, `EvaluateText`, `RenameIdentifier`,
`IsValidParameterName`, `Default()`). Nothing outside that module sees
tokens or syntax trees, so the engine can be replaced without touching
`Document` or the features.

**Syntax**
- Numbers and identifiers (`[A-Za-z_][A-Za-z0-9_]*`).
- The operators `+ - * /`, and `^`. `^` is right-associative and binds
  tighter than unary minus, so `-2^2 = -4`.
- Unary minus and parentheses. There is no unary plus.
- One constant, `pi`.

**Functions:** `sin cos tan sqrt abs floor ceil` (one argument each),
`min max` (two or more) and `lookup("table", key, "column")`, which reads a
project table ([tables](#tables)). Trig functions take **degrees**, like the
dimension UI does. There are no inverse trig functions, and no vectors: a
direction from one point to another is a datum standing on the points (a
Frame `through` two Frames, [datums on
datums](../modeling/README.md#datums-on-datums)), each point's coordinates
the expressions.

**Quoted names** (`"..."` or `'...'`) exist only as a lookup's arguments: its
table and column must be quoted (a bare name there would be a variable), and
its key is a quoted name or a numeric expression. A quoted name anywhere else
is a compile error saying where it belongs.

**Unit suffixes on literals**

| Suffix | Converts to |
|---|---|
| `mm` | 1 mm |
| `cm` | 10 mm |
| `m` | 1000 mm |
| `in` | 25.4 mm |
| `ft` | 304.8 mm |
| `deg` | 1 degree |
| `rad` | converted to degrees |

The base units are millimetres for length and degrees for angles.

- A suffix binds only directly after a number (`10mm` or `10 mm`) and is
  folded into that number when the text is tokenized. That is why
  `Dependencies()` and rename never see it.
- After an operator, a unit name is an ordinary identifier:
  `4 + m` fails with "unknown variable 'm'".
- Unit names, function names and `pi` are reserved and cannot be variable
  names. Names that merely contain them, such as `mm_gap` or `inner`, are
  allowed.
- There is **no dimensional analysis**. `10mm + 5` is 15, and `2in * 3` is
  152.4.

**Errors never reach the geometry.** An unknown variable or function, the
wrong number of arguments, division by zero, `sqrt` of a negative number,
and a non-finite result are all errors. An error carries
`{message, offset, length}`, so the UI can underline the bad span and the
RPC can report it.

## Tables

A **project table** is a named grid of numbers keyed by row, so bearing and
screw sizes live in the model rather than in a generator's Python:

```
set_table {name: "bearings", columns: ["d", "D", "B"],
           rows: [{key: 6002, values: [15, 32, 9]},
                  {key: 6200, d: 10, D: 30, B: 9}]}
set_variable {name: "od", expression: "lookup(\"bearings\", size, \"D\")"}
```

- **What it is.** `lookuptable::Table` (`src/core/LookupTable.{h,cpp}`):
  `{name, comment, columns, rows[{key, values}]}`. Cells are numbers in base
  units (mm, degrees), like a variable's value. A table name and its column
  names are identifiers; keys are non-empty, unique, without control
  characters; every row has one finite value per column. Anything else is
  refused saying what is wrong (`lookuptable::Validate`), never stored as a
  different table.
- **Keys** are text. A number is stored in its one spelling, the shortest
  text that reads back as the same double (`NumericKey`: `6002`, `6.35`), so
  `lookup(..., 6002, ...)`, `lookup(..., size, ...)` with `size = 6002`, a
  JSON `6002` and the string `"6002"` all find one row. A text key (`"M6"`,
  `"608"`) is matched exactly.
- **Where it lives: the project.** `AppState::projectTables`, beside the
  project variables, saved in `project.json` under `"tables"`. A lone part's flat file is the whole
  project, so its envelope carries them (`"tables"`, format v150) and the
  open takes them back into the project scope (`Document::TakeTables`), the
  way the project variables travel. A malformed table — including one with a
key other than `name`, `comment`, `columns` and `rows` — refuses the open: an
  expression reads it, and a project that lost one would load with every
  lookup in it broken. A `Document` that keeps its own tables (a core test,
  a file read without the app) evaluates its lookups against them.
- **How a lookup evaluates.** The cells reach the evaluator as symbols, one
  per cell, under names no identifier can spell
  (`lookuptable::CellSymbol`: a unit-separator lead and three fields). They
  are seeded as the outermost scope of the project variables
  (`ui::SyncProjectScope`), so a project variable, a part variable and a
  feature field all read them, through the ordinary symbol table and with
  no second channel into the evaluator. Completion skips them.
- **Refusals name what exists.** An unknown table names the tables, an
  unknown key the table's keys (numerically sorted when they are numbers),
  an unknown column the row's columns; a project with no tables says so.
  The error is the variable's or the feature's, like any other.
- **Edits** go through `ui::SetProjectTable` / `ui::RemoveProjectTable`
  (`src/ui/VariableActions.cpp`), on the project variables' cross-tab
  undo: a snapshot holds the tables beside the variables. Every edit
  re-evaluates the project and regenerates every part. Deleting a table is
  refused while any variable or feature field reads it, naming them.

## Evaluation

`Document::Regenerate` calls `Document::EvaluateParameters` first. That
function runs `EvaluateParameterTable` in `src/core/Document.cpp`, which:

1. Seeds the symbol table with the project values, then with each local
   variable's last good value.
2. Compiles each expression.
3. Topologically sorts the variables by the identifiers they use.
4. Evaluates them in that order.

If a variable fails to compile or evaluate, or is part of a cycle
(`"circular reference"`), it keeps its last good value and records the
error. Regeneration continues.

After the variables, every feature expression field is evaluated against
the table, through `VisitExprs`, *before* the regen cache hashes the
feature. This order matters: the evaluated values end up in the feature
JSON the cache keys on, so editing a variable invalidates exactly the
features that depend on it. If a feature expression fails, the field keeps
its last value and the message becomes that **feature's error**. It is not
dropped silently.

Sketch angle dimensions are stored in **radians**, but their expressions
are written in **degrees**. `SketchFeature::VisitExprs` visits them as a
radian slot (`ExprSlot::Radians`), which converts both ways. Driven sketch coordinates are held fixed in
the solver, because the variable table owns their value, not the solver
(see [../sketching/README.md](../sketching/README.md#linked-copies)).

### Editing a project variable

A project variable's new expression is evaluated into the project table,
and then only the parts that read a value that moved regenerate
(`SyncProjectScopeFor(..., Readers)` in `src/ui/VariableActions.cpp`, used by
`SetProjectVariable` and `RemoveProjectVariable`). A part reads a value
when `Document::FindParameterReferences` reports it: a variable of its
own, a feature, a configuration's override or the part's rules. The values
that moved are the names whose value differs between the table before and
after, a name only one of them has included, so a new variable a part
already named (and failed on) regenerates that part. A part not yet wired
to the project table regenerates whatever it reads. A part that does not
regenerate still re-evaluates its variable table (`Document::RefreshSymbols`,
which leaves its `Version`), so an expression set on it next may name a
variable just added. A simulation that reads a value that moved invalidates
its study stamps directly (`SimDocument::InvalidateStudyStamps`, re-checked
by `AdoptStoredSimResults`) without forcing unrelated parts to regenerate or
move their `Version`. The log says how many values moved and how many parts regenerated.
An assembly that places a part whose result changed is then solved again,
open or not, so what is mated to a Frame the variable moved follows it
([assemblies follow their parts](../assemblies/README.md#assemblies-follow-their-parts)).

Every other change to the table regenerates every part: a rename (it
rewrites the parts' expressions), a table, an undo, an open.

A regeneration is not free even when it executes nothing: it moves the
part's `Version`, which is what an assembly's tessellation cache keys on.
When every part regenerated, editing a variable nothing read re-meshed the
whole FS car (2192 bodies, 8 s on 8 threads), and every call but `ping`
waited parked behind the job meanwhile
([requests that wait](../architecture.md#requests-that-wait)). It also
left all 450 parts dirty, and the next autosave wrote every one of them.
`tests/test_variables.cpp` ("A project variable edit regenerates only the
parts that read it") holds it by each part's `Version`.

In `SyncProjectScopeFor`, parts regenerate via
`Document::RegeneratePreservingUnchanged()`, which keeps `Version()` and
`SaveStamp()` intact when regeneration changes no chain hash, bodies, datums,
or feature diagnostics — so an untouched part stays clean for autosave and
retains its `PartRenderCacheStore` entry across assemblies. What the part
builds in a configuration it does NOT have active counts too: every
regeneration hashes each bound expression evaluated in every other
configuration (`Document::OtherConfigurationsKey`), and a change moves
`Version()`. Otherwise a variable only a configuration's override reads
left the configured copy (`ConfiguredPartDocument`, keyed on the part's
`Version()`) at the old value, and with it an occurrence placed in that
configuration, a Derived copy of it and a drawing view of it. An override
that reads the variable without its value changing (`max(k, floor)`) moves
nothing.

A part's `Version()` says nothing about its symbols, which move on every
variable edit: `Document::SymbolsRevision()` does. A copy that holds the
part's symbols keys on it as well: the configured copy re-evaluates its
table in place (`RefreshSymbols`, keeping the copy and its render cache),
and a simulation's analysis part (`fem::AnalysisPartCache`) is taken again.
A study's loads are evaluated against that copy's table, so before this a
variable only a study read was evaluated at its old value, its input hash
matched, and `AdoptStoredSimResults` stamped the old result current. The
study check's cache keys on the study's stamp, which
`InvalidateStudyStamps` moves, so it re-checks too
(`tests/test_scope_sync_configs.cpp`). `SyncProjectScopeFor`
also leaves `state.gpu.syncedDocumentVersion` intact rather than resetting it
to `UINT64_MAX`, so `ActiveRenderVersion` (which folds the active part's
`Version()` together with any `inContext` assembly's `Version()`) re-syncs
only tabs and parts whose state actually moved (`tests/test_variables.cpp`).

## Literals that should be expressions

A shape can be consistent and still wrong, and nothing else catches it. Four
numbers with an unstated relationship -- a bolt circle, a wall, a relief and
a boss, each a bare literal -- let a boss hang off a flange while every check
passes; had the boss been an expression of the others it could not have
floated, and editing the wall would have carried it. `check_literals` points
at the cause. It is ADVISORY: it reports and never refuses, because equal is
not the same as related, and a lint that fires on every coincidence gets
ignored.

**The field walk** (`literals::Fields`, `src/core/Literals.{h,cpp}`) is
generic. A feature declares its expression pairs through `VisitExprs` and
writes each as `<field>_expr`; the walk puts a sentinel text into every pair
of a CLONE, serializes it, and reads back where each landed. So a new
feature type takes part the day it has a `VisitExprs` and a serializer, with
no table to forget, and a pair its serializer does not write (an extrude's
second distance when it is not two-sided) is no field. A field is named by
its path in the feature's JSON: `distance`, `angle_deg` (the key the number
is under, beside `angle_expr`), `origin/2`, `constraints/3` (a sketch
dimension), `entities/1/r` (a sketch entity's coordinate, which takes an
expression even when it has none yet). Each carries its value in the
expression's units (mm, degrees), its kind -- length, angle or count, from
the field's name and a sketch dimension's kind -- and, when it must not be
driven, why: a coordinate a sketch constraint names (drive the dimension), a
sketch entity a pattern, mirror, copy or projection generates, a hole
diameter its fit sets, a table thread's pitch (its row's: another is the
feature's error), an extrude distance that ends through all or up to a
face.

**Literal findings.** A field holding a bare number EQUAL (to 1e-6 mm) to a
variable in scope -- the part's own, then the project's it does not shadow --
is reported with every variable it equals (`-name` when it is the negation).
Zero is never a finding. A literal is only compared with a variable of the
same kind, and a variable's kind is what it is USED as across every part of
the project (a bare reference in a field of that kind, or any reference from
a length field that does not multiply two names), what its name says
(`_deg`, `angle`, `count`, `teeth`), and what its comment's leading unit
says (`mm, ...` a length; `N, ...`, `MPa`, `kg` never a length; a ratio, a
factor or a width "in modules" a count). A variable none of those
classify is compared with lengths only. On the pan/tilt generator's output
the comment rule is what kept `finger_n = 8` (newtons) off an 8 mm hole
depth and `face_k = 6.7` (a width in modules) off a 6.7 mm frame height.

**Placement findings.** A sketch -- a primitive is one
([../modeling/README.md](../modeling/README.md#primitives)) -- or an
explicit `Frame` placed in the WORLD (a baked base plane at any offset, a
`DatumPlane`, another world-placed sketch's plane, an explicit frame or an
offset of one) whose plane a planar face of the part already lies on, over
that face, is reported with the face it should be attached to (`face_ref`
for a sketch, a frame `from_element`): attached to the world it floats, or
is buried, the day the part changes. The faces are the ones that existed
when it ran: the regeneration cache's bodies, or on a part opened from baked
geometry (which carries only the tip) the final bodies with each face's name
cut back to what it was then -- the M steps of later features dropped, a
face a later feature made (a G or S step) left out
([../modeling/toponaming.md](../modeling/toponaming.md#naming-grammar)). Not
reported: a placement whose offset follows a variable (a datum offset or a
frame origin with an expression), a face lying in a base plane through the
origin (the part's own datum, which what made the face measured from too),
and a face in the plane its own feature's sketch was drawn on (an extrude's
start cap over a sketch on the same plane). Reference (ghost) bodies are
skipped.

## Extracting variables

`extract_variables` turns the active part's literal dimensions into named
variables with expressions -- the parameters-first workflow, for a part that
was built from numbers or imported. `literals::PlanExtract` plans it and
changes nothing; `ui::ApplyExtractVariables` (`src/ui/LiteralActions.cpp`)
applies a plan.

- **A dry run first.** Without `apply` it answers the plan: each proposed
  variable `{name, expression, value, quantity, uses[]}` and every literal
  `left_alone` with the reason -- no expression twin, a unitless count, zero,
  a full turn, or the field's own reason above. `feature_ids` and `fields`
  narrow it; an unknown id or path is refused naming what exists.
- **Names** are `<feature>_<field>` (a sketch dimension by its kind, an
  entity coordinate by its field), after `prefix`, made unique against every
  variable of the project and of every part. The expression is the shortest
  text that reads back as exactly the number, so the geometry does not move
  by an ulp.
- **Equal is not related.** Within one feature equal values share one
  variable (and the negation is `-name`); across features only with
  `merge_equal: true`. `reuse: true` binds a literal to the ONE existing
  variable it equals -- the lint's finding -- instead of a new one; a literal
  equal to several is left alone, naming them.
- **One undo step.** In `project` scope (the default) the new variables are
  project variables, and the step is ONE entry on the project-variable
  history that also carries the touched features' JSON
  (`ProjectVarSnapshot::features`), so undo and redo put the features back
  with the table. In `part` scope they are the part's own, and the step is
  `SetVariableCommand`s plus `ModifyFeatureCommand`s coalesced on the part's
  stack. A plan whose name has since been taken, or whose field has gone, is
  refused ("run the dry run again"); an apply that would leave a touched
  feature broken is rolled back and says which.

**On an assembly** (`ui::LintAssembly`, `ui::PlanExtractAssembly`,
`ui::ApplyExtractAssembly` in `src/ui/LiteralActions.cpp`) the walk is
`AssemblyDocument::VisitExprs`: `check_literals` with `part` naming an
assembly, or on an assembly tab, compares its unbound numbers with the
project's variables, and `extract_variables` on an assembly tab proposes
project variables for them. A finding's and a use's `feature` is the
owner (`mate 'Hinge'`), `feature_id` 0, and `field` the slot's path
(`mates/0/limits/rotation/1`), what `fields` names; `feature_ids` and
`scope: "part"` are refused, since an assembly has neither. Names are
`<owner>_<field>`. Applying is two undo steps: the variables on the
project history, the bindings on the assembly's.

**On a CAM job or a drawing** (`ui::LintJob`, `ui::LintDrawing`) the walk
is the document's `VisitExprs`: `check_literals` with `part` naming one,
or on its tab, reports its unbound numbers equal to a project variable of
their kind (`tool T1 in setup 'Top'`, `cam/0/tools/0/diameter`). It only
finds them; `extract_variables` is not built for either.

Save as template ([templates](../modeling/templates.md#saving-one)) reads
the same walk: the literals of the features it saves are offered as the
template's parameters, named as `extract_variables` would name them, and
every variable the features read becomes one.

## Rename and delete

- **Rename.** `Document::RenameParameter` rewrites every parameter and
  feature expression with `RenameIdentifier`, and every configuration
  override: the name it overrides and its text, so the override keeps
  applying. The rewrite works on tokens and preserves every other byte of
  the text. Text that cannot be tokenized is left as it is.
  - A project-scope rename (`ui::RenameProjectVariable` in
    `src/ui/VariableActions.cpp`) rewrites every part, except parts where a
    local variable of the same name shadows it, and every assembly's, job's
    and drawing's expressions.
  - A simulation's studies and mesh (`SimDocument::VisitExprs`) read their
    subject's scope: a simulation of a part is rewritten by a rename of
    that part's own variable (`ui::RenamePartVariable`), and by a project
    rename unless the part shadows the name; a simulation of an assembly by
    a project rename.
  - A requirement's expressions -- an `expression` requirement's formula
    and any requirement's expression bounds -- are rewritten with them, in
    the scope the requirement reads (`ui::RenameProjectVariable`, and
    `ui::RenamePartVariable` for a part-local one;
    [requirements](../requirements/README.md#expression)).
  - An undo puts back everything the rename rewrote: a project rename's is
    a project-variable step, and a part-local rename is one command on the
    part's stack that renames its requirements and simulations with it.
- **Delete** is **refused while the variable is referenced**. The refusal
  lists the references, for example `parameter 'x'`, `feature 'Extrude 1'`,
  `configuration 'Heavy' (its override of 'depth')` (an
  override whose text reads it), `<Part>: feature '…'` or
  `<Assembly>: mate '…'` (any owner of an assembly's expression: a mate,
  an occurrence, a relation, a motion study, the sequence) for the project
  scope, `<Simulation>: study 'Bracket'` or `<Simulation>: simulation mesh`
  for a simulation that reads it in its subject's scope, or
  `requirement 'wall'` (`ui::RequirementReferences`;
  `ui::RemovePartVariable` for a part-local one). Nothing is left dangling silently. A table is refused the same way
  while a variable, a feature or a requirement looks it up.

## Undo

Part-scope edits are Commands in `src/core/Command.h`:
- `SetVariableCommand`
- `DeleteVariableCommand`: undo re-adds the variable at the end of the
  table.
- `RenameVariableCommand`

Project-scope edits go through `ui::SetProjectVariable`,
`RemoveProjectVariable` and `RenameProjectVariable`, and they keep a
separate history (`projectVarHistory`), which also holds the tabs' renames
and folder edits ([ui](../ui/README.md#undo-of-tabs-and-folders)). Global
undo routes to whichever of the two histories changed most recently (see
`VariableActions.cpp`).

Both put back where the sketches the edit moved stood, with the value
(`SolvedSketches`, `src/core/SolvedSketches.h`). A sketch is solved from
where it stands, so what its dimensions leave free does not come back with
the value: a triangle with no place of its own stood 0.02 µm away after a
set and an undo, and its part was built again. Put back, the part is the one
it was, bit for bit, and the undo is served from the regeneration cache. A
sketch edited since (from another tab, whose own steps a project undo passes
over) keeps what it has.

## RPCs

The RPCs are handled in `src/remote/RemoteProject.cpp`.

| method | params | notes |
|---|---|---|
| `set_variable` | `name, expression, comment?, scope?` | `scope` is `"project"` (the default) or `"part"`; any other value is refused. Omitting `comment` keeps the existing one. Returns `{value, scope, error?, regen?, digest?, requirements?}` (the active part's regen and digest, as add_feature's): `requirements` lists each [expression requirement](../requirements/README.md#expression) whose state the edit changed. |
| `list_variables` | none | Project variables first, then the active part's: `{name, expression, value, scope, comment?, error?}`. |
| `rename_variable` | `name, new_name, scope?` | Without `scope`: project if a project variable has that name or no local one does, otherwise part. Rewrites every expression that reads it, a requirement's included ([above](#rename-and-delete)). Answers the active part's `regen` and `digest`. |
| `delete_variable` | `name, scope?` | Same scope rule. Refused while referenced (by a feature, a variable or a requirement), and the refusal names the references. Answers `regen` and `digest`. |
| `set_table` | `name, columns, rows, comment?` | Adds or replaces a project table. A row is `{key, values: [...]}` or `{key, <column>: value, ...}`; a column a row names that the table does not have is refused naming the columns. Returns `{table, regen?, digest?, requirements?}`. |
| `list_tables` | `name?` | Every table, or the one named (an unknown name is refused naming the tables). |
| `delete_table` | `name` | Refused while any expression reads it (a variable's, a feature's or a requirement's, naming them), or when there is no such table. Answers `regen` and `digest`. |
| `check_literals` | `part?` | The advisory lint ([above](#literals-that-should-be-expressions)), in `src/remote/RemoteModeling.cpp`: `{part, literals[], placements[], checked}`. Never refuses. |
| `extract_variables` | `feature_ids?, fields?, prefix?, merge_equal?, reuse?, scope?, apply?` | A dry run without `apply` ([above](#extracting-variables)); with it one undo step, `{applied, scope, variables[], left_alone[], regen, digest}`. `scope` other than `project`/`part` is refused. |

Every numeric feature parameter also accepts an expression, as a
`<field>_expr` key in the feature JSON passed to `add_feature` or
`modify_feature`, and so does every study number that takes one
(`set_study`'s `mesh_size_expr`, `add_load`'s `magnitude_expr`, ...): one
convention, read by `ReadExprParam`
([rpc.md](../scripting/rpc.md#numbers-that-take-an-expression)). Two older
spellings stay accepted as aliases: a string where a study's number goes
(`mesh_size: "wall / 2"`), and `add_constraint`'s
`expr`, which is written in base units where **angles are degrees**
(`"45"`, `"45deg"` and `"0.785rad"` are the same angle). Its literal
`value` is in radians for an angle, or you can pass `value_deg` instead
(see [../sketching/README.md](../sketching/README.md#rpcs)).

## GUI

- **The Variables panel** (`src/ui/VariablesPanel.cpp`,
  `DrawVariablesPanel`) is docked behind Model. It has one row per variable
  with these columns:
  - a scope badge, `P` or `L`;
  - the name, where editing commits a rename;
  - the expression, with completion;
  - the value, or the error in red;
  - the comment;
  - "..." (`###var_sweep_<scope>_<name>`), which opens the
    [design sweep](../requirements/README.md#design-sweep) on half to
    twice the variable's value, and a delete button.

  "+ Add variable" creates a **project** variable. The panel has no way to
  create a part-local variable; `set_variable {scope:"part"}` does that.
- **Coordinate folding (`_x` / `_y` / `_z`)** (`src/ui/VariablesPanel.cpp`,
  `ui::FoldCoordinateVariables`, `ui::ParseCoordVarName`): variables in the
  same scope that share a prefix before a trailing `_x`, `_y`, or `_z` (with at
  least two axes present) fold into one point row showing the combined value
  summary and inline `X` / `Y` / `Z` expression editors (`###var_expr_<scope>_<name>`),
  with a disclosure toggle (`###var_group_<scope>_<prefix>`) to expand into the
  full per-variable rows for rename, comment editing, sweep, and delete. GUI
  test `variables/coordinates_fold_by_xyz_prefix_and_edit_inline`.
- **Skeleton Frame viewport gizmo** (`src/ui/GizmoInput.cpp`,
  `src/ui/Overlays.cpp`, `src/ui/VariableActions.cpp`,
  `ui::InspectFrameOriginBinding`, `ui::CommitFrameVarUpdates`): a selected
  `Frame` in a part tab (when variable-driven or in a reference part) or a
  picked reference-part `Frame` triad in an assembly viewport (when Reference
  Geometry is shown) gets a 3-axis translate gizmo. An axis is draggable when
  its coordinate is a bare variable name whose own expression is a plain
  number (`250`, `250 mm`), because the drop writes a number into it. It is
  locked, with a muted stub handle whose hover tooltip and status pill say
  why, when the coordinate is a literal or an expression (`hp_y + 10`), when
  the variable is undefined, when the variable is itself a formula
  (`wheelbase/2 + 10`, even `2*100`: a drop would replace the formula with
  its value), and when the configuration the Frame is shown in overrides the
  variable (a drop would write the base value while the configured one is
  drawn). The configuration is the part tab's active one, or in an assembly
  the one the placement shows.

  Dragging previews by moving only the triad
  (`AppState::GizmoDrag::framePreviewDelta`) without syncing anything per
  frame (Escape aborts cleanly). The drag remembers the part it began on, by
  slot id, and the drop writes that part's or the project's variable; a name
  that is neither is refused and nothing is made. What the drop runs:
  - a project variable: one project-history undo step and one sync of the
    parts that read it (`SetProjectVariables`, `SyncProjectScopeFor` over the
    readers); the rest are not regenerated;
  - a part-local variable on the active part tab: a command per variable,
    coalesced into one undo step on that part's stack, then the assemblies
    placing the part re-solve;
  - a part-local variable of a part dragged from an assembly: one
    project-history step that records only the variables it wrote (undo puts
    those back and leaves any later edit to the part's other variables
    alone), the part regenerated once, and the assemblies placing it
    re-solved.

  Undoing a project-history step syncs the whole project scope again
  (`ApplyProjectVarSnapshot`), not only the readers. In an assembly the
  triads follow their placement live, while the placement itself is dragged,
  not only at its drop. GUI tests
  `properties/part_frame_gizmo_previews_and_commits_in_one_undo`,
  `properties/assembly_ref_frame_triad_pick_and_drag_moves_mate`,
  `properties/frame_gizmo_locks_non_bare_expression_with_reason`, and
  `properties/ref_frame_drag_under_a_rotated_placement`,
  `..._under_a_mirrored_placement` and `..._inside_a_sub_assembly`, which
  check that the triad lands where its handle was dragged; the lock rules
  and the undo are `tests/test_variables.cpp`. `get_state`'s
  `selection_items` names a picked reference Frame as `ref_frame` with `id`
  the placement, `path` the occurrences below it, and `element.feature_id`
  the Frame -- the id `modify_feature` edits (`ref_frame_pick_smoke` picks
  one through `viewport_click` and edits it by that id).
- **Tables** is a section of the same panel (`src/ui/TablesPanel.cpp`,
  `DrawTablesSection`): "+ Add table", each table as a grid of key and
  columns with every cell, key, column name and the table's name editable
  in place, "+" for a column, "+ Row" (a new row copies the last row's
  values, the next size in a series being nearer its neighbour than zero),
  a delete button per row, and "Delete table". Every edit goes through
  `ui::SetProjectTable`, so the panel refuses what the RPC refuses, in the
  same words. GUI test `variables/a_table_by_clicking`.
- **Numeric fields** (`src/ui/ExprInput.{h,cpp}`) switch to expression
  entry on Ctrl+click, double-click, or Enter on a focused field. Completion
  offers variables, functions and unit suffixes (`src/ui/ExprComplete.h`).
  - A plain numeric field evaluates what you type and stores the *result*.
  A field over an `ExprValue` outside a feature (`ExprBoundDrag`: a mate's
  values and limits, the sheet-metal rules, a distance tolerance's limits,
  a sketch pattern's numbers -- an existing one's and the Pattern tool's
  -- every field of the CAM panel and its tool window, a drawing view's
  scale) keeps the text instead, shows it bound, and a **123** button or a
  plain number unbinds it. `ExprBoundInt` is the same over an `ExprInt`: a
  typed expression that comes out fractional is refused, never rounded
  (a CAM operation's tabs and passes).
  - A feature dimension (`ExprDim` in `src/ui/FeatureEditor.cpp`) has an
    **fx** button that stores the expression text and shows its value or
    error. A **123** button turns it back into a literal.
- **Literals** is a section of the same panel (`src/ui/LiteralsPanel.cpp`,
  `DrawLiteralsSection`), on the same actions as the RPCs: **Check** runs
  the lint on the active part, each literal equal to one variable has a
  **Use** that binds it (`###literal_use_<feature id>_<path with dots>`),
  and **Extract variables** plans on the selected features (every feature
  when none is) into project or part scope, listing the proposals until
  **Apply** or **Cancel**. GUI test `variables/literals_by_clicking`.
- The inline sketch dimension editor accepts an expression in the same way,
  and `name = expr` there (or in the field typed while drawing) creates the
  project variable and drives the dimension by it in one undo step that puts
  the sketch back too ([a new variable](../ui/numeric-input.md#a-new-variable)).
  It is covered by the GUI tests `dims/inline_editor_expression`,
  `dims/inline_editor_completes_a_variable` and
  `dims/name_equals_value_makes_a_variable`.

## Tests

- `tests/test_expression.cpp` covers the language itself: precedence,
  `^` and unary minus, trig in degrees, error spans, dependencies,
  formatting-preserving rename, reserved names, and unit suffixes.
- `tests/test_variables.cpp` covers the table:
  - evaluation in dependency order;
  - refusal of invalid names;
  - an extrude that follows a variable edit;
  - undo and redo of the commands;
  - rename rewriting feature expressions;
  - documents without variables loading unchanged;
  - skeleton Frame origin axis classification (`InspectFrameOriginBinding`),
    batched single-undo project/part-local commits (`SetProjectVariables`,
    `CommitFrameVarUpdates`), and `_x`/`_y`/`_z` folding
    (`ParseCoordVarName`, `FoldCoordinateVariables`).
- `tests/param_smoke.py` checks that script `Param` values round-trip into
  document variables that drive the geometry. It also checks that nudging
  a variable moves exactly the expected JSON fields.
- `tests/units_smoke.py` checks unit-suffixed variables over RPC, refusal
  of a variable named `mm`, and save/reopen keeping the text.
- `tests/test_lookup_table.cpp` covers tables: lookup by numeric, string
  and computed keys, the refusals naming what exists, quoted names allowed
  only in a lookup, validation and JSON, a document's lookups driving
  geometry through a save, and a project table re-evaluating its readers,
  undoing, and refusing a delete while read.
- `tests/tables_smoke.py` covers the RPCs, both row forms, and the tables
  surviving a flat save and a project.json save.
- `tests/test_literals.cpp` covers the walk and the lint: a literal equal to
  a variable reported, the same field driven by it not, a count never
  against a length, a variable's comment saying what it measures, a sketch
  on a datum plane over a plate's top face reported with that face and not
  once attached to it, an expression-driven offset not reported, a field in
  degrees named by its own key, and a plan that applied drives the same
  geometry.
- `tests/literals_smoke.py` covers the RPCs: both findings, a dry run that
  changes nothing, an apply that moves no geometry and puts an expression on
  every field it proposed, each new variable moving exactly the fields it
  drives, one undo and a redo in either scope, `reuse`, and the refusals.
- `tests/test_part_exprs.cpp` covers a part's numbers outside the
  features that already took expressions: a bend radius bound to a
  variable rebuilding the bend and one the material refuses keeping the
  last good value, a tolerance's limits and the tube rules following their
  variables (a reversed band and a refused rule reported as owners), a
  box's position, a fractional tooth count refused, a sketch pattern's
  count and an arc's angle, rename and the delete refusal reaching every
  owner, a file whose rule holds a text that does not parse opening with
  the rules marked, and the probe: every number every part golden's
  features write, and every number the part writes outside them, is a
  slot or listed with its reason. `tests/part_exprs_smoke.py` is the RPC
  half: the `_expr` keys, `set_variable`'s `regen.owners`, the refusals,
  the getters, rename and delete, and a save and reopen.
- `tests/golden/v11-expressions.json`, `v38-entity-exprs.json`,
  `v150-lookup-table.json` and `v222-part-expressions.json` pin the file
  format.

## Not built

- Dimensional analysis: once a suffix has converted, an expression's
  algebra is plain numbers ([units](../conventions.md#units-and-angles)).
- Variables bound to a measurement. `MeasureActions.cpp` can *create* a
  project variable from a measured value, but the variable does not follow
  the measurement afterwards.
- Per-sketch local variables, conditionals, and string values (a quoted
  name is a lookup's argument, not a value).
- Table cells holding expressions, or text; a table per part.
- The lint suggesting `lookup(...)` for a literal equal to a table cell, or
  re-attaching a world-placed sketch to the face it found (a sketch on a
  face takes the face's frame, so its coordinates change too).
- Placement findings for anything but sketches and explicit frames: a
  revolve's custom axis, a 3D curve's points.
