# The action matrix's remaining failures: mirror, circular and the rest

A full `tools/action_matrix.py run` over the corpus (273 designs, 49,214
actions) failed 127. Each failure is classed here by its mechanism, not its
message. The GUI Draft tool's literal 5° is the same mistake as the
matrix's old literal draft angle, and goes with it.

## Classes

| class | action | mechanism | count | example |
|---|---|---|---|---|
| A. a cut's mirrored copy off the body | `body.mirror` | the body's newest feature is a cut, whose tool the Mirror repeats; about world YZ through the origin a part drawn off the origin throws the copy clear of the body, where it removes nothing and says so | 29 | `fuzz/24` `body:100` |
| B. a cut's turned copies off the body | `body.pattern_circular` | the same, turned 120° and 240° about Z through the origin | 27 | `fuzz/24` `body:100` |
| C. an add's copy inside the body | `body.mirror`, `body.pattern_circular` | the newest feature added to the body (a screw's tip), and its copy about a plane or axis it is symmetric to lands in the body's own matter: "add merged no new material" | 3 | `generator/toolmakers_clamp#Rear thrust screw` `body:3` |
| D. our bug: a mirror kept an empty fuse | `body.mirror` | a coil mirrored about a plane through its axis crosses its reflection; the kernel's fuse of the two came back EMPTY (about XZ: a third of a turn), and `ExecuteMirror` kept it as the seed's body with no word. The Pattern's fuse of a body with its copies took the same unchecked path | 1 | `reference/30-coil` `body:3` |
| E. a cut into a Derived ghost | `face.extrude_cut`, `face.hole` | the face is a ghost's (a Derived reference copy); a cut acts on the part's matter, none lies along the tool, and it says it removed nothing | 15 | `golden/v84-derived-servo` `face:1/1/1/face0` |
| F. an add into another body | `face.extrude_add` | the face stands against another body (a split's cut face, a wall against its neighbour, a hull over the block, a bolt's end in its nut); an add fuses into the last body whose box the tool meets, here that neighbour, which the face's own body already touched, so the add lies in its matter and says so | 7 | `golden/v39-split` `face:2/b1/face2` |
| G. our bug: a small add read as nothing | `face.extrude_add` | a boss on a sliver of a face (the matrix's circle is half the face's inset) adds less than 1e-6 of the body; the add was judged by volume alone and dropped as "the tool lies entirely inside the target body". The cut side was fixed for the same floor (`CutLeftAFaceInside`); the add side was not | 7 | `fuzz/13` `face:130/cap0;M130` |
| H. a blend or shell that leaves a gap | `edge.chamfer`, `edge.fillet`, `face.shell` | built, and warns that the result's tolerances close a gap past `kBuilderGapFloorMm`: the app reporting the kernel's result honestly | 16 | `fuzz/32` `edge:100/g3919413447;U0;G110;U0;M120` |
| I. a tolerance under the builder floor | `face.shell`, `face.offset_*`, `face.delete`, `edge.fillet` | built clean; `check_geometry` finds a tolerance (1e-4 to 1e-3 mm) reaching a face or edge it does not bound, which the features' own watch passes as the builder's approximation (`kBuilderGapFloorMm`, 1e-3 mm) | 16 | `reference/19-shell-box` `face:2/cap0;G3` |
| J. a painted face taken away | `face.delete`, `face.delete_feature` | the document warns that the face appearance names no face any more: the documented outcome on `golden/v164-face-appearance` | 6 | `face:5/g2765031257;M5` |

No class was a timing or flaky outcome: each reproduced in a fresh instance
(`tools/action_matrix.py run --design`) with its own numbers.

## The fixes

- **A, B, C** (`tools/action_matrix.py`): a newest feature that cut or
  added is repeated by its tool, so the plane or axis is derived from the
  part as the linear step already is. `mirror_plane` takes the first of
  world YZ and the body's middle square to X, Y and Z (a `through_points`
  DatumPlane and the Mirror, one batch) that reflects a point of the tool
  where it does something; `pattern_axis` the first of Z through the
  origin and the body's middle along Z, Y and X about which both copies
  do. A cut's points are in what it took away and want matter; an add's
  are in what it put and want none (`tool_probe`, `measure`'s snapped
  point). None does: not tried, counted with its reason in `report.md`'s
  *Not tried*. The self-test plants each.
- **D** (`PatternFeature`, `BodyMode`): a Mirror's fuse of a seed with its
  reflection and a Pattern's fuse of its instances go through
  `CheckedBooleanNamed`, as every add does: a union smaller than what it
  joins is refused, after the one fuzzy retry. The coil's mirror now fails
  saying so, instead of an empty body (`tests/test_pattern.cpp`).
- **E** (`tools/action_matrix.py`): a cut or a through Hole into a
  Derived ghost's face where no matter of the part lies along the tool is
  meaningless and not tried, with its reason. A reference part's own
  bodies read as ghosts too and are its matter (`golden/v275`'s cuts
  pass), so they are tried.
- **G** (`BodyMode`): an add that reads as unchanged by volume is kept when
  a face of the result outside the body before shows it added something
  (`LeftAFace`, the cut side's check turned the other way out;
  `tests/test_boolean_volume.cpp`).
- **The GUI Draft default** (`DefaultDraftAngleDeg`,
  `core/features/DraftFeature.h`): the angle that moves the farthest face a
  tenth of the thinnest wall, rounded down to 1, 2 or 5 × 10ⁿ, at most 2°.
  `ui::CreateDraft` opens at it, and `list_elements {walls: true}` answers
  it about each world plane (`draft_angle_deg`), which the matrix's
  `face.draft` now reads instead of its own copy.
- **F, H, I, J** are left. F is the app's documented target rule
  answering honestly: predicting it from the matrix (which body is last,
  which already touched which) took passes with it, since an add that
  bridges to a body its face's own did not touch merges the two and
  passes; H is the app's own warning about the kernel's result; I is the line between the builder's approximation and a solid
  that crosses itself, drawn at `kBuilderGapFloorMm` from the geometry
  record, and moving it is a kernel-layer decision with its own
  measurement; J is the documented outcome.

## Before and after

| class | before | after |
|---|---|---|
| A | 29 fail | 16 pass, 13 not tried |
| B | 27 fail | 25 pass, 2 not tried |
| C | 3 fail | 2 pass, 1 not tried |
| D | 1 fail (an empty body, silent) | 1 fail (refused fuse, said) |
| E | 15 fail | 15 not tried |
| F | 7 fail | 7 fail |
| G | 7 fail | 7 pass |
| H, I, J | 16, 16, 6 fail | the same |
| `body.mirror` | 237 pass, 54 refuse, 32 fail | 254 pass, 54 refuse, 1 fail |
| `body.pattern_circular` | 241 pass, 54 refuse, 28 fail | 267 pass, 54 refuse, 0 fail |
| `face.extrude_add` | 2304 pass, 8 refuse, 14 fail | 2311 pass, 8 refuse, 7 fail |
| `face.extrude_cut` | 2310 pass, 8 refuse, 8 fail | 2310 pass, 8 refuse, 0 fail |
| `face.hole` | 2311 pass, 8 refuse, 7 fail | 2311 pass, 8 refuse, 0 fail |
| whole matrix | 37,711 pass, 11,376 refuse, 127 fail | 37,761 pass, 11,376 refuse, 46 fail |

Every other action is unchanged; no pass was lost.

## Verified by

`tools/action_matrix.py self-test`, the C++ cases above,
`draft/face_pick_names_the_body`, the `defaults/*` GUI suite, a full
`run --bless` (before and after per action in the merge's report), and
`tools/ctest -C action_matrix -L body_actions`.
