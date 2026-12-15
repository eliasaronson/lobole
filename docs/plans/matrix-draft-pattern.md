# The action matrix's draft and linear-pattern failures

`tools/action_matrix.py run --actions face.draft,body.pattern_linear` over
the corpus (273 designs) failed 129 drafts and 42 linear patterns. Each
failure is classed here by its mechanism, not its message.

## Classes

| class | action | mechanism | count | example |
|---|---|---|---|---|
| A. honest warning on a literal angle | `face.draft` | a valid draft at 2 deg on a slender or thin-walled body; the Draft warns that it changes the body by more than a quarter, and that is true: the faces tilt about the neutral plane at the body's base, so the far end moves by the body's whole height times tan 2 deg (3.5 mm on a 100 mm bar 10 mm thick, through a 0.66 mm shelled wall) | 121 | `golden/v240-mass-override` `face:1/face0` (37 %), `fuzz/19` `face:100/cap0` (97 %) |
| B. our bug: a drafted face renamed | `face.draft` | `BRepOffsetAPI_DraftAngle` reports a face it tilts only as Generated, so every drafted face was named `<face>;G<draft>`; a face appearance on it named no face any more and the document warned | 8 | `golden/v164-face-appearance` `face:2/g1827747998` |
| C. a cut's copy past the body | `body.pattern_linear` | the body's newest feature is a cut, whose tool the pattern repeats; a step of 1.5 x the body's X extent puts the copy past the body, where it removes nothing and says so | 42 | `golden/v21-hole` `body:1` |
| D. honest refusals | both | refused in their own words, the part unchanged: a face that goes on into an undrafted one, a face not tiltable about the plane, an invalid solid; a pattern of a feature that made no body of its own (a Fillet, Shell or Draft: pattern the body's creator), of a mesh, or of a route's output part | 601 + 58 refusals, no failures | `fuzz/0` `face:100/cap0;M120;M150` |

No class was a timing or flaky outcome: every failure reproduced in a
fresh instance with its own numbers.

## The fixes

- **A**: the matrix's draft angle is derived from the part, as every other
  default it uses is: 2 deg, or less so that the farthest drafted face
  moves at most a tenth of the body's thinnest wall (its least extent
  where none measures), rounded down to 1, 2 or 5 x 10^n
  (`draft_angle`). The Draft's warning now gives that same number: the
  face's farthest reach from the neutral plane times tan(angle), not its
  own height times it.
- **B**: `DraftFeature` reads the builder's history with a face generated
  from a face as modified (`DraftHistory`), so a drafted face keeps its
  name, as the toponaming doc already said; `tests/test_draft.cpp` "A
  drafted face keeps its name and its face appearance".
- **C**: a cut's pattern steps a quarter, an eighth or three eighths of
  the body's X extent, towards the body's middle first, to the first step
  that moves a point of the cut's tool into the body's matter (`measure`'s
  snapped point); a feature that adds, and the body's own, still step 1.5
  x the extent. A cut that runs along X through the body (a cross bore, a
  screwdriver slot) has no such step: its copies stay in its own hole, so
  it is not tried (4 designs). The self-test plants both.
- The GUI's Draft tool: `core/FeatureTrial` holds the try-on-a-copy rule
  that `add_feature` and `modify_feature` used, and a tool session's Accept
  refuses a tried feature whose preview failed on its own build in the
  same words (`draft/accept_refuses_a_draft_that_fails`).

## Before and after

| class | before | after |
|---|---|---|
| A | 121 fail | 121 pass |
| B | 8 fail | 8 pass |
| C | 42 fail | 38 pass, 4 not tried |
| `face.draft` total | 1157 pass, 601 refuse, 129 fail | 1403 pass, 484 refuse, 0 fail |
| `body.pattern_linear` total | 223 pass, 58 refuse, 42 fail | 265 pass, 54 refuse, 0 fail |

At the derived angles 117 drafts refused at 2 deg build. One draft that
built at 2 deg is refused at 0.5 deg: `golden/v245-spherical-parts`
`face:1/face6`, the rod end's neck cylinder tapered about a neutral plane
22.7 mm short of it, which the builder answers with an invalid solid at
0.5 deg and under and builds from 0.75 deg; it is refused, not committed.

## Verified by

`tools/action_matrix.py self-test`, `tests/test_draft.cpp`, the GUI test
above, a full `run --bless`, and `action_matrix_body` (label
`body_actions`).
