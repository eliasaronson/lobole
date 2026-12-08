# Design review checklist

Run this against a model before showing it to anyone — an agent before it
reports done, a person before a review. Every box is one RPC call, or one
look at a picture. The MCP `modeling-workflow` prompt (also
`help('modeling-workflow')`) points agents here. What each RPC returns is in
[README.md](README.md); the rules behind "looks like the real thing" are in
[designing a real thing](../modeling/design-realism.md).

## Every model

- [ ] `get_state`: no feature `error`s and no `warning`s. A warning means a
      feature built but likely did nothing — a cut that removed no material.
- [ ] Each mutating response's `digest.delta` matched the intent: the volume
      moved the right way, `added` / `removed` name the bodies you meant, and
      no body's `solids` count silently went to two.
- [ ] `mass_properties`: total mass and centre of mass are physically
      plausible for the object. A render cannot fake these.
- [ ] Every driving dimension is a named variable; no literal where an
      expression belongs. `check_literals` names each one it finds
      ([literals](../variables/README.md#literals-that-should-be-expressions)).
- [ ] `render_sheet`: one call, four views and the numeric footer. Check the
      pixels against the footer numbers in the same image.
- [ ] The orientation of any swept or revolved feature is read from the
      digest bbox, not from a render tile — small tiles mislead, the bbox
      does not.
- [ ] Multi-body part: `contact_report` on the part tab reports ONE component.
      Overlapping bodies join like a weld at this scope, so do not assert
      `clashes` empty here.
- [ ] What the design is for is stated as requirements (`add_requirement`:
      a measure, a bound, a source) and `check_requirements` leaves every
      one `pass`; a `stale`, `unresolved` or `unchecked` one is not met
      ([requirements](../requirements/README.md)).

## Printed parts

- [ ] `check_print`: `ok`, with every item that matters `pass` — on the bed,
      one piece per solid (a print-in-place pair that touches is one), no
      overhang or bridge past the process, the gap between bodies, the STL's
      chords, every piece on the bed with no face within the minimum air
      over another (`stacking`), the plate inside the profile's bed
      (`bed_fit`), no piece stood on end taller than the slender limit
      times what it stands on (`slender`: lay a shaft down on a flat).
      A `skipped` item had no limit: declare the print
      (`set_print_process`) or state it
      ([checking a print](../tolerances/README.md#checking-a-print)).

## Assemblies

- [ ] `contact_report`: `connected` is true. Anything in its own component
      is floating.
- [ ] `check_attachment`: `ok`, nothing `floating`. Touching is not
      holding: every part reaches the ground through a joint mate
      (`add_mate {joint}`),
      a screw or a seat
      ([joints and attachment](../assemblies/README.md#joints-and-attachment)).
- [ ] `contact_report`: `clashes` and `near_misses` empty. A 0.1–1 mm gap is
      almost always an arithmetic slip, not a design choice.
- [ ] Its receipt's `standing` is not `unverified` — a truncated sweep is not
      a clean one.
- [ ] Every bolted or fastened joint asserted `"touching"` with
      `interference {a, b}`. A clash-only check passes exactly when nothing
      touches.
- [ ] Every designed clearance asserted by number:
      `state == "clear"` and `|distance - intended| < tol`.
- [ ] With mates: `unrealized_mates` and `unmated_contacts` empty or
      explained.
- [ ] `bom`: no `warnings`, total mass non-null, quantities as intended.
- [ ] A product is a tree of sub-assemblies named for its systems, not a
      flat list of every part.

## Looks like the real thing

For a model that stands for a real product
([designing a real thing](../modeling/design-realism.md)).

- [ ] Every part has the real thing's shape, from its datasheet, drawing or
      photographs. A Box, Cylinder or Sphere only where a sketch would give
      the identical solid (a spacer, a pin, a plate).
- [ ] Bought parts show what defines fit and look: housings, flanges,
      ports, connectors, a display's bezel and screen, a tyre's real
      section. Not an outline envelope.
- [ ] Every tank, hose and pipe is hollow with a wall (`set_section`
      through it shows it), and every hose ends ON its fitting:
      `interference {a, b}` `touching` at each end.
- [ ] `mass_properties` per system against the real thing's mass; hollow
      parts weighed as built. An override only for what geometry cannot
      carry (the inside of a bought sealed unit).
- [ ] Every loaded structure has a study for each direction it is loaded in
      service, not only the main one.
- [ ] `render_sheet`, then `screenshot` close up on every system beside a
      photograph of the real kind of thing. What looks wrong is listed and
      fixed, or reported as not done.

## Against a reference

- [ ] `compare_geometry {golden_path}`: "identical within tolerance" for a
      regression; for a reproduction, read the verdicts — they name over- and
      under-generation and size or offset errors.
- [ ] Reproducing a shape rather than a placement: add `align: true`. IoU is
      computed where the two solids sit, so a correct re-draw built about its
      own origin scores low against a reference placed elsewhere.
- [ ] When the verdict is off: export `missing_path` / `extra_path` (or
      `materialize: true` and a screenshot) and look at where the difference
      lives before changing parameters.

## Symptom → cause → fix

| symptom | likely cause | fix |
| --- | --- | --- |
| A cut or add changed nothing (warning set) | The sketch plane's V axis points away (V = normal × uAxis), or the profile misses the body | Re-plane: normal −Y with uAxis +X gives V = +Z; check the digest delta |
| `unknown field 'x' for T` | A typo, or a field that type never had (a Fillet has no `mode`) | Read `describe` → `feature_types[].params` for T |
| BOM mass null | A body has no material (`bom.warnings` names it) | `set_material` on that body's creating feature |
| A mass far from the real part's | The body is an envelope (a solid tyre, a solid tank, a cell block) or has the wrong material | Model the real shape (the tyre's section, the tank's wall) and set its material; `set_mass_override` only for what geometry cannot carry, such as the inside of a bought sealed unit ([mass overrides](README.md#mass-overrides)) |
| `contact_report` shows two or more components | A member's coordinates drifted from the geometry it should touch | The component listing names the floater; fix its placement, prefer a mate onto a named frame |
| A near miss at 0.1–1 mm | An arithmetic slip in a position (an offset applied once instead of twice) | Recompute from the mating face, then assert `touching` |
| A screenshot from inside the model | `set_camera direction` points from the target toward the camera | Pass `eye` instead |
| An occurrence ends up inside a neighbour after rotating | A hand-derived quaternion and rotated-corner arithmetic | Use `transform.rotate {axis, angle_deg}` |
| `render_still` on an assembly refuses with "no occurrences" | The assembly tab is empty | Add occurrences, or render the part tab |
