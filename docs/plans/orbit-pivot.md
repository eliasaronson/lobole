# Orbit pivot

## Problem

Orbit always turns about the camera's pivot, `Camera::m_pivot`: the point at
screen centre, `distance` in front of the eye. Zoom to cursor rescales that
pivot about the zoom anchor (`ZoomAbout`: `pivot = point + (pivot - point) *
k`), so every zoom-out away from the centre pushes it sideways, and a zoom-in
onto the model leaves it at screen centre at its old proportional depth,
never on the surface. Nothing puts it back. On a large assembly (zoom out,
rotate, zoom in) the pivot ended up 120 m from the car with the distance
pinned at the 100 m limit, and the next rotation flung the model off screen.
N and Shift+click align also put the pivot at a face's CENTROID rather than
where the face was pointed at.

## Shape of the fix

1. **Orbit about what the cursor is on.** At the start of an orbit drag the
   input layer picks the surface under the cursor (`FaceSelector::PickFace`,
   the ray `ZoomAnchor` uses, so section cuts and hidden bodies are honoured
   on part and assembly tabs alike). Over empty space it takes the centre of
   the visible document's box (`VisibleSceneBounds`). The point is fixed for
   the whole drag and the camera turns about it:
   `Camera::OrbitAbout(point, dx, dy)` applies the same yaw/pitch rotation as
   `Orbit` to the orientation and rotates the eye and the pivot about the
   point, so the distance is unchanged and the pivot stays `position +
   forward * distance`. The arrow keys orbit the same way, about what is at
   the viewport's centre.
2. **A preference, "Rotation centre"** (`nav_orbit_centre`, Preferences >
   Navigation): `cursor` (default, as above), `model` (always the visible
   document's centre), `screen` (the camera's own pivot, the old behaviour).
   A row in `settings::kFields` with its `values`, so an unknown value is
   refused by the existing string-choice path.
3. **A marker at the orbit centre** while an orbit drag is held: a small ring
   and dot on the viewport draw list (`Overlays.cpp`), sized from the font
   size, drawn only while `AppState::orbitCentre` is set — so never in a
   capture or a still.
4. **A zoom anchored on a surface re-seats the pivot depth.** After
   `ZoomAbout`, when the anchor was a surface hit, `Camera::ReseatPivot(point)`
   moves the pivot along the view axis to the point's depth: position and
   orientation are unchanged, so the view matrix is too, and `screen` mode
   (and the distance-scaled pan rate) stop inheriting a stranded pivot.
5. **N and Shift+click align to the point.** Both look along the face normal
   at the hit point under the cursor (the planar face's own normal when the
   triangle agrees with it, so a flat face's view stays exact). N with a
   selected face that is not under the cursor keeps its centroid. The
   section-cap path is unchanged.

## Files

- `src/render/Camera.{h,cpp}`: `OrbitAbout`, `ReseatPivot`.
- `src/ui/ViewportInput.cpp`: orbit centre at the press, arrows, re-seat
  after a surface-anchored zoom.
- `src/ui/AppState.h`: `orbitCentre`.
- `src/core/io/Settings.{h,cpp}`: `navOrbitCentre` and its row.
- `src/ui/Overlays.{h,cpp}`, `src/ui/UI.cpp`: the marker.
- `src/ui/Commands.cpp`, `src/ui/SelectionPipeline.cpp`: align at the point.
- Docs: `docs/ui/README.md#viewport`, `docs/ui/settings.md`,
  `docs/ui/keybindings.md`.

## Verification

- `tests/test_camera.cpp`: `OrbitAbout` keeps the point fixed in the world and
  on its pixel, keeps the distance and a consistent pivot; `ReseatPivot`
  leaves the view matrix unchanged and puts the pivot on the point.
- `tests/test_settings.cpp`: the new key round-trips, an unknown value is
  refused and leaves the setting alone.
- GUI (`src/app/guitests/GuiTestsViewport.cpp`): the reported sequence on a
  part (zoom out off-centre several notches, orbit, zoom in on the model,
  orbit) keeps the orbit centre inside the model's box and the model on
  screen; `model` orbits about the box centre; `screen` about the camera
  pivot, which a surface-anchored zoom has put on the surface; the
  preference round-trips through `set_settings`'s path.
- `tools/test-fast.sh`, the GUI suite, `tests/render_pixel_smoke.py`.
