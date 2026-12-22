# Motion blur: one blurred still from poses across a shutter

A film's blurred frame is made outside the app today: for each of 4 to 16
sub-frames a `set_display_pose`, a `set_camera` and a whole `render_still`,
and the client averages the PNGs. The app should take the sub-frames in one
call and write the one picture.

## Where the time goes

The Formula Student car and 71 cones, 1280x720, `mode: quick`, `backdrop:
sky`, 2x supersampled, RTX 4060 Laptop, one 16-sub-frame film frame
replayed on a machine at load 6; medians a sub-frame, in ms:

| pose (its solve reused) | camera | recording the draws (CPU) | GPU | targets made and freed, renderers aimed and back, ground | readback to RGB | sky | average down | PNG |
|---|---|---|---|---|---|---|---|---|
| 13 | 3 | 29 | 32 | 17 | 4 | 9 | 20 | 5 |

About 138 ms with the calls themselves: 2.3 s a frame. The client's
averaging (decode, to linear, mean) is another 190-300 ms of CPU a sub-frame,
in its own processes. Drawn at 1x instead of 2x the still costs 102 ms for
122: it is bound by the car's 4300 bodies, not by pixels.

A path still at 64 samples is 520 ms: scene 50, trace 300, outlines and
file 165; the client's N sub-frames trace N x 64 samples.

So in the app: the targets are made once a frame, the GPU draws one
sub-frame while the CPU poses and records the next, there is one PNG and no
client averaging. Expected: 55-60 ms a quick sub-frame, under half. A path
frame's samples are SHARED by its sub-frames, so its trace costs one still's.

## The call

`render_still {sub_frames: [{pose?, camera?}, ...], ...}`: 1 to 256, evenly
spaced over the shutter, each weighing the same. `pose` is
`set_display_pose`'s occurrences, mates, spins and routes; `camera` is
`set_camera`'s parameters, taken from the camera as it stands. Every
sub-frame gives the same of the two. The answer adds `sub_frames` (the
count) and `poses`, each what `set_display_pose` answers.

Refused before anything moves, naming what is accepted: an empty list or
more than 256, a sub-frame with neither or not the same as the first, an
unknown key, anything `set_display_pose` or `set_camera` refuses (naming the
sub-frame), `routes: solving`, `fit` beside `sub_frames`, poses on a part tab.

## The shape

- `ui::DisplayPose` carries its request and its solved copies, and
  `SetDisplayPose` splits into `PrepareDisplayPose` (checks and solves,
  touches no state) and `ShowDisplayPose`. Every sub-frame is prepared before
  the first is shown, and the pose shown before is shown again after without
  a solve.
- `ui/Shutter.{h,cpp}`: the prepared sub-frames; `Place(i)`; the destructor
  puts the pose and the camera back however the render ends.
- Quick (`app/main.cpp`): the sub-frames go through `render::FrameStream`,
  each averaged down and then into a mean in linear light
  (`render/LinearMean.h`). What the shaders wrote is tone mapped already, so
  the mean is of display light, as the client's.
- Path (`RayTracingRenderer`): `MoveStill` points a still in progress at a
  new scene and camera and keeps the accumulation image, so the mean is of
  scene light, before the tone curve. The outline coverage is averaged too.

## Verified by

`tests/render_blur_smoke.py`, quick and path: a still scene blurred equals
the plain still; a moved block smears along its path and nowhere else; a
moving camera; mates; the document, its revision, undo, dirty flag, pose and
camera unchanged after a render, a refusal and a failure half way; each
refusal. A unit test for the mean and for prepare changing nothing.
`render_pixel_smoke.py` unchanged. The film frame above timed again.
