# Refusal tally, still noise, the camera's lens, tool hints

Four independent items, each landing on its own.

## 1. What callers get refused

A refused RPC is answered and forgotten, so which calls agents get wrong is
lost with their session.

- `src/remote/RefusalLog.{h,cpp}`: `Note(method, diagnostic, message)` logs
  `rpc refused: <method> <kind>` and counts it in
  `<state>/refusals.tsv` (`day method kind count`).
- The kind is the refusal's diagnostic code, or one of a fixed list of words
  its sentence is sorted into; the sentence itself is never kept. A method
  the app does not have is `(unknown)`: the name is the caller's text.
- Lines are appended under a try-lock; a count that finds the file held stays
  in memory for the next one. Past 256 KB the file is folded, then its oldest
  days dropped. No failure reaches the caller.
- Only `main` turns the tally on, never under `--gui-tests`, and
  `LOBOLE_NO_REFUSAL_TALLY=1` (which `tests/smoke_app.py` sets) turns it off.
- `tools/refusals.py` ranks it.
- Verified by `tests/test_refusal_log.cpp` and `tests/refusal_log_smoke.py`.

## 2. A number for a still's noise

"Fewer specks" is an opinion while the still's only output is an 8-bit PNG
that cuts a speck off at white.

- `render_still` (path mode) takes `linear_path`: the same picture in linear
  light, before the tone curve and the outlines, as a 32-bit float PFM.
- `tools/still-noise.py` renders a small scene, a many-sample reference with
  another seed, and reports the error at equal samples and at equal time, over
  the object, over its brightest tenth, and the 99.9th percentile for specks;
  `--binary` twice compares two builds.
- Verified by its own selftest on made-up pictures and by a smoke that checks
  the error falls as the samples rise.

## 3. The camera's lens

`set_camera {fov_deg}`: vertical, 2 to 120 degrees, 30 when nobody asked.

- What scales with the camera's distance to stay one size on screen (handles,
  glyphs, pan, the edge pick's cone, the fit's floors) takes the lens into
  account through `Camera::ViewDistance()`.
- The lens belongs to the camera as it stands: like the rest of it, it is not
  saved. A named view and Reset Camera go back to 30.
- Verified by `test_camera.cpp`, `test_actions`, `headless_smoke`, a GUI test
  and a still.

## 4. Hints on the MCP tools

Each tool says which RPCs it sends; read-only is derived from their
`ReadOnly` flags (`lobole.rpc.READ_ONLY`). `rpc` and `execute_script` reach
anything and claim nothing. `mcp_formats_gate` holds the declaration to the
source and to the running app's `describe`. The listing pays for the hints by
cutting other text.
