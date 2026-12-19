---
name: lobole-design
description: Designing or modelling a product, part or assembly WITH the Loböle app in this repo -- a dogfood generator in generators/<name>/, a car, an engine, a machine, anything that stands for a real object. Use when building or reviewing a model through the app's RPC, SDK or MCP tools, when writing or extending a generator, or when a model needs to look and hang together like the real thing (bought parts, hoses and fittings, brackets, sub-assemblies, mass, load cases, renders).
---

# Designing with Loböle

The rules for a good model are served by the app itself, so an agent outside
this repo reads the same ones. Read them first, then this page's repo
specifics.

## The rules (single source: the served documents)

- `docs/modeling/design-realism.md` -- **designing a real thing**: real shapes
  from datasheets (a primitive only where a sketch would give the identical
  solid), bought parts that show their fit and look, hollow tanks and hoses
  ending ON their fittings, nothing floating, systems as sub-assemblies,
  honest mass, a load case for every direction, and a critical look at
  renders. Over MCP: `help('design-guide')`.
- `docs/inspect/review-checklist.md` -- the pre-delivery list, one RPC per
  box. Over MCP: `help('review-checklist')`.
- The workflow: `WORKFLOW` in `python/lobole/mcp.py`, over MCP
  `help('modeling-workflow')`. Variables first, constrain fully, read every
  `regen` and `digest`, verify by numbers before pictures. A blend's edges
  (a Shell's, a Draft's faces) are selected IN the feature by one query
  with `expected_count`, not looked up first
  (`docs/modeling/README.md#selecting-by-query`).
- `generators/README.md` -- the conventions every generator keeps (refuse
  to save what is unchecked, `check_geometry` verified, `asm.check()`,
  place by mates between named frames, dimensions carry their provenance).

Do not copy those rules here or into a generator's README; fix them at the
source so external users get the fix too.

## In this repo

- **Code in `generators/<name>/`, output in untracked `scratch/<name>/`**
  (or `$LOBOLE_SCRATCH`). Each generator has its own `README.md`, indexed
  in `generators/README.md`. A private dogfood object's generator stays in
  `scratch/`; what it teaches lands in the repo in generic terms.
- **Your own instance, never the human's.** Pick a port with
  `tools/scratch_port.py` (a worktree's `tools/worktree-build.sh` already
  claimed one), start it with
  `systemd-run --user --scope -p MemoryMax=8G tools/headless-preview.sh --start <port>`
  and stop it with `tools/headless-preview.sh --stop <port>`. An instance
  whose entry in `~/.local/state/lobole/instances/` has no `owner` is the
  human's: read from it at most, never mutate or stop it. Give a long-running instance its own
  `XDG_STATE_HOME` so its autosave does not land beside the human's.
- **Research real dimensions first** (datasheets, drawings, photographs),
  each in a named variable whose line says where it came from.
- **State the requirements, check them** (`add_requirement`,
  `check_requirements`); only `pass` is met.
- **Render and LOOK.** `render_sheet` for the whole (through the MCP
  tools, `sheet=True` on the build call returns it as an image),
  `screenshot` close up
  on every system; open the PNGs with Read and compare them with photos of
  the real kind of thing. List what looks wrong before calling it done.
- **Verify by numbers**: `mass_properties`, `contact_report`,
  `check_attachment`, `bom`; a picture never proves a dimension.
- **App defects found while designing** are fixed in the app (with a test),
  not worked around in the generator; follow CLAUDE.md for that work.
- **Commits**: conventional (`feat(<generator>): ...`, `fix: ...`,
  `docs: ...`), staged by explicit path, no Co-Authored-By or other
  trailers, one finished, tested topic per commit. Never push without being
  asked.
