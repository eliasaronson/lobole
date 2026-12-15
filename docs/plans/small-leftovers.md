# Small leftovers

Four unrelated gaps, one commit each.

## 1. An RPC that attaches an occurrence

**Problem.** An occurrence rides on another (`Occurrence::attachedTo`,
docs/parts/README.md#attached-and-mated), but only `fit_fastener`,
`fit_retaining_ring`, an opening's grommet and the flexible copy set it.
Nothing attaches one occurrence to another by name, and only the GUI's
context menu detaches one.

**Shape.** `attach_occurrence {occurrence, to: id | null, seat?: {face,
axis}}` in `RemoteAssembly.cpp`, through a new `ui::AttachOccurrence`
(`src/ui/OccurrencePanel.cpp` beside Detach, which then calls it too). The
rider keeps its pose: its offset and rotation are taken in `to`'s frame,
or in the seat's frame through `assembly::SeatRider` when a seat is named.
`to: null` detaches. Refused before anything changes, naming what is
accepted: an unknown occurrence or parent, itself, a parent that rides on
something or a rider that carries riders (attachment is one level), a
fixed rider, a seat that does not resolve. One undo step. The row is typed
and short; the describe caps and the MCP tool list stay where they are.

## 2. Controls for Nearest approach

**Problem.** The Motion window's Nearest approach measures every moving
part against every visible one within a tenth of the assembly's size, five
pairs. `motion_clearance` takes `of`, `against`, `within_mm`, `limit` and
`mode`; the window offers none, and the study's sample count is RPC-only.

**Shape.** Under the button, in `DrawMotionNearest`: an Of and an Against
combo (every moving / every visible part, or one occurrence), a Within
length (blank = derived from the visible bounds, as now), a Pairs count and
an Exact checkbox; `StartMotionClearanceFromPanel` takes them. The study's
Samples becomes an input next to its range (one undo step, the run
dropped, as `set_motion_study` does). A GUI test sets each control and
checks the job's ask.

## 3. fuzz/11's extra bodies

**Problem.** The action matrix reported `body:110` and `body:120` on
fuzz/11 that its baseline lacked. The design is a base, a Cylinder as a
new body on it and a mirror of that cylinder: three bodies. Before the
mirror kept its seed both cylinders were the mirror's (one `created_by`),
and the matrix skips body actions on a shared `created_by`; now each has
its own, so the rows appear. No body is extra.

**Shape.** No app change. A regression test pins the design's bodies:
seed and reflection, each its own `created_by`, three in all.

## 4. The GUI categories a merge runs

**Problem.** `GUI_AREAS` in `tools/merge_plan.py` sends drawing, routing
and simulation code to their own categories only, while each has a
`defaults` test (a creation tool placing with derived defaults or refusing).

**Shape.** Add `defaults` to those rows. `merge_reuse_selftest` checks it
from the tests themselves: for each GUI test file registering a `defaults`
test, the row covering most of its other tests reaches `defaults`.

## Verification

Each item's tests, then on the branch rebased onto main:
`LOBOLE_MALLOC_PERTURB=1 tools/test-fast.sh`, the GUI suite and
`tools/ctest -L pygui -j1`.
