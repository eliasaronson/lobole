# Import an assembly from another project

## The problem

`import_parts` copies parts. An assembly cannot be copied: its placements,
mates, relations, routes and springs live in a document that names other
documents by id, and those ids, the tab names and the project variables its
parts read all belong to the project it came from. So a scene of several
projects' machines, or a gearbox reused in another machine, has to be built
again by hand.

## The shape of the fix

`import_assembly {path, assembly, prefix?, rows?}`, beside `import_parts` and
on the same code: one reader, one landing, one undo step. File > Import
Assembly from Project... is the same request from a window.

**What comes** is the closure of the document references that start at the
assembly: what it places, the parts its routes and springs write, the parts
its relations read a thread or a profile from, an opening's grommet, the
sources of Derived copies and hole patterns, the assembly a swept volume or an
Opening feature reads. One visitor (`core/DocumentRefs.h`) walks every
document id a part or an assembly stores; the closure, the renumbering and
the undo's "is it still used" all use it, and a source scan in the tests
fails on a new id field the visitor does not know.

With them come the project's own things they read: variables (and what those
read), tables, route types.

**What stays**: drawings, CAM jobs, simulations, requirements, templates,
catalogues. The answer names them by kind; nothing is left silently.

**Names never merge.** If any name brought is taken here -- a tab, a folder,
a variable, a table, a route type of other content -- every name brought gets
one number behind it (` 2`, `_2`), the lowest that frees them all. `prefix`
puts words in front instead, and is refused where it does not free them.
Expressions follow the variables and the tables. Three imports of one file
are three machines. A route type that is here already with the same content
is the one shared thing: it is a stock item's datasheet.

**Ids** are renumbered as `import_parts` does it, so an id this project ever
used never names the import.

**Nothing is rebuilt for a rename.** A feature's key holds the variable names
and document ids it reads, so renaming them would miss the saved geometry.
`Document::RenameInPlace` renames and files the evaluations under the new
keys, when every value reads as it did. A route's saved run is re-keyed the
same way, where it read current before.

**Refused, changing nothing**: a reference to a document the source no longer
has; a document that does not read whole; a name the source leaves unresolved
and this project would resolve; a prefix that is taken; a newer format.

**Off the frame.** The read, the renames and the checks run on a worker (the
`import_project` job) against a snapshot of what this project holds. The
landing on the main thread moves the documents in. If the project's tabs or
variables changed meanwhile, it is refused.

**Undo** is one step on the project's own history: the tabs, variables,
tables, route types and folders go and come back together. It is refused
while a document outside the import still uses one of them, naming it.

## Files

- `src/core/DocumentRefs.{h,cpp}`: the visitor.
- `src/core/Document.{h,cpp}`: `RenameInPlace`, table references.
- `src/ui/ProjectImport.{h,cpp}`: read, land, undo; `ImportParts` moves here.
- `src/ui/ProjectImportJob.{h,cpp}`: the job and the window.
- `src/remote/RemoteProject.cpp`, `results/ProjectResults.h`: the calls.
- `src/ui/VariableActions.cpp`: the undo entry and its refusal.

## Verification

- `tests/test_import_assembly.cpp`: the closure; the same assembly twice;
  collisions of names, variables and tables with other values; relations,
  routes and springs solving to the same numbers; undo and redo; refusals
  changing nothing; saved and opened again without a rebuild.
- `tests/import_assembly_smoke.py`: the call end to end, off the frame, three
  copies posed independently.
- A GUI test of the window.
- The FS car three times in one project: time, longest frame, memory, poses
  by number, and a still.
