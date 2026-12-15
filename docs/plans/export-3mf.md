# General 3MF export: any part or assembly, in any slicer

## The problem

A part leaves Loböle for a slicer or another tool as STL, which carries no
unit (millimetres by convention), no names, no colours and, for a part of
several bodies, either one fused shell or bodies that cannot be told apart
([exporting STL](../interchange/README.md#exporting-stl-and-brep)). 3MF is
the mesh format slicers and print services read in STL's place: a zip of
XML holding triangle meshes with a stated unit, named objects, their
placements and their colours.

The app already writes 3MF, but only as a print job: a Bambu Studio
project laid out on plates with Bambu's per-object settings
([print jobs](../tolerances/README.md#print-jobs),
`src/core/io/PrintJob3mf.{h,cpp}`). That is the right file for printing on
a Bambu printer and the wrong one for everything else: it needs plates
chosen, it carries one vendor's metadata, and it cannot hold an assembly
as placed. What is missing is the plain one: the part or the assembly as
it is, in the 3MF core specification, that PrusaSlicer, Orca, Bambu,
Cura and a CAD tool all open at the right size with the bodies apart.

## The shape of the fix

1. **One 3MF core writer.** The core-model half of `PrintJob3mf` (the
   model XML, `[Content_Types].xml`, `_rels/.rels`, the zip with its CRC and
   deflate, the deterministic timestamps) moves to `src/core/io/ThreeMf.{h,cpp}`:
   meshes, objects, components with transforms, build items, base
   materials and metadata, with no geometry of its own (the caller meshes
   and places, as the print job's does now). `PrintJob3mf` keeps only what
   is Bambu's (plates, `model_settings.config`, the project config) on top
   of it, and writes the same bytes it did; its tests say so.

2. **`export_3mf {path, body?, deflection_mm?}`**, and File > Export by the
   `.3mf` extension, through one ui helper as STL's are
   (`ui::Export3mf`, beside `ui::ExportPartStl` / `ui::ExportAssemblyStl`).
   - **A part:** one object holding each non-reference body as a component
     of its own (not fused), so a slicer loads one item made of parts it
     can still tell apart and set apart; `body` writes one body. Mesh
     bodies are written as their triangles are.
   - **An assembly:** every visible occurrence at its solved placement (the
     walk `BuildVisualExportItems` takes, never exploded). A part placed
     several times is one mesh object referenced by a component per
     placement with its transform, as 3MF intends, so a car is not written
     3570 times over; a sub-assembly is an object of components, nested as
     the assembly is. Each placement is a build item named as its
     occurrence.
   - **Unit:** `unit="millimeter"` on the model, coordinates in the
     document's frame (Z-up, as 3MF's build volume is).
   - **Colour:** the same colour resolver STEP and glTF use, as core
     `basematerials` (`displaycolor`, sRGB): one per object, and a face
     with an appearance of its own carries its own material index on its
     triangles. The material's name is the base material's name.
   - **Names and metadata:** objects named as bodies and parts, build items
     as occurrences; the model's `Title` and `Application` metadata. No
     vendor metadata.
   - **The mesh:** welded, consistently wound, at `deflection_mm`, defaulted
     as `export_stl` defaults it (the print profile's chord deviation on a
     printed part, 0.1 mm otherwise and on an assembly), so a printed part
     exports at the deviation it prints at. 3MF requires each mesh to be
     closed and manifold: the answer reports per object whether its source
     B-Rep was watertight, as `export_stl` does, and a mesh that is not is
     written and named, not mended.
   - **Refused, nothing written:** a bad path, `body` on an assembly, an
     unknown body, a document with nothing to write, and `deflection`
     (named as `deflection_mm`), as the other exports refuse them.

3. **The answer:** the objects and build items written, the triangle
   count, the deflection used and where it came from, and what was not
   watertight.

Import is not part of this: reading 3MF stays on the roadmap.

## Files

`src/core/io/ThreeMf.{h,cpp}` (new), `src/core/io/PrintJob3mf.{h,cpp}`
(built on it), `src/ui/StlExport.{h,cpp}` or a new `src/ui/ThreeMfExport.{h,cpp}`
(the helper and its walk), `src/ui/AssemblyActions.cpp`
(`BuildVisualExportItems`, shared), the export dialog's extension list,
`src/remote/RemoteProject.cpp` (the RPC and its `MethodDoc` row, typed),
`python/lobole/rpc.py` and `api/rpc-surface.json` (regenerated),
`docs/interchange/README.md` (a section beside STL's),
`docs/roadmap.md` (the entry narrows to import).

## Verification

- **Core tests** (`tests/test_three_mf.cpp`): the model XML of a known
  object against the specification's structure; components and build
  transforms; a base material per object and per face; the zip reads back
  (every entry, its CRC); the print job's archive is byte-identical to
  before the split.
- **Through the real pipeline** (`tests/export_3mf_smoke.py`), reading the
  file back with python's zipfile and xml only:
  - a part of three bodies: three components, each mesh's volume
    (divergence theorem) within the chord tolerance of that body's
    `mass_properties` volume, and closed (every edge used twice);
  - an assembly with a part placed twice and a sub-assembly: one mesh
    object for the repeated part, each placement's mesh centroid where
    `mass_properties` puts that occurrence;
  - a face appearance comes out as its own material on its triangles;
  - the refusals change nothing on disk.
- **A slicer reads it:** when Bambu Studio's CLI is present (as
  `print_job_smoke` finds it), it loads and slices the part's 3MF and the
  object count and size it reports match; PrusaSlicer's CLI the same when
  installed. Skipped with the reason when neither is.
- **The GUI:** File > Export to `.3mf` writes the same file as the RPC
  (a GUI test in the interchange category).
