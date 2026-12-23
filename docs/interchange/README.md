# Interchange: import and export

Getting geometry into and out of Loböle. Document storage and the
project format are in [../versioning/README.md](../versioning/README.md).

**One RPC imports every 3D format: `import_step`**, despite its name. It
reads STEP, IGES, STL, OBJ, PLY, glTF and BREP into the active part (or a
STEP or IGES as an assembly), the same as an `Import` feature through `add_feature`; an
STL is [recognised](#recognising-a-faceted-mesh) into true planes,
cylinders, cones, spheres and tori unless `representation` is `facets`. A DXF or
SVG goes into a sketch through `import_sketch`. An unknown method that looks
like an import (`import_stl`, `import_mesh`) is refused naming both
([RPCs](#rpcs)).

| format | import | export |
|---|---|---|
| STEP (`.step`, `.stp`) | names, colours, product structure; a part or a whole assembly; stood up by its [header](#up-axis) | named, coloured products placed per occurrence, nested sub-assemblies, millimetres, `Loböle` as the originating system |
| IGES (`.igs`, `.iges`) | as STEP, and trimmed surfaces [sewn into solids](#iges) | — |
| BREP (`.brep`) | exact | exact; a part's bodies as they are (a compound of several), or one body |
| STL (`.stl`) | [recognised](#recognising-a-faceted-mesh): its planes, cylinders, cones, spheres and tori rebuilt as true faces; or, with `representation: facets`, sewn triangles (a solid when closed, a shell when open) | binary, re-meshed at a chord tolerance; one shape |
| OBJ (`.obj`) | [each object a named, coloured body](#obj), sewn as an STL | visual meshes (below) |
| PLY (`.ply`) | [ASCII or binary](#ply-and-gltf), polygons fanned, a uniform vertex colour kept; any `representation` | visual meshes (below) |
| glTF (`.glb`, `.gltf`) | [the default scene's meshes, placed](#ply-and-gltf), metres read as mm, Y up stood on Z; any `representation` | visual meshes with PBR materials, part or assembly, instanced |
| DXF | into a sketch ([sketching](../sketching/README.md#importing-dxf-and-svg)) | a sheet-metal flat pattern (see [../sheetmetal/README.md](../sheetmetal/README.md)); a drawing sheet ([../drawings/README.md](../drawings/README.md#dxf)) |
| SVG | into a sketch ([sketching](../sketching/README.md#importing-dxf-and-svg)) | drawing sheets (see [../drawings/README.md](../drawings/README.md)) |
| 3MF (`.3mf`) | — (see [OBJ](#obj)) | [a part or an assembly as placed](#exporting-3mf): named objects, components, base-material colours, millimetres; a [print job](../tolerances/README.md#print-jobs) for Bambu Studio |
| PDF | — | drawing sheets |

Native SolidWorks files are not read: their feature tree is undocumented and
their geometry is Parasolid. From SolidWorks, save as STEP AP242 and import
that.

All OpenCASCADE data exchange (the STEP, IGES and OBJ readers, the STEP
writer, the XCAF document) runs under one process-wide lock,
`DataExchangeMutex()` in `src/cad/XcafDocument.h`.

## Importing into a part

An import into a part is an `Import` feature (`ImportFeature` in
`src/core/features/ImportFeature.{h,cpp}`): the file is the
recipe, the document keeps a copy of it, and a regeneration copies the
session's read of it rather than reading it again (both below).

- **STEP** is read through XCAF (`CADKernel::LoadSTEPStructured`): unique
  products with their names and colours, and the instance tree flattened to
  placed leaves. An import of ONE body names it after the feature, which
  takes the file's name when it is made, so renaming the feature renames
  the body, as for every other feature (two halves from one vendor came in
  as one product name twice, and nothing renamed either). Of several, each
  placed leaf becomes a body named after its product (not
  the writer's instance name, `Widget` rather than `Widget:1`), coloured by
  the product's STEP colour unless a material is assigned. Colour is display
  only; it is not a simulation material. The label walk is one
  `ModelFromXcaf` that IGES and OBJ share, and the reader also returns the
  file's header (`ImportedModel::origin`) for the [up axis](#up-axis).
- **IGES**, **OBJ**, **PLY** and **glTF**: see [IGES](#iges), [OBJ](#obj)
  and [PLY and glTF](#ply-and-gltf).
- **STL** is recognised by default: the planes, cylinders, cones,
  spheres and tori its triangles were tessellated from are rebuilt as true faces
  ([recognising a faceted mesh](#recognising-a-faceted-mesh)). With
  `representation: facets`, or when the rebuild fails a check, it becomes
  one planar face per triangle, sewn: a closed mesh arrives as a solid, an
  open one as a shell. OpenCASCADE's reader hands back the
  triangles as a compound of loose faces, so `CADKernel::LoadSTL` sews them
  as an OBJ's are (`SewAt`); unsewn, the volume still read right while a
  cut removed the wrong amount and Delete Face refused every hole. Every
  triangle is a face, so organic meshes are heavy: what that costs, and the
  limit past which an import asks first, are under
  [what a mesh costs](#what-a-mesh-costs).
- **BREP** is read as is; one that holds triangles alone comes in as a mesh body.
- **What is skipped is named.** Points and curves are no body, and neither
  are a STEP's [surfaces beside its solid](#what-the-reader-does-to-a-step);
  the feature's warning names each one ("skipped 1 of 3: \"Datum plane\" (a
  surface, not a solid)"), and when nothing is left the error does. A file of
  nothing but surfaces comes in as open bodies, wherever they lie: they used
  to be told by their volume, which for an open sheet is only a measure of
  where it is.
- **An imported body is checked** where it is made, and what it fails is
  named: [an imported body is checked](#an-imported-body-is-checked).
- **The extension decides the reader**, case-blind; any other is refused,
  naming `.step/.stp, .igs/.iges, .brep, .stl, .obj, .ply, .glb/.gltf`
  (`interchange::kImportExtensions`, `src/core/io/ImportFormats.h`, the one
  list the refusals, the file dialog and the in-app browser read).
- **Centring.** By default the combined bounding box is centred on the
  origin, keeping the shapes' relative placement. `keep_origin` keeps the
  file's own coordinates, which is what an import whose coordinates mean
  something needs (a neighbour part, a fixture, a re-import of our own
  export). `add_feature` reports the shift it applied as `recentred_by`.
  After it, the import's own `placement` and `scale` put it where it
  belongs ([placing an import](#placing-an-import)).
- **Units.** STEP and IGES declare their own unit (OpenCASCADE converts to
  mm), and glTF is metres by its specification (read as mm). STL, OBJ, PLY
  and BREP carry none, so the feature's `units` (`mm` default, `cm`, `m`,
  `in`) scales the shape once as it is read; it is refused on a STEP, IGES
  or glTF and an unknown string is refused. An STL, OBJ, PLY or BREP that
  comes out under 1 mm across gets a warning naming the fix.
- **Every placed shape comes in**, however many the file has: there is no
  count past which they are dropped ([how many shapes](#how-many-shapes)).
- **Face names** carry the body ordinal (`<id>/b<N>/…`), because every body
  of one import shares its producing feature.
- **The chain hash keys on the file's bytes**, not its path
  (`ImportFeature::ContentHash`, cached by path + size + mtime), so moving a
  staged file into the project on save does not invalidate anything built on
  it. A glTF's buffer files are hashed with it ([PLY and glTF](#ply-and-gltf)).
- **Editing an import.** An import has no history to edit, so it is changed
  by the direct edits after it: Delete, Offset, Move and Replace Face
  ([modeling](../modeling/README.md#direct-edit)) — a hole moved or filled,
  a cosmetic round removed, a wall made thicker — and by ordinary features
  on top (a cut, a pad, a Hole). Its face names are indices into the file,
  so each direct edit keeps the fingerprint of the face it was given, and a
  changed file read again that puts another face under the name fails the
  edit naming both, rather than editing the wrong face. A sketch's
  projection of an import's face or edge keeps the same kind of print: a
  renumbered element is followed to its new name, and one the file no
  longer holds (a hole the new file moved) fails the sketch naming every
  such reference
  ([projecting an imported part](../sketching/README.md#projecting-an-imported-part)).
  Our own `export_step` of an edited import numbers its faces afresh.
  What a downloaded part takes is in [editing a downloaded part](#editing-a-downloaded-part).
- **One parse per import.** When the caller already parsed the file (the GUI
  worker does, to decide part vs assembly), the model is handed to the
  feature (`SeedGeometry`) and consumed by its first regeneration. It is not
  serialized and not sticky; the worker also files it in the session's read
  cache (below), so later regenerations copy it.
- **Open shells, one body each.** A surfaces-only product (a STEP's
  `SHELL_BASED_SURFACE_MODEL`, an IGES that did not sew) comes in as ONE
  body of open shells: Öhlins' damper, 47 shells, its body and its shaft
  together. `split_shells: true` (v267, on the feature: `modify_feature` after
  `import_step`, or `add_feature`) makes each open shell, loose face and solid of such a
  product a body of its own, named after the product (or the feature) and
  numbered, and the warning says how many. Default off: one body a product.
  An open body has no volume, so `mass_properties` refuses it, naming it
  ([mass properties](../inspect/README.md#mass-properties)), and a section
  through it has extents but no area
  ([a section of open surfaces](../inspect/README.md#a-section-of-open-surfaces)).

### A regeneration does not read the file again

Every read an Import makes -- its own, or the import job's worker's -- is
filed in the session's read cache (`ImportFeature::RememberRead`, keyed by
`ReadCacheKey`: the file's content hash and the read options), and every
regeneration that reaches the Import copies the model from there
(`CADShape::DetachedUnlocated`: the cache's topology is never handed out,
since a boolean writes p-curves onto its arguments). A surfaces-only STEP
that heals for three minutes was read again, on the main thread, by every
edit before the import: a `delete_feature` stalled the frame 181 s. The
cache holds about a gigabyte of models, least recently used out. A file
that changed (its size or mtime, then its bytes) is a new key and is read
again.

A read the cache does not hold is a [heavy
feature](../ui/long-operations.md#heavy-features)'s build: `BuildCostS`
costs it at 0.5 s a megabyte (0.05 for a BREP, 0.02 for a mesh body), so a cold read of a big
file -- after a restart, a changed file, an open whose baked geometry did
not match -- runs on a `feature` job, and a cached or seeded one is a
copy, inline. `[import]`: `A regeneration copies the import's read...`,
`A cold read of a big import builds off the frame...`.

### The file is kept in the document

An Import names a file anywhere on disk, and a file moves: the car's rims
named a STEP in a worktree deleted since, and the part opened with no
bodies, its baked geometry not used because the hash of a missing file
differs. So the document keeps a copy of the bytes: `ui::StoreImportFiles`,
run when the import lands and before every project save, puts each Import's
file into the part's asset store as `import-<content hash>.<ext>` and names
it on the feature (`stored`, v267), again whenever the file changed. With
the file gone, `ContentHash` answers the hash the copy's name carries --
the chain, and with it the baked geometry, are unchanged -- and `Execute`
builds from the copy (written to a temporary file for the reader, which
takes a path), warning that the file is gone; `path` stays as where it
came from. A file there that changed is read instead, and the next save
stores it. A glTF that reads buffer files beside it is not copied. The
copy is the file's size again in the project, and `stored` is out of the
chain hash. `[import]` `The document's copy builds the import when its file
is gone`; `tests/import_store_smoke.py` deletes the file and reopens.

### An imported body is checked

A file another program wrote can hold a solid that is open (a face left out
of its shell), crosses itself, or faces inward, and every feature after the
import inherits it. Each solid an Import brings in is checked once, where it
is made (`interchange::CheckImportedSolid`, `src/core/io/ImportCheck.cpp`):
`check_geometry`'s test (`Measure::CheckGeometry`: BRepCheck, free edges, a
cavity reaching outside) and a positive volume. A solid that fails still
comes in, since the geometry is what the user wanted, and the feature's
warning names it and why, as a skipped surface is named:
"body \"Housing\" came in open: 3 free edges", "came in invalid:
self-intersecting wire", "came in inside out (its volume is negative)".
The GUI's import job checks on its worker, beside the volume it already
measures there, so the frame does not wait on BRepCheck; an `import_step`
checks in the feature. A solid of more than 20,000 faces
(`kImportCheckFaceLimit`) is not checked, and the warning says so with its
count, rather than passing it unseen. In the GUI the warning is also said
where the user is looking: the viewport's import note, in the warning
colour, "Imported with a warning: body \"Part 1\" came in open: 4 free
edges" (`ImportAsFeature`), beside the warning glyph on the import's row
(`import/an_open_solid_says_so`, through the import job with
`box-open.step`).

### How many shapes

An Import makes a body of every shape the file places, with no cap. It used
to keep the first 500 (20 before that) and say so only in the log, so the
Formula Student car's STEP (4096 placed shapes, 557 products, 158 MB)
came into a part as 500 bodies with a clean `regen`. The cap saved nothing
of the import: by the time it was applied every shape had already been
read, placed, measured and checked, so all it did was drop bodies. Measured
on that car (one headless instance, a loaded 22-core machine): 89 s for
`import_step` into a part against 56 s for the first 500, 6 s of it on the
main thread taking the bodies' tight boxes to fit the camera; 1.3 GB peak;
17 s to save, 20 to 23 s to open, 35 s for the first picture (every body
tessellated) and 0.6 s a picture after it. `Every shape a STEP places comes
in, past 500 of them` (`tests/test_import_store.cpp`) imports 512 placed
cubes.

### What the reader does to a STEP

After OpenCASCADE has made a file's shapes, and its own repair has run
([below](#what-a-step-read-costs)), the reader does this to them
(`src/cad/StepRead.{h,cpp}`):

- **A line from far away starts at its edge** (`NearLineOrigins`). A system
  may write a cone's or a round's generator from its far end, 2500 km out
  (`nist_stc_07_asme1_ap242-e3`), so the edge runs from t = -2499830.7 to
  -2499828.4. A point of it is then a sum of numbers that large, and comes
  out up to 1.3e-7 mm elsewhere when the same line is evaluated another
  way, which is the edge's own tolerance: the body was valid in the pose it
  was read in and "unorientable" in every other, the import's own placement
  included. Such an edge gets a line from its own start, its p-curves
  counted from there too. The geometry and the tolerances stay the file's.
- **What is beside the parts is set aside** (`SetAsideLooseGeometry`,
  `ImportedInstance::setAside`), by what it is. Points and curves always
  are. A surface is when the file places a solid as well: a system writes
  its construction planes and extracted faces beside the solid they were
  made for (AP242's supplemental geometry; `nist_ftc_09` and `nist_ftc_10`),
  as further shapes of the same product or as products next to it, and as a
  body it made `mass_properties` refuse the part. A surface is a part, and
  comes in open, when an assembly places it as a named component (a damper
  that is only skins), when it is a named body of a part that has several,
  and when the file holds no solid. `split_shells` brings the others in too.
  An IGES's surfaces are its parts, so there only points and curves are set
  aside. Both imports read this: neither makes a part of what is set aside,
  both name it, and it does not count as a placement when an import chooses
  between a part and an assembly.
- **A tessellated solid is a mesh body** (`MeshBodiesOfTessellation`).
  AP242 can give a solid or a shell as triangles alone
  (`nist_ftc_08_asme1_ap242-e1-tg`), which OpenCASCADE reads as faces with a
  triangulation and no surface. Its triangles become a
  [mesh body](#mesh-bodies), welded across its faces and turned the right
  way out when they close on a negative volume, and the warning says so. A
  product that holds exact solids as well is one part of both, placed
  together. An assembly import writes such a part's `.brep` as the triangles
  alone, and an Import reads a `.brep` like that (`export_brep` of a mesh
  body writes one) as the mesh body it was.

### What a STEP read costs

A STEP read is three steps: parsing the file, transferring its entities
into shapes, and OpenCASCADE's read-time repair (`ShapeProcess`, which for
STEP is `ShapeFix_Shape` on every shape the transfer makes). The repair is
most of it, and it runs on every file. Running it only on files whose raw
shapes fail a validity check was measured, and it does not pay: the raw
shapes of nearly every real file fail the check, so the check would be
added to the repair rather than replace it.

CPU seconds (a loaded machine), each file read through `STEPCAFControl_Reader`
as `LoadSTEPStructured` reads it, and again with the repair switched off
(`SetShapeProcessFlags` with no operations); the check is
`BRepCheck_Analyzer` on each raw product:

| file | size | products (raw invalid) | parse | transfer, no repair | repair | check of the raw shapes |
|---|---|---|---|---|---|---|
| an ESP32 module (KiCad's library) | 4.3 MB | 1 (1) | 0.41 | 0.19 | 2.31 | 0.86 |
| a stacked USB 3 connector | 4.6 MB | 12 (12) | 0.53 | 0.18 | 1.95 | 0.83 |
| the FS car's AMK motor | 3.8 MB | 14 (13) | 0.31 | 0.32 | 1.03 | 0.38 |
| Öhlins' damper (surfaces only) | 9.2 MB | 1 (1) | 0.71 | 0.22 | 464 (patched: 5.3, [below](#a-p-curve-past-a-faces-boundary)) | 0.29 |
| a Keizer rim half | 117 KB | 1 (1) | 0.009 | 0.004 | 0.049 | 0.008 |
| `plate_100_holes.step` | 160 KB | 1 (1) | 0.02 | 0.01 | 0.11 | 0.15 |
| the bike, our own export | 10.7 MB | 26 (22) | 0.70 | 0.57 | 1.87 | 1.28 |
| the quadcopter, our own export | 2.7 MB | 34 (6) | 0.30 | 0.21 | 0.52 | 0.24 |

Of 40 files (these, the import fixtures, the kernel cases' STEPs, other
vendor and dogfood files), 82 of 133 products fail on their raw shapes, and
every file that passes whole is under 35 KB, where the repair costs a few
milliseconds. On the module the gate would make the read 3.8 s instead of
2.9. Nor is there a cheaper check to swap in: without its geometric
controls it costs three quarters or more as much and fails the same
products, and checking solid by solid costs what the whole does.

The failures are not damage. They are what the transfer leaves for the
repair on any file: the p-curves a writer left out (`NoCurveOnSurface`,
2,627 of them on the damper), wires not yet ordered or oriented
(`SelfIntersectingWire`, `UnorientableShape`: a raw plate with holes
measures 1.77e6 mm³ against its 71,588), shells not closed, the seam edges
of periodic faces (a rim half's 80 edges become 159). A pass does not mean
the repair would change nothing either: one of the motor's products, two
faces, passes with no edges at all and is repaired to four.

#### A p-curve past a face's boundary

The damper's repair was those missing p-curves, and nearly all of it one
face: timed face by face, 399 of the 407 s that
`ShapeFix_Edge::FixAddPCurve` spent went to the flank of its thread, a
ruled B-spline of 2 x 607 knots (degree 1 x 2) with 112 edges. The repair
projects an edge point by point, each from the last
(`ShapeAnalysis_Surface::NextValueOfUV`, a Newton iteration), and falls
back to a global search (`ValueOfUV`: `Extrema_GenExtPS` over a 44 x 1213
grid, rebuilding the B-spline's cache in nearly every cell, then the
boundary isos) only when that Newton fails. The flank's edges along its
boundary lie 1e-5 to 3e-4 mm past it, so the nearest point of each of their
points is on the boundary, and the Newton gave up as soon as an iterate
left the parameter range: every point paid a global search, 291 for one
53 mm edge, 3.7 s.

The kernel carries `nix/patches/occt-pcurve-bounded-newton.patch`
(nix/patches/upstream/pcurve-bounded-newton.md): where the free Newton
fails, the same Newton held inside the range runs first, a coordinate
that would leave it staying on the bound while the descent points
outward, and its answer is taken under the free Newton's rule. The global
search still answers what it does not. CPU seconds of the read's transfer
and repair on a loaded machine, stock kernel and patched:

| file | stock | patched |
|---|---|---|
| Öhlins' damper, 200 mm, extended | 415 | 5.3 |
| Öhlins' damper, 200 mm, compressed | 413 | 4.8 |
| Öhlins' damper, 267 mm, extended | 608 | 7.9 |
| Öhlins' damper, 267 mm, compressed | 552 | 7.1 |
| the FS car's AMK motor | 0.99 | 0.85 |
| a Keizer rim half (inner, outer) | 0.03, 0.03 | 0.03, 0.03 |
| the bike, our own export | 1.23 | 1.23 |
| the quadcopter, our own export | 0.27 | 0.27 |
| `plate_100_holes.step` | 0.06 | 0.06 |

The import fixtures and the kernel cases' STEPs read in milliseconds
either way. The ESP32 module and the USB connector of the table above were
not on the machine for this comparison.

The repaired shapes are the stock kernel's, compared face by face and edge
by edge on these, the import fixtures and the kernel cases' STEPs (35
files): the same faces, edges, volume and validity, and
the same p-curve deviations, except where the bounded Newton answered. On
a damper at most four of its 6,240 p-curves move, by at most 5e-6 mm,
2 to 4 faces' areas by at most 1.2e-5 of themselves, and 109 to 147 edge
tolerances by up to 7 %; on the motor two p-curves come 1e-6 mm closer.
The cut and section are the same
(`BRepAlgoAPI_Cut` of each solid by a half-space, `BRepAlgoAPI_Section`
by a plane). CI's stock kernel does not carry the patch: there the read
is as slow as it was, and gives the same shapes. A test holds it
(`test_occ_patches.cpp`, a thread flank of 300 spans written in the test
whose edges bow 2e-4 mm past it: 10 s unpatched, 0.1 s patched).

A section of the repaired damper by one plane through its thread, once 609
CPU-s in that same global search and in polylines of 10,001 points, is 34
to 40 ([sections](../performance/README.md#sections)). Fixing a file's
products side by side for a read of many products is what is left
([roadmap](../roadmap.md#5-interchange)).

## Editing a downloaded part

What the imported-edits round (a Voron grill from STL, the SO-101 wrist
bracket and an STS3215 servo from STEP) found the import takes, through the
same RPCs an MCP client has:

- **A recognised STL is edited as the part it was exported from.** Its
  holes are cylinders with a radius and an axis, its flats one face each, so
  measure, mates, projection and the direct edits take them as they would a
  STEP's ([recognising a faceted mesh](#recognising-a-faceted-mesh)).
- **A mesh kept as facets takes direct edits after a Refine.** Each
  triangle is a face, so the face a hole sits in is a fan of triangles with no inner loop,
  and `grow_faces` refuses ("no loop of edges in a host face bounds them").
  `Refine` merges the coplanar ones (the grill: 5642 faces to 2937), after
  which `grow_faces` takes a faceted hole whole (229 faces each) and Delete
  Face fills it. It is slow -- four filled holes, 916 faces, 15 s of
  Defeaturing -- so it builds off the frame as a `feature` job, once per
  `add_feature`, and again (as a job) on an open that has no baked
  geometry ([heavy features](../ui/long-operations.md#heavy-features)). A
  faceted hole has
  no radius: `query_geometry`'s `radius`, a measured diameter and a Hole
  centred on a projected edge all need a true circle, so its size and centre
  are the caller's circle fit to the wall faces' centroids. New holes cut
  into a mesh are true cylinders.
- **A STEP takes direct edits where its faces are analytic.** An Autodesk
  export blends its flats into B-spline transitions; every Delete, Offset or
  Replace Face that would extend one is refused naming it, and on the SO-101
  bracket a tab, the end face and an outer wall each led to one more
  freeform face however many were added (an Offset of a wall's whole tangent
  chain reached 61 faces). A Delete Face of a fillet whose corner blends are
  analytic (the end's x-edge fillet and its two sphere corners) works. A cut
  through the region is what removes it: the bracket's 4.2 mm past the servo
  horn went with one Extrude cut on a datum plane.
- **Placing it.** An import is centred on its box or kept where the file put
  it (`keep_origin`), turned by `up_axis` and `turn_deg`, then moved,
  turned and scaled by its own `placement` and `scale`
  ([placing an import](#placing-an-import)). A print plate is a second
  part holding a `Derived` of it with a `placement` (and `reference:
  false`, or it is a ghost `check_print` will not print).
- **Measuring it.** `measure` with `distance_kind: centres` gives a
  cylinder face's centre, which is how a hole pattern or a horn axis is
  located: the face's own row gives its axis direction and radius, not
  where the axis is. A multi-body import's faces (`<id>/b<k>/…`) all
  measure; only the first body's did before.

## Up axis

Our world is Z-up ([conventions](../conventions.md#world-axes)); SolidWorks,
among others, writes Y up, so its parts arrived lying on their backs. An
`Import` carries `up_axis`, which axis OF THE FILE is up, and `turn_deg`, a
turn about world Z after it (`src/core/io/ImportUpAxis.{h,cpp}`):

| `up_axis` | turn applied |
|---|---|
| `auto` (default) | decided from the file's header, below |
| `none` | the file as it is |
| `+y` | +90° about X (SolidWorks' front, +Z, lands on our front, −Y) |
| `-y` | −90° about X |
| `+x` | −90° about Y |
| `-x` | +90° about Y |
| `-z` | 180° about X |

Any other string is refused, naming the seven (`UpAxisFromString`).

**`auto` says how it knows.** `interchange::DecideUpAxis` reads the header
the reader returned: STEP's `FILE_NAME` originating_system and
preprocessor_version and its `FILE_DESCRIPTION`, IGES's global-section
native system ID and preprocessor version. SolidWorks named in any of them
(case-blind) is `+y`; Loböle is `none`; any other writer is `none`, *because
it is not one known to write Y up*. A row of that table is added only with a
real file's header in its test (`tests/fixtures/import/make_fixtures.py`
copies them). STL, BREP, OBJ and PLY have no header naming their writer:
`auto` is `none`, and says so (for an OBJ, that one is usually Y up). glTF
is Y up by its specification, so `auto` is `+y` for every glTF, whoever
wrote it (our own export turns Z up to it); its `asset.generator` is still
named as the `system`. Our own STEP export writes
`Loböle <version>` as its originating system, so a round trip says why it
stayed `none`.

**Applied as a placement.** `Execute` turns every placed shape about the
FILE origin before the centring, so `keep_origin` keeps the file's
coordinates, turned. The turn changes no topology: face names are the same,
and a sketch on an imported face follows an axis change. What was decided is
derived state beside the shift (`ImportFeature::UpApplied()`).

**The reply says what was applied.** `import_step` and `add_feature` of an
Import return `up_axis: {requested, applied, turn_deg, because, system}`,
e.g. `because: "FILE_NAME originating_system 'SolidWorks 2024': SolidWorks
writes Y up"`.

**In the GUI** the Import's feature editor shows the axis, the turn and the
reason under them; a change is one undoable modify, like the units. An
import that `auto` turned says so in a viewport pill (`AppState::importNote`).

**Saved files.** `up_axis` and `turn_deg` are written when they are not the
defaults (v190, [format](../versioning/format.md#pending-changes)). An
Import saved before them loads as `none` (`MigratedFeatureJson`), so no
saved part moves.

## Placing an import

A scan arrives tilted, off-centre and, from photogrammetry, at an arbitrary
scale. An `Import` carries a placement of its own (`src/core/ImportPlacement.h`):

- **The turn three ways.** `rotate_deg` (Euler angles), or
  `rotate_axis` [x, y, z] with `rotate_angle_deg` (a right-hand turn about
  that axis), or `x_axis` and `z_axis` [x, y, z] -- where the file's X and
  Z axes go, the frame a `Frame` feature or a joint states; perpendicular
  within about 0.1 degree, squared about Z. One form at a time; the other
  two are read into `rotate_deg`, which is what is saved
  (`importplace::ReadPlacement`; `[import]` `A placement turns by an axis
  and an angle, or onto a frame`). A suspension pickup's rotation matrix
  had been turned into "X then Y then Z" by hand.
- **`placement` {`translate_mm`, `rotate_deg`} and `scale`.** Applied after
  the up axis and the centring: the import is scaled about the part origin
  by `scale` (a factor greater than 0; a mirror is not a placement), turned
  about the world X, then Y, then Z axes by `rotate_deg`, then moved by
  `translate_mm`. All zero and 1 is the import as it stood before. It is a
  placement, so it changes no topology: a B-Rep keeps its face names, a
  mesh body its triangles and their winding (moved in place), and a
  recognised mesh's report moves with it. Written only when not the
  defaults (v213, [format](../versioning/format.md#pending-changes)); a
  key the placement does not take, a vector that is not three finite
  numbers or a scale of 0 or less is refused. `import_step` takes both
  (not with `as_assembly`, whose parts are placed as occurrences), and the
  reply of `import_step` and `add_feature` echoes them. Each number, and
  the `turn_deg`, takes an expression of the variables in the feature JSON
  (`translate_mm_expr` and `rotate_deg_expr` as `[x, y, z]` texts inside
  `placement`, `scale_expr`, `turn_deg_expr`; v224,
  [numbers that are expressions](../variables/README.md#numbers-that-are-expressions)),
  set through `modify_feature`.
- **`align_import {feature_id, mode, …}`** (`src/core/ImportAlign.{h,cpp}`,
  the RPC in `RemoteModeling.cpp`) writes the placement from what the import
  is, as one undo step, and echoes its inputs. The points are where the
  bodies stand now, and the alignment composes onto the placement the
  import already has. It writes the placement WHOLE, so a placement bound
  to the variables comes out of an alignment unbound -- the composed turn
  is no longer what any one text said; the Align tool does the same, and
  puts the texts back when it is cancelled. The modes (a sixth is
  [best_fit](#laying-a-scan-onto-a-body), onto another body):
  - `floor` {`point_mm`, `tolerance_mm`?}: the plane of the flat grown from
    the triangle under the point (`mesh::GrowPlane`, `src/core/mesh/Align.h`:
    the region `fit_primitive` grows for a plane, fitted robustly so a stray
    lump the region took in does not tilt it --
    [fitting a primitive to a mesh](../modeling/README.md#fitting-a-primitive-to-a-mesh)),
    laid on z = 0 facing down. The tolerance defaults to a five-hundredth of
    the import's bounding diagonal, never under four quanta of the file's
    precision. On an open scan, a point on a triangle at the rim of the hole
    where the table was fits that rim instead (`fitted: boundary_loop`): the
    rim is the floor; a rim's plane is least squares, since a rim is
    ragged by about an edge length all the way round and has no band of
    inliers for a robust fit to find. A point farther than a fiftieth of the diagonal from
    every surface is refused.
  - `three_points` {`points_mm` [3]}: the plane through them, laid on z = 0;
    three in a line are refused.
  - `principal`: the surface's principal axes (the area-weighted
    covariance of the triangles, which an open scan has as a closed one
    does) onto the world's: the widest spread along X, the least along Z,
    each keeping the sense nearest the world axis it lands on. Two spreads
    within 1% of each other leave those axes to the noise, and the reply's
    `note` says so.
  - `scale` {`points_mm` [2], `distance_mm`}: the factor that makes the two
    points stand `distance_mm` apart, applied about the origin, so a floor
    already on z = 0 stays there (floor first, then scale).

  The plane modes put the bodies on the side of the plane that holds their
  surface centroid (above the floor) and centre them over the origin in x
  and y; `principal` centres them. Any other mode is refused, naming the
  five, and a parameter that belongs to another mode (`distance_mm` on a
  floor) is refused naming whose it is. The reply: the inputs,
  `placement`, `scale`, and `fit` -- floor {`fitted`: region |
  boundary_loop, `body`, `triangles` and `area_mm2` or `loop_vertices`,
  `rms_mm`, `max_mm`, `tolerance_mm`, `normal`}, three_points {`normal`},
  principal {`spread_mm`, `note`?}, scale {`measured_mm`, `factor`} -- with
  `regen` and `digest`. The points work on a B-Rep import too: its bodies
  are tessellated at a deflection derived from their size, as a mesh
  Boolean's operand is.
- **A placement edit does not read the file again.** The last mesh-only
  model an import read is kept, keyed by the file's bytes and the read
  options (`ImportFeature::Execute`), so moving a 2M-triangle scan
  regenerates in the time its triangles take to move. A B-Rep product is
  never handed out twice (a later boolean writes onto its edges), and only
  one model is kept.
- **In the GUI** the Import's editor shows Move, Turn and Scale, each an
  undoable modify, and *Align...*, which opens the **Align tool**
  (`src/ui/AlignTool.{h,cpp}`; the toolbar's *Align an import* opens it on
  the selected import, else the newest): the five modes, each point picked
  on the import in the viewport (`kAlignToolSlot`, a point session: the
  pick's hit point, `SlotPickState::hitPoint`). It previews as soon as the
  mode has its points (principal at once; scale once the true distance
  differs from the measured one, which seeds it) by writing the placement
  with no undo entry, and always from where the import stood, so a second
  pick never compounds. Accept is one undo step; Cancel, Escape, the undo
  chord, a new preview and a tab switch put it back. What it fitted shows
  under the points, and a failure in red with Accept disabled. *Best fit*
  picks the body to go onto (*Onto*, a click on any face of it) and runs
  the fit as an `align` job, its progress bar and Cancel in the window
  (`DrawJobProgress`) while the frame keeps drawing; it previews when it
  lands, and a cancel leaves the import where it stood.

## Laying a scan onto a body

`align_import {feature_id, mode: "best_fit", onto, pairs_mm?, region?}`
moves an Import's placement so its triangles lie on the body `onto` made
(its feature_id): a B-Rep by its tessellation (at the deflection a mesh
Boolean's operand takes, `chord_mm` in the reply), or another mesh body --
an earlier scan. The import's own body is refused, and so is a feature
that made no body. The fit is `importalign::BestFit`
(`src/core/ImportAlign.{h,cpp}`) over `src/core/mesh/Register.{h,cpp}`:

- **Rigid only.** It never fits a scale: a scale error is something to see,
  and `mean_mm` shows it. `scale` is no parameter of `align_import` (refused
  as unknown, naming what it takes); the placement's own scale is kept as
  it was, and mode `scale` sets one from a known distance.
- **Matched to the surface facing its way.** Each sample of the scan is a
  point and its normal -- its triangle's, or on a sliver (whose own normal
  points anywhere: a scan's mesher leaves many) its corners' vertex normals
  blended; blended everywhere, a coarse CAD mesh's normals lean across its
  sharp edges past the angle a match allows -- matched to the nearest triangle of the body
  whose normal is within 72° of it (`mesh::FacingSurface`,
  `src/core/mesh/Facing.h`; `mesh::Bvh::ClosestPoint` takes a filter).
  Within half a thin wall's thickness the nearest surface is the far side,
  which faces the other way.
- **Starts.** The placement as it stands, and the 24 attitudes that lay the
  scan's principal axes on the body's -- each also turned 45° about each of
  the body's axes, since where two of a partial scan's spreads are alike its
  frame stands at any angle between them -- each placed with its centroid on
  the body's and with each of the eight corners of its box (in the body's
  frame) on the body's same corner, because a scan of part of an object
  still reaches some of its extremes: 865 starts. A scan of half a bracket
  ranks its axes nothing like the whole, and from the centroid alone it
  settled on the upright, which is a plate of the same size.
- **Screened, run, refined** (`mesh::Search`). Every start runs three
  passes on 150 samples, matched within a quarter of the cap; the best 12
  that stand apart (10° or a twentieth of the part) run until they settle
  on 1500 samples; the winner is refined on 12000. While the poses are far
  off they match onto a stand-in of a dense body: 20000 small triangles in
  its tangent planes (`mesh::Surfels`), so a search costs what 20000
  triangles cost whatever the body has; the refinement matches the body
  itself.
- **Each pass** is point-to-plane ICP, solved about the kept pairs'
  centroid with the pose in doubles (a small point-to-point term holds the
  motions a flat region leaves free). Pairs past three times the median
  distance are left out of the step, never under a fiftieth of the cap: near
  the answer the median is the noise, and three times it trimmed away the
  pairs on a plate's edges that hold its slide in its own plane. A pass
  searches within six times the last median (never under a twentieth of
  the cap); the scoring pass within the cap.
- **The winner** is the pose with the lowest *capped mean distance over
  every sample* -- a sample with no surface facing its way within the cap
  (a tenth of the body's diagonal, never under ten times the noise) counts
  the cap -- never over the pairs a step kept, which lets a pose slide off
  the part and look better.
- `pairs_mm: [[on the import, on the body] x 3]` give the one start instead
  of the search, the two triangles laid frame on frame (refused, before
  any job, when either three are in a line); picked pairs whose sides
  differ by more than 5% between the two say so in the `note` (rigid: a
  wrong scale stays). `region: {feature_id, point_mm, radius_mm}` limits the
  fit to a patch: the scan's surface within the radius as it stands now,
  and, with `feature_id` the body's, the body's within a quarter more. A
  patch has no shape to find the part by, so it is laid from where it
  stands (or from its pairs); a region with no surface within it is refused
  before any job. A patch must fix every motion: one clear of a part's
  sides leaves it free to slide along them.
- **The reply** adds `fit` {`onto`, `rotate_deg` and `translate_mm` (the
  motion applied, as `align_import` composes it onto the placement),
  `moved_mm` (the farthest any vertex moved), `mean_mm` and `p95_mm` (the
  samples' distances after; the mean over those matched), `within_mm`
  (the scan's noise, `mesh::ScanTolerance`, never under the body's chord
  nor a ten-thousandth of its diagonal -- an exact copy's noise is its
  file's precision, finer than a fit settles to)
  and `within` (the share inside it), `unmatched`, `samples`, `starts`,
  `winner` (placement | principal | pairs), `score_mm`, `runner_up`?
  {`score_mm`, `turn_deg`, `move_mm`}, `note`?, `ambiguous`?,
  `pairs_scale_differ`?, `chord_mm`?}. `runner_up` is
  the best kept start that ended at another attitude or a tenth of the part
  away. When it scores within the noise (or half the winner's score) of the
  winner, `ambiguous` is true and `note` says the shape barely tells them
  apart and that three `pairs_mm` say which: a box is its own half turn about each of its axes,
  and is laid in one of the four, its runner-up scoring what the winner
  does; a turned part is told round its axis only by what is not turned
  (the post's lump: 44° away at 0.048 mm against 0.037). Against a winner
  of a few hundredths, a bracket's closest other attitude scored about
  3.7 mm, a near-cube with one blind hole 0.38 mm and a thin plate on its
  back 0.19 mm (`tests/test_mesh_register.cpp` prints each).
- **One undo step**, as every mode. It runs as an **`align` job**: the
  handler reads and refuses every input and gathers the triangles on the
  frame (a B-Rep tessellated on a copy), the fit runs on the worker with
  its progress and a cancel between passes, and the request is answered
  when it lands (`ParkModelingRequest`, [requests that
  wait](../architecture.md#requests-that-wait)); a `batch` runs it in
  place. Cancelled, it is refused and changes nothing; so is one whose
  part was edited at all while it ran -- the import moved or removed, the
  body it lays onto changed -- or whose tab was left: it fits the triangles
  gathered when it was asked
  ([a landing that was overtaken](../ui/long-operations.md#a-landing-that-was-overtaken)).
- **In the Align tool**, Best fit runs as soon as the body is picked, from
  the import where it stands, and its result reads in the document's unit,
  three figures, with a floor ("under 0.001 mm"), wrapped only at spaces.
  Its optional **Pairs** are three rows, each a point on the import and
  where it goes on the body, picked with the slot picker the other modes
  use (each row picks again, and its `x` clears it; a pick arms the next,
  and arming one puts the import back where it stood, since laid on the
  body the two surfaces cannot be told apart by a click). With all three
  the fit starts from them alone; with some, it waits for the rest. Where
  the shape barely tells two attitudes apart the tool says to pick three
  Pairs, rather than the RPC's `pairs_mm`; three in a line show the core's
  refusal in the window. `align/best_fit_pairs_name_the_attitude` lays a
  box, its own half turn, on the attitude the picked pairs name.
- **It costs** about 3 CPU s for a 30k-triangle scan onto a 340k-triangle
  body, most of it the screen, and 1.2 to 1.6 CPU s for a 500k-triangle scan
  onto the same body (fewer passes: the denser scan settles sooner); the
  `[slow]` budget is 4 CPU s.

A datum's seed is a world point ([datums on a
scan](../modeling/README.md#datums-on-a-scan)), so a re-scan laid by a best
fit onto the scan it replaces -- kept as a second import, or onto the model
made from it -- keeps its datums: they refit where they were, their seeds
untouched.

## Photos to a reference mesh

A real object photographed with a phone on a printed sheet of tags comes in
as a mesh at true size: `lobole-photo sheet` writes the sheet, `lobole-photo
carve` (from an agent, `lobole.photo.carve` in `execute_script`) turns four or five photos of one
resting position into an STL, which is imported like any other mesh. It is
the Python package's `photo` extra, not the app's. The mesh is a visual
hull: never smaller than the object in soft light, 1 to 3 mm larger across,
its top not the object's, hollows filled. [photos.md](photos.md) is how to
take the photos, what the reply says, how it works and what it measured.

## Organic shapes from a mesh modeller

A grip, a handle or a figure is cheaper modelled in a mesh modeller and
imported than built from sketches. [sculta.md](sculta.md) is the recipe for
one, Sculta (a separate project; files cross, no code does): what belongs on
which side, exporting STEP where the shape allows and STL where it does
not, `keep_origin`, what a mesh body takes, and cutting the interfaces after
the Import. The MCP server serves it as `help('organic-shapes')`.

## IGES

`CADKernel::LoadIGESStructured` reads through `IGESCAFControl_Reader` (name,
colour and layer modes) into the same `ModelFromXcaf` walk as STEP, so
names, colours and instances come through alike. IGES colours each surface
rather than the part; a product whose coloured faces all agree takes that
colour.

**Surfaces become bodies, or are counted.** IGES is often trimmed surfaces
(entity 144). Each product with faces and no solid is sewn at the
resolution the file's global section declares (field 19, converted to mm);
when that leaves it open it is sewn again at tolerances taken from its
size -- 1/10000, 1/5000, 1/2000 and 1/1000 of the product's box diagonal --
since real files' gaps are wider than the resolution they claim, and the
first that closes it is kept (`SewProduct`). A box of six trimmed planes
whose edge stops 0.01 mm short of its corner (37 mm across: 1/3700 of it)
closes at 1/5000. A tolerance is taken only while every face survives the
sewing and the result is a valid B-Rep, so a gap is never closed by losing a
face or a shape changed to close it. A closed shell becomes a solid, as in
`LoadSTL`; an open one stays a shell. The feature's warning says when the
tolerance was widened (at what, and what fraction of the part's size) or a
shell stayed open, with how many free edges and the range of tolerances
tried: a gap wider than 1/1000 of the part is the file's, not rounding, and
is left for the user to see. A product that sewed shut at the file's own
resolution says nothing. OpenCASCADE's translator names an unnamed entity by
its shape type ("COMPOUND"); that is not taken as a name. A file that writes
each trimmed face as an entity of its own, unnamed (a box of six patches),
gives XCAF six products; those unnamed products of faces and no solid are
one quilt, placed as their instances place them and sewn together
(`MergeLooseSurfaces`), so the box closes, and two boxes in one file close
as two solids. A named product stays one of its own.

Units come from the global section, so `units` is refused on IGES. The up
axis reads the global section as above. `.igs`/`.iges` go through
`import_step`, the Import feature, File > Import and the in-app browser, and
a GUI import runs on the background `ImportJob` like STEP (a file of several
placed instances becomes an assembly).

**Linking.** OCCT 7.8+ has the IGES reader in `TKDEIGES`; 7.6/7.7 (stock
Ubuntu's `libocct-data-exchange-dev`) in `TKIGES` and `TKXDEIGES`. The
`CMakeLists.txt` branch that picks `TKDESTEP` picks the matching pair.

## OBJ

`CADKernel::LoadOBJStructured` reads through `RWObj_CafReader` into XCAF:
each `o` object is a product named as the file names it, coloured by its
`usemtl` material (a visual material on its faces). Each triangulation
becomes one planar face per triangle on shared vertices, sewn and promoted
to a solid when closed, as in `LoadSTL`. The faces are built by hand rather
than with `BRepBuilderAPI_MakeShapeOnMesh`, which is OCC 7.7+ and broke the
Ubuntu 24.04 (7.6) build; a triangle too thin to span a plane is skipped; an open one is a shell and the
warning says so. `units` applies, as for STL. No axis or unit conversion is
asked of the reader: the import's `units` and `up_axis` do both, and `auto`
is `none`.

3MF is not read: OpenCASCADE reads no 3MF. PLY and glTF are read by
vendored parsers ([PLY and glTF](#ply-and-gltf)).

## PLY and glTF

The formats phone scanning apps export besides OBJ and STL. Both are read
straight into a `TriMesh`, no B-Rep built (`mesh::ReadPly` and
`mesh::ReadGltf`, `src/core/mesh/ScanReaders.cpp`), on the same path as an
STL or OBJ read into a [mesh body](#mesh-bodies): counted first, read off the
frame as the `import` job with its cancel, and every `representation` taken
from there -- `mesh`, `auto`, `recognize`, and `facets`, which builds the
planar faces from the mesh read (`CADKernel::FacetsFromMesh`) and sews them
as an OBJ's are. A recognition that fails a check keeps it as facets, priced
by the sewing law as an STL's fallback is.

**PLY** is read by miniply (`src/thirdparty/miniply.{h,cpp}`, MIT;
OpenCASCADE writes PLY but reads none): ASCII and binary of either
endianness, the vertex element's `x y z`, and the face element's
`vertex_indices` (or `vertex_index`) list, each polygon fanned from its
first corner. Welded at half the float32 spacing, as an OBJ is at half its
digit; the fits read the float32 spacing. A vertex colour (`red green
blue`, uchar, ushort or real) is the body's display colour when every vertex
has the same one; colours that vary are dropped, and the warning says so,
as it does for face colours and for any other element ("not read: 12
edges"). Refused, naming the file: a header that promises more rows than
the file's bytes can hold (checked before miniply allocates for them), no
face element (a point cloud: mesh it in MeshLab first), a face naming a
vertex not there or of fewer than three corners, data that ends early. Two
patches to miniply are marked in its source: a damaged row stops the
element (it went on, leaving fewer list counts than rows), and an ASCII
list grows a value at a time (a damaged count allocated gigabytes first).

**glTF** (`.glb`, or `.gltf` with its buffers beside it or embedded) is read
by cgltf (`src/thirdparty/cgltf.h`, MIT, one header). OpenCASCADE's
`RWGltf_CafReader` needs RapidJSON, which the Windows cross build turns
off, so it would read nowhere there.
- **The node tree is flattened**: the default scene (or the first, or every
  root node when there is none), each mesh placed by its node's world
  transform, all in one mesh body as an OBJ's objects are. A mirroring
  transform turns its triangles back outward.
- **Metres are read as millimetres**, the unit the format defines; `units`
  is refused on it. **Y up is stood on our Z** by `auto` (above).
- **Triangles, strips and fans** are read; points and lines are skipped and
  the warning counts them. Materials and textures are not read.
- **Refused, naming the file**: anything `cgltf_validate` finds (an
  accessor past its buffer, an index past its vertices, a cycle in the
  node tree), a buffer that cannot be read (named), glTF 1.0, positions or
  indices without a buffer view, and a required extension that is not
  read -- materials, textures, lights and `KHR_mesh_quantization` are read
  or harmless, and Draco and meshopt compression are refused saying to
  re-export uncompressed. A skinned mesh (posed by its joints) and one
  shown blended with a morph target are refused too: what a viewer draws
  of them is not the positions stored.
- **Its buffers are part of the import's content.** A `.gltf` reads its
  `.bin` (and any other buffer named by a relative uri) from beside it, so
  `ImportFeature::ContentHash` hashes those files' bytes with its own
  (`mesh::GltfExternalFiles`, resolved as cgltf resolves them) and stamps
  each by size and mtime: a `.bin` rewritten alone, or gone, is a changed
  import, and the chain hash and the one-entry read cache in `Execute`,
  which both key on it, read the file again rather than keep the old
  triangles. An embedded (`data:`) buffer is in the JSON already.

**Counting**, before the read: a PLY's face element count from its header
(a polygon counted once), a glTF's triangles from its accessors over the
placed meshes (`mesh::CountPlyFaces`, `CountGltfTriangles`). The read
checks the true count against what a mesh body holds again.

Checked by `tests/test_mesh_scan_import.cpp` (each PLY encoding to the same
body, quads fanned, a uniform colour kept and a varied one warned of, every
representation of a PLY and a GLB, nodes placed and mirrored, a `.gltf`
with its `.bin` and without it, a `.bin` changed alone read again,
each refusal, a cancel), by the round trip
of our own `export_visual` in `tests/test_cadkernel.cpp`, by the reader
fuzz's `meshes` family, and by `headless_smoke.py` (both formats in each
representation through `import_step`). The files the tests read are
written byte for byte by `tests/scan_files.{h,cpp}`.

## What a mesh costs

A mesh is the expensive import: every triangle becomes a face, and the faces
are sewn (`BRepBuilderAPI_Sewing`), whose joining of faces into shells
(`BRepTools_Quilt::Shells`, inside `CreateSewedShape`) is most of a large
import and grows faster than the count: a profile of a 40k-triangle import
put two thirds of its samples there (and three quarters in the sewing as a
whole). So before anything is built,
`interchange::MeshImportCost` (`src/core/io/MeshImportCost.{h,cpp}`) counts
the triangles -- a binary STL's header (believed only when the file's size
agrees with it), an ASCII STL's `facet`s, an OBJ's `f` records with an
n-gon as n − 2, a PLY's or glTF's as [above](#ply-and-gltf) -- and a cost
law says what the import may take.

Measured on this machine (22 cores, load ≈ 2), whole `import_step` calls:

| mesh | triangles | seconds |
|---|---|---|
| closed torus | 10,000 / 19,740 / 40,000 / 79,524 / 160,000 | 0.8 / 1.6 / 4.2 / 11.4 / 30.2 |
| scan pieces (the Stanford armadillo's first n triangles: open, many shells) | 10,000 / 20,000 / 40,000 / 70,000 / 100,000 | 1.1 / 2.5 / 7.9 / 24.2 / 61.2 |
| the same 20,000 as OBJ | 20,000 | 4.4 |
| the whole armadillo (a closed scan) | 345,944 | not done after 16 min of CPU, when it was stopped; the law says 15 |

The law is `t = 0.36 s · (n / 10⁴)^2.2`, fitted in log-log to the scan
pieces at 40k, 70k and 100k, where the limit falls: the slowest meshes
measured, so it says what an import *may* take. A mesh whose triangles
are in grid order (the torus) takes a third to a fifth of it; a real scan,
closed as it is, took longer than the law says. The limit is solved from the law and
`interchange::kPatientImportSeconds` (60 s, the wait a person accepts
without being asked) -- about 102,000 triangles, written down nowhere as a
number. Past it:

- `import_step` refuses, naming the count, what it may take, the limit and
  `allow_large_mesh: true`, which overrides it;
- File › Import asks (above);
- `--file` refuses in the log, naming `--allow-large-mesh`, which overrides;
- `add_feature`, and a `modify_feature` that changes the path, of an
  `Import` past it is refused naming `import_step`: built there it would sew
  on the frame with nothing to cancel it. An Import already past the limit
  keeps its other edits.

Under the limit the job's label and status line still say the count and what
it may take ("Importing scan (40,000 triangles, about 8 s)"). The worker logs
what each mesh read took against the law (wall and CPU seconds), which is
how the table above was read.

**Progress and cancel.** `LoadSTL` and `LoadOBJStructured` take the
`ImportProgress` the STEP reader takes, with phases `ReadingFile`,
`Building` and `Sewing`. On OCC 7.7 and later the STL read is
`RWStl::ReadFile` + `BRepBuilderAPI_MakeShapeOnMesh` with ranges -- exactly
what `StlAPI_Reader` does there, so the faces and their order are the
same; 7.6 keeps `StlAPI_Reader`, which takes none, so there the file and
the faces are one indeterminate `ReadingFile` and a cancel during it is
seen as it ends. The OBJ face loop checks
the cancel every 4096 triangles, and the sewing gets a range. What
OpenCASCADE reports covers the file, the faces and the sewing's own stages,
the first third of the bar; the quilt reports nothing, so the rest of the
bar is the time spent against what the law expects, held under the end.
The quilt cannot be interrupted either: a cancel there is seen when it ends,
so the RPC answers the cancel at once, the modal goes at once, and the
worker's result is dropped when it lands (`background_jobs` lists it until
then, and a new import is refused naming why).

**A recognised mesh.** The law prices sewing every triangle, and a
recognised mesh sews none: `import_step` (off the frame) and File › Import
let one past the limit through without asking. The worker then reads it
with `ReadOptions::facetsPastLimit` false, so a mesh the rebuild cannot
take is refused there, naming the limit and the override, rather than sewn
for minutes. `add_feature`, which builds on the frame, keeps refusing past
the limit. Measured here (a recognised import is the rebuild's own
rounds, so it grows with the faces made, not the triangles read):

| mesh | triangles | facets | recognize | faces |
|---|---|---|---|---|
| the 24-hole plate (our own export) | 2,652 / 5,468 / 12,060 / 23,948 | 0.46 / 1.07 / 4.08 / 17.5 s | 0.21 / 0.11 / 0.10 / 0.21 s | 30 |
| the same plate, 640-sided holes | 122,988 | the law says 90 s | 0.25 s CPU (1.1 s on the slowest core) | 30 |
| SO-101 mounting plates and macro-pad parts | 752 to 2,096 | 0.11 to 0.22 s | 0.1 s | 22 to 35 |
| SO-101 printed parts (Autodesk's exporter, fillets everywhere) | 5,854 to 17,036 | 0.44 to 1.62 s | 0.9 to 6.8 s | 700 to 4,934 |
| the STS3215 servo body | 19,080 | 1.54 s | 0.45 s | 337 |

`test_mesh_import_recognize.cpp` holds the 123k-triangle read under 5 s of
CPU, shown to fail against a spin planted in the rebuild.

**What recognition costs** (the hidden `[mesh-cost-recognition]` in
`tests/test_mesh_costs.cpp`). On a mechanical mesh it is linear and cheap:
segmentation is about 0.3 µs a triangle, and the rebuild grows with the
faces made (4 for a bored tube, 30 for the 24-hole plate, whatever the
count; the 2M tube in 3.7 s and 568 MB), so reading the file is most of
it. On an organic mesh segmentation is superlinear, all of it in
`Segmenter::FitSet` trying curve hypotheses on seed triples (up to
`kMaxTriples`, 256, a seed): the figure's t = 2.0 s · (n / 10⁴)^2.2, which
`auto`'s limit is solved from. The rebuild costs about 1 ms and 25 KB a
face made; an organic mesh makes a face for nearly every other triangle,
and past about 500,000 faces OpenCASCADE ran out of 6 GB. The share of the
area that fits a primitive does not separate organic from mechanical; the
share in large regions does ([what auto chooses](#mesh-bodies)).

## Recognising a faceted mesh

A downloaded mechanical part arrives as STL: every hole is a prism of
planar facets and every flat a fan of triangles. `src/core/mesh/` finds the
surfaces they were tessellated from. It is pure data, with no OpenCASCADE,
so it can run on a worker thread.

- **`TriMesh`** (`TriMesh.{h,cpp}`) holds indexed triangles on double
  positions, with edge adjacency and `Closed()` (edge-manifold, consistently
  oriented, no boundary). It knows its volume by the divergence theorem and
  hashes its content.
  - **The weld is exact first.** A CAD exporter writes a shared vertex
    bit-identically, so points equal to the bit become one vertex. Then
    points within one `quantum` of each other are joined: a binary file's
    float32 spacing, or half an ASCII file's printed digit (two values
    printed differently are a whole digit apart, and a whole-millimetre
    cube of 1 mm sides welded at the full digit became a tetrahedron).
  - **`quantum` is the precision the file was written at.** For a binary STL
    it is the float32 spacing at the largest coordinate (2⁻¹⁸ mm at 60 mm).
    For an ASCII STL it is the place value of the last printed digit at that
    magnitude (OpenSCAD prints six significant digits, so 10⁻⁴ mm at 30 mm).
    A file (STL or OBJ) none of whose numbers shows a fraction or an exponent
    printed with its trailing zeros stripped (`%g` of 4.0 is `4`), so its
    last digit is no precision at all; it takes float32's, the format's own.
    A 2 x 3 x 4 box of integer corners read at the 1 mm digit was
    recognised with 4 mm tolerances, its box 10 x 11 x 12. Every tolerance below is a small multiple of it, so none is a length
    written in the code.
- **`ReadStl`** (`MeshReaders.{h,cpp}`) reads binary and ASCII STL straight
  into a `TriMesh`, with no B-Rep. It is the reader fuzz's `meshes` family,
  which segments whatever it reads.
- **`Fit`** (`Fit.{h,cpp}`) does least-squares fits of a plane, cylinder,
  cone and sphere. Each fit reports the RMS and the largest distance of the
  points from the surface.
  - The axis comes from the Gauss map. A cylinder's facet normals lie on a
    great circle and a cone's on a smaller one, so the axis is the normal of
    the plane through their tips.
  - Levenberg–Marquardt then refines the fit against the vertices.
  - There is no Eigen, which `designer_core` may be built without.
    Recognition uses least squares, since a CAD export's vertices are on
    its surfaces, with no outliers; a scan's are not, and `fit_primitive`
    fits them robustly (RANSAC,
    [fitting a primitive to a mesh](../modeling/README.md#fitting-a-primitive-to-a-mesh)).
- **`SegmentAll`** (`Segment.{h,cpp}`) puts every triangle in exactly one
  region. A region is a plane, cylinder, cone, sphere or torus, and the
  regions are ordered by their lowest file triangle.
  1. **Flat patches.** Triangles flood together when every corner is within
     four quanta of the patch's plane. The test is a distance, not a normal
     angle.
  2. **Curved regions.** Neighbouring patches that turn by less than a
     pentagon's 72° are grown from a seed triple under a hypothesis:
     cylinder, then cone, then sphere, then torus. Every vertex must stay on
     the fitted
     surface to the same four quanta. The plane a fillet is tangent to has
     its normal on the fillet's great circle but its vertices far from the
     cylinder, so it is never taken.
  3. **Round, or a polygon.** A hex nut trap's corners lie on a circle too,
     so no fit can tell it from a hole. The tessellation can:
     - A region is round only when no facet turns by more than
       360°/`min_sides` (12 by default, so a 30° facet).
     - One that fits but turns further is listed as a polygon, with its side
       count and circumradius, and its flats stay planes, because a nut sits
       on them.
     - OpenSCAD's default resolution makes a small hole a pentagon, which
       `min_sides: 5` asks for as round.
  4. **A torus is told by a fourth circle.** A tessellated round's corners
     lie on circles about its axis, and any three such circles lie on some
     torus: a cone's ring of facets and the next ring of whatever it meets
     fit one. So a torus is tried only on sixteen corners or more, every
     patch must face the way the torus does where it is (to within the most
     a facet may turn), and a torus that would replace another kind, or
     start a region from a seed's triple, needs a neighbouring patch with a
     corner on a circle the fit was not made through that lies on it too.
     A ring of a torus's grid fits a cone exactly, so a round's growth
     usually starts as a cone and becomes the torus when it outgrows it.
  5. **One surface held by another is merged.** Two curved regions side by
     side where one's surface holds the other's corners (and faces as its
     patches do) are one region: a ring of a torus taken as a cone before
     the torus grew, a cylinder's single ring of strips split with a sphere
     (two equal circles lie on both). The surface that holds both takes the
     other; when each holds both, the simpler kind (cylinder, cone, sphere,
     torus) does.
  6. **What fits nothing** stays as its flat patches, such as a variable
     round or a freeform blend. These are counted in `facetsLeft`.
  7. **One flat is not a curve.** A region more than half of whose area is
     one flat is refused: a flat wall and two narrow facets beside it fit a
     cylinder of a radius ninety times the part's (the Seeedstudio plate's
     walls came out as cylinders of radius 619 mm), and a tessellated
     surface is facets of a size.
  8. **Tangent where the part is tangent.** A rounded corner or a fillet
     meets its flats tangentially, but two fits made on their own are not
     tangent to each other: the cylinder sits a hair inside or outside the
     plane. An edit that extends both (Offset Face) then found them crossing
     twice or not meeting, and refused ("closes no volume") where the STEP
     of the same part took it. So a cylinder is made exactly tangent to the
     planes it meets tangentially (`Segmenter::Tangents`): its axis square
     to their normals and its radius from each, kept only when its own
     vertices still sit on it.

### Rebuilding the solid

`cad::RebuildFromRegions` (`src/cad/MeshRebuild.{h,cpp}`) makes one face per
region, on its fitted `Geom_Plane`, `Geom_CylindricalSurface`,
`Geom_ConicalSurface`, `Geom_SphericalSurface` or `Geom_ToroidalSurface`. It is the only OpenCASCADE
code involved.

- **Edges are shared.** The boundary between two regions is cut at its
  corners, the vertices where three or more regions meet. Each piece becomes
  ONE edge, used by both faces.
  - Its curve comes from its own points, each snapped onto both surfaces by
    alternating projection: a line when they are collinear, a circle or arc
    when they are coplanar and concyclic, and otherwise a B-spline within
    twice the tolerance of them (a hole breaking into a boss, an oblique
    hole's ellipse). An approximation, not an interpolation: a boundary that
    wanders along a tangent junction is not followed wiggle by wiggle, and
    the curve stays small for the checks.
  - A rim is the circle the round surface beside it has: square to its axis,
    centred on it, at its radius -- on a torus, the radius it has at the
    rim's height, or, for a meridian (where a torus meets the round it turns
    off from), the tube's circle about the core. A circle fitted to the points tilts by
    their noise, and a tilted rim is not an iso-line of the surface, which
    an edit extending the surface from its rim reads as a curved boundary.
  - A loop with no corner, such as a hole's rim, is a full circle with one
    vertex.
- **A ring needs a seam.** A cylinder or cone that goes all the way round
  takes a straight edge from one rim to the other. The mesh already has
  one, a generator: a run of the region's own edges along one line. Both of
  its ends become corners, so the rims are cut there for the faces either
  side alike, and the face is one wire: up the seam, round the other rim and
  back. The surface's X points along the seam, so u = 0 is the seam as a
  modeller's is, and a mate's connector frame counts from it. A seam at some
  other u differs from where a face extended from the surface is cut (the
  strip Offset Face adds to a bore through a raised flat), and OCC 7.6
  cannot merge the strip back into the bore.
  - A sphere's pole is put in the middle of its region, where
    `ShapeFix_Face` closes it with a degenerate edge.
  - A torus's u seam is behind its region, as a cylinder's; its v seam is
    its outer equator wherever the frame turns, and `ShapeFix_Face` adds
    the seams a ring all the way round needs. A whole torus (a ring, an
    O-ring) has no boundary at all and is the surface's own face, its two
    seams its bounds.
- **Nothing is sewn.** The faces are built on the shared edges and put into
  shells directly, so the quilt, most of a faceted import's time, never
  runs. `ShapeFix_Face` adds a curved face's p-curves and seams through a
  shared `ShapeBuild_ReShape`, so an edge it has to replace is replaced in
  the faces either side as well; a plane needs none and is not fixed, and
  the fix does not mend a wire that crosses itself (the check finds it).
- **Face order is fixed.** The faces go into the shell in region order, each
  region's lowest file triangle. The same file with the same options always
  gives the same face names.
- **Three checks.** The result must be valid (`BRepCheck_Analyzer`), every
  shell closed, and it must stand where the mesh is, on the distance a scan
  is compared with its model by
  ([how far a body is from a scan](../inspect/README.md#how-far-a-body-is-from-a-scan),
  `mesh::CompareToBody`): every vertex of the mesh within what its fits
  allow (the largest of the tolerance and each region's `fit.max`) plus the
  chord the solid is tessellated at for it (four tolerances, or a
  five-thousandth of the mesh's size), no more than 0.5% of the solid's
  surface over no facet facing its way, and none of it turned against the
  mesh (an inside-out solid has the distances and the wrong side). A face
  no mesher tessellates is a hole in every picture of the part however
  right its volume, and its region is demoted. A full-turn cylinder's or
  cone's seam is the straight edge between two mesh vertices, which sit on
  the fit to its noise rather than on one ruling, so its two p-curves came
  out one on u = 2 pi and one leaning off u = 0 -- not a period apart, which
  BRepMesh fails on at any deflection (the bracket fixture's countersink
  cone, demoted to flats for it). Each use of the seam is laid on its
  ruling after the face is fixed (`StraightenSeams` in
  `cad/MeshRebuild.cpp`), and every full circle on the face is moved along
  u to begin on it, since OpenCASCADE 7.6's fix starts the rim where the
  seam's lean ended and the wire no longer closes once the seam is
  straight. Each move is taken when the gap it leaves on the surface,
  against the edge's 3D curve, is inside the fits' tolerance, and the
  edge's tolerance is raised to it; the cone comes back as a cone that
  meshes on both kernels.
  - Every face is checked on its own first, in one parallel `BRepCheck`
    of them all, before any shell is made. A curved face that will not
    build, that is faulted, or that leaves the shell open is demoted to its
    flat patches (`mesh::Demote`); a faulted flat demotes the curved regions
    round it, whose curves bound it. All of a round's are demoted at once
    and the rebuild is tried again, up to six rounds. The report counts
    them in `demoted`. On the SO-101 parts a round of a 17,000-triangle
    part is about two seconds, and the worst needed four.
  - A mesh that still fails is sewn as facets, as before, and the report
    names the check in `fell_back`. Recognition never quietly hands back
    something else.
- **Boundary tidying.** Where two surfaces meet, a small triangle can lie on
  both to the file's precision and land in the wrong region, leaving an
  island or a notch. A triangle with two or three neighbours in another
  region whose surface holds its corners and its middle joins that region
  (`Segmenter::Tidy`). The middle matters: every corner of a disc's fan
  triangle is on the rim's cylinder.

### The Import's representation

An Import of an STL, OBJ, PLY or glTF takes `representation`: `facets`, `recognize`,
`mesh` ([a mesh body](#mesh-bodies)) or `auto`; any other value is refused,
naming the four.

- **Defaults.** A new import that names none takes the user's
  `mesh_representation` preference (Preferences › Import; default `auto`,
  [settings](../ui/settings.md)). That covers `add_feature`,
  `import_step`, File › Import, `--file` and the in-app browser. A saved
  Import that names none is `facets`, how every mesh import before v200 was
  read and its faces named.
- **`topo_to_body` is always `facets`.** A topology result is a smoothed
  density surface, with nothing in it to recognise.
- **`min_sides`** (5 to 1024, default 12) applies with `recognize` and
  `auto`. It is refused with `facets` and `mesh`, and `representation` is
  refused on any file that is not a mesh (STL, OBJ, PLY, glTF).
- **The reply says what was recognised.** `add_feature` and `import_step`
  answer with `recognition`: per body, every cylinder, cone, sphere and
  torus (radius -- a torus's `major_radius_mm` and `minor_radius_mm` --,
  axis, centre, side count, sagitta), the polygons left flat,
  `facets_left`, `tolerance_mm`, and `fell_back` when the rebuild failed a
  check. `get_state`'s row for the feature carries the same with counts
  only. In the GUI, the import note says the summary ("24 cylinders, 6
  planes").
- **A change that would renumber is refused.** Changing `representation` or
  `min_sides` renumbers every face, so `modify_feature` refuses it while
  another feature of the part refers to the import, naming them. A mate in
  an assembly is protected by its print instead
  ([a mate on an imported face](../assemblies/README.md#a-mate-on-an-imported-face)).

What it is checked against:
- **Generated parts.** `tests/mesh_fixtures.{h,cpp}` builds CAD parts with
  OpenCASCADE and writes them through our own `SaveSTL`, so every radius and
  axis is known. Each must come out as built
  (`tests/test_mesh_segment.cpp`):
  - a plate of 24 holes, at 24 sides and at 128;
  - a bracket with a counterbore, a countersink (a cone), a boss, and
    hexagon, octagon and decagon pockets (listed, not rounded);
  - a filleted angle;
  - an oblique hole and a dome;
  - a block whose upright edges are rounded 6 and then its top edges 2,
    with a boss on top rounded 1.5 at its foot, turned off the axes
    (`tests/test_mesh_rebuild.cpp`): the four corners where the rounds
    meet are quarter tori (core 4, tube 2) and the boss's foot a whole
    ring of a concave one (core 6.5, tube 1.5), each to 10⁻³ mm and 10⁻⁸ in
    its axis, rebuilt on `Geom_ToroidalSurface` with the CAD volume to
    10⁻⁶ and no facets left; and the clean torus fixture rebuilds as one
    toroidal face.
- **Files another program wrote.** `tests/fixtures/mesh/` holds three
  OpenSCAD exports beside their `.scad` sources, whose headers list the
  answers (`tests/test_mesh_files.cpp`): a motor plate with a nut trap, a
  pipe clamp with a default-resolution pentagon hole, and a knob that is a
  cone, a cylinder and a sphere.

## Mesh bodies

A scan or a sculpt (100k to 2M triangles) cannot be a B-Rep: every triangle
would be a face, and an import of 100k took 560 s and 1.1 GB. A **mesh
body** keeps the triangles as they are (`representation: mesh`). It is
measured, sectioned, drawn into a sketch by a section
([a section into a sketch](../sketching/README.md#a-section-into-a-sketch)),
checked for printing and exported; every feature that needs faces or edges
refuses it by name. A Pattern, a Mirror and a Split refuse it before they
build (`WhyRefusedOn`), so `add_feature` and the tool's accept change
nothing: a pattern's copies are fused by a B-Rep boolean and a split's knife
cuts faces. The refusal says what works instead -- a pattern of the part
as occurrences in an assembly, and for a split a mesh
[Boolean](../modeling/README.md#mesh-booleans) subtracting a box body
(`tests/test_mesh_body_import.cpp`).

**The model.** `Body::mesh` (`src/core/Feature.h`) holds a shared
`mesh::TriMesh`, and its `shape` is empty (`Body::IsMesh()`). Its one
element is `<id>/b<k>/mesh`, the element map's face 0, so a pick, a
highlight and a selection treat the whole body as one thing; it has no
edges. A point on it is stored as a point (`point_mm`) and the body, never
a triangle index.

**What `auto` chooses**, on every read of the file (the file stays the
recipe). The reply's `representation` says `{chosen, why}`:
- **At or past the recognition limit, a mesh body**, and recognition never
  runs ("51,840 triangles, past the recognition limit of …").
  The limit is solved from the slowest segmentation measured, the
  organic figure's t = 2.0 s (n / 10⁴)^2.2, against the 60 s
  `interchange::kPatientImportSeconds` (`RecognitionTriangleLimit`), and is
  written down nowhere as a number.
- **Below it, the mesh is segmented, and the regions decide.** A mechanical
  part is mostly large surfaces; an organic one is a few triangles a
  region. `auto` rebuilds a solid (`recognize`) when at least 90% of the
  surface lies in regions each at least 0.1% of it, and keeps a mesh body
  otherwise, without the rebuild ("57.3% of the surface in regions of at
  least 0.1% of it: organic"). Measured on the fixtures (the hidden test
  `[mesh-auto-measure]` in `tests/test_mesh_body_import.cpp` prints it):

  | fixture | triangles | in large regions |
  |---|---|---|
  | plate, bracket, filleted angle, oblique and dome, rounded plate (two tessellations each) | 116 to 2,652 | 100% |
  | a 12-triangle box | 12 | 100% |
  | clean torus | 2k / 10k / 40k | 100 / 100 / 83% |
  | figure, cut figure | 2k | 52 / 66% |
  | figure, cut figure | 10k / 40k | 4.5 to 13% |
  | noisy sphere | any | 0% |

  The count of triangles a region holds does not separate them: a coarse
  mechanical export holds 2 to 22 a region (the box 2), as an organic one
  holds 1 to 3.
- **A rebuild that fails a check keeps a mesh body**, saying which check.
- A mechanical STL past the limit therefore arrives as a mesh body under
  `auto` although it would recognise in seconds (the 2M tube in 3.7 s);
  `recognize` forces it.

**What a mesh body holds.** Past `interchange::MeshBodyTriangleLimit()` a
mesh is refused before it is read: the triangles whose vertex and index
buffers, counted twice (the outline uploads them again), fill the 256 MB
tessellation budget, about 5.6M. The refusal says to decimate in MeshLab
(Quadric Edge Collapse Decimation) or Blender (the Decimate modifier) to
under that count.

**An open mesh is kept**, the normal case for a scan of an object standing
on a table: the import's warning says "the mesh is open: 1 boundary loop,
the longest 212.4 mm". Its volume, its print check and its section caps are
refused or absent, each saying so.

**Readers.** STL and OBJ are read by `mesh::ReadStl` and `mesh::ReadObj`
(`src/core/mesh/MeshReaders.cpp`) straight into a `TriMesh`, no B-Rep. An
OBJ is every object in one mesh, its polygons fanned, welded at half its
printed digit so integer corners stay apart. PLY and glTF have their own
readers ([PLY and glTF](#ply-and-gltf)).

**Baked geometry.** A mesh body bakes as `geometry/N.mesh` (a header, the
counts, double positions and `uint32` triangles), named in the index by
`mesh` where a B-Rep is `brep`; geometry format 7. Reopening reads it, not
the file: a 2M-triangle project opens without re-parsing.

**Export.** Every writer takes the triangles unchanged, through
`cad::TriangulationShape` (`src/cad/MeshShape.{h,cpp}`): a shell of one face
holding only a `Poly_Triangulation`, which BRepMesh leaves alone.
- `export_stl`, `export_3mf` and `export_print_job` write the triangles as
  they are; the reply's `mesh_bodies` / `mesh_note` say the chord
  deviation did not apply to them.
- `export_visual` (glTF, OBJ, PLY) and `export_brep` write them whole.
- `export_step` writes a mesh body as a tessellated shell in AP242 with
  `write.step.tessellated` on, set for that write only. On OpenCASCADE older
  than 7.7 (Ubuntu 24.04's 7.6.3), whose writer crashed on such a face, it is
  refused naming the body and the formats that carry it. In the AP214 the
  app writes otherwise, such a face is dropped without a word, and even in
  AP242 a lone face is dropped, which is why it goes as a shell
  (`tests/test_mesh_writers.cpp` reads every writer's file back).

**What refuses it.** `MeshBodyRefusal(body, what)` is the one sentence:
"<what> needs a B-Rep, and body 'scan 1' is a mesh (…)". It is asked by:
- every feature that names an element of it, through
  `topo::FindOwningBody` and `topo::UnresolvedReason` (fillet, chamfer,
  shell, draft, thread, split, a sketch or an extrude end on its face,
  `project_geometry`);
- an extrude or revolve Cut that reaches it, and an Add that reaches only
  mesh bodies (an Add elsewhere skips it; a new body beside it is fine);
- a mate's connector, a FEM study's load or refinement, exact mode in a
  measure or a clearance check, and every CAM op but the surface passes
  ([CAM on a mesh body](../cam/setup.md#mesh-bodies)). A drawing view
  draws one as its outline ([drawings](../drawings/README.md#mesh-bodies)),
  and the mesh-mode checks read its triangles, as do the clash and contact
  checks ([mesh bodies in the contact checks](../inspect/README.md#mesh-bodies-in-the-contact-checks)).

A body a [Cradle](../modeling/README.md#cradle) or a
[mesh Boolean](../modeling/README.md#mesh-booleans) made a mesh says so in
the same sentence ("… since Cradle 'Holder': move this before it"), since
the way on is to do the B-Rep work first. A Boolean with a mesh operand is
not refused: it runs on triangles, through manifold, when both operands
are closed.

How it is checked:
- `tests/mesh_organic.{h,cpp}`: the organic fixtures, pure data (no
  OpenCASCADE, no Catch2), so the bench's `build/mesh_fixture_writer NAME
  N OUT.stl` and the manifold probe build them too, each at any triangle
  count to within 6%: `NoisySphere` (radius 40, each vertex moved radially
  by at most 0.05 mm; a cube-sphere of 12 n² triangles), `Torus` (30 / 10,
  clean), `Figurine` (eight metaball blobs about 100 mm tall, contoured by
  marching tetrahedra), `CutFigurine` (every triangle reaching below 3 mm
  cut away: open, one loop), `ScannedPost` (a turned post with a cylinder,
  a cone and two flats, noisy, with a lump), and `Dirty()` (a soup with
  near-duplicate points, flipped triangles, slivers and a second
  component, each counted). Volume, area and radius are analytic, or for
  the figure integrated from its field column by column, apart from its
  triangles, each with the bound its tessellation and noise allow. No scan
  file is committed: the Stanford models are research-only.
  `tests/test_mesh_organic.cpp` checks that each carries its answers (the
  2M sizes `[slow]`), and that manifold's sphere-minus-torus volumes add up
  to 1e-9 with every result closed.
- `tests/test_mesh_body.cpp`: the tree, the slice and its cap, and the mass
  properties, against the analytic fixtures.
- `tests/test_mesh_body_import.cpp`: the import, `auto`'s three choices,
  the open scan, the bake reopened with nothing executed, the export, the
  refusals; and two `[slow]` CPU cost checks, each shown to fail against a
  spin planted in what it times. The 2M figure imports in 10.5 s, weighs in
  0.32 s and caps in 0.075 s of a low-power E-core's CPU (2.7, 0.065 and
  0.017 s on a P-core), against bounds of 30, 2 and 1 s; `auto` reads and
  rebuilds a 43,116-triangle plate in 0.44 s (bound 5 s).
- `headless_smoke.py` (STL, OBJ, PLY and glTF in each representation, the STL and glTF
  of a mesh body, an open scan's refused volume and a snapped point, the
  open scan laid on its rim and scaled by `align_import`, and
  `import_step`'s placement echoed),
  `print_job_smoke.py` (a mesh body's own triangles in the 3MF; an open one
  refused by `check_print`), the reader fuzz's `meshes` family (an OBJ, a
  PLY in each encoding and a GLB, and a mesh body's slice and mass of
  whatever it read).
- GUI `import/a_hover_pick_on_a_2m_mesh_fits_a_frame`: the pick on a
  2M-triangle mesh body, in main-thread CPU, under a 60 Hz frame.

## Importing an assembly

An imported part is unsourced until somebody says where it comes from: a
vendor's model is bought under their part number
(`set_part_source {source: bought, vendor, part_number}`), and
`check_sources` names one whose first feature is an Import as looking
bought ([part sources](../assemblies/README.md#part-sources)).

A STEP or IGES that places parts more than once becomes an assembly
(`src/core/io/ImportAssembly.{h,cpp}`, `ui::ImportStepAsAssembly` in
`src/ui/AssemblyActions.cpp`):

- **One part per product, one occurrence per placement.** The reader
  (`ModelFromXcaf`, `src/cad/CADKernel.cpp`) keys a product on its
  definition label, so a hundred identical screws are one product placed a
  hundred times, however deep in sub-assemblies they sit. A product whose
  shape holds several NAMED solids is ONE part of several bodies
  (`ProductBodies`): a body is the solids that carry its name (so a body
  of two solids stays one), an unnamed solid beside them is a body of its
  own (`<product> <n>`), and each is coloured by its sub-shape, else the
  product's. The reader lists one entry a body, grouped by
  `ImportedShape::part`, and the instances placing them together share
  `ImportedInstance::placement`. A product of unnamed solids stays the one
  body it always was, so a one-body part of two solids reads back as one.
- `interchange::BuildAssemblyImportPlan` takes an already-parsed model and
  writes one `.brep` per body of each part, all centred on the whole part.
  Each occurrence's placement composes the instance transform with that
  centring, so the parts land where the file put them. A non-rigid instance
  transform imports as its closest rigid placement.
- **A reflecting placement is the other hand.** An instance whose transform
  has a negative determinant (STEP's axis placements cannot say one; an
  IGES transformation matrix or a mapped item can) places the SAME part as
  a [mirrored occurrence](../assemblies/README.md#mirrored-occurrences):
  reflected about the part's XZ plane and placed by the rigid rest. It is
  its own BOM row, as the other hand the shop makes, and an edit to the
  part edits both hands. Our own export writes a mirrored occurrence as a
  product of its own holding the reflected bodies, so that file reads back
  as two parts, the hands as written.
- **Sub-assemblies are flattened**: every leaf is placed in the one
  imported assembly at its composed placement; a part in two copies of a
  sub-assembly is still one part.
- Materializing creates one part tab per part (one `Import` of each body's
  `.brep`, named after the body and carrying its colour; several bodies
  keep the part's origin, `keep_origin`, so they stay where they are
  against each other) and one assembly that places them. Names come from
  the file, made unique among the parts.
- **Measured on the FS car** (557 products, 1974 placements, 4096 bodies,
  a 161 MB STEP from `export_step`): `import_step {as_assembly: true}`
  made 2488 parts and 4096 occurrences, one part a body, in 111 s at
  1.16 GB peak; it makes 557 parts and 1974 occurrences in 53-68 s at
  1.25-1.33 GB (two runs, on a machine building other trees).
  Its BOM has every one of the car's own 551 rows, to the name and the
  count, and six more: the rod ends' and spherical bearings' inner rings
  (56 placements), which the car keeps out of its BOM and STEP has no way
  to say so.
- The `.brep` files go to `<project>/imported/<name>/`, or, before the
  project has been saved, to `<user state dir>/import-staging/<name>/`. The
  first save into a directory moves staged files into the project and
  repoints the features, so a saved project is self-contained.
- **Up axis.** The plan takes the resolved turn R (`plan.up`): each part's
  Import of its `.brep` carries the axis explicitly (a `.brep` has no
  header), keeping the `.brep`'s origin when turned, so a part tab stands
  alone; and each placement P becomes R·P·R⁻¹, composed with the centring,
  so occurrences stay where the file put them, turned. To change it,
  re-import with another `up_axis`.
- It is not undoable; like Open, it creates documents.

**In the GUI**, File > Import (Ctrl+I, `file.import`) accepts STEP, IGES,
STL, OBJ, PLY, glTF, BREP, DXF and SVG. DXF and SVG go into a sketch
([sketching](../sketching/README.md#importing-dxf-and-svg)); everything else
runs as the `import` background job (`src/ui/ImportJob.{h,cpp}`,
[long operations](../ui/long-operations.md#import)) under one progress
modal, as `import_step` and `--file` do. The worker reads the file
(`ImportFeature::ReadModel`, what the feature's own regeneration reads):
a STEP's parse (no progress available from OpenCASCADE) and transfer (a
real percentage), a mesh's file, faces and sewing; when a STEP places
parts more than once (`ImportedModel::Placements`: a part of several bodies
placed once is one placement) it extracts the `.brep` files, and the main
thread then creates the tabs and occurrences a slice per frame. A STEP
placing one part, and any mesh or BREP, becomes an `Import` feature in the part the
import was started from, seeded with what the worker read (and the volume it
measured), so the feature does not read it again. The worker touches only
plain data; every document mutation stays on the main thread. The job can be
cancelled until materializing starts, and only one import runs at a time. A
mesh past the [triangle limit](#what-a-mesh-costs) asks first: its count and
what it may take, *Import anyway* or *Cancel*. The progress callback is
sampled, not read per tick: OpenCASCADE's transfer reports hundreds of
thousands of times on a large file.

**Over RPC**, `import_step {path, as_assembly?, keep_origin?, units?,
up_axis?, turn_deg?, allow_large_mesh?, representation?, min_sides?}` — the
one importer for every 3D format, meshes included: without
`as_assembly` it adds an `Import` feature to the active part and returns
`{bodies, regen, digest, up_axis, recentred_by?, warning?, mesh?,
recognition?}`, `mesh` being `{triangles, expected_s, limit}` for a mesh and `recognition` what an STL was [found to be](#the-imports-representation);
with it, it returns
`{assembly_index, occurrences, parts, ok, up_axis}` plus `warning` naming
what the file holds that is no part, and `failed` naming
every part whose feature did not build. Every parameter is checked before
anything is read: an unknown extension (a DXF or SVG is pointed at
`import_sketch`), `units` on STEP or IGES (and so with `as_assembly`), an
unknown `up_axis`, a mesh past the limit without `allow_large_mesh`. The
read is the `import` job, waited on off the frame
([long operations](../ui/long-operations.md#import)); a cancel answers the
call with an error saying so, and a read that fails adds nothing.

The part tab's feature editor exposes the import's file units, up axis and
turn; `keep_origin` is reachable over RPC and in the feature JSON only.

## Exporting STEP

`src/ui/StepExport.{h,cpp}` builds a `CADKernel::StepExportModel` — parts,
assemblies and a root — and `CADKernel::SaveSTEPModel` writes it through
XCAF. The RPC and the Export dialog both go through `ui::ExportStep`, so a
file carries the same structure whichever way it was asked for.

- **A part tab** exports one product named after the tab. One body is the
  product's shape; several are ONE product whose shape is a compound of
  their solids, flat, each solid carrying its body's name and colour on
  its sub-shape (written with `write.stepcaf.subshapes.name`; a name on a
  compound inside the shape is not written, which is why a body is
  written as its solids). A body is not a part: written as
  products of their own, as they once were, every body was a part to a
  receiving system's BOM and to our own [assembly import](#importing-an-assembly)
  -- the FS car came back as 2488 parts for its 557. Derived reference
  bodies are never written. `body` narrows the export to one body.
- **An assembly tab** is built from `assembly::Flatten`, the one tree walk,
  whose `FlatInstance::levels` record the sub-assembly placements above each
  leaf. Each (part, configuration, material) is written once, as a product
  named `part (configuration) material` -- plain `part` for a placement in
  the part's active configuration and its own material -- and placed per
  occurrence under the occurrence's name, each placement in its own
  configuration (v135); a [mirrored occurrence](../assemblies/README.md#mirrored-occurrences)
  is a product of its own holding the reflected bodies (named by the part's
  `hand_names`, else `part (mirrored)`) placed rigidly, so a receiving
  system sees the two real parts the shop makes; a placement an
  [assembly cut](../assemblies/README.md#assembly-cuts) cuts is a product of
  its own holding the cut bodies, `part (cut in assembly)`, and a
  sub-assembly whose parts are cut from above it is written once per
  placement; each
  (sub-assembly document, configuration) is one nested STEP assembly, since
  one sub-assembly in two configurations has two contents. Hidden and
  suppressed occurrences are left out.
- **Colour** is what the viewport shows: one resolver,
  `ui::ResolveBodyLook` (`src/ui/BodyAppearance.{h,cpp}`), shared with
  `RendererSync`: appearance override > material (a placement's `material`
  before its bodies' own) > imported display colour > palette. The palette
  is seeded the way the showing tab seeds it, so every
  occurrence of an unpainted part is one colour. Colours are written linear,
  as the shaders light them. A face with an appearance of its own (v164) is
  written as a colour on that face's sub-shape label, over the product's
  ([a face of its own](../rendering/materials.md#a-face-of-its-own)); the
  importer reads product colours only.
- **Units** are written as millimetres, explicitly.
- **A body's location is baked into its geometry.** XCAF turns a located
  shape into an assembly of one auto-named component, which would push the
  name and colour one level away from the solid.
- A transform `gp_Trsf` cannot represent is refused, naming it.

`export_step {path, part?, body?, pmi?}` works from any tab (`part` names
another part) and replies `bodies` (part) or `shapes` (assembly) — placed
body shapes — plus `products`, `instances` and `pmi` ([PMI](#pmi)). The tube shop's `export_members`
writes one STEP per member, each one product named after the member.

`CADKernel::SaveSTEP` (a flat list of anonymous shapes) remains for callers
that write raw shapes, and `SaveSTEPStructured` writes a flat `ImportedModel`
through `SaveSTEPModel` for the import tests' fixtures.

### PMI

A part's tolerances, datum features and geometric tolerances
([tolerances](../tolerances/README.md#the-stored-tolerance),
[geometric tolerances](../tolerances/README.md#geometric-tolerances)) are
written as **semantic PMI**: objects a CAM, CMM or PLM system reads as
GD&T on the faces they name, not text. `ui::AddPartPmi` fills
`CADKernel::StepPart`'s plain structs (no core types) from the part, each
face named as (body, face) in `TopExp_Explorer` order, the index
`faceColors` uses, and `SaveSTEPModel` turns them into XCAF through
`XCAFDoc_DimTolTool` on the sub-shape labels of those faces:

- a **size tolerance** is a `Size_Diameter` dimension on the round face,
  its measured nominal the value, a class as its class of tolerance (the
  letters as the form variance, the grade, uppercase the hole), explicit
  deviations as its plus-minus values, expressions as their values;
- a **distance tolerance** is a `Location_LinearDistance` between its two
  faces;
- a **datum feature** is a datum named by its letter on its face;
- a **frame** is a geometric tolerance of the matching type (the fourteen
  symbols map one to one; circularity is XCAF's `CircularityOrRoundness`),
  the zone its value, Ø as a diameter zone, Ⓜ/Ⓛ as its material
  requirement, and each datum it names bound to it with its position,
  primary first.

A face `StepReady` splits in two ([round trip](#step-round-trip)) carries
its PMI, and its colour, on both halves. PMI and a mesh body both need
AP242, so `ui::ExportStep` makes one decision for both and sets
`write.step.schema` 5 for the write under `DataExchangeMutex`, putting it
back after; a file with neither is written as before (AP214). In an
assembly the PMI is written once per part product, on the product, so a
part placed twice carries one set.

Nothing is dropped without a row: the reply's `pmi` is `{schema, datums,
dimensions, tolerances, not_written: [{id, why}]}`, and `not_written`
names a printed press (its band is the print profile's allowance, not a
specification a supplier can hold), a face that no longer resolves or is
on a mesh body or a body not written, a mirrored or assembly-cut product
(its faces were remade), a frame naming a datum that was not written, and
a datum letter another product of the file already wrote: OpenCASCADE's
writer keys datums by their name across the whole file, so a second part's
datum A would be written as the first's. `pmi: false` writes the geometry
alone, the file a part with no GD&T writes, for a reader that wants AP214.

The importer reads none of it back: turning a file's GD&T into tolerances
on an imported body's own element names is a mapping of its own.

### STEP round trip

A part written and read back is the part: its volume, solids and faces,
and a valid B-Rep (`tests/step_roundtrip_smoke.py`). OpenCASCADE's writer
prepares every shape before it translates it, and two of its default
preparations broke that, so the writer runs none (`NoShapeProcessing`) and
`StepReady` (`src/cad/CADKernel.cpp`) does the one that is needed itself:

- **Every surface right-handed, every face in its surface's first period.**
  The writer's own pass turns a left-handed surface right-handed by
  mirroring its u, and leaves the face's pcurves where that puts them: a
  hemisphere cut at u in [π, 2π] went out at [-2π, -π], outside the
  [0, 2π) a STEP sphere is parametrized over, and the reader closed it
  across three half-turns into a face larger than its whole sphere. The
  cut came back as solid, 8181 mm³ of a Ø25 sphere gone. `StepReady` turns
  the surfaces (`ShapeCustom::DirectFaces`), then moves the pcurves of the
  faces on each periodic surface into its first period -- every face on
  one surface by the same amount, since an edge between two of them holds
  one pair of pcurves for both -- on a copy, since the pcurves are written
  in place.
- **Loops keep a shared vertex.** The writer's `SplitCommonVertex` gives an
  inner loop that touches the outer loop a vertex of its own, but compares
  vertices with their orientation, so a closed edge (a hole's circle
  touching the face's boundary) got the new vertex at one end only, a
  circle between two vertices at one point, and read back as an
  unorientable shell. Loops sharing a vertex are valid STEP, and the reader
  takes them as they are.

- **A face along its seam line is written as two halves.** A face that
  spans its surface's whole u period and has an edge it uses once lying
  where u = 0 and u = 2π meet -- a mirrored sphere whose seam runs from its
  south pole up to a ring's top plane and on along the plane's edge --
  leaves the reader to guess which side of the face that edge is on, and
  it guessed wrong: the face came back as 39 mm² of its 275, the body
  524 mm³ short (`--metamorphic` seed 163; the body is
  `tests/fixtures/occ/step-mirrored-sphere-seam.brep`, held by "a face along
  its seam line comes back whole through STEP" in
  `tests/test_cadkernel.cpp`). The same sphere unmirrored, its edge
  at u = 0 rather than 2π, read back whole, but which end the reader takes
  is not something to rely on. `SplitAtSeamLine` splits such a face across
  its period (`ShapeUpgrade_ClosedFaceDivide`, on a copy): exact, and only
  such faces, so the file has one face more for each and every other face
  keeps its count. `export_step` says how many in `faces_split`, and
  `--metamorphic`'s `step` check takes exactly that many faces more on the
  way back, none fewer.

OpenCASCADE 7.9 takes the writer's operations as flags; before 7.9 they
are the resource sequence `write.step.sequence` names, which is set to one
the resource does not define.

**Reading our own files back.** `CADKernel::LoadSTEP` (used by
`compare_geometry {golden_path}`) returns one shape per placed leaf, and a
leaf of several solids as one shape a solid, so a structured multi-body
file still yields one shape per body.

## Exporting STL and BREP

`export_stl {path, body?, stl_deflection_mm?}` and `export_brep {path, body?}`
write the active part.

**BREP writes the bodies as they are** (`ui::ExportPartBrep`, File › Export's
too): one body alone, several as a compound in the part's order, whether or
not they touch. It used to fuse them, which nobody asked for and nothing
checked: one file came out invalid and one with an 84 mm vertex tolerance.
For one solid, unite the bodies in the part first, where the boolean is
checked. A BREP names nothing, so read back it is one body of that many
solids, and bodies that overlap are counted twice in it: STEP keeps them
apart, each under its name. Each body is checked (`Measure::CheckGeometry`): the reply's `valid`
is false and its `warning` names the body and what is wrong, and the file is
written as the part has it, since an imported surface or a body to report a
kernel bug on is what the format is often for.

**STL is fused where bodies meet**, since a slicer fills what the triangles
enclose and a wall through the middle of two joined bodies is printed or read
as a gap: those whose boxes meet in one boolean, the rest gathered as the
compound a fuse would leave (`CADShape::UnionOf`,
[tolerances](../tolerances/README.md#exporting-a-printed-part)). Bodies
whose boxes meet but whose triangles at the export's deflection come no
nearer than twice it, neither inside the other, cannot meet and are not
fused: a planetary's five gears 0.1 mm apart, all boxes overlapping, took
11 s to export, nearly all of it the kernel fusing pieces that do not
touch, and now take 0.4-1.1 s for the same file. The fuse is
checked (its volume against the bodies', `CheckGeometry`, no two of its
solids overlapping), and one the kernel got wrong is not written: the bodies
go out each as its own closed shell, with a `warning` that names them.
STL is binary and re-meshed at `stl_deflection_mm` (chord tolerance, the name `check_print`
takes for the same deviation; `deflection` is refused, naming it), never the viewport's
tessellation; the reply reports the deflection used, where it came from, and
whether the source B-Rep was watertight. Left out, it is 0.1 mm on an
unprinted part and, on a printed one, the print profile's chord deviation,
else the material's own (TPU's 0.02), else a tenth of its smallest gap; a coarser one asked for on a printed part is
written and warned about
([exporting a printed part](../tolerances/README.md#exporting-a-printed-part)).
File › Export goes through the same helper (`ui::ExportPartStl`) and says
what it wrote in a viewport pill. BREP is OpenCASCADE's exact native form. STL has no unit and is
millimetres by convention.

### An assembly as STL

On an assembly tab `export_stl` (and File › Export to `.stl`) writes every
visible placed body at its solved placement, the walk `export_visual`
takes, in the assembly's frame (`ui::ExportAssemblyStl`): what a mesher
wants of a whole car. The bodies are not fused, each stays its own shell,
and the chords are `stl_deflection_mm`, 0.1 mm left out: the print
defaults above are a part's, since an assembly is not printed. `body`
picks one of a part's bodies and is refused on an assembly. BREP stays a
part's.

## Exporting 3MF

`export_3mf {path, body?, deflection_mm?}` and File › Export to `.3mf`
write the active part or assembly as the 3MF core specification has it,
the mesh format slicers read in STL's place: a zip of XML holding meshes
with a stated unit, named objects, their placements and their colours. No
vendor metadata, so PrusaSlicer, Orca, Bambu Studio and Cura open it alike.
Both come through `ui::Export3mf` (`src/ui/ThreeMfExport.{h,cpp}`), which
writes through the 3MF core writer the [print job](../tolerances/README.md#print-jobs)
also uses (`src/core/io/ThreeMf.{h,cpp}`: the model XML, the package
parts and the zip, with no geometry of its own).

- **The structure is STEP's.** The file is built from the same model
  [STEP export](#exporting-step) builds (`BuildPartStepModel`,
  `BuildAssemblyStepModel`): one product per part, configuration, material,
  hand and assembly cut, so a part placed in two configurations is two
  meshes and a mirrored placement the other hand's mesh, never a reflected
  transform.
- **A part** is one object whose components are its non-reference bodies,
  each a mesh object of its own (not fused): a slicer loads one item made
  of parts it can still tell apart. A one-body part is its mesh object.
  `body` writes one body.
- **An assembly** writes each product's mesh once. A sub-assembly is an
  object of components, each with its placement, nested as the assembly
  is; the top level's placements are the build items, each carrying its
  occurrence's name as its `partnumber`. Hidden and suppressed occurrences
  are left out, and nothing is exploded.
- **Units and frame:** `unit="millimeter"`, the document's frame (Z up, as
  3MF's build volume is). Transforms are written in full precision,
  vertices as the shortest float that reads back.
- **Colour:** one `basematerials` group; each mesh object wears the colour
  STEP and glTF write (`ResolveBodyLook`), as sRGB, in a base material named
  after the body's material (after the body when it has none). A face with
  an appearance of its own gets a base material of its own (`… (face N)`)
  on its triangles.
- **The mesh** is the B-Rep meshed at `deflection_mm` on a copy (the
  document's own triangulation is not touched), welded by exact position
  and wound outward; a mesh body is written as its own triangles. Left out,
  the chord deviation is `export_stl`'s (`ui::PartChordDeviation`): 0.1 mm
  on an unprinted part and on an assembly, the print's on a printed part,
  and a coarser one asked for on a printed part is written and warned about.
- **Watertightness is reported, not mended.** 3MF asks every mesh to be
  closed; a body whose source B-Rep is not watertight, or whose triangles
  leave an edge not shared by exactly two, is written as it is and named in
  `not_watertight`.
- **Refused, nothing written:** a path that is a directory or in a folder
  that does not exist, `body` on an assembly or past the bodies, a document
  with nothing to write, `deflection_mm` outside [0.0001, 1000] mm, and
  `deflection` (named as `deflection_mm`).
- The answer: `objects` (of them `meshes`), `components`, `items`,
  `triangles` (each mesh once, however often placed), `materials`, the
  `deflection_mm` used and `deflection_from`, `watertight` and
  `not_watertight`.

## Exporting MJCF and URDF

`export_mjcf {path, collision?, floating?, drivers?, deflection_mm?,
timestep_s?}` and `export_urdf {path, collision?, floating?,
deflection_mm?}`, and File › Export to `.xml` / `.mjcf` or `.urdf` on an
assembly tab, write the assembly as a mechanism for a physics engine:
MuJoCo's MJCF, and URDF, which ROS, Gazebo, Isaac, PyBullet and MuJoCo read.
A motion study is kinematic ([what it leaves
out](../assemblies/README.md#not-built)); MuJoCo adds the dynamics -- a
spring that accelerates a mass, a follower that falls, impact, friction.
The app writes XML and links no MuJoCo. Both come through `ui::ExportSim`
(`src/ui/SimExport.{h,cpp}`), which reads the assembly into a `sim::Input`;
`sim::Build` (`src/core/io/SimModel.{h,cpp}`, pure) maps it to a
`sim::Model`, and `src/core/io/MjcfWriter` and `UrdfWriter` write that.
Everything is SI -- metres, kilograms, seconds, radians -- Z up, gravity
`0 0 -9.81`.

- **What it reads** is the assembly as last solved. Its leaves are
  Flatten's, each with the geometry it has in the assembly: a leaf an
  [assembly cut](../assemblies/README.md#assembly-cuts) reaches is written
  cut, as [STEP](#exporting-step) writes it. A [flexible
  placement](../assemblies/README.md#flexible-sub-assemblies) is read
  through `ExpandFlexible`, the copy the solver runs on: its moving
  occurrences are bodies of their own and its mates, relations and holds
  are the top's, named back by their path (`not_mapped` rows carry it).
  A solve that left an error, inside a flexible placement too, is refused,
  naming it: the model's starting pose would break its own constraints.
- **Bodies.** What cannot move against each other is one body: a fastened
  mate (a fastener mate too), a [joint](../assemblies/README.md#joints-and-attachment)
  mate, a rider and what it rides, a rigid sub-assembly's leaves, and a
  spring's or route's part with the body at its end a (visual only: that
  geometry bends as the mechanism moves). Grounded occurrences are the
  world body. A body's mass, centre and inertia are mass_properties' rows
  for its leaves and the [mass items](../assemblies/README.md#mass-items)
  on them, combined about its centre and written explicitly (`inertial`,
  `inertiafromgeom="false"`); its frame stands at its centre of mass on the
  world's axes. `merged` lists each body's occurrences. A moving body of
  unknown or no mass is refused, naming its leaves; a spring's or route's
  part with no material is left out of the mass, and said so.
- **Joints.** A spanning tree grows from the world over the remaining
  mates, sliders, cylindricals and planars first (they cannot close a
  loop), then the mates a relation, a study driver, a hold or a torsion
  spring reads. Each tree mate is a joint (or a few) in its child, at b's
  connector origin, on a's Z -- reversed when a's side is the child -- so
  a joint's coordinate is its mate's value. MJCF writes `ref` = the value
  as exported, so `qpos` reads the mate's own value; URDF has no `ref`, so
  each link's frame is its joint's at mate value 0 and the same holds.

  | mate | MJCF | URDF |
  |---|---|---|
  | revolute | hinge | revolute, continuous when unranged |
  | slider | slide | prismatic (unranged: ±1000 m) |
  | cylindrical | slide + hinge | prismatic + revolute through a massless link |
  | planar | slide x, slide y (+ the gap's slide when ranged), hinge | the same chain through massless links |
  | ball | ball (its cone as the range) | three revolutes about the body's axes |
  | fastened, joint | merged | merged |

  A planar's joints follow `MateAdjustFor`'s order (translate in a's plane,
  then turn), and where a's side is the child, turn first. A ranged value
  is the joint's `range`; an unranged slide is written unlimited and named.
  A body no mate holds to the ground is refused unless `floating: true`,
  which gives its component's heaviest body a free joint.
- **Loops** close as equalities: a revolute as two `connect`s on its axis
  (as far apart as the bodies are big), a ball as one. A loop only a
  slider, a cylindrical or a planar could close is refused, naming the
  mate: a point equality would leave the mechanism the wrong freedom. A
  closure between two bodies another mate already joins is listed as
  redundant. URDF holds a tree, so it lists every loop-closing mate as not
  held.
- **Relations.** Gear, chain, rack, screw, worm and linear are a joint
  equality, `polycoef="0 ratio 0 0 0"`: MuJoCo reads it about `qpos0`, the
  pose exported, so the phase is already held. Linear_n, epicyclic,
  planet and sum are a fixed tendon over their terms held by a tendon
  equality (a sum drives forward only in the app; MuJoCo holds the same
  equation both ways, as a differential does). Ratios and coefficients are
  converted to SI (mm per radian to m per radian). Cam, contact,
  intermittent, freewheel, click and table_2d have no equivalent: each is
  in `not_mapped`, its follower moving only as its own joint lets it and
  touching the cam as their hulls do. URDF writes the joint equalities as
  `mimic`, the offset read off the pose exported, and lists the rest.
- **Springs.** A spring is a spatial tendon between sites at its ends,
  `stiffness` its rate and `springlength` its free length plus
  preload / rate; a damper a tendon with its `damping`; either takes its
  solid and maximum lengths as its `range` when it has both. A torsion
  spring is its hinge's `stiffness` and `springref`. A force-table spring
  is not linear: left out. URDF holds none of them.
- **Drivers.** Each motion study's driven joint gets one actuator
  (`drivers`: `position`, default, `velocity` or `none`), its gains from
  the inertia below the joint, critically damped at a natural period of 50
  timesteps; a position servo's `ctrlrange` is the study's range, and the
  keyframe `as_exported` starts each servo at its joint's value. A
  configuration's hold on a mate is an active equality pinning its joint;
  a study's holds are written switched off (`active="false"`), since they
  hold only while that study runs. URDF has no actuators.
- **Timestep:** `timestep_s`, else a twentieth of the stiffest spring's
  period over the mass it moves when that is under MuJoCo's 0.002 s, else
  0.002 s; `timestep_from` says which (`stated`, `springs`, `default`).
- **Geometry.** Each part body is one mesh, written once per product (part,
  configuration, material, hand, assembly cut) as binary STL in metres in
  `<stem>_meshes/` beside the file, at `deflection_mm` (0.1), coloured as
  STEP colours it. `collision`: `hull` (default) collides each body as its
  convex hull, MuJoCo's own way, and `hull_excess` names the meshes whose
  hull is largest against their volume (worst first, up to five over
  1.1); `none` writes visuals only. Any other word -- `decompose`
  included: a convex decomposition is not built in -- is refused naming
  the two. Mated bodies are excluded from colliding (`<contact><exclude>`);
  URDF has no exclusion and says so. Friction is MuJoCo's default: the
  materials carry none.
- **Refused, nothing written:** an unknown `collision` or `drivers` word, a
  `timestep_s` not in (0, 0.1], a `deflection_mm` outside [0.0001, 1000], a
  part tab, a path in a folder that does not exist, a solve error, a loop
  only a slider closes, a moving body of unknown mass, a body held to
  nothing grounded without `floating`.
- **The answer:** the counts (MJCF: `bodies` besides the world, `joints`,
  `equalities`, `tendons`, `actuators`; URDF: `links`, `joints`), `merged`,
  `mesh_files` and `meshes_dir`, the timestep and `timestep_from` (MJCF),
  `hull_excess`, and `not_mapped`: [{kind, id, name, path, why}], a row for
  everything left out or held only approximately. File › Export's status
  line says how many items were not mapped.

The physics is checked against the app's own numbers in MuJoCo
(`tests/mjcf_export_smoke.py`): a pendulum's period, a four-bar's coupler
path, springs settling where `spring_equilibrium` puts them, a gear's and
an epicyclic's speeds; the python `mujoco` package is not a dependency,
and the [nightly run](../ui/testing.md#every-suite-runs-nightly) provides
it.

## Exporting visual meshes

`export_visual {path, deflection_mm?}` and the Export dialog write glTF (`.glb`
binary, `.gltf`), OBJ or PLY by extension (`src/cad/MeshExport.{h,cpp}`,
OpenCASCADE's `RWGltf_CafWriter` / `RWObj_CafWriter` / `RWPly_CafWriter`).

- `ui::BuildVisualExportItems` walks a part's bodies, or the active
  assembly's visible occurrences at their SOLVED placements (never exploded).
  Occurrences of one part share the underlying shape, so the writers emit
  instanced geometry. Reference bodies are left out. The answer names the
  tab it wrote (`document`, `kind` part or assembly): the active one, which
  a project opens on and a script may not have chosen. `deflection` (no
  unit) is refused, naming `deflection_mm`, as `export_stl`'s is.
- Materials are written as PBR (base colour, metallic, roughness) from the
  same colour resolver as STEP. A face with an appearance of its own carries
  its own material on its sub-shape, so the writer emits it as its own
  primitive.
- glTF is written in metres and Y-up, as the format defines; OBJ and PLY
  stay in millimetres, Z-up.
- Each placed item is an assembly label of its own in the XCAF document,
  named by its occurrence path and its id chain (`"Gangway/Board 03
  [2/17]"`, a multi-body part's body after a `-`; names are not unique, the
  ids are), holding one component that refers to the part's shape. The
  shape labels are shared by every occurrence of a part, which is what
  keeps the geometry instanced, so a name on them cannot tell two boards
  apart; the OBJ writer names a group by the labels it passes through, so
  the path is in the group's name (`g Gangway/Board 03 [2/17]/SOLID`), not
  only in its `usemtl`.

## The Export dialog

File > Export (`file.export`; `ui::ExportDialog` in `src/ui/FileDialogs.cpp`)
offers STEP first. A part tab offers STEP, 3MF, STL, BREP, glTF, OBJ and PLY; an
assembly tab STEP, 3MF, STL, the visual formats, MuJoCo (`.xml`, `.mjcf`)
and URDF ([MJCF and URDF](#exporting-mjcf-and-urdf)); a drawing tab SVG and PDF. After
the dialog everything is `ui::ExportActiveDocument(state, path)`, which the
tests drive directly because a native dialog cannot be driven -- except a
drawing tab's, which goes through `ui::ExportActiveDrawingWhenProjected` and
writes once its views have landed
([drawings](../drawings/README.md#projection-off-the-frame)). STL on an
assembly tab writes its placed bodies ([an assembly as
STL](#an-assembly-as-stl)); BREP there, and unknown extensions, are refused
by name.

## The STEP bake-off

`tools/step-bakeoff.py` measures the reader on files other programs wrote:
an occasional audit like `bench.py`, how an OpenCASCADE upgrade or a reader
patch is judged. `fetch MANIFEST` downloads a pinned corpus (each file's
URL and SHA-256, and a reference volume where one is known) into
`~/.cache/lobole/step-bakeoff/`, never the repository, since some corpora
are not ours to pass on, and refuses a file whose bytes are not the pinned
ones. `run BINARY MANIFEST` imports each file with `keep_origin` in a
headless instance of its own and prints per file whether it opened, the
import's warning, whether it is valid and closed (`check_geometry`), its
volume against the reference, the seconds, and the
[geometry record](../inspect/README.md#the-record-of-real-parts) of its
bodies (the largest tolerance, the loose entries, the deep check); `--dir
DIR` runs a local directory (STEP, IGES or BREP) with no reference, `--json
OUT` keeps the rows. `run` checks each cached file's SHA-256 again before
it reads it.

The pinned corpus is `tools/step-bakeoff-manifests/nist-pmi.json`: the 33
STEP files of NIST's MBE PMI test models (AP203 geometry only, AP203 and
AP242 with PMI, one tessellated), written by several CAD systems whose
names NIST removed, read out of NIST's own archive, which is pinned by its
SHA-256 as each file is. A reference is pinned only where the file states
one itself (the validation properties its writer computed): fourteen state
their volume, surface area and centroid, five of them in inches, converted.
Two statements are wrong and not pinned: `nist_stc_09`'s cubic-inch volume
labelled as millimetres, and `nist_ctc_05_asme1_rd`'s area, 0.19 % over what
another system's file of the same part states and both files measure.

### The STEP corpus as a test

    tools/step-bakeoff.py fetch tools/step-bakeoff-manifests/nist-pmi.json
    tools/ctest -C step_corpus -L step_corpus -j4
    tools/step-bakeoff.py bless build/lobole tools/step-bakeoff-manifests/nist-pmi.json

`check` (four shards, `step_corpus_<k>`, by a hash of the file's name) holds
each file to its row of `tests/step_corpus/nist-pmi.json`. It runs in the
nightly suites and on a merge that touches the reader or the writer
([what a merge runs](../ui/testing.md#what-a-merge-runs)). A run never
downloads: with a file missing from the cache every shard is skipped, naming
the `fetch` command. `export-breps BINARY MANIFEST DIR [-k REGEX]` writes
the bodies the files import as, for the [blend
scoreboard](../modeling/README.md#the-blend-scoreboard). A file is graded on

- opening, every body valid and closed (class `open`, `invalid`);
- the volume and the area it states, within 1e-5, and the centroid, within
  1e-5 of the bounding box's diagonal (`reference`). Another program
  integrated them over its own B-rep, so the limits sit just above the
  spread of the files that pass (3.7e-6 at the most);
- `export_step` and a second import giving the same bodies, solids and whole
  faces (counted as the [kernel cases](../modeling/README.md#kernel-cases)
  count them; a face the writer splits may come back as two), the volume and
  area within 1e-6, the centroid within 1e-6 of the diagonal, and a valid
  body where the first was (`export`, `roundtrip`).

A row is `pass`, or `known: <class>[+<class>] (<entry>)` with every class
the file fails in and its [known-bugs](../known-bugs.md) entry, never a
wider limit; beside it are the accepted numbers of the import, and a file
that moves from them by more than 1e-9 fails as `DRIFT`. A known file that
passes, or fails otherwise, fails the run. `bless` writes the numbers that
moved and the `pass` rows, and refuses while a failing file has no row.
`step_corpus_selftest` (headless suite, no app, no files) grades planted
results and checks that every file has a row. Of the 33 files 30 pass and
three are known. The PMI in the AP242 files is not graded: the import does
not read it ([not done](#not-done)).

## RPCs

| RPC | module | does |
|---|---|---|
| `import_step {path, as_assembly?, keep_origin?, units?, up_axis?, turn_deg?, allow_large_mesh?, representation?, min_sides?, placement?, scale?}` | RemoteProject | every 3D format, whatever the name says: STEP / IGES / STL / OBJ / PLY / glTF / BREP into the part, or a STEP or IGES as parts + an assembly, as the `import` job; a mesh as facets, recognised, a [mesh body](#mesh-bodies) or `auto` (`representation`); replies `up_axis`, `mesh` for a mesh, `representation` {chosen, why} and `recognition` for a recognised one |
| `import_sketch {path, sketch_id? \| plane?, units?, layers?, construction_layers?, keep_origin?}` | RemoteModeling | a DXF or SVG into a sketch ([sketching](../sketching/README.md#importing-dxf-and-svg)) |
| `export_step {path, part?, body?}` | RemoteProject | structured STEP of a part or the assembly |
| `export_stl {path, body?, stl_deflection_mm?}`, `export_brep {path, body?}` | RemoteProject | the active part: STL as one skin, bodies that meet fused, BREP as its bodies are; STL also every placed body of the assembly |
| `export_3mf {path, body?, deflection_mm?}` | RemoteProject | [3MF](#exporting-3mf) of the part or the assembly as placed |
| `export_visual {path, deflection_mm?}` | RemoteProject | glTF / OBJ / PLY of the part or assembly |
| `export_mjcf {path, collision?, floating?, drivers?, deflection_mm?, timestep_s?}`, `export_urdf {path, collision?, floating?, deflection_mm?}` | RemoteProject | the assembly as a mechanism for MuJoCo or URDF readers ([MJCF and URDF](#exporting-mjcf-and-urdf)); reached through `rpc()`, not an MCP tool of its own |
| `export_members {dir}` | RemoteTube | one STEP per tube member |
| `export_dxf` | RemoteSheetMetal | a flat pattern as R12 DXF |
| `export_print_job {path, plates, slicer_config?, name?}` | RemotePrint | a print job, one 3MF of plates for Bambu Studio ([print jobs](../tolerances/README.md#print-jobs)) |
| `add_feature` with `type: "Import"` | RemoteModeling | the feature directly; reports `recentred_by`, `up_axis` and a `placement` it was given |
| `align_import {feature_id, mode, point_mm?, points_mm?, distance_mm?, tolerance_mm?, onto?, pairs_mm?, region?}` | RemoteModeling | an Import's placement from a floor, three points, its principal axes, a known distance ([placing an import](#placing-an-import)) or a best fit onto another body ([laying a scan onto a body](#laying-a-scan-onto-a-body)) |

## Tests

| where | covers |
|---|---|
| `tests/test_step_export.cpp` | an assembly exports as its tree (each part once per configuration and material, placed by reference, sub-assemblies nested, hidden occurrences left out); a part is one named product of its bodies, each a named, coloured solid; an assembly read back is one part per product placed per instance (the plan, the tabs, the BOM); a one-solid compound keeps its name and colour; a face painted apart is a colour on that face in the STEP and its own primitive and material in glTF; visual export colours every occurrence as the screen does; an assembly tab writes STEP and STL and refuses BREP by name; a BREP holds every body as it is and names one that is not valid, an STL of a fuse the kernel got wrong holds the bodies, and bodies that do not meet are not fused |
| `tests/test_cadkernel.cpp` `[kernel]` | structured STEP import (names, colours, instances); our own glTF and PLY read back where they were written; STL units; the assembly import plan (centred parts, placed occurrences, a reflecting instance placed as the other hand); a several-body part read back body for body, a body of two solids one body, a one-body part of two solids not split; a face along its seam line read back whole (`tests/fixtures/occ/step-mirrored-sphere-seam.brep`); no XCAF document left open; each `auto` decision and its reason; each axis puts the 30 mm along Z and SolidWorks' front on −Y; a sketch on an imported face follows an axis change; R·P·R⁻¹; an older Import reloads unmoved; IGES names and colours as STEP's, surfaces sewn, a skipped one named, a box whose faces miss by 0.01 mm sewn shut at 1/5000 of its size and said, a face lifted 1 mm left open naming the tolerances tried; an open, an inside-out and a too-large imported solid named by the check; OBJ objects, colours and units; our STEP names Loböle |
| `tests/test_step_read.cpp` `[kernel][import]` | what the reader does to a STEP after OpenCASCADE: a line from 2500 km away, valid in every pose; surfaces beside a solid left out and named, a file of surfaces and a surface component brought in; a tessellated solid as a mesh body, into a part and as an assembly |
| `tests/fixtures/import/` | the fixtures and `make_fixtures.py` / `make_iges.cpp`, which wrote them: our box under real SolidWorks 2024 and Autodesk headers, the box with a face taken out of its shell (`box-open.step`), IGES as a solid, as surfaces and with a SolidWorks system ID, ezdxf DXFs, SVGs, an OBJ |
| `tests/golden/v190-import-up-axis.json` | `up_axis` and `turn_deg` round-trip; v97 and v103 reload as `none` |
| `tests/test_import_align.cpp` `[align]` | a placement's angles read back; composing an alignment is the matrix product; a mesh body and a B-Rep placed (moved vertices, volume, face names kept); the keys written, read and refused; floor on a tilted box as a mesh and as facets, then scaled by a known edge with the floor kept; three points; principal axes; the rim of an open scan on z = 0 with the figure standing; each refusal |
| `tests/test_mesh_register.cpp` `[register]` | [laying a scan onto a body](#laying-a-scan-onto-a-body): a bracket, a near-cube with one blind hole, a scan of half the bracket and a thin plate, each tilted off the axes, laid back from six seeded random rigid motions to within 0.015 mm and 0.01° of the motion applied (the noise is 0.05 mm); the plate's closest other attitude is it on its back, scored several times worse; a box (its own half turn) says so in its `note` and lands on one of its symmetries; an exact copy of a coarse CAD mesh (few triangles, sharp edges) laid to 1e-6 mm; the scale never changes; three pairs, and in a line refused; a region; a cancel; a datum fitted before a re-scan refits after it, its seed unmoved; `[slow]` a 500k-triangle scan under its CPU budget |
| `tests/golden/v213-import-placement.json` | `placement` and `scale` round-trip |
| `tests/sculta_import_smoke.py` | [organic shapes](sculta.md#the-fixtures-measured): the files in `tests/fixtures/import/sculta/`, which Sculta wrote: the STEP exact at its script's coordinates with `keep_origin` and a Fillet on its hole rims, `recentred_by` without; the glTF the same box; the organic STL a closed mesh body of its box, a Fillet refused naming it, a bore subtracted by a mesh `Boolean`, as `facets` cut by a bore |
| `tests/photo_sheet_gate.py`, `tests/photo_carve_smoke.py` | [photos to a reference mesh](photos.md#tests): the sheet is to scale; rendered photographs of a known block carve to its size, a lamp's shadow is warned about, the refusals |
| GUI `align/a_floor_picked_on_a_scan_is_one_undo_step` | the tool waits for a pick with Accept disabled, a click on the face previews it on the floor, Accept is one undo step and Undo puts it back; principal previews with no pick and Cancel puts it back |
| GUI `align/a_best_fit_runs_off_the_frame` | Best fit arms the onto pick with Accept disabled; a click on the other body runs the fit as an `align` job and lands a preview standing on it, saying the box is its own turn; Accept is one undo step and Undo puts it back |
| `tests/scan_align_smoke.py` | a noisy scan of a modelled box, turned and moved, laid onto the box by `best_fit` through the RPC (its bounding box the box's, the note, the B-Rep's chord), a datum on it, the placement and the datum read back after save and reopen; `cancel_align`: the `align` job listed, cancelled from another connection, the call refused and the document unchanged |
| `tests/test_assembly_flatten.cpp` | `Flatten`'s levels compose to exactly its world placement |
| [the kernel cases](../modeling/README.md#kernel-cases) `import` area | exporters' quirks (B-spline edges over tiny knot spans, a vertex off its edge, a cylinder written as a near-zero cone, a void shell oriented `.F.`, IGES trims end to start or with gaps) and our own STEP round trips, each held to its hand-worked answer |
| `tests/step_roundtrip_smoke.py` | [the STEP round trip](#step-round-trip): a hemisphere cut, a cut tangent to a wall and a body of two disjoint solids read back with their volume, solids and faces, valid; [PMI](#pmi): `export_step`'s `pmi` answer with and without GD&T, AP242 named in the file, `pmi: false` the data a part with none writes, the AP242 file read back as the part |
| `tests/test_step_export.cpp` `[pmi]` | [PMI](#pmi) written and read back with `STEPCAFControl_Reader`'s GD&T mode: a block's Ø20 H7 bore (Size_Diameter, 20, H, IT7, hole), its 60 mm +0.05/−0.02 length, datums A and B, flatness 0.05 on A's face and a Ø0.1 Ⓜ position on the bore to A then B, every object on its face found by centre and area, an AP242 header; no PMI, or `pmi` off, an AP214 file with none; a part placed twice one set of objects on its product, a printed press and a dangling face each in `not_written` with why, a mirrored placement's every item listed |
| `tests/headless_smoke.py` | STEP / STL / BREP round trips, `keep_origin`, `as_assembly`; every import fixture through `import_step` / `import_sketch` with its reply read |
| `tests/refused_calls_smoke.py` | an unknown `up_axis`, `units` on IGES, a drawing given to `import_step`, a scale of -1 and an unknown placement key; `align_import`'s unknown mode, a parameter of another mode, a point off the import, three points in a line, a missing distance; best_fit without `onto`, onto no feature or the import itself, with a `scale`, pairs in a line or two of them, a region of a third body or off the import, `onto` on a floor; each changing nothing |
| GUI `import/solidworks_part_stands_up_and_lies_down` | the pill, the editor's axis combo, undo |
| `tests/test_mesh_scan_import.cpp` `[mesh_body][import]` | [PLY and glTF](#ply-and-gltf): each encoding, colours, every representation, nodes placed in mm and stood up, each refusal, a cancel |
| `tests/test_mesh_import.cpp` `[interchange][import]` | counting a binary, an ASCII and a lying STL and an OBJ's polygons; the limit is where the law reaches the patient wait, and the refusal names the count, the time and the override; a mesh read reports its phases and stops on a cancel (STL and OBJ); a seeded import is the import of its file (bodies, names, volume, units) |
| `tests/import_job_smoke.py` | `import_step` of a mesh as a job: listed with its triangles, its fraction moving, other calls answered; a cancel from another connection answers the call and leaves the part; a second import refused; past the limit refused naming the count, the time and `allow_large_mesh` (and `add_feature` naming `import_step`), with it started; `--file` cancellable, landing, and past the limit refused naming `--allow-large-mesh` |
| GUI `import/a_mesh_import_runs_in_background`, `import/a_large_mesh_asks_first` | the modal says the triangles, lands, and its Cancel goes at once adding nothing; past the limit the ask's Cancel imports nothing and Import anyway starts the job |
| `tests/visual_export_smoke.py` | parses the binary glTF: meshes, materials, instancing; an assembly's OBJ groups named by their occurrence paths; an assembly's STL read back: its triangle count and bounds, `body` refused |
| `tests/test_three_mf.cpp` `[threemf]` | the 3MF model's structure (unit, base materials before the objects that wear them, a face's own material on its triangles, components and build transforms as row-vector matrices, names escaped); what the writer refuses; the zip read back entry by entry, every CRC; the print job's archive the bytes it was before the core writer moved out of it |
| `tests/export_3mf_smoke.py` | a three-body part read back with zipfile and xml: one object of three components, each mesh's volume that body's `mass_properties` volume within the chords, closed; a body's material and a face's appearance as base materials; an assembly with a part placed twice and a sub-assembly: the part's mesh once, every placed centroid where `mass_properties` puts it; the refusals write nothing; Bambu Studio's CLI (and PrusaSlicer's, when installed) slices the part's file at its height |
| GUI `interchange/a_3mf_from_file_export_is_the_rpcs` | File › Export to `.3mf` on a part and on an assembly writes the file the helper writes, and says so in the viewport |
| `tests/part_configuration_smoke.py` | one part placed in two configurations and two materials exports as two products |
| `tests/test_sim_export.cpp` `[mjcf]` | [MJCF and URDF](#exporting-mjcf-and-urdf): fastened and joint mates, riders and grounded occurrences merge; a slider-crank's tree takes the slider and closes on a revolute; a slider-only loop, an unknown or missing mass and nothing grounded refused (floating gives a free joint); a merged body's inertia about its centre; every relation kind in an equality or `not_mapped`; a rack's ratio in m per radian; a spring's rest length with its preload, a torsion spring on its hinge, a table left out; the options refused by name; the MJCF's `ref` and polycoef and the URDF's mimic offset; on a real assembly a fastened pair and a rigid sub-assembly one body whose inertia is mass_properties' in SI, and File › Export by extension, an assembly only |
| `tests/mjcf_export_smoke.py` | each export loaded and run in MuJoCo: a pendulum's period from MJCF and from URDF within 0.5 % of 2π√(I/mgd); a four-bar driven by its velocity actuator tracing the app's coupler path within 0.2 % of its crank, the URDF listing its loop; a slider on a spring and a damper and an arm on a torsion spring settling where `spring_equilibrium` puts them; a gear's ratio and an epicyclic's Willis within 1e-4; a flexible unit's crank chained to the top's drive and a rigid one grounded; an assembly cut's hole in the exported mesh; the refusals writing nothing. Skips (77) without the `mujoco` package; `mjcf_export_woodcutter_smoke` (`slow`) steps the woodcutter's mechanism 2 s at its drive |

`export_step` is an MCP tool, so a change to it is measured by the
benchmark's `reference.py`, `negative_controls.py` and `villain.py` too
(`benchmarks/README.md`).

## Not done

- Reading PMI from a STEP import into tolerances on the imported body's
  faces; a datum letter shared by two products of one assembly file (the
  writer keys datums by letter, so the second is listed, not written).
- A convex decomposition for collision (CoACD, V-HACD): `hull` collides a
  concave part as its hull, and `hull_excess` says where that is coarse.
- Running MuJoCo in the app: a `simulate` RPC bringing a trajectory back as
  a motion study's samples, to be played, filmed and clash-checked.
  `sim::Model` is kept apart from the writers so it could build the MuJoCo
  model directly.
- Friction from the materials, and a cam's or contact relation's follower
  held on its cam other than by the two hulls.

- **Lining up the photo meshes of several resting positions.** Each set of
  photos is its own mesh ([photos.md](photos.md)); the space common to
  them, which has no tent, has to be found by placing them by hand.
  `align_import best_fit` is pulled off-centre by the tents.
- IGES export.
- 3MF import (see [OBJ](#obj)).
- A glTF's or PLY's materials, textures and varied colours; a glTF's skins
  and morph targets (refused by name).
- A SolidWorks IGES header from a real file: the IGES row of the `auto`
  table rests on the STEP files' and a modelled global section.
- 3MF materials beyond a colour (the materials extension's PBR and
  textures), and 3MF's beam lattices and slices.
- A faster sewing of a mesh. The faces `BRepBuilderAPI_MakeShapeOnMesh`
  makes already share their edges, so a shell could be built from them
  directly, in linear time, instead of through the quilt. Unless it kept
  the faces in the sewing's order, it would rename every face of every
  mesh import already saved.
- Recognising a part with fillets everywhere as fast as sewing it: the
  rebuild's rounds make a 17,000-triangle Autodesk export about four times
  slower to read than its facets (6.8 s against 1.6 s), for a seventh of
  the faces. The rounds rebuild every face; only the demoted regions and
  their neighbours need to be.
- The SO-101 moving jaw: after 84 demotions its rebuilt volume is 0.7 %
  over the mesh's, past what the fits allow, and it is kept as facets,
  saying so. Which face adds the volume is not found yet.
- Small holes in Autodesk's export (`STLB ATF` in the header) are five- to
  seven-sided and not quite regular: they are listed as polygons kept flat,
  and the SO-101 upper arm's 2.1 mm hole stays one even at `min_sides: 5`,
  its widest facet turning past 72°.
- Recognising a mesh noisier than the precision it was written at (a scan, or a
  part re-saved through a mesh editor). Recognition's tolerance is quanta
  of the file's precision; one region at a time, a scan's noise is taken by
  `fit_primitive` and the datums fitted to it
  ([fitting a primitive to a mesh](../modeling/README.md#fitting-a-primitive-to-a-mesh)),
  but `SegmentAll` is not loosened to it.
- Reading PMI from a STEP file; an export writes it ([PMI](#pmi)).
- Fusion 360 (no server-side feature API) and native SolidWorks.
