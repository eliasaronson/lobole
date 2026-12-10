# Organic shapes: a mesh modeller beside Loböle

A feature history is for shape that has a dimension: a plate, a bore, a
seat, a flange. A grip, a handle, a pebble or a figure, subdivided, twisted
and bent, is a mesh modeller's work, and building one from sketches and
lofts costs many turns for a worse result. The cheaper route is to model
the organic body in a mesh modeller and import it.

[Sculta](https://github.com/wrong-nebula/sculta) is one an agent can drive:
a headless modeller, a separate GPL-3.0 project, scripted in a small pipe
language. Its own documentation is the reference for that language
([README](https://github.com/wrong-nebula/sculta#readme)); nothing of it is
repeated here. It writes STEP, STL and glTF, which `import_step` already
reads. Files cross between the two; no code does.

## What goes where

- **In the mesh modeller:** the organic body, its overall shape.
- **In Loböle:** every hole, seat, thread and mating face, and anything
  else that carries a tolerance or meets another part. They are features
  after the Import, so they are exact, named and driven by variables, and
  the organic body can be replaced without redrawing them.

## Exporting

- **Declare millimetres in the script**: `units("mm")`. Sculta's default
  unit is the metre.
- **STEP where the shape allows.** A mechanical shape is written as exact
  faces (planes, cylinders, cones, spheres, tori) and the file carries its
  unit, so it arrives as a true B-Rep: a fillet on a hole rim builds.
- **STL for an organic shape.** A subdivided or deformed shape is written to
  STEP as one planar face per triangle: the 1,536-triangle grip below is a
  1.1 MB STEP and a 77 KB STL. An STL carries no unit, so the import's
  `units` must say what the script declared (`mm`, the default).
- **glTF (`.glb`)** is metres and Y up by its format: Sculta scales to
  metres on export, and the importer reads millimetres and stands it on Z
  ([PLY and glTF](README.md#ply-and-gltf)).

## Importing

```
rpc('import_step', {'path': '/abs/grip.stl', 'keep_origin': true})
```

- **`keep_origin: true`**, because an import is centred on its bounding box
  otherwise; the answer's `recentred_by` says how far it was moved
  ([importing into a part](README.md#importing-into-a-part)). With it, the
  body lands at the coordinates the script gave it.
- **The answer says what the body became**: `representation` `{chosen,
  why}`. A mechanical STL is recognised into true faces; an organic one
  arrives as a mesh body ([mesh bodies](README.md#mesh-bodies)).
- **A mesh body** is measured (`mass_properties`), sectioned, checked
  (`check_geometry`) and exported as it is. It has no faces or edges, so a
  Fillet, or a feature's cut, on it is refused, naming the body.
- **To cut an interface into an organic body**, model the cutter as a body
  of its own (a Cylinder with `mode: new_body`, a sketch extruded as a new
  body) and subtract it with a `Boolean`: with a closed mesh operand it
  runs on triangles and the result is a mesh body
  ([mesh booleans](../modeling/README.md#mesh-booleans)). Where a later
  feature needs the cut's faces (a fillet on its rim, a Hole on a face),
  import with `representation: facets` instead: the triangles sewn into a
  solid, one face each, which features cut directly. That is affordable at
  a few thousand triangles; past that, keep the interface on a part of its
  own beside the mesh body.

## The fixtures, measured

`tests/fixtures/import/sculta/` holds two scripts, the files Sculta wrote
from them, and `make.sh`, which wrote them. `tests/sculta_import_smoke.py`
imports each:

| file | the script | in Loböle |
|---|---|---|
| `flange.step` | an 80 x 50 x 10 mm plate, a 24 mm bore, four 6.6 mm holes, moved to x 60..140, z 0..10 | one solid at those coordinates with `keep_origin`; `recentred_by` [-100, 0, -5] without; a 0.5 mm Fillet on the four top hole rims builds |
| `flange.glb` | the same | the same box: metres read as mm, Y up stood on Z |
| `grip.stl` | a 30 mm cylinder 60 mm tall, subdivided, twisted, bent and decimated | a closed mesh body of 1,536 triangles, 33.2 x 29.9 x 67.0 mm; a Fillet refused naming it; an 8 mm bore subtracted by a `Boolean`, a closed mesh body again; as `facets`, a solid the bore cuts as a feature |

## From an agent

The server serves this page as `help('organic-shapes')`. Sculta runs where
the agent has a shell, or through its own MCP server; the path handed to
`import_step` is read by the app, so it must be a path on the app's
machine.
