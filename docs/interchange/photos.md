# Photos to a reference mesh

A real object, photographed with a phone on a printed sheet, comes in as a
mesh at true size to model against. It is for the person with calipers and
no scanner: the calipers give the sizes that have to fit, the mesh gives
the shape between them.

It is `lobole.photo` in the Python package, behind the `photo` extra
(`pip install 'lobole[photo]'`: OpenCV and numpy). Without the extra it
refuses, naming the install. Nothing of it is in the app: the mesh is
imported like any other ([mesh bodies](README.md#mesh-bodies)). Nor is it a
tool of the MCP server, whose
[surface is kept small](../scripting/mcp.md#the-tool-surface): an agent
runs it with `execute_script`, [below](#from-an-agent).

## What it is, and is not

The sheet carries a ring of AprilTag 36h11 tags of known size, which places
the camera of every photo. The mesh is the space no photo saw paper
through, a visual hull:

- **Never smaller than the object, in soft light.** It is larger wherever
  no photo looked along the object's side. A wall seen from above is carved
  exactly at the table and at its top edge, and bulges between.
- **Its top is not the object's.** With no photo from the side a tent of
  unseen space stands on the object. The object's height is a width in the
  mesh of another resting position: photograph it lying, then on its edge.
- **Hollows never show.** A pocket, a blind hole, any dent no outline
  shows, stays filled.
- **The object is darker than the paper**, and fits inside the ring (140 x
  227 mm on A4).

Surface detail, hollows and anything larger than the sheet are a
photogrammetry tool's work. What this has over one is a plain, dark or
shiny object, which gives such a tool nothing to match; four or five
photos; true size without a reference added afterwards; seconds to run.

What it measured. A 68 x 35.5 x 26 mm earbud case, four or five hand-held
12 MP photos a resting position, outdoors in open shade: the largest
cross-section read 68.8 x 28.1 standing on one edge, 67.7 x 36.5 lying flat,
69.1 x 28.3 on the other edge, so within about 1 mm along the length and
1 to 2.3 mm large across. The same case under one room lamp read 71.6 x
37.6, and came back with the warning below. An agent given the three
daylight meshes and only the app's commands modelled the case at 66.5 x
34.8 x 26.5.

## Taking the photos

1. `lobole-photo sheet sheet.pdf` (`--paper letter` for US Letter). Print
   at 100 % ("actual size", no fit to page) on matt paper.
2. With calipers, measure the two check lengths, nominally 140 mm: between
   the two ticks under the top row of tags, and between the two beside the
   left column. A printer scales its feed and its carriage separately.
3. Lay the sheet flat on something hard, the object inside the ring.
4. Soft, even light: open shade outdoors, or an overcast window. No flash
   and no single lamp. A hard shadow is taken for object.
5. Four or five photos from different sides, 20 to 40 degrees off straight
   down and one from above, the whole ring in each if it fits. The main
   (1x) camera; an ultra-wide lens bends the sheet. Do not move the object
   or the sheet between them.
6. Turn the object onto another side and take another set, for its height.

## Carving

```
lobole-photo carve a.jpg b.jpg c.jpg d.jpg --out object.stl \
    [--check-x-mm 140.3 --check-y-mm 139.8] [--outlines DIR]
```

or `lobole.photo.carve(photos, mesh_path, check_x_mm, check_y_mm,
overlay_dir)`. One set is one resting position; lining the meshes of
several up is left to whoever models against them.

The mesh is in millimetres: X along the sheet's short side, Y up the page
from its bottom-left corner, Z up, the table at Z = 0. That corner is where
the TAGS say the page's is. A printer that puts the ring a few mm off
centre moves the paper's own corner, not this one.

The reply:

| | |
|---|---|
| `mesh` | `path`, `triangles`, `closed`, `volume_mm3` |
| `bbox_mm` | `min`, `max` of the mesh, the tent included |
| `section_mm` | the largest cross-section: `length` and `width` of the smallest rectangle round it, `at_height` |
| `top_mm` | the mesh's top: the object is no taller |
| `reliable_below_mm` | the highest level whose cross-section is still nine tenths of the largest; above it the mesh is closing into the tent |
| `outline_spread_mm` | how far `section_mm` moved between two ways of starting the cut-out (below) |
| `print_scale` | `x`, `y` from the check lengths; `measured` false when none was given |
| `camera` | `focal_px`, `k1`, `k2`, and `from`: calibrated \| exif \| perspective |
| `photos[]` | `tags` found, `sheet_rms_mm`, `tilt_deg` off straight down, `camera_height_mm` |
| `outlines[]` | with `--outlines`/`overlay_dir`: each photo with the mesh's outline drawn on it. Look at them before believing a number. |
| `reading` | what the mesh can be trusted for, in a sentence or two: the first section of this page |
| `warnings[]` | below |

**Refused**, naming the photo or the number: fewer than three photos; a
photo with fewer than six of the sheet's tags, or that is not an image;
photos of different sizes, or of different sheets; a check length more
than 10 % off nominal; a sheet too dark to tell paper from object; nothing
darker than paper inside the ring; no space that is dark in all the photos
(the object or the sheet was moved).

**Warned about**, the mesh still written:

- `outline_spread_mm` over 1: hard shadows are being taken for object and
  the sizes can be several mm large. Retake in soft light.
- the object reaches the ring of tags, and is cut off there;
- a photo fits the sheet to worse than 0.8 mm (a curled sheet, a blurred
  shot);
- every photo looks nearly straight down, so the tent is at its largest.

## From an agent

Through the MCP server's `execute_script`, where the client is `d` and the
package is importable. The sheet, once, for the person to print:

```python
from lobole import photo
print(photo.write_sheet("/path/to/sheet.pdf"))   # paper="letter" for US Letter
```

Then, for each resting position, its photos to a mesh, imported where it
was carved (`keep_origin`), so the mesh stands on Z = 0 as the object stood
on the sheet:

```python
from lobole import photo
r = photo.carve(["/path/a.jpg", "/path/b.jpg", "/path/c.jpg", "/path/d.jpg"],
                "/path/to/flat.stl", overlay_dir="/path/to/flat-outlines")
d.call("import_step", path=r["mesh"]["path"], keep_origin=True)
print(r)
```

Read the reply's `warnings` and `reading`, and look at the `outlines`
pictures. Then measure the mesh with the app: `section` at a height below
`reliable_below_mm` gives its `extents` there, `mass_properties` its box
along its own axes (`obox_mm`), and `compare_scan` with `box_mm` how far a
model is from the part of the mesh worth trusting
([measuring](../inspect/README.md#extents)). A photo that cannot be used
ends the script with the refusal on stderr.

## How it works

`python/lobole/photo/`, in the order it runs:

- **`sheet.py`** is the layout: per paper size, the tags' places, the clear
  middle and the four ticks. Each paper has its own tag ids (A4 from 0,
  Letter from 100), so a photo says which sheet it shows. `write_pdf`
  writes the page directly, as rectangles and two lines of a standard
  font: nothing a driver can scale apart from the tags.
- **`cameras.py`** finds the tags (OpenCV's ArUco detector, sub-pixel
  corners). A blurred tag now and then decodes as another, tens of mm from
  where the rest put it, so the tags that disagree with a robust fit of the
  page are dropped. A landscape photo is turned upright: one lens, one
  frame. With four or more photos, one of them at least 15 degrees off
  straight down, the focal length and two radial terms are calibrated on
  the set itself (principal point at the centre, square pixels), starting
  from the EXIF focal length or else from what the perspectives imply; a
  fit that lands outside 0.7 to 1.4 of the start is thrown away. Then each
  camera is placed from its tags. The print scale multiplies the sheet's
  coordinates before any of this.
- **`outline.py`** decides which pixels are object. Brightness as a share
  of the paper's says what is surely object (under 0.15) and surely paper
  (over 0.80). The band between, where a sky-lit face and a shadow look
  alike, goes to a graph cut (GrabCut), which runs the boundary along the
  photo's strongest edges: a real edge is sharp and a soft shadow's is not.
  A level inside the band (the seed) only says which side a pixel starts
  on. Holes inside an outline are filled, on the page only: a dark floor
  round the sheet is an outline too.
- **`hull.py`** carves. A voxel survives if in every photo it lands on
  object, or on the tag ring or off the photo, where dark says nothing; and
  on object proper in at least half of them, or a sliver of space that only
  ever lands on tags survives too. Coarse (2 mm) over the clear middle to
  find the object, then 0.5 mm round it; the piece with the largest
  footprint is kept. The whole is done for two seeds, 0.42 and 0.55. In
  soft light they agree to a tenth of a millimetre; where a lamp's shadow
  sits in the band they do not, and the difference is `outline_spread_mm`.
  A shadow as dark as the object is the object to any reading of
  brightness, and is not caught.
- **`mesh.py`** turns the voxels into a closed surface by surface nets on a
  blurred copy (a vertex in every cell the surface crosses, a quad on
  every grid edge that crosses it), closed flat on the table, coarsened
  until it is under 40 000 triangles. Where two inside samples touch only
  across a face's diagonal the surface could run either way, and surface
  nets runs it both, leaving an edge shared by four triangles that the app
  rightly calls open; those samples' neighbours are filled first, which
  keeps the surface outside what it was.

## Tests

- `tests/photo_carve_smoke.py`: photographs rendered there of a rounded
  60 x 34 x 22 mm block on the sheet (a pinhole camera, blur, noise, uneven
  light). The mesh is closed, stands where the block stood, and its largest
  cross-section is between 0.6 mm under and 3 mm over the block's; a sheet
  printed 1.2 % and 0.4 % large reads the same with its check lengths
  given; a Letter sheet is known by its tags; a lamp's shadow is warned
  about; the refusals above. No real photograph is in the repository.
  Forty seconds, so it is labelled `heavy_photo`: out of the fast lane, run
  by a merge that touches `lobole.photo`
  ([the area suites](../ui/testing.md#the-area-suites)).
- `tests/photo_sheet_gate.py`: each paper's PDF read back from its own
  drawing operators, and through `pdftoppm` where that is installed: the
  page's size, every tag corner within a third of a pixel at 300 dpi, the
  ticks 140 mm apart.
- `tests/mcp_smoke.py`: the server's instructions point here, `help()`
  serves this page, and the script above run with `execute_script` leaves
  one closed mesh body where it was carved, or without the extra ends
  naming the install.

All three skip, saying so, where OpenCV is not installed.
