#!/usr/bin/env python3
# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Integration test: a drawing's sheets and a sheet as DXF, through the RPC.

A plate with a bore drawn on two sheets: sheets added, renamed, reordered,
refused by name, a view moved between them, a sheet removed with what is on
it. The PDF is one page a sheet; an SVG or a DXF one file a sheet. The DXF is
read back by ezdxf -- an independent reader -- which must audit it clean (an
AC1015 file in millimetres, layers by kind) and find on its VISIBLE layer
exactly the view's visible edges, where list_drawing_geometry says they are,
and the dimension's value on DIMENSIONS. Headless
(docs/drawings/README.md#sheets, docs/drawings/README.md#dxf).

Usage: drawing_sheets_smoke.py <path-to-designer-binary>
Exits 77 (ctest SKIP_RETURN_CODE) after every other check where ezdxf is
not installed (shell.nix and CI's main job carry it).
"""
import math
import os
import shutil
import subprocess
import sys
import tempfile

try:
    import ezdxf  # noqa: E402
except ImportError:  # a stock container without it: the rest still runs
    ezdxf = None

from lobole.client import Client  # noqa: E402
from lobole.errors import Refused  # noqa: E402
from smoke_app import launch_app  # noqa: E402
from smoke_shapes import box  # noqa: E402


def expect(cond, msg):
    if not cond:
        raise AssertionError(msg)


def refused(d, method, needle, **params):
    try:
        d.call(method, **params)
    except Refused as e:
        expect(needle in str(e), f"{method} refused, naming {needle}: {e}")
        return
    raise AssertionError(f"{method} accepted {params}")


def near(a, b, tol=1e-3):
    return all(abs(x - y) <= tol for x, y in zip(a, b))


def check_dxf(dxf, geo):
    """The DXF of the top view's sheet, as ezdxf reads it."""
    doc = ezdxf.readfile(dxf)
    auditor = doc.audit()
    expect(not auditor.has_errors,
           f"ezdxf audits it clean: {[str(e) for e in auditor.errors]}")
    expect(doc.dxfversion == "AC1015", f"R2000: {doc.dxfversion}")
    expect(doc.header["$INSUNITS"] == 4, "millimetres")
    layers = {layer.dxf.name for layer in doc.layers}
    for name in ("VISIBLE", "HIDDEN", "CENTER", "DIMENSIONS", "TEXT",
                 "TITLE", "FRAME"):
        expect(name in layers, f"layer {name}: {layers}")
    expect(doc.layers.get("HIDDEN").dxf.linetype == "DASHED",
           "hidden lines are dashed by their layer")
    msp = doc.modelspace()
    visible = list(msp.query('*[layer=="VISIBLE"]'))
    want_rows = [g for g in geo if g["visible"]]
    expect(len(visible) == len(want_rows),
           f"{len(visible)} entities for {len(want_rows)} visible edges")
    for g in want_rows:
        if g.get("type") == "circle" and g.get("closed"):
            hit = [e for e in visible if e.dxftype() == "CIRCLE"
                   and near(e.dxf.center, g["center"])
                   and abs(e.dxf.radius - g["radius"]) < 1e-3]
        else:
            hit = [e for e in visible if e.dxftype() == "LINE" and (
                (near(e.dxf.start, g["p1"]) and near(e.dxf.end, g["p2"]))
                or (near(e.dxf.start, g["p2"])
                    and near(e.dxf.end, g["p1"])))]
        expect(len(hit) == 1, f"{g} is one entity of the DXF")
    # The bore is 2:1 on the sheet: Ø10 drawn as a radius-10 circle.
    circles = [e for e in visible if e.dxftype() == "CIRCLE"]
    expect(len(circles) == 1
           and math.isclose(circles[0].dxf.radius, 10.0, abs_tol=1e-6),
           "the bore, a CIRCLE at its sheet size")
    # Ø is TEXT's %%c, which a reader draws as Ø.
    dim_text = [e.plain_text()
                for e in msp.query('TEXT[layer=="DIMENSIONS"]')]
    expect(dim_text == ["Ø10"], f"the dimension's value: {dim_text}")
    title = [e.dxf.text for e in msp.query('TEXT[layer=="TITLE"]')]
    expect("SHEET" in title and "1 / 2" in title,
           f"the title block names its sheet: {title}")
    expect(len(msp.query('*[layer=="FRAME"]')) == 2, "paper and border")


def main():
    binary = sys.argv[1]
    env = dict(os.environ)
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    tmp = tempfile.mkdtemp(prefix="designer_dwgsheets_")
    env["XDG_STATE_HOME"] = tmp
    env["XDG_CONFIG_HOME"] = os.path.join(tmp, "config")
    app = launch_app(binary, env=env)
    try:
        d = Client.wait_for(app.port)
        d.call("new_project")
        # A 60 x 40 x 8 plate with a Ø10 bore through it.
        d.call("add_part", name="plate")
        box(d, (-30, -20, 0), (60, 40, 8), "plate")
        centre = d.call("add_feature", feature={
            "type": "Sketch", "name": "centre",
            "plane": {"origin": [0, 0, 8], "normal": [0, 0, 1],
                      "uAxis": [1, 0, 0]},
            "entities": [{"type": "point", "p": [0, 0]}]})
        d.call("add_feature", feature={
            "type": "Hole", "name": "bore", "sketch_id": centre["id"],
            "hole_kind": "simple", "diameter": 10.0, "through": True})

        d.call("create_drawing", name="plate-dwg", sheet={"size": "a4"})
        sheets = d.call("list_drawing_sheets")["sheets"]
        expect(len(sheets) == 1 and sheets[0]["name"] == "Sheet 1"
               and sheets[0]["active"], f"one sheet to start: {sheets}")
        first = sheets[0]["id"]
        top = d.call("add_drawing_view", source="plate", orientation="top",
                     scale=2.0, position=[120, 120])["id"]
        d.call("set_drawing_view", id=top, show_hidden=False)

        # --- a second sheet: named, refused by name, its own paper ---------
        refused(d, "add_drawing_sheet", "already has a sheet named",
                name="Sheet 1")
        refused(d, "add_drawing_sheet", "unknown sheet size 'b5'",
                name="Details", size="b5")
        added = d.call("add_drawing_sheet", name="Details", size="a3")
        details = added["id"]
        expect(added["active"] and added["index"] == 1
               and added["size"] == "a3"
               and abs(added["extent"][0] - 420.0) < 1e-9,
               f"the new sheet follows the active one, shown: {added}")
        front = d.call("add_drawing_view", source="plate",
                       orientation="front", scale=1.0,
                       position=[200, 150])
        expect(d.call("list_drawing_views")["views"][1]["sheet"] == details,
               "a view added names no sheet: it goes on the active one")
        refused(d, "set_drawing_sheet", "no sheet \"Nope\"", sheet="Nope",
                landscape=False)
        refused(d, "set_drawing_sheet", "'Sheet 1' (", sheet="Nope")
        refused(d, "set_drawing_view", "no sheet 99", id=top, sheet=99)
        # Renamed and moved to the front of the order.
        moved = d.call("set_drawing_sheet", sheet="Details", name="Sections",
                       index=0)
        expect(moved["name"] == "Sections" and moved["index"] == 0,
               f"renamed and moved first: {moved}")
        order = [s["name"] for s in d.call("list_drawing_sheets")["sheets"]]
        expect(order == ["Sections", "Sheet 1"], f"the order: {order}")
        d.call("set_drawing_sheet", sheet=details, index=1)

        # A view to the other sheet and back; the counts follow it.
        d.call("set_drawing_view", id=top, sheet="Sections")
        rows = {s["id"]: s for s in d.call("list_drawing_sheets")["sheets"]}
        expect(rows[details]["views"] == 2 and rows[first]["views"] == 0,
               f"the top view moved: {rows}")
        d.call("set_drawing_view", id=top, sheet=first)

        # A dimension on the top view: the bore's Ø.
        d.call("set_drawing_sheet", sheet=first, active=True)
        d.call("update_drawing")
        geo = d.call("list_drawing_geometry", view=top)["geometry"]
        bore = [g for g in geo if g.get("type") == "circle" and g["visible"]]
        expect(len(bore) == 1, f"the bore in the top view: {bore}")
        dim = d.call("add_drawing_dim", view=top, kind="diameter",
                     refs=[{bore[0]["kind"] if bore[0]["kind"] == "edge"
                            else "sil_face": bore[0]["ref"]}],
                     offset=[25, 25])
        expect(dim["resolved"] and dim["text"] == "Ø10", f"the Ø: {dim}")
        d.call("add_drawing_note", text="SEE SHEET 1", position=[60, 260],
               sheet="Sections")
        notes = d.call("list_drawing_notes")["notes"]
        expect(notes[-1]["sheet"] == details, f"a free note's sheet: {notes}")
        chk = d.call("check_drawing")
        expect(all("sheet" in i for i in chk["issues"]),
               f"each issue names its sheet: {chk['issues']}")

        # --- the PDF: a page a sheet ---------------------------------------
        pdf = os.path.join(tmp, "plate.pdf")
        out = d.call("export_drawing", path=pdf)
        expect(out["files"] == [pdf] and out["sheets"] == 2, f"PDF: {out}")
        data = open(pdf, "rb").read()
        expect(data.count(b"/Type /Page ") == 2 and b"/Count 2" in data,
               "two pages")
        expect(b"(1 / 2)" in data and b"(2 / 2)" in data,
               "each title block numbers its sheet")
        one = os.path.join(tmp, "only.pdf")
        d.call("export_drawing", path=one, sheet="Sections")
        expect(open(one, "rb").read().count(b"/Type /Page ") == 1,
               "a PDF of one named sheet is one page")

        # --- SVG: a file a sheet --------------------------------------------
        svg = os.path.join(tmp, "plate.svg")
        out = d.call("export_drawing", path=svg)
        want = [os.path.join(tmp, "plate-1.svg"),
                os.path.join(tmp, "plate-2.svg")]
        expect(out["files"] == want, f"an SVG a sheet: {out['files']}")
        expect(all(os.path.exists(f) for f in want), "both written")
        expect('viewBox="0 0 297 210"' in open(want[0]).read()
               and 'viewBox="0 0 420 297"' in open(want[1]).read(),
               "each its own paper")
        refused(d, "export_drawing", "no sheet \"Missing\"",
                path=os.path.join(tmp, "x.svg"), sheet="Missing")
        refused(d, "export_drawing", "use .svg, .pdf or .dxf",
                path=os.path.join(tmp, "x.dwg"))

        # --- DXF, read by ezdxf ---------------------------------------------
        dxf = os.path.join(tmp, "plate.dxf")
        out = d.call("export_drawing", path=dxf, sheet=first)
        expect(out["files"] == [dxf], f"one sheet, one file: {out}")
        # Without `sheet`, a DXF a sheet, like an SVG.
        out = d.call("export_drawing", path=os.path.join(tmp, "both.dxf"))
        expect(len(out["files"]) == 2
               and all(os.path.exists(f) for f in out["files"]),
               f"a DXF a sheet: {out['files']}")
        if ezdxf is not None:
            check_dxf(dxf, geo)


        # --- the drawing reopens with its sheets ----------------------------
        proj = os.path.join(tmp, "sheets.lob")
        d.call("save_project", path=proj)
        d.call("new_project")
        d.call("open_project", path=proj)
        d.call("set_active_part", name="plate-dwg")
        names = [s["name"] for s in d.call("list_drawing_sheets")["sheets"]]
        expect(names == ["Sheet 1", "Sections"], f"reopened: {names}")

        # --- removing a sheet takes what is on it; the last is kept ---------
        gone = d.call("remove_drawing_sheet", sheet="Sections")
        expect(len(gone["views"]) == 1 and gone["notes"] == 1,
               f"its view and its note went with it: {gone}")
        refused(d, "remove_drawing_sheet", "at least one sheet",
                sheet="Sheet 1")
        d.call("undo")
        expect(len(d.call("list_drawing_sheets")["sheets"]) == 2,
               "undo puts the sheet back")
        if ezdxf is None:
            print("drawing_sheets_smoke: ezdxf not installed; everything "
                  "but reading the DXF back passed, skipping")
            return 77
        print("drawing_sheets_smoke: OK")
        return 0
    finally:
        app.terminate()
        try:
            app.wait(timeout=5)
        except subprocess.TimeoutExpired:
            app.kill()
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    sys.exit(main())
