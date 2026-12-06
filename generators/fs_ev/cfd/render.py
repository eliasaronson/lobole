# SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
# SPDX-License-Identifier: AGPL-3.0-or-later

"""Pictures of a finished case, with ParaView offscreen (pvbatch):

  of.sh pvbatch --force-offscreen-rendering render.py CASE_DIR OUT_PREFIX

- <prefix>_cp_iso.png, _cp_under.png: the pressure coefficient on the car
  (both halves: the half mirrored), from above-front and from below;
- <prefix>_u_centre.png: the velocity over the free stream on the
  centre plane, from the side; _u_rear.png the same, closer, round the
  floor's end, the diffuser and the rear wing;
- <prefix>_cp_ground.png: the pressure coefficient on a plane 15 mm over
  the road, from above (the floor's suction).
"""
import json
import os
import sys

from paraview.simple import (OpenFOAMReader, Calculator, Reflect, Slice,
                             Show, Hide, GetActiveViewOrCreate, ColorBy,
                             GetColorTransferFunction, SaveScreenshot,
                             MergeBlocks, UpdatePipeline, ExtractBlock,
                             GetScalarBar)

case, prefix = sys.argv[1], sys.argv[2]
meta = json.load(open(os.path.join(case, "case.json")))
U = meta["speed_m_s"]
q = 0.5 * U * U                                  # kinematic

r = OpenFOAMReader(FileName=os.path.join(case, "case.foam"))
r.CaseType = "Decomposed Case"
r.MeshRegions = ["internalMesh"] + [f"patch/{p}" for p in meta["patches"]]
r.CellArrays = ["p", "U"]
r.UpdatePipelineInformation()
r.UpdatePipeline(max(r.TimestepValues))
t_last = max(r.TimestepValues)

view = GetActiveViewOrCreate("RenderView")
view.ViewSize = [1600, 900]
view.Background = [1, 1, 1]
try:
    view.UseColorPaletteForBackground = 0
except AttributeError:
    pass
view.OrientationAxesVisibility = 0
view.ViewTime = t_last

patches = ExtractBlock(Input=r)
patches.Selectors = [f"/Root/boundary/{p}" for p in meta["patches"]]
surf = MergeBlocks(Input=patches)
cp = Calculator(Input=surf, AttributeType="Cell Data", ResultArrayName="Cp",
                Function=f"p/{q}")
full = Reflect(Input=cp, CopyInput=1)
full.PlaneMode = "Y Min"          # the symmetry plane: the domain's y = 0

lut = GetColorTransferFunction("Cp")
lut.ApplyPreset("Cool to Warm", True)


def fix(lt, lo, hi):
    """A fixed range, so the cases' pictures compare."""
    lt.AutomaticRescaleRangeMode = "Never"
    lt.RescaleTransferFunction(lo, hi)


def cam(pos, focal, up, scale=None):
    c = view.GetActiveCamera()
    c.SetPosition(*pos)
    c.SetFocalPoint(*focal)
    c.SetViewUp(*up)
    if scale:
        view.CameraParallelProjection = 1
        view.CameraParallelScale = scale
    else:
        view.CameraParallelProjection = 0


d = Show(full, view)
ColorBy(d, ("CELLS", "Cp"))
d.SetScalarBarVisibility(view, True)
fix(lut, -2.0, 1.0)
bar = GetScalarBar(lut, view)
bar.Title = "Cp"
bar.ComponentTitle = ""
bar.TitleColor = bar.LabelColor = [0, 0, 0]
cam((-2.6, 2.8, 2.0), (0.6, 0.0, 0.35), (0, 0, 1))
SaveScreenshot(prefix + "_cp_iso.png", view)
cam((0.6, 0.0, -4.0), (0.6, 0.0, 0.2), (0, -1, 0), 1.25)
SaveScreenshot(prefix + "_cp_under.png", view)

# the ground plane's suction, 15 mm up
sl = Slice(Input=r)
sl.SliceType = "Plane"
sl.SliceType.Origin = [0.0, 0.0, 0.015]
sl.SliceType.Normal = [0.0, 0.0, 1.0]
cpg = Calculator(Input=sl, AttributeType="Cell Data", ResultArrayName="Cp",
                 Function=f"p/{q}")
cpgf = Reflect(Input=cpg, CopyInput=1)
cpgf.PlaneMode = "Y Min"
Hide(full, view)
dg = Show(cpgf, view)
ColorBy(dg, ("CELLS", "Cp"))
dg.SetScalarBarVisibility(view, True)
fix(lut, -1.5, 0.5)
cam((0.6, 0.0, 4.0), (0.6, 0.0, 0.0), (0, 1, 0), 1.25)
SaveScreenshot(prefix + "_cp_ground.png", view)
Hide(cpgf, view)

# the centre plane: |U| / U
sc = Slice(Input=r)
sc.SliceType = "Plane"
sc.SliceType.Origin = [0.0, 0.002, 0.0]
sc.SliceType.Normal = [0.0, 1.0, 0.0]
um = Calculator(Input=sc, AttributeType="Cell Data", ResultArrayName="U_U0",
                Function=f"mag(U)/{U}")
du = Show(um, view)
ColorBy(du, ("CELLS", "U_U0"))
lu = GetColorTransferFunction("U_U0")
lu.ApplyPreset("Turbo", True)
fix(lu, 0.0, 1.4)
du.SetScalarBarVisibility(view, True)
b2 = GetScalarBar(lu, view)
b2.Title = "|U| / U0"
b2.ComponentTitle = ""
b2.TitleColor = b2.LabelColor = [0, 0, 0]
cam((0.9, -6.0, 0.6), (0.9, 0.0, 0.6), (0, 0, 1), 1.6)
SaveScreenshot(prefix + "_u_centre.png", view)
cam((1.8, -6.0, 0.35), (1.8, 0.0, 0.35), (0, 0, 1), 0.55)
SaveScreenshot(prefix + "_u_rear.png", view)
# a plane through the floor's outer zone and the wheels' inboard side
Hide(um, view)
so = Slice(Input=r)
so.SliceType = "Plane"
so.SliceType.Origin = [0.0, 0.40, 0.0]
so.SliceType.Normal = [0.0, 1.0, 0.0]
uo = Calculator(Input=so, AttributeType="Cell Data", ResultArrayName="U_U0",
                Function=f"mag(U)/{U}")
do = Show(uo, view)
ColorBy(do, ("CELLS", "U_U0"))
do.SetScalarBarVisibility(view, True)
fix(lu, 0.0, 1.4)
cam((1.8, -6.0, 0.35), (1.8, 0.0, 0.35), (0, 0, 1), 0.55)
SaveScreenshot(prefix + "_u_rear_y400.png", view)
print("rendered", prefix)
