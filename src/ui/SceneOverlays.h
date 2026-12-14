// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "cad/MeshExport.h" // MeshExport::Item
#include "core/AssemblySolve.h"
#include "core/ElementMap.h"               // ElementRef
#include "core/drawing/DrawingDimension.h" // drawing::ResolvedDim
#include "core/io/Autosaver.h"
#include "render/SketchRenderer.h" // Vertex3D, PrimVertex
#include "ui/AppState.h"

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

class Document;
class SketchPlane;
class DatumPlaneFeature;
class SketchFeature;
class SplitFeature;
class FilletFeature; // defined in core/features/FilletFeature.h
struct RTStillDesc;  // defined in RayTracingRenderer.h
struct Ray;          // defined in FaceSelector.h

// The line geometry the 3D scene draws that is not a body.
//
// Split out of ui/AppActions.h, which declared 170 functions across every
// domain in the app and was included by 64 files -- so a change to any one
// of them rebuilt 73 targets (146 s) instead of the handful that care.
// docs/architecture.md#the-ui-actions-layer.

namespace ui {

// Appends translucent quads for every DatumPlaneFeature in the document,
// tinted distinctly from the base planes; the hovered/selected/pending datum
// is brightened. Visible while picking a plane, or when showPlanes is on
// (datums are user reference geometry, so they don't auto-hide behind bodies).
void AppendDatumPlaneQuads(AppState& state, std::vector<LineVertex3D>& quads);

// Appends a line segment for every DatumAxisFeature (same visibility rule as
// the datum planes), tinted distinctly; selected/pending is brightened.
void AppendDatumAxisLines(AppState& state, std::vector<LineVertex3D>& lines);

// Appends an RGB triad (X red, Y green, Z blue) for every resolved
// FrameFeature, `FrameTriadLength` long — derived from the scene's extent
// like the datum planes, so a frame on a 2 mm part and one on a 2 m dock
// both read.
void AppendFrameLines(AppState& state, std::vector<LineVertex3D>& lines);

struct FrameTriadInfo {
  uint64_t occurrenceId = 0; // 0 = active part tab
  std::vector<uint64_t> innerPath;
  uint64_t frameId = 0;
  uint64_t partId = 0; // owning part slot id in assembly (0 = part tab)
  // The part configuration the placement shows (0: the part's active one).
  uint64_t configurationId = 0;
  const Document* doc = nullptr;
  bool mirrored = false;
  glm::dmat4 leafWorld{1.0};  // occurrence placement in assembly
  glm::dmat4 worldFrame{1.0}; // placed triad transform (with preview offset)
  bool emphasized = false;
  // What its hover tooltip says when `doc` is not kept (the mate tool's
  // Frames): "Pump: Barb / seat". Empty: FrameTriadLabel reads it off `doc`.
  std::string label;
};

// What the hover tooltip names the triad: its Frame's name, a published
// Frame as "<instance> / <name>" (docs/modeling/templates.md#in-the-gui),
// after its occurrence's name ("Pump: ") on an assembly tab.
std::string FrameTriadLabel(AppState& state, const FrameTriadInfo& t);

// Part-space preview offset while dragging a skeleton Frame gizmo; zero when
// idle or for other Frames.
glm::dvec3 FramePreviewDeltaFor(const AppState& state, uint64_t occId,
                                const std::vector<uint64_t>& innerPath,
                                uint64_t frameId);

// All visible Frame triads in the active tab (part or assembly reference
// geometry; while the mate tool is on, also the Frames of every placed part
// near the cursor), incorporating any live drag preview offset. A part's
// Template instances' published Frames are among them.
std::vector<FrameTriadInfo> VisibleFrameTriads(AppState& state);

float FrameTriadLength(AppState& state);

// A datum's drawn size and place. The quad of a datum plane is
// `DatumHalfExtent` either side of where the centre of the part it was
// placed against -- the bodies before it in the history -- falls on the
// plane (the plane's own origin with none), and a datum axis is drawn
// that far either side of its origin; their labels sit at the end and the
// corner. All scale with ScenePlaneHalfExtent, as the base planes do: a
// fixed 3 units was a speck on a 300 mm part and a span on a 2 mm one.
float DatumHalfExtent(AppState& state);
// `index` is the datum's place in the history, which every caller is
// looping over already. Looked up by id instead, it was a linear search per
// datum per frame -- quadratic, and 93% of a frame's CPU in a part filled
// with 50 000 datum planes (the feature-limit GUI test spent 200 s on it).
glm::dvec3 DatumQuadCentre(AppState& state, const DatumPlaneFeature& datum,
                           size_t index);

// Draws every Curve3D feature's tessellated polyline (curves-3d Phase 0).
void AppendCurve3DLines(AppState& state, std::vector<LineVertex3D>& lines);

// Whether the default planes should render this frame (visible by default,
// auto-hidden once the part has bodies, always shown while picking/editing).
bool EffectivePlaneVisibility(const AppState& state);

// Translucent default-plane quads (Front/Top/Right); hoveredPlane 0/1/2 is
// brightened, -1 for none. `half` is ScenePlaneHalfExtent — the same number
// the plane PICKING uses, or the quad you can see and the quad you can click
// are different rectangles. Empty when show is false.
std::vector<LineVertex3D> BuildPlaneQuads(bool show, int hoveredPlane,
                                          float half);

// Appends a translucent fill quad for one plane (e.g. the active sketch plane).
void AppendPlaneQuad(const SketchPlane& plane, const glm::vec3& color,
                     float half, std::vector<LineVertex3D>& quads);

// What reference geometry measures in an EMPTY document — the floor, not the
// answer: both are scaled up by the document's own reach below.
inline constexpr float kSketchBackgroundHalfExtent = 50.0f;

inline constexpr float kDefaultPlaneHalfExtent = 8.0f;

// How far the base planes reach from the origin, and the size everything else
// that is a REFERENCE (datum quads, the sketch background) is derived from:
// the document's own reach, floored at the empty-workspace default. A unit
// default has to come from what it acts on
// (docs/ui/tool-sessions.md#defaults-and-refusals) — 8 mm planes are a speck
// against a 1 m speaker panel, which is exactly the part you most need a plane
// to sketch on. Cached against the document's version: the bbox under it is an
// OCC pass per body, and this is asked for every frame the planes are up.
float ScenePlaneHalfExtent(AppState& state);

// The active sketch's grid: how far it reaches, and how big one cell is.
struct SketchGridMetrics {
  float half = kSketchBackgroundHalfExtent;
  float step = 1.0f;
};

// Sized from the sketch's OWN entities first (the outline of a metre-tall
// speaker is drawn before any body exists, so the document cannot answer it),
// then the part around it. The step follows a 1-2-5 decade so the cell count
// stays constant: a metre-scale sketch gets 20 mm cells instead of a thousand
// 1 mm ones that read as a solid grey sheet.
SketchGridMetrics SketchGridFor(AppState& state, const SketchFeature& sketch);

// One level of the grid as it is DRAWN: lines every `step` mm at `alpha`.
struct SketchGridLevel {
  float step = 1.0f;
  float alpha = 0.0f;
};

// What of the grid to draw at a zoom: the cell, five cells and twenty-five,
// each as strong as its lines are far apart ON SCREEN. Lines a few pixels
// apart are a grey sheet over the drawing and the part, so a level fades out
// as it crowds and the next takes over; nothing switches, so nothing pops
// while zooming. `pixelsPerMm` is the view's scale at the sketch plane.
std::array<SketchGridLevel, 3> SketchGridLevels(float step, float pixelsPerMm);

// The view's scale on a sketch plane, in pixels per mm, where the view looks
// at it (along whichever of the plane's axes the view foreshortens least).
float SketchPlanePixelsPerMm(AppState& state, const SketchPlane& plane);

// Appends a sketch work plane's grid, so it is clear what surface you are
// drawing on. The coloured U/V axes go to `axes` at full strength; the grid
// goes to `grid`, one batch per level, to be blended at that level's alpha:
// translucent, a line is a faint tint of whatever is behind it, light on the
// empty background and barely there on a body's face.
struct SketchGridBatch {
  uint32_t count = 0; // vertices
  float alpha = 0.0f;
};
void AppendSketchGrid(const SketchPlane& plane,
                      const SketchGridMetrics& metrics, float pixelsPerMm,
                      std::vector<LineVertex3D>& axes,
                      std::vector<LineVertex3D>& grid,
                      std::vector<SketchGridBatch>& batches);

// Appends the world-origin gizmo: three arrows (X red / Y green / Z blue).
// Screen-stable like the COG marker — the origin is a MARKER, and a fixed
// 1.5 mm arrow is invisible on anything bigger than a fastener.
void AppendOriginGizmo(const AppState& state, std::vector<LineVertex3D>& lines);

// Appends the center-of-gravity marker (C3): a small amber 3-axis cross at
// state.cogWorld, when state.showCog is set by the mass-properties panel.
void AppendCogMarker(const AppState& state, std::vector<LineVertex3D>& lines);
// The active assembly's mass items at a point, each a small diamond where it
// is (docs/assemblies/README.md#mass-items), through the parts.
void AppendMassItemMarkers(AppState& state, std::vector<LineVertex3D>& lines);

// Appends the last `line_of_sight` failing lines end-to-end (red where
// blocked, with a marker at the hit point).
void AppendSightOverlay(AppState& state, std::vector<PrimVertex>& out);
// What the line-of-sight overlay was answered against: the active assembly
// and every part slot, each by identity and version.
uint64_t SightOverlayStamp(AppState& state);
// Clears the overlay once the model it was answered against has changed.
void DropStaleSightOverlay(AppState& state);

} // namespace ui
