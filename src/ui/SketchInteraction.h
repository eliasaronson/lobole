// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "cad/SketchPlane.h"
#include "core/sketch/SketchInference.h" // Snap
#include "ui/AppState.h"

#include <cstdint>
#include <expected>
#include <glm/glm.hpp>
#include <optional>
#include <string>
#include <vector>

class SketchFeature;
class DatumPlaneFeature;
class FrameFeature;
struct LineVertex3D;

namespace ui {

// The three default sketch planes, indexed 0 Front / 1 Top / 2 Right,
// matching BuildPlaneQuads and PlaneType XY/XZ/YZ.
SketchPlane DefaultPlane(int index);

// Resolves the active sketch's current index from its stable id; exits edit
// mode (returns nullptr) if it no longer exists (e.g. undone). Call before
// issuing any index-based command against the sketch.
SketchFeature* ResolveActiveSketch(AppState& state, size_t* outIndex = nullptr);

// Turns the camera to look straight at a sketch plane, from its front. The
// view keeps the world's up where that lies in the plane; on a plane facing
// up or down it has none, and the sketch's own V is up -- so +U reads to the
// right and +V upwards, rather than whatever the camera's fallback picks.
void AlignCameraToSketch(AppState& state, const SketchPlane& plane);

// Starts a new sketch on the given plane: pushes an AddFeatureCommand, enters
// edit mode on it, and aligns the camera. Returns the new sketch's id.
// `purpose` marks WHY the sketch exists (Hole = collecting hole centres for
// the Hole tool); it is applied inside BeginSketch after that function's own
// SketchEditState reset, so it cannot be set by the caller beforehand.
uint64_t BeginSketchOnPlane(AppState& state, const SketchPlane& plane,
                            const std::string& name,
                            SketchPurpose purpose = SketchPurpose::Freeform);

// Starts `sketch`, already set up by the caller (a plane it tracks,
// projections), as BeginSketchOnPlane starts one: one AddFeatureCommand, edit
// mode on it, the camera on its plane. Returns its id (0 when refused, the
// reason in the prompt). What "Sketch on it" opens a copied sketch with.
uint64_t BeginPreparedSketch(AppState& state,
                             std::unique_ptr<SketchFeature> sketch);

// Starts a new sketch that tracks a datum plane: bakes the datum's current
// plane and records planeRef, so the sketch re-derives its plane whenever the
// datum regenerates. Returns the new sketch's id.
uint64_t BeginSketchOnDatum(AppState& state, const DatumPlaneFeature& datum,
                            const std::string& name,
                            SketchPurpose purpose = SketchPurpose::Freeform);

// The stable element ref for a picked body face ({meshId, faceIndex}), or
// nullopt if that face isn't named (only extrude-NewBody faces are, so far).
std::optional<ElementRef> FaceElementRef(AppState& state, uint32_t meshId,
                                         uint32_t faceIndex);

// Starts a new sketch attached to a body face by an ElementRef: bakes the
// face's current plane and records faceRef, so the sketch (and everything
// built on it) follows edits to the base body. Returns the new sketch's id.
uint64_t BeginSketchOnFace(AppState& state, const ElementRef& ref,
                           const SketchPlane& plane, const std::string& name,
                           SketchPurpose purpose = SketchPurpose::Freeform);

// Opens a hole-centre sketch on a picked body face: refuses (returns false,
// nothing created) unless the face is genuinely PLANAR per the B-Rep
// (CADShape::FacePlane) — FaceSelector's normal is a tessellation average,
// which would happily build a tangent plane on a cylinder. On success the
// session is SketchPurpose::Hole with the Point tool armed.
// `purpose` HolePattern starts the Hole pattern tool's session, which
// needs a face it can name (false otherwise).
bool BeginHoleSketchOnFace(AppState& state, uint32_t meshId, uint32_t faceIndex,
                           SketchPurpose purpose = SketchPurpose::Hole);
// A sketch on a Frame's XY plane (X as u), tracking it through planeRef.
uint64_t BeginSketchOnFrame(AppState& state, const FrameFeature& frame,
                            const std::string& name, SketchPurpose purpose);

// Re-points an existing face-attached sketch at another face (one undoable
// edit). Backs the "Reattach face…" flow.
void ReattachSketchFace(AppState& state, uint64_t sketchId,
                        const ElementRef& ref);

// Handles viewport interaction while picking a plane or drawing. Called from
// the viewport-input sketch branch. Returns true if it consumed the frame's
// interaction (so normal face-picking is skipped).
bool HandleSketchViewport(AppState& state, const glm::vec2& mousePos,
                          bool overViewport);

// Appends the in-progress rubber-band preview (pending point → cursor) to the
// sketch renderer's overlay. No-op when not drawing.
void BuildSketchOverlay(AppState& state, std::vector<LineVertex3D>& out);

// Draws the auto-constraint snap indicator + ghost glyphs (H, V, coincident, …)
// at the snapped cursor, via ImGui's foreground draw list. No-op when not
// snapping. Call once per frame from the UI pass.
void DrawSnapGlyphs(AppState& state);

// Draws, beside the Split tool's cut under the cursor, what that cut would
// drop (SketchEditState::splitPreviewDrops). No-op when it drops nothing.
void DrawSplitDrops(AppState& state);

// Draws the rubber-band selection rectangle while a box-select drag is active
// (blue solid = window / left→right; green dashed = crossing / right→left).
// No-op otherwise. Call once per frame from the UI pass.
void DrawSelectionBox(AppState& state);

// Draws dimension annotations (extension/dimension lines, arrows, value text)
// for the active sketch's driving dimensions, and handles double-click-to-edit
// their value. Call once per frame from the UI pass.
void DrawDimensions(AppState& state);

// Draws small badges (H, V, =, ⟂, ∥, ●, ⌗) on the geometry for the active
// sketch's non-dimensional constraints. Gated on showConstraintGlyphs. Call
// once per frame from the UI pass.
void DrawConstraintGlyphs(AppState& state);

// The staged prompt for the active tool: what the current click will do and,
// for multi-step tools, which step of how many. `step`/`stepCount` are 0 for
// single-action tools; `text` is empty for the Select tool. Pure function of
// the edit state (no ImGui) so the step logic is testable.
struct ToolPrompt {
  std::string text;
  int step = 0;
  int stepCount = 0;
};
ToolPrompt SketchToolPrompt(const SketchEditState& edit,
                            const units::System& units = {});

// Draws the active tool's staged prompt (+ any transient actionMsg warning) as
// a pill centred at the top of the viewport. No-op outside sketch edit / for
// the Select tool with nothing to say. Call once per frame from the UI pass.
void DrawToolPrompt(AppState& state);

// Mirror activation hook (U8 polish): a pre-selection containing exactly one
// construction line among other entities names its own axis — the mirror
// commits immediately. No-op otherwise (the two-step flow proceeds).
void MirrorToolActivated(AppState& state);

// The midpoint line (docs/sketching/README.md#midpoint-line): a line whose
// middle is `mid.uv` and one end `end.uv`, the other end mirrored. With
// `infer`, the middle keeps what it snapped to -- a point (an existing one or
// the origin) by a Midpoint constraint on that point, a curve by a
// construction point on the curve held at the middle -- and the end takes a
// line end's usual inferred constraints (coincident / on a curve / aligned,
// H/V / parallel / perpendicular). Free space adds nothing. Returns the
// line's id, 0 (and adds nothing) for a line of no length.
uint32_t AddMidpointLine(SketchFeature& sketch, const sketch::Snap& mid,
                         const sketch::Snap& end, bool infer);

// Arms a sketch tool and resets the transient per-tool edit state. ONE
// implementation: the toolbar button and the keyboard binding each had their
// own, and they had drifted — the key path never called MirrorToolActivated,
// so arming Mirror from the keyboard ignored a preselected construction line
// that the button honoured.
void SetSketchTool(AppState& state, SketchTool tool);

// Sketch clipboard (Ctrl+C / Ctrl+V / Ctrl+Shift+V). Exposed so the command
// table owns the bindings; the sketch keymap used to reach these directly.
void CopySketchSelection(AppState& state, SketchFeature& sketch);
void PasteSketchClipboard(AppState& state, SketchFeature& sketch, size_t index);
void PasteSketchClipboardLinked(AppState& state, SketchFeature& sketch,
                                size_t index);

// Projects a plane-UV point to viewport screen coords (pixels), matching the
// picking/render path.
// Projects a world-space point to viewport pixel coordinates (proj*view then
// NDC → screen, offset by the viewport origin).
glm::vec2 WorldToScreen(AppState& state, const glm::vec3& world);

glm::vec2 SketchUVToScreen(AppState& state, const SketchPlane& plane,
                           glm::dvec2 uv);

// Screen-space pick of a sketch element within tolerance. `body` is true when
// the hit is on an entity's interior (line segment / circle rim) rather than an
// endpoint — in that case `ref` names the whole entity (`{id, 0}`).
struct SketchPick {
  bool hit = false;
  bool body = false;
  sketch::PointRef ref;
};
SketchPick PickSketchPoint(AppState& state, const SketchFeature& sketch,
                           glm::vec2 mousePos, float tolPx);

// All pick candidates under the cursor, best first: endpoints within a
// slightly larger tolerance than `tolPx` (points outrank entity bodies even
// when the body is closer), then bodies within `tolPx` (nearest first), then
// the datum axes. Same-spot click cycling in the Select tool walks this list.
std::vector<SketchPick> PickSketchCandidates(AppState& state,
                                             const SketchFeature& sketch,
                                             glm::vec2 mousePos, float tolPx);

// Endpoint-first pick: the best candidate — an endpoint hit if the cursor is
// near one, else the nearest line segment / circle circumference within
// `tolPx` as a whole-entity hit (`body = true`).
SketchPick PickSketchEntity(AppState& state, const SketchFeature& sketch,
                            glm::vec2 mousePos, float tolPx);

// What ApplySketchConstraint does with a constraint that would constrain
// nothing (sketch::JudgeAddition refuses it): leave the sketch as it was and
// say why, or -- a dimension without an expression only -- add it DRIVEN, a
// reference that measures the sketch (docs/sketching/README.md#gui).
enum class OverConstrained { Refuse, AddDriven };

// Adds a constraint from the current selection, solves, and commits one
// ModifyFeatureCommand. Returns false if the selection isn't valid or the
// constraint is refused (actionMsg says why). A non-empty `valueExpr` is
// stored as the driving expression (`value` must already be its evaluation
// — regeneration re-evaluates it). A non-null `labelOffset` places the
// dimension label there instead of the seeded default (the placement-stage
// path). With AddDriven, a fallback leaves the new constraint driven and
// actionMsg saying so.
//
// `extras` (optional), the dimension typed while drawing:
//  - `rescaleFirst`: a length dimension that is the sketch's first scales
//    the drawn geometry to it first (sketch::RescaleForFirstDimension), in
//    the same undo step (docs/sketching/README.md#the-first-dimension);
//  - `newVariable`: `name = value` -- the project variable `name` is created
//    with `newVariableExpr` and `valueExpr` (which names it) drives the
//    dimension, one undo step on the project-variable history. The caller
//    has checked the name is valid and free.
struct ConstraintExtras {
  bool rescaleFirst = false;
  std::string newVariable;
  std::string newVariableExpr;
};
bool ApplySketchConstraint(AppState& state, sketch::ConstraintKind kind,
                           double value, const std::string& valueExpr = {},
                           const glm::dvec2* labelOffset = nullptr,
                           OverConstrained over = OverConstrained::Refuse,
                           const ConstraintExtras* extras = nullptr);

// Switches dimension `index` of the active sketch between driving and
// driven, as one undoable edit. Made driving, it takes its measured value
// and is judged like an addition: one that would over-constrain the sketch
// stays driven, actionMsg saying why. A driving dimension with an expression
// is refused (a driven one has no input to keep it in). Returns whether the
// sketch changed.
bool SetConstraintDriven(AppState& state, size_t index, bool driven);

// The sketch edit's replace offer when it still holds (see
// SketchEditState::ReplaceOffer), else nullptr — an offer that has lapsed is
// cleared.
const SketchEditState::ReplaceOffer* LiveReplaceOffer(AppState& state);

// "Use this one instead": deletes the one driving dimension the offer's
// driven dimension repeats and makes that one driving at what it measures,
// as one undoable edit judged like an addition. Refused (actionMsg "Not
// replaced: …", nothing changed) without a live single-candidate offer or
// when the result would over-constrain the sketch.
bool ReplaceWithDrivenDimension(AppState& state);

// Dimension-on-create: while a draw tool is live, typing a digit opens a
// small value field near the cursor; Enter applies it as a driving dimension
// on the entity just drawn (line length / circle-arc radius / rectangle
// width then height). Esc dismisses without touching the tool's staged
// state. Call once per frame from the UI pass (after DrawDimensions).
void DrawDimensionOnCreate(AppState& state);

// Toggles the construction flag on the selected entities (one undoable edit).
// Returns false if nothing is selected.
bool ToggleConstruction(AppState& state);

// Re-solves the active sketch (without mutating it) and stores the DOF +
// conflicting-constraint indices in SketchEditState, for status feedback and
// coloring. Call once per frame while editing.
void UpdateSketchStatus(AppState& state);

// Removes the constraint at `index` from the active sketch, re-solves, and
// commits one undoable edit.
bool DeleteConstraint(AppState& state, size_t index);

// Patterns the current selection using the pattern params in SketchEditState
// (linear or circular, linked = SketchEditState::linkGenerative). Commits one
// undoable edit. Returns false if nothing is selected.
bool ApplyPattern(AppState& state);

// Sets the count of the linked pattern (derived op) at `opIndex` on the active
// sketch, regenerates, and commits one undoable edit.
bool SetPatternCount(AppState& state, size_t opIndex, int count);

// Edits a linked pattern's full transform (linear step / circular centre in
// `vec`, circular step angle in `scalar` radians, `count`; linear may also
// carry the v50 second grid direction `vec2`/`count2`) and regenerates it
// id-stably. No-op if unchanged or count < 2. One undo record.
bool EditPatternParams(AppState& state, size_t opIndex, glm::dvec2 vec,
                       double scalar, int count, glm::dvec2 vec2 = {0.0, 0.0},
                       int count2 = 1);

// The same from an edited copy of the op: its numbers AND the texts that
// drive them (docs/sketching/README.md#patterns-that-are-expressions), so a
// count typed as `n` stays bound to `n`. Refused (false, with the reason in
// actionMsg) for a count below 1. One undo record.
bool EditPatternOp(AppState& state, size_t opIndex,
                   const sketch::DerivedOp& edited);

// Removes a linked pattern (its op + generated entities) and regenerates. One
// undo record. No-op if opIndex is out of range.
bool RemovePattern(AppState& state, size_t opIndex);

// Replaces a derived op's SOURCE set (dedup'd; the op's own generated
// instances and — for a mirror — its axis are filtered out) and regenerates
// id-stably. One undo record. False if the filtered set is empty.
bool EditOpSources(AppState& state, size_t opIndex,
                   const std::vector<uint32_t>& ids);

// Re-points a mirror op's axis (a line entity or X/Y datum axis id) and
// regenerates. One undo record. False for non-mirror ops / invalid axes.
bool EditOpAxis(AppState& state, size_t opIndex, uint32_t axisEntity);

// Sets a dimension constraint's value (by index in the active sketch),
// re-solves, and commits one undo record. No-op if the index isn't a valid
// constraint. Used by the panel's radius editor and dimension edits.
bool EditDimensionValue(AppState& state, int dimIndex, double value);

// Offsets the selected closed loop by the offset params in SketchEditState and
// commits one undoable edit. Returns false if nothing is selected or the
// selection isn't a single closed loop.
bool ApplyOffset(AppState& state);

// Fillet tool (docs/sketching/README.md#fillet). Arming it with no radius
// chosen yet sets the radius to one cell of the sketch's grid
// (SketchGridFor) -- never a literal; a typed radius stays for the session.
void FilletToolActivated(AppState& state);

// Text tool (docs/sketching/README.md#text). Arming it picks the default cap
// height from the sketch's own size (never a literal) and, when exactly one
// label is selected, loads it for editing.
void TextToolActivated(AppState& state);
// Places a label at `uv` from the Tool window's fields and makes it the one
// the window edits. False (with SketchEditState::textError set) when the
// label cannot be laid out — refused visibly, nothing committed.
bool PlaceSketchText(AppState& state, glm::dvec2 uv);
// Re-applies the Tool window's fields to the label being edited, as one undo
// record. False (textError set) when the edit is refused.
bool ApplyTextEdit(AppState& state);

// Computes the 2D convex hull of `points` (or the points of `entities` inside
// `sketch`) and adds it as a closed chain of lines joined by Coincident
// constraints. Returns the created line entity ids, or an error string.
std::expected<std::vector<uint32_t>, std::string>
AddSketchHull(SketchFeature& sketch, const std::vector<glm::dvec2>& points,
              const std::vector<uint32_t>& entities, bool construction = false);

} // namespace ui
