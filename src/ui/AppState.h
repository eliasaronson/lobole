// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/AssemblySnapshot.h"
#include "core/AxisRef.h"
#include "core/Command.h"
#include "core/Document.h"
#include "core/InputHash.h"
#include "core/Measure.h"
#include "core/MotionStudy.h"
#include "core/Occurrence.h"
#include "core/Primitives.h" // the primitive tool's spec (PrimitiveSession)
#include "core/Requirements.h"
#include "core/cam/CamAdaptive.h" // AdaptiveCache, AdaptiveRequest
#include "core/cam/CamJob.h"
#include "core/cam/CamPicks.h"   // FaceRegion -- the only thing this header
#include "core/cam/CamSim.h"     // the cutting simulation cursor + stock
#include "core/cam/CamSurface.h" // SurfaceCache, SurfaceRequest
                                 // needs from CAM, and CamToolpath.h is five
// subjects reached by 28 files // cam::FaceRegion (the ghost/hover cache)
#include "core/cam/CamVerify.h"   // cam::VerdictLine (the G4 verdict, in words)
#include "core/cam/JobDocument.h" // the job tab: parts placed + setups
#include "core/drawing/DrawingDocument.h"
#include "core/drawing/DrawingProjection.h"
#include "core/drawing/DrawingRender.h"
#include "core/drawing/ViewProjection.h"
#include "core/features/SketchFeature.h"
#include "core/fem/FemSolverTypes.h" // ContactPatch, ShellSurface
#include "core/fem/SimDocument.h"
#include "core/io/GitVault.h"
#include "core/io/MouseNav.h"
#include "core/io/ProjectMerge.h"
#include "core/io/ProjectStamp.h"
#include "core/io/ReadContext.h"
#include "core/io/Settings.h"
#include "core/sketch/SketchInference.h"
#include "core/sketch/SketchSolver.h"
#include "render/ClipPlanes.h"
#include "render/FrameTimer.h"
#include "ui/BackgroundJob.h"
#include "ui/ImportJob.h"
#include "ui/MeshReport.h"
#include "ui/PrintCheckActions.h"
#include "ui/ViewportHandle.h"

#include <glm/glm.hpp>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <cstdint>
#include <deque>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace scancompare {
struct Input;
struct Outcome;
} // namespace scancompare
namespace fem {
class AnalysisPartCache;
}
class Camera;
struct SolvedSketches; // core/SolvedSketches.h
class MeshRenderer;
class OutlineRenderer;
class RayTracingRenderer;
class SketchRenderer;
class UnderlayRenderer;
class FieldRenderer;
class StockRenderer;
class FaceSelector;
class IBLTextures;
struct GLFWwindow;

namespace ui {

struct OpenJob;            // ui/OpenJob.h
struct ProjectImportJob;   // ui/ProjectImportJob.h
struct TopoJob;            // ui/TopoJob.h
struct StudyJob;           // ui/TopoJob.h
struct MeshJob;            // ui/TopoJob.h
struct RouteSession;       // ui/RouteTool.h
struct PatternMateTool;    // ui/PatternMateActions.h
struct OpeningSession;     // ui/OpeningTool.h
struct AssemblyCutSession; // ui/AssemblyCutTool.h
struct AttachSession;      // ui/AttachTool.h
struct JointToolSetPlan;   // ui/JointTool.h
class DiskPoller;          // ui/DiskPoller.h

// Per-part tessellation + GPU asset cache; see AppState::partRenderCache.
// Defined in AppActionsInternal.h, where Vertex3D is complete.
struct PartRenderCacheStore;
struct BodyTessellationCache;
struct TessellationJob;   // AppActionsInternal.h
struct DisplayPose;       // ui/DisplayPose.h
struct DisplayPoseRoutes; // ui/DisplayPose.h
class Shutter;            // ui/Shutter.h

struct GeometryChange {
  bool valid = false;
  double added = 0.0;   // volume in the new that was not in the old
  double removed = 0.0; // volume in the old that is not in the new
  double oldVolume = 0.0, newVolume = 0.0;
  std::string summary; // one line, already in plain language
};

struct TerminalState; // ui/TerminalPanel.cpp — keeps libvterm out of here

// A document body mirrored into the renderers. For a part tab, one per body.
// For an assembly tab, one per (occurrence × referenced-part body): meshId is
// the shared asset's instance, occurrenceId ties the hit back to the placement.
struct DocumentRenderMesh {
  uint32_t meshId;
  uint32_t outlineId;
  size_t bodyIndex; // index into the source part's GetBodies() (element names)
  uint64_t occurrenceId = 0; // assembly: the occurrence; 0 for a part body
  // Where this mesh sits INSIDE its occurrence (A5). Identity when the
  // occurrence places a part — the mesh is the part. For a leaf inside a
  // sub-assembly it is the chain from the unit's frame down to that leaf, so
  // a live drag can move the unit without collapsing its contents onto the
  // unit's origin (which is exactly what it did before this existed).
  glm::mat4 localXf{1.0f};
  // Which PART this mesh's geometry came from, and where that leaf sits in
  // the occurrence's tree. For a direct part occurrence: the occurrence's own
  // part and an empty path. For a leaf inside a sub-assembly these are the
  // only way a viewport pick can name what it hit — the occurrence resolves
  // to an assembly, which has no bodies and no faces of its own.
  uint64_t leafPartId = 0;
  std::vector<uint64_t> innerPath;
  // B-Rep edge polylines (world space, edgeIndex order — the ElementMap /
  // PickEdge convention). Cached here for edge highlighting.
  std::vector<std::vector<glm::vec3>> edgePolylines;
  // The configuration that leaf is placed in (v135): its faces are that
  // configuration's, so a pick names them through it
  // (ui::MeshPartDoc), not through the part's active one.
  uint64_t leafConfiguration = 0;
  // That leaf is placed mirrored (v246): its faces are its part's opposite
  // hand's (Document::Mirrored), and a pick resolves them there.
  bool leafMirrored = false;
  // That leaf is cut by the assembly (FlatInstance::cutKey, 0 = as
  // designed): its faces are the cut copy's, and a pick resolves them there.
  uint64_t leafCutKey = 0;
};

// What the viewport's navigation drag is doing this frame: the gesture table
// (core/io/MouseNav.h) answers it, so the type is the table's.
using ViewportDrag = mousenav::Action;

// Why a sketch session exists. Hole = the session is collecting hole centres
// for the Hole tool, so ✓/Enter hand off to BeginSketchHole instead of just
// exiting, and Escape discards the sketch the tool created if the user drew
// nothing in it. Freeform = an ordinary sketch (never auto-discarded).
// Primitive = not a sketch session at all: the Box / Cylinder / Sphere tool
// borrows the plane pick, and a pick starts its preview
// (AppState::primitive, ui/PrimitiveTool.h) instead of a sketch.
enum class SketchPurpose { Freeform, Hole, Primitive, Template, HolePattern };
// A centre-placing session: the Hole tool's, or the Hole pattern tool's
// (docs/modeling/holes-and-threads.md#in-the-gui).
inline bool IsHolePurpose(SketchPurpose p) {
  return p == SketchPurpose::Hole || p == SketchPurpose::HolePattern;
}

enum class SketchTool {
  Select,
  Point,
  Line,
  Circle,
  Rectangle,
  Trim,
  Arc,             // 3-click center → start → end
  ArcThreePoint,   // 3-click start → end → through-point
  Ellipse,         // 3-click center → major-axis end → minor radius
  Spline,          // click to add control poles; Enter/double-click finishes
  Mirror,          // reflect the current selection across a clicked axis line
  Fillet,          // round the clicked corner where two lines meet
  Pattern,         // linear/circular array of the current selection
  Offset,          // offset the selected closed loop by a distance
  Dimension,       // clicks accumulate targets; the tool infers the dim kind
  RectangleCenter, // 2-click rectangle: centre, then a corner
  Project,         // click a body edge/face -> live projected construction geom
  CalibrateImage,  // click two points on a reference image, then type the real
                   // distance between them to scale the image (v49)
  EllipseArc,      // 5-click: centre, major-axis end, minor radius, start, end
  Image,           // U8 polish: reference-image session (insert/opacity/
                   // calibrate/delete for selectedImageId) in the Tool window
  Text,            // click places a label; the Tool window edits its text,
                   // height, font and alignment (docs/sketching/README.md#text)
  Split,           // click a curve to cut it into pieces that stay one curve;
                   // a circle takes two clicks (docs/sketching/README.md#split)
  LineMidpoint     // 2-click line: its middle, then one end; the other end
                   // mirrors it (docs/sketching/README.md#midpoint-line)
};

// Transient state for the active sketch-editing session. The sketch itself
// lives in the Document (as a SketchFeature); this only holds which sketch is
// being edited (by stable id, so it survives undo reindexing), the current
// tool, and the in-progress two-click drawing state.
// Which sketch the document's transient view rollback is applied for, and
// where. Kept beside the sketch session rather than in it because
// SketchEditState is wholesale-reset at seventeen sites, several of which are
// teardown paths (a tab switch, an undo that removed the sketch, File/New) —
// a marker that survived one of those is a model with its features missing
// and no sketch open to explain why. ui::SyncSketchViewRollback reconciles
// these against sketchEdit.activeSketchId once per frame.
struct SketchViewRollback {
  uint64_t sketchId = 0;   // the sketch it was computed for (0 = none)
  uint64_t documentId = 0; // Document::InstanceId() that holds the marker
  // The document version the marker was computed AT. A marker is an INDEX,
  // and an undo or an edit elsewhere in the tree moves what that index names
  // — so it is recomputed whenever the document changes, not only when the
  // sketch opens. Applying it bumps the version once and this records the
  // result, so there is no loop.
  uint64_t documentVersion = 0;
};

struct SketchEditState {
  bool pickingPlane = false;   // "New Sketch" armed, waiting for a plane/face
  uint64_t activeSketchId = 0; // 0 = not editing a sketch
  SketchTool tool = SketchTool::Select;
  // What this session is for. NOTE: BeginSketch() resets this whole struct,
  // so the purpose is passed to BeginSketchOn*() as a PARAMETER and applied
  // by BeginSketch AFTER its own reset — never stashed across the call.
  // Every other reset site (tab switch, undo of the sketch, opening another
  // sketch, Shift+E, File/New) SHOULD clear it, and does, for free.
  SketchPurpose purpose = SketchPurpose::Freeform;
  bool hasPendingPoint = false; // first click of a two-click entity placed
  glm::dvec2 pendingPoint{0.0};
  bool hasPendingPoint2 = false; // second click of a 3-click tool (arcs)
  glm::dvec2 pendingPoint2{0.0};
  // Third/fourth clicks — only the 5-click elliptic-arc tool uses these
  // (centre, major-axis end, minor radius, start; the 5th click commits).
  bool hasPendingPoint3 = false;
  glm::dvec2 pendingPoint3{0.0};
  bool hasPendingPoint4 = false;
  glm::dvec2 pendingPoint4{0.0};
  glm::dvec2 hoverPoint{0.0};
  // Spline tool: control poles placed so far. Committed as a BSpline on Enter
  // or a double-click (>= 2 poles); Escape or a tool switch clears them.
  std::vector<glm::dvec2> splinePoles;

  // Box (rubber-band) selection in progress (Select tool). Screen px; the
  // window/crossing sense is boxEnd.x < boxStart.x (right→left = crossing).
  bool boxActive = false;
  glm::vec2 boxStart{0.0f};
  glm::vec2 boxEnd{0.0f};

  // Generative ops (Mirror/Fillet): "linked" adds constraints tying the result
  // to its source so it tracks edits; unchecked bakes an unlinked copy.
  bool linkGenerative = true;
  // The Fillet tool (docs/sketching/README.md#fillet). `filletRadius` <= 0
  // means "not chosen": arming the tool sets it to one cell of the sketch's
  // grid (FilletToolActivated), and a typed one stays for the session.
  double filletRadius = 0.0;
  // The first curve picked on its body (0 = none): a second curve picked
  // the same way is filleted at their shared end nearest that click.
  uint32_t filletFirst = 0;
  // What a click would make, under the cursor: the arc, and the two curves
  // it joins, lit.
  bool hasFilletPreview = false;
  sketch::Arc filletPreviewArc{};
  uint32_t filletPreviewCurves[2] = {0, 0};
  // The Scan relations session (ui/ScanRelations.h): open, its sigma
  // limit, the rows unticked (by candidate key), what the last Apply added
  // and left (with why), and the entities the hovered row lights.
  bool relationsOpen = false;
  double relationsMaxSigmas = 3.0;
  std::vector<std::string> relationsUnticked;
  std::vector<std::string> relationsLeft;
  size_t relationsApplied = 0;
  std::vector<uint32_t> litEntities;
  // The Split tool (docs/sketching/README.md#split). A circle or an ellipse
  // takes two cuts: the first is held here (0 = none) until the second
  // click.
  uint32_t splitCircle = 0;
  glm::dvec2 splitFirstAt{0.0};
  uint32_t splitFirstCrossing = 0;
  // What a click would do, under the cursor: the cut marks (the held one
  // first) and the pieces, drawn in two shades. In plane UV.
  bool hasSplitPreview = false;
  std::vector<glm::dvec2> splitPreviewCuts;
  std::vector<glm::dvec2> splitPreviewTicks; // two per cut: across the curve
  std::vector<sketch::Entity> splitPreviewPieces;
  uint32_t splitPreviewCurve = 0;
  // What the cut under the cursor would drop (a spline's constraints and
  // pole expressions on the poles it replaces: SketchFeature::SplitDropsAt),
  // drawn beside the cut, and the dimensions among them ringed.
  std::vector<SketchFeature::CutDrop> splitPreviewDrops;
  bool splitPreviewClosed = false; // the curve takes two cuts (a circle,
                                   // an ellipse)

  // Mirror tool is two-step: collect geometry (false), then pick the axis
  // (true). Enter advances; Escape backs out. Selection carries the sources.
  bool mirrorAxisPhase = false;

  // Pattern tool params (applied to the current selection).
  bool patternCircular = false;
  int patternCount = 3;
  glm::dvec2 patternStep{2.0, 0.0}; // linear per-step translation
  // Second grid direction (v50): count2 = 1 keeps the pattern 1D.
  int patternCount2 = 1;
  glm::dvec2 patternStep2{0.0, 2.0};
  glm::dvec2 patternCenter{0.0}; // circular centre
  double patternAngleDeg = 60.0; // circular step angle
  // The texts typed into those fields, "" for a number: a linked pattern
  // keeps them (docs/sketching/README.md#patterns-that-are-expressions).
  std::string patternCountExpr, patternCount2Expr, patternAngleExpr;
  std::array<std::string, 2> patternStepExpr, patternStep2Expr,
      patternCenterExpr;
  // Circular centre picking (v51): armed by the session's Pick button — the
  // next canvas click sets the centre; hitting an entity point stores its
  // REFERENCE so the pattern tracks it.
  bool patternPickCenter = false;
  sketch::PointRef patternCenterRef{0, 0};

  // Text tool (v137): what the next click places, and the label the Tool
  // window is editing (0 = none yet). `textHeight` <= 0 means "not chosen":
  // the tool derives it from the sketch's size when it arms
  // (docs/ui/tool-sessions.md#defaults-and-refusals).
  std::string textString = "A";
  double textHeight = 0.0;
  int textFont = 0;   // index into sketch::TextFontNames()
  int textHAlign = 0; // sketch::TextHAlign
  int textVAlign = 0; // sketch::TextVAlign
  uint32_t textEditId = 0;
  std::string textError; // why the last edit was refused (shown in window)

  // Offset tool params (applied to the selected closed loop).
  double offsetDistance = 0.5;
  bool offsetJoinArc = true; // arcs at convex corners (else extend/trim)

  // Transient feedback shown in the toolbar (e.g. why a fillet no-op'd), so
  // operations that can silently fail tell the user what happened.
  std::string actionMsg;
  int hoveredPlane = -1;       // 0 Front / 1 Top / 2 Right while picking
  uint64_t hoveredDatumId = 0; // datum plane under the cursor while picking
  // When non-zero while pickingPlane: re-pick the attached face of this sketch
  // (its faceRef) instead of starting a new sketch. Set by "Reattach face…".
  uint64_t reattachSketchId = 0;

  // Sketch-entity selection (for adding constraints), ordered.
  std::vector<sketch::PointRef> selected;

  // Same-spot click cycling in the Select tool (the U1 model-space
  // convention): the last click position (screen px) and the candidate index
  // a repeated click at that spot advances.
  glm::vec2 lastClickPos{-1e9f, -1e9f};
  int pickCycle = 0;

  // Dimension tool: parallel to `selected` while it is armed — true when the
  // accumulated target was picked as a whole line (body), false for a point.
  std::vector<bool> dimPickBody;

  // Dimension placement stage (Phase 3.7): armed once the tool's targets
  // resolve; a ghost dimension follows the cursor until a click commits the
  // kind + labelOffset. For a point PAIR (`dimPlacePair`) the kind switches
  // live by cursor zone (horizontal / vertical / aligned, the mainstream CAD
  // behavior); fixed-kind targets (radius, point-line) place the label only.
  bool dimPlacing = false;
  bool dimPlacePair = false;
  sketch::ConstraintKind dimPlaceKind = sketch::ConstraintKind::Distance;
  sketch::PointRef dimPlaceA, dimPlaceB;
  double dimPlaceValue = 0.0; // fixed-kind value (pairs recompute at commit)
  // Non-zero: the placement was entered from a SINGLE line (its length) —
  // a placement click on another line/point REFINES the kind instead of
  // placing (parallel line → DistancePL, non-parallel → angle, point → PL).
  uint32_t dimPlaceFromLine = 0;

  // Click-selected constraint (dimension pill or constraint glyph; -1 =
  // none). Delete/Backspace removes it. Selecting a constraint clears the
  // entity selection and vice versa, so Delete is never ambiguous.
  int selectedConstraint = -1;
  // Constraint glyph under the cursor (constraint index, -1 = none),
  // refreshed each frame by DrawConstraintGlyphs and read by the canvas one
  // frame behind (the dimHot convention). The glyph owns clicks in its rect.
  int glyphHot = -1;

  // Dimension-on-create: the entities the last draw-tool commit produced (a
  // rectangle keeps its 4 sides, everything else one id). Typing a digit
  // while the tool is live opens a value field that applies a driving
  // dimension to them; rectangles take two numbers (stage 0 = width next,
  // 1 = height). Cleared on tool switch.
  std::vector<uint32_t> lastDrawn;
  int lastDrawnStage = 0;
  bool dimOnCreateOpen = false; // the value field is up

  // Reference-image tools (v49). `selectedImageId` is the image the Images
  // panel acts on (opacity/delete/calibrate). The CalibrateImage tool captures
  // two plane-UV points, then the panel shows a distance field:
  //   calibStage 0 = awaiting the first point, 1 = awaiting the second,
  //   2 = both picked, awaiting the typed distance (Apply).
  uint32_t selectedImageId = 0;
  // Derived-op edit session (U8 polish): index into the sketch's `derived`
  // list whose editor is open in the Tool window (-1 = none). Opened by
  // double-clicking an Operations row in the Model panel.
  int editOpIndex = -1;
  // Re-pick modes within the op edit session: sources (collect-phase toggle/
  // box, tap/Enter commits) and — mirror only — the axis (one click).
  bool opPickSources = false;
  bool opPickAxis = false;
  // The constraint-badge stack hover-expanded this frame (0 = none), as
  // DrawConstraintGlyphs keys a stack: the point it is drawn at, entity << 8
  // | which. Stacks with >2 badges draw one "xN" summary; hovering it fans
  // the individual badges out (they stay while the cursor is over the fan).
  uint64_t glyphExpandedStack = 0;
  // Every badge drawn this frame, its constraint and where its stack is
  // anchored (plane UV): what a test reads to see where a badge went.
  struct DrawnGlyph {
    int constraint = -1;
    glm::dvec2 at{0.0};
  };
  std::vector<DrawnGlyph> glyphsDrawn;
  // The sketch modes flyout's face carries its dot this frame: a mode is
  // off its default (SketchModesFlyout). For tests.
  bool modesDot = false;
  uint32_t calibImageId = 0;
  glm::dvec2 calibP1{0.0, 0.0};
  glm::dvec2 calibP2{0.0, 0.0};
  // Drag-to-move for the selected reference image (SketchTool::Image): the
  // grab point (plane UV) and the image's origin at grab. Commits like the
  // opacity slider: baseline at grab, one command on release.
  bool imageDragActive = false;
  glm::dvec2 imageDragGrabUV{0.0, 0.0};
  glm::dvec2 imageDragStartOrigin{0.0, 0.0};
  int calibStage = 0;
  bool calibAlignAxis = false; // also rotate so p1->p2 lands on the U axis
  double calibDistance = 10.0; // the typed real-world distance
  // The image feature as it was when an opacity drag STARTED. Opacity was a
  // live cosmetic edit with no undo entry at all — which is wrong for a
  // persisted field, and worse than it sounds: the slider writes every frame,
  // so a naive fix pushes one command per frame of the drag. Baseline at
  // grab, one ModifyFeatureCommand on release (the recipe
  // docs/ui/viewport-handles.md#not-built gives for a committed feature). Empty
  // when no drag is in progress.
  nlohmann::json imageEditBaseline;

  // What the cursor is over in the Select tool (for hover highlighting),
  // refreshed each frame. `hoveredBody` distinguishes an entity body from a
  // vertex.
  bool hasHover = false;
  bool hoveredBody = false;
  sketch::PointRef hoveredRef;

  // Trim tool: the sub-segment the cursor would remove, highlighted so it's
  // clear what a click deletes. In plane UV.
  bool hasTrimPreview = false;
  glm::dvec2 trimPreviewA{0.0};
  glm::dvec2 trimPreviewB{0.0};
  // Trim by dragging (docs/sketching/README.md#trim): pressed on empty space
  // and dragged, the path in plane UV, and the spans it crosses so far --
  // what the release trims (SketchFeature::TrimAlongPath on a copy), drawn
  // as the preview. Escape drops the path.
  bool trimPathActive = false;
  std::vector<glm::dvec2> trimPath;
  std::vector<sketch::Entity> trimPathPreview;

  // Where the edited sketch's profile fails to close
  // (docs/sketching/README.md#open-ends): sketch::OpenEnds' points, drawn
  // as markers, recomputed only when `openEndsKey` (a hash of the sketch's
  // id and geometry) changes.
  uint64_t openEndsKey = 0;
  std::vector<glm::dvec2> openEnds;
  std::vector<glm::dvec2> branchedEnds;
  std::vector<std::pair<glm::dvec2, glm::dvec2>> openGaps;

  // Auto-constraint inference (snap + constrain while drawing). Toggle in the
  // toolbar; hold Ctrl to suppress for one click.
  bool autoConstrain = true;
  // The inference for the point currently being placed (glyphs + snap preview),
  // refreshed each frame while drawing.
  bool hasCurrentSnap = false;
  sketch::Snap currentSnap;

  // Index of the dimension constraint being edited inline (-1 = none).
  int editingDim = -1;
  // Dimension-label interaction (CAD-style placement): the pill the cursor
  // is over (refreshed each frame by DrawDimensions, read by the canvas
  // input handler one frame behind) and the one being dragged. While either
  // is live the sketch canvas ignores the mouse, so moving a label never
  // draws or selects through it.
  int dimHot = -1;
  int dimDrag = -1;

  // Solver status of the active sketch, refreshed each frame: remaining DOF
  // (0 = fully constrained, -1 = failed) and the constraint indices flagged as
  // conflicting/redundant.
  int dof = -1;
  std::vector<size_t> conflictingConstraints;
  // The Dimension tool added dimension `dim` driven because the driving
  // dimensions `old` already fix what it measures (ApplySketchConstraint's
  // AddDriven fallback). They are outlined on the canvas, and with exactly
  // one, "Use this one instead" swaps them (ReplaceWithDrivenDimension).
  // LiveReplaceOffer drops it once `msg` is no longer the status or the
  // sketch's constraint list is not the one it was made against (`count`,
  // and `dim`/`old` as `kept`).
  struct ReplaceOffer {
    int dim = -1;
    std::vector<size_t> old;
    std::string msg;
    size_t count = 0;
    std::vector<sketch::Constraint> kept; // [dim, old...]
  } replaceOffer;
  // Entities with free coordinates (PlaneGCS dependent-parameter diagnosis):
  // drawn in the base color; fully-defined geometry draws green.
  std::vector<uint32_t> underDefined;
  bool showConstraintGlyphs = true;

  bool IsEditing() const { return activeSketchId != 0; }
};

// A live whole-entity drag (FreeCAD moveGeometry recipe): the solver is built
// once on mouse-down and reused each frame. Lives here (not SketchEditState) so
// that stays cheaply copyable.
struct SketchDragSession {
  enum class Mode { Point, LineBody, SketchTranslate, CircleRim };
  bool active = false;
  Mode mode = Mode::Point;
  std::unique_ptr<sketch::Solver> solver;
  // Dragged points (Point / LineBody / SketchTranslate).
  std::vector<sketch::PointRef> points;
  std::vector<glm::dvec2> initialPos; // their UV positions at mouse-down
  glm::dvec2 initialCursor{0.0};
  uint32_t circleId = 0;        // CircleRim
  glm::dvec2 circleCenter{0.0}; // CircleRim: radius = |cursor - centre|
  size_t featureIndex = 0;      // sketch index for the commit
  // A single dragged point snaps as a drawn one does, and the release adds
  // what it snapped to (docs/sketching/README.md#gui). `skip` is
  // what it is already joined to; `snap` is set only while the point really
  // sits on the snapped spot, so a held point shows and adds nothing.
  bool snaps = false; // a single point, grabbed by itself
  sketch::InferSkip skip;
  std::optional<sketch::Snap> snap;
};

// An armed feature-dialog pick slot (U3): a reference field of the feature
// being edited collects viewport picks. The selection pipeline filters
// candidates to `kinds` and routes the resolved item to SlotPickClicked;
// single-value slots disarm after one pick, multi slots (face lists) stay
// armed until toggled off / Escape / the feature resolves.
struct SlotPickState {
  uint64_t featureId = 0; // feature being edited (0 = inactive)
  int slot = -1;          // PickSlot id (FeatureEditor.h)
  uint32_t kinds = 0;     // SelectionItem::Kind bitmask accepted
  bool multi = false;
  std::string prompt; // status pill while armed
  // Why the last pick did not land (empty = nothing to report). An armed
  // tool used to swallow a click on empty space or the wrong kind of thing
  // in complete silence; the tool window shows this under the slot rows and
  // the next good pick clears it (U10).
  std::string miss;
  // Where the click that filled it met the face, in the part's
  // coordinates: what a session that takes a POINT reads (the Align
  // tool's floor and its points). Set before the pick is handed on.
  glm::dvec3 hitPoint{0.0};
  bool Active() const { return featureId != 0; }
};

// Measure tool (inspection I1 GUI, C3): a viewport mode that reads geometry
// off picked elements. Pick one element → its own measure (face area / edge
// length + radius); pick a second → the distance between them. Faces and
// edges both pick; the readout string is shown in an overlay + the Properties
// panel. Part-tab only.
struct MeasureState {
  bool active = false; // the tool is armed (toolbar toggle)
  // Every measured element stays picked (highlighted in the viewport) until
  // clicked again, removed in the panel, or Escape clears the tool: one
  // element reads out its own measure, two their distance.
  struct Element {
    // WHAT was picked. Faces and edges are named elements of a body; a Body
    // or an Occurrence is a whole placed shape, and "how far apart are these
    // two parts" is the most natural question in an assembly — one the
    // engine has answered since I4 while the tool refused the pick.
    // Point: a picked spot on a MESH body, which has no faces or edges to
    // name (docs/interchange/README.md#mesh-bodies); `point` holds it.
    enum class Kind : uint8_t { Face, Edge, Body, Occurrence, Corner, Point };
    Kind kind = Kind::Face;
    // Face/Edge: the stable element name. Body: {createdBy, ""}. Occurrence:
    // {0, ""} — the occurrence id below is its whole identity.
    ElementRef ref;
    // Corner only: the SECOND edge. A corner has no stable name of its own —
    // the ElementMap names faces and edges, not vertices — so it is named by
    // the two edges meeting there, both of which do have one.
    ElementRef ref2;
    // Assembly tabs: the occurrence the element was picked on (0 = part
    // context). Part of the element's identity — the same face on two
    // occurrences of one part is two distinct measurables.
    uint64_t occurrenceId = 0;
    // Job tabs: the job part the element was picked on (0 = not a job pick).
    // Two parts in one job routinely share BOTH halves of an ElementRef --
    // two boxes both have feature 1 and a "1/face5" -- so the ref alone
    // names two faces there, exactly as it does on two occurrences.
    uint64_t jobPartId = 0;

    bool IsEdge() const { return kind == Kind::Edge; }
    bool IsCorner() const { return kind == Kind::Corner; }
    // A measurable that is one point: a corner, or a point on a mesh.
    bool IsPoint() const { return kind == Kind::Corner || kind == Kind::Point; }
    // A whole placed shape rather than one named element of one.
    bool Whole() const {
      return kind == Kind::Body || kind == Kind::Occurrence;
    }
    bool operator==(const Element& o) const {
      return kind == o.kind && ref.featureId == o.ref.featureId &&
             ref.name == o.ref.name && ref2.name == o.ref2.name &&
             occurrenceId == o.occurrenceId && jobPartId == o.jobPartId &&
             point == o.point && innerPath == o.innerPath;
    }

    // Named constructors, because the four kinds fill different fields and a
    // brace-initialised {ref, bool, id} said nothing about which.
    static Element OfFace(const ElementRef& r, uint64_t occ = 0) {
      return {Kind::Face, r, ElementRef{}, occ};
    }
    static Element OfEdge(const ElementRef& r, uint64_t occ = 0) {
      return {Kind::Edge, r, ElementRef{}, occ};
    }
    static Element OfBody(uint64_t createdBy) {
      return {Kind::Body, ElementRef{createdBy, ""}, ElementRef{}, 0};
    }
    static Element OfOccurrence(uint64_t id) {
      return {Kind::Occurrence, ElementRef{0, ""}, ElementRef{}, id};
    }
    static Element OfCorner(const ElementRef& a, const ElementRef& b,
                            uint64_t occ = 0) {
      return {Kind::Corner, a, b, occ};
    }
    // `p` in world space, on the mesh body `createdBy` made.
    static Element OfPoint(uint64_t createdBy, const glm::dvec3& p,
                           uint64_t occ = 0) {
      Element e{Kind::Point, ElementRef{createdBy, ""}, ElementRef{}, occ};
      e.point = p;
      return e;
    }
    glm::dvec3 point{0.0}; // Point only, world space
    // Assembly tabs: the occurrence ids inside `occurrenceId` down to the
    // leaf part the element is on (FlatInstance::innerIds). Empty when the
    // occurrence places that part directly. `occurrenceId` is the TOP-LEVEL
    // occurrence, which for a pick inside a sub-assembly is an assembly:
    // no bodies, no faces, so without this the pick named nothing
    // (docs/inspect/README.md#measuring-inside-a-sub-assembly).
    std::vector<uint64_t> innerPath;
  };
  std::vector<Element> picked;
  std::string readout; // formatted result ("" = nothing measured yet)
  // Nearest-distance line between two picked elements, drawn in the
  // viewport (set alongside the two-element readout).
  bool hasDistanceLine = false;
  glm::vec3 distA{0.0f};
  glm::vec3 distB{0.0f};

  // The DRAWN measurement (M2). Everything below is derived in
  // UpdateMeasureReadout alongside the text, so the viewport and the panel
  // cannot disagree about what was measured — the number and the picture are
  // one computation, not two.
  //
  // Before this the whole visualization was a 2 px line between OCC's extrema
  // pair, with the value in a panel across the screen: for two parallel
  // 600 mm edges 45 mm apart that draws a stub at one far corner, and for a
  // plate's thickness it draws INSIDE the solid where the depth test hides
  // it.
  struct Dimension {
    bool valid = false;
    glm::vec3 a{0.0f}, b{0.0f}; // the dimension line's ends (arrow tips)
    // Where the elements actually are, when `a`/`b` were re-anchored off the
    // extrema pair: witness lines run from these to the arrow tips.
    glm::vec3 witnessA{0.0f}, witnessB{0.0f};
    bool hasWitness = false;
    std::string label; // "45 mm" — drawn at the dimension's midpoint

    // The angle, as an arc from `arcFrom` to `arcTo` about `arcAt`. Drawn
    // between the DIRECTIONS the angle was actually taken between (face
    // normals for two planar faces, the edges themselves for two lines), so
    // the picture shows the same basis the readout names.
    bool hasArc = false;
    glm::vec3 arcAt{0.0f};
    glm::vec3 arcFrom{0.0f}, arcTo{0.0f}; // unit directions
    std::string arcLabel;
  };
  Dimension dimension;

  // M3 — measuring before you commit to it. The element under the cursor is
  // measured live against what is already picked and drawn dimmed, so you
  // can sweep a face and read the gap without a click, and see what a click
  // is about to give you. With nothing picked yet it reads out the hovered
  // element's own measure, which is the cheapest possible "what is this".
  struct Hover {
    bool has = false;    // something measurable is under the cursor
    Element element;     // what it is (set by the selection pipeline)
    std::string readout; // one line, drawn at the cursor
    Dimension dimension; // the same picture, dimmed
    // The measurement is an OCC extrema call. Recomputing it every frame for
    // a stationary cursor is pure waste, so the result is cached against
    // everything it depends on: the hovered element, what it is being
    // measured against, and the document version.
    std::string cacheKey;
  };
  Hover hover;

  // WHICH distance the live pair reports (M4). Minimum is what every CAD
  // system defaults to and the only one this used to offer; maximum answers
  // the clearance question and centres answers hole spacing.
  Measure::DistanceKind distanceKind = Measure::DistanceKind::Minimum;

  // Pinned measurements. Comparing three gaps used to mean writing two of
  // them down: the tool held one pair and replaced it. A pin moves the
  // current measurement into this list and clears the picks for the next
  // one; pinned measurements keep drawing until dismissed.
  //
  // They are SESSION state, like the picks — not saved with the document.
  // A measurement is a question you asked, not a property of the part.
  struct Pinned {
    uint64_t id = 0;
    std::vector<Element> elements; // what it measures (1 or 2)
    std::string readout;
    Dimension dimension;
    Measure::DistanceKind kind = Measure::DistanceKind::Minimum;
  };
  std::vector<Pinned> pinned;
  uint64_t nextPinnedId = 1;
  // The document version the pinned list was last recomputed against. Each
  // pin is an OCC extrema call; redoing them every frame for a model nobody
  // touched would be sixty of those a second per pin.
  uint64_t pinnedVersion = UINT64_MAX;
  // The pinned row under the cursor in the tool window, so hovering a row
  // says which measurement in the viewport it is. 0 = none.
  uint64_t hoveredPinned = 0;
};

// Name field for "make a variable from this measurement" (M6). In AppState
// rather than a static in the draw function so the between-test reset clears
// it, like every other tool-window buffer.

// Simulation mode (FEM): a workspace the user enters and exits, like sketch
// mode — `active` is the mode gate. While active the toolbar swaps to
// simulation tools, the Model dock shows the Studies panel, and a viewport
// click assigns the armed boundary condition to the picked face. Results are
// derived data on the Document; this holds only transient UI/display state.
struct ShownField;       // ui/SimulationView.h
struct StudyCheck;       // ui/SimulationView.h
struct SimGeometryCheck; // ui/SimulationView.h
struct SimulationState {
  bool active = false;        // in simulation mode (the mode gate)
  uint64_t activeStudyId = 0; // study being edited/viewed (0 = none)

  // The tree row whose settings the tool window shows while no tool is
  // armed (docs/ui/panels.md#simulation-tab-the-model-panel): a click on a
  // row, or the toolbar verb that made it (Mesh shows the mesh, Run the
  // result, Check the findings). None: no window.
  struct Focus {
    enum class Kind {
      None,
      Subject,
      Participant, // id = the occurrence
      Study,
      Mesh,
      Load,    // id = the load
      Case,    // index = the load case
      Keep,    // index = the kept face
      KeepOut, // index = the keep-out
      Result,
      Check,
      // The geometry step (docs/simulation/README.md#the-geometry-step):
      // the simulation's Geometry group, its suppressed features, its
      // symmetry plane, its refinements and the geometry check.
      Geometry
    };
    Kind kind = Kind::None;
    uint64_t studyId = 0;
    uint64_t id = 0;
    int index = -1;
  };
  Focus focus;
  // The study whose last Run was answered from a stored result
  // (docs/simulation/README.md#studies-as-jobs), so its result can say why
  // nothing ran.
  uint64_t reusedStudy = 0;

  // Armed boundary-condition tool: a viewport face click assigns this load.
  // Keep (topology) freezes the picked face solid during optimization.
  // Torque and Remote place those loads; Probe reads a solved static
  // study's stress on the face under the cursor and pins what is clicked
  // (docs/simulation/README.md#probing-a-face).
  enum class Tool {
    None,
    Fixed,
    Force,
    Pressure,
    Keep,
    Torque,
    Remote,
    Bearing, // a force on a bore, as a shaft in it presses
    Probe,
    Pin,
    Contact, // a compression-only support: the face rests on the ground
    // A thermal study's loads (docs/simulation/README.md#thermal): each
    // places on a clicked face (a heat source on the body that has it).
    Temperature,
    HeatFlux,
    Convection,
    HeatSource,
    // The roller, held and cylindrical supports (docs/simulation/README.md
    // #rollers-held-directions-and-cylindrical-supports).
    Roller,
    Held,
    Cylindrical,
    // The geometry step's tools (docs/simulation/README.md
    // #the-geometry-step): Suppress takes the feature that made the face
    // clicked out of the analysis (it stays armed, for the next hole);
    // Symmetry cuts the analysis on the plane clicked; Refine sets a local
    // element size on the face clicked; Shell models the wall the face
    // clicked is one side of as a shell (#shell-studies).
    Suppress,
    Symmetry,
    Refine,
    Shell
  };
  Tool tool = Tool::None;

  // Dragging a force arrow in the viewport to change its MAGNITUDE
  // (docs/ui/viewport-handles.md — this owner keeps its own grab payload,
  // like the gizmo and the section arrow). Snapshot at grab, mutate live,
  // one SimUndoGuard step on release.
  struct LoadDrag {
    bool active = false;
    uint64_t loadId = 0;
    double startMagnitude = 0.0;
    float startParam = 0.0f;
    std::string beforeJson; // the study at grab, for the undo entry
  };
  LoadDrag loadDrag;
  // Params applied to the load placed by the next face pick. The direction
  // is only used when `directionOverridden` — otherwise the load takes the
  // inward normal of the face that is clicked (fem::DefaultForceDirection),
  // because a direction is a default with a unit and belongs to the face, not
  // to the world. The magnitude is seeded from the part's own weight when the
  // tool is armed (SimulationArmTool): a 0 N force is a load that silently
  // does nothing, which is the class
  // docs/ui/tool-sessions.md#defaults-and-refusals exists to stop.
  double pendingMagnitude = 0.0;
  // ...and the expression that produced it, when one was typed, so a load
  // placed from "part_weight*2" stays driven by the variable instead of
  // collapsing to the newtons it happened to evaluate to (u14).
  std::string pendingMagnitudeExpr;
  glm::dvec3 pendingDirection{0.0, -1.0, 0.0};
  bool directionOverridden = false;
  // The next torque (N*mm; seeded from the part's weight times the clicked
  // face's radius when it is placed, unless typed) and the axis it turns
  // about. With no axis chosen a cylindrical face lends its own and any
  // other face is refused (placeRefusal).
  // The Pin tool: whether the next pin also holds the part from turning.
  bool pendingPinFixRotation = false;
  // The Held tool: which of x, y, z of the frame (0: the world's, else a
  // Frame or datum's id) the next held support holds, and each one's
  // displacement (mm, 0 = where it is; a static study's only) with the
  // expression typed. Nothing ticked until the user ticks it: the tool
  // refuses a click with none.
  std::array<bool, 3> pendingHold{false, false, false};
  std::array<double, 3> pendingHeldMm{0.0, 0.0, 0.0};
  std::array<std::string, 3> pendingHeldMmExpr;
  uint64_t pendingHeldFrame = 0;
  // The Cylindrical tool: radial, tangential, axial held. A seat holds its
  // shaft radially and along it; the turn is left to the user to hold.
  std::array<bool, 3> pendingCylHold{true, false, true};
  // The Contact tool: the next contact support's friction coefficient
  // (unitless; 0 = frictionless).
  double pendingContactFriction = 0.0;
  // The thermal tools' values, NaN until typed: a held temperature, a film
  // coefficient and an ambient are not derivable from the part, so the tool
  // refuses visibly until it has them (docs/ui/tool-sessions.md
  // #defaults-and-refusals). Heat flux: the total (W) when
  // `pendingFluxPerArea` is false, else W/m^2.
  double pendingTemperatureC = std::numeric_limits<double>::quiet_NaN();
  double pendingHeatW = std::numeric_limits<double>::quiet_NaN();
  double pendingFluxWm2 = std::numeric_limits<double>::quiet_NaN();
  bool pendingFluxPerArea = false;
  double pendingFilmWm2K = std::numeric_limits<double>::quiet_NaN();
  double pendingAmbientC = std::numeric_limits<double>::quiet_NaN();
  double pendingTorque = 0.0;
  std::string pendingTorqueExpr;
  bool torqueAxisChosen = false;
  AxisRef torqueAxis;
  // The next remote load's point (mm). Until one is typed it is the clicked
  // face's centroid pushed out along its normal by a tenth of the body's
  // bounding diagonal: a lever arm the picture can show. Its force and
  // direction are the Force tool's (pendingMagnitude, pendingDirection).
  glm::dvec3 pendingPoint{0.0};
  bool pointOverridden = false;
  // Faces pinned with the Probe tool: their stress in the study's result is
  // listed under the results, and their peaks marked in the viewport.
  // Panel state: a pin that should outlive the session is a requirement.
  struct ProbePin {
    uint64_t studyId = 0;
    ElementRef face;
  };
  std::vector<ProbePin> probes;
  // The Refine tool's size (mm), value+expr: until one is typed, half the
  // element size the face would be meshed at (SimulationArmTool).
  double pendingRefineMm = 0.0;
  std::string pendingRefineExpr;
  // The Shell tool's wall (mm), value+expr: 0 until typed, the wall then
  // measured across each face (a sheet part's gauge), as fem::ResolveShells
  // defaults it.
  double pendingShellMm = 0.0;
  std::string pendingShellExpr;
  // The Symmetry tool: keep the side the clicked face's normal points
  // away from.
  bool pendingSymmetryFlip = false;
  // A result on a symmetry plane drawn with its mirror image
  // (set_result_display {mirror}). Display only.
  bool mirror = false;
  // The geometry check (fem::CheckSimGeometry) for the tool window, cached
  // against what it was computed from (ui::CachedGeometryCheck).
  std::shared_ptr<const SimGeometryCheck> geometryCheck;
  // The load case the next force or pressure goes in, on a study with cases
  // (docs/topopt/README.md#load-cases); empty or gone = the first.
  std::string pendingCase;

  // Result overlay display. VonMises/Displacement are static/modal fields;
  // Shape (the optimized iso-surface as a grey body) and Density (a colormap
  // of the density field) are topology views.
  // Temperature and HeatFlux are a thermal study's (a static study under a
  // thermal load shows its Temperature too).
  enum class Field {
    None,
    VonMises,
    Displacement,
    Shape,
    Density,
    Temperature,
    HeatFlux,
    // What a static result's stress tensor is read by
    // (docs/simulation/README.md#results-display), each a fem::ResultField.
    PrincipalMax,
    PrincipalMid,
    PrincipalMin,
    AcrossLayers,
    InterlayerFactor,
    FactorOfSafety,
    PlasticStrain,
    ContactPressure,
    // A beam study's, drawn on the tubes
    // (docs/simulation/README.md#the-result-drawn-on-the-tubes).
    CombinedStress,
    FibreStress,
    AxialStress,
    BendingStress,
    AxialForce
  };
  Field field = Field::None;
  // The mesh the Mesh action made, drawn in place of the body
  // (docs/simulation/README.md#the-mesh-you-look-at): its element edges,
  // alone or over a colour by element quality or size. A result field and
  // the mesh view are one picture each: showing one switches the other off.
  enum class MeshView { Off, Edges, Quality, Size };
  MeshView meshView = MeshView::Off;
  // The build direction the across-layers fields read the stress along, in
  // the part's frame. A question asked of the result, not a study input
  // (docs/simulation/README.md#printed-layers); it starts as the world's up.
  glm::dvec3 layerNormal{0.0, 0.0, 1.0};
  // A shell result's surface the stress fields read
  // (docs/simulation/README.md#shell-studies): the worse of the two at each
  // node, the top (the side the wall was picked on) or the bottom.
  fem::ShellSurface shellSurface = fem::ShellSurface::Worst;
  // The legend's range clamp, in the field's own unit: a bound that is set
  // replaces that end of the field's range, and values past it take the
  // over or under colour. Cleared when the field changes.
  bool clampLo = false, clampHi = false;
  double rangeLo = 0.0, rangeHi = 0.0;
  // Markers at the field's maximum and minimum, with their values.
  bool showExtremes = true;
  // What the field overlay last built, for the legend and the markers: the
  // field's range, where its extremes are, what it is called. Rebuilt with
  // the overlay (ui::SyncFieldRenderer), never per frame.
  std::shared_ptr<const ShownField> shown;
  // The study check beside Run (docs/simulation/README.md
  // #checking-a-study), cached against the study and the document.
  std::shared_ptr<const StudyCheck> check;
  // The place a report row last framed (a worst element, a wall), marked in
  // the viewport while the mesh is on show.
  bool placeMarked = false;
  glm::dvec3 placeAt{0.0};
  // What the last Export VTU did, under its button.
  std::string exportNote;
  float deformScale = 0.0f; // shader-side warp multiplier (0 = undeformed)
  // Value-and-unit labels beside every boundary-condition glyph ("1.2 kN",
  // "0.5 MPa", "fixed", "g 9.81 m/s^2"). On by default: a setup whose
  // numbers are only in the panel cannot be checked against the picture.
  bool showLabels = true;
  // The load whose row was clicked in the window: its label stays on while
  // a mesh or a result is shown, when every other load's is hidden so the
  // picture is not covered in text. 0 = none.
  uint64_t selectedLoadId = 0;
  // The gravity glyph stands at the centre of mass, which is an OCC volume
  // integral over every body; cached against the document version so the
  // glyph pass does not recompute it per frame.
  uint64_t comVersion = 0;
  bool comKnown = false;
  glm::vec3 com{0.0f};
  // Assembly studies (S1): the active study's contact patches, planned on
  // demand and cached against the study's text and the documents' versions
  // (the imprint is a boolean; see ui::SimulationContacts).
  uint64_t contactKey = 0;
  std::vector<fem::ContactPatch> contacts;
  std::vector<fem::BondPatch> bonds; // S2: the glued seams, same cache
  std::string contactError;          // why the plan refused, shown in the panel
  // Why the last viewport placement was refused (a face clicked on an
  // occurrence that is not the meshed one), shown in the panel.
  std::string placeRefusal;
  int activeMode = 0; // modal: which mode shape the overlay displays
  int activeCase = 0; // static with load cases: which case it shows
  // Topology iso-surface threshold in [0,1]; 0 = auto (volume-matched).
  float topoThreshold = 0.0f;
  // What the field overlay put in the renderers (the iso-surface instance,
  // the bodies it hides, the key of the overlay built) is in
  // AppState::GpuProjection, with every other id a renderer holds.

  bool IsActive() const { return active; }
};

// Drives an offline path-traced still across UI frames (one sample batch per
// frame) so the Render modal can show progress and stay cancellable. main.cpp
// owns the pump; the toolbar modal reads/writes the request + result fields.
// A quick render's capture: `factor` x the still's size, RGB.
struct RasterFrame {
  std::vector<uint8_t> rgb;
  uint32_t width = 0, height = 0; // of `rgb`
  uint32_t factor = 1;            // supersampling; the PNG is width/factor
  float lineWeight = 0.0f;        // the lines as drawn, px of the PNG (0: none)
};

// A quick render's downsample + encode, on its worker (RendererSync.cpp).
struct QuickEncode;

// Frames of the VIEWPORT's render, one after another, read back pipelined
// (render::FrameStream): what a motion video films
// (docs/assemblies/README.md#motion-video). Made by `beginFrameCapture`,
// which aims the renderers at the capture's size; destroying it waits for
// the frames in flight and aims them back at the viewport, so it lives for
// one slice of the frame loop, never across frames.
class FrameCapture {
public:
  virtual ~FrameCapture() = default;
  // The renderers as they are now (camera, poses), one frame. Does not wait.
  virtual bool Submit(std::string* error) = 0;
  // The oldest frame in flight, waited for: width x height RGBA8 in memory
  // order B,G,R,A when `Bgra()`, else R,G,B,A; rows top to bottom.
  virtual bool Collect(std::vector<uint8_t>* pixels, std::string* error) = 0;
  virtual bool Full() const = 0; // Collect before the next Submit
  virtual size_t InFlight() const = 0;
  virtual bool Bgra() const = 0;
};

// A motion video export's outcome (MotionActions.h).
struct MotionVideoResult;
struct MotionClearanceOutcome;
struct MateRangeOutcome;
struct MotionShapeCopies;
struct SequenceShow;

struct RenderJob {
  bool active = false; // a render is in flight
  // QUICK (the raster capture, then an encode on a worker) or a path trace.
  bool quick = false;
  uint32_t supersample = 2;
  float progress = 0.0f; // quick: the encode's, 0..1
  std::shared_ptr<QuickEncode> encode;
  bool started = false; // BeginStill has run (internal)
  bool cancel = false;  // set by the UI to abort
  uint32_t width = 1280;
  uint32_t height = 720;
  uint32_t totalSamples = 512;
  int bounces = 3;   // light between surfaces (RTStillDesc::bounces)
  uint32_t done = 0; // samples traced so far
  uint32_t seed = 1;
  bool groundPlane = true; // shadow-catcher plane under the scene
  // A neutral sweep behind the model rather than the HDRI photograph. The
  // HDRI still lights the model and still fills its reflections.
  bool studioBackdrop = true;
  // Edges over the image, as the viewport draws them; a quick still's line
  // weight in output pixels (0 = the viewport's).
  bool outlines = true;
  float lineWeight = 0.0f;
  std::string outPath;
  // Result (valid once !active after having been started)
  bool finished = false; // a render completed (success or failure)
  bool success = false;
  std::string error;
  std::string resultPath;
  // Set when the finished picture is nearly one flat colour — which for a
  // still means the camera saw no geometry. A render that framed nothing
  // used to report a confident "Saved".
  std::string warning;
};

// All state the UI reads and writes, replacing main.cpp's globals. The
// document and undo stack are owned here (they are swapped by File > New /
// Open); everything else is a non-owning pointer to objects whose lifetime
// app/GpuOwners.cpp's owner table manages, replaced on every rebuild
// (ui::ForgetGpuProjection).
// The kind of document a project tab holds (A2/drawings/CAM jobs). A part is
// a feature list that builds bodies; an assembly is an occurrence list that
// places other parts; a drawing projects a part or assembly onto a 2D sheet;
// a job says how parts are cut out of a piece of stock
// (docs/cam/README.md#the-model); a simulation says how a part or an assembly
// is analysed (docs/simulation/README.md#the-simulation-document-core).
enum class DocKind { Part, Assembly, Drawing, Job, Simulation };

// One document of a project (assemblies A1/A2). The ACTIVE tab's
// document/assembly/commands live in AppState (so all existing single-document
// code is unchanged); an inactive tab stashes them here. Exactly one of
// `doc`/`assembly` is populated, per `kind`.
// Snapshot-based undo for an assembly tab's occurrence edits: each edit pushes
// the document as it was, sharing what the step before it holds the same
// (core/AssemblySnapshot.h) — simpler than generalizing Command/CommandStack,
// which are Document-only.
struct AssemblyHistory {
  std::vector<AssemblySnapshot> undo;
  std::vector<AssemblySnapshot> redo;
  // Action-clock stamps parallel to undo/redo (Phase V), so the global Undo
  // can compare this tab's most recent edit against a project-variable edit.
  std::vector<uint64_t> undoStamps;
  std::vector<uint64_t> redoStamps;
  // Part edits made as part of one assembly step, keyed by that step's stamp
  // (kept across undo and redo): {part slot id, the part command's stamp}.
  // Undoing or redoing the step undoes or redoes each of them on its part's
  // stack, when it is still that stack's top -- a fastener and the holes it
  // drilled are one Ctrl+Z (docs/parts/README.md#placing-is-one-undo-step).
  std::map<uint64_t, std::vector<std::pair<uint64_t, uint64_t>>> partSteps;
};

// Snapshot-based undo for a drawing tab (the AssemblyHistory pattern): a
// drawing is a small setup object (sheet + a few views/dims), so each edit
// pushes a full copy rather than generalizing the Document-only Command stack.
struct JobHistory {
  std::vector<cam::JobDocument> undo;
  std::vector<cam::JobDocument> redo;
  std::vector<uint64_t> undoStamps; // action-clock stamps, like the drawing's
  std::vector<uint64_t> redoStamps;
  // A pre-edit copy held back while a drag is still in progress (R7): one
  // undo step per drag, not one per frame of it.
  std::optional<cam::JobDocument> pending;
};

// Snapshot-based undo for a simulation tab (the job's pattern). A copy of a
// fem::SimDocument SHARES its results and meshes (SimStore), so a snapshot
// costs the settings and the studies, never a mesh.
struct SimHistory {
  std::vector<fem::SimDocument> undo;
  std::vector<fem::SimDocument> redo;
  std::vector<uint64_t> undoStamps; // action-clock stamps, like the job's
  std::vector<uint64_t> redoStamps;
  // A pre-edit copy held back while a drag is still in progress: one undo
  // step per drag, not one per frame of it.
  std::optional<fem::SimDocument> pending;
};

struct DrawingHistory {
  std::vector<DrawingDocument> undo;
  std::vector<DrawingDocument> redo;
  std::vector<uint64_t> undoStamps; // action-clock stamps (Phase V)
  std::vector<uint64_t> redoStamps;
};

// Project-wide variable undo (Phase V). A project-variable edit spans every
// tab (it re-evaluates the shared project symbols and regenerates all parts),
// so it can't live on any one document's CommandStack. Each entry snapshots the
// project parameter table to restore when applied, plus — for a rename, which
// also rewrote expressions inside every part — the reference rewrite to replay
// across all documents. Stamped from the shared action clock so the global
// Undo picks the most recent mutation. See AppActions project-var helpers.
struct CatalogSnapshot {
  nlohmann::json entries;
  uint64_t stamp = 0;
};
struct CatalogHistory {
  std::vector<CatalogSnapshot> undo, redo;
};

// What project.json says about the tabs: the folder registry and each tab's
// name and folder, by the tab's stable id. A rename or a folder verb is an
// edit of this and of nothing else.
struct TabLayout {
  struct Tab {
    uint64_t id = 0;
    std::string name, folder;
    bool operator==(const Tab&) const = default;
  };
  std::vector<std::string> folders;
  std::vector<Tab> tabs;
  bool operator==(const TabLayout&) const = default;
};

struct ImportedDocuments; // ui/ProjectImport.h

struct ProjectVarSnapshot {
  std::vector<Parameter> params; // the project table to restore when applied
  // The project tables, restored with the variables: a table edit is a
  // project-scope edit like a variable's, on the same cross-tab undo.
  std::vector<lookuptable::Table> tables;
  // ...and the template library (docs/modeling/templates.md#the-library):
  // saving, importing or deleting a template is the same kind of edit.
  std::vector<tmpl::Template> templates;
  // ...and the project's route types (docs/assemblies/routing.md#route-types).
  std::vector<route::RouteType> routeTypes;
  uint64_t stamp = 0;
  // When set, applying this entry first rewrites `docRefFrom` -> `docRefTo` in
  // every part's feature/parameter expressions (a project-var rename's ref
  // rewrite; empty for set/delete).
  std::string docRefFrom, docRefTo;
  // Features the edit also changed, each as the JSON to put back: an edit
  // that adds project variables AND points feature fields at them
  // (extract_variables, docs/variables/README.md#extracting-variables) is
  // one undo step, not one per stack.
  struct FeatureState {
    uint64_t partId = 0; // the part slot's id
    uint64_t featureId = 0;
    nlohmann::json json;
  };
  std::vector<FeatureState> features;
  // Part-local parameters changed from another tab (e.g. dragging a reference
  // part's Frame in an assembly when it uses part-local variables).
  struct PartParamState {
    uint64_t partId = 0;
    std::vector<Parameter> params;
  };
  std::vector<PartParamState> partParams;
  // Where the sketches the edit moved stood, by part slot
  // (docs/variables/README.md#undo).
  std::map<uint64_t, std::shared_ptr<const SolvedSketches>> solved;
  // Set: the entry is a TAB edit (a rename, a folder verb), and applying it
  // puts back these names and folders and nothing else -- no variable is
  // touched, nothing regenerates (ui::TabLayoutUndo,
  // docs/ui/README.md#undo-of-tabs-and-folders).
  std::optional<TabLayout> layout;
  // Set: the entry is an import from another project, and applying it takes
  // the documents it brought out of the project or puts them back, with the
  // variables, tables and route types above (ui/ProjectImport.h). Shared by
  // the entry and its inverse: the documents are in one place.
  std::shared_ptr<ImportedDocuments> imported;
};
struct ProjectVarHistory {
  std::vector<ProjectVarSnapshot> undo;
  std::vector<ProjectVarSnapshot> redo;
};

// A drawing tab's projections, beside its renders and stashed with them
// (docs/drawings/README.md#projection-off-the-frame). A render is what the
// sheet draws; this is what it was assembled from, so a change of scale, turn
// or place assembles it again without projecting anything.
struct DrawingRun; // ui/DrawingJob.cpp

struct DrawingProjectionState {
  struct Kept {
    std::shared_ptr<const drawing::ViewProjection> projection;
    // What it was projected from: the worker's own copies, held, so their
    // identity cannot be reused; compared (SameAs) with what the view would
    // project now to tell whether anything changed.
    drawing::ProjectionInputs inputs;
    uint64_t sourceVersion = 0; // the source's version when it was asked for
    // The view (a detail's parent, as a detail draws it) it was projected
    // for: a kept projection is drawn stale only for a SOURCE that moved,
    // never for a view whose own definition did.
    DrawingView view;
  };
  std::map<uint64_t, Kept> kept; // by view id; a detail has none of its own
  // Views a `drawing` job is projecting now, and for those with no geometry
  // yet, the box the sheet draws in its place: the source's bounds seen
  // along the view, in the view plane at 1:1 (model mm).
  std::set<uint64_t> projecting;
  std::map<uint64_t, std::pair<glm::dvec2, glm::dvec2>> placeholder;
  // Views a job landed while this tab was stashed: assembled when it is
  // shown again (assembling reads the live drawing).
  std::set<uint64_t> assemble;
  // Views added with their place (and maybe their scale) still to choose,
  // which waits on their projection's bounds: true = choose the scale too.
  std::map<uint64_t, bool> placePending;
  // An update was asked for while a job was projecting another tab's views.
  bool updateOwed = false;
  // File > Export waiting on this tab's projection: written when the last
  // view lands, dropped (with a message) if it is cancelled.
  std::string exportPath;
  // Frames the sheet drew a placeholder in a projecting view's place: what
  // the GUI suite asserts the placeholder by.
  uint64_t placeholderFrames = 0;
};

// The worker's own copy of every shape a drawing view projects, by the
// shape's identity (GeometryId, PlacementId): handed to each projection, so
// the projection cache, which keys on identity, keeps hitting from one
// update to the next. An entry holds its original, so the identity cannot be
// reused; one whose revision moved is copied again.
struct DrawingShapeMemo {
  struct Entry {
    CADShape original;
    CADShape copy;
    uint64_t revision = 0;
    uint64_t used = 0;
  };
  std::map<std::pair<const void*, uint64_t>, Entry> entries;
  uint64_t clock = 0;
};

// What the CAM results on screen are ABOUT
// (docs/cam/gui.md#whose-results-are-on-screen): the project, the job tab and
// the setup, each by identity -- a slot id and a setup id, never a version.
// The verdict, the leftover, the fixture hit and the saved path used to be
// global and "cleared on any edit"; a switch to another job or setup is not
// an edit, so the Generate window went on showing the previous job's verdict
// and file.
struct CamResultOwner {
  uint64_t project = 0; // AppState::projectGeneration
  uint64_t job = 0;     // the job tab's PartSlot::id; 0 = no job on screen
  uint64_t setup = 0;   // the setup's id in that job; 0 = none yet
  bool operator==(const CamResultOwner&) const = default;
};

// One setup's last run, kept while another setup or tab is on screen and put
// back when it returns. The verdict comes back only while `verdictKey` still
// matches the job (ui::CamVerdictKey): an edit to the job or to a part it
// cuts makes it a verdict about something else. The saved path always comes
// back -- the file was written, and says so as long as it did before.
struct CamSetupResult {
  bool hasVerdict = false;
  uint64_t verdictKey = 0;
  std::vector<cam::VerdictLine> verdict;
  std::vector<glm::dvec3> leftover;
  std::optional<glm::dvec3> fixtureHit;
  std::string lastPost;
};

struct PartSlot {
  uint64_t id = 0; // stable per-document id (A2): what occurrences reference
  std::string name;
  // Display grouping for the bottom tab bar ("" = top level). Assembly
  // import puts its extracted parts in a folder named after the assembly so
  // a 100-part import is one flyout, not 100 tabs. Cosmetic only — storage
  // stays flat, ids/references are unaffected.
  std::string folder;
  DocKind kind = DocKind::Part;
  // Has this tab ever been framed? A camera is global, not per-tab, so
  // switching from a 20 mm bracket to a 5 m dock used to leave you INSIDE the
  // dock — an assembly full of parts looking like an empty scene. The first
  // time a tab is shown it gets a fit; after that its framing is yours.
  bool everFramed = false;
  std::unique_ptr<Document> doc; // part: null while this tab is active
  std::unique_ptr<AssemblyDocument> assembly; // assembly: null while active
  std::unique_ptr<DrawingDocument> drawing;   // drawing: null while active
  std::unique_ptr<cam::JobDocument> job;      // job: null while active
  std::unique_ptr<fem::SimDocument> sim;      // simulation: null while active
  std::unique_ptr<CommandStack> commands;     // null while active (parts only)
  AssemblyHistory history;       // assembly undo/redo (stashed here)
  DrawingHistory drawingHistory; // drawing undo/redo (stashed here)
  JobHistory jobHistory;         // job undo/redo (stashed here)
  SimHistory simHistory;         // simulation undo/redo (stashed here)
  // Projected view geometry for a stashed drawing tab (D2). Kept across tab
  // switches so re-entering a drawing doesn't silently re-project — staleness
  // is only cleared by an explicit update (the FEM rule).
  std::map<uint64_t, drawing::SheetView> drawingRenders;
  // The drawing document's version the renders above were built at, so
  // an update can skip views that cannot have changed (U11).
  uint64_t drawingRendersVersion = 0;
  DrawingProjectionState drawingProjections; // stashed with the renders
  uint64_t lastSavedVersion = 0; // save stamp at the last save (dirty check)
  // A hash of the document's content as it was opened or last saved (its
  // DocumentIO fingerprint; 0 = not known, as for a document added since):
  // a document whose stamp moved while its content came back to this is
  // no unsaved work, and autosave writes no copy of it
  // (docs/versioning/README.md#autosave-and-recovery). Kept on the slot
  // whether or not it is the active tab.
  uint64_t savedContent = 0;
  // Assembly tabs only (A4): referenced parts' stamps (ui::PartStamp: the
  // Version and the configurations' revision) at this assembly's last solve,
  // stashed while inactive. See AppState field.
  std::unordered_map<uint64_t, uint64_t> solvedPartVersions;
  // Assembly tabs only: the session's motion results and the revisions they
  // ran at, stashed while inactive. A study id is unique within its assembly
  // only, so held in AppState across a switch they answered the next
  // assembly's study of the same id. See AppState::motionResults.
  std::map<uint64_t, motion::Result> motionResults;
  std::map<uint64_t, std::string> motionResultRevisions;
  // Job tabs only: each setup's last run, by setup id, stashed while the tab
  // is inactive (AppState::camSetupResults, ui::SyncCamResultOwner).
  std::map<uint64_t, CamSetupResult> camResults;
  // ...and which setup was the active one. Setup ids count from the same
  // start in every job, so a global one made the NEXT job's setup of that id
  // active, or its first.
  uint64_t camActiveSetup = 0;
};

// THE selection (docs/ui/selection.md#one-selection-set): one typed, ordered
// set that every context reads and writes. Items are stable across regeneration
// — features/occurrences/mates by id, geometry by stable element name — never
// by mesh/face index (mesh ids change on every regen). Renderer highlights
// are a per-frame projection of this set, not parallel state.
// One piece of a fastener joint and where it goes (docs/parts/README.md).
//
// Here rather than in AssemblyActions.h — which is where it belongs by
// subject — because the TOOL's own state holds a plan and the ghost draws it,
// and AssemblyActions.h includes this header rather than the reverse.
//
// The fit worked all of this out and then used it only at commit time, so a
// dry run reported the SPEC but not the PLACEMENT: an answer missing the half
// a preview needs, and a slightly dishonest one for an agent asking "what
// would this do".
struct PlannedPart {
  std::string standard; // "iso4762", "iso7089", "iso4032"
  std::string size;     // "M12"
  double length = 0.0;  // 0 for a nut or a washer
  glm::dvec3 position{0.0};
  glm::dquat orientation{1.0, 0.0, 0.0, 0.0};
  // Which occurrence this piece RIDES ON, so it follows when that part moves
  // (docs/parts/README.md). The fit decides it rather than the
  // placement guessing after the fact: the screw and the washer under its
  // head bear on the part the head sits against, the nut and its washer on
  // the LAST part in the stack. Attaching the far side to the near part would
  // stretch a rigid group across a joint that is allowed to open.
  uint64_t ridesOn = 0;
};

// Stage 3 (`through`): per-layer plan/outcome returned by FitFastenerThrough
// and cached on FastenerTool so the viewport ghost can draw planned holes.
struct ThroughLayerResult {
  std::string part;
  uint64_t occurrence = 0;
  double thicknessMm = 0.0;
  std::string status; // "drill" | "has_hole" | "refused"
  double diameterMm = 0.0;
  std::string fit;
  bool tapped = false;
  int passes = 1;
  std::string holeFeature;
  std::vector<std::string> sharedBy;
  std::string reason;
  // World geometry of the hole to be cut (for FastenerTool ghost preview).
  glm::dvec3 ghostOrigin{0.0};
  glm::dvec3 ghostAxis{0.0};
  double ghostLength = 0.0;
};

// Where a viewport click landed, kept on the item it selected
// (docs/ui/selection.md#where-it-was-clicked). In the clicked part's OWN
// frame, so a placement that moves takes it along. Read through
// ui::ClickSpotOf, which answers nothing once the body is not the one
// clicked.
struct SelectionClick {
  CADShape shape; // the body as it was clicked
  size_t bodyIndex = 0;
  std::vector<uint64_t> path; // the leaf below the occurrence, if any
  ElementRef element;         // face or edge under the pointer; unset on a cut
  glm::dvec3 point{0.0};
  std::optional<glm::dvec3> normal; // unset on an edge and on a cut
};

struct SelectionItem {
  enum class Kind : uint8_t {
    Face,
    Edge,
    Body,
    Feature,
    Occurrence,
    Mate,
    Relation,     // a relation row in an assembly's Model panel
    SketchRegion, // U2
    Connector,    // U7c: mate connector — id = occurrence, element = face
    Operation,    // a CAM operation row (job tabs); id = the operation's id
    // A job part's sketch entity drawn on a job tab, as an engraving target
    // (docs/cam/gui.md#engrave-from-the-viewport): element = {sketch id,
    // "g<entity id>"}, jobPartId = the part it lies on.
    SketchCurve,
    // The CAM panel's other rows
    // (docs/ui/selection.md#lists-one-gesture-one-delete), so Delete and the
    // list's multi-select reach them as they reach an operation: a setup (id =
    // its id), a job part (id = the JobPart's id), a fixture (id = its id) and
    // a tool of the ACTIVE setup (id = its number).
    CamSetup,
    JobPart,
    Fixture,
    CamTool,
    // A simulation tab's tree rows that a list selection and Delete reach
    // (docs/ui/panels.md#simulation-tab-the-model-panel): a study (id = its
    // id) and a support or a load (id = the load's id, which the
    // simulation's one counter keeps unique across its studies).
    SimStudy,
    SimLoad,
    // The rest of the simulation tree's rows (docs/ui/selection.md
    // #lists-one-gesture-one-delete), so Delete and Shift reach them as they
    // reach studies and loads: a load case (id = its study, element.name =
    // its name), a topology study's kept face (id = its study, element = the
    // face) and keep-out (id = its study, element.name = its index), and a
    // row of the Geometry group (element.name "suppressed" with id = the
    // feature and element.featureId = its part document (0 on a part),
    // "symmetry", or "refinement" with id = its index).
    SimCase,
    SimKeep,
    SimKeepOut,
    SimGeometry,
    // A reference-part Frame triad picked in an assembly viewport (Stage 5):
    // id = rootOccurrenceId, element.featureId = Frame feature id,
    // innerPath = leaf occurrence path inside sub-assemblies.
    RefFrame
  };
  static constexpr int kKindCount = static_cast<int>(Kind::RefFrame) + 1;
  Kind kind = Kind::Feature;
  uint64_t id = 0;    // Feature/Occurrence/Mate id; Body: its createdBy
  ElementRef element; // Face/Edge/SketchRegion: {featureId, stable name}
  // Connector only: the snapped edge (hole center / edge midpoint) refining
  // the face anchor. Empty for every other kind.
  ElementRef snapElement;
  // Connector only: the SECOND edge of a corner snap (v65) — a corner is
  // where two named edges meet, and needs both to be found again. Empty
  // unless the snap is a corner.
  ElementRef snapElement2;
  // Connector only (A5): the occurrence ids inside `id` down to the leaf
  // whose face this is. Empty when the occurrence places that part directly
  // — which is every pick that is not inside a sub-assembly.
  std::vector<uint64_t> innerPath;

  // Which JOB PART this pick landed on, when the tab is a job (v76). 0
  // everywhere else. Two parts in one job can own the same feature id AND
  // the same element name -- a job made of one part machined twice is the
  // easy case -- so the ElementRef alone names two faces, and resolving it by
  // search picks whichever comes first. That is the wrong bracket, cut for
  // real. Not part of operator==: it is where the pick HAPPENED, and the
  // same face picked twice is the same selection.
  uint64_t jobPartId = 0;

  // Where it was clicked; null for an item no viewport click made. Not part
  // of operator== either: the same face clicked elsewhere is the same item.
  std::shared_ptr<const SelectionClick> click;

  bool operator==(const SelectionItem& o) const {
    return kind == o.kind && id == o.id &&
           element.featureId == o.element.featureId &&
           element.name == o.element.name &&
           snapElement.name == o.snapElement.name &&
           snapElement2.name == o.snapElement2.name && innerPath == o.innerPath;
  }
};

// The bit a Kind occupies in a selection-filter mask (SlotSpec::kinds,
// SlotPickState::kinds, the pipeline's candidate filter).
constexpr uint32_t SelectionKindBit(SelectionItem::Kind k) {
  return 1u << static_cast<int>(k);
}

struct Selection {
  std::vector<SelectionItem> items; // ordered: pick order matters to tools
  // Where a Shift+click range starts, per kind: the id last selected by a
  // plain click in a LIST (ListRowClicked). 0 = no anchor. Kept apart from
  // `items` because an anchor outlives the selection it started — Ctrl-click
  // a row out and Shift-click still ranges from the same place.
  uint64_t rangeAnchor[SelectionItem::kKindCount] = {};

  bool Empty() const { return items.empty(); }
  void Clear() { items.clear(); }
  void Replace(const SelectionItem& it) { items.assign(1, it); }
  // Ctrl+click semantics: present → remove, absent → append.
  void Toggle(const SelectionItem& it) {
    const auto f = std::find(items.begin(), items.end(), it);
    if (f != items.end())
      items.erase(f);
    else
      items.push_back(it);
  }
  bool Has(const SelectionItem& it) const {
    return std::find(items.begin(), items.end(), it) != items.end();
  }
  const SelectionItem* First(SelectionItem::Kind k) const {
    for (const auto& it : items)
      if (it.kind == k)
        return &it;
    return nullptr;
  }
};

// How a save a person started ended. `Asking`: refused, and its own question
// (changed on disk, a lossy open) is up.
enum class SaveOutcome { None, Saved, Cancelled, Asking, Failed };

struct LastSave {
  SaveOutcome outcome = SaveOutcome::None;
  std::string error;
};

// The unsaved-changes prompt (ui/UnsavedPrompt.h).
struct UnsavedPrompt {
  // Whether this instance asks at all: the person's visible window only, set
  // by main(). A hidden, headless or GUI-test run has nobody to answer.
  bool asks = false;
  std::function<bool(AppState&)> go; // the held action; empty = none
  std::string doing;                 // "closing Loböle"
  std::string whyNoSave;             // set: no Save button, and this instead
  std::string error;                 // why the last Save did not land
  bool quits = false;
  bool saving = false; // waits on the save's own question

  void Clear() {
    const bool keep = asks;
    *this = {};
    asks = keep;
  }
};

struct AppState {
  // V3 render_sheet capture in flight: viewport overlays (the view cube)
  // hide so the composited tiles show geometry only. Driven per-frame by
  // RemoteServer::ProcessPending.
  bool sheetCapture = false;

  // Owned: the ACTIVE tab's model. For a part tab, `document`/`commands` are
  // live and `assembly` is null; for an assembly tab, `assembly` is live and
  // `document`/`commands` are null. They are mutually exclusive.
  std::unique_ptr<Document> document;
  std::unique_ptr<CommandStack> commands;
  std::unique_ptr<AssemblyDocument> assembly;
  AssemblyHistory assemblyHistory; // active assembly's undo/redo (A2 phase 3)
  // Active drawing tab (workstream 13): exactly one of document/assembly/
  // drawing is live, per the active PartSlot's kind. A drawing projects other
  // documents onto a 2D sheet — no feature list, no occurrences.
  std::unique_ptr<DrawingDocument> drawing;
  DrawingHistory drawingHistory;
  // Active job tab: the CAM setups used to live on the part Document, which
  // made every job about one part (docs/cam/README.md#the-model).
  std::unique_ptr<cam::JobDocument> job;
  JobHistory jobHistory;
  // How many edits have been made to a job (ui::MarkJobEdited), ever, on any
  // tab. The undo guard compares it before and after a frame's panel instead
  // of serializing the whole job twice a frame to see whether anything moved
  // (docs/cam/gui.md#undo). Every job edit bumps it; drawing never does.
  uint64_t jobEdits = 0;
  // The active job's assembled bodies and the key they were built at
  // (ui::JobBodies). Derived, never serialized: this is where
  // `document->GetBodies()` used to be read from, and some of those reads are
  // per-frame.
  std::vector<Body> jobBodies;
  uint64_t jobBodiesKey = 0;
  // …and the same list laid out in the active setup's frame
  // (ui::JobPlacedBodies): what the viewport draws and what a pick resolves
  // against.
  std::vector<Body> jobPlacedBodies;
  uint64_t jobPlacedKey = 0;
  // Active simulation tab: what is analysed and the studies asked of it
  // (docs/simulation/README.md#the-simulation-document-core). Its subject's
  // bodies are another tab's, so the tab draws them from there
  // (ui::SimSubjectBodies, cached here by ui::SimRenderVersion).
  std::unique_ptr<fem::SimDocument> sim;
  SimHistory simHistory;
  // How many edits have been made to a simulation (ui::MarkSimEdited), ever,
  // on any tab: what ui::SimUndoGuard records on, as jobEdits for a job.
  uint64_t simEdits = 0;
  std::vector<Body> simBodies;
  // Beside each of simBodies, the top-level occurrence it belongs to on an
  // assembly subject (0 on a part's): ui::SimBodyOccurrence.
  std::vector<uint64_t> simBodyOccurrences;
  uint64_t simBodiesKey = 0;
  // Part→assembly change propagation (A4): {partId → ui::PartStamp, the
  // Version and the configurations' revision} stamped at the active
  // assembly's last solve. AssemblyPartsStale compares
  // against these on tab activation, so a part edit re-solves mates
  // automatically. In-memory session state — never persisted (the F5
  // `partVersion` git pin is a separate, reserved concept).
  std::unordered_map<uint64_t, uint64_t> solvedPartVersions;

  // Multi-document project (A1/A2): all tabs; `activePart` indexes the one
  // whose model is live above. One entry = today's single part.
  std::vector<PartSlot> parts;
  int activePart = 0;
  uint64_t nextPartId = 1; // stable document-id allocator (A2)
  // Tab-bar folder registry, in display order. THE list of folders: lets a
  // folder exist empty ("+ > New folder" before anything is filed in it, or
  // after its last member moves out). Slot folders self-register on
  // load/import; only Dissolve removes an entry. Persisted in project.json.
  std::vector<std::string> tabFolders;

  // Project-wide variables (docs/variables/README.md#concepts). THE
  // project scope: an ordered parameter table shared by every part, and its
  // evaluated symbols. Every slot's Document borrows &projectSymbols
  // (SetProjectSymbols); a feature expression resolves local-first then here.
  // set_variable defaults to this scope. Persisted in project.json (multi-part)
  // or the lone part file (single-part = the whole project). projectSymbols is
  // derived — re-evaluated by ui::SyncProjectScope on every project-var edit.
  nlohmann::json catalogs = nlohmann::json::array();
  CatalogHistory catalogHistory;
  std::vector<Parameter> projectParameters;
  // Project tables (docs/variables/README.md#tables): saved in project.json
  // (or a lone part's envelope), read by lookup() in every part; their cells
  // are seeded into projectSymbols by SyncProjectScope.
  std::vector<lookuptable::Table> projectTables;
  // The project's design requirements (docs/requirements/README.md): saved
  // in `requirements/` beside project.json (or a lone part's envelope), each
  // with the evidence its last check took. An edit or a check marks
  // projectMetaDirty; `requirementsEdits` counts both, so the panel knows
  // its rows are out of date without hashing every frame.
  std::vector<req::Requirement> requirements;
  uint64_t nextRequirementId = 1;
  uint64_t requirementsEdits = 0;
  // Last `line_of_sight` answer's failing lines and blockers, drawn in the
  // viewport (`SceneOverlays` / `SelectionPipeline`). `stamp` is
  // SightOverlayStamp when it was answered: an edit to the assembly or any
  // part since makes it another model's, and DropStaleSightOverlay clears it.
  struct SightOverlayState {
    uint64_t assemblyId = 0;
    uint64_t stamp = 0;
    struct Line {
      glm::vec3 from{0.0f};
      glm::vec3 to{0.0f};
      bool blocked = false;
      std::optional<glm::vec3> hit;
    };
    std::vector<Line> lines;
    std::vector<std::vector<uint64_t>> blockerChains;
  };
  SightOverlayState sightOverlay;
  // The project's feature templates (docs/modeling/templates.md#the-library):
  // what Save as template writes and the insert tool reads. Saved in
  // project.json under "templates" (a lone part's file carries them, v161).
  // A Template instance carries its own definition, so nothing regenerates
  // from this.
  std::vector<tmpl::Template> projectTemplates;
  // The project's own route types, after the built-in ones
  // (docs/assemblies/routing.md#route-types); saved in project.json.
  std::vector<route::RouteType> projectRouteTypes;
  SymbolTable projectSymbols;
  // TrimUndoHistory's (ui/UndoMemory.h): each step's size by its stamp, and
  // the action clock and limit it last looked at.
  std::unordered_map<uint64_t, size_t> undoStepBytes;
  std::pair<uint64_t, uint64_t> undoTrimmed{0, 0};
  ProjectVarHistory projectVarHistory; // cross-tab undo for project-var edits

  // ImGui::IsAnyItemActive() sampled once per frame by the frame loop, right
  // before SyncDocumentRenderers reads it. The field exists so the actions
  // layer can gate on "a widget is being dragged" without including ImGui —
  // see ui/Overlays.h and docs/architecture.md#the-ui-actions-layer.
  bool anyWidgetActive = false;

  // The exact fit an open or a tab's first visit owes the camera on a
  // --headless instance (FitCameraOnOpen): it frames on the cheap boxes and
  // leaves this set, and the first look settles it (SettleCameraFit), as the
  // projection is pulled
  // (docs/rendering/README.md#the-camera-fit-waits-for-a-look). What the camera
  // was when it was set: a camera moved since is someone's framing, and the fit
  // is dropped rather than made over it.
  struct PendingCameraFit {
    bool pending = false;
    uint64_t slotId = 0; // the tab the open framed
    glm::vec3 pivot{0.0f}, forward{0.0f}, up{0.0f};
    float distance = 0.0f, aspect = 0.0f;
  };
  PendingCameraFit cameraFit;

  // Non-owning
  Camera* camera = nullptr;
  MeshRenderer* meshRenderer = nullptr;
  OutlineRenderer* outlineRenderer = nullptr;
  RayTracingRenderer* rayTracer = nullptr;
  SketchRenderer* sketchRenderer = nullptr;
  UnderlayRenderer* underlayRenderer = nullptr; // sketch reference images (v49)
  FieldRenderer* fieldRenderer = nullptr;       // FEM result overlay
  StockRenderer* stockRenderer = nullptr;       // CAM cutting simulation
  FaceSelector* faceSelector = nullptr;
  IBLTextures* ibl = nullptr;
  // The procedural outdoor sky's maps for a sun `sunElevationDeg` up at
  // azimuth 0, built the first time a sky still asks and kept for the next
  // one with the same elevation; the still turns them to its sun's azimuth
  // (docs/rendering/still-render.md#the-sky). Installed with `ibl` by
  // ui::ForgetGpuProjection after every build; null without a renderer, and
  // the result is null when the maps cannot be built.
  std::function<IBLTextures*(double sunElevationDeg)> skyEnvironment;
  GLFWwindow* window = nullptr;

  // Mate creation tool (A3 phase 3): a toolbar button starts it with a mate
  // type; the user clicks two occurrence faces (connectors), then a preview
  // mate is added + solved live for accept/cancel. See AppActions mate-tool
  // helpers + OccurrencePanel.
  struct MateToolState {
    bool active = false; // picking connectors for a new mate
    MateType type = MateType::Fastened;
    bool haveFirst = false;     // the first connector is picked
    Connector first;            // occurrence + face anchor of the first pick
    uint64_t previewMateId = 0; // non-zero once both picked: the live preview
    // U7c: non-zero = the session re-picks THIS existing mate's connectors
    // (each pick rewrites a side + re-solves; no preview mate involved).
    uint64_t editMateId = 0;
    // Transient connector resolved under the cursor before a click. It uses
    // the same face/snap inference as MateToolPick but never affects a mate.
    bool hasHover = false;
    Connector hover;
    bool hoverSnapIsMidpoint = false;
    bool hoverSnapIsCorner = false;
    std::string message; // transient hint (e.g. "pick a named face")
  };

  // 3D drag gizmo for the selected occurrence (A2.5). World-aligned translate
  // arrows + rotate arcs; a drag mutates the occurrence transform live (cheap
  // per-instance update, no resync) and snapshots/solves once on release.
  struct GizmoDrag {
    bool active = false;
    int axis = -1;       // handle axis index (into the gizmo frame below)
    bool rotate = false; // false = translate along axis, true = rotate about it
    glm::dvec3 startPos{0}; // occurrence position at grab (free drag)
    glm::dquat startRot{1, 0, 0,
                        0}; // occurrence orientation at grab (free drag)
    double startParam =
        0.0; // axis coordinate (translate) / angle (rotate) at grab
    // A rotate drag is UNWRAPPED: the mouse's angle about the axis comes
    // from atan2 and wraps at +-pi, and measuring from the grab angle made
    // the DOF jump a full turn when the cursor crossed that line — invisible
    // on a gear (every tooth is periodic), a 226 mm leap on the rack it
    // drives. `turned` accumulates the per-frame delta, each wrapped into
    // (-pi, pi], from the angle seen last frame.
    double lastAngle = 0.0;
    double turned = 0.0;
    // The gizmo's frame: world axes at the occurrence origin for a free drag,
    // or the mate's connector-A world frame for a drag-within-mate (phase 3).
    glm::dvec3 frameOrigin{0};
    glm::dvec3 frameAxis[3]{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    // Drag-within-mate: non-zero → the drag writes this mate's DOF (offset/dx/
    // dy/rotation/ballRotation) instead of the occurrence transform. Only one
    // scalar DOF drags at a time (startDof); ball uses the quaternion.
    uint64_t mateId = 0;
    double startDof = 0.0;
    glm::dquat startBall{1, 0, 0, 0};
    // Mate limits (docs/assemblies/README.md#mate-limits): what holds the
    // drag at a stop, shown beside the cursor while it does -- "held at
    // rotation max 95°" -- and empty while the drag moves freely.
    std::string heldBy;
    // A MOVING PART of a flexible placement (v129): non-zero -> the grabbed
    // thing is this occurrence of the placement's sub-assembly, and `mateId`
    // (when set) is the sub-assembly's mate that places it -- the drag writes
    // the placement's own pose of that mate (SetMateDofAt, path [placement]).
    uint64_t innerOcc = 0;
    uint64_t placement = 0;
    // Explode authoring (A4): non-zero → the drag writes the occurrence's
    // ExplodeStep.offset in this exploded view (translate only; the solved
    // transform is untouched).
    uint64_t explodeView = 0;
    glm::dvec3 startOffset{0};
    // A JOB tab (round two, M5): non-zero -> the drag writes this job part's
    // placement in the active setup -- in-plane position along X/Y, spin
    // about Z. Fixturing (which face is up) stays a face pick.
    uint64_t jobPartId = 0;
    glm::dvec2 startPlace{0.0, 0.0};
    double startRotZ = 0.0;
    glm::dvec3 startBoxMin{0}, startBoxMax{0}; // the part as drawn at grab
    // A FIXTURE on a job tab (docs/cam/gui.md#gizmos): non-zero ->
    // the drag moves this fixture, X/Y/Z and a spin about Z, snapping its
    // own flat faces to the stock's planes. `facePlanes[axis]` are those
    // faces square to each axis at grab, as (coordinate, what it is) in bed
    // space; `snapLabel` says what the drag is snapped to now, for the
    // editor to show while it moves.
    uint64_t fixtureId = 0;
    glm::dvec3 startFixturePos{0.0};
    struct FacePlane {
      double at = 0.0;
      std::string what;
    };
    std::vector<FacePlane> facePlanes[3];
    std::string snapLabel;

    // A skeleton Frame translate gizmo (Stage 5): part tab (frameOccId == 0)
    // or a reference part's Frame picked in an assembly (frameOccId != 0).
    // Preview updates `framePreviewDelta` without running SyncProjectScope;
    // releasing commits modified coordinate variable(s) in one undo step.
    uint64_t frameId = 0;
    uint64_t framePartId = 0;
    uint64_t frameOccId = 0;
    std::vector<uint64_t> frameInnerPath;
    glm::dvec3 frameStartOrigin{0.0};
    glm::dvec3 framePreviewDelta{0.0};
    glm::dmat4 frameToWorld{1.0};
    std::string frameVarName;
    double frameStartCoord = 0.0;
    std::string frameLockNotice;
    double frameLockNoticeUntil = -1.0;
  };

  // Direct-manipulation handle on the pending preview feature
  // (docs/ui/viewport-handles.md): drags the feature's headline scalar (extrude
  // distance / blend radius / revolve angle) along a grab-time axis. Preview
  // only, so no undo bookkeeping — accept commits the whole feature.
  struct HandleDrag {
    bool active = false;
    uint64_t featureId = 0;  // the pending feature at grab (undo-safe check)
    bool rotate = false;     // an arc vs a linear arrow
    glm::vec3 axisOrigin{0}; // drag line / arc-plane center at grab
    glm::vec3 axisDir{0, 0, 1};
    double startValue = 0.0; // the parameter at grab (Esc restores this)
    float startParam = 0.0f; // axis coordinate / arc angle at grab
    // Non-zero when the handle belongs to a SECTION rather than a pending
    // feature — sections are view state, so there is no feature to resolve
    // and no regeneration to run.
    uint64_t sectionId = 0;
    // Which scalar of the pending feature is being dragged — an extrude has
    // a distance arrow, a second one when two-sided, and a twist arc
    // (PreviewHandles.cpp's HandleParam). Also the handle's sub-id.
    int param = 0;
  };

  // In-context editing (A4): non-zero while a part tab is being edited with
  // its context assembly ghosted around it. The part renders at identity;
  // every other occurrence renders at OccMatrix(edited)⁻¹·OccMatrix(other)
  // (the assembly brought to the part, so part tooling is untouched). Set by
  // EnterInContextEdit; cleared by any tab switch (SetActivePart).
  struct InContextEdit {
    uint64_t assemblySlotId = 0; // PartSlot::id of the context assembly
    uint64_t occurrenceId = 0;   // the occurrence being edited
  };
  InContextEdit inContext;

  // Exploded-view display state (A4): TRANSIENT, never saved — which of the
  // active assembly's exploded views is applied, and how far. Rendering (and
  // picking, which follows it) composes Translate(factor·step.offset) in
  // front of each solved occurrence transform; the document is untouched.
  uint64_t activeExplodedView = 0; // 0 = none (normal display)
  float explodeFactor = 1.0f;
  // The Exploded-views tool window is open. The view outlives it, the way the
  // Section tool's cuts do: closing the window means done EDITING the
  // explode, not done looking at it, so activeExplodedView is left alone.
  bool explodeToolOpen = false;
  // The assembly panel's editors, floating
  // (docs/ui/panels.md#assembly-tab-the-model-panel): the occurrence or the
  // relation whose properties the tool window shows, from a double-click on its
  // row. 0 = none. They were "Selected occurrence" / relation fields inline
  // under the lists, which changed the panel's length under the cursor. (A mate
  // edits in the mate tool's own Edit Mate mode.)
  uint64_t asmEditOccurrence = 0;
  uint64_t asmEditRelation = 0;
  // The same window in CREATE mode (docs/assemblies/relations.md#in-the-app):
  // the relation being drafted, made only on Accept.
  struct RelationDraft {
    enum class Kind {
      Gear,
      InternalGear,
      Linear,
      Epicyclic,
      Geneva,
      Contact,
      Sum
    };
    struct Member {
      std::vector<uint64_t> path; // a mate inside a flexible placement
      uint64_t mate = 0;          // 0 = not picked yet
      double teeth = 0.0;         // 0 = not given yet
    };
    Kind kind = Kind::Gear;
    Member a, b;              // gear, internal gear, linear
    double ratio = 1.0;       // linear
    bool linearTurns = false; // a linear between two turns, else two slides
    double phase = 0.0;       // b's unit; an epicyclic's constant
    // A sum's phase follows where its members stand until one is typed.
    bool phaseTyped = false;
    Member sun, ring, carrier;
    std::vector<Member> planets;
    // Stepped planets: the planet's gear meshing the sun and the one meshing
    // the ring (0 = not given yet); the planets then all turn by the first.
    bool stepped = false;
    double planetTeethSun = 0.0, planetTeethRing = 0.0;
    int planetPick = -1; // the planet row whose mate and teeth are shown
    // A Geneva carry (v173): its slot count (0 = not given yet) and where
    // in the driver's turn its window opens, degrees.
    double slots = 0.0;
    double startDeg = 0.0;
    // A contact relation (docs/assemblies/relations.md#contact): whether the
    // follower turns (else it slides), and the sense it is held in — 0 from
    // gravity, +1 / -1 stated.
    bool followerTurns = false;
    int toward = 0;
    // A sum of two inputs (docs/assemblies/relations.md#sum): `a` and `y`
    // the inputs, `b` the driven mate; whether each turns (else slides),
    // and each input's ratio in b's unit per its own (deg or mm).
    Member y;
    bool sumTurns[3] = {true, true, true}; // x, y, driven
    double ratioX = 1.0, ratioY = 1.0;
  };
  bool asmNewRelation = false;
  RelationDraft relationDraft;
  // A refused edit in that window -- Flexible, the configuration picker, a
  // relation's side -- shown under the control that was clicked, with the
  // app's reason, until the next edit there or another occurrence is edited
  // (docs/ui/panels.md#assembly-tab-the-model-panel).
  std::string asmEditRefusal;
  uint64_t asmEditRefusalFor = 0; // the occurrence or relation it is about
  // The bill of materials, as a floating window with real columns; it was a
  // two-column table under a collapsing header in the narrow dock.
  bool bomWindowOpen = false;

  // The Simulation tool window on an ASSEMBLY tab is open
  // (docs/simulation/README.md#assembly-studies): the third of the floating
  // viewport modes beside explode and motion, since the Model dock there is
  // the occurrence panel. Its studies live on the AssemblyDocument.
  bool simulationToolOpen = false;

  // Motion studies (G2): the panel's selection and scrub position, and the
  // results of runs, by study id. A result is a product of running, like a
  // FEM result — never saved. Keyed by study id alone: the map is cleared
  // when the assembly tab changes underneath it (MotionActions).
  uint64_t activeMotionStudy = 0;
  float motionT = 0.0f;
  // The Motion tool window is open. Like the explode window, closing it does
  // not put the assembly back: the scrubbed pose is where you left it.
  bool motionToolOpen = false;
  std::string motionAddRefusal; // why Add/Run refused, shown in the panel
  // The Model panel's Springs section (docs/assemblies/README.md
  // #springs-in-the-gui): the spring open for editing and why its last edit
  // was refused; and a torsion spring asked for on a mate's row: the mate it
  // was refused on and why, said under that row, and `reveal` to open the
  // section on the one just made.
  struct SpringsPanel {
    uint64_t open = 0;
    std::string refusal;
    uint64_t torsionMate = 0;
    std::string torsionWhy;
    bool reveal = false;
  } springsPanel;
  // Why the Motion window's last hold edit was refused, shown under its holds
  // (docs/assemblies/README.md#holding-a-second-mate).
  std::string motionHoldRefusal;
  // The Motion window's last Nearest approach (MotionActions.h), and the
  // study it was asked for. Shown only while it is current
  // (ShownMotionClearance).
  std::shared_ptr<const MotionClearanceOutcome> motionClearanceLast;
  uint64_t motionClearanceStudy = 0;
  // The Edit Mate window's last Find range (MotionActions.h,
  // docs/assemblies/README.md#finding-a-mates-range), and why its Start or
  // its Set as limits was refused. Shown only while it is current
  // (ShownMateRange).
  std::shared_ptr<const MateRangeOutcome> mateRangeLast;
  std::string mateRangeRefusal;
  // What the window's Nearest approach asks (motion_clearance's of,
  // against, within_mm, limit and mode). 0 is the derived default: every
  // moving part, every visible part, a tenth of the assembly's size
  // (ui::MotionNearestWithinMm). An occurrence that is gone reads as 0.
  struct MotionNearestAsk {
    uint64_t of = 0;
    uint64_t against = 0;
    double withinMm = 0.0;
    int limit = 5;
    bool exact = false;
  } motionNearest;
  std::shared_ptr<collide::ExactContactCache> motionContacts;
  // The deep copies of the live shapes a motion job's worker reads, kept by
  // live shape so the next run reads the same ones (MotionActions.cpp,
  // docs/assemblies/README.md#background-motion-copies-share-no-shape).
  // Main thread only; let go when a project closes.
  std::shared_ptr<MotionShapeCopies> motionShapeCopies;
  // The ACTIVE assembly's results by study id, and the revisions they ran at;
  // stashed on its PartSlot while another tab is active.
  std::map<uint64_t, motion::Result> motionResults;
  std::map<uint64_t, std::string> motionResultRevisions;
  // The session's recent motion results by INPUT HASH
  // (docs/simulation/README.md#studies-as-jobs): a run whose inputs hash to
  // one of these is answered from it, whichever study or tab asked.
  inputhash::Store<motion::Result> motionResultsByInput{32};
  // Playback of a stored result
  // (docs/ui/panels.md#assembly-tab-the-model-panel): display-only, read by
  // DisplayMatrix and the renderer sync. 0 = not showing one.
  uint64_t motionPlaybackStudy = 0;
  bool motionPlaying = false;     // advancing; false = paused on a frame
  double motionPlaybackPos = 0.0; // in samples, 0 .. n-1 (fractional)
  double motionPlaybackLastTick = 0.0;
  // Poses shown in place of the stored result's: a video export's own run,
  // made when the study has no fresh result to play
  // (docs/assemblies/README.md#motion-video). Read the way the stored
  // result is — the same interpolation — and never a reason to stop.
  std::shared_ptr<const motion::Result> motionPlaybackPinned;
  // A DISPLAY POSE (ui/DisplayPose.h, docs/assemblies/README.md#display-poses):
  // every leaf drawn where a pose solved on copies put it, the document
  // untouched. Null when none is shown.
  std::shared_ptr<const DisplayPose> displayPose;
  // Its routes as drawn, and the solver of their runs at the pose
  // (docs/assemblies/README.md#routes-at-a-display-pose). Null until a pose
  // moves a route.
  std::shared_ptr<DisplayPoseRoutes> displayPoseRoutes;
  // The last video export's outcome (export_motion_video,
  // docs/assemblies/README.md#motion-video): what motion_video_status and the
  // panel report once the job is gone. Null until one has finished.
  std::shared_ptr<const MotionVideoResult> motionVideoLast;
  // An assembly sequence played or filmed
  // (docs/assemblies/README.md#playing-and-filming-a-sequence): its resolved
  // timeline and where playback stands in it -- display-only, read by
  // DisplayMatrix and the renderer sync as motion playback is. Null until
  // one is asked for.
  std::shared_ptr<SequenceShow> sequenceShow;

  // GUI tests: the answer the NEXT save dialog gives, without opening one. A
  // native dialog goes through the desktop portal, which draws on the user's
  // real screen even under Xvfb; this is how a test clicks a button that
  // saves. Consumed by the dialog it answers.
  // "" is the dialog cancelled (Save As only).
  std::optional<std::string> saveDialogAnswer;

  // The action held while "Save / Discard / Cancel" is asked, and how the
  // last save a person started ended (ui/UnsavedPrompt.h).
  UnsavedPrompt unsaved;
  LastSave lastSave;
  // Why the last save a person started failed, for the "Not saved" message
  // (ui/FileDialogs.cpp) until it is closed or a save succeeds. Empty while
  // the prompt above is the one waiting on the save: it says why itself.
  std::string saveError;
  // Discard was chosen for the project at this path ("" = never saved): its
  // autosaves are deleted, and once more when the project taking its place
  // lands, since autosave may have written between (ui::DiscardWork).
  std::optional<std::string> discardedWork;
  // Bumped when that project stays open after all (the open failed), so the
  // autosaver writes its unsaved work again (AutosaveProject).
  uint64_t autosaveEpoch = 0;

  // UI state
  // The tolerance editor in the Measure tool window
  // (docs/tolerances/README.md#gui). The class is assembled from two pickers
  // rather than typed, so what is offered IS what fits::Limits accepts — except
  // the handful of letter/grade pairs the standard leaves undefined, which
  // refuse in the window rather than being hidden from the list.
  //
  // `toleranceLetter` starts EMPTY on purpose: there is no honest default
  // class for a face nobody has said is a bore or a shaft, so the editor
  // refuses by name until one is chosen (U10's RefusesUntilPicked, applied to
  // something that is not a feature).
  char toleranceLetter[8] = "";
  int toleranceGrade = 7;
  double toleranceLower = 0.0;
  double toleranceUpper = 0.0;
  // Their expression texts, "" for a number: what a limit typed as an
  // expression stays bound to once set.
  std::string toleranceLowerExpr, toleranceUpperExpr;
  std::string toleranceMsg; // the refusal or confirmation, shown in-window
  // The geometric half of the same editor
  // (docs/tolerances/README.md#geometric-tolerances): a datum feature's
  // letter, and a frame's symbol, zone (not seeded: a zone nobody chose is
  // the plausible-and-wrong default), Ø, modifier and up to three datums
  // ("" = none), primary first.
  char gdtLetter[2] = "A";
  int gdtSymbol = 1; // GeoSymbol, as an int
  double gdtZone = 0.0;
  bool gdtDiameter = false;
  int gdtModifier = 0; // MaterialModifier, as an int
  std::string gdtDatums[3];
  std::string gdtMsg;

  Selection selection; // U1: the one selection set (see SelectionItem)
  // U1b: transient pick-pipeline state (SelectionPipeline.cpp). The hover
  // fields cache render-side handles for this frame's preview; the click
  // fields drive same-spot disambiguation cycling.
  struct PickState {
    bool edgeHover =
        false; // hovered edge preview (faces hover via FaceSelector)
    uint32_t edgeHoverMesh = 0;
    uint32_t edgeHoverIndex = 0;
    // U2: hovered sketch region while a Profiles slot is armed — the outer
    // loop's entity ids (empty = none).
    std::vector<uint32_t> regionHoverIds;
    // The face a click would take, as a stable reference (G3): the renderer's
    // own hover is a mesh/index pair, which cannot say WHICH face of the
    // model it is, and a preview of "the region that would be cleared" has to
    // ask the B-Rep.
    ElementRef hoverFace;
    // The job-tab sketch curve a click would take while an engraving pick is
    // armed ({sketch id, "g<entity id>"}), and the job part it lies on.
    ElementRef hoverCurve;
    uint64_t hoverCurvePart = 0;
    // The cursor is on a SECTION CAP: the cut face, which is not a B-Rep
    // face and so is never the hovered face. Where on it, and the cut
    // plane's normal pointing out of the kept material (toward the viewer):
    // what "look straight at this" (N) needs there.
    bool hoverCap = false;
    glm::vec3 hoverCapPoint{0.0f};
    glm::vec3 hoverCapNormal{0.0f};
    // Visible Frame triad currently under the cursor (part Feature or assembly
    // RefFrame), cleared each frame in ClearHoverPreviews.
    uint64_t hoverFrameId = 0;
    uint64_t hoverFrameOcc = 0;
    std::vector<uint64_t> hoverFrameInnerPath;
    glm::vec2 lastClickPos{-1e9f, -1e9f};
    int cycle = 0;
  };
  PickState pick;
  // The occurrence the Model panel's list last scrolled to. A part picked in
  // the VIEWPORT is highlighted in a row that may be off the end of a long
  // list, so the panel brings it into view — ONCE per change of selection,
  // or it would drag the list back every frame the part stayed selected.
  uint64_t occurrenceScrolledTo = 0;
  // A right click on an occurrence in the viewport asks for its menu: the
  // pick pipeline sets these, DrawViewportOccurrenceMenu opens the popup.
  struct OccurrenceMenuRequest {
    uint64_t occurrenceId = 0;
    bool open = false;  // opens on the next draw, then clears
    SelectionItem item; // what was under the pointer, with its click
  };
  OccurrenceMenuRequest occurrenceMenu;
  // The same on a part tab, for a face, an edge or a body
  // (ui::DrawViewportElementMenu).
  struct ElementMenuRequest {
    bool open = false;
    SelectionItem item;
  };
  ElementMenuRequest elementMenu;
  std::string askWhy; // why the open menu's Ask about this is greyed; "" = not
  MateToolState mateTool;
  GizmoDrag gizmoDrag;

  // Every draggable arrow/arc in the viewport this frame, from all three
  // owners (docs/ui/viewport-handles.md). Rebuilt each frame by the overlay
  // pass, then used for BOTH hover and click hit-testing — one list, so what
  // highlights is exactly what a click would grab.
  std::vector<ViewportHandle> viewportHandles;
  uint64_t hoveredHandle = 0; // 0 = nothing under the cursor
  HandleDrag handleDrag;
  // Feature being previewed (in the document + rendered, but NOT on the undo
  // stack until accepted). 0 = none. See PreviewFeature.
  uint64_t pendingFeatureId = 0;
  // A feature previewed WITH the pending one and resolved with it: removed
  // together on cancel, committed together as one undo step on accept. A
  // primitive's sketch, the Extrude or Revolve of which is the pending
  // feature. 0 = none.
  uint64_t pendingCompanionId = 0;
  // The Hole pattern tool's "From another part" choice
  // (docs/modeling/holes-and-threads.md#in-the-gui): the pattern of another
  // part (or, in context, of a neighbour occurrence) the next anchor pick
  // copies. `patternId` 0 = the tool draws its own layout.
  struct PatternCopyChoice {
    uint64_t slotId = 0;
    uint64_t patternId = 0;
    uint64_t occurrenceId = 0;
  } patternCopy;
  // The size a scan under the model gave the pending tool's first pick
  // (a Fillet's or Chamfer's from BlendFromScan, a Thread's from
  // ThreadFromScan), so its window can say where the number came from while
  // it is still that number. `featureId` 0 = none.
  struct ScanSeed {
    uint64_t featureId = 0;
    double size = 0.0;       // a blend's radius or distance, mm
    std::string designation; // a thread's
    double pitch = 0.0;      // a thread's, mm
    bool rightHanded = true; // a thread's
  };
  ScanSeed scanSeed;

  // The Box / Cylinder / Sphere tool (docs/ui/tool-sessions.md#primitives,
  // ui/PrimitiveTool.h). Armed through the plane pick
  // (SketchPurpose::Primitive, `kind` says which); once a face or plane is
  // picked, the expanded sketch + solid are the pending preview and `spec`
  // is what the tool window edits. Live while solidId == pendingFeatureId.
  struct PrimitiveSession {
    primitive::Kind kind = primitive::Kind::Box;
    uint64_t sketchId = 0;
    uint64_t solidId = 0;
    primitive::Spec spec;
    primitive::Placement placement;
    std::string error; // a dimension that does not evaluate, in the window
    // Dragging the ghost in the reference's frame: the plane point under
    // the cursor at grab, and the offset it had then (Esc restores it).
    bool dragging = false;
    glm::dvec2 grabUV{0.0};
    glm::dvec2 startOffset{0.0};
    // What the drag snapped to on each axis ("" = free), for the cue.
    std::string snapU, snapV;
  };
  PrimitiveSession primitive;

  // The Insert template tool (docs/modeling/templates.md#in-the-gui, ui/
  // TemplateActions.h). Armed through the plane pick
  // (SketchPurpose::Template); a picked face or plane opens a preview of an
  // instance of `last` standing on it, which the tool window edits.
  struct TemplateTool {
    std::string last;    // the template the tool places
    nlohmann::json on;   // what the preview stands on
    std::string refusal; // why the tool would not start (an empty library)
  };
  TemplateTool templateTool;

  // Save as template (docs/modeling/templates.md#saving-one): the window
  // that turns the selected features into a template, offering the literals
  // they carry as parameters (the variables they read are parameters
  // already).
  struct SaveTemplateSession {
    bool open = false;
    std::vector<uint64_t> featureIds;
    std::string name;
    struct Row {
      tmpl::Candidate candidate;
      bool use = false;
      std::string param;
    };
    std::vector<Row> rows;
    std::vector<std::string> variables;  // become parameters of their name
    std::vector<std::string> references; // what it stands on
    bool replace = false;
    std::string error;   // the last refusal, in the window
    std::string message; // the last save, in the window
  };
  SaveTemplateSession saveTemplate;
  // Committed feature open in the Tool-window editor session (U7e: editing
  // is explicit — double-click / context-menu Edit — now that the always-on
  // Properties panel is gone). 0 = none. Transient; edits commit as usual.
  uint64_t editFeatureId = 0;
  // What the held navigation drag does this frame (None when nothing is
  // held, or when the keys held now make a gesture nothing is bound to).
  ViewportDrag viewportDrag = ViewportDrag::None;
  // A button that navigates (Preferences > Navigation) went down over the
  // viewport and is still held. Separate from viewportDrag: a drag whose
  // keys bind nothing still owns its button until release.
  bool viewportNavHeld = false;
  // True when the drag was started with Alt+left (trackpad-friendly) rather
  // than the middle/right button; the drag then owns the left button, so the
  // click must not leak into picking.
  bool viewportDragLeft = false;
  // Which ImGuiMouseButton started the current viewport nav drag (so release
  // is detected on the same button). Meaningful only while viewportNavHeld.
  // 0 = Left (Alt+left), 1 = Right, 2 = Middle.
  int viewportDragButton = 2;
  // The world point the held orbit drag turns about, chosen when it began
  // (Preferences > Navigation > Rotation centre, docs/ui/README.md#viewport)
  // and drawn as a marker while it is set. nullopt whenever no orbit drag is
  // held, so nothing of it reaches a capture.
  std::optional<glm::vec3> orbitCentre;
  bool showPlanes = true; // visible by default; auto-hidden once bodies exist
  // Reference parts and their Frames in assembly viewports (default on).
  // Stills suppress them temporarily via `suppressReferenceGeometry`.
  bool showReferenceGeometry = true;
  bool suppressReferenceGeometry = false;
  // The grid on the plane of the sketch being edited (View > Show Sketch Grid).
  bool showSketchGrid = true;
  // The menu bar's top-level names, rebuilt every frame as it draws. The
  // ImGui test engine cannot enumerate menu-bar buttons (they live in an
  // internal child it does not gather), so this is what `menu_items` with no
  // path reports — recorded by the code that draws them, never guessed.
  std::vector<std::string> menuBarTop;

  // Rect where the floating tool window last drew (zero if it never has), in
  // the main viewport's space, as `viewportPos` is. The fit keeps the model
  // clear of it while a session is open — fitting used to park geometry
  // underneath the very window that asked you to click it (U10). Whether a
  // session IS open is asked of the session state, not of this rect: the
  // remote fit runs before the UI draws, so the rect is always a frame
  // behind, and a just-closed window would otherwise keep pushing the model
  // aside (docs/ui/README.md#viewport).
  glm::vec4 toolWindowRect{0.0f}; // min.x, min.y, max.x, max.y

  // Everything ELSE that draws over the 3D viewport and that a fit keeps the
  // model out from under: the view cube, the floating windows (CAM generate,
  // the transport, Save as template, the BOM), the in-context
  // banner, the controls cheat sheet. Each overlay records its rect into
  // `viewportObstaclesNext` once Begin has placed it; DrawUI publishes that
  // list as `viewportObstacles` at the start of the next frame, so a fit
  // always reads one COMPLETE frame's set, a frame old like toolWindowRect.
  // Main-viewport space; min.x, min.y, max.x, max.y.
  std::vector<glm::vec4> viewportObstacles;
  std::vector<glm::vec4> viewportObstaclesNext;

  // Help > Keyboard Shortcuts (Ctrl+/). In AppState rather than a static in
  // the draw function so the between-test reset can close it — a stray
  // floating window swallows the viewport clicks of every later GUI test.
  bool showShortcuts = false;
  // Help > About Loböle. A flag rather than a bare ImGui popup id for the
  // same reason as showShortcuts, plus one specific to popups: OpenPopup()
  // called INSIDE a BeginMenu scope registers the id against the menu's
  // window, and the matching BeginPopupModal() outside it never finds it —
  // which is why About did nothing at all until 2026-08-19.
  bool showAbout = false;
  // What the renderer picked, for Help > About and bug reports. Filled in by
  // app/GpuOwners.cpp after every build, the start's and each rebuild's; empty
  // in headless builds, which have no renderer to report.
  std::string gpuName;
  std::string gpuApiVersion;
  // Key-light shadow map (S1) — View > Shadows; session state only (no file
  // format / golden impact).
  bool showShadows = true;
  // Preferences > Lock lights to model (Settings::lockLightsToModel): the
  // light rig stays fixed in the world instead of following the camera
  // (core/LightRig.h). Applied from the settings by ApplySettings.
  bool lightsLockedToModel = false;
  // SSAO (S2) — View > Ambient Occlusion; session state only, like shadows.
  bool showAmbientOcclusion = true;
  // S3 quality settings (View > Render Quality, set_render_options RPC).
  // The main loop applies changes: target recreation behind wait-idle +
  // descriptor rebind.
  bool ssaoFullRes = false; // full-res AO target instead of half-res
  int shadowMapSize = 2048; // key-light shadow map texels (1024 | 2048)
  // Section views (I3, tool round): up to kMaxClipPlanes cuts at once, which
  // INTERSECT — a fragment survives only where every enabled section keeps
  // it, so two sections give a quarter cut.
  //
  // View state, not model state: not saved with the project (neither is the
  // camera), applies to whatever the active tab shows, and references no
  // geometry so nothing can dangle. Owned here rather than in the tool's draw
  // function so that an agent's set_section and the tool window are the same
  // thing — the menu this replaces kept its plane and offset in function
  // statics, and the two silently disagreed.
  struct SectionView {
    uint64_t id = 0;   // stable while the app runs; row identity for tests
    int basePlane = 0; // 0 = XY (cut along Z), 1 = XZ, 2 = YZ
    // The cut's SOURCE plane (P2). 0 = the base plane above; otherwise a
    // datum plane feature in the active part, resolved live — move the datum
    // and the cut follows it, which is the reason to reference one at all.
    uint64_t planeId = 0;
    // A planar face of a body, as a stable element reference (P2). Wins over
    // planeId when set. Also resolved live, so an edit that moves the face
    // moves the cut.
    ElementRef face;
    float offset = 0.0f; // signed distance along the source normal
    // Tilt, in degrees, about the source plane's own u and v axes. The plane
    // pivots about its offset point, so tilting does not also translate the
    // cut off the model.
    float tiltU = 0.0f;
    float tiltV = 0.0f;
    bool reverse = false; // keep the other side of the cut
    bool visible = true;  // unchecked = the row stays, the cut stops
  };
  std::vector<SectionView> sections;
  uint64_t nextSectionId = 1;
  // Slice at the sketch plane while editing a sketch (Inventor's F7 "Slice
  // Graphics", Fusion's Sketch Palette checkbox): everything between you and
  // the sketch is cut away, which is the only thing that helps when the
  // sketch is INSIDE existing material and so has no consuming feature to
  // roll back past. Session state, sticky across sketches on purpose — it is
  // a way of looking, not a property of any one sketch, so it never reaches
  // the file and costs no format version.
  bool sketchSlice = false;
  // The Section tool window is open. The sections outlive it: closing the
  // tool does not undo the cut you set up.
  bool sectionToolOpen = false;
  // The Section tool's "To sketch" (ui/SectionToSketch.h): the fit it draws
  // the active cut with, and why the last press drew nothing.
  sketch::SectionFit sectionSketchFit = sketch::SectionFit::Arcs;
  std::string sectionSketchMsg;
  // The pieces fit's detail, for "To sketch" in pieces and for Trace.
  double sectionSketchDetail = 0.5;
  // The Align tool (docs/interchange/README.md#placing-an-import): an
  // Import's placement from a floor, three points, its principal axes or a
  // known distance. The preview writes the placement onto the feature with
  // no undo entry; Accept is one ModifyFeatureCommand from `original`, and
  // closing without it puts `original` back (ui/AlignTool.h).
  struct AlignTool {
    bool open = false;
    // The document it was opened on: ids are per document, so another
    // tab's feature of the same id is never the one it put back.
    const Document* document = nullptr;
    uint64_t featureId = 0; // the Import
    int mode = 0;           // importalign::Mode
    // Picked points, where the bodies stand at `original`.
    std::vector<glm::dvec3> points;
    double distanceMm = 0.0; // scale: the true distance
    bool ownTolerance = false;
    double toleranceMm = 0.0;
    importplace::Placement original;
    // The texts that bound it there, put back on a cancel: the preview
    // writes the placement whole, unbound.
    Vec3Exprs originalTranslateExpr, originalRotateExpr;
    std::string originalScaleExpr;
    // What the preview wrote onto the feature; set while it shows.
    std::optional<importplace::Placement> preview;
    std::string error;   // why the last alignment failed
    std::string summary; // what it fitted, one line
    // Best fit: the feature whose body the import goes onto, and the fit
    // running on an `align` job (ui/AlignTool.cpp), landed by its finish.
    uint64_t ontoId = 0;
    // Best fit's Pairs, optional: three points on the import (where it
    // stands at `original`) and where each goes on the body; all three
    // name the one start (`pairs_mm`).
    std::array<std::optional<glm::dvec3>, 3> pairScan, pairBody;
    uint64_t jobId = 0;
    std::shared_ptr<struct AlignToolRun> run;
  } alignTool;
  // The Fit tool (ui/FitTool.h): a primitive fitted to a body's triangles
  // from a picked point, kept as a datum from_fit.
  struct FitTool {
    bool open = false;
    const Document* document = nullptr; // ids are per document
    int kind = 0;                       // 0 auto, then mesh::Kind + 1
    uint64_t bodyFeatureId = 0;         // the feature whose body was picked
    std::optional<glm::dvec3> point;
    bool ownTolerance = false;
    double toleranceMm = 0.0;
    int fittedKind = -1; // mesh::Kind of the last fit, -1 none
    std::string error;   // why the last fit failed, or why no datum keeps it
    std::string summary; // what it fitted
    std::string warning; // what the fit warns of (a partial arc)
    // The clip and the hints (docs/modeling/README.md#hints), folded away:
    // clip_sigma 1, 2, 3 or 0 for every point; side 0 either, 1 inside,
    // 2 outside; a radius range seeded from the fit when switched on.
    int clipSigma = 3;
    int side = 0;
    bool radiusOn = false;
    double radiusMin = 0.0, radiusMax = 0.0;
    double fittedRadius = 0.0; // the last fit's, 0 when it has none
  } fitTool;
  // The deviation map (ui/ScanCompareTool.h,
  // docs/inspect/README.md#the-map): what a compare answered, drawn on the
  // scan by the field renderer while it matches the document it was made
  // on. Display only: never saved; any edit drops it.
  struct ScanDeviation {
    std::shared_ptr<const scancompare::Input> input;
    std::shared_ptr<const scancompare::Outcome> outcome;
    const Document* document = nullptr;
    uint64_t documentVersion = 0;
    double rangeMm = 0.0; // the bar's half span; 0 derives it
    uint64_t serial = 0;  // bumps on every change: the overlay's key
  } scanDeviation;
  // The Compare to scan tool (ui/ScanCompareTool.h): the pair, the
  // tolerance, and the comparison running on a `deviation` job.
  struct ScanCompareTool {
    bool open = false;
    const Document* document = nullptr; // ids are per document
    uint64_t documentVersion = 0;       // where the running compare began
    uint64_t scanId = 0, bodyId = 0;
    bool ownTolerance = false;
    double toleranceMm = 0.0;
    uint64_t jobId = 0;
    std::shared_ptr<struct ScanCompareRun> run;
    std::string error;
    int selected = -1; // the hotspot row the camera was framed on
  } scanCompareTool;
  // Which row owns the viewport drag arrow (0 = the first section).
  uint64_t sectionActiveId = 0;
  // Section cap fills (I3 v2, C4): the planes at the last cap rebuild. A cap
  // rebuild is triggered when the planes change and no widget is being
  // dragged (so caps settle on release while the shader clip previews live).
  ClipPlaneArray syncedSectionPlanes = NoClipPlanes();
  bool syncedShowReferenceGeometry = true;
  // The caps themselves (their instances, and where each leaf's were cut) are
  // in AppState::GpuProjection.
  // Topology shape-guide ghost (TO4): a translucent render of a topology
  // study's optimized iso-surface, shown in the normal modeling workspace so
  // the user can re-model against it. `topoGhostStudyId` selects the study
  // (0 = off); its instance is GpuProjection::topoGhostInstance (rebuilt on
  // resync, like the section caps). A job tab's fixtures are drawn the same
  // way (GpuProjection::fixtureInstances).
  uint64_t topoGhostStudyId = 0;
  // Geometry-delta overlay (compare_geometry's `materialize`, and F11's
  // "Compare shape"): the two boolean-diff solids drawn over the part, so
  // ONE look answers "where did it change?" instead of eyeballing a number
  // or two screenshots. Red = in the reference and not here, green = here
  // and beyond the reference — the same sense as the missing/extra volumes.
  //
  // Transient by construction: never saved, never picked, not in
  // documentMeshes, and dropped as soon as it stops being TRUE — when the
  // active document changes (`deltaOwner`) or when the part is edited out
  // from under it (`deltaVersion`). A diff belongs to the exact shape it was
  // measured on; one that outlives it is a picture of something else.
  // Version() restarts at 0 on document replacement, hence both keys.
  CADShape deltaMissingShape, deltaExtraShape;
  const Document* deltaOwner = nullptr;
  uint64_t deltaVersion = 0;
  // (its two instances: GpuProjection::deltaMissingInstance/ExtraInstance)
  std::string deltaSummary; // what the comparison said, for the viewport hint
  // The units the ACTIVE document is read in (core/Units.h). An assembly tab
  // has no `document` at all — and the BOM, which is where masses are shown,
  // is drawn on exactly that tab — so the assembly's own system wins there.
  units::System ActiveUnits() const {
    if (assembly)
      return assembly->Units();
    return document ? document->Units() : units::System{};
  }

  bool HasGeometryDelta() const {
    return deltaMissingShape.IsValid() || deltaExtraShape.IsValid();
  }
  bool showElementNames = false; // debug: element name of the hovered face
  // Viewport-controls cheat sheet overlay (View > Viewport Controls) — U4
  // moved it out of the Properties panel, where it permanently ate space.
  bool showControlsHelp = false;
  // User font scale (View > Font Size, U5), multiplied onto the monitor
  // content scale. Setting fontRebuildRequested makes the main loop re-apply
  // the theme + rebuild the font atlas between frames (the U4 DPI path).
  float uiFontScale = 1.0f;
  bool fontRebuildRequested = false;
  bool paletteOpen = false; // Ctrl+K command palette (U6)
  // A popup a keyboard binding asked for, opened by the toolbar that owns it.
  // ImGui::OpenPopup builds its id from the ID stack of the CALLING window,
  // and the key dispatcher runs outside every window — calling it there opens
  // a popup no BeginPopup will ever match. The command records the name; the
  // owning toolbar takes it on its next frame (ui::TakePopupRequest).
  std::string popupRequest;
  // Hidden part bodies by creating-feature id (transient UI state, like the
  // camera): hidden bodies are skipped at render sync — unpickable and
  // outline-free, the assembly occurrence recipe. Cleared on tab switch.
  std::set<uint64_t> hiddenBodies;
  // Sketch-entity clipboard (Ctrl+C/V in sketch mode). Plain geometry by
  // value — pastes are unlinked copies with fresh ids; it survives tab
  // switches, so pasting into another part's sketch works.
  std::vector<sketch::Entity> sketchClipboard;
  // Where the clipboard came from (paste-LINKED needs it): the source
  // sketch's feature id and the copied entity ids, in clipboard order.
  uint64_t sketchClipboardSourceSketch = 0;
  // ...and the part it is in (its slot id). Feature ids are per-part
  // counters, so a sketch id alone named this part's own sketch of that id
  // when pasted into another part.
  uint64_t sketchClipboardSourcePart = 0;
  std::vector<uint32_t> sketchClipboardIds;

  // 2D sheet viewport (workstream 13): a drawing tab pans/zooms an
  // orthographic sheet, never the orbit camera (there is no 2D camera today —
  // sketch mode aligns the perspective camera to a plane; a sheet wants none
  // of that). `offset` is the sheet-mm point drawn at the viewport center;
  // `scale` is pixels-per-mm (scroll-to-cursor zoom, middle-drag pan). Zeroed
  // scale means "fit on first paint".
  struct Sheet2DView {
    glm::dvec2 offset{0.0};
    double scale = 0.0;
    bool panning = false; // a navigating button is held (HandleSheetInput)
    int panButton = 2;    // which ImGuiMouseButton, while `panning`
  } sheetView;

  // Projected view geometry for the active drawing tab, keyed by DrawingView
  // id (workstream 13, D2). Derived and transient — assembled from each
  // view's projection (drawingProjections) when one lands or the sheet
  // moves it; stashed per slot on a tab switch.
  std::map<uint64_t, drawing::SheetView> drawingRenders;
  // The drawing document's version those renders were built at, so
  // an update can skip views that cannot have gone stale — HLR is
  // half a second per view, and export re-projected everything every time
  // (U11 scale round). Stashed with the renders, per tab.
  uint64_t drawingRendersVersion = 0;

  // The active drawing tab's projections (stashed per slot with the
  // renders).
  DrawingProjectionState drawingProjections;

  // Session-local, bounded geometry cache, shared across drawing tabs. A
  // `drawing` job takes it, and the cut cache, for its life and gives them
  // back in its last `finish`
  // (docs/drawings/README.md#projection-off-the-frame), so the main thread
  // never touches them while a worker does.
  drawing::ProjectionCache drawingProjectionCache;
  drawing::CutCache drawingCutCache;
  DrawingShapeMemo drawingShapes;
  // Whether the GUI's paths project on a `drawing` job (the app) or inline
  // (the GUI suite, whose cases read a view's curves right after the click
  // that asked for them; the camDeferPasses precedent). The RPC handlers and
  // UpdateDrawingRendersNow project inline, except update_drawing {async}
  // and a parked request's work ahead of its handler.
  bool drawingDeferProjection = true;
  // Bumped each time a `drawing` job is cancelled, so a parked request
  // waiting on one can tell it ended that way.
  uint64_t drawingJobCancellations = 0;
  // The `drawing` run in flight (ui/DrawingJob.h), null when none: what its
  // jobs share, read by the panel's bar. The registry owns the threads.
  std::shared_ptr<DrawingRun> drawingRun;

  // A part evaluated in a configuration it does not have active, for the
  // drawing views that name one (a sheet of the Flat blank while the model
  // tab shows the folded part). Keyed by (document id, configuration) and
  // rebuilt when the part's version moves; a copy regenerates, so this is
  // the difference between one rebuild per edit and one per repaint.
  struct ConfiguredSource {
    uint64_t sourceInstance = 0; // Document::InstanceId(): a version alone
    uint64_t sourceVersion = 0;  // is not an identity across projects
    // ...and a version alone is not freshness either: editing a
    // configuration the part does not have active moves no version.
    uint64_t configurationsRevision = 0;
    // ...nor are the symbols the copy holds: a variable only a study reads
    // moves neither (Document::SymbolsRevision). Refreshed in place, so the
    // copy keeps its identity and its render cache.
    uint64_t symbolsRevision = 0;
    std::unique_ptr<Document> doc;
  };
  std::map<std::pair<uint64_t, uint64_t>, ConfiguredSource> configuredSources;
  // A simulation's analysis parts: its subject regenerated without the
  // features suppressed for the analysis (fem::AnalysisPartCache), kept
  // across frames so a plan per frame regenerates once per edit.
  std::shared_ptr<fem::AnalysisPartCache> simAnalysisParts;

  // Dimension-placement tool (D4): armed from the panel with a kind, then the
  // user clicks projected edges/circles on the sheet to pick refs; the dim is
  // created once enough are picked. All refs must share one view.
  struct DimTool {
    bool active = false;
    DrawingDimKind kind = DrawingDimKind::Distance;
    uint64_t viewId = 0;       // the view the first pick fixed
    std::vector<ProjRef> refs; // picked so far
  } dimTool;
  // The Add view tool window on a drawing tab: source, configuration,
  // orientation and scale, opened by the toolbar's Add view. It was a form
  // inline in the docked panel AND a thinner popup on the toolbar (four of
  // the seven orientations, no configuration, no scale) -- two paths that
  // disagreed (docs/ui/panels.md#drawing-tab-the-drawing-panel).
  bool drawingAddViewOpen = false;

  // The annotation session on a drawing tab
  // (docs/drawings/guide.md#in-the-gui): a feature control frame or a datum
  // feature. The first click names what it is on -- a projected edge or circle
  // (a leader to it), or for a frame a dimension's value (stacked with it) --
  // and the symbol then stands at a spot clear of the sheet, where a drag moves
  // it. What the RPC refuses, the window says, with Accept disabled.
  struct DrawingNoteTool {
    enum class Kind { None, Fcf, Datum } kind = Kind::None;
    ProjRef ref;        // the leader's feature, when one was picked
    uint64_t dimId = 0; // the dimension a frame stands under
    bool targeted = false;
    glm::dvec2 pos{0.0};  // the symbol's position, sheet mm
    double featureMM = 0; // what the feature measures, model mm
    FeatureControlFrame fcf;
    bool toleranceTyped = false; // stop deriving it once the user typed one
    bool symbolChosen = false;   // ...and the symbol once the user chose one
    std::string letter;          // a datum's
    bool dragging = false;
    glm::dvec2 grab{0.0}; // cursor minus pos at the press
  } drawingNoteTool;

  // The detail-view session: press on a view for the circle's centre and
  // drag out its radius, then the detail stands clear of the other views at
  // a scale that enlarges it; a drag moves it, the window edits radius,
  // scale and letter.
  struct DetailTool {
    bool active = false;
    uint64_t parentViewId = 0; // 0 = nothing picked yet
    glm::dvec3 center{0.0};    // world mm, as DetailSpec holds it
    double radius = 0.0;       // model mm
    double scale = 0.0;
    bool scaleTyped = false;
    std::string label;
    glm::dvec2 position{0.0}; // where the detail's centre lands, sheet mm
    enum class Drag { None, Radius, Place } drag = Drag::None;
    glm::dvec2 grab{0.0};       // Place: cursor minus position at the press
    glm::dvec2 pressAt{0.0};    // Radius: the centre on the sheet
    bool radiusDragged = false; // the press moved: the radius is the drag's
    bool moved = false;         // the user placed it: stop re-deriving
    std::string refusal;        // the last Accept that did not take, and why
  } detailTool;

  // What the last drawing action did, when it is worth a sentence ("Laid
  // out 7 balloons, none crossing"), or why it did not: shown in the
  // drawing panel until the next action.
  std::string drawingMessage;
  bool drawingMessageIsError = false;

  // The fastener session (docs/parts/README.md#gui). One pick and one
  // choice: the rim says which hole and which way round, the standard says
  // what kind of screw, and the size and length derive from the geometry.
  //
  // It STAYS OPEN across placements and re-arms the rim pick, because holes
  // come in patterns and a flange of eight bolts should be eight clicks. That
  // differs from the mate session, which ends when both connectors are
  // filled — a deliberate difference, not an oversight.
  struct FastenerTool {
    bool open = false;
    // The picked rim. `element` unset means nothing is picked yet, which is
    // the state the tool opens in and the one that must refuse VISIBLY (U10).
    uint64_t rimOccurrence = 0;
    ElementRef rimElement;
    std::string standard = "iso4762";
    std::string nut; // "" = no nut
    bool washerUnderHead = false;
    bool washerUnderNut = false;
    // The last dry run: what Place would do, or why it cannot. Recomputed
    // when the pick or an option changes rather than per frame — it walks the
    // whole assembly along a ray.
    bool ok = false;
    std::string summary;
    std::string why;
    // The optional second pick: where the joint ENDS. Unset means "the axis
    // runs to the end of whatever is on it", which is the ordinary case and
    // stays one click.
    ElementRef farElement;
    uint64_t farOccurrence = 0;
    int placed = 0; // how many this session has put in, for the tally
    // How many of them JOINED two parts that nothing already held. Counted
    // apart from `placed` because the difference is the interesting number:
    // eight bolts through one flange make one joint, and a tally that said
    // "8" for both would be claiming eight constraints that do not exist.
    int joined = 0;
    // What Place would put where, from the last dry run. Drives the ghost.
    std::vector<PlannedPart> plan;
    // Fill the pattern (docs/assemblies/README.md#fasteners-in-a-pattern):
    // the hole picked stands on a HolePattern with a Hole on it, so the tool
    // offers every hole of it. `patternFeature` 0 = not offered. The dry run
    // of the whole pattern -- every hole's joint, or the first refusal --
    // and its plan, which the ghost then draws in every hole.
    uint64_t patternOccurrence = 0;
    std::vector<uint64_t> patternInner;
    uint64_t patternFeature = 0;
    std::string patternName;
    int patternHoles = 0;
    bool patternOk = false;
    std::string patternWhy;
    std::vector<PlannedPart> patternPlan;
    // "Through a point" mode (docs/plans/auto-attachment.md stage 3): pick a
    // face point to traverse and (when `drillMissing`) match-drill the stack.
    bool throughMode = false;
    uint64_t throughOccurrence = 0;
    std::vector<uint64_t> throughInner;
    glm::dvec3 throughPoint{0.0};
    bool hasThroughPoint = false;
    // The screw size for a `through` joint: derived from the stack when a
    // point is picked (sizeDerived) until a size button is pressed.
    std::string size;
    bool sizeDerived = true;
    bool drillMissing = true;
    std::string fit = "normal";
    std::vector<ThroughLayerResult> throughLayers;
  } fastenerTool;

  // The translucent preview of the joint about to be placed, and the key it
  // was built from, are GpuProjection::fastenerGhostInstances/Key.

  // The bearing session (docs/parts/README.md#bearings): pick a seat, choose
  // among the bearings its diameter takes, place. Same shape as the fastener
  // session above.
  struct BearingTool {
    bool open = false;
    uint64_t seatOccurrence = 0;
    ElementRef seatElement; // unset = nothing picked yet
    // The chosen designation; empty until the seat takes only one or a
    // candidate button says which.
    std::string designation;
    std::vector<std::string> candidates; // "6200 (10x30x9)", from the seat
    // Each candidate's designation, in the same order ("7200 B": one may
    // hold a space, so it is not read back off the label).
    std::vector<std::string> candidateDesignations;
    // The last dry run: what Place would do, or why it cannot.
    bool ok = false;
    std::string summary;
    std::string why;
    glm::dvec3 position{0.0};
    glm::dquat orientation{1.0, 0.0, 0.0, 0.0};
    int placed = 0;
  } bearingTool;
  // Its ghost: GpuProjection::bearingGhostInstance/Key.

  // The joint session (docs/assemblies/README.md#joints-and-attachment): a
  // kind, a face on each of two occurrences, Add. Same shape as the bearing
  // session above; `gapMm` is the two faces' distance once both are picked,
  // and Add is refused while it is over the joint's tolerance.
  struct JointTool {
    bool open = false;
    JointKind kind = JointKind::Weld;
    bool haveA = false, haveB = false;
    Connector a, b;
    std::optional<double> gapMm;
    std::string why; // why Add is refused, once both faces are picked
    int added = 0;
    // "Where they touch" (docs/assemblies/README.md#joints-and-attachment):
    // a part on each side, no face; the faces are found. `found` says which
    // pair Add joins; `alike` that several touch alike, which Join all
    // joins.
    bool touching = false;
    std::string found;
    bool alike = false;
    // Multi-selection for "Where they touch": each side holds occurrence
    // paths; `setPlan` holds the planned pairs, apart, alike and refusals.
    std::vector<Connector> setA, setB;
    bool perBody = false;
    bool addingToSet = false;
    std::shared_ptr<JointToolSetPlan> setPlan;
  } jointTool;

  // The Route command, the via handles, the routes panel's selection and the
  // live re-route while something is dragged (ui/RouteTool.h,
  // docs/assemblies/routing.md#in-the-gui). Behind a pointer so the session
  // can change without rebuilding everything that includes this header;
  // made on first use (RouteSessionOf).
  std::shared_ptr<RouteSession> routeSession;

  // The Fasten by pattern tool (ui/PatternMateActions.h,
  // docs/assemblies/README.md#pattern-mates): null while it has never been
  // opened, behind a pointer as the route session is.
  std::shared_ptr<PatternMateTool> patternMateTool;

  // The Opening command and its previews (ui/OpeningTool.h,
  // docs/assemblies/routing.md#openings-in-the-gui), behind a pointer as
  // the route session is.
  std::shared_ptr<OpeningSession> openingSession;

  // The assembly Cut command (ui/AssemblyCutTool.h,
  // docs/assemblies/README.md#assembly-cuts-in-the-gui), behind a pointer.
  std::shared_ptr<AssemblyCutSession> assemblyCutSession;

  // The Attach command (ui/AttachTool.h,
  // docs/assemblies/README.md#attaching-in-the-gui), behind a pointer.
  std::shared_ptr<AttachSession> attachSession;

  // The last "Check attachment" answer (docs/assemblies/README.md
  // #joints-and-attachment): each TOP-LEVEL occurrence holding a floating
  // leaf, with the lines saying why, for the panel's mark and tooltip.
  // Asked for, not run per frame: it measures geometry. Cleared when the
  // assembly it was taken on changes (`attachmentVersion`).
  std::map<uint64_t, std::vector<std::string>> floatingOccurrences;
  std::string attachmentSummary;
  bool attachmentChecked = false;
  uint64_t attachmentVersion = 0;

  // The last "Check fasteners" answer, as the panel shows it (F1 p6 phase 4).
  // Kept here rather than in a static local inside the draw function: a
  // static would be shared by every document the process opens, and it would
  // be unobservable to a test — which for a check whose whole job is to be
  // SEEN is the wrong pair of properties.
  std::vector<std::string> fastenerChecks;
  bool fastenerChecked = false;
  // The same on-demand shape for fits (docs/tolerances/README.md#gui): the walk
  // resolves geometry per mate, so it is asked for rather than run per frame.
  std::vector<std::string> fitChecks;
  std::string fitSummary;
  bool fitsChecked = false;
  uint64_t dimDrag = 0; // id of the dimension whose label is being dragged

  SketchEditState sketchEdit;
  SketchViewRollback sketchViewRollback;
  SketchDragSession sketchDrag;
  SlotPickState slotPick; // U3/U7: armed tool-session pick slot
  MeasureState measure;
  char measureVarName[64] = "";
  SimulationState simulation;
  // The active topology-optimization run (TO2), or null when none is running.
  // The payload of a running SIMP solve ("topo" in `backgroundJobs`), or
  // null. One study run at a time. The registry owns the thread; this is
  // what the panel's status reads while it runs (ui/TopoJob.h).
  std::shared_ptr<TopoJob> topoJob;

  // A running fetch/push/clone (F9 C2) is a "sync" entry in
  // `backgroundJobs` (ui/SyncJob.h) since A3 phase 2.
  // The payload of a background STEP import ("import" in `backgroundJobs`,
  // ui/ImportJob.h) and the message left by the last failed one. The modal
  // reads the payload; ImportRunning asks the registry.
  std::shared_ptr<ImportJob> importJob;
  std::string importError;
  // Heavy features building off the frame (`feature` jobs, ui/
  // FeatureBuildJob.h), one per part, by part slot id (0: the lone part of
  // a document with no tabs yet). What the poll last saw of the part:
  struct FeatureBuildTrack {
    uint64_t jobId = 0;      // the running build, 0 for none
    uint64_t serialSeen = 0; // Document::PendingSerial at the last poll
    // The edit a user cancel last rolled back (its undo stamp), so the RPC
    // that made it answers with the refusal (remote BuildWait).
    uint64_t revertedStamp = 0;
    // A landing that stopped at a feature an edit changed while it built
    // asks for a continuation: the job it starts answers the same edit
    // (`causedBy`, Command::CausedBuild) while the part's request is the
    // one the landing left (`atSerial`, Document::PendingSerial).
    uint64_t continuesCausedBy = 0;
    uint64_t continuesAtSerial = 0;
    // A save made while the part had unbuilt features left no baked
    // geometry; the landing that finishes the part writes it to `bakeDir`
    // while the part is still at `bakeVersion` (Document::Version), i.e.
    // nothing edited it since (docs/ui/long-operations.md#heavy-features).
    std::string bakeDir;
    uint64_t bakeVersion = 0;
  };
  std::map<uint64_t, FeatureBuildTrack> featureBuilds;
  // File > Import of a mesh past the triangle limit asks before it starts
  // (interchange::MeshTriangleLimit): the file, its count and what it is
  // expected to cost. Empty `path`: nothing is being asked. The modal's
  // Import anyway starts it with the override; Cancel clears it.
  struct ImportAsk {
    std::string path;
    uint64_t triangles = 0;
    double expectedSeconds = 0.0;
  } importAsk;
  // A project being opened off the frame ("open" in `backgroundJobs`,
  // ui/OpenJob.h), and the message left by the last one that failed, which
  // the modal shows until it is closed.
  std::shared_ptr<OpenJob> openJob;
  std::string openError;
  // File > Import Assembly from Project (ui/ProjectImportJob.h): the project
  // picked, what it holds, and the import running for it.
  struct ProjectImportWindow {
    std::string path; // empty: closed
    std::vector<std::string> assemblies;
    int chosen = 0;
    std::string prefix;
    std::string error; // the last try's, shown until the next
  } projectImport;
  std::shared_ptr<ProjectImportJob> projectImportJob;
  // Why the last undo or redo a person asked for was refused, shown until
  // it is closed.
  std::string undoRefusal;
  // How many parts the last open had to REBUILD because their baked geometry
  // could not be used, and why. Kept until the project is saved -- a save
  // re-bakes -- so the menu bar can say that saving makes the next open a
  // load. The RPC's open_project reports the same two.
  int openRebuiltParts = 0;
  std::string openRebuildReason;
  // What the last open kept going past
  // (docs/versioning/README.md#a-lossy-load): a file its index did not list, a
  // saved result that did not read -- and the project it came from. While any
  // drop is LOSSY (not derived data), a save back over `openDropsPath` is
  // refused unless the caller says to overwrite anyway; `lossySaveBlocked` then
  // owes the user the choice (DrawLossySaveModal). A save to any other path is
  // never blocked.
  readctx::LoadReport openDrops;
  std::string openDropsPath;
  bool lossySaveBlocked = false;
  // What the last one said, kept until the next one starts, so the panel has
  // something to show instead of the message flashing past.
  std::string syncMessage;
  bool syncFailed = false;
  // Cached so the panel does not spawn `git` every frame to draw a label.
  GitVault::Divergence divergence;
  std::vector<GitVault::Remote> remotes;
  double remotesStamp = -1.0;
  // The payload of a running static/modal solve ("study"), or null. One
  // study run at a time across topo and study (Start*Run's shared guard).
  std::shared_ptr<StudyJob> studyJob;
  // The payload of a running mesh_study ("mesh"), and what finished ones
  // found, by (part slot id, study id) — study_status answers from here.
  std::shared_ptr<MeshJob> meshJob;
  std::map<std::pair<uint64_t, uint64_t>, MeshReport> meshReports;
  uint64_t meshReportEpoch = 0;
  // Mass-properties center-of-gravity marker (C3): drawn as a small world-space
  // cross when the Properties panel's Mass properties section is open. The
  // panel computes the CoM and stamps it here; the overlay build reads it.
  bool showCog = false;
  glm::vec3 cogWorld{0.0f};

  // The 3D viewport = the central dock node (between the side panels), in
  // ImGui display coords. The renderers draw only here and picking maps
  // clicks through it, so the model centers on the visible area.
  glm::vec2 viewportPos{0.0f, 0.0f};
  glm::vec2 viewportSize{1280.0f, 720.0f};
  bool buildDefaultDockLayout = false;
  // One-shot launch check that re-docks panels a stale imgui.ini (saved
  // before the panel existed) left floating — see BeginDockspace.
  bool dockHomesEnforced = false;
  // One-shot launch check that narrows a side panel wide enough to crowd the
  // viewport out. ImGui gives a panel beside a CENTRAL node its absolute
  // width and lets the central node absorb every resize (imgui.cpp,
  // DockNodeTreeUpdatePosSize branch 3) — so a width that was a sane share
  // on one window is the same pixel count forever, whatever window opens
  // next. See BeginDockspace.
  bool sidePanelWidthChecked = false;
  bool runGuiTests = false;

  // The machine store (docs/cam/setup.md#machine-profiles):
  // ~/.config/lobole/machines/*.json, mirrored here by
  // ui::ReloadMachines. A setup embeds a COPY of one of these, named; the
  // panel compares the two by name every frame and says when they differ.
  std::vector<cam::Machine> machines;
  // Preferences > Machines: which one is being edited (-1 = none).
  int machineEditIndex = -1;
  // The print profile store (docs/tolerances/README.md#print-profiles):
  // ~/.config/lobole/print_profiles/*.json, mirrored here by
  // ui::ReloadPrintProfiles. A printed part embeds a COPY of one, named; the
  // Print process section compares the two every frame.
  std::vector<printfit::Profile> printProfiles;
  // Preferences > Print profiles: which one is being edited (-1 = none).
  int printProfileEditIndex = -1;
  // The Print process section's last store refusal ("Save as mine").
  std::string printProfileError;
  // The Print process section's last Check print (ui::RunPrintCheck): the
  // part and the version it was taken at, so the panel can say when the
  // part has changed since, and why it could not run.
  std::optional<PrintCheckRun> printCheck;
  const Document* printCheckDoc = nullptr;
  uint64_t printCheckVersion = 0;
  std::string printCheckError;
  // What the last File > Export said, as a viewport pill until
  // `exportNoteUntil` (ImGui time): "Exported part.stl — chords 0.01 mm".
  std::string exportNote;
  bool exportNoteFailed = false;
  double exportNoteUntil = 0.0;
  // What the last import decided that nobody asked for -- a part stood up
  // because its header names SolidWorks, a DXF read in inches, entities a
  // sketch import left out -- as a viewport pill. Set where the import runs
  // (which may have no ImGui context), so `importNoteUntil` < 0 means "not
  // shown yet": the first frame that draws it starts its clock.
  std::string importNote;
  bool importNoteWarn = false;
  double importNoteUntil = 0.0;
  // The CAM panel's setup step on a job with no setup yet (M3): which
  // machine, and whether the stock is a sheet you own or a wrap of the parts.
  struct CamNewSetup {
    std::string machine; // "" = not chosen yet
    bool fixedSheet = false;
    glm::dvec3 sheet{0.0, 0.0, 0.0}; // derived when the step is drawn
  };
  CamNewSetup camNewSetup;

  // CAM (docs/cam/README.md#invariants). Toolpaths are CACHED, not regenerated
  // per frame: the backplot overlay and the panel read the same vector the post
  // consumes, so the picture cannot disagree with the file.
  std::vector<cam::Toolpath> camToolpaths;
  uint64_t camActiveSetup = 0;
  // Adaptive clearing off the frame
  // (docs/ui/long-operations.md#cam-toolpath-passes). Results by content key,
  // so a re-open, an undo and a switch of tab all find what was already paid
  // for; the queue is what a deferred generate still owes, one pass per entry,
  // consumed one at a time by a "cam" BackgroundJob. `camDeferPasses` is the
  // panel's default and what a synchronous RPC turns off for the length of its
  // answer.
  cam::AdaptiveCache camAdaptiveCache;
  std::deque<cam::AdaptiveRequest> camAdaptiveQueue;
  uint64_t camAdaptiveInFlight = 0; // key of the pass now cutting, or 0
  // The other expensive step, deferred the same way and onto the same
  // worker (docs/ui/long-operations.md#cam-toolpath-passes). A whole OPERATION
  // per entry, not a Z level: a finishing pass has no interior seam.
  cam::SurfaceCache camSurfaceCache;
  std::deque<cam::SurfaceRequest> camSurfaceQueue;
  uint64_t camSurfaceInFlight = 0;
  // A profile's projected outlines, the third
  // (docs/cam/README.md#background-work): one section per depth pass, seconds
  // each on a curved part.
  cam::OutlineCache camOutlineCache;
  std::deque<cam::OutlineRequest> camOutlineQueue;
  uint64_t camOutlineInFlight = 0;
  // A Simulate press that refused, owed a modal saying why. Set by the
  // command, consumed by the frame -- a command cannot call OpenPopup (U12),
  // and the refusal used to go only into `camPlaybackRefusal`, printed in the
  // CAM panel below a screenful of verdict lines. From the toolbar button
  // that is a click that does nothing.
  bool camRefusalPopup = false;
  // Bumped by every verification request. A verify runs on a worker now, and
  // a result that lands after the toolpath moved on must be dropped rather
  // than shown -- the generation it was asked under says whether it has.
  uint64_t camVerifyGeneration = 0;
  bool camDeferPasses = true;
  // Progress for the row and the label: passes done / passes in this batch.
  // A batch is everything queued since the queue was last empty.
  size_t camPassBatchDone = 0;
  size_t camPassBatchTotal = 0;
  // Generate was pressed while passes were pending: verify once they land.
  bool camVerifyWhenSettled = false;
  // Every long-running operation the registry knows about
  // (ui/BackgroundJobs.h). Polled from PollBackgroundJobs and nowhere else.
  std::vector<std::unique_ptr<BackgroundJob>> backgroundJobs;
  // Job ids (BackgroundJob::id): the next to hand out, and the last jobs to
  // end, so a status asked by id just after the end still answers.
  uint64_t nextJobId = 1;
  std::deque<FinishedJob> finishedJobs;
  // The reports of async contact_report runs (`contact` jobs), by job id:
  // the last few, for contact_status to hand back once the job has ended.
  std::map<uint64_t, nlohmann::json> contactReports;
  // The RPC connection whose request is being handled (0: none — the GUI),
  // set by the remote pump around each dispatch; what a study job started
  // over RPC is owned by. `rpcCallerGone` answers whether that connection
  // has closed, for a synchronous run to stop on.
  uint64_t rpcConnection = 0;
  std::function<bool()> rpcCallerGone;
  // FEM results (static, modal, topology) by input hash, as above.
  inputhash::Store<fem::StudyRuntime> studyResultsByInput{8};
  bool camShowToolpath = true;
  double camSafeZEdit = 5.0;
  std::string camLastPost;
  // The Generate window's "Setup sheet" button: written on the next pump of
  // the frame (PumpSetupSheet), outside the window's drawing, because its
  // picture is a capture (docs/cam/setup.md#the-setup-sheet).
  bool camSheetPending = false;
  // The verb session (G2): a Tool window, NOT a mode — CAM does not take the
  // viewport over, and modes have a known exit-bug class here (U11).
  bool camToolOpen = false;
  // WHICH verb the window is for. The verbs are the job toolbar since
  // 2026-09-02 (one button each, like the part tools), and the window that
  // opens is that verb's: its prompt, its tool, what it made. None = the
  // plain session window (the job's operations and verdict, no verb armed).
  enum class CamVerb {
    None,
    TopFace,
    LayFaceUp,
    IndexFace,
    Pocket,
    Profile,
    Drill,
    Edge,
    Whole,
    Face,
    Surface,
    Walls,
    RotaryFinish, // docs/cam/gui.md#the-job-toolbar
    RotaryRough,
    SurfaceRough, // docs/cam/operations.md#rough-a-surface-and-rest-machining
    Rest,
    Engrave, // docs/cam/gui.md#engrave-from-the-viewport
  };
  CamVerb camVerb = CamVerb::None;
  // The operation the no-pick verbs (Whole, Face) just made, so the window
  // can re-derive it for a different tool without the user removing it and
  // pressing the verb again. 0 = none this session.
  uint64_t camVerbOp = 0;

  // Where the floating tool window was last anchored: the top-right corner of
  // the 3D viewport at the time. Kept so the window can FOLLOW the viewport —
  // anchoring once left it stranded over the model whenever the layout
  // changed (docs/cam/gui.md#verb-windows).
  glm::vec2 toolWindowAnchor{-1.0f, -1.0f};
  int toolWindowAnchorFrames = 0;
  int toolWindowLastFrame = -2; // the frame it last drew, to spot a reopen

  // A docked panel asked to come forward (focus_panel over the RPC). Focus
  // takes effect on the next frame, and a tab sharing a node with several
  // others needs the request repeated before it wins, so this is a countdown
  // the dock host re-applies rather than a one-shot call.
  std::string focusPanel;
  int focusPanelFrames = 0;
  // What the last verb refused to do, in words. Cleared by the next attempt.
  std::string camRefusal;
  // The operation the viewport is illustrating (G3): its removed volume, its
  // depth label. 0 = none, which is what closing the session leaves behind.
  uint64_t camGhostOp = 0;
  // The operation whose settings the CAM tool window is editing (a double-
  // click on its row, or Edit in its menu); 0 = none. Settings used to be an
  // "Advanced" tree inline in every row of the docked panel
  // (docs/ui/panels.md#cam-job-tab-the-cam-panel).
  uint64_t camEditOp = 0;
  // The setup tool (by number) whose fields the CAM tool window is editing,
  // the same way; 0 = none. The fields used to sit inline in every tool row
  // of the docked panel, with no way to delete a tool at all
  // (docs/ui/panels.md#cam-job-tab-the-cam-panel).
  int camEditTool = 0;
  // The fixture the tool window is editing
  // (docs/cam/setup.md#workholding-fixtures), 0 = none; like camEditTool, one
  // editor holds the window at a time.
  uint64_t camEditFixture = 0;
  // The setup whose settings the tool window is editing -- machine, how the
  // part is held, stock and safety, the rotary (a double-click on its row in
  // the CAM panel's tree); 0 = none. They were inline forms in the panel
  // (docs/ui/panels.md#cam-job-tab-the-cam-panel).
  uint64_t camEditSetup = 0;
  // The job part whose placement the tool window is editing (a double-click
  // on its Parts row), 0 = none.
  uint64_t camEditPart = 0;
  // Why a seated fixture could not solve, by fixture id: its face gone, the
  // stock gone. Filled by RefreshFixtureSeats, read by the row.
  std::map<uint64_t, std::string> camSeatRefusals;
  // Where the worst fixture hit of the last verdict was, setup space, for a
  // marker in the viewport and in Simulate. Drawn only while there IS a
  // verdict, so every place that drops the verdict drops the marker too.
  std::optional<glm::dvec3> camFixtureHit;
  // The Generate window is open: the run -- generate, verify, the verdict,
  // the output options and Save G-code -- as a floating tool, like Simulate,
  // instead of a block in the docked panel.
  bool camGenerateOpen = false;
  // The face region the ghost and the hover preview draw, cached. Both used
  // to section the picked face — through a copy of every body — on EVERY
  // FRAME the ghost was on or the cursor sat over a face, which is OCC work
  // inside the frame loop. The key is everything the answer depends on, so a
  // stale one is not expressible: a model edit bumps the version, and a
  // different pick changes the ref.
  struct CamRegionCache {
    uint64_t documentVersion = UINT64_MAX;
    uint64_t setupId = 0;
    double rotationA = 0.0;
    // The fixture frame too: laying a face up re-sections every body, so a
    // key that watched only the rotary axis served a region from the previous
    // orientation (S2).
    glm::dquat frame{1.0, 0.0, 0.0, 0.0};
    ElementRef ref;
    cam::FaceRegion region;
  };
  // What the last CAM action DID, when it did more than was asked — laid the
  // part flat to take a Z zero, re-derived depths after a re-clamp. Not a
  // refusal (those are camRefusal, in red): a consequence, stated, because the
  // alternative is a job that quietly changed under the user.
  std::string camNote;
  // Which cutter the next verb derives for. 0 = not chosen this session, so
  // the LAST TOOL USED — the one the setup's newest operation cuts with —
  // and the first tool only when nothing has been cut yet (ui::VerbTool).
  int camVerbTool = 0;
  // ...and which one finishes after it (R6). 0 = no finishing pass.
  int camVerbFinishTool = 0;
  CamRegionCache camGhostRegion;
  CamRegionCache camHoverRegion;
  bool camShowStock = true;
  // The last verification (G4), in the words the panel prints, plus the
  // points where the tool could not reach. Both cleared on any edit, because
  // a verdict about a previous toolpath is worse than no verdict.
  //
  // They, `camFixtureHit`, `camLastPost`, `camNote`, `camRefusal` and
  // `camPlaybackRefusal` are about `camResultOwner` -- one job tab's one
  // setup -- and ui::SyncCamResultOwner moves them aside when another job
  // or setup comes on screen, and puts that one's own back
  // (docs/cam/gui.md#whose-results-are-on-screen).
  std::vector<cam::VerdictLine> camVerdict;
  std::vector<glm::dvec3> camLeftover;
  CamResultOwner camResultOwner;
  // Whom `camToolpaths` were generated for, and the playback is playing: the
  // toolpaths are regenerated, and a playback ended, when that is not the
  // owner on screen.
  CamResultOwner camToolpathsFor;
  CamResultOwner camPlaybackOwner;
  // The verdict is a finished one (not "Verifying..." or "Not verified yet"),
  // and the ui::CamVerdictKey it was asked under. Only a finished verdict is
  // kept for a setup's return.
  bool camVerdictSettled = false;
  uint64_t camVerdictKey = 0;
  // The active job's OTHER setups' last runs, by setup id; stashed into its
  // PartSlot with the tab (StashActive/ActivateSlot).
  std::map<uint64_t, CamSetupResult> camSetupResults;

  // Cutting simulation (docs/cam/simulation.md). Playback is SESSION state:
  // nothing here serializes, and a document edit invalidates it rather than
  // re-cutting under the cursor.
  //
  // Ends through ONE path, ui::EndCamPlayback — it hides the bodies while it
  // runs, and a mode that hides things and has several exits is the U11 bug
  // class this codebase has already paid for once.
  bool camPlaybackOpen = false;
  bool camPlaying = false;
  // What the timeline was built from, kept so a re-post can be spotted.
  std::string camPlaybackGcode;
  cam::Timeline camTimeline;
  cam::StockSim camStockSim;
  // The same, for a program whose part TURNS: a radius field, carved by the
  // verifier's own walk (`WalkRotaryProgram`), with snapshots for scrubbing
  // back (docs/cam/rotary.md#the-rotary-picture). Exactly one of the two is
  // armed while a playback is open, chosen by `camTimeline.rotary`.
  cam::RotaryStockSim camRotarySim;
  cam::SimCursor camCursor;
  // Grid for the picture. Verification runs at 0.4 mm; a visual wants finer,
  // and the cost is quadratic, so it is a setting rather than a constant.
  double camSimRes = 0.25;
  // Multiplier on real feed rates. The cursor advances by DISTANCE, so this
  // is "mm of path per second of wall clock" scaled by the job's own feeds.
  float camPlaybackSpeed = 8.0f;
  double camPlaybackLastTick = 0.0;
  // The drawn stock's revision and age, and the cutter's instance, are in
  // GpuProjection (camStockDrawnRevision/At, camToolInstance).
  // Why playback will not start, in words, where the button is.
  std::string camPlaybackRefusal;
  // What the playback's stock starts from: the names of the job's earlier
  // setups whose cut it was seeded with (empty = the fresh stock), and the
  // earlier setups that could not be read, with why -- a playback that
  // started from the bar where a turning should have been says so
  // (docs/cam/simulation.md#leftover-another-setup-removes).
  std::vector<std::string> camPlaybackSeededFrom;
  std::vector<std::string> camPlaybackNotSeeded;

  // The terminal panel (docs/ui/terminal.md). Off by default via
  // settings.terminalPanel; the state is created the first time it draws, so
  // an app that never opens it never allocates a terminal.
  std::shared_ptr<TerminalState> terminal;
  // Over 0 while a remote client's ui_action drives the GUI, and for the few
  // frames after it in which its input can still take effect: nothing types
  // into the terminal then, or starts a session from a widget
  // (docs/ui/terminal.md#security). Set by RemoteServer alone.
  int remoteInputFrames = 0;
  // Set when that refused something, for the action to answer with.
  bool terminalRefusedRemote = false;
  // This window's remote port (0 = the app was started without --remote), and
  // a way to open one on demand — a Claude Code launched from the terminal is
  // useless if the app it is inside cannot be reached. Installed by main.cpp,
  // which owns the server.
  int remotePort = 0;
  std::function<int()> ensureRemotePort;
  // Render the scene N times back to back, measuring each, and report how
  // many ran. Installed by main.cpp in --headless ONLY, where there is no
  // swapchain to wait on and no window to be covered — the one place a PASS
  // can be timed for what it shades. Null elsewhere, and frame_stats says so
  // rather than pretending
  // (docs/rendering/frame-pacing.md#measuring-a-pass-offscreen).
  //
  // A burst is its own measurement window: it clears the samples first, so
  // what comes back describes THESE renders. And it saves nothing — the PNG
  // encode between captures is CPU work that leaves the GPU idle, which on a
  // laptop drops it to its lowest clock and measures the card at a fifteenth
  // of its speed.
  std::function<size_t(size_t)> renderBurst;

  // QUICK render (docs/rendering/still-render.md#quick-mode): the scene as the
  // viewport rasterizes it — materials, lights, shadow map, SSAO, outlines —
  // captured k x the requested size, without the overlays drawn on top of
  // the model. Installed by main.cpp in the windowed and --headless loops
  // (the headless one starts the renderer first). Synchronous, main
  // thread, a few hundred ms; averaging the frame down and writing the PNG is
  // DownsampleToPng's, which the Render dialog runs on a worker
  // (docs/rendering/still-render.md#the-dialog). `supersample` is lowered, and
  // `warning` says so, if the device cannot hold the supersampled image.
  struct RasterStill {
    uint32_t width = 1920, height = 1080;
    uint32_t supersample = 2; // render k x the size, average down
    // Edges over the model, and their width in pixels of the OUTPUT image
    // (the capture draws them k times wider); 0 = the viewport's own.
    bool outlines = true;
    float lineWeight = 0.0f;
    std::string path = "render.png";
    // Outdoors (docs/rendering/still-render.md#outdoors): the path tracer's
    // procedural sky behind the model and lighting it, its sun the key light
    // standing where `sunAzimuthDeg`/`sunElevationDeg` put it in the WORLD
    // (degrees; the caller's defaults already applied), and a ground plane
    // under the scene. Either one fits the shadow map round the camera's
    // target rather than over the whole scene.
    bool sky = false;
    double sunAzimuthDeg = 0.0, sunElevationDeg = 40.0;
    bool ground = false;
    // Motion blur (docs/rendering/still-render.md#motion-blur): the picture
    // is the mean of the shutter's sub-frames, already averaged down (the
    // frame's factor is 1). Null: the scene as it stands.
    Shutter* shutter = nullptr;
  };
  std::function<bool(const RasterStill&, RasterFrame* out, std::string* error,
                     std::string* warning)>
      captureRaster;
  // The viewport's own render at width x height pixels, frame after frame
  // (FrameCapture above): every renderer and setting the viewport draws the
  // model with — MSAA, shadow map, SSAO, outlines at their widths — and none
  // of the overlays (sketches, datums, gizmos, handles, selection, panels).
  // Installed next to captureRaster.
  std::function<std::unique_ptr<FrameCapture>(uint32_t width, uint32_t height,
                                              std::string* error)>
      beginFrameCapture;
  // The viewport as the frame loop draws it — every scene renderer, overlays
  // included, no panels — re-rendered and read back as RGB8 at the viewport's
  // framebuffer pixels. What a test holds another capture against (the
  // motion video's frames are the viewport's). Windowed loop only.
  std::function<bool(std::vector<uint8_t>* rgb, uint32_t* width,
                     uint32_t* height)>
      captureViewport;
  // Bring the renderer up if it is not (gpuowners::EnsureStarted): true when
  // there is one, else false with the reason a refusal says. Installed by
  // the --headless loop, which starts with no Vulkan at all; null in the
  // window, whose renderer was built before the first request. Main thread
  // only (docs/rendering/README.md#starting-the-renderer-when-first-asked).
  std::function<bool(std::string* why)> startRenderer;

  // Frame-time accounting
  // (docs/rendering/frame-pacing.md#the-frame-time-instrument). Always measured
  // — it costs five clock reads a frame — but the HUD is off unless asked for
  // by --perf-hud, Ctrl+Shift+F, or the frame_stats RPC. Deliberately session
  // state and not a preference: it belongs to the debugging session, and a
  // preference would have to be either visible in the Preferences window or a
  // key that window cannot edit.
  render::FrameTimer frameTimer;
  // GPU per-pass averages, mirrored from main.cpp's GpuTimer each frame
  // (pure data here so this header stays Vulkan-free). `supported` false =
  // the queue has no timestamp support; frame_stats says so instead of
  // guessing. shadow+ssao+main == total by construction (contiguous deltas).
  struct GpuPassStats {
    bool supported = false;
    size_t samples = 0;
    double shadowMs = 0.0;
    double ssaoMs = 0.0;
    double mainMs = 0.0;
    double totalMs = 0.0;
    // The median of the same samples. Measuring is where it matters: a mean
    // over a handful of renders carries the first one's first-use work.
    double shadowP50Ms = 0.0;
    double ssaoP50Ms = 0.0;
    double mainP50Ms = 0.0;
    double totalP50Ms = 0.0;
  } gpuStats;
  // frame_stats {reset:true} asks for a fresh measurement window. Set here
  // and consumed by whichever loop owns the timer (main.cpp), because a
  // rolling 120-sample ring answers the wrong question when you are
  // MEASURING rather than watching
  // (docs/rendering/frame-pacing.md#measuring-a-pass-offscreen). Plain bool:
  // the RPC handlers run on the main thread, inside the same loop that consumes
  // it.
  bool gpuStatsReset = false;
  // The swapchain's shape, as the driver actually gave it — pure data here,
  // set by app/GpuOwners.cpp at creation and main.cpp on every resize. It
  // belongs in the instrument because it is INVISIBLE otherwise and it decides
  // the frame rate: two images with FIFO quantises every overrun to a whole
  // refresh period (docs/rendering/frame-pacing.md#swapchain-and-present). 0 =
  // no swapchain (headless), which frame_stats reports rather than
  // guessing.
  uint32_t swapchainImages = 0;
  std::string presentMode; // "fifo" | "mailbox" | "immediate" | ...
  bool perfHudOpen = false;
  // Idle throttle (docs/rendering/frame-pacing.md#idle-throttle). The pacer
  // itself lives in main.cpp; these are its test/observability seams:
  // `pacerForceEnable` lets the pacer's own GUI test opt back in under
  // --gui-tests (where the pacer is otherwise bypassed — the engine drives
  // frames), and `pacerIdleFrames` mirrors how many iterations ran
  // idle-paced.
  bool pacerForceEnable = false;
  uint64_t pacerIdleFrames = 0;
  // The last wake signal's name (FramePacer::WakeName) and its age — the
  // "why is this not idling" readout for the HUD and frame_stats.
  const char* pacerWake = "none";
  double pacerWakeAgeS = -1.0;
  nlohmann::json
      editBaseline; // parameter-edit snapshot while a widget is active

  // Where the document lives on disk ("" = never saved) and the document's
  // SAVE STAMP (Document::SaveStamp, not Version) at the last clean save/open
  // — dirty = stamp != lastSaved. Drives autosave (core/Autosaver) and its
  // recovery sidecars.
  std::string projectPath;
  uint64_t lastSavedVersion = 0;
  // Edits that must be SAVED and belong to no document: tab folders, tab
  // renames and catalogs live in project.json. An edit INSIDE a document that
  // moves no version (units, a tolerance, a study) moves its save stamp
  // instead and needs no flag. Cleared on save/open (StampAllSaved).
  bool projectMetaDirty = false;
  // Bumped whenever the project is replaced (opened, recovered). The
  // autosaver is a loop local rather than state, so this is how it learns
  // that what it has been tracking no longer applies (F10).
  uint64_t projectGeneration = 0;
  // Non-empty: OpenProjectDialog found an autosave newer than this project
  // file; the recovery modal (DrawFileBrowser) resolves it.
  std::string recoveryOffer;

  // How far this document's geometry reaches from the world origin, which is
  // what every piece of reference geometry (base planes, datum quads, the
  // sketch grid) is sized from. Behind it is an OCC bounding box per body and
  // it is asked for every frame the planes are up, so it is cached against
  // the document that answered and the version it answered for.
  const Document* sceneReachDoc = nullptr;
  const AssemblyDocument* sceneReachAsm = nullptr;
  uint64_t sceneReachVersion = 0;
  bool sceneReachShowRef = true;
  float sceneReach = 0.0f;

  // EVERY belief this state holds about what the renderers hold
  // (docs/rendering/README.md#rebuilding-the-device): instance and mesh ids,
  // and the stamps that say "already uploaded". A rebuilt device makes new
  // renderers that hold none of it, and ui::ForgetGpuProjection is
  // `gpu = {}` — so an id kept anywhere else would survive into renderers
  // that never issued it. tests/test_conventions.cpp fails on an instance,
  // mesh-id or "drawn" field declared in this file outside this struct.
  //
  // The per-part and per-body tessellation caches keep their CPU meshes
  // across a rebuild; only their asset ids are forgotten
  // (ui::ReleaseGpuProjection), so they are not in here.
  struct GpuProjection {
    // Document -> renderer sync bookkeeping
    uint64_t syncedDocumentVersion = 0;
    std::vector<DocumentRenderMesh> documentMeshes;
    // Section cap fills: the cap instance ids, separate from documentMeshes so
    // body<->index alignment holds; removed on the next resync.
    // A cap knows whose cut it is: selecting or hovering a part lights its cut
    // faces with the rest of it. Without that the biggest surface you see of a
    // sectioned part — the cap you are pointing at — stayed unlit while its
    // walls highlighted, which reads as the highlight landing on the wrong
    // thing (docs/ui/selection.md#picking-through-a-section).
    struct SectionCapMesh {
      uint32_t meshId = 0;
      uint64_t occurrenceId = 0; // 0 on a part tab
      size_t bodyIndex = 0;      // into the tab's bodies, as documentMeshes
      size_t leaf = SIZE_MAX;    // its sectionCapLeaves entry (an assembly)
    };
    std::vector<SectionCapMesh> sectionCapMeshes;
    // An assembly's leaves as their caps were cut: where each stood. A
    // playback (motion or sequence) moves parts without a resync, and caps
    // are baked in world space, so FollowPlaybackCaps moves a leaf's caps
    // with it -- or cuts them again where a move does not keep the plane --
    // and hides the caps of a part a sequence has not put in yet
    // (docs/assemblies/README.md#playing-and-filming-a-sequence).
    struct SectionCapLeaf {
      uint64_t occurrenceId = 0;
      std::vector<uint64_t> innerPath;
      glm::dmat4 docLocal{1.0}; // the leaf inside its occurrence
      glm::dmat4 world{1.0};    // where its caps were cut
    };
    std::vector<SectionCapLeaf> sectionCapLeaves;
    // The topology shape-guide ghost's MeshRenderer instance
    // (AppState::topoGhostStudyId says which study), rebuilt on resync.
    uint32_t topoGhostInstance = 0;
    // A job tab's FIXTURES (docs/cam/gui.md#what-the-viewport-draws), drawn
    // ghosted at their bed placement. Apart from documentMeshes for the same
    // reason as the section caps: they are not the document's bodies, and
    // must not shift the body<->index alignment picking relies on. Rebuilt
    // every resync.
    std::vector<uint32_t> fixtureInstances;
    // The geometry-delta overlay's two solids (AppState::deltaMissingShape).
    uint32_t deltaMissingInstance = 0, deltaExtraInstance = 0;
    // The translucent preview of the joint about to be placed, and the key it
    // was built from. Tracked APART from documentMeshes, like
    // topoGhostInstance — a ghost left in that list survives a tab switch and
    // haunts a document that cannot explain it.
    std::vector<uint32_t> fastenerGhostInstances;
    std::string fastenerGhostKey;
    // The bearing session's ghost, the same way.
    uint32_t bearingGhostInstance = 0;
    std::string bearingGhostKey;
    // The FEM field overlay (SimulationState): the MeshRenderer instance
    // holding the extracted iso-surface (0 = none) and the signature that
    // gates its re-extraction; the body instances hidden while the overlay
    // replaces them, so ExitSimulation / field=None restores exactly those;
    // the signature of the last-built overlay (field, study, results epoch),
    // whose vertex rebuild is skipped when unchanged (0 = nothing built).
    uint32_t topoIsoInstance = 0;
    uint64_t topoIsoKey = 0;
    std::vector<uint32_t> hiddenMeshes;
    uint64_t fieldBuiltKey = 0;
    // The StockSim revision the drawn mesh was built from, so a frame that
    // changed nothing re-meshes nothing.
    uint64_t camStockDrawnRevision = 0;
    // ...and when it was last rebuilt, so a frame that changed a LITTLE does
    // not re-mesh either. While playback runs the stock changes every frame, so
    // the revision gate above correctly never fires and BuildStockMesh walks a
    // ~700,000-cell height map at frame rate -- 95.8 ms of a 126 ms frame on
    // the waveguide. The eye cannot use 60 surfaces a second; a capped rate
    // gives back the frame and loses nothing a person can see. Paused, the
    // next frame rebuilds immediately, so what you stop on is always exact.
    double camStockDrawnAt = 0.0;
    // The cutter, drawn as a real solid through the mesh renderer (it is static
    // geometry that MOVES, which is the one thing that renderer is good at).
    // `camToolInstanceFor` is the T number it was built for; a tool change
    // rebuilds it.
    uint32_t camToolInstance = 0;
    int camToolInstanceFor = -1;
    // The bounds of what SyncRayTracingScene last handed the ray tracer, so a
    // still can size its ray limits from the scene instead of a literal.
    // Valid only when rtSceneValid: an empty scene has no bounds to speak of.
    glm::vec3 rtSceneMin{0.0f};
    glm::vec3 rtSceneMax{0.0f};
    bool rtSceneValid = false;
  };
  GpuProjection gpu;
  // Tessellations + GPU assets kept per referenced part ACROSS assembly
  // resyncs, keyed on (part slot id, that part document's Version()). A
  // resync removes every instance and re-adds them, so without this every
  // switch back to an assembly tab re-tessellated and re-uploaded every
  // unique part — 5.9 s on a 299-part STEP import, and the same 5.9 s for
  // hiding a single occurrence. Opaque here on purpose: the entries hold
  // Vertex3D, and AppState.h forward-declares MeshRenderer rather than
  // including it. Defined in AppActionsInternal.h, filled by
  // SyncAssemblyRenderers; a shared_ptr so an incomplete type still has a
  // usable implicit destructor here.
  std::shared_ptr<PartRenderCacheStore> partRenderCache;
  // Per-BODY tessellation + GPU assets keyed by shape identity, shared by
  // the part tab and the in-context ghosts (AppActionsInternal.h).
  std::shared_ptr<BodyTessellationCache> tessellationCache;
  // The assembly parts a frame found missing, being meshed on worker threads
  // while the frames draw what is ready, and placed as each part finishes
  // (docs/assemblies/README.md#opening-a-big-assembly). Empty when nothing
  // is being meshed. A job's destructor stops and joins its workers.
  std::vector<std::shared_ptr<TessellationJob>> tessellationJobs;
  // How many missing BODIES make a frame's sync start a job rather than mesh
  // them before it draws. Below it nothing changes: a part edit, or a small
  // assembly, still appears whole in the frame that asked, which is also
  // what keeps a GUI test that opens a small assembly and clicks it exact. A
  // test sets 1 to drive the job on a small assembly.
  size_t tessellationJobMinBodies = 48;
  // Section CAPS, keyed by shape placement + planes. Scrubbing a mechanism
  // with a cut on rebuilt every cap every step — an OCC half-space boolean
  // per body — and most of an assembly does not move between two poses.
  Measure::SectionCapCache sectionCapCache;

  // Offline render (Render toolbar button); pumped by main.cpp.
  RenderJob renderJob;
  // debug_still_lighting: the next path-traced still is lit by this radiance
  // from every direction and by nothing else (tests/render_furnace_smoke.py).
  // Taken by the still that uses it.
  std::optional<float> debugStillLight;

  // Fallback file-browser state. Compiled unconditionally: the NFD build
  // also falls back to it when native (GTK) dialogs would abort the process
  // — missing GSettings schemas make GLib call abort() the moment a file
  // chooser opens (the NixOS bare-env classic).
  bool showFileBrowser = false;
  std::string currentPath = "../CAD_files";
  std::vector<std::string> directoryContents;

  // Version history (F6). Every read shells out to `git`, so the panel works
  // off this cache: refreshed while it is visible and stale (~1 Hz) by the
  // disk poller, off the frame (ui/DiskPoller.h), and by the panel itself,
  // synchronously, right after any action that changes the history.
  // `historyPath` guards the cache against a project switch.
  std::vector<GitVault::LogEntry> historyLog;
  std::string historyPath;
  double historyStamp = -1.0; // ImGui time of the last refresh; <0 = never
  bool historyUncommitted = false;
  // The frame the History panel last drew its version list (and its Sharing
  // section): the disk poller refreshes those caches on its clock only while
  // they are on screen (ui/DiskPoller.h).
  int historyShownFrame = -1;
  int remotesShownFrame = -1;

  // Did the project change on disk under us? (F8) `diskStamp` is what the
  // directory looked like when we last read or wrote it; anything else is
  // somebody else's write — a command in the terminal panel, another editor,
  // a second instance. `diskChanged` is the poll's answer (the banner);
  // `diskChangeBlockedSave` means a save was refused and the modal owes the
  // user a choice.
  DocumentIO::ProjectStamp diskStamp;
  std::string diskStampPath;
  std::string diskStampHead; // git HEAD when stamped — the cheap pre-check
  bool diskChanged = false;
  bool diskChangeBlockedSave = false;
  double diskCheckStamp = -1.0; // ImGui time of the last poll; <0 = never
  bool windowFocused = true;    // main.cpp mirrors GLFW_FOCUSED here
  // The poll runs off the frame (ui/DiskPoller.h). `diskGeneration` moves
  // whenever the project is (re-)stamped — open, save, reload — so an answer
  // to a question asked before that is discarded, not applied to the new
  // baseline. `diskPollsAnswered` counts the disk answers applied (tests
  // wait on it instead of a frame count).
  std::shared_ptr<DiskPoller> diskPoller;
  uint64_t diskGeneration = 0;
  uint64_t diskPollsAnswered = 0;
  bool diskPollWasFocused = true;
  bool diskPollFocusPending = false;

  // Conflicts (F7). A scan spawns `git` and walks the project for the
  // duplicate ids git cannot see, so it runs on an event rather than a clock
  // (F11 G3 — see conflictsStale), and on the disk poller's worker, off the
  // frame (ui/DiskPoller.h): `conflicts` is the last answer, which may trail
  // the tree by a few frames — ConflictScanPending says when.
  ProjectMerge::Report conflicts;
  std::string conflictsPath;
  // Rescan when this is set, and ONLY then — no timer. A scan walks the whole
  // project (for the duplicate ids git cannot report) and spawns `git`, and
  // on a clean project the answer cannot change on its own: a conflict
  // appears when we merge (which invalidates explicitly), when a project is
  // opened, or when something else writes the directory — which is exactly
  // what F8's poll already detects. Timing it instead cost a tree walk a
  // second, forever, for an answer that was "no" every time.
  bool conflictsStale = true;
  // Moved by every synchronous scan (FinishMerge's): a scan the disk poller
  // started before it is older than what the state holds, and is discarded.
  uint64_t conflictsGeneration = 0;
  // The version the History panel is showing a diff against, and what it
  // found (F11 G2). Empty hash = no diff open; empty `diffTo` = the working
  // tree, which is "what have I changed since then".
  std::string diffFrom, diffTo, diffLabel;
  std::vector<ProjectMerge::ItemChange> diffChanges;
  // Layer 3 (F11): what the geometry did, computed on demand — it regenerates
  // the old recipe and runs booleans, which is not something to do while
  // someone scrolls a list.
  GeometryChange diffGeometry;
  // How many scans have actually happened. Only a counter for a test to
  // watch — but the property it guards is the whole point of the change: on
  // a clean project this must stop going up.
  uint64_t conflictScans = 0;
  // Set by "Finish merge" when the resolved project does not load or rebuild:
  // the merge is NOT concluded and these say why.
  std::vector<ProjectMerge::Breakage> conflictsBreakage;
  // Local branches, for the History panel's branch controls.
  std::vector<std::string> branches;
  std::string currentBranch;

  // User preferences (docs/ui/settings.md). Exactly ONE live copy — nothing
  // else caches a field, or "it reverted when I opened a second project"
  // becomes possible. `settingsSaved` is the last state written to disk, so a
  // save only overwrites the keys THIS instance changed (another instance may
  // be running). `settingsWindowOpen` is session state, not a preference.
  settings::Settings settings;
  settings::Settings settingsSaved;
  double settingsDirtyAt = -1.0; // ImGui time of the last edit; <0 = clean
  bool settingsWindowOpen = false;
  // The Preferences page shown (docs/ui/settings.md#the-window): a category
  // name, "" = the first. Session state like the window itself, so a person
  // comes back to the page they left, but only until the app closes.
  std::string settingsCategory;
  // The search field over the category list; while it holds text the page
  // side shows the matching rows of every category instead.
  std::string settingsSearch;
  // ui::OpenPreferences asks for the window to come to the front.
  bool settingsFocusRequested = false;
  // Preferences > Keyboard is waiting for the next chord, for this command id.
  // Session state, not a preference, and it gates the key dispatcher: while a
  // capture is armed every chord means "bind me", not "run something".
  std::string keyCaptureId;
  // Render devices this machine offers, for the Preferences combo. When the
  // preferred one could not be honoured, the ladder records WHY here (at
  // start and whenever the preference is checked) — the window must not
  // promise that a switch will happen that cannot (a device that cannot
  // present to a window).
  std::vector<std::string> gpuDevices;
  std::string gpuPreferenceNote;

  // The device that draws, and how start-up got to it
  // (docs/rendering/README.md#the-device-ladder). Filled in by
  // app/GpuOwners.cpp after every build; ping
  // reports it as `renderer`, Help > About and the menu bar's notices show it.
  struct RendererStatus {
    // Whether there is a renderer at all (ping's renderer.state, with `lost`
    // beside it): "ready" (the window, and a --headless instance once
    // something asked for pixels), "not_started" (a --headless instance
    // nobody has asked yet: no Vulkan instance, no driver loaded) or
    // "unavailable" (it was asked and no rung held, or LOBOLE_RENDERER=none;
    // every pixel call is refused as no_renderer from here without trying
    // again until set_settings {gpu_device} or {gpu_retry} clears it).
    // gpuowners::EnsureStarted moves it (docs/rendering/README.md
    // #starting-the-renderer-when-first-asked).
    std::string state = "ready";
    // Why it is unavailable: the step that failed, its result, the rungs
    // tried, and the whole sentence a refusal says.
    std::string unavailableStep, unavailableResult, unavailableReason;
    std::vector<std::string> tried;
    std::string device; // == gpuName; empty until the renderer is up
    // "discrete", "integrated", "virtual", "software" (a CPU device:
    // lavapipe, llvmpipe) or "other".
    std::string type;
    bool software = false;
    // A device ranked above this one was tried and failed, so this start
    // landed lower than the best the machine has. `reason` says which and
    // how ("NVIDIA GeForce RTX 4060: VK_ERROR_INITIALIZATION_FAILED at
    // device creation"); the first frame says so once, in a modal.
    bool fallback = false;
    std::string reason;
    // LOBOLE_RENDERER as given ("software", "hardware"); empty = automatic
    // (and empty in the software restart, which nobody asked for).
    std::string forced;
    // The device's driver version ("Mesa 26.3.1", "595.112.07").
    std::string driver;
    // This process is the software restart (--software-fallback) of a start
    // that could not get a hardware renderer; `reason` is that start's
    // failure (docs/rendering/README.md#the-device-ladder).
    bool restarted = false;
    // Devices left off the ladder because their driver crashed a start
    // (graphics.json): which, on which driver, and why.
    struct Skipped {
      std::string device, driver, why;
    };
    std::vector<Skipped> skipped;
    // What to do about a fallback: the modal's, the menu-bar notice's and
    // About's rows (startup::FallbackAdvice). Empty when there is none.
    std::string advice;
    bool rayTracing = false; // the path-traced still is available
    // Renderers whose Initialize failed: what the picture is missing.
    std::vector<std::string> missing;
    // The graphics device was lost (VK_ERROR_DEVICE_LOST in the frame loop
    // or a one-shot submit, or debug_fault {kind: "device_lost"}; set only by
    // ui::MarkDeviceLost). Nothing records, submits or presents, and every
    // renderer call is skipped, until the next frame boundary rebuilds the
    // device in place (docs/rendering/README.md#rebuilding-the-device) and
    // clears it. The remote holds its queue meanwhile, as for any frame.
    bool lost = false;
    std::string lostReason; // "VK_ERROR_DEVICE_LOST at the frame fence"
    // The loss stays: the rebuild failed (no rung held, the mesh renderer
    // would not start, it threw), or the device died again within
    // startup::kRebuildRetryWindowSeconds of the last rebuild. This is the
    // lost state of docs/rendering/README.md#a-lost-device: an RPC that
    // needs a renderer is refused as device_lost, the work is saved, a report
    // written, and the window asks to Restart.
    bool backstop = false;
    // Rebuilds this session, and the last one: why ("device_lost" or
    // "gpu_preference"), the device it left and the one it landed on, and
    // what it cost. ping's renderer.rebuilds / last_rebuild.
    int rebuilds = 0;
    std::string lastRebuildReason, lastRebuildFrom, lastRebuildTo;
    double lastRebuildMs = 0.0;
    double lastRebuildAt = -1.0; // the frame boundary's clock, seconds
    // The gpu_device preference the device in use was chosen under. A
    // preference that differs from it is a change the frame boundary has
    // not applied yet; `preferenceWaiting` while a render, a motion video
    // or a test-engine capture holds the device ("switches when the render
    // finishes").
    std::string appliedPreference;
    bool preferenceWaiting = false;
  } renderer;
  // The menu bar's notice after a gate brought cross-part links up to date
  // (ui::RefreshLinks): "Bracket updated from Plate: Hole 2 failed". Shown
  // until `linksNoticeUntil` (ImGui time; -2 = from the next frame).
  std::string linksNotice;
  double linksNoticeUntil = -1.0;
  // The menu bar's notice after a project opened from a `.dsgn` was saved as
  // the `.lob` beside it (ui::MarkProjectSaved): "Saved as …/bracket.lob --
  // bracket.dsgn is left as it was". Same timing as `linksNotice`.
  std::string savedAsNotice;
  double savedAsNoticeUntil = -1.0;
  // The menu bar's "Graphics device restarted" notice after a rebuild, said
  // once: shown until this (ImGui) time.
  double rendererRestartedNoticeUntil = -1.0;
  bool rendererFallbackNoticeShown = false;
  // "Try this device again" (Preferences, set_settings {gpu_retry}): the
  // skipped device to take off the skip list, which the next frame boundary
  // does, rebuilding onto it when the ladder now puts it first.
  std::string gpuRetry;
  // A fault inside OpenCASCADE was caught as a feature's error
  // (occsig::FaultCount): said once, recommending a save and a restart.
  bool kernelFaultNoticeShown = false;

  // Safe mode (docs/ui/settings.md#safe-mode): default settings that are
  // never written, the default layout in a scratch file, no ray tracing, no
  // file opened. `why` is shown in its banner: "--safe-mode", or "the last 2
  // starts crashed before the window drew".
  struct SafeMode {
    bool active = false;
    std::string why;
    std::string settingsPath; // the user's own, untouched
    std::string layoutPath;
  } safeMode;
  // The banner's two ways out, set by main(): start again normally, or set
  // the settings and layout aside (renamed *.bad-<stamp>) and then start
  // again. Each ends this process.
  std::function<void()> restartNormally;
  // Ends the app, set by main() while its window lives. Only
  // ui::RequestQuit calls it, once nothing is left to ask.
  std::function<void()> quit;
  std::function<void()> setAsideAndRestart;
  // A settings file that could not be read and was set aside
  // (settings::Load's note): shown once, then cleared.
  std::string settingsNote;
};

} // namespace ui
