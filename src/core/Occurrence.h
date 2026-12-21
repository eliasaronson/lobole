// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/AssemblyCut.h"
#include "core/Configuration.h"
#include "core/ElementMap.h"
#include "core/ExprValue.h"
#include "core/InstanceIds.h"
#include "core/MassBasis.h"
#include "core/OpeningCut.h"
#include "core/Route.h"
#include "core/Units.h"
#include "core/sketch/ExternalPrint.h"

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include <array>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

// One placed instance of a part within an assembly. Stores an *explicit*
// transform — its last solved placement — so an occurrence is always loadable
// on its own; mates re-solve over non-`fixed` occurrences on load
// (the literal-plus-`_expr` pattern applied to placement). See
// docs/assemblies/README.md#occurrences.
// What an occurrence places (A5). The field it qualifies is `partId`, whose
// SHAPE does not change — a slot id is a slot id — but whose resolution
// widens from "a part document" to "a part or an assembly document". Stored
// explicitly rather than inferred from whatever the id currently resolves to,
// so a DANGLING reference still knows what it was looking for and can say so.
enum class OccurrenceRef { Part, Assembly };

// Where one occurrence of a FLEXIBLE placement's sub-assembly stands, in the
// placement's own frame (v129,
// docs/assemblies/README.md#flexible-sub-assemblies). Keyed by that
// occurrence's id in the sub-assembly: only one level moves, so the id IS its
// whole path below the placement.
struct InnerPose {
  uint64_t occurrence = 0;
  glm::dvec3 position{0.0};
  glm::dquat orientation{1.0, 0.0, 0.0, 0.0};
  glm::dmat4 Rigid() const { // as Occurrence::Rigid
    return glm::translate(glm::dmat4(1.0), position) *
           glm::mat4_cast(orientation);
  }
  bool operator==(const InnerPose&) const = default;
};

// What the last solve left broken INSIDE a flexible placement
// (docs/assemblies/README.md#errors-inside-a-flexible-placement): a mate or
// relation of its sub-assembly, by that document's own id, or the placement
// itself (Placement, id 0) when it could not move at all.
struct InnerError {
  enum class Kind { Placement, Mate, Relation };
  Kind kind = Kind::Mate;
  uint64_t id = 0;
  std::string name;
  std::string error;
  bool operator==(const InnerError&) const = default;
};

// A mate of a flexible placement's sub-assembly as THIS placement has it
// posed (v129): every value a mate can move, by the mate's id there.
struct InnerMateDof {
  uint64_t mate = 0;
  // The two set_mate {path} poses, and so the two that take an expression
  // (docs/assemblies/README.md#numbers-that-are-expressions).
  ExprAngle rotation; // radians
  ExprValue offset;
  double dx = 0.0;
  double dy = 0.0;
  glm::dquat ballRotation{1.0, 0.0, 0.0, 0.0};
  bool operator==(const InnerMateDof&) const = default;
};

// Where an attached occurrence is SEATED on its parent, by name: the planar
// face it bears on (`face`) and the cylinder or cone whose axis centres it
// (`axis`) — a screw's hole (its head's face and the bore, or the far face
// for a nut), a ring's groove (a flank and the groove's floor), a part on a
// shaft (a shoulder and the journal). Nothing in it is a fastener's: any
// standard part seated on two named faces rides this way. `innerPath`
// reaches a part inside a sub-assembly parent, as a Connector's does; with
// no faces it is the part a rider with no seat sits on (v292), its offset
// in that part's frame, so it follows the part as a flexible placement
// moves it.
struct AttachSeat {
  ElementRef face;
  ElementRef axis;
  std::vector<uint64_t> innerPath;
  bool IsSet() const { return face.IsSet() && axis.IsSet(); }
  bool operator==(const AttachSeat&) const = default;
};

// How a screw's occurrence is tightened (v281,
// docs/parts/README.md#what-a-bolt-carries): a preload (N), or a torque
// (N m) with the friction it is applied at (the thread's and the head's,
// one coefficient, stated because no table knows a joint's lubrication).
// Neither: the class's default, and the load check says so. A preload with
// a friction is allowed (the check then answers the torque to apply).
struct BoltTightening {
  std::optional<double> preloadN;
  std::optional<double> torqueNm;
  std::optional<double> friction;
  [[nodiscard]] bool IsSet() const { return preloadN || torqueNm || friction; }
  bool operator==(const BoltTightening&) const = default;
};

struct Occurrence {
  uint64_t id = 0;     // stable, unique within the assembly, never reused
  std::string name;    // display label (cosmetic)
  uint64_t partId = 0; // stable id of the referenced part or assembly document
  OccurrenceRef refKind = OccurrenceRef::Part;
  std::optional<std::string> partVersion; // reserved: git-commit pin (F5)

  // Placement: translation + orientation (quaternion). Diffable, shear-free,
  // and how mate frames will think — not a raw mat4.
  glm::dvec3 position{0.0};
  glm::dquat orientation{1.0, 0.0, 0.0, 0.0}; // (w,x,y,z) identity
  // An expression per coordinate of `position`, "" for a literal one
  // (docs/assemblies/README.md#numbers-that-are-expressions). Only an
  // occurrence nothing else places takes one -- a fixed one, or one no mate
  // reaches; a mated one is where its mates put it.
  std::array<std::string, 3> positionExpr;

  // MIRRORED (v246, docs/assemblies/README.md#mirrored-occurrences): this
  // placement is the part's OPPOSITE HAND -- its bodies reflected about the
  // part's own XZ plane (Document::Mirrored), placed at `position` /
  // `orientation` like any other. The placement itself stays a rotation and
  // a translation: no matrix anywhere holds the reflection, so the solver,
  // the gizmo, a playback blend and every quat_cast see what they always
  // did. What changes is the geometry they are handed and a connector's
  // frame (hand::MirroredFrame). Refused on a standard part and on a placed
  // assembly.
  bool mirror = false;

  // The placement as a matrix, translate(position) * rotate(orientation):
  // the one builder, so a second copy of the composition cannot drift from
  // this one (tests/test_conventions.cpp holds the rest of src/ to it).
  glm::dmat4 Rigid() const {
    return glm::translate(glm::dmat4(1.0), position) *
           glm::mat4_cast(orientation);
  }

  bool visible = true;
  bool fixed = false; // grounded flag; an anchor for the placement pass
  // Part of the PRODUCT (v256): false keeps this placement -- a driver
  // dummy, a fixture, a stand-in -- out of the bill of materials and so out
  // of the sourcing check, while it still weighs in the assembly's mass and
  // centre of gravity, clashes, attaches and renders like any other
  // (docs/assemblies/README.md#not-in-the-bom). Composes down the tree: a
  // sub-assembly placed out of the BOM takes everything in it out.
  bool inBom = true;

  // A screw's tightening (v281): unset on everything else.
  BoltTightening tightening;

  // What this occurrence RIDES ON (docs/parts/README.md#attached-and-mated):
  // the id of another occurrence in the same assembly, with `attachOffset` /
  // `attachRotation` its placement in that occurrence's frame. 0 = free.
  //
  // Not a mate, deliberately. A mate is for kinematics and a fastener has
  // none — it is a zero-DOF leaf — so putting one in the mate graph costs up
  // to four rows per joint in the list you read the MECHANISM from, and mate
  // placement is frame alignment, which could relocate the fastener away from
  // where the fit computed it. An attachment is a composition, not a
  // constraint: no solver sees it.
  //
  // `position`/`orientation` keep their one meaning — the placement in the
  // ASSEMBLY — and are RECOMPUTED from the parent by ApplyAttachments. That
  // is the trade: one derived field pair instead of overloading what
  // `position` means for some occurrences, which is the kind of double duty
  // that has bitten this codebase before.
  uint64_t attachedTo = 0;
  glm::dvec3 attachOffset{0.0};
  glm::dquat attachRotation{1.0, 0.0, 0.0, 0.0};

  // The SEAT it rides on (v157; docs/parts/README.md#attached-and-mated).
  // Set, `attachOffset`/`attachRotation` are its placement in the seat's
  // frame — derived on every solve from these named faces of the parent
  // (assembly::SeatFrame) — so a hole that moves INSIDE its part, a plate
  // made thicker, takes the screw with it. Unset, they are in the parent's
  // own frame, which is what every file before v157 means.
  AttachSeat attachSeat;
  // Transient, never saved. `attachError`: the seat no longer resolves, so
  // the rider is left where it last was and SAYS so (like a mate's `error`).
  // `attachWarning`: a rider with no seat, riding at a fixed offset.
  // `attachSearched`: BindRidersToHoles looked for its hole this session.
  std::string attachError;
  std::string attachWarning;
  bool attachSearched = false;
  // Transient: the seat's frame as last resolved, and the part document
  // (InstanceId, Version) it was resolved in. Resolving a face computes its
  // centroid, which is most of a solve's attachment time, and a part that
  // did not regenerate cannot have moved its seat.
  uint64_t seatCacheDoc = 0;
  uint64_t seatCacheVersion = 0;
  glm::dmat4 seatCacheFrame{1.0};

  // Which CONFIGURATION of the referenced document this placement uses
  // (A5, v56; a part's since v135); 0 = whatever that document's active
  // configuration is, which is the behaviour every existing file means.
  //
  // This is what makes a placed document reusable rather than merely tidy:
  // one Gangway placed "short" beside another placed "long", one chess piece
  // part placed as a pawn and as a rook. A part in a configuration is a copy
  // regenerated in it (ui::ConfiguredPartDocument), read through
  // ui::OccurrencePartDoc.
  uint64_t configurationId = 0;

  // The material this placement is made of, overriding every body's (a
  // material slug, v135); "" = the part's own. One piece part in maple and
  // in walnut is one part, not two copies that differ in a slug.
  std::string material;

  // FLEXIBLE (v129): a placed sub-assembly whose own mechanism moves in this
  // assembly — its occurrences, mates and relations join the parent's solve
  // and motion studies, instanced for this placement. A sub-assembly
  // document is shared by every placement of it (and handed out const), so
  // the poses live HERE, on the parent's occurrence: two placements never
  // fight over them, the parent's undo sees them, and the file re-solves the
  // same way. Rigid (false) is every file before v129.
  bool flexible = false;
  std::vector<InnerPose> innerPoses;       // the moving inner occurrences
  std::vector<InnerMateDof> innerMateDofs; // every inner mate with a DOF
  // Transient, never saved: what the last solve left in error inside this
  // placement (CollapseFlexible writes it; a mate's `error` is the same
  // thing for this document's own mates).
  std::vector<InnerError> innerErrors;

  const InnerPose* FindInnerPose(uint64_t innerOccurrence) const {
    for (const InnerPose& p : innerPoses)
      if (p.occurrence == innerOccurrence)
        return &p;
    return nullptr;
  }
  const InnerMateDof* FindInnerMateDof(uint64_t innerMate) const {
    for (const InnerMateDof& d : innerMateDofs)
      if (d.mate == innerMate)
        return &d;
    return nullptr;
  }
  // Every field, the transient ones too: what lets two undo steps hold one
  // copy (core/AssemblySnapshot.h).
  bool operator==(const Occurrence&) const = default;
};

// Where on its part a connector frame is anchored
// (docs/assemblies/solver.md#connector-frames). Either the part's coordinate
// origin (an identity frame) or a face named by a toponaming ElementRef —
// planar (frame = centroid + normal, CADShape::FacePlane) or cylindrical (frame
// = axis, CADShape::FaceAxis). The frame itself is *derived* at solve time,
// never stored, so a part edit moves the connector with the geometry.
struct ConnectorAnchor {
  bool origin = false; // true → the part origin; `face` is ignored
  ElementRef face;     // valid when !origin
  // Inference snap (A2.5 phase 4): when set, the frame ORIGIN is this edge's
  // characteristic point (a circular edge's center, else its midpoint) instead
  // of the face centroid — e.g. a mate snapped to a hole center. The face still
  // gives the Z normal. Additive; face-centroid when unset.
  ElementRef snapEdge;
  // Corner snap (phase 4c, v65): with BOTH edges set the origin is the vertex
  // where they meet. A corner has no stable name of its own — the ElementMap
  // names faces and edges, not vertices — but two named edges do, and so
  // does the point they share. When they share no vertex or more than one,
  // the anchor falls back to `snapEdge`'s own point rather than guessing.
  ElementRef snapEdge2;
  // A named Frame feature of the part (v86, agent-scale plan G0): the frame
  // AS DESIGNED — a bolt-circle centre, a shaft axis, an offset seat —
  // instead of the centroid of whatever face is nearest. When set, `origin`
  // and `face` are ignored.
  uint64_t frameId = 0;
  // A HolePattern of the part (docs/assemblies/README.md#pattern-mates): its
  // joint frame (HolePatternFeature::JointFrame), resolved at solve time like
  // `frameId`. A mate with a pattern on both sides is a PATTERN MATE, whose
  // two layouts the solve compares after placing (assembly::ComparePatterns).
  // When set, `origin`, `face` and `frameId` are ignored.
  uint64_t patternId = 0;

  // What `face`, `snapEdge` and `snapEdge2` were when picked, when each is
  // an imported file's own element (v201;
  // docs/assemblies/README.md#a-mate-on-an-imported-face). An import names
  // its faces by their place in the file, so a changed file -- or a mesh
  // recognised rather than faceted -- renumbers them, and a mate resolved by
  // name alone landed on whichever face then held the number. With a print
  // the element under the name is checked; one that moved is followed, one
  // gone (or matched by several) refuses the mate, naming it.
  std::optional<sketch::ElementPrint> facePrint, snapPrint, snap2Print;
  // Whether a missing print is taken at the next solve: true for a
  // connector made now, false for one read from a file older than prints,
  // whose face may already have slipped -- printing it would bless that.
  bool takePrints = true;
  bool operator==(const ConnectorAnchor&) const = default;
};

// One side of a mate: a frame on some occurrence of this assembly.
struct Connector {
  uint64_t occurrenceId = 0;
  ConnectorAnchor anchor;

  // A5/v57: when `occurrenceId` names a SUB-ASSEMBLY, the chain of
  // occurrence ids from inside it down to the part whose face the anchor
  // means. Empty for the ordinary case.
  //
  // A placed assembly has no faces of its own, so before this the only way
  // to mate onto one was to open that assembly — which cannot express "bolt
  // this bracket to the flange of the pump inside the pump unit". The mate
  // still positions the TOP-LEVEL occurrence: the anchor only reads
  // geometry, and a rigid unit's face is at a known place in its frame. In a
  // FLEXIBLE unit (v129) a path that enters at a moving part mates that part
  // (ExpandFlexible re-points it).
  std::vector<uint64_t> innerPath;
  bool operator==(const Connector&) const = default;
};

// The DOF a mate leaves open between its two connector frames. The classical
// lower kinematic pairs, shipped incrementally — the type is the *normal
// form* a constraint stack would converge to.
enum class MateType {
  Fastened,    // nothing free
  Revolute,    // rotation about Z free (`rotation` is the DOF value); `offset`
               //   is a fixed axial slide along Z (the pose parameter that
               //   places B up/down the shaft — a hinge pin's seat depth), not
               //   a free DOF
  Slider,      // translation along Z free (`offset` is the DOF value)
  Cylindrical, // rotation about Z AND translation along Z free (both DOF)
  Planar,      // faces coincident; free to slide in-plane (`dx`,`dy`) + spin
               //   about Z (`rotation`); `offset` = the fixed plane gap
  Ball,        // origins coincident; free 3-axis rotation (`ballRotation`)
};

// Mate limits (docs/assemblies/README.md#mate-limits): an optional range on
// one of a mate's free values, inclusive at both ends. Radians for a
// rotation, mm for an offset, dx or dy -- the units of the value it bounds.
struct MateRange {
  // Each end may be an expression: in degrees for a rotation range, as every
  // angle expression is, while the value stays in radians.
  ExprValue min;
  ExprValue max;
  MateRange() = default;
  MateRange(double lo, double hi) : min(lo), max(hi) {}
  bool operator==(const MateRange&) const = default;
};

// Which of a mate's values a range (or a cone) bounds.
enum class RangedValue { Rotation, Offset, Dx, Dy, Cone };

// A JOINT (docs/assemblies/README.md#joints-and-attachment): what holds two
// parts together where no fastener does -- a weld, a braze, an adhesive
// bond, a press fit, a clamp, a clip. A joint is a MATE carrying one
// (`Mate::joint`): each side names a FACE (an origin or a frame is refused,
// since a joint joins material), and the attachment check credits it only
// when its two faces touch. A joint mate HOLDS rather than drives
// (docs/assemblies/solver.md#holding-mates): it places a side only when
// nothing else does, and with both sides placed it is a check.
enum class JointKind { Weld, Braze, Bond, Press, Clamp, Clip };

// What a WELD joint says of its weld (v254,
// docs/assemblies/README.md#a-welds-size): what a drawing's weld note writes
// (docs/drawings/README.md#weld-notes). Every field may be unknown: a weld
// whose size nobody has stated is still a weld.
// Fillet and square butt (v254); single-V, single-bevel, plug and spot
// (v257), ISO 2553's elementary symbols for them.
enum class WeldForm { Unstated, Fillet, Butt, V, Bevel, Plug, Spot };
struct WeldSpec {
  WeldForm form = WeldForm::Unstated;
  std::optional<double> aMm;      // a fillet's throat (ISO 2553 `a`), mm
  std::optional<double> lengthMm; // unset: all along the joint
  bool bothSides = false;         // welded on both sides of the joint
  bool operator==(const WeldSpec&) const = default;
};

// A mate's joint (v269): its kind, and a weld's form and size.
struct MateJoint {
  JointKind kind = JointKind::Weld;
  std::optional<WeldSpec> weld; // a weld only
  bool operator==(const MateJoint&) const = default;
};

// What the last solve said of a joint mate
// (docs/assemblies/solver.md#holding-mates): it placed a side, its faces
// were found together (`Holding`), or apart (`HeldApart`, its `error`
// saying so -- not a solve error).
enum class HoldState { None, Placed, Holding, HeldApart };

// A mate: one connection between two connector frames, with one type. The
// solve places `b`'s occurrence so that b's world frame equals a's world
// frame composed with Flip?·Rz(rotation)·Tz(offset). Every mate carries the
// same three adjustment fields; the type decides which are fixed parameters
// and which is the live DOF — so a mate always stores its DOF pose and a
// file re-solves to identical placements (the A2 explicit-transform
// principle, one level up).
struct Mate {
  uint64_t id = 0;  // stable, shares the assembly's id counter with occurrences
  std::string name; // display label (cosmetic)
  MateType type = MateType::Fastened;
  Connector a;
  Connector b; // the side the solve places (relative to a)

  bool flipped = true; // reverse b's Z against a's Z (two touching planar
                       // faces have opposing normals, hence default true)
  // rotation, offset, dx and dy take expressions (rotation's in degrees);
  // a solve that moves one writes the value and leaves the text, which the
  // next evaluation applies again.
  ExprAngle rotation; // twist about Z, radians: the revolute/cylindrical
                      // DOF, and on every other type — FASTENED included
                      // — the authored twist about the connector axis.
                      // flipped says which side, this says which way up.
  ExprValue offset;   // translation along +Z of a's connector frame (a's
                      // outward face normal): slider/cylindrical DOF, the
                      // revolute axial seat, the planar plane gap. A
                      // POSITIVE offset moves b along a's +Z — see the
                      // MateAdjust composition (T is applied in a's frame).
  ExprValue dx;       // in-plane X translation (planar DOF)
  ExprValue dy;       // in-plane Y translation (planar DOF)
  // Free rotation (ball DOF). A quaternion has no one number to bind; the
  // cone that limits it does.
  glm::dquat ballRotation{1.0, 0.0, 0.0, 0.0};

  // Limits (v218, docs/assemblies/README.md#mate-limits). Unset = free, as
  // every mate was before. Which a type takes is RangedValuesFor (in
  // AssemblySolve.h): rotation on a revolute, a cylindrical and a planar's
  // spin; offset on a slider, a cylindrical and a planar's gap; dx/dy on a
  // planar. A ball takes a cone instead: the half-angle, radians, b's Z may
  // tilt from where ballRotation's identity puts it.
  std::optional<MateRange> rotationRange;
  std::optional<MateRange> offsetRange;
  std::optional<MateRange> dxRange;
  std::optional<MateRange> dyRange;
  std::optional<ExprAngle> coneRad;

  // A JOINT (v269, docs/assemblies/README.md#joints-and-attachment): set,
  // the mate says what holds its two parts -- a weld, a bond, a clamp -- and
  // HOLDS rather than drives (docs/assemblies/solver.md#holding-mates).
  std::optional<MateJoint> joint;

  // A FASTENER MATE (v274, docs/assemblies/README.md#fasteners): one that
  // fit_fastener made across an interface its bolt spans, holding the two
  // parts where they stood. Marked rather than recognised by its name, so a
  // renamed one is still the one a pattern mate's conflict check replaces.
  // A file older than the mark reads its fastened "Bolted ..." mates as
  // these once (DocumentIO's BoltedFromNames).
  bool bolted = false;

  // Transient solve status (mirrors Feature::m_error): stamped by the
  // placement pass, cleared on every solve, never serialized. Empty = ok.
  std::string error;
  // Transient: a joint mate's verdict from the last solve.
  HoldState hold = HoldState::None;
  // Transient: a joint read from a file older than joint mates, whose DOFs
  // the first solve derives from where its parts stand (as a new connector
  // takes its prints then); cleared once it has.
  bool derivePose = false;
  // Transient too: why its expressions do not stand (one did not evaluate,
  // or the values they gave cannot: min above max, a value outside its
  // range), set by assembly::EvaluateExprs, which kept the mate's last good
  // values. Every solve puts it into `error`.
  std::string exprError;
  // Transient too: when this mate closes a loop that did not close, ITS OWN
  // closure error in mm (0 otherwise) — the number its `error` quotes.
  double residualMm = 0.0;
  // Transient too: a pattern mate whose two layouts do not line up, its
  // worst hole's distance in mm (0 otherwise; docs/assemblies/solver.md
  // #pattern-mates), which its `error` quotes.
  double misalignedMm = 0.0;
  bool operator==(const Mate&) const = default; // as Occurrence's
};

// Whether a mate's last solve left it in error. A joint held apart carries
// its `error` too, saying so, and is a check that failed rather than a
// solve that did (docs/assemblies/solver.md#holding-mates).
[[nodiscard]] inline bool MateErrored(const Mate& m) {
  return !m.error.empty() && m.hold != HoldState::HeldApart;
}

// A ROUTE (docs/assemblies/routing.md): a hose, a cable or a hard line run
// between parts. Like a mate it is an object of the assembly, reached through
// occurrences; it is solved after the mates, so it follows them, and it
// WRITES an ordinary part (`partId`, placed once at `occurrenceId`, fixed at
// identity) whose bodies are the run -- what the BOM, mass, clash, drawings
// and exports read with no change.
//
// A node is a STOP -- a Frame of a part (`at.anchor.frameId`), the run
// passing through its origin along its Z: a port at an end, a clip in the
// middle -- or a VIA point, `pointMm` in the part coordinates of
// `at.occurrenceId` (through `at.innerPath`), with no direction.
enum class RouteNodeKind { Stop, Via };
struct RouteNode {
  uint64_t id = 0;  // stable within the route
  std::string name; // optional
  RouteNodeKind kind = RouteNodeKind::Stop;
  Connector at;            // a stop's frame; a via's occurrence and path
  glm::dvec3 pointMm{0.0}; // a via's point, part coordinates
  // A SOFT via (docs/assemblies/routing.md#soft-via-points): the run passes
  // within this of `pointMm`, where it bends least, rather than through it.
  // 0 = a via the run passes through.
  double radiusMm = 0.0;
  // v279: a stop free to turn within `swivelDeg` of its frame's Z
  // (cone; or about one axis of its frame when `about` is "x" or "y",
  // up to 180 degrees).
  double swivelDeg = 0.0;
  std::string about; // "", "x", "y"
};

// One span's length on a hose or cable (docs/assemblies/routing.md
// #flexible-routes): between two consecutive stops (`from`, `to`: node ids),
// stated as `slackPct` or `lengthMm`.
struct RouteSpan {
  uint64_t from = 0, to = 0;
  std::optional<double> slackPct;
  std::optional<double> lengthMm;
  bool operator==(const RouteSpan&) const = default;
};

// A section stated in full, when a route names no library type.
struct RouteSectionSpec {
  double odMm = 0.0;
  double wallMm = 0.0;
  std::optional<double> minBendRadiusMm;
  std::optional<double> minBendRatio;
  std::optional<double> formerRadiusMm;
  std::optional<double> kgPerM;
  std::string material;
  bool operator==(const RouteSectionSpec&) const = default;
};

// One wire of a loom (docs/assemblies/routing.md#wires-and-bundles): a
// circuit between two ENDS of the route's tree (`from`, `to`: node ids of
// leaves). Its section is a library wire type (`type`), or stated: `odMm`
// (insulated) and `kgPerM`, with `gaugeMm2` beside them.
struct RouteWire {
  std::string name; // the circuit, unique in the route
  uint64_t from = 0, to = 0;
  std::string type; // a wire type; "" = stated below
  double odMm = 0.0;
  std::optional<double> gaugeMm2;
  std::optional<double> kgPerM;
  std::string colour;     // free text, as a harness drawing writes it
  std::string partNumber; // what to order it as
  bool operator==(const RouteWire&) const = default;
};

struct Route {
  uint64_t id = 0;  // stable, shares the assembly's id counter
  std::string name; // display label; the route part is named after it
  RouteKind kind = RouteKind::Rigid;
  std::vector<RouteNode> nodes; // in order along the run
  std::string type;             // a route type; "" = `section` in full
  RouteSectionSpec section;
  // How long a hose or cable is (docs/assemblies/routing.md#flexible-routes):
  // `slackPct` longer than its taut shape, or a cut length `fixedLengthMm`
  // that does not change when its ends move; neither = taut. A rigid line's
  // length is its bends', so it takes neither.
  std::optional<double> slackPct;
  std::optional<double> fixedLengthMm;
  // The longest run between two stops a clip_spacing check allows; unset,
  // the check is not made.
  std::optional<double> maxUnsupportedMm;
  // The least gap the run's tube keeps to every other body; unset, the
  // clearance check is not made (route_report measures it,
  // docs/assemblies/routing.md#clearance).
  std::optional<double> clearanceMm;
  // v293 (docs/assemblies/routing.md#routes-keep-clear-of-each-other): a
  // route keeping a clearance yields to the routes solved before it --
  // those that do not steer, then higher `priority`, then lower id -- and
  // is not measured against the routes it is bundled with (either names
  // the other here, or the two pass through one stop).
  int priority = 0;
  std::vector<uint64_t> bundledWith;
  // The tree (docs/assemblies/routing.md#branching): pairs of node ids, one
  // per segment. Empty: the chain of `nodes` in order.
  std::vector<std::pair<uint64_t, uint64_t>> segments;
  // v279: per-span lengths, between consecutive stops on one branch.
  std::vector<RouteSpan> spans;
  // A loom's wires, the sleeve over them (a library sleeve type) and the
  // bundle's fill (unset: 0.75). A cable with wires takes its diameter, its
  // bend and its mass from them, not from a type or a stated section.
  std::vector<RouteWire> wires;
  std::string sleeve;
  std::optional<double> fill;
  uint64_t partId = 0;       // the part slot it writes
  uint64_t occurrenceId = 0; // that part's placement here
  // v288: the OTHER HAND of route `route`
  // (docs/assemblies/routing.md#a-routes-other-hand): its definition is the
  // source's, its nodes reflected about the plane (a point and a normal,
  // assembly frame) and each stop re-resolved on the Frame standing at its
  // reflection -- re-derived before every solve (route::DeriveMirror).
  struct Mirror {
    uint64_t route = 0;
    glm::dvec3 originMm{0.0};
    glm::dvec3 normal{0.0};
    bool operator==(const Mirror&) const = default;
  };
  std::optional<Mirror> mirrorOf;

  // Transient (never saved; the way a mate's error is). `error`: why it does
  // not build at this pose -- its part keeps the last good run. `solved`:
  // the last solve. `solvedKey`: the hash of what that solve read (its
  // content and every node's resolved frame); unchanged, nothing is solved
  // or written. `solvedFieldKey`: with a clearance, the hash of the bodies
  // in the box that solve could read (route::Leaves::Key over
  // Solved::reads). `writtenStamp`: its part's save stamp after the last
  // write.
  std::string error;
  std::shared_ptr<const route::Solved> solved;
  uint64_t solvedKey = 0;
  uint64_t solvedFieldKey = 0;
  uint64_t writtenStamp = 0;
  // The run its part held as the project saved it, per branch, taken while
  // the part read saved (ui::SyncRoutes): a solve landing within SameRun's
  // nanometre of it writes those bits, so a run moved away and back reads
  // as saved (docs/assemblies/routing.md#a-saved-solution).
  struct SettledBranch {
    std::vector<glm::dvec3> points, tangents;
    std::optional<double> massG;
  };
  std::shared_ptr<const std::vector<SettledBranch>> settled;
  // Transient: the runs it had lately, each with the keys it was solved at
  // (`solvedKey`, `solvedFieldKey`), the latest first (ui::SyncRoutes). A
  // pose seen before -- a mate driven back, an undo -- resolves within
  // those keys' nanometre and takes that run as it keeps its last one, so
  // its part is written with the bits it held then and regenerates from
  // its cache (docs/assemblies/routing.md#a-pose-seen-before).
  struct Recent {
    std::shared_ptr<const route::Solved> run;
    uint64_t key = 0, fieldKey = 0;
  };
  std::vector<Recent> recent;

  const RouteNode* FindNode(uint64_t nodeId) const {
    for (const RouteNode& n : nodes)
      if (n.id == nodeId)
        return &n;
    return nullptr;
  }
};

// A spring or a damper between two occurrences (docs/assemblies/README.md
// #springs, v294). Like a route it WRITES an ordinary part (`partId`,
// placed once at `occurrenceId`, fixed): a helix and a pipe of the wire,
// or a damper's body and rod, in the part's own frame -- its origin at end
// a, its Z toward end b -- and the solve places the occurrence there and
// rewrites the part when the length moves. The BOM, STEP and renders read
// it with no change. The law and the ends are core/Spring.h. A torsion
// spring (v298) acts at a revolute or cylindrical mate instead of between
// two ends: a moment about its axis.
enum class SpringKind { Spring, Damper, Torsion };
// One end: a Frame of a part (`at.anchor.frameId`), or -- with `pointMm` --
// a point in the part coordinates of `at.occurrenceId` (through
// `at.innerPath`).
struct SpringEnd {
  Connector at;
  std::optional<glm::dvec3> pointMm;
};
struct SpringTableRow {
  double lengthMm = 0.0, forceN = 0.0;
  bool operator==(const SpringTableRow&) const = default;
};
struct Spring {
  uint64_t id = 0;  // stable, shares the assembly's id counter
  std::string name; // display label; its part is named after it
  SpringKind kind = SpringKind::Spring;
  SpringEnd a, b;
  // A spring: force = preloadN + rate (freeLength - length), positive
  // pushing the ends apart; or its table, read linearly. Its coil: the
  // wire, the MEAN coil diameter and the number of coils (solid at
  // coils x wire).
  double freeLengthMm = 0.0;
  std::optional<double> rateNPerMm;
  std::vector<SpringTableRow> table;
  double preloadN = 0.0;
  double wireDMm = 0.0, coilDMm = 0.0, coils = 0.0;
  // A damper: force = -damping x stroke speed; its body (bottomed at its
  // length) and its rod (as long as the body, out at twice it).
  double dampingNsPerMm = 0.0;
  double bodyDMm = 0.0, bodyLengthMm = 0.0, rodDMm = 0.0;
  std::optional<double> maxLengthMm;
  // A torsion spring: on mate `mateId` (a revolute or a cylindrical; `a`
  // and `b` unset), moment = preloadNmm + rate (freeAngle - angle), N*mm
  // about the mate's axis (a's connector Z) turning b, positive driving the
  // mate's rotation up. `angle` is that rotation. Angles in degrees, as
  // they are stated. Its coil is wireDMm, coilDMm, coils, wound about the
  // axis at the hinge.
  uint64_t mateId = 0;
  std::optional<double> rateNmmPerRad;
  double freeAngleDeg = 0.0;
  double preloadNmm = 0.0;
  std::optional<double> minAngleDeg, maxAngleDeg;
  std::string material;      // a library slug; "" = none (unweighed)
  uint64_t partId = 0;       // the part slot it writes
  uint64_t occurrenceId = 0; // that part's placement here

  // Transient (never saved), set by each sync (ui::SyncSprings): why it
  // does not stand, its length now, where its ends resolved (each a
  // top-level occurrence and a point in its placement coordinates), the
  // length its part is built at, and its part's save stamp after the last
  // write.
  std::string error;
  double lengthMm = std::numeric_limits<double>::quiet_NaN();
  bool endsResolved = false;
  uint64_t endOccA = 0, endOccB = 0;
  glm::dvec3 endLocalA{0.0}, endLocalB{0.0};
  // A torsion spring's: the mate's two connector frames in their
  // placements' coordinates, and its angle now (radians).
  glm::dmat4 endFrameA{1.0}, endFrameB{1.0};
  double angleRad = std::numeric_limits<double>::quiet_NaN();
  double builtLengthMm = 0.0;
  uint64_t writtenStamp = 0;
};

namespace opening {
struct Report; // core/Opening.h
}

// What passes through an opening: a route of this assembly (a tree's one
// `branch`, by its index in the solve's branches, or all of it), or a placed
// part -- or a sub-assembly, for everything in it.
struct OpeningThrough {
  uint64_t route = 0;
  std::optional<size_t> branch;
  uint64_t occurrenceId = 0; // when `route` is 0
  std::vector<uint64_t> innerPath;
  bool operator==(const OpeningThrough&) const = default;
};

// An OPENING (docs/assemblies/routing.md#openings): a hole in a panel where
// something passes through it, sized to what passes with a gap round it. An
// object of the assembly like a route, in the same id space, snapshotted by
// assembly undo; solved after the mates and the routes, and written into
// the panel's part as its Opening feature (ui::SyncOpenings).
struct Opening {
  uint64_t id = 0;
  std::string name;
  // The panel: the occurrence that places it (a part, or with `panelPath`
  // a part inside a sub-assembly), and in a part of several bodies the one
  // cut, by the id of the feature that created it (0: the one crossed).
  uint64_t panelOccurrence = 0;
  std::vector<uint64_t> panelPath;
  uint64_t panelBody = 0;
  std::vector<OpeningThrough> through;
  // The gap left all round. Unset: a route's own clearance_mm; with
  // neither stated it is refused.
  std::optional<double> clearanceMm;
  // Unset: round for a route, outline for a part.
  std::optional<OpeningShape> shape;
  // Two outlines of one panel with less material between them are made
  // one. Unset: twice the panel's thickness there.
  std::optional<double> minWebMm;
  // A motion study of this assembly (its id; 0: none): the cut passes what
  // passes at every pose of it as well as where things stand
  // (docs/assemblies/routing.md#an-opening-over-a-motion).
  uint64_t study = 0;
  std::optional<OpeningAllowance> allowance;

  // Transient (never saved). `error`: why it does not solve where things
  // now stand -- the feature keeps its last outline. `solvedKey`: the hash
  // of what its last solve read; unchanged, nothing is solved or written.
  // `report`: that solve's crossings, outlines and checks.
  std::string error;
  uint64_t solvedKey = 0;
  std::shared_ptr<const opening::Report> report;
};

// A weld or a braze makes the two one piece (a weldment): what the BOM and an
// assembly study read. A bond, a press fit, a clamp and a clip hold without
// that.
[[nodiscard]] inline bool JointFuses(JointKind k) {
  return k == JointKind::Weld || k == JointKind::Braze;
}

// One occurrence's displacement within an exploded view (A4): a world-space
// offset, scaled by the transient explode factor at render time.
struct ExplodeStep {
  uint64_t occurrenceId = 0;
  glm::dvec3 offset{0.0};                // world space, at factor 1.0
  std::array<std::string, 3> offsetExpr; // per coordinate; "" = a literal
  // v130: a moving part INSIDE a flexible placement, named as a mate is
  // ({path, mate}, Relation::mateAPath): `path` is [the placement] and
  // `occurrenceId` the sub-assembly's id for the part. Empty = an occurrence
  // of this document. Its offset adds to the placement's own step.
  std::vector<uint64_t> path;
};

// A named, persistent exploded view (A4). PURE VIEW STATE: applying it never
// touches occurrence transforms, mates, or the solve — the offset composes
// into the rendered instance transform only, so a saved exploded view cannot
// corrupt placements by construction. The active view + factor are transient
// (AppState), not stored.
struct ExplodedView {
  uint64_t id = 0;                // stable, shares the assembly's id counter
  std::string name;               // display label (cosmetic)
  std::vector<ExplodeStep> steps; // at most one per {path, occurrence}
};

// A relation couples two mates' degrees of freedom
// (docs/assemblies/relations.md): dofB = ratio * dofA + phase. The kind
// is a label and a unit convention on that one equation — a gear is
// rotation-to-rotation with ratio -zA/zB, a rack is the pinion's rotation to
// the rack's slide with the pitch radius as ratio (mm per radian), a screw
// is one cylindrical mate's own rotation to its own offset (pitch / 2pi),
// and linear is slide-to-slide or turn-to-turn. Enforced by propagation in
// a mate tree and as a residual row inside a loop.
// gear:  rotation -> rotation, ratio -zA/zB (meshing teeth reverse)
// chain: rotation -> rotation, ratio +zA/zB (a chain or a belt does NOT)
// rack:  rotation -> offset, ratio = pitch radius (mm per radian)
// screw: one cylindrical mate's rotation -> its own offset, pitch/2pi
// linear: offset -> offset or rotation -> rotation, unitless; or across
//        kinds, mm per radian or radians per mm (stated with its unit)
// cam:   rotation -> offset OR rotation through a LIFT TABLE, not a ratio
//        (v102: a follower may turn — a rocker, a pallet fork)
// freewheel: rotation -> rotation that drives ONE way and slips the other
//        (v104, docs/assemblies/relations.md#freewheel):
//        b = ratio * a + phase + lead
// click: ONE mate's DOF that may only travel one way — a pawl (v105)
// worm:  rotation -> rotation on crossed axes, ratio +-starts/teeth with the
//        sign from the worm's hand and where it sits (v146,
//        docs/assemblies/relations.md#worm)
// linear_n: sum of coefficient * dof over SEVERAL mates = constant (v171,
//        docs/assemblies/relations.md#relations-over-several-mates)
// epicyclic: Willis over {sun, ring, carrier}, stored as that linear_n
//        relation with the tooth counts it came from (and, for stepped
//        planets, the planet's two counts)
// planet: a planet's own turn on its carrier, over {sun, carrier, planet}
// intermittent: rotation -> rotation OR offset that steps ONCE per period of
//        a, during a window, and stands still otherwise: a carry, a Geneva
//        (v174, docs/assemblies/relations.md#intermittent)
// contact: rotation -> offset OR rotation through the GEOMETRY of the cam
//        and the follower: the follower stands where it first touches the
//        cam (v197, docs/assemblies/relations.md#contact)
enum class RelationKind {
  Gear,
  Rack,
  Screw,
  Linear,
  Chain,
  Cam,
  Freewheel,
  Click,
  Worm,
  LinearN,
  Epicyclic,
  Planet,
  Intermittent,
  Contact,
  // Two inputs, one driven DOF (v301,
  // docs/assemblies/relations.md#relations-with-two-inputs): directed, so
  // they drive forward only and a loop of drives through them is refused.
  Sum,
  Table2D
};
enum class MateDof { Rotation, Offset };

namespace contact {
struct Model;
}
namespace cammech {
class PreparedMotion;
}

// One member of a relation over several mates (v171): the relation is
// sum(coefficient * dof) = constant, the constant held in Relation::phase.
// An epicyclic's terms are {sun, ring, carrier} in that order and a
// planet's {sun, carrier, planet} — the member a walk solves for last is
// the last; `teeth` is the member's tooth count
// where the kind has one (0 for a carrier, and for every linear_n term).
struct RelationTerm {
  uint64_t mate = 0;
  std::vector<uint64_t> path; // as Relation::mateAPath reads
  MateDof dof = MateDof::Rotation;
  ExprValue coefficient{1.0};
  int teeth = 0;
};

struct Relation {
  uint64_t id = 0;  // stable, shares the assembly's id counter
  std::string name; // display label (cosmetic)
  RelationKind kind = RelationKind::Gear;
  uint64_t mateA = 0;
  uint64_t mateB = 0; // may equal mateA (a screw)
  // v129: a mate is named by {path, mate}. The path is the occurrence ids
  // from this document down to the FLEXIBLE placement whose sub-assembly
  // holds the mate, and the id is that sub-assembly's; empty = a mate of
  // this document. An engine's chain drives the pump camshaft's own mate.
  std::vector<uint64_t> mateAPath;
  std::vector<uint64_t> mateBPath;
  MateDof dofA = MateDof::Rotation;
  MateDof dofB = MateDof::Rotation;
  ExprValue ratio{-1.0};
  // In dofB's unit (radians or mm); its expression in degrees for a turn, as
  // every angle expression is. A relation over several mates' constant.
  ExprValue phase;
  // Cam only (v88): the lift profile, as (angle in DEGREES, lift in the
  // FOLLOWER's unit — mm for a slide, DEGREES for a turn, v102) rising by
  // angle and spanning one full turn. Stored as authored; the solve converts
  // a turn's degrees where it reads them (RelationValue, the loop row).
  // Interpolated by a periodic monotone cubic (Hermite, Fritsch-Carlson
  // limited tangents), so the follower's motion has a continuous slope and
  // never overshoots the table — the loop solver differentiates this
  // numerically, and a table read as a polyline would hand it a Jacobian
  // that jumps at every sample.
  //
  // A cam is the one relation that is NOT invertible: many angles give the
  // same lift, so propagation runs forward only and the reverse direction is
  // refused rather than picking a branch.
  std::vector<std::pair<double, double>> lift;
  // An expression per lift entry {angle, lift}, "" for a literal: empty, or
  // as long as `lift`. Whatever replaces the table replaces this with it.
  std::vector<std::array<std::string, 2>> liftExpr;
  // Freewheel only (v104): the direction b is DRIVEN in (+1 or -1), and
  // `lead`, how far b has run ahead of the input's drive line in b's unit.
  // A freewheel's pose depends on history, and `lead` is all of it: it only
  // ever grows in the `drives` direction, and propagation keeps
  // b = ratio * a + phase + lead exact by updating it — so propagating
  // again changes nothing, and the document (and its undo snapshots)
  // carry the history with the mates.
  int drives = 1;
  double lead = 0.0;
  // A freewheel's TEETH (v105): with a count, it re-engages only where teeth
  // meet, so the drive line stands at the notch at or behind `lead` and the
  // input travels up to a pitch before it drives again — a ratchet's dead
  // band. `ride` is what riding over them lifts: whenever the clutch stands
  // off its notch the named DOF is raised by the whole `rideAmount`, and
  // seated at a notch by nothing. It is applied after the walk, so it ADDS
  // to whatever drove that DOF
  // (generators/watch/README.md#keyless-works-and-winding).
  int teeth = 0;
  double rideAmount = 0.0;
  uint64_t rideMate = 0;
  MateDof rideDof = MateDof::Offset;
  double rideApplied = 0.0; // what the last pass added, to take back
  uint64_t threadPart = 0, threadFeature = 0; // authoritative screw thread
  // A gear's or a chain's tooth counts (v171), when its ratio was derived
  // from them: 0 = a bare ratio. `internal` is a gear meshing INSIDE a ring
  // (a planet in its ring), which turns the same way: ratio +teethA/teethB.
  int teethA = 0, teethB = 0;
  bool internal = false;
  // linear_n, epicyclic and planet (v171): the members, and mateA/mateB are
  // unused (0). `phase` is the relation's constant.
  std::vector<RelationTerm> terms;
  // An epicyclic's STEPPED planets (v242): each planet is two gears on one
  // shaft, the one with `planetTeethSun` meshing the sun and the one with
  // `planetTeethRing` the ring, so Willis reads
  // zs*sun + zr*(zp1/zp2)*ring - (zs + zr*zp1/zp2)*carrier = constant
  // (docs/assemblies/relations.md#stepped-planets). Both 0: simple planets,
  // one gear meshing both.
  int planetTeethSun = 0, planetTeethRing = 0;
  // Intermittent only (v174): b advances `step` (the FOLLOWER's unit,
  // DEGREES for a turn, mm for a slide, as a cam's lift) once per
  // `periodDeg` of a, during the window [startDeg, startDeg + durationDeg)
  // of each period, and stands still for the rest. `slots` > 0 is an
  // external Geneva's exact law over the window (step -360/slots, window
  // 180 - 360/slots, both derived); 0 is a uniform step, a gear-driven
  // carry. A pure function of a — the count is in a's turns, so nothing
  // here is history. `table` (v184), when not empty, is the law over the
  // window as (driver fraction, step fraction) points from (0, 0) to
  // (1, 1), both monotone, linear between them: a follower that keeps to
  // a driver's face, as an escape wheel to its pallet's impulse face.
  struct Intermittent {
    ExprValue step;
    ExprValue periodDeg{360.0};
    ExprValue startDeg;
    ExprValue durationDeg;
    int slots = 0;
    std::vector<std::pair<double, double>> table;
  } intermittent;
  // Cam only (v197): the lift read from a CamProfile feature of a part on
  // every solve instead of `lift` — the cam relation follows the motion the
  // cam was cut for (docs/modeling/cam-profiles.md). 0 = `lift` governs.
  uint64_t profilePart = 0, profileFeature = 0;
  // Contact only (v197, docs/assemblies/relations.md#contact). The cam and
  // the follower occurrences (0 = derived: the side of mate a, and of mate
  // b, that is not rigid with the other mate's base); the body of each
  // when its part has several (the feature id that created it, 0 = the
  // one body); and the sense q of mate b moves in to reach the cam, +1 or
  // -1 — derived once from gravity where the relation is made, and stored
  // so a file re-solves to the same placement.
  uint64_t camOccurrence = 0, followerOccurrence = 0;
  uint64_t camBody = 0, followerBody = 0;
  int toward = 0;
  // A ROLLER on its own pin (v299,
  // docs/assemblies/relations.md#a-roller-on-its-own-pin): the revolute or
  // cylindrical mate it turns on (0 = none: the follower touches itself).
  // The relation then also turns that pin, rolling without slip, and
  // `rollerPhase` (radians) is the pin's value where the rolling law reads
  // zero, set where the relation is made so adding it moves nothing.
  uint64_t rollerMate = 0;
  double rollerPhase = 0.0;
  // A follower CAPTIVE in a groove (v299,
  // docs/assemblies/relations.md#grooves-barrel-and-face-cams): the pose it
  // stood in, free between two walls, when the relation was made -- a's
  // value and b's (radians or mm). It picks the wall the follower rests
  // on, the one it reaches first moving `toward` from there.
  bool grooved = false;
  double grooveA = 0.0, grooveB = 0.0;
  // Transient, set by the solve: the contact relation's geometry and table
  // (cached on the geometry, never in the file), and the cam relation's
  // motion read from its CamProfile.
  std::shared_ptr<const contact::Model> contactModel;
  std::shared_ptr<const cammech::PreparedMotion> profileMotion;
  // A relation with two inputs (v301): terms are [x, y, driven]. A sum's
  // coefficients are (cx, cy, -1) and its constant -phase, so it is
  // linear_n's equation read one way; a table's coefficients are unused and
  // its value is `table2d`'s.
  //
  // `table2d` holds the grid as authored: each axis in its input's unit
  // (DEGREES for a turn, mm for a slide) and the values in the driven
  // DOF's, `values[i * y.size() + j]` at (x[i], y[j]). A PERIODIC axis
  // (a turning input only) spans one turn, 0 <= x < 360, and wraps.
  struct Table2D {
    std::vector<double> x, y;
    std::vector<double> values;
    bool periodicX = false, periodicY = false;
  } table2d;
  bool HasTerms() const {
    return kind == RelationKind::LinearN || kind == RelationKind::Epicyclic ||
           kind == RelationKind::Planet || kind == RelationKind::Sum ||
           kind == RelationKind::Table2D;
  }
  // Two inputs driving terms.back() forward only (v301).
  bool TwoInputs() const {
    return kind == RelationKind::Sum || kind == RelationKind::Table2D;
  }
  std::string error; // set by the solve: a mate gone, a DOF missing
  // Transient too: a relation over several mates that the solve had to
  // complete by holding a member nothing drove ("ring (mate 7) held where it
  // stands"). Empty when every member it needed was driven.
  std::string held;
  // ...and which terms those were: a loop pass PINS them where propagation
  // held them, or its least squares would spread the turn over every member
  // and disagree with the tree.
  std::vector<size_t> heldTerms;
};

// Where an intermittent relation puts b (in b's unit as the solve holds it:
// radians for a turn, mm for a slide) for a at `aRad`, phase excluded
// (docs/assemblies/relations.md#intermittent). `IntermittentLaw` is the
// window's 0..1 progress at fraction t of it.
double IntermittentLaw(const Relation::Intermittent& i, double t);
// Why `table` is not an intermittent law (empty when it is): at least two
// points, from (0, 0) to (1, 1), the driver's fractions rising and the
// step's never falling.
std::string
IntermittentTableError(const std::vector<std::pair<double, double>>& table);
double IntermittentValue(const Relation& r, double aRad);

// A table_2d relation (docs/assemblies/relations.md#a-table-over-two-inputs).
// Why the table is not one (empty when it is): each axis at least two
// points, strictly rising; a periodic one inside [0, 360); x.size() *
// y.size() finite values.
std::string Table2DError(const Relation::Table2D& t);
// The driven value at inputs (x, y), all in the solve's units (radians for
// a turn, mm for a slide; `turnX`, `turnY`, `turnOut` say which), and its
// partial derivatives in those units. Separable cubic Hermite with
// three-point tangents: exact for a function quadratic in each input.
// Outside a non-periodic axis the end cell is extended linearly, and
// `*outside` (when given) names the input that is out: the loop solver
// differentiates across the edge, the relation reports it.
double Table2DValue(const Relation::Table2D& t, bool turnX, bool turnY,
                    bool turnOut, double x, double y, double* dx = nullptr,
                    double* dy = nullptr, int* outside = nullptr);

// The lift a cam profile gives at `angleRad`, and its slope (mm per radian).
// Periodic over one turn: the table wraps, so a crank turning past 360 sees
// the same profile again. An empty table is a zero lift.
double CamLift(const std::vector<std::pair<double, double>>& table,
               double angleRad, double* slopeOut = nullptr);

// A mate a motion study HOLDS at a value for its run (v289,
// docs/assemblies/README.md#holding-a-second-mate): a rack at full lock
// while the wheel heaves, written and held on the run's copy as a
// configuration's hold is, so a study needs no configuration made for it.
struct MotionHold {
  uint64_t mate = 0;
  std::vector<uint64_t> path; // as MotionStudy::driverPath
  MateDof dof = MateDof::Rotation;
  double value = 0.0; // radians or mm, the DOF's own unit
};

// A motion study (v87, docs/assemblies/README.md#motion-studies): ONE mate's
// degree of freedom driven from `from` to `to` in `samples` steps, the assembly
// solved at each, and every occurrence pair checked for a clash. The definition
// is persisted; the samples and the collision table are not — they are a
// product of running it, like a FEM result.
//
// "The animation is the deliverable": a crank turned through 720 degrees
// with sixteen pistons following is the thing a W16 exists to show, and it
// is worthless unless every one of those poses has been checked. So the
// check is part of the definition, not a separate verb someone has to know
// to run.
struct MotionStudy {
  uint64_t id = 0;         // stable, shares the assembly's id counter
  std::string name;        // display label (cosmetic)
  uint64_t driverMate = 0; // the mate whose DOF is driven
  // v129: the flexible placement the driver mate is inside; empty = a mate
  // of this document (Relation::mateAPath says how a path reads).
  std::vector<uint64_t> driverPath;
  MateDof driverDof = MateDof::Rotation;
  // Range in the DOF's own unit: RADIANS for a rotation, mm for an offset —
  // the same unit `set_mate` takes, so nothing here converts. The RPC takes
  // degrees for a rotation and converts once, at the boundary.
  // Their expressions are in degrees for a rotation, as every angle
  // expression is.
  ExprValue from;
  ExprValue to;
  ExprInt samples{48}; // poses, `to` inclusive; 720 degrees at 15 = 49
  bool checkClash = true;
  // "mesh" (the default: triangles, the speed a sweep needs) or "exact"
  // (the boolean, at a boolean's price, for a final gate).
  std::string clashMode = "mesh";
  // The mesh check's deflection, mm (v167): 0 derives it per body, 0.2% of
  // its bounding diagonal. A mechanism whose running gaps are finer than
  // that (print-in-place gears at 0.1 mm a side, where a 100 mm ring meshes
  // at 0.2 mm) says so here, or its triangles are coarser than the gap they
  // decide. Mesh mode only.
  ExprValue clashDeflectionMm;
  // The configuration the study runs under (v128): an id, or 0 for the BASE
  // (no configuration); unset = whichever is active when it runs. A study
  // that measures "full load" has to SAY full load, or it measures whatever
  // the last person left switched on — and one that must run with nothing
  // held has to be able to say "base", which is why unset and 0 differ.
  std::optional<uint64_t> configuration;
  // v179: how many times a step may be halved where a free joint
  // coordinate jumps between samples (docs/assemblies/README.md#branch-jumps):
  // the default goes down to a 64th of the driver's step. 0 judges each
  // step as it is, refining nothing.
  static constexpr int kDefaultMaxRefine = 6;
  static constexpr int kMaxMaxRefine = 12;
  int maxRefine = kDefaultMaxRefine;
  // v289: other mates held at a value for the run.
  std::vector<MotionHold> holds;
};

// Why `study`'s clash_deflection_mm cannot stand, or empty when it can: it
// must be a finite positive number of millimetres, and it means something
// only to the mesh check, so an exact study that carries one is refused
// rather than quietly ignoring it. One rule for the RPC and the loader.
std::string MotionStudyDeflectionProblem(const MotionStudy& study);

// A CLEARANCE the designer declared, as an assembly saved before v160 holds
// it. It loads, and is moved into the project's requirements on open
// (docs/requirements/README.md#clearance-assertions): a declared clearance
// is a clearance requirement now, and an assembly writes none.
//
// The drone's `verify()` says "prop tip to arm is at least 2 mm" in a python
// script, and so does the engine's, and the clamp's. That is design intent
// living outside the design: nobody who opens the document can see it, the
// GUI cannot break it, and editing a plate thickness re-checks nothing. A
// number a script asserts once is not a constraint — it is a reading somebody
// took.
//
// DECLARED, NOT DETECTED. The assertion names its two subjects and its floor
// in the designer's own terms; nothing here infers what they meant from the
// geometry. vcad's snap-fit pack draws the same line and says why — automatic
// detection of the beam "is not attempted; the designer declares the beam and
// the arithmetic is enforced" — because inferred intent is wrong at exactly
// the edges that matter, which is where a checker starts disagreeing with the
// person using it.
struct ClearanceAssertion {
  uint64_t id = 0;  // stable, shares the assembly's id counter
  std::string name; // what this clearance IS ("prop tip to arm")
  // The two subjects, as TOP-LEVEL OCCURRENCE IDS — the same key a mate
  // stores, and for the same reason. A stored name would repoint silently
  // when an occurrence is renamed and break when one is deleted; an id does
  // neither. An id that no longer resolves is UNVERIFIABLE, which is the
  // honest answer and the one a name cannot give.
  uint64_t a = 0;
  uint64_t b = 0;
  double minMm = 0.0; // the floor that must hold
  // "mesh" (triangles, and the question is usually millimetres not microns)
  // or "exact". Mesh carries a tolerance, and verification SUBTRACTS it
  // rather than trusting the distance flat — the drone's gap() already does
  // this by hand, because each mesh can err its own way.
  std::string mode = "mesh";
  std::string why; // why this number, in the designer's words. Optional.

  // The last verification, so listing is cheap and staleness is visible
  // without re-running a sweep. `checkedVersion` is the assembly version the
  // answer was taken at: not equal to the current one means STALE, which is
  // neither a pass nor a failure — the W2 rule, one level up.
  std::string verdict;     // "" (never), "holds", "violated", "unverifiable"
  double measuredMm = 0.0; // what it was when last checked
  // What the answer was an answer ABOUT: a hash of the two subtrees' placed
  // geometry. Not equal to the current one means STALE, which is neither a
  // pass nor a failure.
  //
  // Content, deliberately, and not the assembly's version counter. Fifteen
  // mutators bump that counter and a post-load placement pass is one of them,
  // so every assertion would read stale on open and after every unrelated
  // edit — crying wolf, which costs what a false pass costs. A counter also
  // means nothing across files, and this codebase has already paid once for
  // treating a document version as an identity (ee247f9). A hash of the
  // placement travels, and is silent when nothing that matters moved.
  uint64_t checkedKey = 0;
  std::string note; // why it could not be checked, when it could not
};

// An assembly document: an ordered list of occurrences that *place* the bodies
// of other parts by explicit transform, plus the mates that constrain them
// (re-solved over non-`fixed` occurrences by a placement pass). A
// distinct document kind from a part's feature-list Document — an occurrence
// references another part, which Feature/RegenContext (same-document only)
// cannot reach, so an assembly regenerates by a placement pass, not by
// executing features.
namespace fem {
struct OldStudies;
} // namespace fem
namespace motion {
struct Result;
} // namespace motion
// The motion results an assembly carries, by study id (AssemblyDocument::
// MotionResult).
struct MotionResultCache;

// A mate_reactions request (core/MateReactions.h solves it;
// docs/assemblies/README.md#mate-reactions), here because an assembly keeps
// requests as reaction cases.
namespace reactions {

// A force and a moment at a point on an occurrence: the point in its part's
// coordinates (`pointMm`) or a mate anchor's origin (`anchor`). The vectors
// are in the assembly's frame, or with `inPart` in the part's, turning with
// it over a motion study.
struct LoadSpec {
  std::string name;
  uint64_t occurrence = 0;
  std::optional<glm::dvec3> pointMm;
  std::optional<Connector> anchor;
  glm::dvec3 forceN{0.0};
  glm::dvec3 momentNmm{0.0};
  bool inPart = false;
  // Connector has no ==: the anchors compare as they are written.
  bool operator==(const LoadSpec& o) const;
};

// A mate whose free degrees of freedom are held for the case: its reaction
// along them is the force or torque that holds it (a damper's slide).
struct HoldSpec {
  uint64_t mate = 0;
  bool operator==(const HoldSpec&) const = default;
};

struct Request {
  std::vector<LoadSpec> loads;
  bool gravity = false;          // each moving body's weight, -Z
  glm::dvec3 accelerationG{0.0}; // the assembly accelerating, in g
  std::vector<HoldSpec> hold;
  // v306: a steady speed of a motion study's driver, at most one of them
  // (rpm for a rotation's, mm/s for an offset's): each moving body's
  // inertia at that speed, read from its neighbouring samples
  // (docs/assemblies/README.md#inertia-at-a-driver-speed).
  std::optional<double> speedRpm, speedMmS;
  bool operator==(const Request&) const = default;
};

// What a mate carries, as one number (the mate_reaction requirement's
// words): |force|, the force across a's connector Z and along it, |moment|,
// the moment across Z and about it, and the force holding a held mate.
enum class Quantity { Force, Shear, Axial, Moment, Bending, Torque, Hold };

} // namespace reactions

// A reaction case (v285, docs/assemblies/README.md#reaction-cases): a named
// mate_reactions request the assembly keeps, solved on demand where the
// assembly stands or at one sample of a motion study's stored run. What a
// study load, a requirement and the panel read the mates' reactions from.
struct ReactionCase {
  uint64_t id = 0; // stable, shares the assembly's id counter
  std::string name;
  reactions::Request request;
  uint64_t motionStudy = 0; // 0: where the assembly stands
  size_t sample = 0;        // with motionStudy: the run's sample
  // v306: with motionStudy, instead of `sample`: the sample of the run
  // where `mate`'s `quantity` is largest, chosen when the case is solved
  // (docs/assemblies/README.md#worst-cases).
  struct Worst {
    uint64_t mate = 0;
    reactions::Quantity quantity = reactions::Quantity::Force;
    bool operator==(const Worst&) const = default;
  };
  std::optional<Worst> worst;
  // v307: the configuration the case is solved under -- the mates,
  // relations and occurrences that carry its loads (0 = the base). Unset:
  // on a motion study the study's, where the assembly stands the active one
  // (docs/assemblies/README.md#a-cases-configuration).
  std::optional<uint64_t> configuration;
  bool operator==(const ReactionCase&) const = default;
};

// One mate value a pose step sets
// (docs/assemblies/README.md#assembly-sequences): a revolute's or cylindrical's
// angle, a slider's or cylindrical's travel.
struct SequencePose {
  uint64_t mateId = 0;
  MateDof dof = MateDof::Rotation;
  ExprValue value; // degrees for a rotation, mm for an offset
};

// One step of an assembly sequence
// (docs/assemblies/README.md#assembly-sequences): the occurrences it places
// and the path they go home along -- one, or a GROUP that moves as one
// along one path -- or, with no occurrences, a POSE: mate values set, the
// assembly solved there, and every later step checked at it. Checked
// against every occurrence placed before it, not only its mate partner.
struct SequenceStep {
  std::vector<uint64_t> occurrences; // empty: a pose step
  std::vector<SequencePose> pose;    // a pose step's values
  // The way it moves going home, in the assembly's frame (unit). Unset: the
  // axis of the part's own cylinder that its mate seats, both ways tried
  // (a group's: its members' common one).
  std::optional<glm::dvec3> direction;
  // A point on the path's line, assembly frame. Unset: the cylinder's axis,
  // or the part's centre with an explicit direction.
  std::optional<glm::dvec3> origin;
  // The mate whose seat gives the default path; 0: the one mate joining it
  // to an occurrence placed before it.
  uint64_t mateId = 0;
  ExprValue distanceMm{-1.0}; // from its seat to where it starts; < 0: clear
  ExprValue turnDeg;          // turned about the path over it (a bayonet)
  bool thread = false;        // it goes on by its thread
  std::string note;           // what the step is, for a person
  bool IsPose() const { return occurrences.empty(); }
};

struct AssemblySequence {
  std::vector<SequenceStep> steps;
  // How much nearer faces come as made (check_insertion's allowance_mm).
  ExprValue allowanceMm;
  bool Empty() const { return steps.empty(); }
};

// One expression of an assembly that does not stand: it did not evaluate,
// or the value it gave cannot. Its owner keeps its last good value
// (docs/assemblies/README.md#numbers-that-are-expressions).
struct AssemblyExprProblem {
  std::string owner; // "mate 'Hinge'", "motion study 'Sweep'"
  uint64_t id = 0;   // the owner's id, 0 for the sequence
  std::string error;
};

// Mass with no body (v280, docs/assemblies/README.md#mass-items): held by
// an assembly beside its occurrences, in its id space and its undo. Where it
// is, one of: AT a point of the assembly; ON a part's occurrence (a point of
// its part, or a Frame of the part's origin plus an offset along its axes),
// moving with it; SPREAD over occurrences, each of whose mass is scaled by
// one factor, so their centres stay and their inertias carry it. A position
// is never assumed: a mass with no place cannot move a centre.
struct MassItem {
  enum class Place { At, On, Spread };
  uint64_t id = 0;
  std::string name;
  double massG = 0.0;
  MassBasis basis = MassBasis::Unset;
  std::string note;
  Place place = Place::At;
  // At: in the assembly's frame. On: in the part's frame, or along the
  // Frame's axes from its origin when `frameId` is set.
  glm::dvec3 positionMm{0.0};
  std::vector<uint64_t> occurrence; // On: the id chain it rides on
  uint64_t frameId = 0;             // On: a Frame feature of the part, or 0
  std::vector<std::vector<uint64_t>> spreadOver; // Spread: id chains
  // About its own point, in the frame it rides (the assembly's, the part's
  // or the Frame's), g mm^2; none = a point mass.
  std::optional<glm::dmat3> inertiaGmm2;
  bool operator==(const MassItem&) const = default;
};
// Why `item` cannot be held, or "": a name, a positive finite mass, a
// symmetric inertia, a place of its form (Spread naming something, On an
// occurrence). Whether the occurrences resolve is the caller's to check.
std::string MassItemRefusal(const MassItem& item);

// A mass group (v280, docs/assemblies/README.md#mass-groups): an id (in
// the assembly's id space: what a requirement names), a name and what it
// holds -- occurrences (an id chain each: a sub-assembly takes every leaf
// under it) and the assembly's own mass items by id. A leaf belongs to the
// group naming the occurrence nearest it up the tree, so the groups never
// share a leaf; what none holds is `ungrouped`, so the groups and it always
// sum to the total.
struct MassGroupMember {
  std::vector<uint64_t> occurrence; // an id chain, or empty for an item
  uint64_t item = 0;                // a mass item of this assembly, or 0
  bool operator==(const MassGroupMember&) const = default;
};
struct MassGroup {
  uint64_t id = 0;
  std::string name;
  std::vector<MassGroupMember> members;
  bool operator==(const MassGroup&) const = default;
};
// Why `groups` cannot be held, or "": a group with no name or two with one
// (or two with one id), a group with no member, a member that is neither or
// both, an occurrence or an item held twice. Whether the members resolve is
// the caller's to check.
std::string MassGroupsRefusal(const std::vector<MassGroup>& groups);

class AssemblyDocument {
public:
  // Every number that takes an expression, with who holds it ("mate
  // 'Hinge'", "motion study 'Sweep'") and its path in the assembly's JSON
  // ("mates[2].limits.rotation[1]"): the one walk evaluation, rename, the
  // delete refusal and the literals lint read.
  void VisitExprs(const std::function<void(const std::string& owner,
                                           const ExprSlot&)>& visit);
  // What the last assembly::EvaluateExprs found (transient).
  const std::vector<AssemblyExprProblem>& ExprProblems() const {
    return m_exprProblems;
  }
  void SetExprProblems(std::vector<AssemblyExprProblem> p) {
    m_exprProblems = std::move(p);
  }

  // The order its parts go together in, and how (v187; groups and poses
  // v188).
  const AssemblySequence& GetSequence() const { return m_sequence; }
  void SetSequence(AssemblySequence s) { m_sequence = std::move(s); }

  // The units this assembly is READ in — same rule and same storage
  // invariant as Document::Units (core/Units.h). The BOM's masses are the
  // reason an assembly needs its own: it is where they are shown.
  const units::System& Units() const { return m_units; }
  void SetUnits(const units::System& u) {
    m_units = u;
    MarkEdited();
  }

  const std::vector<Occurrence>& GetOccurrences() const {
    return m_occurrences;
  }
  std::vector<Occurrence>& GetOccurrences() { return m_occurrences; }
  size_t OccurrenceCount() const { return m_occurrences.size(); }

  // Appends an occurrence, assigning a fresh stable id (the caller-supplied
  // `id` is ignored/overwritten). Returns the assigned id.
  uint64_t AddOccurrence(Occurrence occ);

  // Removes the occurrence with this id; returns false if absent.
  bool RemoveOccurrence(uint64_t id);

  // Lookup by stable id; nullptr if absent.
  Occurrence* FindById(uint64_t id);
  const Occurrence* FindById(uint64_t id) const;

  const std::vector<Mate>& GetMates() const { return m_mates; }
  std::vector<Mate>& GetMates() { return m_mates; }
  size_t MateCount() const { return m_mates.size(); }

  // Appends a mate, assigning a fresh stable id from the SAME counter as
  // occurrences — ids are unique across the whole assembly, so an RPC/file/
  // error message naming "id 7" is unambiguous. Returns the assigned id.
  uint64_t AddMate(Mate mate);

  // Removes the mate with this id; returns false if absent.
  bool RemoveMate(uint64_t id);

  // Lookup by stable id; nullptr if absent.
  Mate* FindMateById(uint64_t id);
  const Mate* FindMateById(uint64_t id) const;

  const std::vector<ExplodedView>& GetExplodedViews() const {
    return m_explodedViews;
  }
  std::vector<ExplodedView>& GetExplodedViews() { return m_explodedViews; }

  // Appends an exploded view, assigning a fresh stable id from the shared
  // counter. Returns the assigned id.
  uint64_t AddExplodedView(ExplodedView view);

  // Removes the exploded view with this id; returns false if absent.
  bool RemoveExplodedView(uint64_t id);

  // Lookup by stable id; nullptr if absent.
  ExplodedView* FindExplodedViewById(uint64_t id);
  const ExplodedView* FindExplodedViewById(uint64_t id) const;

  // Relations (v83, docs/assemblies/relations.md): same id space and
  // the same add/remove/find discipline as mates and exploded views.
  const std::vector<Relation>& GetRelations() const { return m_relations; }
  std::vector<Relation>& GetRelations() { return m_relations; }
  size_t RelationCount() const { return m_relations.size(); }
  uint64_t AddRelation(Relation relation);
  bool RemoveRelation(uint64_t id);
  Relation* FindRelationById(uint64_t id);
  const Relation* FindRelationById(uint64_t id) const;

  // Motion studies (v87): the same id space and discipline.
  const std::vector<ClearanceAssertion>& GetAssertions() const {
    return m_assertions;
  }
  std::vector<ClearanceAssertion>& GetAssertions() { return m_assertions; }
  uint64_t AddAssertion(ClearanceAssertion a);
  bool RemoveAssertion(uint64_t id);
  ClearanceAssertion* FindAssertionById(uint64_t id);

  // Routes (docs/assemblies/routing.md): the same id space and discipline.
  const std::vector<Route>& GetRoutes() const { return m_routes; }
  std::vector<Route>& GetRoutes() { return m_routes; }
  uint64_t AddRoute(Route route);
  bool RemoveRoute(uint64_t id);
  Route* FindRouteById(uint64_t id);
  const Route* FindRouteById(uint64_t id) const;

  // Springs (docs/assemblies/README.md#springs): the same id space and
  // discipline.
  const std::vector<Spring>& GetSprings() const { return m_springs; }
  std::vector<Spring>& GetSprings() { return m_springs; }
  uint64_t AddSpring(Spring spring);
  // For the loader: keeps the spring's id.
  void RestoreSpring(Spring spring);
  bool RemoveSpring(uint64_t id);
  Spring* FindSpringById(uint64_t id);
  const Spring* FindSpringById(uint64_t id) const;

  // Openings (docs/assemblies/routing.md#openings): the same id space and
  // discipline.
  const std::vector<Opening>& GetOpenings() const { return m_openings; }
  std::vector<Opening>& GetOpenings() { return m_openings; }
  uint64_t AddOpening(Opening opening);
  bool RemoveOpening(uint64_t id);
  Opening* FindOpeningById(uint64_t id);
  const Opening* FindOpeningById(uint64_t id) const;

  // Assembly cuts (docs/assemblies/README.md#assembly-cuts): the same id
  // space and discipline. Restore keeps a saved id.
  const std::vector<AssemblyCut>& GetCuts() const { return m_cuts; }
  uint64_t AddCut(AssemblyCut cut);
  void RestoreCut(AssemblyCut cut);
  bool RemoveCut(uint64_t id);
  AssemblyCut* FindCutById(uint64_t id);
  const AssemblyCut* FindCutById(uint64_t id) const;

  const std::vector<MotionStudy>& GetMotionStudies() const {
    return m_motionStudies;
  }
  std::vector<MotionStudy>& GetMotionStudies() { return m_motionStudies; }
  uint64_t AddMotionStudy(MotionStudy study);
  bool RemoveMotionStudy(uint64_t id);
  MotionStudy* FindMotionStudyById(uint64_t id);
  const MotionStudy* FindMotionStudyById(uint64_t id) const;

  // Mass items (v280): the same id space and discipline.
  const std::vector<MassItem>& GetMassItems() const { return m_massItems; }
  std::vector<MassItem>& GetMassItems() { return m_massItems; }
  uint64_t AddMassItem(MassItem item);
  bool RemoveMassItem(uint64_t id);
  MassItem* FindMassItemById(uint64_t id);
  const MassItem* FindMassItemById(uint64_t id) const;
  // For the loader and undo: keeps the item's id.
  void RestoreMassItem(MassItem item);
  // Reaction cases (v285): the same id space and discipline.
  const std::vector<ReactionCase>& GetReactionCases() const {
    return m_reactionCases;
  }
  uint64_t AddReactionCase(ReactionCase c);
  bool RemoveReactionCase(uint64_t id);
  ReactionCase* FindReactionCaseById(uint64_t id);
  const ReactionCase* FindReactionCaseById(uint64_t id) const;
  // For the loader: keeps the case's id.
  void RestoreReactionCase(ReactionCase c);
  // Mass groups (v280): replaced whole.
  const std::vector<MassGroup>& GetMassGroups() const { return m_massGroups; }
  void SetMassGroups(std::vector<MassGroup> groups) {
    for (const MassGroup& g : groups)
      EnsureNextIdAtLeast(g.id + 1);
    m_massGroups = std::move(groups);
    m_version++;
  }
  const MassGroup* FindMassGroupById(uint64_t id) const {
    for (const MassGroup& g : m_massGroups)
      if (g.id == id)
        return &g;
    return nullptr;
  }

  // Directly set the next-id counter (used by the loader so restored ids are
  // never reissued). No-op if `next` is not greater than the current counter.
  void EnsureNextIdAtLeast(uint64_t next) {
    if (next > m_nextId)
      m_nextId = next;
  }

  uint64_t AllocateId() { return m_nextId++; }
  // An assembly has no studies: they live in simulation documents. An
  // assembly saved before they moved carries them in its file, kept here as
  // read for the open to move (Document::TakeOldStudies says the rest).
  const fem::OldStudies* OldStudiesRead() const { return m_oldStudies.get(); }
  void SetOldStudies(std::shared_ptr<fem::OldStudies> studies) {
    m_oldStudies = std::move(studies);
  }
  std::shared_ptr<fem::OldStudies> TakeOldStudies() {
    return std::exchange(m_oldStudies, nullptr);
  }

  // The motion studies' results (docs/assemblies/README.md#motion-studies),
  // saved with the project beside each study and read back on open. Derived,
  // and shared with the undo snapshots (a snapshot must not copy them); what
  // reads them in a session is the app's (ui::MotionResultFor), which
  // installs these and keeps them in step.
  std::shared_ptr<const motion::Result> MotionResult(uint64_t studyId) const;
  // Null erases.
  void StoreMotionResult(uint64_t studyId,
                         std::shared_ptr<const motion::Result> result);
  std::vector<uint64_t> MotionResultIds() const;

  // Configurations: named assembly variants. Reuses the Configuration type —
  // for an assembly, `suppressedFeatures` holds suppressed OCCURRENCE ids (a
  // suppressed occurrence is hidden from render / solve / BOM). Parameter
  // overrides are unused (an assembly has no parameters). An occurrence picks
  // one of the configurations of what it places, a part's or a
  // sub-assembly's (Occurrence::configurationId, 0 = that document's active
  // one); a part placed in one is a regenerated copy
  // (ui::ConfiguredPartDocument). The active configuration (0 = base) is
  // persisted.
  const std::vector<Configuration>& GetConfigurations() const {
    return m_configurations;
  }
  std::vector<Configuration>& GetConfigurations() { return m_configurations; }
  const Configuration* FindConfiguration(uint64_t id) const;
  Configuration* FindConfiguration(uint64_t id);
  Configuration& AddConfiguration(const std::string& name = "");
  bool RemoveConfiguration(uint64_t id);
  void RestoreConfiguration(Configuration cfg); // load/undo, keeps id

  uint64_t ActiveConfiguration() const { return m_activeConfiguration; }
  // Sets the active id (0 = base) and bumps the version so renderers resync;
  // returns false for an unknown non-zero id.
  bool SetActiveConfiguration(uint64_t id);
  void SetActiveConfigurationRaw(uint64_t id) { m_activeConfiguration = id; }
  const Configuration* ActiveConfig() const;

  // Whether an occurrence is hidden by the active configuration (its base
  // `visible` flag is separate; this is the config layer). Render/solve/BOM
  // skip an occurrence that is suppressed OR not visible.
  bool OccurrenceSuppressed(uint64_t occurrenceId) const;

  // The same question against a NAMED configuration (A5): 0 means the active
  // one, and an id that no longer resolves also falls back to it — a
  // configuration deleted out from under a placement should not silently
  // un-suppress half of it, but it must not break the model either.
  bool OccurrenceSuppressedIn(uint64_t configurationId,
                              uint64_t occurrenceId) const;

  // The configuration a placement asked for (v129): 0 = the active one, and
  // an id that no longer resolves falls back to it, as above. nullptr = the
  // base.
  const Configuration* ConfigurationFor(uint64_t configurationId) const;
  // MateSuppressed / RelationSuppressed against a NAMED configuration, the
  // way a flexible placement runs its sub-assembly (0 = active).
  bool MateSuppressedIn(uint64_t configurationId, uint64_t mateId) const;
  bool RelationSuppressedIn(uint64_t configurationId,
                            uint64_t relationId) const;

  // Whether the active configuration takes a mate out of the solve: it
  // suppresses the mate, or an occurrence the mate connects (v101). A mate
  // touching a hidden occurrence used to go on driving it.
  bool MateSuppressed(uint64_t mateId) const;
  // ...a relation: suppressed itself, or coupling a mate that is out.
  bool RelationSuppressed(uint64_t relationId) const;
  // The active configuration's hold on a mate's DOFs, or nullptr.
  const MateOverride* MateOverrideFor(uint64_t mateId) const;

  // Monotonic change counter — bumped on every add/remove/mutate — so the
  // renderer can skip resyncing an unchanged assembly (mirrors Document).
  uint64_t Version() const { return m_version; }
  void BumpVersion() { m_version++; }

  // Whether the assembly has changed since it was saved — Document::SaveStamp
  // for an assembly: the version plus the saved-state edits that must not
  // look like a change to the model (the units), which MarkEdited counts. Dirty
  // tracking and autosave compare this, never Version().
  uint64_t SaveStamp() const { return m_version + m_edits; }
  void MarkEdited() { ++m_edits; }

  // Which assembly this is: handed out when it is made, so a reopen or a
  // replacement is another one, and kept by a copy (an undo snapshot is the
  // same assembly).
  uint64_t InstanceId() const { return m_instanceId; }
  // The version a reader is told (`revision.version`, the revision guard,
  // docs/scripting/rpc.md#the-revision-guard): SaveStamp(), the content
  // counter dirty tracking trusts, except after a refused call's rollback
  // put the assembly back as it stood at an earlier revision -- then that
  // one, as Document::Revision does. SaveStamp() only grows (a restore
  // steps it past the current one), so no later state reads as an earlier.
  uint64_t Revision() const {
    const uint64_t s = SaveStamp();
    return s == m_restoredAt ? m_restoredAs : s;
  }
  void RestoredTo(uint64_t revision) {
    m_restoredAt = SaveStamp();
    m_restoredAs = revision;
  }
  // A bump only the renderers see: a solve that put every occurrence where
  // it already was. Version() moves, SaveStamp() does not -- the edits
  // counter takes the step back (unsigned, so it wraps and the sum holds) --
  // so opening a project and reading an assembly leaves it saved.
  void BumpRenderVersion() {
    m_version++;
    m_edits--;
  }

  // Where every occurrence stood when the project was last opened or saved
  // (transient: never saved; a new assembly has none). A solve that lands
  // within a nanometre of it writes that pose bit for bit
  // (docs/assemblies/solver.md): a placement moved away and back -- a
  // motion study left at a sample, then the static pose again -- reads as
  // saved, where the few ULP the round trip leaves would move the
  // assembly's input hash and turn every requirement reading it stale.
  struct SettledPose {
    glm::dvec3 position{0.0};
    glm::dquat orientation{1.0, 0.0, 0.0, 0.0};
  };
  void SettlePoses();
  const SettledPose* Settled(uint64_t occurrenceId) const;

private:
  std::shared_ptr<const std::map<uint64_t, SettledPose>> m_settled;
  uint64_t m_edits = 0;
  std::vector<AssemblyExprProblem> m_exprProblems;
  AssemblySequence m_sequence;
  std::vector<Occurrence> m_occurrences;
  units::System m_units;
  std::vector<Mate> m_mates;
  std::vector<ExplodedView> m_explodedViews;
  std::vector<Relation> m_relations;
  std::vector<MotionStudy> m_motionStudies;
  std::vector<ClearanceAssertion> m_assertions;
  std::vector<Route> m_routes;
  std::vector<Spring> m_springs;
  std::vector<Opening> m_openings;
  std::vector<AssemblyCut> m_cuts;
  std::vector<MassItem> m_massItems;
  std::vector<MassGroup> m_massGroups;
  std::vector<ReactionCase> m_reactionCases;
  std::vector<Configuration> m_configurations;
  std::shared_ptr<fem::OldStudies> m_oldStudies;      // TakeOldStudies
  std::shared_ptr<MotionResultCache> m_motionResults; // see MotionResult
  uint64_t m_activeConfiguration = 0;
  uint64_t m_nextId = 1; // stable ids grow from 1, never reused; one id
                         // space shared by occurrences, mates, and views
  uint64_t m_version = 1;
  uint64_t m_instanceId = NextDocumentInstanceId();
  uint64_t m_restoredAt = 0; // RestoredTo: the SaveStamp a rollback ended at
  uint64_t m_restoredAs = 0; // ...and the revision it reads as
};
