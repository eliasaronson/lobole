// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/AssemblyLoopSolve.h"
#include "core/MassProps.h"
#include "core/Occurrence.h"

#include <glm/glm.hpp>

#include <cstdint>
#include <expected>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

class Document;
class AssemblyDocument;

// The assembly placement pass ("the solve"): given occurrences and mates,
// position each mated occurrence relative to its neighbours by direct frame
// alignment. Each mate fully determines one occurrence relative to the other
// (given its stored DOF pose), so placement over a mate *tree* is a
// closed-form transform propagated sequentially from the `fixed` anchors
// through the mate graph. Genuine loops are closed afterwards by the numeric
// loop solver (AssemblyLoopSolve.h), which adjusts the mates' DOF fields; a
// loop it cannot close leaves an error on its cut mates. See
// docs/assemblies/solver.md.
namespace assembly {

// Resolves an occurrence's part_id to its already-regenerated part Document
// (GetBodies() must be populated — the caller keeps parts regenerated), in
// `configurationId` -- the configuration the placement asked for, 0 for
// whatever the part has active. The UI passes ui::PartResolverFor, which
// regenerates a copy in the asked configuration; tests pass a lambda over
// locally-built documents.
using PartResolver =
    std::function<const Document*(uint64_t partId, uint64_t configurationId)>;

// Resolves a slot id to an assembly document (nullptr when it is not one).
// Declared beside PartResolver because everything from mate connectors to
// Flatten needs both to see through a sub-assembly.
using AssemblyResolver =
    std::function<const AssemblyDocument*(uint64_t slotId)>;

struct SolveReport {
  // Inner occurrences a parent mate lifted out of their flexible placement
  // (FlexibleUnit::lifted), as {placement, occurrence}.
  std::vector<std::pair<uint64_t, uint64_t>> lifted;
  int placed = 0;       // occurrences positioned by a mate (excludes anchors)
  int erroredMates = 0; // mates left in an error state this solve
  // Riders whose hole no longer resolves (Occurrence::attachError): left
  // where they were, and counted here so a solve's answer says so.
  int erroredAttachments = 0;

  // ---- A6: what the numeric loop pass found -------------------------------
  // All zero/empty on a loop-free assembly, which never enters that pass.
  int loopMates = 0;       // the cut set, and the fastened mates judged inside
                           // a rigid cluster; never a joint
  int dof = 0;             // degrees of freedom left in the looped components
  bool loopsClosed = true; // every loop reached its tolerance
  double residualMm = 0.0; // worst remaining closure error, mm
  // Mates whose constraint rows were dependent but CONSISTENT — the third
  // and fourth bolt through a flange. Not an error: they are satisfied, they
  // just say nothing new. Named rather than counted, because the point is to
  // let a human see WHICH.
  std::vector<uint64_t> redundantMates;
  // Joint mates (docs/assemblies/solver.md#holding-mates) that placed
  // nothing and found their two faces together (`holdingMates`), or apart
  // (`heldApartMates`, each with its error). Held apart is a check that
  // failed, not a solve that failed: it is not in erroredMates, so a
  // mechanism a joint cannot follow still moves, and says so.
  std::vector<uint64_t> holdingMates;
  std::vector<uint64_t> heldApartMates;
  // One per looped component that did not close, when the solve ran the
  // diagnosis: which single tilted connector would let it close
  // (docs/assemblies/solver.md#naming-the-mate-that-keeps-a-loop-open).
  std::vector<LoopDiagnosis> diagnoses;

  // v129: the mates INSIDE flexible placements, by path, since their ids
  // are the sub-assembly's and mean nothing in this document's list. One row
  // per mate that is not simply satisfied (an error, or redundant); `mate`
  // 0 = the placement itself could not move, and `error` says why.
  struct InnerMate {
    uint64_t occurrence = 0; // the flexible placement (its path, one level)
    uint64_t mate = 0;       // the sub-assembly's mate id; 0 = the unit
    std::string name;
    std::string error;
    double residualMm = 0.0;
    bool redundant = false;
  };
  std::vector<InnerMate> innerMates;
  // ...and its relations the solve left in error, by the sub-assembly's id.
  struct InnerRelation {
    uint64_t occurrence = 0; // the flexible placement
    uint64_t relation = 0;   // the sub-assembly's relation id
    std::string name;
    std::string error;
  };
  std::vector<InnerRelation> innerRelations;

  // Mate limits (docs/assemblies/README.md#mate-limits): every mate whose
  // value this solve left OUTSIDE its range (a relation drove it there in a
  // mate tree, or a file says so), and every limit that held a loop which
  // then did not close. Each is an error on its mate as well.
  struct Limit {
    uint64_t mate = 0;
    // v129: the flexible placement an inner mate is in (`mate` is then the
    // sub-assembly's id); empty = a mate of this document.
    std::vector<uint64_t> path;
    std::string name;
    RangedValue value = RangedValue::Rotation;
    double bound = 0.0; // the limit: rad (rotation, cone) or mm
    double at = 0.0;    // where the value stands
    bool loop = false;  // a loop held against it, rather than a value past it
  };
  std::vector<Limit> limits;
};

// The connector's local frame in its part's coordinates (columns X, Y, Z,
// origin). nullopt if the occurrence is missing, its part isn't loaded, or a
// face anchor's ElementRef no longer resolves. Exposed for the GUI (draw the
// connector triad, preview a mate) as well as the solve. When `whyNot` is
// non-null a failure fills it with a user-facing diagnosis — including
// near-miss face names when the referenced name is a stale prefix of a
// current one (the modified-by-a-later-feature case, e.g. "6/g1;M6" ->
// "6/g1;M6;M7").
// `asmById` (A5/v57) lets a face anchor reach a part INSIDE a placed
// sub-assembly, via the connector's innerPath. The returned frame is always
// in the TOP-LEVEL occurrence's space, so the solve composes it exactly as
// before — a rigid unit's inner face sits at a known place in the unit, and
// a flexible one's where its own inner poses put it. An ORIGIN anchor with a
// path is the origin of what the path names, not the unit's.
//
// `followModified` (a seat's faces, SeatFrame): a face name that no longer
// resolves is followed to the ONE face it became through later
// modifications — its name plus whole `;M<tag>` steps, unsplit (a chamfer on
// a bolt hole's rim modifies the bore and the face round it, and neither
// stops being the face the screw sits in). A split (`.i`), or two faces
// claiming the name, still fails: there is no one face to sit on.
//
// On a MIRRORED occurrence (or a mirrored leaf a path names) the frame is
// resolved on the part as modelled and handed back as it stands on the
// mirror image, made proper (hand::MirroredFrame): the reflected origin and
// Z, X negated. Every consumer composes it with the occurrence's ordinary
// placement and never sees a reflection
// (docs/assemblies/README.md#mirrored-occurrences).
//
// An imported file's own face or snap edge carrying a print (v201,
// ConnectorAnchor::facePrint,
// docs/assemblies/README.md#a-mate-on-an-imported-face) is checked: the
// element under the name must be the one printed. One the file renumbered is
// followed to the one element that matches; none, or several alike, fails
// naming it and asking for a re-pick. The prints are cached per part
// version, so a solve, and every solve of a drag, pays for them once.
// `prints`, when given, receives the prints as they now are and the names
// followed, for the caller that may store them (SolveAssembly).
// The face `name` names on `map`; when the name no longer resolves, the ONE
// face it became through later modifications -- its name plus whole,
// unsplit `;M<tag>` steps (a chamfer on a bolt hole's rim, a hole drilled
// through a welded face): what a seat's faces and a joint's follow
// (docs/assemblies/README.md#joints-and-attachment). A split (`.i`, a
// qualified piece), or several faces claiming the name, is no one face:
// nullopt, with `splitBy` the feature that split it when that is why.
std::optional<int> FollowedFace(const ElementMap& map, const std::string& name,
                                uint64_t* splitBy = nullptr);

struct ConnectorPrints {
  std::optional<sketch::ElementPrint> face, snap, snap2;
  std::string faceFollowed, snapFollowed, snap2Followed; // new names, or ""
};
std::optional<glm::dmat4>
ConnectorLocalFrame(const Connector& c, const AssemblyDocument& asmDoc,
                    const PartResolver& partById, std::string* whyNot = nullptr,
                    const AssemblyResolver& asmById = nullptr,
                    bool followModified = false,
                    ConnectorPrints* prints = nullptr, bool jointFrame = false);
// A mate's connector frame on side `b` or a: ConnectorLocalFrame with what
// the mate is -- a fastener mate's (`bolted`) face is followed through later
// modifications too (a hole drilled through what its screw clamps); a JOINT
// mate's face is followed through later modifications and its frame stands on
// the face's surface rather than at its centroid
// (docs/assemblies/solver.md#holding-mates), so a hole drilled through a welded
// face leaves the held part where it was.
std::optional<glm::dmat4>
MateConnectorFrame(const Mate& mate, bool b, const AssemblyDocument& asmDoc,
                   const PartResolver& partById, std::string* whyNot = nullptr,
                   const AssemblyResolver& asmById = nullptr,
                   ConnectorPrints* prints = nullptr);

// The document an occurrence of a part is MADE of: its part in the
// configuration it asks for and, when it is mirrored, that part's opposite
// hand (Document::Mirrored). nullptr when the part does not resolve. What
// every geometry consumer of a single occurrence reads -- Flatten does the
// same for every leaf.
const Document* PlacedPartOf(const PartResolver& partById,
                             const Occurrence& occ);

// Whether a part keeps its hand wherever it is placed: a standard part
// (fastener, bearing, spherical bearing, rod end, inner ring, retaining
// ring), bought in one hand. Never mirrored, and placed inside a mirrored
// sub-assembly at its frame made proper (hand::KeptHandTurn).
bool KeepsHand(const Document* part);

// One level down the tree, by hand
// (docs/assemblies/README.md#mirrored-sub-assemblies). `local` is `occ`'s
// placement in its parent's document; `parentMirrored` the parity of the
// mirrors above it. `local` is what composes into the parent's (proper)
// world -- S L S under an odd parity, times the kept-hand half turn for a
// standard part -- and `mirrored` the child's own parity: whether a part
// leaf is its opposite hand, whether a sub-assembly's insides are
// reflected. Every walk down the tree goes through this, so a mirrored
// corner reads the same to Flatten, a path, a connector and a flexible
// pose.
struct HandedPlacement {
  glm::dmat4 local{1.0};
  bool mirrored = false;
};
HandedPlacement HandedStep(const glm::dmat4& local, bool parentMirrored,
                           const Occurrence& occ, const PartResolver& partById);

// The name a part placement reads by in a PATH: inside a mirrored unit
// (`parentMirrored`), a part that declares its hands (Document::HandNames)
// and is placed under its as-modelled name -- or a name starting with it --
// reads by its mirrored hand's ("Side panel R" for "Side panel L"); every
// other placement by its own name. Flatten writes it into FlatInstance::path
// and ResolvePath accepts it, so a finding's path is an address
// (docs/assemblies/README.md#mirroring-a-unit).
std::string HandedName(const Occurrence& occ, bool parentMirrored,
                       const PartResolver& partById);

// A placement matrix back to position + orientation -- the one write-back
// every solve, attachment and flexible pose goes through. A reflection here
// is a bug, never an input (a mirrored occurrence's reflection lives in its
// geometry), so it throws (hand::RequireProper) rather than turning a
// det -1 matrix into some rotation.
void DecomposeRigid(const glm::dmat4& m, glm::dvec3& position,
                    glm::dquat& orientation);

// Whether a solve (or a motion sample left in place) writes `position` /
// `orientation` to `o`, settling them first: within a nanometre (and a
// nano-radian, either sign of the quaternion) of where `o` stood as the
// project was last opened or saved (AssemblyDocument::SettlePoses), they
// become that pose bit for bit; else within the same of the pose `o`
// holds, nothing is written. A placement moved away and back reads as
// saved, and a reopened project's solve from another start moves nothing
// (docs/assemblies/solver.md).
bool PoseToWrite(glm::dvec3& position, glm::dquat& orientation,
                 const AssemblyDocument& asmDoc, const Occurrence& o);

// Re-places every mated, non-`fixed` occurrence and writes the result back to
// its transform (position + orientation). `fixed` occurrences and occurrences
// in no mate keep their stored transforms. Clears then re-stamps each mate's
// transient error. Does NOT bump the assembly version — the caller does that
// to trigger a renderer resync (so a no-op solve doesn't churn the renderer).
// `asmById` (A5) is needed only for connectors whose anchor reaches into a
// sub-assembly; omit it and those mates report that they cannot resolve.
// Re-seat everything that RIDES on something else: an occurrence with
// `attachedTo` gets its placement recomputed from its parent's, so a screw
// follows the plate it is bolted to (docs/parts/README.md#attached-and-mated).
// A rider with an `attachSeat` is placed from that seat's frame (SeatFrame),
// so it also follows the seat — a hole, a groove — when it moves INSIDE the
// part; one whose seat no longer resolves keeps its pose and gets
// `attachError`, counted in `*errored`. `partById` resolves those seats;
// nullptr leaves a seated rider in error rather than guessing. A rider with
// no seat but an `attachSeat.innerPath` rides that part inside its
// sub-assembly parent (InnerPartFrame), so a flexible placement moving the
// part moves the rider with it.
//
// Composition, not constraint — it runs AFTER the solve rather than inside
// it, because there is nothing to solve: a zero-DOF leaf's pose is a matrix
// multiply. A seat's frame is cached on the rider against the part's
// regeneration, and each face is resolved once per call however many riders
// share it (every screw of a pattern bears on one face). Returns how many
// moved.
//
// ONE LEVEL, on purpose. An attachment whose parent is itself attached is
// left alone rather than chased: chains want a rigid-group feature with its
// own UI, and inventing one here would be building for a case nobody has.
int ApplyAttachments(AssemblyDocument& asmDoc, const PartResolver& partById,
                     const AssemblyResolver& asmById = nullptr,
                     int* errored = nullptr);

// The frame of the seat `seat` names on `parent`, in the parent's own space
// (a sub-assembly's unit space when `seat.innerPath` is set): origin where
// the axis face's axis meets the seat face's plane, Z the seat face's
// outward normal, X the parent's X projected into that plane (Y when X is
// square to it). Each face is resolved through ConnectorLocalFrame, as a
// mate connector on it would be, so a rider behaves as a concentric +
// coincident mate to the two faces. nullopt with `whyNot` when either face
// is gone or the axis is no longer square to the face.
std::optional<glm::dmat4>
SeatFrame(const AttachSeat& seat, const Occurrence& parent,
          const AssemblyDocument& asmDoc, const PartResolver& partById,
          const AssemblyResolver& asmById, std::string* whyNot = nullptr);

// The frame of the part `innerPath` names inside the sub-assembly `parent`
// places, in the parent's own space, as a flexible placement poses it (an
// origin connector with that path). nullopt with `whyNot` when the path no
// longer resolves.
std::optional<glm::dmat4>
InnerPartFrame(const Occurrence& parent, const std::vector<uint64_t>& innerPath,
               const AssemblyDocument& asmDoc, const PartResolver& partById,
               const AssemblyResolver& asmById, std::string* whyNot = nullptr);

// Seats `rider` (attached, its pose already set) on `seat` of its parent:
// re-expresses `attachOffset`/`attachRotation` in the seat's frame, so it
// stays exactly where it is now and follows the seat from here on. False
// with `whyNot` (and nothing changed) when the seat does not resolve. The
// general entry point: any standard part placed against two named faces.
bool SeatRider(const AssemblyDocument& asmDoc, Occurrence& rider,
               const AttachSeat& seat, const PartResolver& partById,
               const AssemblyResolver& asmById, std::string* whyNot = nullptr);

// The HOLE a fastener placed at `riderWorld` sits in on `parent`, as a seat:
// the nearest planar face of the parent square to the piece's Z, facing it,
// with a circular edge centred on that axis (the face), and a coaxial
// cylinder — else a cone — with a circle in that face's plane (the axis).
// nullopt with `whyNot` when there is none.
std::optional<AttachSeat>
FindHoleSeat(const AssemblyDocument& asmDoc, const Occurrence& parent,
             const glm::dmat4& riderWorld, const PartResolver& partById,
             const AssemblyResolver& asmById, std::string* whyNot = nullptr);

// Seats `rider` (attached, its pose already set) in the hole under it:
// FindHoleSeat, then SeatRider. False with `attachWarning` set when there is
// none — it then rides at its offset in the parent's frame, or, on a
// sub-assembly placement, in the frame of the part inside it that it sits
// on (`attachSeat.innerPath` with no faces), so it follows that part.
bool BindRiderToHole(const AssemblyDocument& asmDoc, Occurrence& rider,
                     const PartResolver& partById,
                     const AssemblyResolver& asmById);

// Every attached occurrence with no seat that has not been looked at this
// session (a file from before v157): its pose from the old offset, then
// BindRiderToHole. Returns how many it seated.
int BindRidersToHoles(AssemblyDocument& asmDoc, const PartResolver& partById,
                      const AssemblyResolver& asmById);

// Relations (docs/assemblies/relations.md): make every relation hold
// by setting the dependent mate's DOF from the driving one. `drivenMateId`
// names the mate that was just changed (a drag, set_mate) and the walk goes
// outward from it, so dragging either gear turns the other; 0 means an
// unprompted solve, where A drives B — deterministic, and a no-op after a
// driven pass because propagation is idempotent. Sets `Relation::error`
// for a mate that is gone or lacks the DOF, and returns how many DOFs it
// wrote. Solve() calls it with 0; callers that changed a mate call it with
// that mate before Solve().
int PropagateRelations(AssemblyDocument& asmDoc, uint64_t drivenMateId = 0,
                       const PartResolver& partById = nullptr);

// Read/write one DOF of a mate by name; false when the mate type lacks it.
bool MateHasDof(MateType type, MateDof dof);

// What a relation makes of its driving value: `ratio * a + phase` for every
// kind but a cam, which reads its lift table instead.
double RelationValue(const Relation& r, double drivingValue);

// A cam relation's motion read from the CamProfile feature it names
// (`profilePart`, `profileFeature`; docs/modeling/cam-profiles.md): the
// motion and follower the feature was built with, prepared for evaluation.
// Null with `*why` when the part, the feature or its build is missing, or
// its follower moves another way than the relation's b (a turning follower
// drives a rotation, a sliding one an offset).
std::shared_ptr<const cammech::PreparedMotion>
CamProfileMotion(const Relation& r, const PartResolver& partById,
                 std::string* why);
// A thread-backed screw relation's mm per radian, its thread's pitch read
// from the Thread feature it names (`threadPart`, `threadFeature`), negative
// for a left hand; nothing, with `*why`, when that thread is not to be had.
std::optional<double> ThreadRatio(const Relation& r,
                                  const PartResolver& partById,
                                  std::string* why = nullptr);
[[nodiscard]] double MateDofValue(const Mate& m, MateDof dof);
void SetMateDof(Mate& m, MateDof dof, double value);

// ---- Mate limits (docs/assemblies/README.md#mate-limits) -------------------
//
// The values of a mate type a range may bound: rotation on a revolute, a
// cylindrical and a planar's spin; offset on a slider, a cylindrical and a
// planar's gap; dx and dy on a planar; the cone on a ball. Fastened: none.
[[nodiscard]] std::vector<RangedValue> RangedValuesFor(MateType type);
// "rotation", "offset", "dx", "dy", "cone".
[[nodiscard]] const char* RangedValueName(RangedValue v);
// A value in its own unit for a message: "12.5°" or "3.2 mm".
[[nodiscard]] std::string FormatRangedValue(RangedValue v, double value);
// The range set on `v`, or nullopt. A cone reads as [0, cone].
[[nodiscard]] std::optional<MateRange> RangeOf(const Mate& m, RangedValue v);
// The value `v` stands at now. A cone's is the tilt of b's Z.
[[nodiscard]] double RangedValueOf(const Mate& m, RangedValue v);
// Why the mate's ranges cannot stand as they are -- one on a value its
// type does not free (naming what it does free), a min above its max, a
// bound that is not a finite number, a cone outside 0..180 degrees -- or
// empty when they can. Says nothing of where the values stand.
[[nodiscard]] std::string MateRangeProblem(const Mate& m);
// Why `v` may not be `value` on this mate: outside its range, the range
// named. Empty when it fits, or nothing limits it.
[[nodiscard]] std::string RangeRefusal(const Mate& m, RangedValue v,
                                       double value);
// The same for a DOF the way set_mate, a study and a sequence name one.
[[nodiscard]] std::string RangeRefusal(const Mate& m, MateDof dof,
                                       double value);
// The first of the mate's values standing outside its range, as above;
// empty when every one is inside.
[[nodiscard]] std::string MateOutsideRange(const Mate& m);
// The first mate of `doc` standing outside a range, by name, or empty.
[[nodiscard]] std::string AssemblyOutsideRange(const AssemblyDocument& doc);
// `value` held to the range (unchanged with none): what a drag does at a
// stop. A cone holds the tilt and keeps the twist about Z.
[[nodiscard]] double ClampToRange(const std::optional<MateRange>& r,
                                  double value);
[[nodiscard]] glm::dquat ClampToCone(const std::optional<ExprAngle>& coneRad,
                                     const glm::dquat& ballRotation);

// ---- Expressions (docs/assemblies/README.md#numbers-that-are-expressions)
//
// Evaluates every bound number of `doc` (AssemblyDocument::VisitExprs) over
// `symbols`, the project's variables. A text that does not evaluate keeps
// its last good value and is its owner's problem; so is a mate whose values
// then cannot stand -- a range upside down, a value outside its range, a
// range excluding where the mate stands -- and that mate keeps ALL its last
// good values, carrying the reason as `exprError`. A motion study whose
// samples or deflection cannot stand the same. The problems are stored on
// the document (ExprProblems). True when any value or problem changed: the
// caller re-solves.
bool EvaluateExprs(AssemblyDocument& doc, const SymbolTable& symbols);
// The problem of `owner`'s slot at `path` evaluating over `symbols`, or
// empty: what an RPC that sets one refuses with before it changes anything.
// Evaluates into the slot.
[[nodiscard]] std::string EvaluateOne(const ExprSlot& slot,
                                      const SymbolTable& symbols);
// One relation's slots, paths relative to it ("phase", "lift/2/1"): what
// AssemblyDocument::VisitExprs walks for each relation.
void VisitRelationExprs(Relation& r, const ExprVisitor& visit);
// Evaluates them over `symbols`; the first problem, naming the key, or
// empty. What an RPC that builds or edits a relation runs once its kind and
// b's DOF are known.
[[nodiscard]] std::string EvaluateRelationExprs(Relation& r,
                                                const SymbolTable& symbols);

// What the caller just drove, held while a loop closes around it. Zero =
// nothing driven, which is every call that is not a drag, a set_mate or a
// motion sample.
struct Driven {
  uint64_t mate = 0;
  MateDof dof = MateDof::Rotation;
  // v129: the flexible placement the mate is inside (Relation::mateAPath);
  // empty = a mate of the document being solved.
  std::vector<uint64_t> path;
  // Further DOFs held as this one is while the loops close: a display pose
  // sets several at once -- a steering rack and each corner's travel -- and
  // none of them is the loop's unknown
  // (docs/assemblies/README.md#display-poses).
  struct Pin {
    uint64_t mate = 0;
    MateDof dof = MateDof::Rotation;
    std::vector<uint64_t> path;
  };
  std::vector<Pin> more;
};

// `diagnose`: when a loop does not close, look for the one tilted connector
// that would close it and name it in the cut mates' errors. It costs a few
// extra solves of the failing component, only on failure; a motion study's
// per-sample solve turns it off, since a sample that fails is reported with
// its residual and nothing reads the text.
SolveReport Solve(AssemblyDocument& asmDoc, const PartResolver& partById,
                  const AssemblyResolver& asmById = nullptr,
                  const Driven& driven = {}, bool diagnose = true);
// How many times Solve has run in this process: what a test counts to show
// `leave_at` poses with one solve rather than a walk.
uint64_t SolveCount();

// ---- Flexible sub-assemblies (v129) ----------------------------------------
// (docs/assemblies/README.md#flexible-sub-assemblies)
//
// The solver does not know about them. It is WRAPPED: ExpandFlexible copies
// the parent and adds, for each flexible placement, the sub-assembly's moving
// occurrences, mates and relations under synthetic ids from a range no
// document reaches; Solve runs on that copy; CollapseFlexible writes the
// placements, the inner poses, the inner mate values and the errors back to
// the parent. Solve() does all three itself when anything is flexible, and
// a motion study expands ONCE and runs every sample on the expanded copy.

// Where an occurrence of `owner`'s sub-assembly stands in owner's frame: the
// pose the placement keeps for it when `owner` is flexible and has one, else
// the one its own document stores.
glm::dmat4 InnerPlacement(const Occurrence& owner, const Occurrence& inner);

// Why `owner` cannot move as a flexible placement, or empty when it can:
// it places a part, its sub-assembly is not loaded, has nothing fixed to
// move against, holds a freewheel or a click (their history would be
// per-placement state), or places something flexible itself (one level).
std::string FlexibleRefusal(const Occurrence& owner,
                            const AssemblyResolver& asmById);

struct FlexibleUnit {
  uint64_t root = 0; // the flexible occurrence
  const AssemblyDocument* sub = nullptr;
  std::string error; // why it stays rigid this solve; empty = expanded
  // Its occurrences that MOVE (reached through mates from a fixed one); the
  // rest fold into the root — they cannot move relative to it.
  std::vector<uint64_t> moving;
  std::vector<uint64_t> mates; // its mates copied in (the sub's ids)
  // Of `moving`, those neither fixed nor placed by the sub-assembly's own
  // mates that a mate of the PARENT names by inner_path: lifted out to be
  // placed there (docs/assemblies/README.md#flexible-sub-assemblies).
  std::vector<uint64_t> lifted;
};

struct FlexibleExpansion {
  AssemblyDocument doc; // the parent, with every unit's inside added
  std::vector<FlexibleUnit> units;
  bool any = false; // at least one unit expanded
  // synthetic id <-> (root, the sub-assembly's id), for occurrences and mates
  std::unordered_map<uint64_t, std::pair<uint64_t, uint64_t>> occOf, mateOf;
  std::map<std::pair<uint64_t, uint64_t>, uint64_t> occIdOf, mateIdOf;
  // ...and for relations: synthetic id -> (root, the sub-assembly's id).
  std::unordered_map<uint64_t, std::pair<uint64_t, uint64_t>> relOf;
  // A parent relation whose path named no mate: its error, by relation id.
  std::map<uint64_t, std::string> relationErrors;

  // The expanded id of a mate named {path, mate}: the mate itself for an
  // empty path, 0 when the path names no expanded unit or no mate in it.
  uint64_t MateId(const std::vector<uint64_t>& path, uint64_t mate) const;
  const FlexibleUnit* UnitFor(uint64_t root) const;
};

FlexibleExpansion ExpandFlexible(const AssemblyDocument& parent,
                                 const PartResolver& partById,
                                 const AssemblyResolver& asmById);
// Writes the expanded solve back into `parent` (the document it was expanded
// from): placements, mate values and errors, relation state, every unit's
// inner poses and mate values; and translates `report` (optional) so it names
// inner mates by path rather than by synthetic id.
void CollapseFlexible(const FlexibleExpansion& ex, AssemblyDocument& parent,
                      SolveReport* report);

// Everything the last solve left in error, by what a caller names it with
// (docs/assemblies/README.md#errors-inside-a-flexible-placement): this
// document's mates and relations (empty path), and every flexible
// placement's innerErrors with the path [placement].
struct SolveError {
  InnerError::Kind kind = InnerError::Kind::Mate;
  std::vector<uint64_t> path;
  uint64_t id = 0;
  std::string name;
  std::string error;
  std::string placement; // the path's placement's name, for the text
};
std::vector<SolveError> SolveErrorsOf(const AssemblyDocument& doc);
// "relation 'Rack' (id 7) in 'Pump' [path 5]: ...", for a line of text.
std::string SolveErrorText(const SolveError& e);

// A mate named {path, mate} (v129): the mate a relation, a study driver or
// set_mate means, read from the sub-assembly the path's placement holds —
// or this document's own for an empty path. nullptr with `why` filled when
// the path is not one flexible placement, or names no mate there.
const Mate* MateAtPath(const AssemblyDocument& doc,
                       const std::vector<uint64_t>& path, uint64_t mate,
                       const AssemblyResolver& asmById,
                       std::string* why = nullptr);
// Its DOF value as the document has it posed: a flexible placement's own
// value for an inner mate (or the sub's authored one before the first solve).
std::optional<double> MateDofAt(const AssemblyDocument& doc,
                                const std::vector<uint64_t>& path,
                                uint64_t mate, MateDof dof,
                                const AssemblyResolver& asmById);
// ...and set, into the placement's innerMateDofs for an inner mate.
bool SetMateDofAt(AssemblyDocument& doc, const std::vector<uint64_t>& path,
                  uint64_t mate, MateDof dof, double value,
                  const AssemblyResolver& asmById);

// ---- Relations over several mates (v171) -----------------------------------
// (docs/assemblies/relations.md#relations-over-several-mates)
//
// What a kind's tooth counts make of it: an epicyclic's Willis equation
// zs*sun + zr*ring - (zs+zr)*carrier = constant (with stepped planets the
// ring's count is zr*zp1/zp2, planetTeethSun over planetTeethRing), a planet's
// planet + (zs/zp)*(sun - carrier) = constant, and a gear's or a chain's
// ratio (-za/zb, an internal gear's and a chain's +za/zb). False, changing
// nothing, when the counts it needs are not all positive.
bool DeriveFromTeeth(Relation& r);
// An epicyclic {sun, ring, carrier} and a planet {planet, sun, carrier},
// their coefficients derived from the teeth. The members' dof is rotation;
// a planet relation stores its terms as {sun, carrier, planet}.
// `planetTeethSun` / `planetTeethRing` are a stepped planet's two counts,
// both 0 for a simple one.
Relation MakeEpicyclic(RelationTerm sun, RelationTerm ring,
                       RelationTerm carrier, int teethSun, int teethRing,
                       int planetTeethSun = 0, int planetTeethRing = 0);
Relation MakePlanet(RelationTerm planet, RelationTerm sun, RelationTerm carrier,
                    int teethPlanet, int teethSun);
// Whether `r` can be made as it stands, before it is added: every member a
// mate of `doc` (or, by path, of a flexible placement) that has the DOF it
// reads, no DOF named twice, and for a relation over several mates at least
// two terms with non-zero coefficients. "" when it can; otherwise the
// refusal, naming what would do. add_relation and the Add relation window
// both ask it.
std::string RelationProblem(const AssemblyDocument& doc, const Relation& r,
                            const AssemblyResolver& asmById = nullptr);
// A member's display role: "sun", "ring", "carrier", "planet" for the
// epicyclic kinds, "term N" for linear_n; and whether the member has a tooth
// count (an epicyclic's sun and ring, a planet relation's sun and planet).
std::string RelationTermRole(const Relation& r, size_t index);
bool RelationTermHasTeeth(const Relation& r, size_t index);

// ---- Directed relations and loops of drives --------------------------------
// (docs/assemblies/relations.md#loops-of-drives-are-refused)
//
// A cam, a contact (and its roller's pin), an intermittent, a sum and a
// table_2d drive FORWARD only: from their inputs to their driven DOFs.
// Every other relation can be driven from either end. Why `r` would close a
// loop of drives (empty when it does not): one of its driven DOFs reaching
// one of its inputs through the assembly's relations, the directed ones
// forward and the rest both ways. Named by the relations in it.
std::string DriveCycle(const AssemblyDocument& asmDoc, const Relation& r);
// A (mate, DOF) as the solve's graph holds it.
struct DofNode {
  uint64_t mate = 0;
  MateDof dof = MateDof::Rotation;
  bool operator==(const DofNode& o) const {
    return mate == o.mate && dof == o.dof;
  }
};
// A directed relation's inputs and driven DOFs; both empty for a relation
// that drives either way.
bool IsDirected(const Relation& r);
std::vector<DofNode> DirectedInputs(const Relation& r);
std::vector<DofNode> DirectedOutputs(const Relation& r);

// ---- Flatten: the one tree walk (A5) --------------------------------------
//
// An assembly may place other assemblies. Every consumer that wants GEOMETRY
// — render, BOM, mass, contact, export, drawings, ray tracing, section caps —
// wants the same thing from that tree: the leaf PARTS, each with a world
// transform. Flatten is that answer, and it exists so those consumers do not
// each grow their own recursion (which is how they would drift apart).
//
// A placed assembly is one solid unit at whatever placements its own document
// stores — unless the placement is FLEXIBLE (v129), when the poses it keeps
// for its sub-assembly's occurrences place them instead. Flatten never
// solves.
struct FlatInstance {
  uint64_t partId = 0; // always a PART: the leaves of the tree
  // The part configuration the placement asked for; 0 = the part's active
  // one. `part` is the document evaluated in it, so two placements of one
  // part in two configurations are two different documents here.
  uint64_t configurationId = 0;
  // The placement's material, overriding every body's; "" = the part's own.
  std::string material;
  const Document* part = nullptr; // resolved, regenerated
  glm::dmat4 world{1.0};          // composed down the tree
  // The leaf is placed MIRRORED (Occurrence::mirror): `part` is then the
  // part's opposite hand (Document::Mirrored), and `world` is still a
  // rotation and a translation -- the reflection is in the bodies, never in
  // the matrix (docs/assemblies/README.md#mirrored-occurrences). A consumer
  // that keys anything by `partId` keys by this too: the two hands are two
  // shapes.
  bool mirrored = false;
  std::string path;              // "Gangway/Board 03" — display, not a key
  uint64_t rootOccurrenceId = 0; // the TOP-LEVEL occurrence this belongs to
  // The occurrence ids BELOW the root, down to this leaf — the key form of
  // `path`, and exactly what a mate connector's innerPath needs. Empty when
  // the root places this part directly.
  std::vector<uint64_t> innerIds;
  bool visible = true; // every level's visibility, ANDed
  bool inBom = true;   // every level's Occurrence::inBom, ANDed
  // The assembly cuts that cut this leaf
  // (docs/assemblies/README.md#assembly-cuts): `part` is then the placed
  // part's cut copy (Document::CutByAssembly). `level` says whose cut: 0 the
  // flattened document's own, k the sub-assembly of `levels[k - 1]`.
  struct CutHit {
    uint64_t cut = 0;
    size_t level = 0;
    double removedMm3 = 0.0;
  };
  std::vector<CutHit> cuts;
  // The cut copy's key, 0 when the leaf is as designed. A consumer that keys
  // anything by `partId` and `mirrored` keys by this too: a part cut in the
  // assembly is another shape.
  uint64_t cutKey = 0;
  // The kernel could not make a cut through this leaf: why. The leaf is then
  // as designed, and CutsOf says so on the cut.
  std::string cutError;

  // The tree `world` and `path` flatten away, for a consumer that writes the
  // tree back out (STEP export). `levels` are the sub-assembly placements
  // above this leaf, outermost first — empty when the top document places
  // the part directly; `occurrenceId`/`local`/`name` are the leaf's own
  // placement in the document that holds it. world == levels' locals * local.
  struct Level {
    uint64_t occurrenceId = 0;    // the placement, in its parent document
    uint64_t assemblyId = 0;      // the sub-assembly's slot id
    uint64_t configurationId = 0; // what the placement asked for (0 = active)
    glm::dmat4 local{1.0};
    std::string name;
    // The parity of the mirrors down to and including this placement: its
    // sub-assembly's insides are reflected (a mirrored corner is another
    // product). `local` is already the handed placement, S L S under an
    // odd parity above it.
    bool mirrored = false;
  };
  std::vector<Level> levels;
  uint64_t occurrenceId = 0;
  glm::dmat4 local{1.0};
  std::string name;
};

// Where each of `top`'s own assembly cuts cuts, read off its flattened
// leaves (`flat` = Flatten(top, ...)): the leaves it removed material from,
// and, for one that removes nothing, why -- a target or the occurrence it is
// drawn on that is not in the assembly, or the parts it misses where they
// stand. Keyed by the cut's id.
struct CutLeaf {
  std::string path;
  uint64_t rootOccurrenceId = 0;
  std::vector<uint64_t> innerIds;
  uint64_t partId = 0;
  double removedMm3 = 0.0;
};
struct CutStatus {
  std::vector<CutLeaf> leaves;
  std::string error;
};
std::map<uint64_t, CutStatus> CutsOf(const AssemblyDocument& top,
                                     const std::vector<FlatInstance>& flat);

// The leaf parts of `top`, in document order, depth first.
//
// Fails (rather than rendering something plausible) on a reference cycle,
// naming the path that closes it, and on exceeding `maxDepth` — a runaway
// backstop, not a modelling limit. A reference that resolves to nothing is
// SKIPPED, not an error: a dangling occurrence is already how a deleted part
// behaves, and the tree should still show what remains.
//
// Each level is walked by hand (HandedStep): under a mirrored sub-assembly a
// placement composes as S L S, a leaf is its part's opposite hand when the
// mirrors on its path are odd, and a standard part keeps its hand. `mirrored`
// starts the walk under a mirror: `top`'s own placement is mirrored (a
// caller flattening a sub-assembly a path resolved, PathHit::mirrored).
std::expected<std::vector<FlatInstance>, std::string>
Flatten(const AssemblyDocument& top, const PartResolver& partById,
        const AssemblyResolver& asmById, int maxDepth = 8,
        bool mirrored = false);

// One occurrence somewhere in the tree, addressed by a PATH (A5, read-only).
//
// Reading into a sub-assembly is supported; writing into one is not — it is
// edited on its own tab. So this hands back const pointers and a composed
// transform, and there is deliberately no mutable twin.
//
// The only thing it makes possible: a query ACROSS the boundary. "Is
// Gangway/Board 19 touching Gang hinge 1" cannot be asked on either tab —
// the board lives in the sub-assembly's document, the hinge at the top.
struct PathHit {
  const AssemblyDocument* owner = nullptr; // the document holding it
  const Occurrence* occ = nullptr;
  glm::dmat4 world{1.0}; // composed placement, in the top's space
  uint64_t rootId = 0;   // the top-level occurrence it belongs to
  std::string path;      // canonical id chain, e.g. "12/47"
  // The parity of the mirrors down to and including `occ`
  // (docs/assemblies/README.md#mirrored-sub-assemblies): a part is then its
  // opposite hand (`world` is still a rotation and a translation), a
  // sub-assembly's insides reflected -- Flatten it with this as `mirrored`.
  bool mirrored = false;
};

// Resolves "12/47" (ids) or "Gangway/Board 19" (names, when unambiguous).
// A bare "12" or "Gangway" resolves to a top-level occurrence, so callers can
// route every reference through here.
//
// Fails with a message rather than a null: an ambiguous name path says WHICH
// names collided, because occurrence names are not unique and the same
// sub-assembly can be placed twice.
std::expected<PathHit, std::string> ResolvePath(const AssemblyDocument& top,
                                                const std::string& ref,
                                                const PartResolver& partById,
                                                const AssemblyResolver& asmById,
                                                int maxDepth = 8);

// Resolves an occurrence chain of ids (e.g. [2, 17] for "2/17") down into
// sub-assemblies. Sets `flexible` if any ancestor along the chain is a
// flexible placement; returns nullptr and fills `why` when a step is gone.
const Occurrence* OccurrenceAtChain(const AssemblyDocument& top,
                                    const std::vector<uint64_t>& chain,
                                    const AssemblyResolver& asmById,
                                    std::string* why = nullptr,
                                    bool* flexible = nullptr);

// The visible, non-reference bodies placed at or under an occurrence chain,
// transformed into `top`'s world frame. `referenceEnvelopes`: instead, its
// reference ENVELOPES -- the bodies a ConvexHull made (not the copies it was
// taken over) and reference mesh bodies (a SweptVolume's) -- as matter: what
// a side naming an occurrence that places no matter measures
// (docs/requirements/README.md#pairs-of-occurrences).
std::vector<Body> OccurrenceChainBodies(const AssemblyDocument& top,
                                        const PartResolver& partById,
                                        const AssemblyResolver& asmById,
                                        const std::vector<uint64_t>& chain,
                                        bool referenceEnvelopes = false);

// A reference body that stands for a volume rather than a copy of a part:
// a ConvexHull's, or a mesh body (a SweptVolume's envelope).
bool IsReferenceEnvelope(const Body& body);

// Would placing `refId` (of kind `kind`) into `host` close a cycle? Used to
// refuse the occurrence at add time instead of discovering it at render time.
bool WouldCycle(const AssemblyDocument& host, uint64_t hostSlotId,
                uint64_t refId, OccurrenceRef kind,
                const AssemblyResolver& asmById, std::string* why = nullptr);

// Every document version in `top`'s subtree, so a caller can tell whether
// anything below it changed. Keyed by slot id: part versions and, for nested
// assemblies, their own document versions too. A top-level assembly that
// stamps only its DIRECT parts cannot see an edit inside a sub-assembly.
// A part's stamp also folds in its configurations' revision: editing a
// configuration a placement uses moves no Version. (Choosing another is an
// edit of the assembly, which its own Version says.)
std::vector<std::pair<uint64_t, uint64_t>>
SubtreeVersions(const AssemblyDocument& top, const PartResolver& partById,
                const AssemblyResolver& asmById, int maxDepth = 8);

// Every (part, configuration) placed anywhere in `top`'s subtree, once each,
// in walk order -- the documents a consumer that copies the subtree needs.
std::vector<std::pair<uint64_t, uint64_t>>
SubtreePartConfigurations(const AssemblyDocument& top,
                          const AssemblyResolver& asmById, int maxDepth = 8);

// ---- Assembly mass aggregation (finding #5) -------------------------------
// One placed occurrence's mass contribution, in WORLD space. Volume and mass
// are rigid-transform invariant (occurrence transforms are translate+rotate,
// never scaled); the center of mass is the part-local CoM carried through the
// occurrence matrix.
struct OccurrenceMass {
  uint64_t occurrenceId = 0;
  std::string name;
  uint64_t partId = 0;
  double volume = 0.0;          // mm^3
  glm::dvec3 centerOfMass{0.0}; // world space
  bool massKnown = false;       // false when the part has a density-less body
  double massG = 0.0;           // valid when massKnown
  // About centerOfMass, world axes, in g mm^2; valid when massKnown.
  glm::dmat3 inertiaGmm2{0.0};
  // Its bodies whose mass is an override (Measure::DocumentMass::overridden).
  std::vector<std::string> overridden;
  // Its bodies weighed as laid up (Measure::DocumentMass::laidUp).
  std::vector<std::string> laidUp;
  // Grams by source (Measure::DocumentMass::bySource); valid when massKnown.
  std::map<std::string, double> bySource;
  // The whole id chain from the weighed assembly to this leaf (the root
  // occurrence, then every id below it): what a mass group names.
  std::vector<uint64_t> chain;
  // A spread mass item's factor on it (1 = none).
  double spreadFactor = 1.0;
  // The part weighed (its opposite hand on a mirrored leaf): what a reader
  // asks bought or made. Valid while the documents are.
  const Document* part = nullptr;
};

// A mass item as weighed (docs/assemblies/README.md#mass-items): where it
// landed in the world, through the placement of the (sub-)assembly that
// holds it.
struct ItemMass {
  uint64_t id = 0;
  std::string name;
  std::string path;          // the sub-assembly placement it came through
  std::vector<uint64_t> via; // that placement's id chain (empty: the top)
  double massG = 0.0;
  MassBasis basis = MassBasis::Unset;
  std::string note;
  std::string place;            // "at" | "on" | "spread"
  std::vector<uint64_t> on;     // "on": the whole chain it rides on
  glm::dvec3 centerOfMass{0.0}; // world; a spread item's: what it is on
  glm::dmat3 inertiaGmm2{0.0};  // about centerOfMass, world axes
  double factor = 1.0;          // a spread item's scale on what it is on
  bool resolved = true;
  bool hidden = false; // on a hidden or suppressed occurrence: weighs nothing
  std::string why;     // why it is unresolved
};

// A part of an assembly's mass, read off its MassProperties: a group, what
// no group holds, or a selection (docs/assemblies/README.md#mass-groups).
struct MassShare {
  std::string name;
  bool massKnown = true;
  double massG = 0.0;
  glm::dvec3 centerOfMass{0.0};
  glm::dmat3 inertiaGmm2{0.0}; // about centerOfMass, world axes
  std::map<std::string, double> bySource;
  int leaves = 0, items = 0;
  std::vector<std::string> unknown;   // what in it could not be weighed
  std::vector<size_t> occurrenceRows; // AssemblyMass::occurrences it holds
};
// The share of `am` whose leaves `takeLeaf` and whose items `takeItem` take.
MassShare
ShareOf(const struct AssemblyMass& am, const std::string& name,
        const std::function<bool(const std::vector<uint64_t>&)>& takeLeaf,
        const std::function<bool(const struct ItemMass&)>& takeItem);
// Whether `chain` is `prefix` or below it.
bool ChainUnder(const std::vector<uint64_t>& chain,
                const std::vector<uint64_t>& prefix);
// Each of `groups` over `am`, then `ungrouped` (what none holds, named so).
// A leaf belongs to the group naming the occurrence nearest it up the tree.
// An item belongs to the group naming it; else, riding on or placed through
// an occurrence, to that occurrence's group; else to none.
std::vector<MassShare> GroupShares(const struct AssemblyMass& am,
                                   const std::vector<MassGroup>& groups);

// What MassProperties weighs beyond the visible leaves.
struct MassOptions {
  bool items = true; // the mass items (mass_properties {items: false})
};

// The inertia of masses about their common centre, world axes, g mm^2: each
// one's own (about its centre, world axes) carried there by the parallel
// axis theorem. `centre` is the common centre.
struct PointInertia {
  double massG = 0.0;
  glm::dvec3 centre{0.0};
  glm::dmat3 inertiaGmm2{0.0};
};
glm::dmat3 InertiaAbout(const std::vector<PointInertia>& parts,
                        const glm::dvec3& centre);

// Combined mass properties of an assembly: the total plus a per-occurrence
// breakdown, all in world space. Suppressed (by the active configuration) and
// invisible occurrences are skipped — the BOM convention. `massKnown` is false
// (and `massG` left 0) when any contributing occurrence's mass is unknown, but
// volume and a world centre are always aggregated: the centre of MASS when
// every mass is known, else the volume centroid (which `massKnown` false
// labels). An occurrence
// whose part is missing or fails its mass computation is skipped and named in
// `skipped`.
struct AssemblyMass {
  std::vector<OccurrenceMass> occurrences;
  double volume = 0.0;
  glm::dvec3 centerOfMass{0.0}; // world; by mass when massKnown, else volume
  bool massKnown = true;
  double massG = 0.0;
  // Every occurrence's inertiaGmm2 carried to centerOfMass (parallel axis),
  // g mm^2, world axes; valid when massKnown.
  glm::dmat3 inertiaGmm2{0.0};
  std::vector<std::string> skipped; // occurrences that could not be measured
  // "<occurrence path>/<body>" for every body weighed by its mass override.
  std::vector<std::string> overridden;
  // "<occurrence path>/<body>" for every body weighed as laid up.
  std::vector<std::string> laidUp;
  // Grams by source, every occurrence's summed; valid when massKnown.
  std::map<std::string, double> bySource;
  // The mass items weighed (MassOptions::items), and every one that could
  // not be (`unknown` names them: the total's mass is then unknown).
  std::vector<ItemMass> items;
  std::vector<std::string> unknown;
};

// The bodies of a leaf that a simulation lays up, by body index: what
// MassProperties weighs them as (the BOM's own, ui::LaidUpOf). nullptr
// weighs every body solid.
using LaidUpResolver =
    std::function<Measure::LaidUpBodies(const FlatInstance&)>;

// Aggregate every visible, non-suppressed occurrence's part mass into world
// space. Reuses Measure::MassOfBodies per part, then transforms each CoM by the
// occurrence matrix. Does not touch the document (a pure read).
// `asmById` (A5) makes this see through sub-assemblies: without it, an
// occurrence that references an assembly resolves to no part and its whole
// subtree weighs nothing. Pass a resolver that returns nullptr for everything
// to get the pre-A5, top-level-only behaviour.
AssemblyMass MassProperties(const AssemblyDocument& asmDoc,
                            const PartResolver& partById,
                            const AssemblyResolver& asmById = nullptr,
                            const LaidUpResolver& laidUpOf = nullptr,
                            const MassOptions& options = {});

// Every placement of a sub-assembly under `top` (and `top` itself first,
// with an empty chain): its document, where it stands, its id chain from
// `top`, its path of names, whether its insides are reflected (the parity of
// the mirrors down to it) and whether it is shown. What a mass item of a
// sub-assembly is placed through.
struct AssemblyPlacement {
  const AssemblyDocument* doc = nullptr;
  uint64_t assemblyId = 0; // its slot id; 0 for `top`
  glm::dmat4 world{1.0};
  std::vector<uint64_t> chain;
  std::string path;
  bool mirrored = false;
  bool visible = true;
};
std::vector<AssemblyPlacement>
AssemblyPlacements(const AssemblyDocument& top, const PartResolver& partById,
                   const AssemblyResolver& asmById);

// Where a mass item of `asmDoc` at a point stands in its world (`flat` is
// asmDoc's Flatten), or nullopt with `why`: a spread item has no point of its
// own, and an occurrence or Frame that is gone none either.
std::optional<glm::dvec3> MassItemWorld(const MassItem& item,
                                        const std::vector<FlatInstance>& flat,
                                        std::string* why = nullptr);

} // namespace assembly
