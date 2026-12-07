// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "cad/CADKernel.h"
#include "core/ElementMap.h"
#include "core/ExprValue.h"
#include "core/Expression.h"
#include "core/ImportPlacement.h"
#include "core/SheetMetal.h"
#include "core/Units.h"
#include "core/io/ImportUpAxis.h"
#include "core/mesh/Representation.h"
#include "core/mesh/Segment.h"

#include <cstdint>
#include <functional>
#include <glm/glm.hpp>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

// A visual override SEPARATE from the physical material
// (docs/rendering/materials.md#appearance-override): every unset field inherits
// from the material, so physics (density, FEM, BOM) never sees this. Persisted
// on the creating feature (v54), stamped onto its bodies each regeneration, and
// STRIPPED from the regen chain hash — recoloring never rebuilds B-Rep.
struct Appearance {
  // LINEAR base colour: the shaders light it as linear and the STEP/GLB
  // writers are handed it as linear. A mid-grey written as sRGB 0.5 renders as
  // about 0.73 — so a casting that should read grey wants ~0.2. The tone
  // curve (render/ToneCurve.h) displays a lit linear colour about as its sRGB
  // encode, so a photograph's colour converted with c^2.2 renders as picked.
  std::optional<glm::vec3> color;
  std::optional<float> roughness; // 0..1
  std::optional<float> metallic;  // 0..1
  bool Any() const {
    return color.has_value() || roughness.has_value() || metallic.has_value();
  }
};

// What a body WEIGHS, when its material's density does not say it: an
// envelope (a solid tyre torus, a cell block modelled as one prism, a
// sandwich panel no library row is) (docs/inspect/README.md#mass-overrides).
// The material still says what the body IS (look, stiffness, grade, CAM
// class); this says what it weighs, in one of two forms, never both:
// `densityKgM3` (its stuff weighs this per volume: continued like the
// material, through a re-owning feature and into a Derived copy) or `massG`
// (this body weighs exactly this, spread evenly over its volume: a property
// of that one body, so a Boolean, a pattern or a Split does not carry it).
// Held on the creating feature (v240), stamped onto Body::massOverride, and
// out of the regen chain hash like the material. Measure::MassOfBodies is
// the one reader.
struct MassOverride {
  std::optional<double> densityKgM3;
  std::optional<double> massG;
  bool Any() const { return densityKgM3.has_value() || massG.has_value(); }
  bool operator==(const MassOverride&) const = default;
};
// "" when `o` is one a body may carry (at most one form, positive and
// finite), else why not.
std::string MassOverrideRefusal(const MassOverride& o);

// An appearance override on ONE face of a body (v164,
// docs/rendering/materials.md#a-face-of-its-own): a wall brick outside and
// plaster inside. Held on the body's CREATING feature beside the body-level
// override and keyed by the face's element name (topological naming), so it
// survives upstream edits that renumber faces — and a face a later cut made
// is still a face of the body, named in its ElementMap. Resolved to a face
// index at every regeneration (Document::Regenerate's appearance stamp); a
// name that no longer resolves is REPORTED (Feature::UnresolvedFaceLooks),
// never dropped. Unset fields inherit from the body's own look. Like the
// body override it is stripped from the regen chain hash.
struct FaceAppearance {
  std::string element; // a MappedName in the body's ElementMap
  Appearance look;
};

// A named solid produced by regenerating the feature list. `material` is a slug
// into the render-layer material library (empty = default); it is transient
// like the shape — the feature that creates the body stamps its own material
// here on every regeneration.
struct ThreadRegion {
  ElementRef face;
  std::string designation;
  double length = 0.0, minimumEngagement = 0.0;
  bool external = false;
  // A left-hand thread engages only a left-hand one: a rod end's LH shank in
  // a RH tapped hole is a clash, never relieved
  // (docs/parts/README.md#rod-ends).
  bool rightHand = true;
};

// A retaining ring's GRIP, stamped on both sides of it by the feature that
// knows it (docs/parts/README.md#a-ring-in-its-groove): the groove a
// RetainingRingGroove cut (`face` its floor) and the ring a RetainingRing is
// (`face` the face that grips: a DIN 471 ring's bore, a 472 ring's outside).
// A ring is drawn at its FREE diameter, so seated in its groove it overlaps
// the floor by (d2 - d3)/2 — the grip that holds it, not a clash. A contact
// check relieves exactly that annulus, and only where a ring and a groove of
// the same standard and size are coaxial and the ring lies within the
// groove's width; anything else either overlaps is still a clash. The
// ThreadRegion idea, for a ring. Transient: stamped every regeneration, and
// carried by the geometry cache.
struct RingGrip {
  ElementRef face;
  uint64_t featureId = 0; // the RetainingRing / RetainingRingGroove
  std::string standard;   // "din471" | "din472"
  double size = 0.0;      // the nominal shaft or bore diameter, mm
  bool groove = false;    // the groove's floor (else the ring's grip face)
};

// A snap hook's NOSE, stamped by the SnapHook that made it
// (docs/inspect/README.md#designed-overlaps): the part of the hook that is
// MEANT to pass through another part, because the beam bends out of the way
// by exactly its depth. A contact check relieves an overlap that lies inside
// the nose -- between the beam's front face and `undercut` proud of it, over
// the last `lip` of the hook to its tip, across its width -- and nothing
// else: what reaches past the nose into the beam is still a clash. Where the
// nose is comes from the two faces, read on the body as it is placed, so it
// follows the body wherever a check puts it. Transient: stamped every
// regeneration, and carried by the geometry cache.
struct SnapNose {
  ElementRef front;       // the beam's face the nose stands on (flank_front)
  ElementRef tip;         // the hook's end face
  uint64_t featureId = 0; // the SnapHook
  std::string hook;       // its name, for a report
  double undercut = 0.0;  // how proud the nose stands, mm
  double lip = 0.0;       // its length back from the tip, mm
  double width = 0.0;     // across the hook, mm
};

// A thread a feature put on a face of this body, whatever it is for: a
// `Thread` feature, or a Hole with a tapped fit, on each bore it drilled.
// Written down by the feature that knows it, as a bend is, so a consumer
// that has only the bodies -- the CAM thread mill
// (docs/cam/operations.md#thread-mill) -- reads the thread rather than
// guessing it back from a diameter. Unlike `ThreadRegion` it claims nothing
// about engagement. Transient: stamped every regeneration, never saved.
struct ThreadMark {
  ElementRef face;         // the cylindrical face
  uint64_t featureId = 0;  // the Thread (or Hole) that says so
  std::string designation; // canonical when the tables know it
  double majorDia = 0.0;   // D, mm (0 = custom: from the face)
  double pitch = 0.0;      // P, mm
  std::string threadClass; // "2B", "6H"; empty = not stated
  bool rightHand = true;
  bool external = false;
  double length = 0.0; // threaded length from the face's start; 0 = all
  bool modeled = false;
  double flankDeg = 30.0; // half the thread angle; 30 = the ISO/UTS profile
};

// A hole a Hole feature drilled into this body, written by the feature that
// knows it (docs/modeling/holes-and-threads.md#hole), as a thread is: what a
// consumer that has only the bodies -- the CAM drill derivation, the job's
// list of what it does not cut
// (docs/cam/simulation.md#what-the-job-does-not-cut)
// -- reads rather than guessing a hole back from a cylinder. Transient.
struct HoleMark {
  ElementRef bore;        // the cylindrical bore face
  uint64_t featureId = 0; // the Hole
  std::string feature;    // its name, for a finding to say
  double diameter = 0.0;  // mm
  double depth = 0.0;     // mm, the full-diameter depth; 0 when through
  bool through = false;
  // The included angle of the drill point at a blind floor, degrees; 180 is
  // a flat floor. Read as modelled: the cone below the bore is the part's.
  double pointAngleDeg = 180.0;
  std::string thread; // a tapped fit's thread ("M4"); empty otherwise
};

// A tolerance on this body's faces, as a CAM job reads it
// (docs/cam/operations.md#tolerance-bands): a SIZE band on a round face --
// its deviations on the DIAMETER, mm, at the face's own size -- or, with
// `reference` set, a DISTANCE band between two level faces, its deviations
// on that distance; and how a person names it ("K7", "+0.05/-0.02").
// Stamped by the job when it assembles its bodies (ui::JobBodies) from the
// part's tolerances, which live outside the regeneration chain; empty
// everywhere else. Transient.
struct FaceBand {
  ElementRef face;
  ElementRef reference; // set: a distance from `face` to it
  double lower = 0.0, upper = 0.0;
  std::string label;
};

// A SIZE BAND on a round face, as the contact checks read it
// (docs/tolerances/README.md#press-fits): how far the face's diameter may come
// out from the size it is made at, from a size tolerance (an ISO 286 class or
// explicit deviations) or a generated bearing ring's ISO 492 band. Two
// coaxial faces of placed parts, one inside the other, both banded, whose fit
// allows interference, are a PRESS FIT: Measure::ContactBetween relieves
// their overlap up to the fit's maximum interference, and anything past it is
// still a clash. Stamped on a part's bodies by the Document from what it
// already stores (core/FitBands.h): tolerances live outside the regeneration
// chain, so no feature can stamp them. Transient, never saved.
struct FitBand {
  ElementRef face;
  // Signed deviations on the DIAMETER, mm, from the size the face is MADE at
  // (the modelled diameter, less `allowance` on a printed part).
  double lower = 0.0, upper = 0.0;
  // A printed part's process allowance on the diameter
  // (docs/tolerances/README.md#printed-parts): the model carries it, so the
  // print comes out at the modelled diameter less this. 0 otherwise.
  double allowance = 0.0;
  // Which side the band itself says it is: an uppercase class or a bearing's
  // bore is a hole, a lowercase class or a bearing's outside a shaft.
  // Explicit deviations say neither, and the geometry decides.
  enum class Side : uint8_t { Either, Hole, Shaft };
  Side side = Side::Either;
  // v179: a printed press's band (Tolerance::printedPress), read from the
  // part's print profile. It pairs only with another, and `label` is then
  // the profile it came from ("'K5 PLA on P1S' (fdm pla)").
  bool printedPress = false;
  std::string label; // "K7", "+0.010/-0.020", "6005 outside (ISO 492 normal)"
};

// A bend a sheet feature MADE, written down rather than measured back off the
// cylindrical faces afterwards
// (docs/sheetmetal/README.md#bends-are-recorded-never-recognised). Unfolding is
// then arithmetic over a graph of these — BA = angle * (R + K*t) — instead of
// surface development, which is what makes refold(unfold(x)) == x a property
// a test can assert rather than a tolerance to hope about.
//
// Transient like the shape and the element map: the producing feature stamps
// it on every regeneration, and nothing about it is serialized.
struct BendRegion {
  uint64_t featureId = 0; // the feature that made this bend
  glm::dvec3 axisOrigin{0.0};
  glm::dvec3 axisDir{0.0, 0.0, 1.0};
  double radius = 0.0; // INSIDE radius, mm
  double width = 0.0;  // how far the bend runs along its axis, mm
  // Radians, always > 0. Whether a bend is UP or DOWN is not stored: it is
  // only meaningful from one side of the blank, and sheet::FoldsToward
  // answers it for the side asked about. A sense stored against axisDir
  // flipped with whichever way the picked edge happened to run.
  double angle = 0.0;
  // A hem: folded flat on itself rather than bent round a die, so its radius
  // is the gap the return leaves and is deliberately far under what the
  // material takes. Nothing downstream can tell that from the radius alone,
  // and check_sheet_metal fired the minimum-radius violation on every hem
  // until this said so.
  bool crushed = false;
  double kFactor = 0.0;
  // Where that K came from ("table:steel R/t<2", "rules", "override"). A bend
  // whose K nobody can trace is a bend nobody can argue with when the part
  // comes back the wrong length.
  std::string kSource;
  ElementRef parentFace, childFace; // the flat panels it joins
  ElementRef innerFace, outerFace;  // the cylindrical faces themselves

  // The frame the bend was built in, which is what makes this record
  // self-contained: `parentDir` is the in-plane direction the PARENT panel
  // runs toward the bend, `upDir` the parent face's outward normal. The
  // child's direction is cos(angle)*parentDir + sin(angle)*upDir, and
  // unfolding is a rotation about parentDir x upDir. Without them the
  // unfolder would have to re-derive a frame from the cylinders, which is
  // exactly the measuring-it-back-afterwards this design avoids.
  glm::dvec3 parentDir{1.0, 0.0, 0.0};
  glm::dvec3 upDir{0.0, 0.0, 1.0};

  // Filled by the unfolder, zero on a folded body: how much flat stock the
  // bend eats (the neutral arc), and the crease centreline in the FLAT
  // pattern — what a bend line is drawn from, and what the DXF puts on its
  // BEND_UP / BEND_DOWN layer.
  double allowance = 0.0;
  glm::dvec3 flatA{0.0}, flatB{0.0};
  // Set on a body that has ALREADY been flattened. The angle and radius stay
  // (a bend note says "UP 90 R2.25"), so without this a second flatten would
  // cheerfully unfold a blank a second time and hand back a longer one.
  bool flat = false;
  // On a flat crease: the Unfold (or FlatPattern) feature that flattened it,
  // and where its PARENT panel went — the transform from the coordinates the
  // bend record above is written in to where that panel sits now. Together
  // with the record, that is everything Refold needs to put the bend back, so
  // nothing about the fold has to be measured off the flat geometry. Kept
  // current: a later Unfold that moves this crease composes onto it.
  uint64_t unfoldedBy = 0;
  glm::dmat4 parentPlace{1.0};

  // Where a mitred corner cut this bend short: planes (a point, and the
  // normal of the side the bend KEEPS), in the same coordinates as the record
  // above. Two flanges meeting at a corner occupy overlapping space, so
  // without these the unfolder would sweep the neighbour's bend into this
  // one's and call it material added.
  struct Trim {
    glm::dvec3 point{0.0};
    glm::dvec3 normal{0.0, 0.0, 1.0};
  };
  std::vector<Trim> trims;
};

struct Body {
  std::string name;
  CADShape shape;
  std::string material;
  // Stable id of the feature that *created* this body (a primitive, or an
  // extrude/revolve in NewBody mode). Add/Cut modify a body without changing
  // it, so it survives fusing. Transient like the shape — stamped every
  // regeneration; lets features reference a whole body by its producer
  // (BooleanFeature). 0 = unstamped.
  uint64_t createdBy = 0;

  // Stable names for this body's faces (topological naming). Transient,
  // rebuilt each regeneration by the feature that produced or last modified
  // the body — every solid feature names its output.
  ElementMap elementMap;

  // Optional display color carried in from interchange (XCAF import) — a
  // viewport appearance, NOT a physical material (FEM still requires an
  // explicit material). Transient like the shape; the importing feature
  // stamps it every regeneration. Renderers prefer material > this > palette.
  // Last on purpose: existing aggregate inits stop at createdBy.
  bool hasDisplayColor = false;
  glm::vec3 displayColor{0.0f};

  // Which part of a CAM JOB this body came from (v73), stamped when the job
  // assembles its body list (ui::JobBodies). Transient like the shape, and 0
  // everywhere else -- a job is the only thing that puts several parts'
  // bodies in one vector, which is exactly when an ElementRef alone stops
  // naming one face (docs/cam/README.md#the-model).
  uint64_t jobPartId = 0;

  // User appearance override, stamped from the creating feature after each
  // regeneration (Document::Regenerate post-pass keyed on createdBy).
  // Renderers prefer: appearance > material > displayColor > palette.
  Appearance appearance;
  // Per-face overrides (FaceAppearance, above), stamped beside `appearance`:
  // face index (TopExp_Explorer order, as triangleFaces and picking count
  // them) -> the override that resolved to it. Transient.
  std::map<int, FaceAppearance> faceAppearances;

  // A ghost, not this part (a Derived feature with `reference: true`,
  // docs/modeling/derived.md#reference-bodies-ghosts): here to be drawn on —
  // sketch-on-face, external geometry, hole centres, a mate connector — and
  // absent from everything that treats a body as matter: mass and BOM, export,
  // CAM, the FEM mesh, Add/Cut and Boolean operands, the assembly's placed
  // bodies. Transient like the shape, stamped by the creating feature.
  bool reference = false;
  std::vector<ThreadRegion> threadRegions; // derived opt-in contact semantics
  // A retaining ring or its groove (RingGrip, above): the same opt-in.
  std::vector<RingGrip> ringGrips;
  // A snap hook's nose (SnapNose, above): the same opt-in.
  std::vector<SnapNose> snapNoses;
  // The bends this body carries, in the order the features made them.
  std::vector<BendRegion> bends;
  // Every thread on this body's faces (ThreadMark, above).
  std::vector<ThreadMark> threads;
  // Every hole a Hole feature drilled into it (HoleMark, above).
  std::vector<HoleMark> holes;
  // The size tolerances a CAM job read off its part (FaceBand, above).
  std::vector<FaceBand> bands;
  // Every size band its round faces carry, for the contact checks' press
  // fits (FitBand, above).
  std::vector<FitBand> fitBands;
  // A Derived copy's SOURCE body: the createdBy it has in the source part
  // (0 for every body that is not a copy). Transient, stamped by the Derived
  // feature: what a plate's piece reads its source part's per-body print
  // settings by (core/PrintSettings.h).
  uint64_t derivedFrom = 0;

  // A MESH BODY's triangles (docs/interchange/README.md#mesh-bodies): an
  // imported mesh kept as it is, in the part's coordinates. `shape` is then
  // empty, the element map holds the one element `<id>/b<k>/mesh`, and
  // everything that needs a B-Rep refuses the body by name
  // (MeshBodyRefusal). Transient like the shape; shared, never written.
  std::shared_ptr<const mesh::TriMesh> mesh;
  [[nodiscard]] bool IsMesh() const { return mesh != nullptr; }
  // The feature that made a B-Rep body a mesh -- "Cradle 'Holder'", a
  // Boolean with a mesh operand -- or empty for an imported one: what
  // MeshBodyRefusal names, since the way on then is to move the B-Rep work
  // before it (docs/modeling/README.md#after-a-cradle). Transient.
  std::string meshSince;
  // What it weighs when not its material's density (MassOverride, above),
  // stamped from the creating feature beside `material`. Transient.
  MassOverride massOverride;
};

// Why `what` (a feature, a tool, an RPC: "Fillet", "a mate") cannot use
// `body`, or "" when it can: a mesh body has no faces or edges to give it.
// The one helper every B-Rep-only consumer asks, so the refusal names the
// body and the way on the same way everywhere.
std::string MeshBodyRefusal(const Body& body, const std::string& what);

// The body's bounding box: its shape's, or its mesh's. False (and zeros)
// when it has neither.
// `tight` is CADShape::GetBoundingBox's, for a B-Rep; a mesh's box is its
// vertices', always tight.
bool BodyBounds(const Body& body, glm::dvec3& lo, glm::dvec3& hi,
                bool tight = false);

// `body` carried by `xf`: its shape, or its mesh. Where an assembly places
// a part's bodies.
Body PlacedBody(const Body& body, const glm::dmat4& xf);

class Feature;
class Document;

// What a feature sees while executing during regeneration: the bodies built
// so far, and read access to the features strictly BEFORE it in the history
// (a feature can only reference what already exists — e.g. an extrude can
// only consume an earlier sketch).
struct Configuration;
namespace printfit {
struct Process;
}

struct RegenContext {
  std::vector<Body>& bodies;
  const std::vector<std::unique_ptr<Feature>>& features;
  size_t currentIndex;
  // The document's evaluated parameter values (never null during a normal
  // regeneration); what expression-driven fields were evaluated against.
  const SymbolTable* symbols = nullptr;
  // The document's asset store (v49 image pixels, a Derived feature's
  // snapshot B-Reps), read-only: what a feature whose geometry comes from
  // bytes rather than parameters loads from. Null only in a hand-built
  // context.
  const std::map<std::string, std::vector<unsigned char>>* assets = nullptr;

  // The document's sheet-metal rules, or null when the part is not sheet
  // metal. A flange REFUSES rather than guessing a thickness, so this being
  // null is a reportable state and not a default to fall back on.
  const sheet::SheetMetalRules* sheetMetal = nullptr;

  // The configuration the document is regenerating under, or null for the
  // authored model. A reference resolves through the SAME suppression the
  // regeneration loop uses (Document::EffectiveSuppressed): reading only a
  // feature's authored flag made a sketch a configuration turns ON invisible
  // to the revolve built on it, and one it turns OFF still referable.
  const Configuration* configuration = nullptr;

  // How the part is made, when it is printed (Document::PrintProcess), else
  // null. A Hole's clearance fit is modelled at its size plus the process's
  // hole allowance (docs/tolerances/README.md#printed-parts); the regen hash
  // folds the process into exactly those holes, so nothing else rebuilds.
  const printfit::Process* print = nullptr;
  // The part's print direction in its own frame, unit (the part's print
  // settings' `direction`, else +Z): the way a teardrop hole's point faces
  // (docs/modeling/holes-and-threads.md#printed-holes).
  glm::dvec3 printUp{0.0, 0.0, 1.0};

  // A Template instance executes its expanded features against this same
  // context (docs/modeling/templates.md#expansion): `inner` lists them and
  // `innerIndex` is the one executing, so a reference inside the template
  // finds the template's own earlier features first, then the document's.
  // Null everywhere else.
  const std::vector<std::unique_ptr<Feature>>* inner = nullptr;
  size_t innerIndex = 0;

  // Searches inner[0, innerIndex), then features[0, currentIndex), by
  // stable id; nullptr if absent or suppressed.
  const Feature* FindById(uint64_t id) const;
};

// Moves the marks a face carries (a hole's, a thread's) onto its renamed
// self after a feature modified it: what the regeneration loop runs after
// every feature, and a Template instance after each feature it expands.
void FollowModifiedFaces(std::vector<Body>& bodies);

// The size that fits, beside a blend's error
// (docs/modeling/README.md#the-size-that-fits): a Fillet or Chamfer that does
// not build at the size asked searches for the largest that does
// (core/BlendFit.h), and says it here as well as in its sentence.
// `regen.failed[].fits` and the refusal's `diagnostic` carry it. Set and
// cleared with the error; transient like it.
struct FitHint {
  std::string param;             // the feature's field: "radius"
  double askedMm = 0.0;          // the size asked
  std::optional<double> fitsMm;  // the largest that built; none: nothing did
  std::optional<double> failsMm; // the least known to fail
  std::string basis = "built";   // "built" | "bound" (refused unbuilt)
  std::string element;           // the face or edge whose bound decided it
  bool stopped = false;          // the search was cancelled part way
};

// One step in the parametric history. Features are executed in order by
// Document::Regenerate() to rebuild the model from scratch, so they must be
// deterministic and self-contained (all inputs are parameters, never live
// geometry).
class Feature {
public:
  virtual ~Feature() = default;

  const std::string& GetName() const { return m_name; }
  void SetName(const std::string& name) { m_name = name; }

  // Material slug (into the render-layer material library) applied to any body
  // this feature creates. Empty = default. Persistent + serialized; a feature
  // that only modifies existing bodies (extrude add/cut) leaves their material
  // untouched.
  const std::string& GetMaterial() const { return m_material; }
  // REFUSES an unrecognised slug, naming what is accepted (empty stays legal
  // and means default). This is the one funnel every ingress runs through —
  // the set_material RPC, and FeatureFromJson, which is what add_feature,
  // modify_feature and document load all use. Before it validated,
  // add_feature(feature={..., "material":"unobtanium"}) was accepted and the
  // bad string sat on the feature until a renderer or a mass query tripped
  // over it.
  void SetMaterial(const std::string& material);

  // Does this feature work out its body's material itself, rather than just
  // stamping m_material? Derived inherits the SOURCE body's when its own is
  // empty, and a Fastener defaults to steel — so neither can be re-stamped
  // from m_material after a cached regeneration. Everything else can, which
  // is what lets Document strip `material` from the chain hash and makes a
  // recolour a cache hit instead of a full rebuild of the part.
  virtual bool StampsOwnMaterial() const { return false; }

  // The feature whose body this one's body CONTINUES, when it re-owns one: a
  // Boolean's target, a body pattern's or mirror's seed, the body a Split
  // cut. Such a feature erases the body it was given and makes a new one
  // owned by itself, so the material stamp (keyed on the creating feature)
  // would otherwise hand the result this feature's own material, empty unless
  // someone set one. With one, an empty material here means the source's,
  // followed back through a chain of them
  // (docs/rendering/materials.md#the-feature-that-holds-a-material). 0 = none.
  virtual uint64_t MaterialSource() const { return 0; }

  // What the bodies this feature creates weigh, over their material's
  // density (MassOverride; persistent, v240). Empty = the material's.
  // REFUSES an override MassOverrideRefusal refuses, as SetMaterial refuses
  // a slug: the one funnel set_mass_override and FeatureFromJson share.
  const MassOverride& GetMassOverride() const { return m_massOverride; }
  void SetMassOverride(const MassOverride& o);

  // Visual override applied to this feature's bodies on top of the material
  // (persistent + serialized, v54). Empty (no field set) = pure material.
  const Appearance& GetAppearance() const { return m_appearance; }
  void SetAppearance(const Appearance& appearance) {
    m_appearance = appearance;
  }
  // Per-face overrides on this feature's bodies (FaceAppearance; persistent,
  // v164), in the order they were set.
  const std::vector<FaceAppearance>& GetFaceAppearances() const {
    return m_faceAppearances;
  }
  void SetFaceAppearances(std::vector<FaceAppearance> faces) {
    m_faceAppearances = std::move(faces);
  }
  // Sets the override on `element`, replacing one already there; an EMPTY
  // look removes it. Returns whether `element` carried one before.
  bool SetFaceAppearance(const std::string& element, const Appearance& look);
  // The face overrides whose element name resolved to no face of any body
  // this feature created, at the last regeneration. Transient: stamped by
  // Document::Regenerate with the appearance, and reported in every
  // regeneration summary (remote::RegenSummaryJson) and in get_state.
  const std::vector<std::string>& UnresolvedFaceLooks() const {
    return m_unresolvedFaceLooks;
  }
  void SetUnresolvedFaceLooks(std::vector<std::string> names) {
    m_unresolvedFaceLooks = std::move(names);
  }

  // Stable identity for feature->feature references (an extrude names its
  // sketch by id, which survives reordering and undo). 0 = unassigned; the
  // Document assigns ids on insert and serialization round-trips them.
  uint64_t GetId() const { return m_id; }
  void SetId(uint64_t id) { m_id = id; }

  virtual std::string TypeName() const = 0;

  // A deep copy of this feature — id, name, material and all, and the state
  // its last Execute left (a cut tool's shape and element map). Duplicating a
  // tab clones the document through here, and the regeneration cache keeps a
  // clone of every evaluation, which CopyDerivedState restores from. PURE
  // virtual on purpose, so a new feature type cannot arrive without one; a
  // runtime table could be forgotten, and the copy would then silently lose
  // that feature. Each override is `make_unique<T>(*this)`; Import and
  // Template write their copy constructors, since they hold owning pointers.
  [[nodiscard]] virtual std::unique_ptr<Feature> Clone() const = 0;

  // Makes this feature what its Execute left it as, from `executed`: a
  // Clone() of this same feature (same type, id and chain hash) taken right
  // after it executed. The regeneration cache calls it on a hit, because the
  // hit may come from ANOTHER history than the one this object last executed
  // in — undo, a value set back — and everything Execute leaves on the
  // object (a cut's tool, a frame's placement, a sketch's resolved plane, a
  // hole's thread-fit diameter, the error and warning it raised) is then
  // that other history's
  // (docs/architecture.md#the-document-model-and-regeneration).
  //
  // PURE virtual for the reason Clone() is: a new feature type has to say
  // what its Execute retains. Nearly every one says RestoreExecuted<Self>,
  // which copies the whole object except what the chain hash leaves out
  // (appearance, material), so a member added later cannot be forgotten;
  // test_conventions.cpp holds the overrides to that.
  virtual void CopyDerivedState(const Feature& executed) = 0;

  // Whether Execute may write into what the feature is keyed on something
  // the inputs it ran on fix -- a direct edit records the fingerprint of an
  // imported face the first time it sees it. Document::Regenerate then
  // files the evaluation under the key the feature has after it, so the
  // next regeneration hits. Not for a feature whose written value feeds its
  // next evaluation (a sketch's solved positions solve again from where they
  // ended): keyed afresh, that would serve the first solve where a load
  // solves twice.
  virtual bool RecordsWhatItIsKeyedOn() const { return false; }

  // The regeneration status `executed` was left with: error, warning and
  // the after-an-earlier-failure flag. Part of every CopyDerivedState, and
  // applied on its own by a hit whose object already holds that evaluation
  // (an expression error stamped after the last one is not its).
  void CopyRegenStatus(const Feature& executed) {
    m_error = executed.m_error;
    m_fitHint = executed.m_fitHint;
    m_warning = executed.m_warning;
    m_errorAfterEarlierFailure = executed.m_errorAfterEarlierFailure;
  }

  // The chain hash of the evaluation this object's derived state is from —
  // the last Execute, or the last CopyDerivedState — stamped by
  // Document::Regenerate; 0 = none (a feature fresh from JSON, or one an
  // undo put back). Lets a cache hit skip the restore when the object is
  // already that evaluation. Transient, never serialized.
  [[nodiscard]] size_t DerivedFor() const { return m_derivedFor; }
  void SetDerivedFor(size_t chainHash) { m_derivedFor = chainHash; }

  // Applies this feature to the model. Returns false on failure, which
  // aborts regeneration of subsequent features.
  virtual bool Execute(RegenContext& ctx) = 0;

  // Every number of this feature that can be an expression of the
  // variables, each handed to `visit` as an ExprSlot (core/ExprValue.h):
  // the Document evaluates them during regeneration, and variable rename,
  // delete and the literals lint read and rewrite their texts -- one hook
  // instead of a code path per feature. A slot whose JSON the serializer
  // does not write (an extrude's second distance when it is one-sided) is
  // still visited; the literals lint leaves it out.
  using ExprVisitor = ::ExprVisitor;
  virtual void VisitExprs(const ExprVisitor& visit) { (void)visit; }

  // Every OTHER feature of THIS history that this one names by stable id —
  // the edges of the dependency graph, which is how "what depends on this
  // feature?" gets answered (sketch edit rolls the model back to the first
  // consumer of the sketch, so the solid built FROM the sketch is not sitting
  // in front of it while you edit).
  //
  // PURE virtual for the reason Clone() is. A reference a feature forgets to
  // report is an edge the graph does not have, and the failure is silent: the
  // rollback simply leaves the offending solid on screen, looking like the
  // feature never worked. A runtime table could be forgotten; this cannot.
  //
  // Report ids unconditionally — 0, dangling and duplicate ids are all fine,
  // callers filter, and over-reporting only moves a rollback earlier while
  // UNDER-reporting is the silent failure above. The two exceptions:
  //   - an id a mode switch left stale (an AxisRef moved back to X keeps its
  //     sketchId) is not a dependency; VisitRefs(AxisRef) switches on kind.
  //   - an id naming something in ANOTHER document (a Derived feature's
  //     source part and the bodies it picks there) is not an edge of this
  //     history at all.
  // A body id IS an edge: Body::createdBy is the id of the feature that made
  // it, so a Shell naming a body names the feature that produced it.
  using RefVisitor = std::function<void(uint64_t)>;
  virtual void VisitFeatureRefs(const RefVisitor& visit) const = 0;

  // Ids this feature OWNS besides its own: a Template instance's expanded
  // features carry document ids of their own, minted once and stored on the
  // instance, so the names they give faces are unique to it
  // (docs/modeling/templates.md#names). The document keeps its id counter
  // ahead of them, and a feature naming one of them depends on this one.
  virtual void VisitOwnedIds(const RefVisitor& visit) const { (void)visit; }

  // Why this feature cannot be COMMITTED as it stands (empty = fine): an
  // input not there yet, or (a Thread) one the tables refuse. Distinct from
  // GetError(), which reports a regeneration failure: a fillet with no edges
  // regenerates perfectly happily and does nothing, so only the feature
  // itself can say that its inputs are not there yet. Checked when a
  // preview is accepted and when `add_feature` arrives over the RPC — not
  // by Regenerate, because an empty tool must still be able to open.
  [[nodiscard]] virtual std::string WhyIncomplete() const { return {}; }

  // Why this feature, complete, cannot act on `input` -- the bodies it
  // would execute on (the tip, for a feature added at the end) -- naming
  // what WOULD be accepted (empty = no objection). Checks that cost a look
  // at the bodies and nothing like a build: the element on no body or on
  // two, a fillet edge between tangent faces, a shell wall at least as thick
  // as the body there, a pattern of a feature that made no body. The same
  // checks guard Execute, which reports them as an error; `add_feature`,
  // `modify_feature` and the GUI's accept refuse with the document
  // unchanged instead of committing a feature that would only fail.
  [[nodiscard]] virtual std::string WhyRefusedOn(const std::vector<Body>& input,
                                                 const Document& doc) const {
    (void)input;
    (void)doc;
    return {};
  }

  // A DATUM: a feature whose output is not geometry — a plane, an axis, a
  // frame, a curve — but state computed in Execute and read afterwards (by
  // the overlays, by a mate connector, by the `frame` query).
  //
  // Baked geometry (docs/versioning/README.md#baked-geometry) replaces the BODY
  // list and executes nothing, which leaves that state at its default: a
  // datum plane draws at the origin, and a mate anchored to a Frame silently
  // resolves to the identity — the model loads, looks plausible and is
  // wrong. So Regenerate executes these on a baked open too. They are pure
  // arithmetic plus at most a face lookup, which is why this costs nothing
  // against the rebuild the bake avoids -- except a datum fitted to a mesh
  // (`from_fit`), which refits its region on the baked bodies: a grow and a
  // fit over the triangles round its point, not a rebuild. A feature that
  // CONTRIBUTES A BODY must never return true: its geometry is what the bake
  // carries.
  [[nodiscard]] virtual bool IsDatum() const { return false; }

  // A HEAVY feature may build off the frame
  // (docs/ui/long-operations.md#heavy-features): on a document that builds so,
  // a regeneration that reaches it uncached stops there and a background job
  // runs its Execute on deep copies of `input`. It goes there when BuildCostS
  // -- an estimate in seconds from what it would act on, never a constant per
  // type -- reaches heavy::kOffFrameS. Its Execute must read only the context's
  // bodies, the features it references (VisitFeatureRefs), the symbols and
  // the configuration, sheet-metal and print context; of the assets, only
  // an Import's stored copy of its file (heavy::Request::assets).
  // `print` is the part's print process (RegenContext::print), or null: a
  // feature whose size comes from it (a Cradle's clearance) is costed at it.
  [[nodiscard]] virtual bool MayBuildOffFrame() const { return false; }
  [[nodiscard]] virtual double
  BuildCostS(const std::vector<Body>& input,
             const printfit::Process* print) const {
    (void)input;
    (void)print;
    return 0.0;
  }

  // The tool solid a feature that CUTS or ADDS swept on its last Execute, for
  // a Pattern referencing it: neither leaves a body of its own behind to
  // replicate (a cut removes, an add fuses into a body another feature made),
  // so the pattern replicates the TOOL instead, in the source's own mode —
  // R14 for cuts, and for adds since the watch's contrate teeth needed one.
  // Null for everything else. The tool of the source's CURRENT evaluation —
  // features regen in order and a pattern may only reference an earlier
  // feature, which either just executed or was restored from the cache.
  virtual const CADShape* ToolShape() const { return nullptr; }
  // The names of that tool's faces/edges, so each patterned instance can carry
  // suffixed copies of them (…#2) instead of arriving nameless.
  virtual const ElementMap* ToolMap() const { return nullptr; }
  // Whether the tool is fused into the bodies (an add) rather than subtracted
  // (a cut). Meaningful only with a ToolShape.
  virtual bool ToolAdds() const { return false; }

  // Why this feature's last regeneration failed (empty = healthy). Transient
  // (never serialized), like Parameter::error: Document::Regenerate clears it
  // before each Execute and sets a generic message if Execute fails silently;
  // a feature can SetError a specific message (e.g. a dangling element ref) for
  // the UI to surface. Set on the object even though regeneration aborts, so
  // the tree can show which feature broke and why.
  [[nodiscard]] const std::string& GetError() const { return m_error; }
  void SetError(const std::string& error) {
    m_error = error;
    m_fitHint.reset();
  }
  // An error that is a size which does not fit, and the size that does.
  void SetError(const std::string& error, FitHint fit) {
    m_error = error;
    m_fitHint = std::move(fit);
  }
  [[nodiscard]] const std::optional<FitHint>& GetFitHint() const {
    return m_fitHint;
  }
  void ClearError() {
    m_error.clear();
    m_fitHint.reset();
    m_errorAfterEarlierFailure = false;
  }

  // Whether this feature's failure happened while an EARLIER feature in the
  // same regeneration had already failed. Deliberately non-causal ("after",
  // not "because of"): with continue-past-failure regen semantics true
  // causality is a heuristic, but downstream failures are usually collateral,
  // and clients want to fix the first red feature first. Transient, stamped
  // at execution time (cached-prefix errors keep the flag from their last
  // execution, exactly like m_error).
  [[nodiscard]] bool ErrorAfterEarlierFailure() const {
    return m_errorAfterEarlierFailure;
  }
  void SetErrorAfterEarlierFailure(bool v) { m_errorAfterEarlierFailure = v; }

  // A non-fatal advisory from the last regeneration (empty = none). Unlike
  // m_error, a warning does NOT mark the feature broken or count against
  // regeneration success: the feature built a valid result, but it is likely
  // not what the user intended — e.g. a cut whose tool profile missed every
  // body, so it removed nothing (the exact "silent no-op cut" trap). Transient
  // (never serialized), cleared each regen exactly like m_error.
  [[nodiscard]] const std::string& GetWarning() const { return m_warning; }
  void SetWarning(const std::string& warning) { m_warning = warning; }
  void ClearWarning() { m_warning.clear(); }

  // Suppressed features are skipped by regeneration (contributing nothing)
  // but keep their parameters; anything referencing their outputs fails with
  // its normal missing-reference error — same rule as deletion. Serialized
  // (v19), unlike the transient m_error.
  [[nodiscard]] bool IsSuppressed() const { return m_suppressed; }
  void SetSuppressed(bool suppressed) { m_suppressed = suppressed; }

protected:
  // The usual CopyDerivedState: becomes `executed` whole, keeping its own
  // appearance, material and the face looks Regenerate stamps — what the
  // chain hash leaves out, so they may differ between two objects with one
  // evaluation. Everything else is either hashed (and so equal) or derived.
  template <class T> void RestoreExecuted(const Feature& executed) {
    Appearance appearance = std::move(m_appearance);
    std::vector<FaceAppearance> faces = std::move(m_faceAppearances);
    std::vector<std::string> unresolved = std::move(m_unresolvedFaceLooks);
    std::string material = std::move(m_material);
    MassOverride massOverride = m_massOverride;
    static_cast<T&>(*this) = static_cast<const T&>(executed);
    m_appearance = std::move(appearance);
    m_faceAppearances = std::move(faces);
    m_unresolvedFaceLooks = std::move(unresolved);
    m_material = std::move(material);
    m_massOverride = massOverride;
  }

  std::string m_name;
  std::string m_material;
  MassOverride m_massOverride;
  Appearance m_appearance;
  std::vector<FaceAppearance> m_faceAppearances;
  std::vector<std::string> m_unresolvedFaceLooks;
  uint64_t m_id = 0;
  std::string m_error;
  std::optional<FitHint> m_fitHint; // with m_error: see FitHint
  std::string m_warning;
  bool m_errorAfterEarlierFailure = false;
  bool m_suppressed = false;
  size_t m_derivedFor = 0; // see DerivedFor()
};

struct AxisRef; // core/AxisRef.h

// The feature ids the shared reference structs name, in ONE place so that a
// new kind of reference cannot reach only two of an AxisRef's three holders.
void VisitRefs(const AxisRef& ref, const Feature::RefVisitor& visit);
void VisitRefs(const ElementRef& ref, const Feature::RefVisitor& visit);
void VisitRefs(const std::vector<ElementRef>& refs,
               const Feature::RefVisitor& visit);

class BoxFeature : public Feature {
public:
  BoxFeature(const std::string& name, const glm::dvec3& position, double width,
             double height, double depth);

  std::string TypeName() const override { return "Box"; }

  std::unique_ptr<Feature> Clone() const override {
    return std::make_unique<BoxFeature>(*this);
  }

  void CopyDerivedState(const Feature& executed) override {
    RestoreExecuted<BoxFeature>(executed);
  }

  bool Execute(RegenContext& ctx) override;

  // Names no other feature: a primitive is built from numbers alone.
  void VisitFeatureRefs(const RefVisitor&) const override {}

  // Expression-driven dimensions, like every other feature that carries a
  // length. Without these a primitive could not be driven by a variable —
  // and since a configuration works by overriding variables, a part built
  // from primitives could not be configured at all. That was true until
  // v61, which is a strange thing for a parametric modeller to have shipped.
  void VisitExprs(const ExprVisitor& visit) override {
    visit({width, ExprQuantity::Length, "width"});
    visit({height, ExprQuantity::Length, "height"});
    visit({depth, ExprQuantity::Length, "depth"});
    VisitVec3Exprs(visit, position, positionExpr, ExprQuantity::Length,
                   "position");
  }

  glm::dvec3 position;
  Vec3Exprs positionExpr;
  ExprValue width, height, depth;
};

class SphereFeature : public Feature {
public:
  SphereFeature(const std::string& name, const glm::dvec3& center,
                double radius);

  std::string TypeName() const override { return "Sphere"; }

  std::unique_ptr<Feature> Clone() const override {
    return std::make_unique<SphereFeature>(*this);
  }

  void CopyDerivedState(const Feature& executed) override {
    RestoreExecuted<SphereFeature>(executed);
  }

  bool Execute(RegenContext& ctx) override;

  // Names no other feature: a primitive is built from numbers alone.
  void VisitFeatureRefs(const RefVisitor&) const override {}

  void VisitExprs(const ExprVisitor& visit) override {
    visit({radius, ExprQuantity::Length, "radius"});
    VisitVec3Exprs(visit, center, centerExpr, ExprQuantity::Length, "center");
  }

  glm::dvec3 center;
  Vec3Exprs centerExpr;
  ExprValue radius;
};

class CylinderFeature : public Feature {
public:
  CylinderFeature(const std::string& name, const glm::dvec3& center,
                  const glm::dvec3& direction, double radius, double height);

  std::string TypeName() const override { return "Cylinder"; }

  std::unique_ptr<Feature> Clone() const override {
    return std::make_unique<CylinderFeature>(*this);
  }

  void CopyDerivedState(const Feature& executed) override {
    RestoreExecuted<CylinderFeature>(executed);
  }

  bool Execute(RegenContext& ctx) override;

  // Names no other feature: a primitive is built from numbers alone.
  void VisitFeatureRefs(const RefVisitor&) const override {}

  void VisitExprs(const ExprVisitor& visit) override {
    visit({radius, ExprQuantity::Length, "radius"});
    visit({height, ExprQuantity::Length, "height"});
    VisitVec3Exprs(visit, center, centerExpr, ExprQuantity::Length, "center");
  }

  glm::dvec3 center;
  Vec3Exprs centerExpr;
  glm::dvec3 direction;
  ExprValue radius, height;
};

// References an external STEP/STL/BREP file. By DEFAULT the shapes are
// translated so their combined bounding-box centre sits at the origin, which
// keeps regeneration deterministic for a given file and puts an import where
// the camera is looking.
//
// That is the wrong answer whenever the file's own coordinates mean
// something — an assembly's neighbour part, a fixture baked into the same
// frame, a re-import of geometry this app exported. Nothing said it was
// happening, so a check that placed such an import by its file coordinates
// silently compared the wrong things (a 0.00 mm gap that read like an
// interference). `keepOrigin` turns it off, and `Shift()` reports what the
// last regeneration applied either way.
class ImportFeature : public Feature {
public:
  ImportFeature(const std::string& name, const std::string& path);
  // Everything but the parse seed below: that is a one-shot hand-off the next
  // Execute drops, so a copy re-reads `path` exactly as a reloaded document
  // does. The compiler cannot write this one — m_seed is an owning pointer.
  ImportFeature(const ImportFeature& other)
      : Feature(other), path(other.path), keepOrigin(other.keepOrigin),
        lengthUnit(other.lengthUnit), upAxis(other.upAxis),
        turnDeg(other.turnDeg), hasColor(other.hasColor), color(other.color),
        representation(other.representation), minSides(other.minSides),
        placement(other.placement), turnExpr(other.turnExpr),
        translateExpr(other.translateExpr), rotateExpr(other.rotateExpr),
        scaleExpr(other.scaleExpr), stored(other.stored),
        splitShells(other.splitShells), m_shift(other.m_shift),
        m_up(other.m_up), m_recognized(other.m_recognized) {}

  std::string TypeName() const override { return "Import"; }

  std::unique_ptr<Feature> Clone() const override {
    return std::make_unique<ImportFeature>(*this);
  }

  // Its one derived member is the shift; the parse seed is a hand-off.
  void CopyDerivedState(const Feature& executed) override {
    CopyRegenStatus(executed);
    m_shift = static_cast<const ImportFeature&>(executed).m_shift;
    m_up = static_cast<const ImportFeature&>(executed).m_up;
    m_recognized = static_cast<const ImportFeature&>(executed).m_recognized;
    m_chosen = static_cast<const ImportFeature&>(executed).m_chosen;
    m_chosenWhy = static_cast<const ImportFeature&>(executed).m_chosenWhy;
  }

  bool Execute(RegenContext& ctx) override;

  // A read that misses the session's read cache may take minutes (a
  // surfaces-only STEP heals for three): it builds off the frame
  // (docs/ui/long-operations.md#heavy-features), costed from the file's size
  // and format; a cached or seeded read is a copy and builds inline.
  [[nodiscard]] bool MayBuildOffFrame() const override { return true; }
  [[nodiscard]] double
  BuildCostS(const std::vector<Body>& input,
             const printfit::Process* print) const override;

  // Names no other feature: an import's input is a file on disk.
  void VisitFeatureRefs(const RefVisitor&) const override {}

  // .step/.stp (structured), .igs/.iges (structured, surfaces sewn), .brep
  // (exact sidecar), .stl or .obj (triangle meshes, sewn to a shell/solid).
  std::string path;
  // Keep the file's own coordinates instead of centring the import (v97).
  bool keepOrigin = false;
  // The length unit the FILE was drawn in (v103, serialized as `units`), for
  // STL and BREP only: an STL has no unit field and a BREP is OpenCASCADE's
  // unitless native form, so a mesh exported in metres arrived 1000x too
  // small. STEP declares its own unit and REFUSES this. Storage stays mm: the
  // shape is scaled once, as it is read.
  units::Length lengthUnit = units::Length::Millimetre;
  // Whether `lengthUnit` means anything for this path: .stl, .obj, .ply or
  // .brep, any case (interchange::TakesUnits).
  static bool TakesUnits(const std::string& path);
  // Which axis OF THE FILE is up (v190, `up_axis`), and a turn about world Z
  // applied after it (`turn_deg`). `Auto` decides from the file's header
  // (interchange::DecideUpAxis): a SolidWorks STEP, written Y up, stands up
  // on our Z. Applied as a placement about the file origin before the
  // centring, so it changes no topology.
  interchange::UpAxis upAxis = interchange::UpAxis::Auto;
  double turnDeg = 0.0;
  // What the last Execute decided and why — the reply's `up_axis`.
  const interchange::UpDecision& UpApplied() const { return m_up; }
  // What the last Execute translated the shapes by — zero when keepOrigin.
  // Reported by the RPC so a caller never has to discover the move by
  // measuring a bounding box.
  glm::dvec3 Shift() const { return m_shift; }
  // A hash of the file's BYTES, cached by path + size + mtime, so the chain
  // hash can key an import on what it imports rather than where the file
  // sits: saving a project adopts staged imports into the project directory
  // and rewrites `path`, and with the path in the hash every Derived copy of
  // an imported part read stale after the first save (the SO-101 gripper
  // dogfood). A glTF's buffer files are part of it
  // (mesh::GltfExternalFiles): a changed .bin is a changed import, and the
  // read cache in Execute keys on this too. 0 when the file cannot be read.
  size_t ContentHash() const;
  // Display color for the imported bodies. Assembly import (I2) extracts
  // per-part .brep sidecars, which carry no color — the import plan passes
  // the product's STEP color through here instead. Per-product colors in a
  // directly-imported STEP don't need this (they ride the XCAF read).
  bool hasColor = false;
  glm::vec3 color{0.0f};

  // What a mesh (STL, OBJ, PLY, glTF; v200, `representation`) becomes: its
  // triangles sewn as facets, or the planes, cylinders, cones and spheres they
  // were tessellated from, rebuilt
  // (docs/interchange/README.md#recognising-a-faceted-mesh). A document that
  // names none is `facets`, which is how its faces were named; a new import
  // takes the `mesh_representation` preference. Refused on any other file.
  mesh::Representation representation = mesh::Representation::Facets;
  // With `recognize`: a curved surface's facets turn by at most 360/minSides
  // degrees each (5..1024), so a hex nut trap stays six flats and an
  // OpenSCAD pentagon hole is asked for with 5.
  int minSides = mesh::kDefaultMinSides;
  // Whether `path` is a mesh the representation applies to: .stl, .obj,
  // .ply, .glb or .gltf (interchange::IsMeshFormat).
  static bool IsMesh(const std::string& path);
  // Where the import is put (v213, `placement` {translate_mm, rotate_deg}
  // and `scale`): scaled about the part origin, turned about the world
  // axes, moved -- after the up axis and the centring, so a scan that
  // arrived tilted, off-centre or at a photogrammetry scale is placed
  // without changing its topology
  // (docs/interchange/README.md#placing-an-import). `align_import` writes it
  // from a floor, three points, the principal axes or a known distance.
  importplace::Placement placement;
  // The texts that drive the turn and the placement (v224), "" for a
  // literal, a text per coordinate. An alignment writes the placement whole
  // and unbinds what it rewrote (docs/interchange/README.md#placing-an-import).
  std::string turnExpr;
  Vec3Exprs translateExpr, rotateExpr;
  std::string scaleExpr;
  void VisitExprs(const ExprVisitor& visit) override {
    visit(ExprSlot(turnExpr, turnDeg, ExprQuantity::Angle, "turn_deg"));
    VisitVec3Exprs(visit, placement.translateMm, translateExpr,
                   ExprQuantity::Length, "placement/translate_mm");
    VisitVec3Exprs(visit, placement.rotateDeg, rotateExpr, ExprQuantity::Angle,
                   "placement/rotate_deg");
    visit(ExprSlot(scaleExpr, placement.scale, ExprQuantity::Other, "scale"));
  }
  // What the last Execute made of a mesh -- "facets", "recognize" or
  // "mesh" -- and why (`auto`'s reason, or "asked for"); empty for a file
  // that is not a mesh.
  const std::string& RepresentationChosen() const { return m_chosen; }
  const std::string& RepresentationWhy() const { return m_chosenWhy; }
  // What the last Execute recognised, one per body it made from a mesh, in
  // the part's coordinates; empty for facets.
  struct Recognized {
    std::string body;
    mesh::Recognition recognition;
  };
  const std::vector<Recognized>& RecognizedBodies() const {
    return m_recognized;
  }

  // Geometry the CALLER already parsed, used by the next Execute instead of
  // re-reading `path`, then dropped.
  //
  // The GUI import worker parses the file to decide part-vs-assembly
  // (ui/ImportJob.cpp) — on a single-product STEP the answer is "feature", and
  // the feature's first Execute would then parse the very same file again.
  // That is the whole read twice: ~12 s each on a 48 MB file.
  //
  // Deliberately NOT serialized and NOT sticky. A later regen re-reads the
  // path exactly as before, so editing the source file still updates the part
  // — the seed removes a duplicate parse, it does not change what an import
  // means.
  void SeedGeometry(CADKernel::ImportedModel model) {
    m_seed = std::make_unique<CADKernel::ImportedModel>(std::move(model));
  }

  // The read Execute does before it places anything: `path` by its
  // extension, a mesh or BREP scaled from `unit` to mm. The import job's
  // worker calls it to make the seed above, so a seeded Execute and an
  // unseeded one start from the same model. False with `error` set (and
  // `out` empty) on a refusal, a failed read or a cancel through `progress`.
  struct ReadOptions {
    units::Length unit = units::Length::Millimetre;
    mesh::Representation representation = mesh::Representation::Facets;
    int minSides = mesh::kDefaultMinSides;
    // A recognised mesh past the triangle limit was let through because
    // recognition does not sew it; should it fall back to facets, it is
    // refused instead, naming the limit and `largeMeshOverride`
    // (docs/interchange/README.md#what-a-mesh-costs).
    bool facetsPastLimit = true;
    std::string largeMeshOverride;
  };
  static bool ReadModel(const std::string& path, const ReadOptions& options,
                        CADKernel::ImportedModel& out, std::string& error,
                        CADKernel::ImportProgress* progress = nullptr);
  static bool ReadModel(const std::string& path, units::Length unit,
                        CADKernel::ImportedModel& out, std::string& error,
                        CADKernel::ImportProgress* progress = nullptr) {
    ReadOptions o;
    o.unit = unit;
    return ReadModel(path, o, out, error, progress);
  }
  ReadOptions Options() const { return {lengthUnit, representation, minSides}; }

  // The document's own copy of the file (vNEXT, `stored`): the name of a
  // document asset holding the bytes `path` had when they were last stored,
  // content-addressed by ContentHash (StoredAssetName). With `path` gone --
  // a deleted worktree, a project opened on another machine -- the import
  // builds from it and hashes as the file did, so the part keeps its bodies
  // and its baked geometry; `path` stays as where it came from, and a file
  // there that changed is read again
  // (docs/interchange/README.md#the-file-is-kept-in-the-document).
  std::string stored;
  [[nodiscard]] static std::string StoredAssetName(size_t contentHash,
                                                   const std::string& path);
  // Whether `stored` holds what `path` holds now (or `path` is gone and the
  // copy stands in): false asks the save to store the file again.
  [[nodiscard]] bool StoredIsCurrent() const;
  // Each open shell (and loose face) of a product a body of its own (vNEXT,
  // `split_shells`): a surfaces-only STEP of 47 shells came in as ONE open
  // body, the damper's body and its shaft together.
  bool splitShells = false;

  // The key the session's read cache files this import's read under ("" when
  // the file and its stored copy are both unreadable), and a read filed by
  // whoever made it -- the import job's worker, so the regenerations that
  // follow are copies
  // (docs/interchange/README.md#a-regeneration-does-not-read-the-file-again).
  [[nodiscard]] std::string ReadCacheKey() const;
  static void RememberRead(const std::string& key,
                           const CADKernel::ImportedModel& model);
  [[nodiscard]] static bool ReadCached(const std::string& key);
  static void ForgetReads(); // tests
  // How many times an Execute read a file, this process (tests).
  [[nodiscard]] static size_t FileReads();

private:
  glm::dvec3 m_shift{0.0}; // what the last Execute centred by
  interchange::UpDecision m_up; // what the last Execute turned it by
  std::vector<Recognized> m_recognized;
  std::string m_chosen, m_chosenWhy;

  std::unique_ptr<CADKernel::ImportedModel> m_seed;

  // What the cached hash was read from: the file and every file it reads
  // besides (a glTF's buffers), each by size + mtime.
  struct FileStamp {
    std::string path;
    uintmax_t size = 0;
    long long mtime = 0;
    bool operator==(const FileStamp&) const = default;
  };
  mutable std::string m_hashPath;
  mutable std::vector<FileStamp> m_hashStamps;
  mutable size_t m_hashValue = 0;
};
