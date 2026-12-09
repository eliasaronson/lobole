// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/Feature.h"
#include "core/ImportPlacement.h"
#include "core/io/ImportUpAxis.h"
#include "core/mesh/Representation.h"
#include "core/mesh/Segment.h"

#include <glm/glm.hpp>

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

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

  // The document's own copy of the file (v267, `stored`): the name of a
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
  // Each open shell (and loose face) of a product a body of its own (v267,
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
  glm::dvec3 m_shift{0.0};      // what the last Execute centred by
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
