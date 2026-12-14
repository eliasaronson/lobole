// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// A SIMULATION: what is analysed, how it is meshed, and the studies asked of
// it (docs/simulation/README.md#the-simulation-document-core).
//
// Shaped like cam::JobDocument: it names its subject -- a part or an
// assembly -- by stable project-document id and owns no geometry. Studies
// have lived on the thing they analysed (Document::m_studies,
// AssemblyDocument::m_studies), built by two planners with different
// abilities. Here a part subject is an assembly of one meshed participant
// (one planner, SimStudy.h), every study of the document solves on one mesh
// unless it sets a size of its own, and the mesh is kept with the document.
//
// A project saves and opens these (simulations/<folder>/,
// core/io/SerializeSimulation.h) as tabs of their own (ui::DocKind::
// Simulation), SimMigration.h moves an older file's studies of a part or an
// assembly into them, and the GUI and the RPCs act on them
// (docs/scripting/rpc.md#simulations).

#include "core/ExprValue.h"
#include "core/Expression.h"
#include "core/fem/FemMesher.h"
#include "core/fem/FemStudy.h"

#include <array>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace fem {

struct StudyRuntime;

// What a simulation analyses.
enum class SubjectKind { Part, Assembly };
const char* SubjectKindToString(SubjectKind kind);
inline constexpr const char* kSubjectKindNames = "part, assembly";
[[nodiscard]] bool SubjectKindFromString(const std::string& s,
                                         SubjectKind& out);

// A reference, never a copy (the JobPart contract): a model edit reaches the
// simulation instead of orphaning it.
struct SimSubject {
  SubjectKind kind = SubjectKind::Part;
  uint64_t docId = 0;
  // Which configuration of the subject is analysed: 0 = the active one. A
  // simulation has one; two configurations are two simulations.
  uint64_t configuration = 0;
  // Display only; the subject owns its name. Kept so a simulation whose
  // subject has been deleted can say what is missing.
  std::string name;
};

// The document's mesh (docs/simulation/README.md#one-mesh-shared): what every
// study solves on unless it sets a mesh size of its own. value+expr.
struct SimMesh {
  ExprValue size{0.0}; // mm; 0 = auto (each body's bounding diagonal / 15)
  std::vector<Refinement> refinements;
};

// The geometry the analysis sees (docs/simulation/README.md#the-geometry-step):
// the subject regenerated without some of its features, and cut on a
// symmetry plane. The subject itself is never changed.
//
// A feature suppressed for the analysis only: on a part subject `document`
// is 0 (the subject), on an assembly the part document it belongs to.
struct SuppressedFeature {
  uint64_t document = 0;
  uint64_t feature = 0;
  bool operator==(const SuppressedFeature&) const = default;
};
// A plane the analysis shape is cut on, a roller put on the cut: a datum
// plane of the part (`datum`), or a flat face (`face`). The side kept is the
// one the plane's normal points to (a datum's normal, a face's outward one),
// the other with `flip`. A part's only.
struct SymmetryPlane {
  uint64_t datum = 0;
  ElementRef face;
  bool flip = false;
  bool On() const { return datum != 0 || face.IsSet(); }
  bool operator==(const SymmetryPlane& o) const {
    return datum == o.datum && face.featureId == o.face.featureId &&
           face.name == o.face.name && flip == o.flip;
  }
};
// A laminate's section (docs/simulation/README.md#laminates): the ply
// materials, stated (the library has no orthotropic rows), and the plies
// bottom (the wall's far side) to top (the picked side), each fibre angle
// from `reference` (a world direction, projected onto the surface) about
// the picked side's normal. Moduli GPa, strengths MPa (all five or none),
// density kg/m^3.
struct PlyMaterialSpec {
  std::string name;
  double e1Gpa = 0.0, e2Gpa = 0.0, g12Gpa = 0.0, nu12 = 0.0, g13Gpa = 0.0,
         g23Gpa = 0.0, densityKgM3 = 0.0;
  bool strengths = false;
  double xtMpa = 0.0, xcMpa = 0.0, ytMpa = 0.0, ycMpa = 0.0, s12Mpa = 0.0;
  // A core's transverse shear strengths (v259,
  // docs/simulation/README.md#a-cores-strength): `tau_l_mpa` along the
  // ply's 1 axis (a honeycomb's ribbon, L) and `tau_w_mpa` across it (W),
  // or one `tau_mpa` for a foam (`coreShearIsotropic`, kept as both).
  bool coreStrengths = false;
  bool coreShearIsotropic = false;
  double tauLMpa = 0.0, tauWMpa = 0.0;
  // A core's flatwise modulus, through its thickness, for face wrinkling;
  // 0 = not stated, and wrinkling is not read.
  double e3Gpa = 0.0;
  bool operator==(const PlyMaterialSpec&) const = default;
};
struct PlySpec {
  std::string material;
  double thicknessMm = 0.0;
  double angleDeg = 0.0;
  // A sandwich's CORE (v258, docs/simulation/README.md#sandwich-cores):
  // the section's transverse shear is then the core's G d^2 / c, the
  // faces' left out.
  bool core = false;
  bool operator==(const PlySpec&) const = default;
};
struct Layup {
  std::array<double, 3> reference{1.0, 0.0, 0.0};
  std::vector<PlyMaterialSpec> materials;
  std::vector<PlySpec> plies;
  bool On() const { return !plies.empty(); }
  double ThicknessMm() const {
    double t = 0.0;
    for (const PlySpec& p : plies)
      t += p.thicknessMm;
    return t;
  }
  bool operator==(const Layup&) const = default;
};

// A wall modelled as a shell (docs/simulation/README.md#shell-studies): the
// faces of one side of it on one body, and its thickness. `faces` empty:
// the body's (`body`, by name) largest face and every face joined to it
// smoothly, one side of a sheet. `thickness` 0: each face's own wall,
// measured across it. `smooth`: each face listed with the faces joined to
// it smoothly. Several regions may name one body, each its own faces and
// section: zones of one skin (#thick-to-thin-junctions). A part's only, on
// the subject.
struct ShellRegion {
  std::string body;
  std::vector<ElementRef> faces;
  ExprValue thickness{0.0}; // mm
  // Each listed face with every face joined to it smoothly (a skin's TE
  // round, a sheet's bends), as `body` alone takes its largest face's.
  bool smooth = false;
  // The section as a ply stack instead of `thickness` (#laminates).
  Layup layup;
  // Solid bodies of the part bonded to this shell's body where they touch,
  // solved with it as tet10 (#a-shell-tied-to-a-solid), by name.
  std::vector<std::string> tie;
  // The body's fill -- what its walls leave out, a filled root or trailing
  // edge -- meshed as tet10 and tied to the walls (vNEXT,
  // #a-fill-in-the-same-body). A body's, when any of its regions says so.
  bool fill = false;
  bool operator==(const ShellRegion& o) const {
    if (body != o.body || smooth != o.smooth ||
        faces.size() != o.faces.size() ||
        thickness.value != o.thickness.value ||
        thickness.expr != o.thickness.expr || !(layup == o.layup) ||
        tie != o.tie || fill != o.fill)
      return false;
    for (size_t i = 0; i < faces.size(); ++i)
      if (faces[i].featureId != o.faces[i].featureId ||
          faces[i].name != o.faces[i].name)
        return false;
    return true;
  }
};
struct SimGeometry {
  std::vector<SuppressedFeature> suppressed;
  SymmetryPlane symmetry;
  std::vector<ShellRegion> shells;
  bool Empty() const {
    return suppressed.empty() && !symmetry.On() && shells.empty();
  }
  // The features suppressed in part `document` (0 = the subject part).
  std::vector<uint64_t> SuppressedIn(uint64_t document) const {
    std::vector<uint64_t> out;
    for (const SuppressedFeature& f : suppressed)
      if (f.document == document)
        out.push_back(f.feature);
    return out;
  }
  bool IsSuppressed(uint64_t document, uint64_t feature) const {
    for (const SuppressedFeature& f : suppressed)
      if (f.document == document && f.feature == feature)
        return true;
    return false;
  }
  bool operator==(const SimGeometry& o) const {
    return suppressed == o.suppressed && symmetry == o.symmetry &&
           shells == o.shells;
  }
};

// One meshed body as the mesher made it, kept by the key of what it was made
// from (MeshKey: the shape and its settings). Shared, never copied: a mesh of
// a cabinet is tens of megabytes.
struct StoredMesh {
  std::shared_ptr<const FemMesh> mesh;
  std::string body; // the body's name, for the tree and the report
};
// The key a mesh is stored by: the shape as geometry (inputhash::ShapeDigest)
// and every setting the mesher reads.
uint64_t MeshKey(const TopoDS_Shape& shape, const MeshSettings& settings);

// What a simulation's documents share with its undo snapshots: results and
// meshes are derived, not document state, and a snapshot that copied a
// mesh would be the reason nobody could undo. The revision counter is here
// too, so an undo followed by a different edit never re-issues a stamp a
// result was solved at.
// (SimDocument.cpp: it holds StudyRuntime, which this header does not see.)
struct SimStore;

class SimDocument {
public:
  SimDocument();
  // A copy is an undo snapshot: it SHARES the results and meshes (SimStore).
  SimDocument(const SimDocument&) = default;
  SimDocument& operator=(const SimDocument&) = default;
  // A document of its own (a duplicated tab): the same settings, studies,
  // ids and revisions, with a store of its own holding copies of the
  // results and the same (immutable, shared) meshes. A copy would write its
  // results into the original's store.
  SimDocument Clone() const;

  const SimSubject& Subject() const { return m_subject; }
  // A new subject, configuration or name: every result reads stale.
  void SetSubject(SimSubject subject);

  // On an assembly subject, who takes part and how (the participants
  // table); empty on a part, whose bodies are the one meshed participant.
  const std::vector<Participant>& Roles() const { return m_roles; }
  void SetRoles(std::vector<Participant> roles);
  const Participant* FindRole(uint64_t occurrenceId) const;

  const SimMesh& Mesh() const { return m_mesh; }
  void SetMesh(SimMesh mesh);

  // The geometry step: every study's input, so a change reads every result
  // and the mesh stale.
  const SimGeometry& Geometry() const { return m_geometry; }
  void SetGeometry(SimGeometry geometry);

  // ---- Studies ------------------------------------------------------------
  const std::vector<Study>& GetStudies() const { return m_studies; }
  const Study* FindStudy(uint64_t id) const;
  // A run's write access to a study's transient fields (its error, its
  // evaluated expressions); an edit is ReplaceStudy.
  Study* StudyForRun(uint64_t id);
  // Appends a study of `type` with a fresh id, named `name` or, with it
  // empty, by its kind numbered past the names it would repeat ("Static 1",
  // "Modal 2"): what the toolbar, the Simulation button and add_study all
  // name a new study. A buckling study takes its own default number of
  // factors.
  Study& AddStudy(const std::string& name = "",
                  AnalysisType type = AnalysisType::Static);
  bool RemoveStudy(uint64_t id);
  // Appends a fully formed study, keeping its ids (load, migration).
  void RestoreStudy(Study study);
  // Replaces the study with `study.id` in place; its results read stale.
  bool ReplaceStudy(Study study);

  // The study as it is planned: with the document's mesh size where it sets
  // none, the document's refinements before its own (none on a study of a
  // topology result, which meshes nothing), and the document's roles. What
  // the planner, the input hash and the mesh read.
  Study Effective(const Study& study) const;
  // Whether a study meshes on the document's mesh (no size or refinement of
  // its own).
  static bool SharesMesh(const Study& study) {
    return study.meshSize.value == 0.0 && study.meshSize.expr.empty() &&
           study.refinements.empty();
  }

  // ---- Results ------------------------------------------------------------
  const StudyRuntime* StudyResults(uint64_t studyId) const;
  // Stores a result stamped with the study's stamp now (StudyStamp) and the
  // subject stamps it was solved against (rt.solvedPartVersions).
  void StoreStudyResults(uint64_t studyId, StudyRuntime rt);
  uint64_t StudyResultsEpoch() const;
  // What a result is stamped with: the study's own revision, the document's
  // settings revision, and for a study that reads another (a static study
  // of a topology shape, a thermal load from a thermal study) that one's.
  uint64_t StudyStamp(uint64_t studyId) const;
  // Stale when solved at another stamp, when a subject document it read has
  // moved (`stampOf` answers a document id with its stamp now), or when the
  // topology result a shape study was cut from is stale or another.
  // A result that read reaction cases (a mate_reaction load) holds the
  // digest of what it read as the stamp of document 0, which no document
  // is: `reactionsOf` answers a study with that digest now
  // (SimReactionDigest, SimStudy.h); without one such a result is stale.
  bool StudyResultsStale(
      uint64_t studyId, const std::function<uint64_t(uint64_t docId)>& stampOf,
      const std::function<uint64_t(uint64_t studyId)>& reactionsOf = {}) const;
  // A result read back from a file or moved from a part or an assembly
  // (SimMigration.h): stored as it is, and stale until RestampSimByInputs
  // (SimStudy.h) finds its inputs hash as they did when it was solved.
  void RestoreStudyResults(uint64_t studyId, StudyRuntime rt);
  // Forces stored study results to re-verify their inputs in RestampSimByInputs
  // (used when external project variables change) without moving SaveStamp().
  void InvalidateStudyStamps() { m_settingsRevision = NewRevision(); }
  // Stamps a stored result current against these subject stamps: a reopened
  // project's whose inputs hash as they did. False when absent.
  bool
  MarkStudyResultsCurrent(uint64_t studyId,
                          std::vector<std::pair<uint64_t, uint64_t>> stamps);
  // Every stored result id.
  std::vector<uint64_t> ResultIds() const;
  void DropStudyResults(uint64_t studyId);

  // ---- Meshes -------------------------------------------------------------
  const StoredMesh* FindMesh(uint64_t key) const;
  void StoreMesh(uint64_t key, StoredMesh mesh);
  const std::map<uint64_t, StoredMesh>& Meshes() const;
  // The keys of the document's own mesh as it was last built (Mesh): what
  // the tree's Mesh row shows and what a save keeps beside every result's.
  const std::vector<uint64_t>& DocumentMeshKeys() const {
    return m_documentMeshKeys;
  }
  void SetDocumentMeshKeys(std::vector<uint64_t> keys) {
    m_documentMeshKeys = std::move(keys);
  }
  // Every mesh a save keeps: the document's, and each stored result's.
  std::vector<uint64_t> KeptMeshKeys() const;
  // Clear stored meshes and results (clear_sim_storage): everything is
  // rebuilt on the next run. Returns how many meshes and results went.
  std::pair<size_t, size_t> ClearStorage();

  // ---- Ids, versions, the save stamp ---------------------------------------
  // One never-reused counter for studies, loads and refinements.
  uint64_t AllocateId() { return m_nextId++; }
  void EnsureNextIdAtLeast(uint64_t next) {
    if (next > m_nextId)
      m_nextId = next;
  }
  uint64_t NextId() const { return m_nextId; }
  uint64_t Version() const { return m_version; }
  void BumpVersion() { m_version++; }
  // Whether the simulation changed since it was saved: every edit bumps the
  // version, so the stamp is the version.
  uint64_t SaveStamp() const { return m_version; }

  // Every expression slot: the document's mesh and each study's, with who
  // holds it ("simulation mesh", "study 'Bracket'").
  void VisitExprs(const std::function<void(const std::string& owner,
                                           const ExprSlot&)>& visit);
  // A variable renamed: every slot that reads it. True when one changed.
  bool RenameReferences(const std::string& from, const std::string& to);
  // Who reads variable `name`, once each ("study 'Bracket'"): a variable is
  // not deleted while anything reads it (DeleteVariableCommand).
  std::vector<std::string> FindParameterReferences(const std::string& name);

private:
  uint64_t NewRevision() const;
  void Touch(uint64_t studyId);
  void TouchSettings();

  SimSubject m_subject;
  std::vector<Participant> m_roles;
  SimMesh m_mesh;
  SimGeometry m_geometry;
  std::vector<Study> m_studies;
  std::map<uint64_t, uint64_t> m_studyRevision;
  uint64_t m_settingsRevision = 0;
  std::vector<uint64_t> m_documentMeshKeys;
  std::shared_ptr<SimStore> m_store;
  uint64_t m_nextId = 1;
  uint64_t m_version = 0;
};

} // namespace fem
