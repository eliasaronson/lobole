// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include "core/AssemblyCut.h"
#include "core/catalog/Catalog.h"

#include "core/Configuration.h"
#include "core/Expression.h"
#include "core/Feature.h"
#include "core/GeometricTolerance.h"
#include "core/LookupTable.h"
#include "core/PartSource.h"
#include "core/PrintAllowance.h"
#include "core/PrintSettings.h"
#include "core/SheetMetal.h"
#include "core/Template.h"
#include "core/Units.h"
#include "core/tube/Rules.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace fem {
struct OldStudies; // core/fem/FemSolver.h
} // namespace fem

// A permitted variation of one measured feature of the part: "this bore is
// H7". Design intent, not geometry — see docs/tolerances/README.md.
//
// It stores the CLASS, not the deviations it implies, for the reason the hole
// fit stores "M6 normal" rather than 6.6: one source of truth, so a correction
// to the table reaches every document. `lower`/`upper` are for the case a
// class cannot express — a deviation pair straight off a drawing — and are
// read only when `isoClass` is empty.
//
// One per element: the same face cannot be two sizes at once, so setting a
// tolerance on a face that has one REPLACES it.
// A number of the part outside its features -- the sheet-metal rules, the
// tube rules, a tolerance's limits -- whose expression did not evaluate, or
// gave a value its owner cannot take: the owner keeps its last good value,
// and every mutating call's `regen` says so (remote::RegenSummaryOf).
struct DocumentExprProblem {
  std::string owner; // "sheet-metal rules", "tolerance 12"
  std::string error;
};

struct Tolerance {
  uint64_t id = 0; // document-unique, from the shared id counter
  ElementRef ref;  // the face this is a tolerance ON
  // Set (v99) makes this a tolerance on the DISTANCE from `ref` to `ref2`
  // rather than on `ref`'s own size — a shoulder-to-seat length, a slot
  // width, a boss height. Diameters are the easy half: a part with three
  // perfectly toleranced bores and forty untoleranced lengths is still not
  // a drawing anybody can make from.
  ElementRef ref2;
  std::string isoClass; // "H7"; empty means the pair below is authoritative
  // mm, signed deviations from nominal; either may be an expression of the
  // variables (docs/tolerances/README.md#limits-that-are-expressions).
  ExprValue lower{0.0};
  ExprValue upper{0.0};
  // v179: a PRINTED PRESS (docs/tolerances/README.md#printed-press-fits),
  // set on both faces of a printed cap pressed on a printed pin. Its band is
  // not stored: it is the part's print profile's `press` allowance, give or
  // take a tenth of its gap (printfit::PrintedPress), so a corrected profile
  // reaches every press, as a corrected ISO table reaches every class. With
  // it set, `isoClass` is empty and `lower`/`upper` are not read.
  bool printedPress = false;
  std::string comment;

  // A distance tolerance never carries an ISO class: a class states how a
  // SHAFT or a BORE may vary, and says nothing about the gap between two
  // arbitrary faces. The asymmetry is real, so it is visible here rather
  // than papered over with a class that would quietly mean something else.
  [[nodiscard]] bool IsDistance() const { return ref2.IsSet(); }
  // Explicit deviations: neither a class nor a printed press.
  [[nodiscard]] bool IsExplicit() const {
    return isoClass.empty() && !printedPress;
  }
};

// A named document-level value, definable as an expression over other
// parameters ("width * 2"). `value` is the last successful evaluation and is
// kept when evaluation fails, so dependent expressions and geometry stay
// stable while the user fixes the input; `error` is transient (never
// serialized) and empty when healthy.
struct Parameter {
  std::string name;
  std::string expression;
  std::string comment;
  double value = 0.0;
  std::string error;
};

// Evaluates an ordered parameter list into `out` (topo-sorted by inter-list
// dependency, in table order for determinism; a parameter whose expression
// fails — parse error, unknown name, cycle — keeps its last good `value` and
// records the reason in `error`). `base`, when non-null, seeds `out` first so a
// parameter can reference an OUTER scope (Phase V: a part-local expression
// resolving a project variable); same-named local parameters then shadow it.
// `overrideExpr`, when set, supplies a replacement expression per parameter
// name (configuration overrides) — return nullptr to use the stored expression.
// Shared by Document (local scope) and AppState (project scope).
void EvaluateParameterTable(
    std::vector<Parameter>& params, SymbolTable& out, const SymbolTable* base,
    const std::function<const std::string*(const std::string&)>& overrideExpr);

// The parametric model: an ordered feature list plus the bodies produced by
// regenerating it. This is the single source of truth for model state — the
// UI, scripts, and (later) files all act on the Document through Commands,
// never on geometry directly.
namespace heavy {
struct Request;
} // namespace heavy

class Document {
public:
  Document() = default;
  // Deep copy: every feature is cloned (Feature::Clone), and so is everything
  // else the document IS — parameters, CAM setups, configurations,
  // assets, units, rollback. What it merely CACHED (bodies, baked geometry,
  // the regen cache) is not copied; this copy regenerates itself, so the cost
  // of duplicating a heavy part is one full rebuild — which is exactly what
  // CopyWithGeometry below exists to avoid for a caller that only wants to
  // READ the geometry.
  //
  // The copy is a NEW document, not the same one twice: it gets a fresh
  // InstanceId() and starts at version 0. Sharing an instance id would put us
  // straight back into the autosave bug this file's InstanceId() comment
  // describes. Copy-ASSIGNMENT stays deleted (that const member) — a document
  // is replaced by swapping the pointer to it, never overwritten in place.
  Document(const Document& other);
  Document& operator=(const Document&) = delete;

  // A copy that REUSES `other`'s bodies instead of re-deriving them.
  //
  // The plain copy above ends in a Regenerate(), which executes the whole
  // feature list — real OCCT booleans, lofts, fillets. For a copy taken to
  // READ geometry (a motion run's snapshot of the assembly) that is pure
  // waste: the bodies it rebuilds are the ones it was just handed. On the
  // SO-101 gripper it was 54% of a profile, all of it BooleanFeature::Execute
  // re-cutting cuts that were already cut.
  //
  // It works by handing the copy `other`'s bodies as baked geometry, so the
  // same tip-hash comparison an opened project goes through decides whether
  // they still describe the feature list — see AdoptBakedGeometry. That makes
  // the failure mode SLOW, not WRONG: if `other` is mid-edit, or its hash
  // does not match for any reason, the copy rebuilds exactly as the plain one
  // does. Datums still execute (their output is not a body), which is the
  // same rule a baked open follows.
  //
  // Returns a POINTER on purpose. Returned by value, the natural call site
  // `make_unique<Document>(CopyWithGeometry(d))` binds the rvalue to the COPY
  // constructor above — Document declares one, so it has no implicit move —
  // and pays a second, plain copy: a full regeneration, exactly the cost this
  // exists to avoid. That is not a small tax, it is a net loss; it took the
  // gripper's motion prep from 3.4 s to 10.7 s, and it is invisible at the
  // call site.
  static std::unique_ptr<Document> CopyWithGeometry(const Document& other);

  // The same copy, every body's B-rep passed through `shapeOf` (a mesh
  // body has none). The bodies above are `other`'s own shapes: a copy
  // SHARES their TShapes, and with them everything OpenCASCADE writes onto
  // a shape -- a triangulation when anything meshes it, p-curves when a
  // boolean takes it. A copy read on another thread while the frame goes on
  // with `other` must not hold them; `shapeOf` gives it its own
  // (docs/assemblies/README.md#background-motion-copies-share-no-shape).
  // `other`'s opposite hand comes along when it has a current one
  // (Mirrored()), its bodies through `shapeOf` as well, so the copy's
  // Mirrored() hands out the same shapes on every copy instead of
  // reflecting again.
  static std::unique_ptr<Document>
  CopyWithGeometry(const Document& other,
                   const std::function<CADShape(const CADShape&)>& shapeOf);

  // The evaluations `other` made that this document's regen cache lacks,
  // filed here under the same keys. A chain hash names identical inputs all
  // the way down whichever document computed it, so a feature built on a
  // CopyWithGeometry of this document (add_feature's trial of a direct
  // edit) is a hit here, not a second build. Only entries that executed:
  // a bake's placeholders hold no bodies.
  void AdoptEvaluations(const Document& other);

  size_t FeatureCount() const { return m_features.size(); }
  Feature* GetFeature(size_t index);
  [[nodiscard]] const Feature* GetFeature(size_t index) const {
    return const_cast<Document*>(this)->GetFeature(index);
  }
  const std::vector<std::unique_ptr<Feature>>& GetFeatures() const {
    return m_features;
  }
  // Lookup by stable id (see Feature::GetId); nullptr if absent. Returns the
  // feature's current index through outIndex if given.
  Feature* FindFeatureById(uint64_t id, size_t* outIndex = nullptr);
  // The const half, for the readers: a question about a document has no
  // business needing a mutable one.
  [[nodiscard]] const Feature*
  FindFeatureById(uint64_t id, size_t* outIndex = nullptr) const {
    return const_cast<Document*>(this)->FindFeatureById(id, outIndex);
  }

  // Mutators regenerate automatically so bodies always match the features.
  void AddFeature(std::unique_ptr<Feature> feature);
  void InsertFeature(std::unique_ptr<Feature> feature, size_t index);
  std::unique_ptr<Feature> RemoveFeature(size_t index);

  // Moves the feature at `from` so its new index becomes `to`, then
  // regenerates once. Returns false (document unchanged) if either index is
  // out of range or from == to. Reordering can dangle a downstream reference
  // (an extrude dragged before its sketch); that surfaces as a per-feature
  // regen error, which MoveFeatureCommand reads to accept or reject the move.
  bool MoveFeature(size_t from, size_t to);

  // Swaps the feature at index and regenerates. Returns false (and leaves
  // the document unchanged) if index is out of range or feature is null.
  bool ReplaceFeature(size_t index, std::unique_ptr<Feature> feature);

  const catalog::Json& Generator() const { return m_generator; }
  void SetGeneratorRaw(catalog::Json stamp) {
    if (!stamp.is_null()) {
      if (!stamp.is_object() || stamp.size() != 4)
        throw std::runtime_error("invalid generated component stamp");
      for (const char* field :
           {"namespace", "key", "fingerprint", "recipe_hash"})
        if (!stamp.contains(field) || !stamp[field].is_string() ||
            stamp[field].get<std::string>().empty())
          throw std::runtime_error("invalid generated component stamp field: " +
                                   std::string(field));
    }
    m_generator = std::move(stamp);
    MarkEdited();
  }

  // The ROUTE this part is the output of
  // (docs/assemblies/routing.md#the-route-part): the assembly's slot id and the
  // route's id there, both 0 for a part of one's own. Its content is the
  // route's to write; an edit of it is refused naming the route.
  struct RouteOwner {
    uint64_t assembly = 0;
    uint64_t route = 0;
    bool IsSet() const { return route != 0; }
    bool operator==(const RouteOwner&) const = default;
  };
  const RouteOwner& RouteOwnerOf() const { return m_routeOwner; }
  void SetRouteOwner(RouteOwner owner) {
    m_routeOwner = owner;
    MarkEdited();
  }

  // The SPRING this part is the output of (docs/assemblies/README.md#springs,
  // v294): the assembly's slot id and the spring's id there, both 0 for a
  // part of one's own. Its content is the spring's to write.
  struct SpringOwner {
    uint64_t assembly = 0;
    uint64_t spring = 0;
    bool IsSet() const { return spring != 0; }
    bool operator==(const SpringOwner&) const = default;
  };
  const SpringOwner& SpringOwnerOf() const { return m_springOwner; }
  void SetSpringOwner(SpringOwner owner) {
    m_springOwner = owner;
    MarkEdited();
  }
  // Written by an assembly object (a route or a spring), not modelled.
  bool AssemblyOutput() const {
    return m_routeOwner.IsSet() || m_springOwner.IsSet();
  }

  const catalog::Json& GetCatalogs() const { return m_catalogs; }
  // Save scaffolding, like SetParametersRaw below: the project's catalogs go
  // in for a write and come straight back out, so neither stamps.
  void SetCatalogsRaw(const catalog::Json& entries) {
    m_catalogs = catalog::Deserialize(entries);
  }
  catalog::Json TakeCatalogs() {
    return std::exchange(m_catalogs, catalog::Json::array());
  }

  // Project tables (docs/variables/README.md#tables) riding this document:
  // a single-part file is the whole project, so the project's tables are
  // written into it and taken back out on load (TakeTables), exactly like
  // the project variables. A document that keeps them (a core test, a file
  // read without an app) evaluates its own lookups against them.
  const std::vector<lookuptable::Table>& GetTables() const { return m_tables; }
  void SetTablesRaw(std::vector<lookuptable::Table> tables) {
    m_tables = std::move(tables);
  }
  std::vector<lookuptable::Table> TakeTables() {
    return std::exchange(m_tables, {});
  }

  // The project's requirements (docs/requirements/README.md) riding this
  // document, as their saved JSON list: a single-part file is the whole
  // project, so they are written into it and taken back out on load
  // (TakeRequirementsRaw), like the tables above. Validated when read
  // (req::ListFromJson); the app holds the parsed list.
  const nlohmann::json& GetRequirementsRaw() const { return m_requirements; }
  void SetRequirementsRaw(nlohmann::json list) {
    m_requirements = std::move(list);
  }
  nlohmann::json TakeRequirementsRaw() {
    return std::exchange(m_requirements, nlohmann::json::array());
  }

  // The project's template library (docs/modeling/templates.md#the-library)
  // riding this document the way the tables do: a single-part file carries
  // it (format v161), and the open takes it back into the project
  // (TakeTemplates). A Template instance never READS it -- it expands the
  // definition it carries -- so a document without it regenerates the same.
  const std::vector<tmpl::Template>& GetTemplates() const {
    return m_templates;
  }
  void SetTemplatesRaw(std::vector<tmpl::Template> templates) {
    m_templates = std::move(templates);
  }
  std::vector<tmpl::Template> TakeTemplates() {
    return std::exchange(m_templates, {});
  }

  // ---- Parameters (variables) -------------------------------------------
  // The ordered parameter table expressions evaluate against. All mutators
  // regenerate automatically, like the feature mutators above.

  const std::vector<Parameter>& GetParameters() const { return m_parameters; }
  const Parameter* FindParameter(const std::string& name) const;

  // Adds or updates a parameter (updates keep table order). Returns false
  // without touching the document if name is not a valid identifier.
  bool SetParameter(const std::string& name, const std::string& expression,
                    const std::string& comment = "");

  // Refuses to delete a parameter that other expressions reference — the
  // referencing parameters/features are reported through outReferences.
  // Returns false if absent or referenced.
  bool RemoveParameter(const std::string& name,
                       std::vector<std::string>* outReferences = nullptr);

  // Renames a parameter and rewrites every expression referencing it (other
  // parameters, feature fields, configuration overrides -- the
  // name each overrides too), so references never dangle silently.
  // Returns false if oldName is absent or newName is invalid/taken.
  bool RenameParameter(const std::string& oldName, const std::string& newName);

  // Everything that references `name`, as human-readable labels ("parameter
  // 'depth'", "feature 'Extrude 1'"). Backs delete
  // refusal and UI hints. Non-const because it walks VisitExprs (read-only
  // here).
  std::vector<std::string> FindParameterReferences(const std::string& name);
  // The part's own numbers (sheet-metal and tube rules, tolerances) whose
  // expressions do not stand, as the last regeneration found them.
  const std::vector<DocumentExprProblem>& ExprProblems() const {
    return m_exprProblems;
  }
  // Every bound expression text of the features, with who
  // holds it ("feature 'Boss'"), read-only: what a
  // reference search outside the document (a table's) walks.
  void
  ForEachExprText(const std::function<void(const std::string& owner,
                                           const std::string& text)>& visit);

  // Parameter values from the last regeneration; what feature expressions
  // (and UI previews) evaluate against. This is the EFFECTIVE scope: the
  // project symbols (if any) overlaid with this document's local parameters
  // (local shadows project), so a downstream read sees one table.
  const SymbolTable& Symbols() const { return m_symbols; }
  // Re-evaluates the variables into Symbols() against the project table as
  // it is now, without regenerating: for a part none of whose features read
  // a project value that moved, which must still see a variable just added
  // (docs/variables/README.md#editing-a-project-variable). Version() stays.
  void RefreshSymbols() { EvaluateParameters(); }
  // Moves whenever Symbols() comes out different from the last evaluation
  // (a project variable moved, one was added or renamed). Version() does
  // not follow it -- a part that reads nothing that moved keeps its
  // geometry and its render cache -- so a copy that holds this document's
  // symbols (a configured copy, an analysis part) keys on this too: what a
  // study's loads read is the copy's table
  // (docs/variables/README.md#editing-a-project-variable). Session-local,
  // not copied.
  uint64_t SymbolsRevision() const { return m_symbolsRevision; }

  // The effective scope as it would be in `configuration` (0 = base),
  // whichever is active, without regenerating: the variables only, which is
  // all an expression requirement reads
  // (docs/requirements/README.md#expression). A configuration the document
  // does not have reads as base; the caller checks FindConfiguration first.
  SymbolTable SymbolsIn(uint64_t configuration) const;

  // Project-wide variables (docs/variables/README.md#concepts). A
  // Document keeps its own m_parameters as the PART-LOCAL scope and borrows a
  // non-owning pointer to the project scope's evaluated symbols; regeneration
  // resolves expressions local-first, then project. AppState owns the project
  // table and points every slot's Document here (on load, part add, activate).
  // Headless and core tests inject the pointer directly, so the core stays
  // self- contained. Null = no project scope (a bare Document evaluates
  // local-only).
  void SetProjectSymbols(const SymbolTable* projectSymbols) {
    m_projectSymbols = projectSymbols;
  }
  const SymbolTable* ProjectSymbols() const { return m_projectSymbols; }

  // The project scope's parameter EXPRESSIONS (same owner as the symbols).
  // Needed when a configuration overrides a project variable: derived project
  // variables (`height = opening + 2*sec`) must re-evaluate under the
  // override for THIS document, which requires their expressions, not just
  // their project-level values. Null = overrides shadow the named variable
  // only (dependents keep their project values — the pre-wiring behavior).
  void SetProjectParameters(const std::vector<Parameter>* projectParameters) {
    m_projectParameters = projectParameters;
  }

  // Removes and returns the local parameter table without regenerating. Used
  // when a single loaded part is promoted to be the whole project (its params
  // become the project scope): the caller re-wires + regenerates.
  std::vector<Parameter> TakeParameters() {
    return std::exchange(m_parameters, {});
  }

  // Replaces the local parameter table without regenerating — serializer/loader
  // scaffolding (e.g. injecting the project scope into a single-part file
  // write, then restoring). Not for model edits; use SetParameter for those.
  void SetParametersRaw(std::vector<Parameter> params) {
    m_parameters = std::move(params);
  }

  // Runs `rename` -- edits that only change what the recipe CALLS things: a
  // project variable's name in its expressions, another document's id in a
  // copy -- and files every evaluation under the keys the renamed recipe
  // has, so nothing is built again for a new name
  // (docs/assemblies/README.md#importing-an-assembly). The scope
  // (SetProjectSymbols) may be changed inside `rename` too. False when the
  // evaluations could not be kept: one of them was not this recipe's, or a
  // value reads otherwise after it. Either way the caller regenerates, which
  // then finds everything cached, or builds it.
  bool RenameInPlace(const std::function<void()>& rename);
  // Every expression text the document holds -- its variables', its
  // features', its rules', its configurations' -- through `rewrite`. The
  // caller regenerates.
  void RewriteExprTexts(
      const std::function<std::string(const std::string&)>& rewrite);

  // Rewrites references to `oldName` into `newName` in this document's feature
  // expressions, its local-parameter expressions and its
  // configurations' overrides (the name each overrides, and the texts),
  // WITHOUT renaming any local
  // parameter DECLARATION (the declaration lives in the project scope). Backs a
  // project-variable rename, which must rewrite refs across every part. Returns
  // false and touches nothing if a local parameter named `oldName` shadows the
  // project variable (references then resolve locally and must not move) — or
  // if newName is invalid. Does NOT regenerate; the caller regenerates all.
  bool RewriteProjectVarRefs(const std::string& oldName,
                             const std::string& newName);

  // CAM setups (v58, docs/cam/README.md#invariants). Document-level objects
  // like studies: they describe how to cut the model, and change nothing about
  // it — so they are deliberately OUTSIDE the regen chain hash (a new setup
  // must not rebuild the geometry).

  // ---- Studies an old file held ------------------------------------------
  // A part has no studies: they live in simulation documents
  // (docs/simulation/README.md#the-simulation-document-core). A part saved
  // before they moved carries them in its file; the reader keeps them here,
  // as read, for the open to move into a simulation
  // (docs/simulation/README.md#moving-studies-into-a-simulation). Nothing
  // else reads them, nothing writes them, and a copy does not carry them.
  const fem::OldStudies* OldStudiesRead() const { return m_oldStudies.get(); }
  void SetOldStudies(std::shared_ptr<fem::OldStudies> studies) {
    m_oldStudies = std::move(studies);
  }
  std::shared_ptr<fem::OldStudies> TakeOldStudies() {
    return std::exchange(m_oldStudies, nullptr);
  }

  // ---- Tolerances (docs/tolerances/README.md) ------------------------------
  // Permitted variation of measured features, keyed by element. Like studies
  // and CAM setups these are document-level objects OUTSIDE the regen chain
  // hash, and here that is not merely an optimisation but the whole claim: a
  // size tolerance does not move a surface, so a tolerance-only edit must
  // rebuild exactly zero features. tests/test_tolerances.cpp asserts it.

  const std::vector<Tolerance>& GetTolerances() const { return m_tolerances; }
  const Tolerance* FindTolerance(uint64_t id) const;
  // The SIZE tolerance on `ref`, or nullptr — never a distance tolerance that
  // merely starts there, which is a statement about a gap and not about this
  // face. The lookup check_fits runs per mate.
  const Tolerance* ToleranceFor(const ElementRef& ref) const;
  // The tolerance on the same SUBJECT — `ref` alone for a size, the ordered
  // pair for a distance. This is the key SetTolerance upserts on, and so the
  // one an undo has to snapshot: ToleranceFor answers a different question
  // ("how big is this face"), and using it to snapshot a DISTANCE edit either
  // finds nothing and undoes by deleting, or finds the face's unrelated size
  // tolerance and undoes nothing at all.
  const Tolerance* ToleranceForSubject(const ElementRef& ref,
                                       const ElementRef& ref2) const;

  // Adds or REPLACES the tolerance on the same SUBJECT — `t.ref` for a size,
  // the ordered pair (`t.ref`, `t.ref2`) for a distance, so a face can carry
  // its own size and any number of distances measured from it. When `t.id`
  // is 0 it keeps the replaced one's id (a band edited is the same
  // tolerance) or assigns a fresh one, and keeps list position when it
  // replaces.
  // Returns the stored tolerance.
  const Tolerance& SetTolerance(Tolerance t);
  // Removes the tolerance with `id`; false if absent.
  bool RemoveTolerance(uint64_t id);
  // Appends a fully-formed tolerance keeping its id, raising the id
  // high-water mark past it. For deserialization and redo.
  void RestoreTolerance(Tolerance t);

  // ---- Geometric tolerancing
  // (docs/tolerances/README.md#geometric-tolerances) --------------------------
  // Datum features and feature control frames on the part's faces. Outside
  // the regeneration hash like the tolerances: a GD&T edit rebuilds nothing.
  // A face that no longer resolves is kept and listed, as a tolerance's is.
  const std::vector<DatumFeature>& GetDatumFeatures() const {
    return m_datumFeatures;
  }
  const std::vector<GeometricTolerance>& GetGeometricTolerances() const {
    return m_geometricTolerances;
  }
  const DatumFeature* FindDatumFeature(uint64_t id) const;
  const DatumFeature* DatumFeatureWithLetter(const std::string& letter) const;
  const DatumFeature* DatumFeatureOn(const ElementRef& face) const;
  const GeometricTolerance* FindGeometricTolerance(uint64_t id) const;
  // Empty when `d` may be stored; else why not. Its letter is one ISO 5459
  // allows and no other face of the part carries; a datum feature whose
  // letter a frame names keeps it. (Set replaces the one on the same face,
  // or the one with `d.id`.)
  [[nodiscard]] std::string CheckDatumFeature(const DatumFeature& d) const;
  // Empty when `g` may be stored: a frame ISO 1101 can write, on one or
  // more faces, every datum it names one of the part's datum features
  // (refused naming the ones it has).
  [[nodiscard]] std::string
  CheckGeometricTolerance(const GeometricTolerance& g) const;
  // Empty when the datum feature or frame `id` may be removed: a datum
  // feature a frame names is refused, naming the frame.
  [[nodiscard]] std::string CheckRemoveGdt(uint64_t id) const;
  // Adds, or replaces the datum feature with `d.id` or on the same face
  // (keeping its id). Returns the stored one.
  const DatumFeature& SetDatumFeature(DatumFeature d);
  // Adds (`g.id` 0, or an id not held) or replaces the frame with `g.id`.
  const GeometricTolerance& SetGeometricTolerance(GeometricTolerance g);
  bool RemoveDatumFeature(uint64_t id);
  bool RemoveGeometricTolerance(uint64_t id);

  // ---- Units ------------------------------------------------------------
  // The units this document is READ in. Presentation only: storage stays
  // millimetres, grams and degrees, so changing this cannot move a vertex.
  // Document-level rather than a preference because a part authored in
  // inches has to display in inches for whoever opens it (core/Units.h).
  const units::System& Units() const { return m_units; }
  void SetUnits(const units::System& u) {
    m_units = u;
    MarkEdited();
  }

  // ---- Sheet metal (docs/sheetmetal/README.md) -----------------------------
  // The stock this part is made from and how it bends: one per document,
  // read by every sheet feature during regeneration. Unset until a sheet
  // feature needs it, and then required — a flange cannot guess its own
  // thickness. Document-level for the reason units and tolerances are: a
  // part is cut from ONE sheet, so a per-feature gauge would let a body be
  // two thicknesses at once and nothing could refuse it.
  //
  // Unlike tolerances, this one IS geometry: changing the gauge rebuilds
  // every sheet feature, which is why it participates in the regen chain
  // hash (Document::ChainHash).
  const std::optional<sheet::SheetMetalRules>& SheetMetal() const {
    return m_sheetMetal;
  }
  // Regenerates, unlike SetUnits and the tolerance mutators: the gauge is an
  // input to geometry, so changing it has to rebuild the flanges that read it.
  void SetSheetMetal(std::optional<sheet::SheetMetalRules> rules) {
    m_sheetMetal = std::move(rules);
    Regenerate();
  }

  // The stock a tube part is BENT from — the material, the size and the
  // bender, read by check_tube and the cut list. Document-level for the same
  // reason the sheet's gauge is: a frame member is one length of tube, and a
  // per-feature size would let a body be two walls at once.
  //
  // Unlike the sheet's rules this drives NO geometry — a Pipe carries its own
  // diameter and wall, and a former is a number on the path. Changing it can
  // therefore not rebuild anything, and does not: it changes what the checks
  // say, which is why it sits outside the regen chain like a tolerance.
  const std::optional<tube::TubeRules>& Tube() const { return m_tube; }
  void SetTube(std::optional<tube::TubeRules> rules) {
    m_tube = std::move(rules);
    MarkEdited();
  }

  // How this part is PRINTED — the process and the material it is printed in
  // (docs/tolerances/README.md#printed-parts). Unset for a part that is not
  // printed. It lives on the part, not on a body's material or a preference:
  // a part is made one way, by one process, whichever machine or tab opens it,
  // and the same PETG is printed or moulded with different allowances.
  //
  // It drives ONE kind of geometry: a Hole with a clearance fit is modelled
  // at the fit's size plus the hole allowance, because the fit names the
  // size it must come out at. Everything else it changes is what check_fit,
  // check_fits, print_allowance and the Thread editor say should be
  // modelled. The regen hash folds the process into fitted clearance holes
  // only, so setting it rebuilds those (and what follows them), and on a
  // part without one it does not regenerate at all — the version stays, so
  // nothing reads a solved study as stale over it.
  const std::optional<printfit::Process>& PrintProcess() const {
    return m_print;
  }
  void SetPrintProcess(std::optional<printfit::Process> p);
  // The part's SLICER settings and its bodies' overrides (v181,
  // core/PrintSettings.h): walls, shells, infill, supports, brim. What
  // export_print_job hands the slicer per object and what the printed mass
  // weighs. Only the part's `direction` drives geometry -- a printed hole's
  // teardrop points up it -- so a new one rebuilds those holes and nothing
  // else regenerates.
  const printset::PartSettings& PrintSettings() const {
    return m_printSettings;
  }
  void SetPrintSettings(printset::PartSettings s);

  // ---- Hands (v246, docs/assemblies/README.md#mirrored-occurrences) ------
  // The part as its OPPOSITE HAND: a copy whose bodies are this part's
  // reflected about its own XZ plane (hand::Reflection), each once, through
  // a copying transform that keeps every sub-shape's order -- so every face,
  // edge and element name is the same name, and a mate, a load or a drawing
  // dimension that names a face finds its mirror image. What a mirrored
  // occurrence is made of: assembly::Flatten and ui::OccurrencePartDoc hand
  // it out in this part's place, at the occurrence's ordinary placement.
  //
  // Built on first use and kept until this document regenerates (its
  // Version moves); lives exactly as long as this document. Read-only: its
  // features are this part's, its bodies the reflected ones, and nothing
  // regenerates it.
  const Document& Mirrored() const;
  // The part as an ASSEMBLY CUT leaves it
  // (docs/assemblies/README.md#assembly-cuts): a copy whose bodies have every
  // tool (in this part's frame) subtracted, made as the opposite hand is --
  // the features are this part's, nothing regenerates it, and it is built on
  // first use and kept, per KeyOf(tools), until this document regenerates.
  // `doc` is null when the tools remove nothing (the placement is then this
  // part as designed); `removedMm3` is what each tool took, in order.
  struct AssemblyCutCopy {
    const Document* doc = nullptr;
    uint64_t key = 0;
    std::vector<double> removedMm3;
    std::string error;
  };
  AssemblyCutCopy
  CutByAssembly(const std::vector<assemblycut::Tool>& tools) const;
  // What the two hands are called where they are listed apart -- the BOM,
  // a balloon, a drawing's opposite-hand note ("upright LH" / "upright RH").
  // Both empty (the default) and the mirrored one reads "<part> (mirrored)".
  struct HandNames {
    std::string asModelled;
    std::string mirrored;
    bool operator==(const HandNames&) const = default;
  };
  const HandNames& GetHandNames() const { return m_handNames; }
  void SetHandNames(HandNames names) {
    m_handNames = std::move(names);
    MarkEdited();
  }

  // ---- Source (v249, docs/assemblies/README.md#part-sources) ----------
  // Where this part comes from: bought (vendor, part number) or made (a
  // process). Unset is unsourced, never defaulted. Drives no geometry, so
  // setting it moves the save stamp and not the Version. The caller has
  // already refused what partsource::Refusal refuses.
  const partsource::Source& PartSource() const { return m_partSource; }
  void SetPartSource(partsource::Source s) {
    m_partSource = std::move(s);
    MarkEdited();
  }

  // ---- Part mass (v280, docs/inspect/README.md#a-parts-mass) -----------
  // What the whole part weighs (PartMass): shared among its bodies by
  // volume at every reading. Drives no geometry, so setting it moves the
  // save stamp and not the Version; a reader that keeps a mass keys on
  // SaveStamp(). The caller has already refused what PartMassRefusal does.
  const PartMass& GetPartMass() const { return m_partMass; }
  void SetPartMass(PartMass m) {
    m_partMass = std::move(m);
    MarkEdited();
  }

  // ---- Reference part (v275, docs/modeling/derived.md#reference-parts) ---
  // Layout / construction geometry (a skeleton, an envelope): regeneration
  // stamps every body the part makes with Body::reference = true, and a
  // reference part with zero bodies still counts as reference. Omitted from
  // the BOM, sourcing checks, mass, clash, attachment, exports and stills;
  // shown translucent with its Frames in assembly viewports when Reference
  // geometry is on.
  bool IsReference() const { return m_reference; }
  void SetReference(bool reference);

  // ---- Configurations ---------------------------------------------------
  // Named variants (parameter overrides + feature suppression), a sibling to
  // the parameter table like studies — not Features. The ACTIVE configuration
  // (0 = base, the model as authored) is applied during regeneration by
  // overlaying its overrides onto the symbol table and composing its
  // suppression set; no stored parameter/feature state is mutated. See
  // docs/configurations/README.md.

  const std::vector<Configuration>& GetConfigurations() const {
    return m_configurations;
  }
  // Read-only: an edit through a mutable reference would never reach
  // SaveStamp(). Edit one with ReplaceConfiguration, which stamps.
  const Configuration* FindConfiguration(uint64_t id) const;

  // Appends a configuration with a doc-unique id (auto-named "Configuration N"
  // when empty) and returns it. Does not change the active configuration.
  Configuration& AddConfiguration(const std::string& name = "");
  // Removes the configuration with `id`; if it was active, falls back to base
  // and regenerates. Returns false if absent.
  bool RemoveConfiguration(uint64_t id);
  // Appends a fully-formed configuration (keeping its id) and raises the id
  // high-water mark. For deserialization / undo.
  void RestoreConfiguration(Configuration cfg);
  // Replaces the configuration with `cfg.id` in place. Returns false if absent.
  // Regenerates when it is the active one. Backs the modify Command.
  bool ReplaceConfiguration(Configuration cfg);

  // Bumped whenever the CONFIGURATION LIST changes — added, removed, edited.
  // Editing a configuration the document does not have active changes no
  // geometry, so Version() does not move; anything that evaluates this
  // document in another configuration (a drawing view naming one) would go on
  // showing the variant as it was. Session-local like Version(), and not
  // copied: a copy starts its own count.
  uint64_t ConfigurationsRevision() const { return m_configurationsRevision; }

  // Which configuration regeneration applies (0 = base). Persisted like the
  // rollback bar. SetActiveConfiguration regenerates; returns false for an
  // unknown non-zero id.
  uint64_t ActiveConfiguration() const { return m_activeConfiguration; }
  bool SetActiveConfiguration(uint64_t id);
  // Loader hook: set the active id without regenerating (the load's own regen
  // rebuilds bodies once). Does not stamp: a loader sets its baseline after,
  // and a motion run sets it on a throwaway copy.
  void SetActiveConfigurationRaw(uint64_t id) { m_activeConfiguration = id; }
  // The active configuration, or nullptr when base (0) or unknown.
  const Configuration* ActiveConfig() const;

  // Whether feature `index` is suppressed under the active configuration: its
  // authored `suppressed` flag OR the active config suppresses its id. This is
  // what regeneration honors (and folds into the regen cache key).
  bool EffectiveSuppressed(size_t index) const;

  // Allocates the next document-unique id (studies and their loads draw from
  // the same counter as features, so ids never collide across kinds).
  uint64_t AllocateId() { return m_nextId++; }
  // Raises the id high-water mark on load so freshly allocated ids never
  // collide with deserialized ones.
  void EnsureNextIdAtLeast(uint64_t id) {
    if (id > m_nextId)
      m_nextId = id;
  }

  // Rebuilds all bodies by executing the feature list in order, after
  // re-evaluating the parameter table and every expression-driven feature
  // field. Returns false if any feature failed; bodies then reflect the
  // successful prefix.
  bool Regenerate();
  // Like Regenerate(), but leaves Version() and SaveStamp() untouched when the
  // regeneration leaves the chain hash, executed count, bodies, and feature
  // diagnostics unchanged (used by project-variable sync).
  bool RegeneratePreservingUnchanged();

  // Suspends regeneration for a batch of edits (loading a file, importing an
  // assembly), running exactly one Regenerate when the last guard releases.
  //
  // Every InsertFeature regenerates, which the regen cache keeps cheap in
  // EXECUTION — but not in bookkeeping: each pass re-serializes and re-hashes
  // every feature so far, so loading N features costs N^2/2 feature-JSON
  // dumps (about 11k of them for a 148-feature part, tens of seconds before
  // any geometry is built). Adding the features first and regenerating once
  // is the same result for a fraction of the work.
  class BulkEdit {
  public:
    explicit BulkEdit(Document& doc) : m_doc(doc) { m_doc.m_bulkDepth++; }
    ~BulkEdit() {
      if (--m_doc.m_bulkDepth == 0)
        m_doc.Regenerate();
    }
    BulkEdit(const BulkEdit&) = delete;
    BulkEdit& operator=(const BulkEdit&) = delete;

  private:
    Document& m_doc;
  };
  bool InBulkEdit() const { return m_bulkDepth > 0; }

  const std::vector<Body>& GetBodies() const { return m_bodies; }

  // Baked geometry (docs/versioning/README.md#baked-geometry): bodies read from
  // the saved project, to be used INSTEAD of executing the feature list — but
  // only if they still describe it. The next Regenerate compares `tipHash`
  // against the chain hash it computes and either installs these bodies
  // (executing nothing) or ignores them and rebuilds. Loaders adopt inside a
  // BulkEdit, so that comparison happens exactly once.
  // Whether saving bakes the geometry beside the recipe (default true).
  // Persisted with the project; turning it off also writes a .gitignore, for
  // people who would rather keep the repo small and pay the rebuild.
  bool CommitGeometry() const { return m_commitGeometry; }
  void SetCommitGeometry(bool on) {
    m_commitGeometry = on;
    MarkEdited();
  }

  // `warnings` maps feature id -> the advisory that feature raised when the
  // geometry was built. Warnings are a product of EXECUTION, and a baked open
  // executes nothing — without carrying them the model would silently lose
  // its advice ("this draft changes the body by 46%") on every open.
  // `source` names where the blob was read (see BodiesAreBlob); empty for
  // bodies handed over from another document.
  void AdoptBakedGeometry(std::vector<Body> bodies, size_t tipHash,
                          std::map<uint64_t, std::string> warnings = {},
                          std::string source = {}) {
    m_bakedBodies = std::move(bodies);
    m_bakedHash = tipHash;
    m_bakedWarnings = std::move(warnings);
    m_bakedSource = std::move(source);
  }

  // ---- Reference-image assets (v49) -------------------------------------
  // Raw pixel bytes for sketch reference images (see
  // docs/sketching/README.md#reference-images-underlays), keyed by asset name.
  // Kept at document scope — NOT on the sketch feature — so they survive
  // undo/redo (which rebuilds features from JSON, and JSON never carries the
  // bytes) and so the renderer decodes each asset into a texture once no matter
  // how many images reference it. Serialization persists only the assets an
  // image actually references.
  void SetAsset(const std::string& name, std::vector<unsigned char> bytes) {
    m_assets[name] = std::move(bytes);
    MarkEdited();
  }
  const std::vector<unsigned char>* GetAsset(const std::string& name) const {
    auto it = m_assets.find(name);
    return it == m_assets.end() ? nullptr : &it->second;
  }
  const std::map<std::string, std::vector<unsigned char>>& GetAssets() const {
    return m_assets;
  }

  // Incremented on every regeneration; lets the UI detect when to re-upload
  // render meshes without observing individual edits.
  uint64_t Version() const { return m_version; }

  // The version a reader is told (`revision.version`, remote::PartRevision):
  // Version(), except after a refused call's rollback put the part back as
  // it stood at an earlier revision -- then that one, so a refusal moves
  // nothing a caller keys on
  // (docs/scripting/rpc.md#a-refused-call-changes-nothing). Version()
  // itself moves on, so no cache keyed on it serves the state the rollback
  // replaced; the two meet again at the next regeneration, past every
  // number the rolled-back edits used.
  uint64_t Revision() const {
    return m_version == m_restoredAt ? m_restoredAs : m_version;
  }
  // A rollback left the part as it stood at `revision` (a Revision() read
  // before the call).
  void RestoredTo(uint64_t revision) {
    m_restoredAt = m_version;
    m_restoredAs = revision;
  }

  // Whether the document has changed since it was saved, as one number: it
  // moves on every regeneration AND on every edit to saved state that
  // regenerates nothing — a tolerance, the units, the tube or print process,
  // a study, a configuration that is not the active one, an asset. Dirty
  // tracking and autosave compare THIS against the stamp taken at the save,
  // never Version(): those edits leave Version() where it was, and a project
  // that reads clean is closed without a prompt.
  //
  // Both counters only grow, so the sum moves whenever either does. An undo
  // is an edit too — undoing back to the saved state reads dirty, which is
  // the safe direction. Every non-const mutator of saved state either
  // regenerates or calls MarkEdited(); tests/test_conventions.cpp holds new
  // ones to that (docs/versioning/README.md#unsaved-changes).
  uint64_t SaveStamp() const { return m_version + m_edits; }

  // Which document this is, as opposed to how far it has been edited. Unique
  // per instance for the life of the process and never reused.
  //
  // Anyone who remembers "I already handled version N" needs it, because
  // Version() restarts at 0 every time the document is replaced (new project,
  // open, history restore). Autosaver learned that the hard way: it skipped
  // saving a freshly opened document whose version happened to match the
  // version it had autosaved from the PREVIOUS one — silently, for the rest
  // of the session.
  uint64_t InstanceId() const { return m_instanceId; }

  // ---- Heavy features off the frame -------------------------------------
  // (docs/ui/long-operations.md#heavy-features). A document that builds
  // heavy features off the frame stops its regeneration at one its caches
  // miss: that feature is Building, everything after it Waiting, the bodies
  // are those before it, and PendingBuild() says what to build. The app
  // sets it on every part it holds; nothing else does, so a bare document,
  // a copy or a worker's load builds everything inline as it always has.
  // Not copied, not saved.
  void SetBuildsOffFrame(bool on) { m_buildsOffFrame = on; }
  bool BuildsOffFrame() const { return m_buildsOffFrame; }
  // Documents CONSTRUCTED on this thread while a scope is held build off the
  // frame: ReadProject's workers hold one, so an open that rebuilds a heavy
  // feature stops at it rather than building it inside the read. A copy
  // never does.
  class BuildOffFrameScope {
  public:
    BuildOffFrameScope();
    ~BuildOffFrameScope();
    BuildOffFrameScope(const BuildOffFrameScope&) = delete;
    BuildOffFrameScope& operator=(const BuildOffFrameScope&) = delete;

  private:
    bool m_saved;
  };

  enum class BuildState { Built, Building, Waiting, Cancelled };
  // A feature's state as of the last regeneration: Built for every feature
  // that executed, hit a cache, failed or was rolled back.
  BuildState BuildStateOf(uint64_t featureId) const {
    const auto it = m_unbuilt.find(featureId);
    return it == m_unbuilt.end() ? BuildState::Built : it->second;
  }
  // Whether any feature is not built (Building, Waiting or Cancelled).
  bool HasUnbuilt() const { return !m_unbuilt.empty(); }
  // The feature the last regeneration stopped at, and what it needs; null
  // when nothing is building. `serial` moves whenever the request is a new
  // one (another key, or after a regeneration that asked for nothing).
  const heavy::Request* PendingBuild() const { return m_pending.get(); }
  std::shared_ptr<heavy::Request> PendingBuildShared() const {
    return m_pending;
  }
  uint64_t PendingSerial() const { return m_pendingSerial; }
  // The job's own copy of the pending request, with `rest`: this part from
  // the requested feature to its end, as a document of its own, that the
  // worker regenerates (heavy::Run). MAIN THREAD, as it reads the shapes
  // the frame meshes: the features are clones whose derived shapes the
  // tail can read are deep copies (Feature::DetachDerivedShapes), the
  // bodies the feature reads are deep copies seeded as the evaluation
  // before it, and nothing else is evaluated -- the first regeneration of
  // `rest` hits up to the feature and executes from it. `featureOnly` stops
  // `rest` after the feature (a trial: the commit builds what follows).
  // Null when nothing is pending.
  [[nodiscard]] std::shared_ptr<heavy::Request>
  SnapshotRest(bool featureOnly = false) const;
  // Lands a finished job: its evaluations adopted (each untouched input
  // shape the document's own again) and the part regenerated under a
  // LandingScope. The caller has checked the job answers PendingBuild().
  bool LandBuild(heavy::Request& job);
  // Held by the regeneration that lands a job: a feature that misses the
  // cache and is not among `evaluated` (the chain hashes the job built) --
  // one an edit made while it built changed -- is not executed here but
  // asked for, as a heavy feature is, so a landing never executes what
  // follows on the frame.
  class LandingScope {
  public:
    LandingScope(Document& doc, std::unordered_set<size_t> evaluated);
    ~LandingScope();
    LandingScope(const LandingScope&) = delete;
    LandingScope& operator=(const LandingScope&) = delete;

  private:
    Document& m_doc;
    std::unordered_set<size_t> m_evaluated;
  };
  // Gives every cached body a shape `shapeOf` returns for it (a job's
  // copies back to the part's own shapes, before AdoptEvaluations).
  void
  RemapCachedShapes(const std::function<CADShape(const CADShape&)>& shapeOf);
  // Marks the evaluation with chain hash `hash` not built (cancelled): a
  // regeneration that reaches it uncached leaves it Cancelled instead of
  // asking for it. Regenerates.
  void CancelBuild(size_t hash);
  // Clears a Cancelled mark on the feature, so the next regeneration asks
  // for its build again. Regenerates. False when it carried none.
  bool RequestBuild(uint64_t featureId);

  // Incremental regeneration (R3): how much of the last Regenerate came
  // from the regeneration cache vs. actually executed. Observable, not vibes.
  struct RegenStats {
    size_t executed = 0;
    size_t cached = 0;
  };
  const RegenStats& LastRegenStats() const { return m_lastStats; }

  // The chain hash of the whole feature list as of the last regeneration —
  // the same value the regen cache keys its last entry on, exposed so the
  // saved geometry can be tagged with it (and a load can ask "is this blob
  // still the answer?"). 0 before the first regeneration or with no features.
  size_t TipChainHash() const { return m_tipHash; }
  // The chain hash of feature `index` as of the last regeneration -- the
  // key of the history up to and including it, the same in every process
  // -- or 0 beyond what that regeneration covered. What an Opening feature's
  // solve keys the body it cuts on (docs/assemblies/routing.md#openings).
  size_t ChainHashAt(size_t index) const {
    return index < m_chain.size() ? m_chain[index] : 0;
  }
  // Whether the bodies in memory were INSTALLED from the geometry blob at
  // `source` (the directory a baked open read) carrying `hash`, with nothing
  // executed since. A save may skip rewriting a blob that carries the
  // recipe's hash only when this holds: the hash names the recipe, not the
  // code that ran it, and a build that changed what a recipe produces
  // regenerated a part, saved it, and left the previous build's bodies on
  // disk under the same hash. The source matters as much as the hash: a
  // project opened from one file and saved as another must write the second
  // file's blob, whatever hash an older save left there.
  bool BodiesAreBlob(size_t hash, const std::string& source) const {
    return m_bodiesFromBlob != 0 && m_bodiesFromBlob == hash &&
           !source.empty() && m_bodiesBlobSource == source;
  }
  void ClearRegenCache() {
    m_cache.clear();
    m_chain.clear();
    m_selectiveCache.clear();
    m_selectiveChain.clear();
  }
  // How many evaluations the regeneration cache holds, across every history
  // it remembers, and the most it may (RegenCacheCap). For the cap test.
  size_t RegenCacheSize() const { return m_cache.size(); }
  size_t RegenCacheCap() const;

  // Whether the feature's last execution ended in a fault OpenCASCADE's
  // signal scope caught (occsig::FaultCount moved during it): its error is
  // an ordinary one, and `regen` marks it `kernel_fault`. The regeneration
  // that saw it dropped the regen cache, and does not cache the result, so
  // nothing built on a heap the fault may have written is served again.
  bool KernelFaulted(uint64_t featureId) const {
    return m_kernelFaulted.count(featureId) != 0;
  }

  // The body list as it stood after feature `index` executed, from the regen
  // cache — i.e. feature `index + 1`'s input. Valid for the chain the last
  // Regenerate covered; null when the cache doesn't reach `index`, and null
  // for the placeholder entries a baked open installs (bodiesValid false):
  // their empty list is not "no bodies", and a check reading it refused
  // every blend edge as on a body that no longer exists. Used by edge
  // picking to resolve refs against a blend's input.
  const std::vector<Body>* CachedBodiesAfter(size_t index) const {
    if (index >= m_chain.size())
      return nullptr;
    const auto it = m_cache.find(m_chain[index]);
    return it != m_cache.end() && it->second.bodiesValid
               ? &it->second.bodiesAfter
               : nullptr;
  }

  // Rollback bar (R2): regeneration executes features [0, rollback) only;
  // the rest are skipped (grayed in the tree, params untouched). -1 = end.
  // Persisted with the document, like the rollback marker in commercial CAD.
  int Rollback() const { return m_rollback; }
  void SetRollback(int index) { SetMarker(m_rollback, index); }

  // A SECOND rollback marker, NOT persisted: where the VIEW is stopping, as
  // opposed to where the user parked the bar. Sketch edit sets it to the
  // sketch's first consumer, so the solid built FROM the sketch is not in
  // front of the sketch while you edit it — the rollback every commercial CAD
  // does on "edit sketch". Kept apart from m_rollback because the document
  // you save must be the document you had: this one never reaches JSON, so no
  // format version, no golden, and a save during sketch edit is unaffected.
  int ViewRollback() const { return m_viewRollback; }
  void SetViewRollback(int index) { SetMarker(m_viewRollback, index); }

  // The marker regeneration actually stops at: the EARLIER of the two, since
  // each independently says "do not execute past here". -1 = the end.
  int EffectiveRollback() const {
    if (m_rollback < 0)
      return m_viewRollback;
    if (m_viewRollback < 0)
      return m_rollback;
    return std::min(m_rollback, m_viewRollback);
  }

  // The index of the earliest feature that NAMES `featureId` (Feature::
  // VisitFeatureRefs), searching only after that feature's own position — a
  // reference may only point backwards, so nothing at or before it consumes
  // it. -1 when the id is unknown or nothing consumes it.
  // A feature naming an id the feature at `featureId` OWNS (a Template
  // instance's expanded features, Feature::VisitOwnedIds) consumes it too.
  int FirstConsumerIndex(uint64_t featureId) const;

  // The index of the feature that owns `id` -- the feature itself, or the
  // Template instance whose expanded feature it is. -1 when nothing does.
  int OwnerIndex(uint64_t id) const;

private:
  // Every expression slot of the features, the sheet-metal and
  // tube rules and the tolerances, with who holds it: "feature 'Boss'",
  // "sheet-metal rules", "tolerance 12". The one walk
  // rename and the delete refusal read
  // (docs/variables/README.md#numbers-that-are-expressions).
  void VisitDocumentExprs(const std::function<void(const std::string& owner,
                                                   const ExprSlot&)>& visit);
  // Evaluates the rules' and the tolerances' slots over the symbols, keeping
  // the last good values of an owner whose new ones cannot stand, and
  // records why in m_exprProblems. True when a value changed.
  bool EvaluateDocumentExprs();
  // Renames `oldName` in every slot and configuration override, the name an
  // override targets included. Not the parameter table, nor a regeneration.
  void RenameReferences(const std::string& oldName, const std::string& newName);

  // The one copy implementation; both public forms and SnapshotRest
  // delegate to it (CopyKind, declared below).

  // Records an edit to saved state that does not regenerate (SaveStamp()).
  // CommandStack calls it too: whatever a command, its undo or its redo
  // did, it was an edit — the backstop for a command that changes saved
  // state some way the mutators above do not see.
  void MarkEdited() { ++m_edits; }
  friend class CommandStack;

  // Topo-sorts m_parameters by expression dependency and evaluates them into
  // m_symbols. Failures (parse error, unknown name, cycle) set the affected
  // parameters' `error` and keep their last good values.
  void EvaluateParameters();
  // A hash of every bound expression of the document evaluated in each
  // configuration that is NOT the active one (base included when another is
  // active); 0 for a document without configurations. The active one's are
  // in the chain hash already. A configured copy (ConfiguredPartDocument)
  // and a Derived link to a configuration key on Version(), so a
  // regeneration that changes what another configuration evaluates to must
  // move it even when the active result is the same.
  size_t OtherConfigurationsKey();
  // EvaluateParameters' body: `params` evaluated into `out` under `cfg`
  // (null = base), against this document's project scope and tables.
  void EvaluateInto(const Configuration* cfg, std::vector<Parameter>& params,
                    SymbolTable& out) const;

  std::vector<std::unique_ptr<Feature>> m_features;
  std::map<std::string, std::vector<unsigned char>>
      m_assets; // v49 image pixels
  std::vector<Body> m_bodies;
  catalog::Json m_generator = nullptr;
  RouteOwner m_routeOwner;   // saved; see RouteOwnerOf()
  SpringOwner m_springOwner; // saved; see SpringOwnerOf()
  catalog::Json m_catalogs = catalog::Json::array();
  std::vector<lookuptable::Table> m_tables;
  nlohmann::json m_requirements = nlohmann::json::array();
  std::vector<tmpl::Template> m_templates;
  std::vector<Parameter> m_parameters;
  std::vector<Tolerance> m_tolerances;
  std::vector<DatumFeature> m_datumFeatures;
  std::vector<GeometricTolerance> m_geometricTolerances;
  std::shared_ptr<fem::OldStudies> m_oldStudies; // TakeOldStudies
  static uint64_t NextInstanceId();

  std::vector<Configuration> m_configurations;
  units::System m_units;
  std::optional<sheet::SheetMetalRules> m_sheetMetal;
  std::optional<tube::TubeRules> m_tube;
  std::vector<DocumentExprProblem> m_exprProblems;
  std::optional<printfit::Process> m_print;
  printset::PartSettings m_printSettings;
  uint64_t m_activeConfiguration = 0; // 0 = base; persisted like m_rollback
  SymbolTable m_symbols;
  // Non-owning; owned by AppState (Phase V). Null for a bare Document.
  const SymbolTable* m_projectSymbols = nullptr;
  const std::vector<Parameter>* m_projectParameters = nullptr;
  uint64_t m_version = 0;
  uint64_t m_configurationsRevision = 0;
  uint64_t m_symbolsRevision = 0; // see SymbolsRevision()
  size_t m_symbolsHash = 0;       // Symbols() as SymbolsRevision() last saw it
  // What every configuration but the active one evaluates its expressions
  // to (OtherConfigurationsKey), as of the last regeneration: what a
  // regeneration that leaves Version() alone compares against.
  size_t m_otherConfigsKey = 0;
  uint64_t m_edits = 0; // saved-state edits that did not regenerate
  // Handed out once per instance by NextInstanceId(); see InstanceId().
  const uint64_t m_instanceId = NextInstanceId();
  uint64_t m_nextId = 1;
  // RestoredTo: the Version() a rollback ended at and the revision it
  // restored (transient: a copy, a load and a new document start without).
  uint64_t m_restoredAt = 0;
  uint64_t m_restoredAs = 0;
  // Sets one of the two rollback markers, clamping "at or past the end" to
  // -1, and regenerates when it actually moved. Shared so the transient
  // marker cannot drift from the persisted one's rules.
  void SetMarker(int& marker, int index) {
    if (index < 0 || index >= static_cast<int>(m_features.size()))
      index = -1;
    if (index == marker)
      return;
    marker = index;
    Regenerate();
  }

  int m_rollback = -1;
  int m_viewRollback = -1; // transient; see ViewRollback()
  int m_bulkDepth = 0;     // >0 = a BulkEdit guard is deferring regeneration
  size_t m_tipHash = 0;    // chain hash of the last regenerated feature list
  // Bodies loaded from the project's geometry blob, awaiting the hash check
  // in the next Regenerate. Cleared once used or rejected — this is a
  // hand-off, not a second source of truth.
  std::vector<Body> m_bakedBodies;
  size_t m_bakedHash = 0;
  std::map<uint64_t, std::string> m_bakedWarnings;
  std::string m_bakedSource;
  size_t m_bodiesFromBlob = 0;    // see BodiesAreBlob()
  std::string m_bodiesBlobSource; // see BodiesAreBlob()
  bool m_commitGeometry = true;
  std::set<uint64_t> m_kernelFaulted; // see KernelFaulted()
  HandNames m_handNames;              // saved; see GetHandNames()
  partsource::Source m_partSource;    // saved; see PartSource()
  PartMass m_partMass;                // saved; see GetPartMass()
  bool m_reference = false;           // saved; see IsReference()
  // Mirrored()'s cache: the opposite hand and the Version it was built at.
  // Not copied (a copy builds its own) except by CopyWithGeometry with a
  // `shapeOf`, not saved.
  mutable std::mutex m_mirroredLock;
  mutable std::unique_ptr<Document> m_mirrored;
  mutable uint64_t m_mirroredAt = 0;
  // CutByAssembly()'s cache, by tool key, at m_cutCopiesAt's Version. Not
  // copied, not saved; the least recently used goes past kCutCopies.
  struct CutCopyEntry {
    std::unique_ptr<Document> doc;
    std::vector<double> removedMm3;
    std::string error;
    uint64_t lastUse = 0;
  };
  mutable std::mutex m_cutCopiesLock;
  mutable std::map<uint64_t, CutCopyEntry> m_cutCopies;
  mutable uint64_t m_cutCopiesAt = 0;
  mutable uint64_t m_cutCopiesClock = 0;

  // Regeneration cache (R3): one entry per feature EVALUATION, keyed on the
  // chain hash of everything up to and including that feature, so an entry
  // means "identical inputs all the way down" wherever it sits. It remembers
  // more than the current history: setting a value back, undo and redo find
  // the evaluations an earlier history made and execute nothing
  // (docs/architecture.md#the-document-model-and-regeneration). Bounded by
  // RegenCacheCap(), least recently used first, never an entry of the
  // current chain. Body snapshots are cheap (TopoDS_Shape is refcounted).
  struct RegenCacheEntry {
    std::vector<Body> bodiesAfter;
    // False for the placeholder entries baked geometry installs: the blob
    // carries only the TIP bodies, so intermediate entries know their hash
    // but not the body list at that point. Execution cannot resume from
    // one — Regenerate falls back to a full rebuild.
    bool bodiesValid = true;
    // The feature as its Execute left it (a Clone taken right after), which
    // a hit restores through Feature::CopyDerivedState: the live object may
    // last have executed in ANOTHER history. Null for a suppressed feature
    // (nothing executed) and for the bake's entries, which are usable only
    // while the live object still holds that evaluation
    // (Feature::DerivedFor).
    std::shared_ptr<const Feature> executed;
    uint64_t lastUse = 0; // m_regenClock of the last regeneration it served
    size_t depKey = 0;    // feature dependency key after this step
    std::vector<std::pair<uint64_t, size_t>> bodyKeys; // active body keys
  };
  std::unordered_map<size_t, RegenCacheEntry> m_cache;
  // The chain hashes of the current feature list, by index: what
  // CachedBodiesAfter reads. Entries beyond the rollback bar stay, so rolling
  // forward again is instant (their hashes re-verify then).
  std::vector<size_t> m_chain;

  // Selective evaluations keyed on each feature's declared inputs rather than
  // the linear chain hash, so unrelated upstream edits skip re-executing
  // independent datums, Curve3Ds, NewBody Pipes, and Copes.
  struct SelectiveCacheKey {
    uint64_t featureId = 0;
    size_t hash = 0;
    bool operator==(const SelectiveCacheKey&) const = default;
  };
  struct SelectiveCacheKeyHash {
    size_t operator()(const SelectiveCacheKey& k) const noexcept {
      return k.hash ^
             (static_cast<size_t>(k.featureId) * 0x9E3779B97F4A7C15ull);
    }
  };
  struct SelectiveCacheEntry {
    bool ok = true;
    bool modifiedBody = false; // CopeTarget: whether target body updated
    std::optional<Body> body;  // PipeNewBody / CopeTarget produced body data
    std::shared_ptr<const Feature> executed;
    uint64_t lastUse = 0;
  };
  std::unordered_map<SelectiveCacheKey, SelectiveCacheEntry,
                     SelectiveCacheKeyHash>
      m_selectiveCache;
  std::vector<SelectiveCacheKey> m_selectiveChain;
  bool RegenerateImpl(bool bumpVersionIfUnchanged);
  // The regeneration chain (RegenerateImpl): what it starts from, feature
  // i's link after `before` (its key text in `json`), and how many features
  // the rollback bars let regenerate.
  size_t ChainSeed() const;
  size_t ChainLink(size_t before, size_t i, std::string* json) const;
  size_t RegeneratedCount() const;

  uint64_t m_regenClock = 0;
  void EvictRegenCache();
  RegenStats m_lastStats;

  // Heavy features off the frame (see SetBuildsOffFrame).
  bool m_buildsOffFrame = BuildOffFrameScopeHeld();
  static bool BuildOffFrameScopeHeld();
  std::map<uint64_t, BuildState> m_unbuilt; // by feature id; Built omitted
  std::shared_ptr<heavy::Request> m_pending;
  uint64_t m_pendingSerial = 0;
  std::set<size_t> m_cancelledBuilds; // chain hashes (CancelBuild)
  uint64_t m_buildAsked = 0; // RequestBuild's feature, for one regeneration
  const std::unordered_set<size_t>* m_landing = nullptr; // LandingScope
  // A `rest` (SnapshotRest) owns what the part only points at: the
  // project's variables, read by its regeneration on a worker.
  std::shared_ptr<const SymbolTable> m_ownProjectSymbols;
  std::shared_ptr<const std::vector<Parameter>> m_ownProjectParameters;
  enum class CopyKind { Plain, ReuseGeometry, Unevaluated };
  Document(const Document& other, CopyKind kind);
};
