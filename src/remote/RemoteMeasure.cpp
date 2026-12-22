// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/RemoteMeasure.h"
#include "remote/AnswerReadBack.h"
#include "remote/ElementQuery.h"
#include "remote/InspectionContracts.h"
#include "remote/RemotePrint.h"
#include "remote/results/MeasureResults.h"

#include "cad/CADKernel.h"
#include "cad/CADMaterials.h"
#include "common/BuildInfo.h"
#include "core/Angles.h"
#include "core/AssemblySolve.h"
#include "core/Command.h"
#include "core/Configuration.h"
#include "core/DatumFrame.h"
#include "core/DirectEdit.h"
#include "core/Document.h"
#include "core/ElementHistory.h"
#include "core/ElementOrigin.h"
#include "core/FrameMath.h"
#include "core/Handedness.h"
#include "core/InputHash.h"
#include "core/MassProps.h"
#include "core/Measure.h"
#include "core/MeasureBlend.h"
#include "core/MeasureExtents.h"
#include "core/MeshCollide.h"
#include "core/MeshFit.h"
#include "core/MeshMeasure.h"
#include "core/Occurrence.h"
#include "core/PrintSettings.h"
#include "core/PrintedMass.h"
#include "core/Requirements.h" // OccurrenceChainText
#include "core/ThreadStandards.h"
#include "core/features/CurveFeature.h"
#include "core/features/DatumAxisFeature.h"
#include "core/features/DatumPlaneFeature.h"
#include "core/features/DerivedFeature.h"
#include "core/features/DraftFeature.h" // DefaultDraftAngleDeg
#include "core/features/FrameFeature.h"
#include "core/features/PatternFeature.h"
#include "core/features/PipeFeature.h"
#include "core/features/ShellFeature.h" // ThinnestWall
#include "core/io/Serialization.h"
#include "core/mesh/ReadRound.h"
#include "core/mesh/ReadThread.h"
#include "core/tube/CutList.h"
#include "core/tube/Rules.h"
#include "remote/RemoteHelpers.h"
#include "remote/RemoteInspectionInternal.h"
#include "remote/RemoteProject.h" // ResolveSlotIndex
#include "remote/RemoteScanCompare.h"
#include "render/ClipPlanes.h"
#include "ui/AppActionsInternal.h" // SlotAssembly
#include "ui/AppState.h"
#include "ui/PartSources.h"

#include "ui/AssemblyActions.h"
#include "ui/DerivedActions.h"
#include "ui/DisplayPose.h"
#include "ui/DocumentSlots.h"
#include "ui/DrawingActions.h" // ConfiguredPartDocument
#include "ui/JobActions.h"
#include "ui/PrintCheckActions.h"
#include "ui/PrintJobActions.h"
#include "ui/RendererSync.h"
#include "ui/TemplateActions.h"
#include "ui/ViewActions.h"
#include <BRepBndLib.hxx>
#include <Bnd_Box.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopTools_DataMapOfShapeInteger.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <gp_Quaternion.hxx>
#include <gp_Trsf.hxx>

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <set>
#include <sstream>
#include <string>
#include <string_view>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

using nlohmann::json;

namespace {
// The document a part named by a path is made of: its part in the placement's
// configuration, the opposite hand when the mirrors down the path are odd
// (docs/assemblies/README.md#mirrored-sub-assemblies). nullptr for a
// sub-assembly or a part that is not loaded.
const Document* PathPartDoc(ui::AppState& state, const assembly::PathHit& hit) {
  if (hit.occ == nullptr || hit.occ->refKind != OccurrenceRef::Part)
    return nullptr;
  const Document* part =
      ui::PartResolverFor(state)(hit.occ->partId, hit.occ->configurationId);
  return part != nullptr && hit.mirrored ? &part->Mirrored() : part;
}

// query_geometry's blend_measures for one edge (Measure.h: DihedralAngleAt,
// WidthAcrossEdgeAt, ConcaveRadiusAt): what a blend there is sized against.
// What a blend on an edge is sized against (query_geometry's
// blend_measures): the dihedral, and each face beside it.
// `probe` is the body's, shared by every edge of one query: it maps the
// body's topology once rather than once an edge.
void BlendMeasuresOf(const Body& body, Measure::BlendProbe& probe, int edge,
                     remote::GeometryMatch& out) {
  if (!out.dihedral_deg)
    if (const auto theta = probe.Dihedral(edge))
      out.dihedral_deg = glm::degrees(*theta);
  const auto faces = probe.Faces(edge);
  if (!faces)
    return;
  std::vector<remote::BlendFace>& rows = out.faces.emplace();
  for (const int f : *faces) {
    remote::BlendFace& row = rows.emplace_back();
    row.index = f;
    if (const std::string* n = body.elementMap.NameOf(f))
      row.element = *n;
    if (const auto w = probe.Width(edge, f)) {
      row.width_mm = w->width;
      row.width_ends_at = w->endsAt;
    }
    if (const auto rc = probe.ConcaveRadius(edge, f))
      row.concave_radius_mm = *rc;
  }
}
} // namespace

namespace remote {

// Declared in RemoteHelpers.h so every domain module can resolve a `part`
// the same way — see the note there on why a read must not activate a tab.
Document* ResolvePartParam(ui::AppState& state, const json& part) {
  ui::EnsureParts(state);
  uint64_t id = 0;
  // A numeric `part` is tried as a STABLE id first (what occurrences
  // reference); if no part carries that id it falls back to the slot INDEX from
  // list_parts, so passing the visible 0..N index no longer silently returns
  // another part.
  std::optional<int> indexFallback;
  if (part.is_number_unsigned() || part.is_number_integer()) {
    id = part.get<uint64_t>();
    // An id past int is no slot index: it must not wrap into one.
    if (id <= static_cast<uint64_t>(std::numeric_limits<int>::max()))
      indexFallback = static_cast<int>(id);
  } else if (part.is_string()) {
    const std::string s = part.get<std::string>();
    id = ui::PartIdByName(state, s);
    if (id == 0) { // allow a stable id / index passed as a string
      try {
        id = std::stoull(s);
        indexFallback = std::stoi(s);
      } catch (...) {
        id = 0;
      }
    }
  }
  Document* d = id != 0 ? ui::PartDocById(state, id) : nullptr;
  if (d == nullptr && indexFallback && *indexFallback >= 0 &&
      *indexFallback < static_cast<int>(state.parts.size())) {
    d = ui::PartDocById(state, state.parts[*indexFallback].id);
  }
  if (d == nullptr)
    throw std::runtime_error("no part with id or index " + part.dump() +
                             " — pass a part name, stable id or slot index "
                             "(see list_parts)");
  return d;
}

// Declared in RemoteHelpers.h — the read-only counterpart, shared by every
// module that answers a question ABOUT a part rather than changing one.
const Document& SubjectPart(ui::AppState& state, Document* active,
                            const RpcParams& p) {
  if (p.contains("part"))
    return *ResolvePartParam(state, p.at("part"));
  if (active == nullptr)
    throw std::runtime_error(
        "there is no active part on this tab, so name the one you mean: "
        "`part` takes a name, a stable id or a slot index");
  return *active;
}

json RevisionJson(uint64_t slotId, uint64_t instance, uint64_t version) {
  // A process nonce prevents a document ID from another server matching.
  static const std::string session = [] {
    std::random_device random;
    return std::to_string(random()) + "-" + std::to_string(random()) + "-" +
           std::to_string(
               std::chrono::steady_clock::now().time_since_epoch().count());
  }();
  return json{{"session", session},
              {"part_id", slotId},
              {"instance", instance},
              {"version", version}};
}

json PartRevision(const Document& part, uint64_t partId) {
  return RevisionJson(partId, part.InstanceId(), part.Revision());
}

namespace {

// For each edge of the body (ElementMap::edgeNames order), the names of the
// faces it bounds -- two for an ordinary edge, one for a seam. An unnamed
// face is left out.
std::vector<std::vector<std::string>> EdgeFaceNames(const Body& body) {
  const TopoDS_Shape& shape = body.shape.GetShape();
  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(shape, TopAbs_EDGE, edges);
  TopTools_IndexedDataMapOfShapeListOfShape parents;
  TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, parents);
  // face -> its index in explorer order, the element map's face order
  TopTools_DataMapOfShapeInteger faceIndex;
  int k = 0;
  for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next(), k++)
    if (!faceIndex.IsBound(ex.Current()))
      faceIndex.Bind(ex.Current(), k);
  std::vector<std::vector<std::string>> out(edges.Extent());
  for (int e = 1; e <= edges.Extent(); e++) {
    const int at = parents.FindIndex(edges(e));
    if (at == 0)
      continue;
    for (const TopoDS_Shape& f : parents(at)) {
      if (!faceIndex.IsBound(f))
        continue;
      const std::string* n = body.elementMap.NameOf(faceIndex.Find(f));
      if (n != nullptr && std::find(out[e - 1].begin(), out[e - 1].end(), *n) ==
                              out[e - 1].end())
        out[e - 1].push_back(*n);
    }
  }
  return out;
}

// What made an element, on its list_elements row (an ElementFace or an
// ElementEdge).
template <class Row> void OriginOf(const topo::ElementOrigin& o, Row& row) {
  row.made_by = o.madeBy;
  row.role = topo::ElementRoleName(o.role);
  if (o.entity != 0)
    row.entity = o.entity;
  if (!o.instances.empty()) {
    std::string inst;
    for (const std::string& i : o.instances)
      inst += (inst.empty() ? "" : "#") + i;
    row.instance = inst;
  }
  if (!o.derived.empty()) {
    std::vector<uint64_t> d;
    for (const topo::DerivedStep& s : o.derived)
      d.push_back(s.derivedId);
    row.derived = d;
  }
}

// A split piece's `piece` {of, bounded_by, ordinal}: the face or edge it is
// a piece of, the neighbours that tell it apart, and whether its name is (also)
// by position -- one a reorder of the pieces would move
// (docs/modeling/toponaming.md#split-pieces). For the piece and what later
// features modified it into (";M7" behind the qualifier), not for an edge
// of a piece face (";U2" behind it), which is that face's.
std::optional<ElementPiece> PieceRowOf(const std::string& name,
                                       const topo::ElementOrigin& o) {
  if (!o.piece.piece)
    return std::nullopt;
  const std::vector<std::string> steps = topo::NameSteps(name);
  const auto modification = [](const std::string& st) {
    if (st.size() < 2 || (st[0] != 'M' && st[0] != 'G'))
      return false;
    for (size_t k = 1; k < st.size() && st[k] != '#'; k++)
      if (!std::isdigit(static_cast<unsigned char>(st[k])))
        return false;
    return true;
  };
  size_t last = steps.size();
  while (last > 1 && modification(steps[last - 1]))
    last--;
  if (last == 0 || steps[last - 1].find_first_of("[.") == std::string::npos ||
      !(steps[last - 1][0] == 'M' || steps[last - 1][0] == 'G'))
    return std::nullopt;
  return ElementPiece{o.piece.of, o.piece.boundedBy, o.piece.ordinal};
}

} // namespace

// The part a design-intent edit (a tolerance, the print process) acts on:
// `part` when given — ANY part, not only the active one, so a generator or
// an assembly tab can record intent on the parts it placed — else the active
// part. Paired with CommandsFor, so the edit lands in THAT part's undo
// history.
Document& PartToEdit(ui::AppState& state, Document* active, const RpcParams& p,
                     const char* what) {
  if (p.contains("part"))
    return *ResolvePartParam(state, p.at("part"));
  if (active == nullptr)
    throw std::runtime_error(
        std::string(what) +
        ": no active part document — pass `part` (a name, stable id or "
        "slot index, see list_parts) to edit any part from this tab");
  return *active;
}

// The undo history `part` keeps: the active tab's, or the one its slot
// holds while stashed. An edit to a stashed part undoes when that part's
// tab is undone, like any edit made on it.
CommandStack& CommandsFor(ui::AppState& state, const Document& part) {
  if (state.document.get() == &part && state.commands)
    return *state.commands;
  for (ui::PartSlot& slot : state.parts)
    if (slot.doc.get() == &part) {
      if (!slot.commands)
        slot.commands = std::make_unique<CommandStack>();
      return *slot.commands;
    }
  throw std::runtime_error("that part has no undo history of its own (a "
                           "configuration's evaluated copy?) — switch to its "
                           "tab and edit it there");
}

// The active part document, required by the part-tab-only inspection RPCs.
Document& RequirePartDoc(Document* doc, const char* what) {
  if (doc == nullptr)
    throw std::runtime_error(
        std::string(what) +
        ": no active part document. On an assembly tab pass `part` or "
        "occurrence refs; on a JOB tab pass `part` — list_job_parts names "
        "the parts that job cuts, and a machining target is picked on one "
        "of them");
  return *doc;
}

// Round-8 retro: connected components of a part's bodies (largest first) —
// the compact core of contact_report's body scope, reused by
// check_geometry's automatic floating-bodies warning so the class is
// opt-OUT instead of opt-in.
std::vector<std::vector<std::string>>
BodyComponentNames(const std::vector<Body>& bodies, double touchTol,
                   double window) {
  struct Ent {
    const Body* body;
    std::vector<Body> single;
    glm::dvec3 min, max;
  };
  std::vector<Ent> ents;
  for (const Body& b : bodies) {
    Ent e{&b, {}, {}, {}};
    e.single.push_back(b);
    if (Measure::WorldBounds(e.single, glm::dmat4(1.0), e.min, e.max))
      ents.push_back(std::move(e));
  }
  std::vector<size_t> parent(ents.size());
  for (size_t i = 0; i < parent.size(); ++i)
    parent[i] = i;
  const std::function<size_t(size_t)> find = [&](size_t i) -> size_t {
    return parent[i] == i ? i : parent[i] = find(parent[i]);
  };
  for (size_t i = 0; i < ents.size(); ++i)
    for (size_t j = i + 1; j < ents.size(); ++j) {
      const glm::dvec3 gap = glm::max(
          glm::max(ents[i].min - ents[j].max, ents[j].min - ents[i].max),
          glm::dvec3(0.0));
      if (glm::length(gap) > window)
        continue;
      // The TRIANGLES decide it, not a boolean. This is a yes/no — are these
      // two bodies part of the same lump — and paying `ContactBetween` for it
      // means an OCC boolean plus BRepExtrema on every pair whose bounding
      // boxes overlap. A bicycle wheel's rim, spoked hub and tyre are
      // concentric, so all three pairs qualified, and `check_geometry` on one
      // wheel took 96 s of which 0.2 was the validity check it is named
      // after. The mesh answer is `distance` +/- `tolerance` (the sum of the
      // two deflections), so "not clearly apart" is the connective test, and
      // it errs toward CONNECTED — a false alarm about floating geometry is
      // worse than a missed one at a tenth of a millimetre, and
      // contact_report gives the exact gaps when they matter.
      bool joined = false;
      const Measure::Target ta{&ents[i].single, glm::dmat4(1.0), {}};
      const Measure::Target tb{&ents[j].single, glm::dmat4(1.0), {}};
      const collide::Gap mesh = Measure::MeshGap(ta, tb);
      if (mesh.known) {
        joined = mesh.distance <= touchTol + mesh.tolerance;
      } else {
        // No triangles to ask (a shape that will not tessellate): the exact
        // answer is the only one there is.
        const auto c = Measure::ContactBetween(ents[i].single, glm::dmat4(1.0),
                                               ents[j].single, glm::dmat4(1.0));
        joined = c && (c->volume > 1e-9 || c->distance <= touchTol);
      }
      if (joined)
        parent[find(i)] = find(j);
    }
  std::map<size_t, std::vector<std::string>> comps;
  for (size_t i = 0; i < ents.size(); ++i)
    comps[find(i)].push_back(ents[i].body->name);
  std::vector<std::vector<std::string>> out;
  for (auto& [root, names] : comps)
    out.push_back(std::move(names));
  std::sort(out.begin(), out.end(),
            [](const auto& a, const auto& b) { return a.size() > b.size(); });
  return out;
}

// describe: one row per `m ==` branch in HandleMeasureRpc below --
// extend together.
static constexpr MethodDoc MeasureMethods[] = {
    {"check_geometry",
     "Did the model build? {ok, valid, body_count, "
     "feature_errors, bodies:[...B-Rep checks, max_tolerance_mm, loose]}. "
     "A solid with an edge only "
     "one face uses (`free_edges`) is not valid: it is open, as "
     "check_print's shells item says. Each B-Rep body also reports "
     "`max_tolerance_mm` (mm) and `loose` (vertices or edges whose tolerance "
     "exceeds 1.5e-5 mm and reaches a face or edge it does not bound, "
     "`reach_mm` away; any fails `valid`). Passing `deep: true` runs "
     "BOPAlgo_ArgumentAnalyzer's self-interference check on a copy under a "
     "budget, adding `deep: {checked, reasons}` per body and on the answer "
     "(failures fail `valid`; over budget `checked: false` with reason). On a "
     "multi-body part it "
     "also warns about FLOATING bodies: `connected` and `body_components` "
     "are decided off the tessellations (the answer `interference "
     "mode=mesh` gives, within the sum of the two deflections), because it "
     "is a yes/no riding on a cheap check — contact_report on the same tab "
     "gives the exact gaps. Naming a `body` checks that one and skips the "
     "connectivity pass entirely.",
     "body?:int, deep?:bool", remote::NeedsPart | remote::ReadOnly,
     Returns<GeometryCheck>()},
    {"mass_properties",
     "An open body (a shell or face outside any solid, an open mesh) is "
     "REFUSED, named: it encloses no volume, so it has no mass or centre. "
     "Mass (`mass_g`), `volume_mm3`, `center_of_mass_mm`, bbox per body and "
     "`bbox_mm` {min, max, size} in mm of everything measured together "
     "(a body's `density` in kg/m^3, "
     "from "
     "materials). `total` (and each assembly occurrence row) says "
     "`center_of_mass_from`: `mass` when every density is known, the centre "
     "weighted by mass; `volume` when one is not (`mass_g` null), the "
     "VOLUME centroid, which is the centre of mass only if everything "
     "shares one density. A body's `inertia` is the VOLUME's second "
     "moment (mm^5, unit density), about its centre, world axes: do NOT "
     "divide it by the mass. `inertia_g_mm2` (each body, the part's "
     "`total`, each assembly occurrence and the assembly's `total`) is the "
     "MASS's, g mm^2, about that row's centre of mass, world axes, the "
     "total's every body or occurrence carried to the common centre "
     "(parallel axis); absent with `inertia_why` when a mass is unknown "
     "(docs/inspect/README.md#mass-properties). Each body row says "
     "`mass_source`: `material`, or `density_override` / `mass_override` "
     "with the `mass_override` it was given (set_mass_override; "
     "`density` is then the effective one, a mass_g's over the volume); "
     "a part's `total`, an assembly occurrence row and the assembly's "
     "`total` list the bodies so weighed in `overridden` "
     "(docs/inspect/README.md#mass-overrides). A body a part simulation's "
     "shells lay up weighs as laid up, as the BOM weighs it: `mass_source` "
     "`laid_up`, `laid_up` {simulation, solid_mass_g}, its centre and "
     "inertia the solid's scaled to that mass; `total.laid_up` (and an "
     "assembly occurrence's `laid_up`) names those bodies "
     "(docs/simulation/README.md#laid-up-mass). A part mass (set_part_mass) "
     "is shared among the part's bodies by volume: each such body says "
     "`mass_source` `part_mass`, and the part's `total.part_mass` says "
     "{mass_g | from_source + catalogue_mass_g, basis, note?} "
     "(docs/inspect/README.md#a-parts-mass). A declared mass's body row "
     "says its `basis` (measured, datasheet, estimate or unset), and every "
     "total whose mass is known has `by_source`: grams by `material`, "
     "`laid_up` and each basis of what was declared, summing to the total "
     "(`total.printed.by_source` adds `printed`) "
     "(docs/inspect/README.md#where-a-number-came-from). The bbox here is "
     "MEASURED off "
     "the surfaces, the same "
     "box "
     "get_state and the digest report. "
     "`part` reads another part without switching to it, and `part` naming "
     "an ASSEMBLY (its name or slot id) weighs that assembly as its tab "
     "would, from any tab; from an assembly tab with no `part`, aggregates "
     "every visible occurrence in world space. "
     "A PRINTED part's bodies also carry `printed`: the estimate of what the "
     "slicer's walls, shells and infill weigh (`mass_g`, `volume_mm3` the "
     "solid-equivalent, `shell_mm3` and `core_mm3`, centre and inertia, the "
     "`settings` it used and the `method`), or {why} naming what is "
     "unstated (set_print_settings walls, top_layers, bottom_layers, "
     "infill_pct, and the profile's layer_height_mm and line_width_mm); "
     "`total.printed` sums them. From an assembly, each occurrence says "
     "`mass_from` (printed when its part is printed, with its `printed` "
     "{mass_g, center_of_mass_mm} or {why}; solid otherwise), and, when one "
     "is printed, `total.printed` weighs the assembly as built: {mass_g, "
     "center_of_mass_mm, inertia_g_mm2 (about that centre, world axes), "
     "printed[], solid[] (the occurrences weighed each way)} or {why}. A "
     "closed mesh body is weighed off its triangles; an open one is "
     "refused, naming its loops (docs/inspect/README.md#mesh-bodies). "
     "A part's body row carries `volume_uncertainty_mm3` and "
     "`area_uncertainty_mm2`, how far each figure can be off, where that is "
     "not zero (a face the fixed Gauss rule can get wrong was checked by a "
     "second estimate); past 1e-9 of the figure, `warnings` names the body "
     "and the faces whose estimate did not settle "
     "(docs/inspect/README.md#the-face-by-face-integrator). "
     "Beside each world box, `obox_mm` is a box along the body's OWN axes "
     "(each body row's, and the top level's for everything together, the "
     "assembly's too): {size (mm, largest first), axes (three unit vectors "
     "in that order), center (mm, world), axes_from, note?}. The axes are "
     "the principal axes of the volume's inertia, so a body lying at 30 deg "
     "reads its own length; the sizes are measured along them exactly (a "
     "B-Rep's tight box in that frame, a mesh's vertices), though the box "
     "need not be the smallest one. Two principal moments within 1% of "
     "each other (a square or round section) leave the axes across the "
     "third to the smallest rectangle round the body seen along it "
     "(axes_from inertia_and_outline); all three (a cube, a sphere) take "
     "the world axis, Z then Y then X, giving the smallest box and that "
     "rectangle (world_and_outline); each says so in `note` "
     "(docs/inspect/README.md#the-oriented-box). "
     "An assembly's mass items (add_mass_item) are in its total, its "
     "by_source under their basis, and listed in `items` [{id, name, "
     "path?, mass_g, basis, note?, place, center_of_mass_mm?, factor? (a "
     "spread item's), hidden?, why? (unresolved: the total's mass is then "
     "unknown and `total.unknown` names it)}]; items: false weighs the "
     "modelled design alone (docs/assemblies/README.md#mass-items). An "
     "assembly with mass groups (set_mass_groups) also answers `groups` "
     "and `ungrouped`, which sum to the total; `occurrences` and `excluding` "
     "(lists of occurrence ids or id chains) weigh a `selection` "
     "{name, mass_g, center_of_mass_mm, inertia_g_mm2, by_source, "
     "bought_g, made_g, unsourced_g (the leaves by part source; an item is "
     "none), leaves, items, unknown?}: the leaves "
     "under any of `occurrences` (all when absent) but none of `excluding`, "
     "with the mass items riding on them "
     "(docs/assemblies/README.md#mass-groups).",
     "part?:string|int, body?:int, items?:bool, occurrences?:any[], "
     "excluding?:any[]",
     remote::ReadOnly, Returns<MassProperties>()},
    // This row said "point/distance/angle/radius" for a year and the handler
    // implemented distance. `describe` is what an agent trusts INSTEAD of
    // guessing, so a row that promises a branch nobody wrote is the
    // "refuse, don't substitute" rule inverted — we refuse the call and
    // advertise the capability. It now names exactly what runs.
    {"read_round",
     "Read a round off a scan at an edge "
     "(docs/modeling/README.md#reading-a-round-off-a-scan): at `point_mm` "
     "on or near an edge of the mesh bodies feature `feature_id` made, a "
     "section square to the edge (from the two faces' normals), the faces "
     "in it as lines, and which of three readings the points between them "
     "carry -- a round tangent to both, a chamfer, or sharp -- judged "
     "against each other in the scan's own noise (AIC). Returns {verdict: "
     "round | chamfer | sharp, radius_mm and sigma_mm (a round's: held "
     "tangent to both faces, so the sigma carries where it touches them), "
     "chamfer_mm [two distances from where the faces meet, along each], "
     "angle_deg (between the faces, inside), also_fits (the readings the "
     "scan does not tell from the verdict), worse {round, chamfer, sharp} "
     "(each reading's AIC above the best), noise_mm, window_mm, points, "
     "edge_dir, corner_mm}. Read-only. Refused, naming why: no mesh at "
     "the point (`no scan`), one face there (`no edge`).",
     "feature_id:int>=1, point_mm:number[3]", remote::NeedsPart,
     Returns<RoundReadingRow>()},
    {"read_thread",
     "Read a thread off a scan "
     "(docs/modeling/README.md#reading-a-thread-off-a-scan): at "
     "`point_mm` on a threaded surface of the mesh bodies feature "
     "`feature_id` made, the cylinder it is about (its axis from the "
     "triangles' normals), radius against axial position in twelve "
     "sectors, the pitch the autocorrelation of most windows of four turns "
     "agrees on, the hand from the shift between neighbouring sectors, "
     "and the diameters from the profile folded over every turn. Returns "
     "{pitch_mm, pitch_sigma_mm, major_diameter_mm, minor_diameter_mm, "
     "flank_deg (from the radial plane: 30 metric, 15 trapezoidal), hand: "
     "right | left, internal (a tapped hole's), windows_agree, windows, "
     "phase_share (the sectors' shift over pitch / sectors: +-1 for a "
     "single start read cleanly), nearest (the nearest ISO metric, unified "
     "or trapezoidal size, ' LH' for a left hand), nearest_major_mm, "
     "nearest_pitch_mm, axis_point_mm, axis_dir, length_mm}. Read-only. "
     "Refused, naming why: no mesh at the point, or no thread there (a "
     "plain bore's radius repeats no more than noise does).",
     "feature_id:int>=1, point_mm:number[3]", remote::NeedsPart,
     Returns<ThreadReadingRow>()},
    {"fit_primitive",
     "Fit a plane, cylinder, cone, sphere or torus to a body's triangles from "
     "a "
     "point on it (docs/modeling/README.md#fitting-a-primitive-to-a-mesh): "
     "a region is grown from the triangle nearest `point_mm` on the bodies "
     "feature `feature_id` made -- a scan's mesh body or a B-Rep's "
     "tessellation -- under a robust (RANSAC) fit, every corner within "
     "`tolerance_mm` of the surface (default: what the scan's own noise "
     "sets, three times the median stand-off of a vertex from its "
     "neighbour's plane) and its normal within the scan's own normal band, "
     "its rim peeled where it leans off the fit, then the points past "
     "`clip_sigma` sigma of the residuals left out and the fit made again "
     "(clip_sigma 1 | 2 | 3 | \"all\", default 3; anything else refused). "
     "`kind`: plane | cylinder | cone | sphere | torus | auto "
     "(default auto: each is grown and the one covering the most area "
     "wins, a simpler kind -- in that order -- when it covers 95% as much; "
     "`tried` lists them). "
     "Any other kind is refused, naming these. Hints, all optional "
     "(docs/modeling/README.md#hints): `side` inside | outside (a curved "
     "kind: a bore or a boss; a torus: a concave round or a ring), "
     "`radius_mm` [min, max] (a cylinder or "
     "sphere), `axis` [x, y, z] with `axis_tolerance_deg` (a plane's "
     "normal, a cylinder's, cone's or torus's axis, either sense), `within` "
     "{min_mm, max_mm} (a box the region stays in, holding the point); "
     "with any, the triangles within a fiftieth of the body's diagonal of "
     "the point are tried as seeds, nearest first (`seeds_tried`), a "
     "hypothesis outside a hint is not drawn, and a fit that ends outside "
     "one is refused naming it; under auto only the kinds every hint "
     "applies to are tried, and a hint the given kind cannot take is "
     "refused. Changes nothing: returns "
     "the fit -- plane {origin_mm, normal (the way the triangles face), "
     "extent_mm [long, short] along its principal directions}, "
     "cylinder {origin_mm on the axis, axis (largest component positive), "
     "radius_mm, length_mm, arc_deg}, cone {apex_mm, axis (apex into the "
     "cone), half_angle_deg}, sphere {centre_mm, radius_mm, arc_deg (the "
     "cap the points span)}, torus {centre_mm, axis (largest component "
     "positive), major_radius_mm (its core circle's), minor_radius_mm (the "
     "tube's), concave (the triangles face the core circle: a round at a "
     "boss's foot, not a ring)}, a cylinder's and sphere's diameter_min_mm and "
     "diameter_max_mm (the size moved to the lowest and highest residual "
     "of the used points) -- with rms_mm and max_mm over every vertex of "
     "the region, sigma_mm (RMS), form_mm (peak to peak) and used (count) "
     "over the points the clip kept, clip_sigma, `warnings` (a cylinder or "
     "sphere under 60 deg of arc: its radius is the least certain), "
     "the region's triangles and "
     "area_mm2, the body, and seed_distance_mm (how far the point was off "
     "the triangles; refused past a fiftieth of the body's diagonal). A "
     "curved kind on a flat region is refused (its radius would be the "
     "noise's). A plane or cylinder region that is two surfaces (a step, a "
     "lip: its rms past the scan's noise, split in two that stand apart, "
     "and no quadric or evenly varying radius explaining it as well) is "
     "refused naming both (\"two cylinders here: R4.68 mm and R5.18 mm, "
     "stepping at 12.4 mm along the axis ...; click one, or give "
     "radius_mm\"), unless side, radius_mm or axis meets one alone, which "
     "is then fitted; auto takes no other kind over them. A plane along "
     "the crown of a round (its normals turning past 10 deg, or under 15% "
     "of its bounding rectangle while bowing past the noise) is refused "
     "naming the round that fits there (a cylinder, sphere or torus) "
     "(docs/modeling/README.md#two-surfaces). The datum that keeps the fit is "
     "add_feature DatumPlane "
     "(plane) or DatumAxis (cylinder, cone, torus) with kind from_fit and the "
     "same feature_id, point_mm and kind, and the clip_sigma and hints to "
     "refit with.",
     "feature_id:int>=1, point_mm:number[3], kind?:string, "
     "tolerance_mm?:number>0, clip_sigma?:int|string, side?:string, "
     "radius_mm?:number[2], axis?:number[3], axis_tolerance_deg?:number>0, "
     "within?:object, part?:string|int",
     remote::NeedsPart, Returns<FitPrimitiveRow>()},
    {"measure",
     "Geometry queries over stable element names. Each of {a} and {b} names "
     "one thing: {feature_id, element} for a face or edge, {feature_id} alone "
     "for a whole BODY, or {occurrence: id|name|\"Unit/Part\"} for a whole "
     "placed part — and each carries its own {part} or {occurrence}, so a "
     "measurement can span two parts or two occurrences. {a}: that thing's "
     "own measure (a face's `area_mm2` / an edge's `length_mm` + shape kind + "
     "radius/diameter; a body reports `volume_mm3`, `surface_area_mm2` and "
     "bounding size). {a,b}: distance, closest points and a SIGNED delta, "
     "plus `overlap_volume_mm3`/clash for two "
     "whole shapes. distance_kind: minimum (default) | maximum (clearance) | "
     "centres. kind:'angle' or 'both' adds the angle, taken between the "
     "outward normals when both are planar faces (adjacent box faces read 90, "
     "opposite ones 180) and unsigned in 0-90 when either direction's sign is "
     "arbitrary, as a line edge's is; `basis` says which. "
     "mode: exact (default) or mesh — a minimum distance off the "
     "TRIANGLES, +/- the `tolerance_mm` it reports (the two meshes' "
     "deflections summed, since each can err its own way), for when an "
     "exact "
     "one is pathological (two lofted propellers 151 mm apart take 55 s, "
     "because every face pair is equally far and nothing prunes). "
     "With mode mesh, within_mm (mm, >= 0) asks only WHETHER the two may "
     "come within it: `within` and `tolerance_mm`, no `distance` -- the walk "
     "stops at the first triangle pair within within_mm + tolerance_mm and "
     "prunes everything further, so a \"may these touch?\" costs a fraction "
     "of the minimum; `within` false proves the surfaces further apart. "
     "A side may be {feature_id, point_mm: [x,y,z]}: a point snapped onto "
     "that body's surface (`snapped_a`/`snapped_b` give the point, "
     "`moved_mm`, and `inside` with `signed_mm`: negative when the point "
     "was inside the solid (a mesh body's by its winding number), so a "
     "buried point is a depth and never reads as clear). A MESH body "
     "(docs/inspect/README.md#mesh-bodies) on its "
     "own gives kind 'mesh': triangles, components, closed, area, size, "
     "boundary loops, and volume_mm3 only when it closes (open: null and "
     "`volume_refused` naming the loops); to anything else, the minimum "
     "distance off its triangles, exact to the mesh, `tolerance_mm` being "
     "a B-Rep side's tessellation only.",
     "a:object, b?:object, kind?:'distance'|'angle'|'both', "
     "distance_kind?:string, mode?:'exact'|'mesh', within_mm?:number, "
     "part?:string|int",
     remote::ReadOnly, remote::Returns<MeasureAnswer>()},
    {"frame",
     "The frame of a thing — origin, unit x/y/z, and a column-major 4x4 "
     "`matrix` — in PART space on a part tab, or in WORLD space with "
     "{occurrence}. {frame: <Frame id|name|{instance, name}>} = a named "
     "datum frame (v86) or one a Template instance publishes, "
     "or a DatumPlane (origin, X, normal as Z) or DatumAxis (origin, "
     "direction as Z, X the world's X laid square to it); "
     "{feature_id, element} = a planar face (centroid + outward normal + "
     "in-plane x), a cylindrical/conical/spherical face or a circular edge "
     "(centre + axis); {occurrence: id|name|path} alone = that occurrence's "
     "placement, and with frame / feature_id+element = that anchor placed "
     "in the world. Nothing = the part origin. This is exactly the frame a "
     "mate connector with the same spec uses, so a script positions "
     "against it and never transcribes a coordinate. {occurrence, displayed: "
     "true} answers where the display pose shown (set_display_pose) draws it "
     "instead of where the document has it: a top-level occurrence, or a "
     "part at any depth; refused when no pose is shown.",
     "part?:string|int, frame?:string|int|object, feature_id?:int>=0, "
     "element?:string, occurrence?:string|int, displayed?:bool",
     remote::ReadOnly, remote::Returns<FrameAnswer>()},
    {"geometry_snapshot",
     "Immutable, bounded edge measurements in part coordinates. Requires a "
     "stable part_id and body index; never switches tabs. fields defaults to "
     "center,radius (`radius` and `length_mm` in mm, `center`/`midpoint` "
     "positions in mm); circular filters circles and arcs. max_elements bounds "
     "the edges scanned, before analysis. Revision is process/document scoped.",
     "part_id, body, circular, fields, max_elements", remote::ReadOnly,
     remote::Returns<GeometrySnapshot>()},
    {"validate_snapshot",
     "Check a geometry snapshot revision. Stale snapshots raise a structured "
     "error; this does not refresh or silently resolve old measurements.",
     "revision", remote::ReadOnly, remote::Returns<SnapshotValid>()},
    {"list_elements",
     "Stable face/edge names per body (the toponaming handles "
     "measure/fillet/mates use), with a face's `area_mm2`, an edge's "
     "`length_mm` and a `radius` in mm. Bounded by max_faces (default 4000, "
     "the "
     "faces it would DESCRIBE — each is an OCC surface analysis): pass "
     "body: <index> for one body of a many-bodied part. `unnamed_faces` says "
     "how many faces the body has that the element map never named: they are "
     "not in this list and CANNOT be picked, threaded, filleted or fitted, "
     "so a zero there is what makes the rest of the list a complete answer "
     "rather than merely a long one. Edges are named only when something "
     "needs them (a plain box has six named faces and no named edges), so "
     "there is no such count for them. "
     "Every face and edge says what MADE it (`made_by`, a feature id) and "
     "its `role`: start_cap | end_cap (a cut's floor) | side (swept from "
     "sketch `entity`) | generated (a fillet's or chamfer's face, or one a "
     "boolean made along a seam) | bore | bottom | "
     "counterbore | counterbore_floor | countersink | point | roof (a "
     "Hole's; point is a blind floor's drill point, roof a printed "
     "teardrop's flanks and flat) | outside | "
     "inner_side | outer_side | shield (a generated bearing's; its bore is "
     "`bore`) | ring_side (a generated retaining ring's; its inside and "
     "outside are `bore` and `outside`) | groove_floor | groove_flank (a "
     "RetainingRingGroove's) | sphere | swivel_side | thread | shank_end "
     "(a spherical plain bearing's or rod end's pieces: the ball or its "
     "seat, side_a|b, the shank's thread and end face) | "
     "hook_root_fillet | hook_catch | hook_land | "
     "hook_ramp | hook_tip | hook_flank (a SnapHook's) | positional "
     "(a feature that names by index: shell, loft, sweep, import...) | "
     "boundary (named from its edges; no role) | pole | seam; plus "
     "`instance` for a pattern copy and `derived` for one come in through "
     "Derived features. A piece of a face or edge an operation split carries "
     "`piece` {of (the name it is a piece of), bounded_by (the neighbours "
     "that tell it apart, which its name holds as `[a|b]`), ordinal}: "
     "ordinal true means the name is by POSITION (nothing else told the "
     "pieces apart) and will not survive a reorder of them. Filter by them: "
     "`made_by` (feature id or name; a "
     "Template instance stands for every feature it expanded into, and "
     "one of those ids is accepted on its own), "
     "`role` (also `floor` = end_cap, `walls` = side), `entity`, and `via` "
     "(a Derived feature: then `made_by` names a feature of ITS source "
     "part) -- the faces a feature made in a role, instead of a filter by "
     "normal and position. A filter that matches nothing says why. "
     "{part, configuration: name|id} lists the part as it is in that "
     "configuration -- what a placement or a job part in it is made of. Each "
     "edge lists the `faces` it joins, by name: the edges where a top "
     "meets its walls are the ones whose faces include one of each. An edge "
     "is `smooth` when there is nothing to blend there: its two faces meet "
     "tangentially (G1), or it is a seam. A planar face carries "
     "`inside_point`, a point ON it as far inside as a sampling finds (the "
     "centroid of an annulus or an L lies off the face), and `inset_mm`, "
     "that point's distance in mm to the face's boundary: a sketch on the "
     "face centred there with a radius under it stays on the face. "
     "walls: true adds each body's `thinnest_wall_mm`: from a point well "
     "inside each face, along its inward normal, to where the line leaves "
     "the solid, the least over its faces -- what the Shell tool's default "
     "wall is a tenth of (docs/modeling/README.md#refused-on-the-bodies), "
     "and `draft_angle_deg` {xy, xz, yz}: the Draft tool's default angle "
     "about each world plane, 2 or less so the farthest drafted face moves "
     "at most a tenth of that wall (docs/modeling/README.md#draft-default). "
     "A mesh body lists its one element (kind 'mesh') with its triangles, "
     "components, closed, boundary loops, median edge and area.",
     "part?:string|int, configuration?:string|int, body?:int, entity?:int>=0, "
     "made_by?:string|int, role?:string, via?:string|int, max_faces?:int>=0, "
     "walls?:bool",
     remote::ReadOnly, Returns<ElementList>()},
    {"curve_points",
     "The polyline a Curve3D actually BUILT, sampled to `deflection_mm` "
     "(default 0.1) with the arc length of each point from the start. A bent "
     "path's `points` are the CORNERS and the metal turns SHORT of them — "
     "with a 152 mm former on a right angle, 63 mm short — so anything asking "
     "where a member really runs has to reconstruct the arcs, and a caller "
     "that reconstructs them owns a second copy of the geometry that can "
     "drift from this one. `curve` names the Curve3D; omit it on a part with "
     "exactly one and it is taken.",
     "curve?:int, deflection_mm?:number, part?:int|string",
     Deferrable | ReadOnly, Returns<CurvePoints>()},
    {"tube_schedule",
     "The cut list and the bend schedule for every tube MEMBER of the part. "
     "It walks the BODIES: a member is a length of tube that EXISTS, so a "
     "curve whose tube was consumed is not one, and a member a pattern or a "
     "mirror made is (half a symmetric frame used to go unordered). Identical "
     "members collapse into one row carrying `quantity` and the `bodies` it "
     "stands for. `cut_length_mm` is the METAL, measured along the member's "
     "own path, so a coped end comes off it and `coped_off_mm` says how much; "
     "`path_length_mm` is the node-to-node centreline it was swept along, "
     "which is 8-9 mm longer per coped end and not what a saw is set to. Per "
     "bend: the angle, the former's radius, the free straight before it and "
     "the ROLL — how far the tube turns about its own axis between one bend "
     "and the next, and `radius_over_diameter`, the former's radius over "
     "the tube's diameter (a ratio, unitless). A bend is `tight` against "
     "the MATERIAL and the WALL when "
     "the part declares its stock (set_tube_rules, and check_tube is the full "
     "answer); without that it falls back to a bare R < 1.5 x D and says so "
     "in `tight_rule`. `curve` narrows it to one path. The sheet side's "
     "answer to the same question is list_bends.",
     "curve?:int, part?:int|string", Deferrable | ReadOnly,
     Returns<TubeSchedule>()},
    {"min_radius",
     "The sharpest convex turn of a part's surface "
     "(docs/inspect/README.md#edge-radius) {part?, bodies?: names or "
     "creating-feature ids, facing?: [x, y, z] | away_from?: {origin_mm, "
     "direction?}, within_deg?}: what a rule "
     "like \"forward-facing edges rounded to 3 mm\" asks. A rounded edge is "
     "a face (a fillet's cylinder, a torus, a spline) read by its least "
     "principal radius on a 9 x 9 grid inside it; a convex edge whose two "
     "faces are not within 1 degree of tangent is sharp and reads 0; "
     "concave curvature (a hole, an inside fillet) is not an edge and is "
     "not counted. With `facing` (unitless) and `within_deg` (both or "
     "neither), only a sample whose outward normal -- an edge's two faces' "
     "mean -- is within within_deg of facing counts. `away_from` instead "
     "of facing: within within_deg of the way from that point (or, square "
     "to it, from the axis through it along `direction`) to the sample -- "
     "the outside of a panel that wraps round, one way at each place. "
     "Answers {radius_mm, "
     "sharp, at_mm, normal, body, face_index? | edge_index?, element? "
     "{feature_id, element}, faces, edges}; nothing convex facing that way "
     "answers {none: true, why} and no radius. Reference bodies are left "
     "out. The requirement kind `min_radius` bounds radius_mm. "
     "`covered_in` (an assembly, by name or id) leaves out what the "
     "fasteners it seats on the part cover -- a hole's sharp rim under a "
     "screw head, a nut or a washer, in every placement of the part -- and "
     "adds {fasteners (the assembly's), covered_edges}; a part alone "
     "cannot know what covers its rims "
     "(docs/inspect/README.md#covered-by-fasteners).",
     "part?:string|int, bodies?:any[], facing?:number[3], "
     "away_from?:object, within_deg?:number>0, covered_in?:string|int",
     remote::ReadOnly, Returns<MinRadiusRow>()},
    {"query_geometry",
     "Declarative element query with a built-in assertion: filter faces/"
     "edges by geometry_type, normal/axis (+angle_tol_deg), radius "
     "(+radius_tol), area/length bounds, near_point (+max_distance: the "
     "centroid / midpoint within it), on_point [x,y,z] mm (+max_distance, "
     "default 1e-3 mm: the element ITSELF passes within it — a full circle "
     "by any point on it; not with near_point); "
     "made_by (a feature id or name), role, entity and via filter by what "
     "MADE the element, as list_elements does (an element with no stable "
     "name passes none of them); circular true keeps an edge that is a "
     "circle or an arc; between [a, b] keeps an edge joining a face of side "
     "a to a face of side b, each side a face name, a list of them or a "
     "face query (its own expected_count checked). "
     "expected_count makes the result carry ok true/false. Covers UNNAMED "
     "elements too; matches carry stable names where they exist. The same "
     "object, without part, element_type, max_results and blend_measures, "
     "is what a Fillet's or Chamfer's edges, a Shell's open_faces and a "
     "Draft's faces take in place of their list "
     "(docs/modeling/README.md#selecting-by-query). Every "
     "measure here is MILLIMETRES — radius, radius_tol, max_distance, "
     "min_length, max_length — with areas in mm2 (min_area, max_area) and "
     "angle_tol_deg in degrees, as its name says. Matched edges carry "
     "dihedral_deg (the solid's interior angle there, over 180 at a concave "
     "edge) and tolerance_mm (mm); matched curved faces carry "
     "min_curvature_radius_mm (mm) and min_curvature_radius_signed_mm (mm; "
     "positive where the face bulges out of the solid, negative where it is "
     "hollowed into it). blend_measures true adds to each matched "
     "edge what a blend on it is sized against "
     "(docs/modeling/README.md#the-size-that-fits): faces[] "
     "{index, element?, width_mm? (how far the face runs from the edge "
     "before its boundary, on a plane or a ruling), width_ends_at? (the "
     "edge index it ends at), concave_radius_mm? (its least radius of "
     "curvature toward a round)}.",
     "angle_tol_deg?:number, axis?:number[3], between?:any[2], "
     "blend_measures?:bool, body?:int, circular?:bool, "
     "element_type?:string, entity?:int, expected_count?:int, "
     "geometry_type?:string, made_by?:int|string, max_area?:number, "
     "max_distance?:number, max_length?:number, max_results?:int, "
     "min_area?:number, min_length?:number, near_point?:number[3], "
     "normal?:number[3], on_point?:number[3], part?:int|string, "
     "radius?:number, radius_tol?:number, role?:string, via?:int|string",
     remote::ReadOnly, remote::Returns<GeometryQueryAnswer>()},
    {"compare_geometry",
     "Boolean-diff similarity: {golden_path} (STEP/BREP reference) vs the "
     "active doc, or {a, b} bodies/occurrences. `metrics`: \"all\" (the "
     "default) or \"volume\" — the overlap metrics cost THREE OCC booleans, "
     "which on a part carrying toroidal fillets is seconds (13.2 s for one "
     "filleted brace against 0.03 s for a tube with none), so a caller "
     "reading volume_ratio should ask for \"volume\" and get size, "
     "placement and the face/edge census in milliseconds. In that mode "
     "iou/dice/precision/recall and the diff volumes are ABSENT rather than "
     "zero, and the receipt claims the volume rather than the shape. "
     "Returns iou/dice/precision/"
     "recall, volume_ratio, center_offset, bbox_iou, topology counts and "
     "plain-language verdicts; {missing_path}/{extra_path} export the diff "
     "solids as BREP. materialize:true DRAWS them on the part instead — "
     "missing red, extra green — so one screenshot shows WHERE it differs "
     "(part tab only; clear_geometry_delta turns it off). "
     "{align: true} puts the candidate's centre of mass on the reference's "
     "first, so the answer is about the SHAPE and not about where it sits: "
     "a re-drawn tube whose volume matched to four figures scored iou 0.333 "
     "because the reference was 900 mm away. Off by default — a golden taken "
     "AT a position is a real thing to check — and `center_offset` still "
     "says how far it moved. A volume or area known only to worse than "
     "1e-9 of itself is named in `warnings`, with the faces whose "
     "estimate did not settle "
     "(docs/inspect/README.md#the-face-by-face-integrator).",
     "a?:int|string, align?:bool, b?:int|string, extra_path?:string, "
     "golden_path?:string, materialize?:bool, metrics?:string, "
     "missing_path?:string",
     remote::ReadOnly, remote::Returns<CompareGeometryAnswer>()},
    {"clear_geometry_delta",
     "Remove the compare_geometry materialize overlay, leaving the plain "
     "model. Harmless when there is none.",
     "", remote::NoFlags, remote::Returns<GeometryDeltaCleared>()},
    {"compare_scan",
     "How far a body is from a scan "
     "(docs/inspect/README.md#how-far-a-body-is-from-a-scan); changes "
     "nothing. `scan` is the feature_id of an Import read as a mesh body, "
     "`body` that of any other body (a B-Rep is tessellated on a copy at a "
     "quarter of the tolerance). Every scan vertex is measured to the "
     "nearest surface of the body whose normal is within 72 deg of the "
     "scan's there -- so a thin wall reads its own side -- signed by the "
     "body's angle-weighted pseudonormal: POSITIVE where the scan stands "
     "outside the body (the object has material the model lacks), negative "
     "inside. The body's surface, sampled by area, is measured back to the "
     "scan facing the same way: `no_scan` is the share of its area no scan "
     "lies under, which nothing checked (the receipt says so). "
     "`tolerance_mm` (default the scan's own noise, three times the median "
     "stand-off of a vertex from its neighbour's plane; never under the "
     "body's facets, `floor_mm`; `tolerance_from` asked | scan_noise | "
     "chord). Returns {scan, body, tolerance_mm, tolerance_from, noise_mm, "
     "floor_mm, within (the share of the scan's area inside the tolerance), "
     "mean_mm, rms_mm, p95_mm (of |distance|), min_mm, max_mm, no_scan, "
     "unmatched (the scan's area with no body within reach_mm), opposed "
     "(measured to a surface facing away, there being none its way), "
     "hotspot_count, feature_count, hotspots (worst |depth| first, at most "
     "50): the vertices past the tolerance grouped by distance (three point "
     "spacings, one sign), each {at_mm, depth_mm (the signed peak), "
     "area_mm2, kind: feature | texture (under 4 mm2 or under twice the "
     "tolerance deep), vertices, box_mm, body_index, face?, element?}, "
     "receipt}. Runs as a `deviation` job (background_jobs, "
     "cancel_background_job {kind: deviation}) and answers when it lands; "
     "cancelled, it is refused saying so. `box_mm` {min: [x, y, z], max: "
     "[x, y, z]} (world mm) asks about a region only "
     "(docs/inspect/README.md#a-region-of-the-scan): just the scan "
     "vertices inside it are measured, totalled and grouped into hotspots, "
     "and just the body's surface inside it is measured back for `no_scan`; "
     "the reply echoes `box_mm` and gives `box_share`, the share of the "
     "scan's area inside it, and the receipt's claims name the box. A box "
     "not finite, not min < max on every axis, or holding no vertex of the "
     "scan is refused before the job starts.",
     "scan:int, body:int, tolerance_mm?:number>0, box_mm?:object",
     remote::NeedsPart | remote::ReadOnly, Returns<ScanComparison>()},
    {"set_scan_deviation",
     "Show compare_scan's answer as a map on the scan "
     "(docs/inspect/README.md#the-map): its vertices coloured by their "
     "signed distance on a diverging map centred on zero (blue inside the "
     "body, red outside, grey where no body is within reach) in place of "
     "its own render, with the results legend (range +- twice the "
     "tolerance or the 99th percentile, the tolerance drawn across the "
     "bar). The same {scan, body, tolerance_mm?, box_mm?} and the same "
     "reply, with shown: true, on the same `deviation` job (over a box_mm, "
     "the scan outside it is grey: not measured). {clear: true} removes it "
     "and answers {cleared} (whether one was shown). Display only: never "
     "saved; any edit of the part or a tab switch drops it.",
     "scan?:int, body?:int, tolerance_mm?:number>0, box_mm?:object, "
     "clear?:bool",
     remote::NeedsPart, Returns<ScanDeviationShown>()},
    {"section",
     "Cross-section area (`area_mm2`) where a plane cuts the bodies; on an "
     "assembly tab, "
     "every visible occurrence in place. `offset` is MILLIMETRES along the "
     "plane's normal; omit it to cut through the "
     "middle of what is shown (the chosen offset comes back). "
     "{regions: true} also returns each connected ISLAND the cut crosses "
     "({area_mm2, centroid}, biggest first) and `region_count`. The total "
     "cannot "
     "tell you whether the material is where you think it is: a barrel whose "
     "bolt bosses hang off its deck flange sections at 3293.8 where the sound "
     "one sections at 2586.9, and the difference is a boss standing as its "
     "own island. Islands are not a verdict — a fork has two tines — they are "
     "a question you can ask cheaply. {loops: true} adds each island's "
     "OUTLINE — its wires, the outer one flagged, as segments of kind "
     "line | arc (centre and radius) | other with their endpoints. An area "
     "and a centroid say a brace is 34,466 mm2 somewhere near the middle; "
     "recovering the SHAPE of a part you did not draw — the whole job when "
     "porting one in — needs the boundary, and without it a brace was "
     "measured in screenshots and then redrawn to a rule. "
     "{enclosed: true} adds `enclosed_area_mm2`: the area the cut RINGS "
     "rather than crosses, with the bodies' cut faces joined first -- four "
     "separate wall bodies meeting at the corners enclose the floor "
     "between them, a plate encloses its bore; a ring with a gap (a door "
     "or window at that height) encloses 0 and says so in "
     "`enclosed_note`. {bodies: [names or feature ids]} cuts only those bodies "
     "of a "
     "part (the outer walls, not the slab under them); an unknown one is "
     "refused naming the bodies there are. A mesh body is cut by its own "
     "triangles' slice. A body whose surfaces do not close where the plane "
     "cuts (a surfaces-only STEP, an open mesh) has no area there: it is "
     "named in `open_bodies` or `open_meshes` with why in `<key>_note`, the "
     "area is the other bodies' alone, and `area_mm2` is null when no other "
     "body is cut (docs/inspect/README.md#a-section-of-open-surfaces). "
     "The plane is {base_plane, offset?} or {normal, origin | offset}: with "
     "a `normal`, `origin` is a point on the plane (mm) or `offset` the mm "
     "along the normal from the world origin; anything else is refused. "
     "`extents` says how big the cut is (docs/inspect/README.md#extents): "
     "the smallest-area rectangle round every loop of it, {length_mm, "
     "width_mm, angle_deg (its long side from u_axis toward v_axis, "
     "0-180), long_axis, center_mm (world, on the plane), u_axis, v_axis "
     "(the plane's own axes, u x v = the normal), chord_mm (how far a "
     "B-Rep's curved section edges were sampled inside the curve, 1e-6 of "
     "the bodies' size; 0 for meshes, exact to the slice)}, open mesh cuts "
     "included; null when the plane cuts nothing. `direction` [x, y, z] "
     "(unitless, projected into the plane) adds `along` {direction (the "
     "unit vector used), extent_mm (along it), across_mm (in the plane at "
     "right angles)}; a zero direction or one along the normal is refused.",
     "base_plane?:string, bodies?:any[], direction?:number[3], "
     "enclosed?:bool, loops?:bool, normal?:number[3], offset?:number, "
     "origin?:number[3], part?:int|string, regions?:bool",
     remote::ReadOnly, remote::Returns<SectionAnswer>()},
    {"set_section",
     "Enable/disable the live section clip {base_plane: xy|xz|yz, offset?, "
     "reverse?}. Works on part AND assembly tabs, with filled cut caps on "
     "both; `offset` is MILLIMETRES along the normal, and omitting it cuts "
     "through the middle of what is shown. The DEFAULT keeps the half below "
     "the plane (z <= offset for xy, y <= for xz, x <= for yz) and reverse "
     "keeps the half above; the response says which as `keeps` (e.g. "
     "\"y <= 0\"). Look at the cut from the side that was removed — seen "
     "from the kept side it looks like no cut at all. "
     "Shorthand for one cut — add_section/update_section address several, "
     "and cut on a datum plane (plane_id) or tilted (tilt_u/tilt_v) for a "
     "plane that is not a base plane.",
     "add?:bool, base_plane?:string, enabled?:bool, offset?:number, "
     "reverse?:bool",
     remote::NotInBatch, remote::Returns<SectionSet>()},
    {"add_section",
     "Add a section cut and return its id {base_plane: xy|xz|yz, plane_id? "
     "(a datum plane), offset?, tilt_u?, tilt_v? (degrees), reverse?}. Up to "
     "four; they persist with the project. Like set_section, the default "
     "keeps the half opposite the plane's normal (below: z <= offset for "
     "xy, y <= for xz, x <= for yz) and reverse keeps the other half.",
     "base_plane?:string, offset?:number, plane_id?:int, reverse?:bool, "
     "tilt_u?:number, tilt_v?:number, visible?:bool",
     remote::NotInBatch, remote::Returns<SectionPlaced>()},
    {"list_sections",
     "Every section cut: id, source (base plane / datum / face, with "
     "resolved:false when a named datum/face is gone — such a cut stops "
     "cutting), offset, tilt, reverse, visible, and the cut plane "
     "{normal, d}. `uncapped` names the open mesh bodies the cut draws with "
     "no cap: an open mesh has no inside to fill.",
     "", remote::ReadOnly, Returns<SectionList>()},
    {"update_section",
     "Change one cut {id, base_plane?, plane_id?, offset? (mm along the "
     "normal), tilt_u?, tilt_v? (degrees), reverse? (false keeps the half "
     "opposite the normal, true the half it points into), visible?}. Only "
     "the fields present are touched.",
     "base_plane?:string, offset?:number, plane_id?:int, reverse?:bool, "
     "tilt_u?:number, tilt_v?:number, visible?:bool, id:int",
     remote::NotInBatch, remote::Returns<SectionPlaced>()},
    {"remove_section", "Remove one cut {id}, or all of them with {all: true}.",
     "all^which:bool, id^which:int", remote::NotInBatch,
     remote::Returns<Done>()},
    {"grow_faces",
     "The faces of the one feature some picked faces belong to {faces: "
     "[{feature_id, element}]} on one body -- the GUI's 'Add the feature' "
     "for Delete/Move Face (docs/modeling/README.md#delete-face): grown "
     "across edges to every face reachable without stepping onto a host face "
     "whose inner loop (a hole in it) the edge lies on, so a blind hole's "
     "bore takes its floor and a boss's side takes the boss. Refused, saying "
     "why, when no such loop bounds them (a fillet runs on into the body). "
     "`host_normal` is the outward normal of the largest planar face the "
     "feature sits in (null when none is planar): the plane a Move Face of "
     "it stays in. Nothing is changed.",
     "faces:object[]", remote::NeedsPart | remote::ReadOnly,
     Returns<GrownFaces>()},
};
std::span<const MethodDoc> MeasureMethodDocs() { return MeasureMethods; }

namespace {

// The warning an uncertain figure earns: a volume or an area that may be
// further off than 1e-9 of itself, the floor the kernel cases hold a stated
// figure to (docs/inspect/README.md#mass-properties). Empty when both are
// inside it. `who` names the body.
std::string UncertainFigureWarning(const std::string& who, double volume,
                                   double volumeUncertainty, double area,
                                   double areaUncertainty,
                                   const std::vector<int>& faces) {
  constexpr double kFloor = 1e-9;
  const bool v = volumeUncertainty > kFloor * std::abs(volume);
  const bool a = areaUncertainty > kFloor * std::abs(area);
  if (!v && !a)
    return "";
  char buf[200];
  std::string out = who + ": ";
  if (v) {
    std::snprintf(buf, sizeof buf,
                  "its volume is known to +-%.3g mm3 (%.1e "
                  "of it)",
                  volumeUncertainty,
                  volumeUncertainty / std::max(std::abs(volume), 1e-300));
    out += buf;
  }
  if (a) {
    std::snprintf(buf, sizeof buf, "%sits area to +-%.3g mm2 (%.1e of it)",
                  v ? " and " : "", areaUncertainty,
                  areaUncertainty / std::max(std::abs(area), 1e-300));
    out += buf;
  }
  if (faces.empty()) {
    out += "; every face's estimate settled, and the fixed rule and the "
           "second estimate still differ that much";
  } else {
    out += faces.size() == 1 ? "; the estimate of face "
                             : "; the estimates "
                               "of faces ";
    for (size_t i = 0; i < faces.size(); i++) {
      if (i == 8) {
        out += " and " + std::to_string(faces.size() - 8) + " more";
        break;
      }
      out += (i ? ", " : "") + std::to_string(faces[i]);
    }
    out += " did not settle";
  }
  return out + " (docs/inspect/README.md#the-face-by-face-integrator)";
}

// The MEASURED box of `bodies` placed at `world`, grown into `box`: the
// tight box (off the surfaces, no triangulation, no tolerances), as
// mass_properties' per-body boxes are, and read from the same memos -- the
// body's own for an unmoved body, the located-box cache for a placed one
// (docs/modeling/README.md#bounding-boxes-are-memoized-on-the-shape).
// Bounding the shape afresh here (BRepBndLib::AddOptimal) was 2.7 s of every
// repeat mass_properties on a worm wheel, whose answer only a regen changes.
void AddMeasuredBox(Bnd_Box& box, const std::vector<Body>& bodies,
                    const glm::dmat4& world) {
  const bool unmoved = world == glm::dmat4(1.0);
  const glm::dquat q = glm::normalize(glm::quat_cast(glm::dmat3(world)));
  gp_Trsf t;
  t.SetRotation(gp_Quaternion(q.x, q.y, q.z, q.w));
  t.SetTranslationPart(gp_Vec(world[3][0], world[3][1], world[3][2]));
  const TopLoc_Location loc(t);
  for (const Body& b : bodies) {
    if (b.reference)
      continue;
    if (b.IsMesh()) {
      // A mesh's vertices are its geometry: their box is the measured one.
      for (const glm::dvec3& p : b.mesh->positions) {
        const glm::dvec3 w = glm::dvec3(world * glm::dvec4(p, 1.0));
        box.Add(gp_Pnt(w.x, w.y, w.z));
      }
      continue;
    }
    if (b.shape.GetShape().IsNull())
      continue;
    glm::dvec3 lo, hi;
    if (unmoved)
      b.shape.GetBoundingBox(lo, hi, /*tight=*/true);
    else
      CADShape(b.shape.GetShape().Moved(loc)).GetBoundingBox(lo, hi, true);
    box.Add(gp_Pnt(lo.x, lo.y, lo.z));
    box.Add(gp_Pnt(hi.x, hi.y, hi.z));
  }
}

using Mat3Rows = std::array<std::array<double, 3>, 3>;

// A glm (column-major) 3x3 as rows: out[r] = {m[0][r], m[1][r], m[2][r]}.
Mat3Rows Mat3Of(const glm::dmat3& m) {
  Mat3Rows rows;
  for (int r = 0; r < 3; r++)
    rows[r] = {m[0][r], m[1][r], m[2][r]};
  return rows;
}

Nullable<MassBox> BoxOf(const Bnd_Box& box) {
  if (box.IsVoid())
    return std::nullopt;
  double x0, y0, z0, x1, y1, z1;
  box.Get(x0, y0, z0, x1, y1, z1);
  return MassBox{{x1, y1, z1}, {x0, y0, z0}, {x1 - x0, y1 - y0, z1 - z0}};
}

// A box along the bodies' own axes (Measure::OwnAxesBoxOf): sizes largest
// first, the axes in that order, the centre, and where the axes came from
// (docs/inspect/README.md#the-oriented-box).
Nullable<MassOrientedBox>
OrientedBoxOf(const std::vector<Measure::BoxPiece>& pieces) {
  const std::optional<Measure::OwnAxesBox> b = Measure::OwnAxesBoxOf(pieces);
  if (!b)
    return std::nullopt;
  MassOrientedBox j;
  j.size = Xyz(b->size);
  j.axes = {Xyz(b->axes[0]), Xyz(b->axes[1]), Xyz(b->axes[2])};
  j.center = Xyz(b->center);
  j.axes_from = b->axesFrom;
  if (b->axesFrom == "inertia_and_outline")
    j.note = "two principal moments agree within 1%, so the axes across "
             "the third are the smallest rectangle round the body seen "
             "along it";
  else if (b->axesFrom == "world_and_outline")
    j.note = "all three principal moments agree within 1% (a cube, a "
             "sphere): no axis is the body's own, so the first is the "
             "world axis giving the smallest box and the others the "
             "smallest rectangle seen along it";
  return j;
}

} // namespace

// "xy" | "xz" | "yz" -> 0 | 1 | 2. Anything else is REFUSED: every section
// handler used to read an unknown plane — "zx", "XY", "front" — as xy, and
// cut the model somewhere it was not asked to.
static int BasePlaneFromString(const std::string& bp) {
  if (bp == "xy")
    return 0;
  if (bp == "xz")
    return 1;
  if (bp == "yz")
    return 2;
  throw std::runtime_error("base_plane '" + bp + "' is not one of xy, xz, yz");
}

namespace {

// measure with a datum on either side (docs/inspect/README.md#datums): a
// DatumPlane or DatumAxis -- what a scan is measured through, its fitted
// datums -- against another datum or a point. Exact: a plane and a line
// are their equations.
struct DatumSide {
  bool plane = false;               // else an axis (a line)
  glm::dvec3 origin{0.0}, dir{0.0}; // the plane's normal, the line's direction
  std::string label;
  std::optional<glm::dvec3> point; // a {point_mm} side instead
};

json Vec(const glm::dvec3& v) { return {v.x, v.y, v.z}; }

DatumSide ResolveDatumSide(const Document& doc, const json& r,
                           const char* which) {
  DatumSide d;
  const std::string w = std::string("measure: ") + which;
  if (r.contains("datum")) {
    for (const char* k : {"element", "feature_id", "point_mm", "occurrence"})
      if (r.contains(k))
        throw std::runtime_error(
            w + " names a datum; `" + k +
            "` is another kind of side (a datum is measured on its part "
            "tab or with {part}; in an assembly, `frame` with {occurrence, "
            "frame: <datum>} gives it placed)");
    std::string listing;
    const Feature* f = datumframe::Find(doc, r.at("datum"), listing);
    const auto* dp = dynamic_cast<const DatumPlaneFeature*>(f);
    const auto* da = dynamic_cast<const DatumAxisFeature*>(f);
    if (dp == nullptr && da == nullptr) {
      std::string datums;
      for (const auto& g : doc.GetFeatures())
        if (dynamic_cast<const DatumPlaneFeature*>(g.get()) ||
            dynamic_cast<const DatumAxisFeature*>(g.get()))
          datums += (datums.empty() ? "" : ", ") + std::to_string(g->GetId()) +
                    " (" + g->GetName() + ")";
      throw std::runtime_error(
          w + ".datum " + r.at("datum").dump() +
          " is not a DatumPlane or DatumAxis of this part; datums: " +
          (datums.empty() ? std::string("none") : datums));
    }
    if (!f->GetError().empty())
      throw std::runtime_error(w + ": datum '" + f->GetName() +
                               "' did not resolve: " + f->GetError());
    d.label = f->GetName();
    if (dp != nullptr) {
      d.plane = true;
      d.origin = dp->OutputPlane().GetOrigin();
      d.dir = glm::normalize(dp->OutputPlane().GetNormal());
    } else {
      d.origin = da->Origin();
      d.dir = glm::normalize(da->Direction());
    }
    return d;
  }
  if (r.contains("point_mm") && !r.contains("element") &&
      !r.contains("feature_id") && !r.contains("occurrence")) {
    const json& pj = r.at("point_mm");
    if (!pj.is_array() || pj.size() != 3 || !pj[0].is_number() ||
        !pj[1].is_number() || !pj[2].is_number())
      throw std::runtime_error(w + ".point_mm is [x, y, z] in mm");
    d.point = glm::dvec3(pj[0].get<double>(), pj[1].get<double>(),
                         pj[2].get<double>());
    return d;
  }
  throw std::runtime_error(
      w + ": against a datum, a side is another {datum} or a bare "
          "{point_mm: [x, y, z]} (a point in space); a face, edge or body "
          "against a datum is not measured yet");
}

MeasureAnswer MeasureDatums(const Document& doc, const RpcParams& p) {
  const DatumSide a = ResolveDatumSide(doc, p.at("a"), "a");
  const auto describe = [](const DatumSide& d) {
    MeasureAnswer j;
    j.datum = d.label;
    j.kind = d.plane ? "plane" : "axis";
    j.origin_mm = Xyz(d.origin);
    (d.plane ? j.normal : j.direction) = Xyz(d.dir);
    return j;
  };
  if (!p.contains("b")) {
    if (p.contains("kind") || p.contains("distance_kind"))
      throw std::runtime_error(
          "measure: `kind` and `distance_kind` choose what to measure "
          "BETWEEN two things -- pass `b` as well");
    return describe(a);
  }
  const DatumSide b = ResolveDatumSide(doc, p.at("b"), "b");
  if (a.point && b.point)
    throw std::runtime_error("measure: two bare points need no datum -- "
                             "name a datum on one side");
  const std::string kind = p.value("kind", "distance");
  if (kind != "distance" && kind != "angle" && kind != "both")
    throw std::runtime_error("measure: unknown kind '" + kind +
                             "'. Accepted: distance, angle, both.");
  if (p.contains("distance_kind") && p.at("distance_kind") != json("minimum"))
    throw std::runtime_error("measure: a datum measures the minimum "
                             "distance (distance_kind: minimum): a plane and "
                             "a line have no farthest point");
  if (p.contains("mode") && p.at("mode") != json("exact"))
    throw std::runtime_error("measure: a datum is exact (mode: exact)");
  MeasureAnswer out;
  if (a.point || b.point) {
    if (kind != "distance")
      throw std::runtime_error("measure: a point has no direction to take "
                               "an angle against (kind: distance)");
    const DatumSide& d = a.point ? b : a;
    const glm::dvec3 q = a.point ? *a.point : *b.point;
    const glm::dvec3 w = q - d.origin;
    const glm::dvec3 on = d.plane ? q - glm::dot(w, d.dir) * d.dir
                                  : d.origin + glm::dot(w, d.dir) * d.dir;
    const glm::dvec3 pa = a.point ? q : on, pb = a.point ? on : q;
    out.distance = glm::distance(pa, pb);
    out.distance_kind = "minimum";
    out.point_a = Xyz(pa);
    out.point_b = Xyz(pb);
    out.delta = Xyz(pb - pa);
    if (d.plane) // on the normal's side or not
      out.signed_mm = glm::dot(w, d.dir) * (a.point ? -1.0 : 1.0);
    return out;
  }
  // Two datums. An axis's sense is arbitrary (a cylinder's has none), so
  // an angle with a line is unsigned in 0-90; two planes read between their
  // normals, 0-180.
  const double c = std::clamp(glm::dot(a.dir, b.dir), -1.0, 1.0);
  const double between = angles::ToDegrees(std::acos(c));
  double angle = between;
  std::string basis = "normals";
  if (a.plane && b.plane) {
    basis = "normals";
  } else if (!a.plane && !b.plane) {
    angle = std::min(between, 180.0 - between);
    basis = "lines";
  } else {
    angle = std::abs(90.0 - between); // the line against the plane
    basis = "line and plane";
  }
  const double s = std::sqrt(std::max(0.0, 1.0 - c * c));
  const bool parallel = (a.plane == b.plane) ? s < 1e-9 : std::abs(c) < 1e-9;
  glm::dvec3 pa = a.origin, pb = b.origin;
  if (a.plane && b.plane) {
    if (parallel) {
      pb = a.origin + glm::dot(b.origin - a.origin, a.dir) * a.dir;
    } else { // they meet: the point of the line they meet on nearest a's
      const double beta = glm::dot(b.dir, b.origin - a.origin) / (1.0 - c * c);
      pb = a.origin - c * beta * a.dir + beta * b.dir;
      pa = pb;
    }
  } else if (!a.plane && !b.plane) {
    // The closest points of two lines.
    const glm::dvec3 w = a.origin - b.origin;
    const double bb = glm::dot(a.dir, b.dir), d = glm::dot(a.dir, w),
                 e = glm::dot(b.dir, w), den = 1.0 - bb * bb;
    const double t = den > 1e-12 ? (bb * e - d) / den : 0.0;
    const double u = den > 1e-12 ? (e - bb * d) / den : e;
    pa = a.origin + t * a.dir;
    pb = b.origin + u * b.dir;
  } else {
    const DatumSide& pl = a.plane ? a : b;
    const DatumSide& ln = a.plane ? b : a;
    glm::dvec3 onLine = ln.origin, onPlane;
    if (!parallel) { // the line pierces the plane
      const double t =
          glm::dot(pl.origin - ln.origin, pl.dir) / glm::dot(ln.dir, pl.dir);
      onLine = ln.origin + t * ln.dir;
      onPlane = onLine;
    } else {
      onPlane = onLine - glm::dot(onLine - pl.origin, pl.dir) * pl.dir;
    }
    pa = a.plane ? onPlane : onLine;
    pb = a.plane ? onLine : onPlane;
  }
  if (kind != "angle") {
    out.distance = glm::distance(pa, pb);
    out.distance_kind = "minimum";
    out.point_a = Xyz(pa);
    out.point_b = Xyz(pb);
    out.delta = Xyz(pb - pa);
  }
  if (kind != "distance") {
    out.angle_deg = angle;
    out.basis = basis;
  }
  out.parallel = parallel;
  return out;
}

// fit_primitive's hints, read from the call (meshfit::HintsFromJson checks
// each).
mesh::FitHints FitHintsParam(const RpcParams& p) {
  json hints = json::object();
  for (const char* k :
       {"side", "radius_mm", "axis", "axis_tolerance_deg", "within"})
    if (p.contains(k))
      hints[k] = p.at(k);
  return meshfit::HintsFromJson(hints, "");
}

// fit_primitive's answer: meshfit::ResultJson (which a fitted datum keeps
// too) and the feature fitted, read strictly.
FitPrimitiveRow FitPrimitiveOf(const meshfit::Result& r, uint64_t featureId) {
  json j = meshfit::ResultJson(r);
  j["feature_id"] = featureId;
  return ReadBackStrict<FitPrimitiveRow>(j, "fit_primitive");
}

// min_radius's measure, as partmeasure::MinRadius reads it.
json MinRadiusQuery(const RpcParams& p) {
  json q = json::object();
  for (const char* k : {"bodies", "facing", "away_from", "within_deg"})
    if (p.contains(k))
      q[k] = p.at(k);
  return q;
}

// min_radius's answer: the reading's detail (partmeasure::MinRadius), and
// its radius unless nothing convex faced the way asked, read strictly.
MinRadiusRow MinRadiusOf(const partmeasure::RadiusReading& r) {
  json j = r.detail;
  if (!j.contains("none"))
    j["radius_mm"] = r.value;
  return ReadBackStrict<MinRadiusRow>(j, "min_radius");
}

} // namespace

// Measurement and geometry queries: measure, frame, mass_properties,
// list_elements, query_geometry, compare_geometry, check_geometry, the
// section cuts, snapshots, curves, tube schedules, min_radius, and reading a
// round, a thread or a primitive off a scan (compare_scan itself is
// RemoteScanCompare.cpp). `docIn` is null on an assembly/drawing tab.
namespace {

// geometry_snapshot's fields when the call names none.
const json kSnapshotFields = json::array({"center", "radius"});

// A part's revision (remote::PartRevision) read into its struct; a key the
// struct lacks is drift from PartRevision, and throws.
StateRevision RevisionOf(const json& j) {
  return ReadBackStrict<StateRevision>(j, "revision");
}

} // namespace

json readback::FitPrimitive(const meshfit::Result& result, uint64_t featureId) {
  return Answer(FitPrimitiveOf(result, featureId));
}
json readback::MinRadius(const partmeasure::RadiusReading& reading) {
  return Answer(MinRadiusOf(reading));
}

namespace {

// A share of an assembly's mass as its row: with what in it is bought, made
// or unsourced (the part's declared source; a standard part is bought).
MassShareRow ShareRowOf(const assembly::AssemblyMass& am,
                        const assembly::MassShare& sh) {
  MassShareRow row;
  row.name = sh.name;
  row.leaves = sh.leaves;
  row.items = sh.items;
  if (!sh.unknown.empty())
    row.unknown = sh.unknown;
  if (!sh.massKnown)
    return row;
  row.mass_g.emplace(sh.massG);
  if (sh.massG > 0.0) {
    row.center_of_mass_mm = {sh.centerOfMass.x, sh.centerOfMass.y,
                             sh.centerOfMass.z};
    std::array<std::array<double, 3>, 3> I{};
    for (int r = 0; r < 3; r++)
      for (int c = 0; c < 3; c++)
        I[r][c] = sh.inertiaGmm2[c][r];
    row.inertia_g_mm2 = I;
  }
  row.by_source = sh.bySource;
  double bought = 0.0, made = 0.0, unsourced = 0.0;
  for (const size_t k : sh.occurrenceRows) {
    const assembly::OccurrenceMass& om = am.occurrences[k];
    std::string standard, designation;
    const partsource::Kind kind =
        om.part == nullptr              ? partsource::Kind::Unsourced
        : om.part->PartSource().IsSet() ? om.part->PartSource().kind
        : ui::StandardOf(om.part, standard, designation)
            ? partsource::Kind::Bought
            : partsource::Kind::Unsourced;
    (kind == partsource::Kind::Bought ? bought
     : kind == partsource::Kind::Made ? made
                                      : unsourced) += om.massG;
  }
  row.bought_g = bought;
  row.made_g = made;
  row.unsourced_g = unsourced;
  return row;
}

// The id chains a selection names (`occurrences` or `excluding`), each checked.
std::vector<std::vector<uint64_t>> SelectionChains(ui::AppState& state,
                                                   const AssemblyDocument& a,
                                                   const nlohmann::json& list,
                                                   const std::string& key) {
  if (!list.is_array() || list.empty())
    throw std::runtime_error(key + " is a list of occurrence ids or id "
                                   "chains (\"2/17\")");
  std::vector<std::vector<uint64_t>> out;
  for (const nlohmann::json& v : list) {
    std::vector<uint64_t> chain = req::OccurrenceChain(v, key);
    std::string why;
    if (ui::OccurrenceAtChain(state, a, chain, &why) == nullptr)
      throw std::runtime_error(key + ": " + why);
    out.push_back(std::move(chain));
  }
  return out;
}

} // namespace

std::optional<json> HandleMeasureRpc(ui::AppState& state, Document* docIn,
                                     const std::string& m, const RpcParams& p) {
  Document* doc = docIn;
  // How far a body is from a scan: remote/RemoteScanCompare.cpp.
  if (auto scan = HandleScanCompareRpc(state, doc, m, p))
    return scan;
  if (m == "set_section") {
    // The viewport section cut. params: {enabled, base_plane: "xy"|"xz"|"yz",
    // offset?, reverse?}. Disabled clears every section. This edits the SAME
    // list the Section tool shows, so a script and the tool window are never
    // two different truths. (It once also promised {origin, normal}, in its
    // own description and here, and never had them.)
    if (!p.value("enabled", true)) {
      ui::ClearSections(state);
      return remote::Answer(SectionSet{});
    }
    if (p.contains("base_plane")) {
      const int basePlane =
          BasePlaneFromString(p.at("base_plane").get<std::string>());
      // One section unless asked otherwise: scripts that toggle a cut on and
      // off should not stack four of them up.
      const bool add = p.value("add", false);
      // Read before anything changes: a cut is kept in a float (the clip
      // plane), and past its range is refused, not stored as infinity.
      std::optional<float> offset;
      if (p.contains("offset")) {
        const double v = p.at("offset").get<double>();
        if (!std::isfinite(static_cast<float>(v)))
          throw std::runtime_error("offset: " + p.at("offset").dump() +
                                   " is past what a section holds (a "
                                   "finite number of mm)");
        offset = static_cast<float>(v);
      }
      if (!add)
        ui::ClearSections(state);
      const uint64_t id = ui::AddSection(state, basePlane);
      if (id == 0)
        throw std::runtime_error(
            "at most " + std::to_string(kMaxClipPlanes) +
            " sections at once; remove one first (set_section enabled=false "
            "clears them)");
      ui::AppState::SectionView* sec = ui::FindSection(state, id);
      // No offset given: AddSection already centered it on what the tab
      // shows, which is the only offset guaranteed to cut something.
      if (offset)
        sec->offset = *offset;
      sec->reverse = p.value("reverse", false);
      // WHICH half stays, in words: the shaders drop what lies on the
      // normal's side, so the default keeps the half BELOW the plane. A cut
      // whose kept half faces the camera looks exactly like no cut at all.
      const char axis = basePlane == 1 ? 'y' : basePlane == 2 ? 'x' : 'z';
      char keeps[64];
      std::snprintf(keeps, sizeof keeps, "%c %s %.6g", axis,
                    sec->reverse ? ">=" : "<=", double(sec->offset));
      SectionSet out;
      out.id = id;
      out.offset = sec->offset;
      out.reverse = sec->reverse;
      out.keeps = std::string(keeps);
      return remote::Answer(out);
    }
    throw std::runtime_error(
        "set_section wants base_plane (\"xy\"|\"xz\"|\"yz\") with an "
        "optional offset/reverse, or enabled=false to clear");
  }
  if (m == "add_section" || m == "update_section") {
    const bool adding = m == "add_section";
    // Every parameter is read and checked before the first change
    // (docs/scripting/rpc.md#a-refused-call-changes-nothing). This added the
    // section, or applied base_plane, and THEN refused a plane_id naming no
    // feature, leaving the cut behind.
    std::optional<int> basePlane;
    if (p.contains("base_plane"))
      basePlane = BasePlaneFromString(p.at("base_plane").get<std::string>());
    std::optional<uint64_t> planeId;
    if (p.contains("plane_id")) {
      // A datum plane in the ACTIVE PART; the cut then follows it when the
      // datum moves, which is the only reason to name one.
      planeId = p.at("plane_id").get<uint64_t>();
      if (*planeId != 0 && doc != nullptr &&
          doc->FindFeatureById(*planeId) == nullptr)
        throw std::runtime_error("no feature with that id in this part");
    }
    // rpc-params: offset, tilt_u, tilt_v, reverse, visible
    // A cut is kept in floats (the clip planes the renderers read), so a
    // number past a float's range is refused, not stored as infinity.
    const auto number = [&](const char* key) -> std::optional<float> {
      if (!p.contains(key))
        return std::nullopt;
      const double v = p.at(key).get<double>();
      if (!std::isfinite(static_cast<float>(v)))
        throw std::runtime_error(std::string(key) + ": " + p.at(key).dump() +
                                 " is past what a section holds (a finite "
                                 "number, mm or degrees)");
      return static_cast<float>(v);
    };
    const auto flag = [&](const char* key) -> std::optional<bool> {
      if (!p.contains(key))
        return std::nullopt;
      return p.at(key).get<bool>();
    };
    const std::optional<float> offset = number("offset");
    const std::optional<float> tiltU = number("tilt_u");
    const std::optional<float> tiltV = number("tilt_v");
    const std::optional<bool> reverse = flag("reverse");
    const std::optional<bool> visible = flag("visible");

    ui::AppState::SectionView* sec = nullptr;
    if (adding) {
      if (state.sections.size() >= static_cast<size_t>(kMaxClipPlanes))
        throw std::runtime_error("at most " + std::to_string(kMaxClipPlanes) +
                                 " sections at once; remove one first");
      const uint64_t id = ui::AddSection(state, basePlane.value_or(0));
      sec = ui::FindSection(state, id);
    } else if (m == "update_section") {
      sec = ui::FindSection(state, p.at("id").get<uint64_t>());
      if (sec == nullptr)
        throw std::runtime_error("no section with that id; list_sections "
                                 "shows the ones that exist");
      if (basePlane) {
        sec->basePlane = *basePlane;
        sec->planeId = 0; // a base plane and a datum are alternatives
        sec->face = ElementRef{};
      }
    }
    if (planeId) {
      sec->planeId = *planeId;
      sec->face = ElementRef{};
    }
    if (offset)
      sec->offset = *offset;
    if (tiltU)
      sec->tiltU = *tiltU;
    if (tiltV)
      sec->tiltV = *tiltV;
    if (reverse)
      sec->reverse = *reverse;
    if (visible)
      sec->visible = *visible;
    const glm::vec4 plane = ui::SectionPlaneOf(state, *sec);
    SectionPlaced out;
    out.id = sec->id;
    out.offset = sec->offset;
    out.tilt_u = sec->tiltU;
    out.tilt_v = sec->tiltV;
    out.reverse = sec->reverse;
    out.visible = sec->visible;
    out.normal = Xyz(plane);
    out.d = plane.w;
    return remote::Answer(out);
  }
  if (m == "list_sections") {
    SectionList answer;
    for (const ui::AppState::SectionView& sec : state.sections) {
      const glm::vec4 plane = ui::SectionPlaneOf(state, sec);
      SectionRow& sj = answer.sections.emplace_back();
      sj.id = sec.id;
      sj.offset = sec.offset;
      sj.tilt_u = sec.tiltU;
      sj.tilt_v = sec.tiltV;
      sj.reverse = sec.reverse;
      sj.visible = sec.visible;
      sj.normal = Xyz(plane);
      sj.d = plane.w;
      // An open mesh body is drawn cut with no cap: its cut closes nothing
      // (docs/rendering/README.md#mesh-bodies).
      if (doc != nullptr) {
        std::vector<std::string> uncapped;
        for (const Body& b : doc->GetBodies())
          if (b.IsMesh() && !b.mesh->Closed())
            uncapped.push_back(b.name);
        if (!uncapped.empty()) {
          sj.uncapped = std::move(uncapped);
          sj.uncapped_why = "an open mesh body has no inside to fill";
        }
      }
      // The source, named the way the tool window names it, so a script and
      // the window describe the same cut in the same words.
      if (sec.face.IsSet()) {
        sj.source.kind = "face";
        sj.source.feature_id = sec.face.featureId;
        sj.source.element = sec.face.name;
        // False = the face is gone, or this is an assembly tab; the cut is
        // off until it resolves.
        sj.source.resolved = ui::SectionSourceResolved(state, sec);
      } else if (sec.planeId != 0) {
        sj.source.kind = "datum";
        sj.source.plane_id = sec.planeId;
        sj.source.resolved = ui::SectionSourceResolved(state, sec);
      } else {
        sj.source.kind = "base_plane";
        sj.source.base_plane = sec.basePlane == 1   ? "xz"
                               : sec.basePlane == 2 ? "yz"
                                                    : "xy";
      }
    }
    return remote::Answer(answer);
  }
  if (m == "remove_section") {
    if (p.value("all", false)) {
      ui::ClearSections(state);
      return remote::Answer(Done{});
    }
    const uint64_t id = p.at("id").get<uint64_t>();
    if (ui::FindSection(state, id) == nullptr)
      throw std::runtime_error("no section with that id; list_sections shows "
                               "the ones that exist");
    ui::RemoveSection(state, id);
    return remote::Answer(Done{});
  }
  if (m == "section") {
    // Cross-section area where a plane cuts through all bodies (I3). Plane:
    // {base_plane: "xy"|"xz"|"yz", offset?} OR {normal: [x,y,z], origin:
    // [x,y,z] | offset} -- `offset` the mm along the normal from the world
    // origin, as it is for a base plane.
    glm::dvec3 origin(0.0), normal(0.0, 0.0, 1.0);
    double usedOffset = 0.0;
    bool derived = false;
    const auto vec3 = [&](const char* key) {
      const json& v = p.at(key);
      if (!v.is_array() || v.size() != 3 ||
          !std::all_of(v.begin(), v.end(),
                       [](const json& x) { return x.is_number(); }))
        throw std::runtime_error(std::string("section: `") + key +
                                 "` is three numbers [x, y, z], not " +
                                 v.dump());
      return glm::dvec3(v[0].get<double>(), v[1].get<double>(),
                        v[2].get<double>());
    };
    if (p.contains("base_plane") &&
        (p.contains("normal") || p.contains("origin")))
      throw std::runtime_error(
          "section: give the plane ONE way -- {base_plane, offset?} or "
          "{normal, origin | offset} -- not base_plane with normal/origin");
    if (!p.contains("base_plane") && !p.contains("normal"))
      throw std::runtime_error(
          "section: name the plane -- {base_plane: xy|xz|yz, offset?} or "
          "{normal: [x,y,z], origin: [x,y,z] | offset (mm along the "
          "normal)}");
    if (p.contains("base_plane")) {
      const std::string bp = p.at("base_plane").get<std::string>();
      if (bp != "xy" && bp != "xz" && bp != "yz")
        throw std::runtime_error("unknown base_plane '" + bp +
                                 "' (accepted: xy, xz, yz)");
      const int basePlane = bp == "xz" ? 1 : bp == "yz" ? 2 : 0;
      normal = basePlane == 1   ? glm::dvec3(0, 1, 0)
               : basePlane == 2 ? glm::dvec3(1, 0, 0)
                                : glm::dvec3(0, 0, 1);
      // Omitting `offset` means the same here as in set_section: the middle
      // of what this tab shows. Two readings of one word would be worse than
      // either.
      derived = !p.contains("offset");
      usedOffset =
          derived
              ? static_cast<double>(ui::CenteredSectionOffset(state, basePlane))
              : p.at("offset").get<double>();
      origin = normal * usedOffset;
    } else {
      normal = vec3("normal");
      if (!(glm::length(normal) > 0.0) || !std::isfinite(normal.x) ||
          !std::isfinite(normal.y) || !std::isfinite(normal.z))
        throw std::runtime_error("section: `normal` must be a finite, "
                                 "non-zero vector [x, y, z]");
      if (p.contains("origin") && p.contains("offset"))
        throw std::runtime_error(
            "section: give `origin` (a point on the plane, mm) OR `offset` "
            "(mm along the normal from the world origin), not both");
      if (p.contains("origin")) {
        origin = vec3("origin");
      } else if (p.contains("offset")) {
        if (!p.at("offset").is_number())
          throw std::runtime_error("section: `offset` is a number of mm");
        origin = glm::normalize(normal) * p.at("offset").get<double>();
      } else {
        throw std::runtime_error(
            "section: with `normal`, give `origin` (a point on the plane, "
            "mm) or `offset` (mm along the normal from the world origin)");
      }
    }
    // The extents along a direction in the plane, checked before anything
    // is cut.
    std::optional<glm::dvec3> direction;
    if (p.contains("direction")) {
      glm::dvec3 unit;
      if (const std::string why =
              Measure::InPlaneDirection(vec3("direction"), normal, unit);
          !why.empty())
        throw std::runtime_error("section: " + why);
      direction = vec3("direction");
    }
    // On an ASSEMBLY tab the same question is about the assembled thing, so
    // every visible occurrence's bodies are placed by its solved transform
    // and the area is the sum over all of them. Refusing here (which it used
    // to do) makes "how much material does this cut cross?" unanswerable for
    // exactly the models where it matters most.
    std::vector<Body> placed;
    const std::vector<Body>* bodies = nullptr;
    // A read, so it reaches another part by reference rather than by
    // switching to it (docs/scripting/rpc.md#reads-name-their-part).
    Document* sectionDoc = doc;
    if (p.contains("part"))
      sectionDoc = ResolvePartParam(state, p.at("part"));
    if (p.contains("enclosed") && !p.at("enclosed").is_boolean())
      throw std::runtime_error("`enclosed` is true or false");
    if (p.contains("bodies") && sectionDoc == nullptr)
      throw std::runtime_error(
          "`bodies` picks bodies of a PART; on an assembly tab the section "
          "is of every visible occurrence (name the part with `part`)");
    if (sectionDoc != nullptr && p.contains("bodies")) {
      // Only the chosen bodies: the walls of a room and not the floor slab
      // under them, so what they enclose is the room.
      const std::set<uint64_t> chosen =
          ResolvePartBodies(*sectionDoc, p.at("bodies"), "bodies");
      for (const Body& b : sectionDoc->GetBodies())
        if (chosen.count(b.createdBy) != 0)
          placed.push_back(b);
      bodies = &placed;
    } else if (sectionDoc != nullptr) {
      bodies = &sectionDoc->GetBodies();
    } else if (state.assembly) {
      // A5: the leaf parts of the whole tree, placed.
      for (const assembly::FlatInstance& inst :
           ui::FlattenActiveAssembly(state)) {
        if (!inst.visible)
          continue;
        const glm::dmat4 xf = inst.world;
        for (const Body& b : inst.part->GetBodies()) {
          if (b.reference)
            continue; // a derived ghost is not the occurrence's matter
          Body nb = b;
          nb = PlacedBody(b, xf);
          placed.push_back(std::move(nb));
        }
      }
      bodies = &placed;
    } else {
      RequirePartDoc(sectionDoc, "section"); // the standard message
    }
    // The function a section_area requirement and a design sweep's point
    // read (core/PartMeasures.h).
    const partmeasure::Section cut = partmeasure::SectionOf(
        *bodies, origin, normal, p.value("enclosed", false));
    SectionAnswer out;
    out.area_mm2 = cut.area;
    // A body whose surfaces do not close where the plane cuts bounds nothing
    // there: named, and not in the area, which is null when nothing else is
    // cut (docs/inspect/README.md#a-section-of-open-surfaces).
    if (!cut.openBodies.empty()) {
      out.open_bodies = cut.openBodies;
      out.open_bodies_note = cut.openNote;
    }
    if (!cut.openMeshes.empty()) {
      out.open_meshes = cut.openMeshes;
      out.open_meshes_note = cut.openNote;
    }
    if (derived)
      out.offset = usedOffset; // say where it chose to cut
    // How big the cut is: the smallest rectangle round its loops, in the
    // plane's own axes, and along a direction when one was given
    // (docs/inspect/README.md#extents).
    if (const auto ext =
            Measure::SectionExtentsOf(*bodies, origin, normal, direction)) {
      SectionExtentsRow& e = out.extents.emplace();
      e.length_mm = ext->length;
      e.width_mm = ext->width;
      e.angle_deg = ext->angleDeg;
      e.long_axis = Xyz(ext->longAxis);
      e.center_mm = Xyz(ext->center);
      e.u_axis = Xyz(ext->u);
      e.v_axis = Xyz(ext->v);
      e.chord_mm = ext->chordMm;
      if (ext->along)
        e.along = SectionAlong{Xyz(ext->along->direction), ext->along->extent,
                               ext->along->across};
    } // else null: the plane cuts nothing
    // The area the cut RINGS, not the area it crosses: the floor inside the
    // walls, the bore in the plate (docs/inspect/README.md#enclosed-area).
    out.enclosed_area_mm2 = cut.enclosed;
    if (!cut.enclosedNote.empty())
      out.enclosed_note = cut.enclosedNote;
    // The ISLANDS the cut crosses, biggest first. Off by default because the
    // total is what most callers want and this costs a second boolean.
    // `loops` asks for the islands' outlines, so it asks for the islands:
    // read only under `regions`, it was refused as an unknown parameter.
    const bool withLoops = p.value("loops", false);
    if (p.value("regions", false) || withLoops) {
      const auto regions =
          Measure::CrossSectionRegions(*bodies, origin, normal, withLoops);
      if (!regions)
        throw std::runtime_error("section regions failed — see the log");
      std::vector<SectionRegionRow>& arr = out.regions.emplace();
      for (const Measure::SectionRegion& r : *regions) {
        SectionRegionRow& one = arr.emplace_back();
        one.area_mm2 = r.area;
        one.centroid = Xyz(r.centroid);
        if (withLoops) {
          std::vector<SectionLoopRow>& loops = one.loops.emplace();
          for (const Measure::SectionLoop& l : r.loops) {
            SectionLoopRow& loop = loops.emplace_back();
            loop.outer = l.outer;
            for (const Measure::SectionSegment& sg : l.segments) {
              SectionSegmentRow& j = loop.segments.emplace_back();
              j.kind = sg.kind;
              j.from = Xyz(sg.from);
              j.to = Xyz(sg.to);
              if (sg.kind == "arc") {
                j.center = Xyz(sg.center);
                j.radius = sg.radius;
              }
            }
          }
        }
      }
      out.region_count = arr.size();
    }
    return remote::Answer(out);
  }
  if (m == "min_radius") {
    // rpc-params: part, bodies, facing, away_from, within_deg, covered_in
    const Document& part = SubjectPart(state, doc, p);
    if (!p.contains("covered_in"))
      return remote::Answer(
          MinRadiusOf(partmeasure::MinRadius(part, MinRadiusQuery(p))));
    // The assembly that seats fasteners on the part: their heads, nuts
    // and washers cover the rims under them
    // (docs/inspect/README.md#covered-by-fasteners). Every parameter is
    // read before anything is measured.
    const size_t asmSlot = ResolveSlotIndex(state, p.at("covered_in"));
    const AssemblyDocument* assembly = ui::SlotAssembly(state, asmSlot);
    if (assembly == nullptr)
      throw std::runtime_error("covered_in names " + p.at("covered_in").dump() +
                               ", which is not an assembly: it is the "
                               "assembly whose fasteners sit on the part");
    const size_t partSlot = p.contains("part")
                                ? ResolveSlotIndex(state, p.at("part"))
                                : static_cast<size_t>(state.activePart);
    if (partSlot >= state.parts.size())
      throw std::runtime_error("min_radius: no part to measure");
    size_t fasteners = 0;
    const auto covers = ui::FastenerCoversOn(
        state, *assembly, state.parts[partSlot].id, &fasteners);
    MinRadiusRow out =
        MinRadiusOf(partmeasure::MinRadius(part, MinRadiusQuery(p), &covers));
    out.fasteners = fasteners;
    return remote::Answer(out);
  }
  if (m == "query_geometry") {
    // Declarative geometry predicates with an assertion built in (survey
    // round 2, the expected_count idea): "there are 4 cylinder faces of
    // radius 3±0.01 with axis ±Z" is ONE call returning ok true/false —
    // instead of a zoo of named finders or measure-probing every element.
    // params: {part?, body?, element_type?: face|edge, geometry_type?,
    // normal? + angle_tol_deg?, axis? + angle_tol_deg?, radius? +
    // radius_tol?, min_area?/max_area?, min_length?/max_length?,
    // near_point? | on_point? + max_distance?, made_by?, role?, entity?,
    // via?, circular?, between? (edges), expected_count?, max_results? (50)}
    // -- the object a Fillet's `edges` takes in place of its list
    // (remote/ElementQuery.h), so a query is tried here before it is used.
    Document* listed = p.contains("part")
                           ? ResolvePartParam(state, p.at("part"))
                           : &RequirePartDoc(doc, "query_geometry");
    const auto& bodies = listed->GetBodies();
    const int only = p.value("body", -1);
    if (only >= static_cast<int>(bodies.size()))
      throw std::runtime_error(IndexError("body", p.value("body", -1),
                                          bodies.size(),
                                          "get_state lists bodies"));
    const bool blendMeasures = p.value("blend_measures", false);
    const std::string elementType = p.value("element_type", "face");
    if (elementType != "face" && elementType != "edge")
      throw std::runtime_error("element_type must be face or edge");
    const bool wantFaces = elementType == "face";
    const size_t maxResults = p.value("max_results", 50u);
    const GeometryQuery query = ParseGeometryQuery(state, listed, p, wantFaces);
    GeometryQueryAnswer out;
    // One probe per body, made when its first edge is listed.
    std::map<int, std::unique_ptr<Measure::BlendProbe>> probes;
    const auto probeOf = [&](int body) -> Measure::BlendProbe& {
      auto& probe = probes[body];
      if (!probe)
        probe = std::make_unique<Measure::BlendProbe>(bodies[body]);
      return *probe;
    };
    const size_t count =
        RunGeometryQuery(bodies, query, only, [&](const ElementMatch& e) {
          if (out.matches.size() >= maxResults)
            return; // keep counting, stop listing
          GeometryMatch& entry = out.matches.emplace_back();
          entry.body = e.body;
          entry.index = e.index;
          entry.kind = e.kind;
          entry.created_by = bodies[e.body].createdBy;
          if (wantFaces) {
            entry.centroid = Xyz(e.point);
            entry.area_mm2 = e.area;
            entry.normal = Xyz(e.normal);
            if (const auto rc = Measure::SignedMinCurvatureRadiusAt(
                    bodies[e.body], e.index)) {
              entry.min_curvature_radius_mm = std::abs(*rc);
              entry.min_curvature_radius_signed_mm = *rc;
            }
          } else {
            entry.midpoint = Xyz(e.point);
            entry.length_mm = e.length;
            if (const auto theta = probeOf(e.body).Dihedral(e.index))
              entry.dihedral_deg = glm::degrees(*theta);
            if (const auto tol =
                    Measure::EdgeToleranceAt(bodies[e.body], e.index))
              entry.tolerance_mm = *tol;
          }
          if (e.hasRadius)
            entry.radius = e.radius;
          if (e.hasAxis)
            entry.axis = Xyz(e.axis);
          if (e.name != nullptr)
            entry.element = *e.name;
          if (blendMeasures && !wantFaces)
            BlendMeasuresOf(bodies[e.body], probeOf(e.body), e.index, entry);
        });
    out.count = count;
    out.truncated = count > maxResults;
    if (p.contains("expected_count")) {
      const size_t expected = p.at("expected_count").get<size_t>();
      out.expected_count = expected;
      out.ok = count == expected;
    }
    return remote::Answer(out);
  }
  if (m == "compare_geometry") {
    // V4: boolean-diff similarity, the numeric "same shape?" oracle. The
    // REFERENCE (A) is the golden file when given, else body/occurrence `a`;
    // the CANDIDATE (B) is the active doc, else `b`. Metrics are arithmetic
    // over vol(A), vol(B), vol(A∩B); the verdict strings are what makes
    // them actionable for an agent.
    const auto bodiesOfDoc = [&]() -> std::vector<Body> {
      if (doc != nullptr)
        return doc->GetBodies();
      std::vector<Body> placed;
      if (state.assembly) {
        // A5: leaf parts of the whole tree, placed.
        for (const assembly::FlatInstance& inst :
             ui::FlattenActiveAssembly(state)) {
          if (!inst.visible || (inst.part && inst.part->IsReference()))
            continue;
          for (const Body& b : inst.part->GetBodies()) {
            if (b.reference)
              continue;
            Body nb;
            nb = PlacedBody(b, inst.world);
            placed.push_back(std::move(nb));
          }
        }
      }
      return placed;
    };
    const auto loadGolden = [](const std::string& path) -> std::vector<Body> {
      std::vector<Body> out;
      const auto ext = std::filesystem::path(path).extension().string();
      if (ext == ".brep" || ext == ".brp") {
        CADShape s;
        if (!CADKernel::Instance().LoadBREP(path, s))
          throw std::runtime_error("cannot read BREP " + path);
        // export_brep writes a part's bodies as a compound: one body each
        // here, as STEP's products are, or where two overlap is counted
        // twice. A file with a face outside any solid stays one shape.
        const bool solidsOnly =
            !TopExp_Explorer(s.GetShape(), TopAbs_FACE, TopAbs_SOLID).More();
        for (CADShape& one :
             solidsOnly ? s.SplitSolids() : std::vector<CADShape>{s})
          out.emplace_back().shape = std::move(one);
      } else {
        std::vector<CADShape> shapes;
        if (!CADKernel::Instance().LoadSTEP(path, shapes) || shapes.empty())
          throw std::runtime_error("cannot read STEP " + path);
        for (CADShape& s : shapes) {
          Body b;
          b.shape = s;
          out.push_back(std::move(b));
        }
      }
      return out;
    };
    std::vector<Body> refA, candB;
    if (p.contains("golden_path")) {
      refA = loadGolden(p.at("golden_path").get<std::string>());
      candB = bodiesOfDoc();
    } else if (doc != nullptr) {
      // Without a golden_path the call compares {a, b}.
      // rpc-params: a, b
      const auto& bodies = doc->GetBodies();
      const int ia = IntParam(p.at("a"), "a"), ib = IntParam(p.at("b"), "b");
      if (ia < 0 || ib < 0 || ia >= static_cast<int>(bodies.size()) ||
          ib >= static_cast<int>(bodies.size()))
        throw std::runtime_error(IndexError(
            "body", ia < 0 || ia >= static_cast<int>(bodies.size()) ? ia : ib,
            bodies.size(), "get_state lists bodies"));
      refA.emplace_back().shape = bodies[ia].shape;
      candB.emplace_back().shape = bodies[ib].shape;
    } else if (state.assembly) {
      const auto occBodies = [&](const json& v) {
        const Occurrence* found = nullptr;
        if (v.is_string()) {
          found = UniqueNamed(
              state.assembly->GetOccurrences(), v.get<std::string>(),
              "compare_geometry",
              [](const Occurrence& x) -> const std::string& { return x.name; },
              [](const Occurrence& x) { return x.id; });
        } else {
          found = state.assembly->FindById(v.get<uint64_t>());
        }
        if (found == nullptr)
          throw std::runtime_error("occurrence " + v.dump() + " not found");
        const Document* pd = ui::OccurrencePartDoc(state, *found);
        if (pd == nullptr)
          throw std::runtime_error("occurrence part document is missing");
        std::vector<Body> placed;
        const glm::dmat4 xf = ui::OccurrenceMatrix(*found);
        for (const Body& b : pd->GetBodies()) {
          if (b.reference)
            continue;
          Body nb;
          nb = PlacedBody(b, xf);
          placed.push_back(std::move(nb));
        }
        return placed;
      };
      refA = occBodies(p.at("a"));
      candB = occBodies(p.at("b"));
    }
    if (refA.empty() || candB.empty())
      throw std::runtime_error("compare_geometry needs {golden_path} or "
                               "{a, b} with geometry on both sides");
    CADShape missingShape, extraShape;
    // `materialize` draws the delta on the model instead of only measuring
    // it: one screenshot then answers WHERE it differs, which no similarity
    // number can. It needs the same two solids the *_path exports do.
    const bool materialize = p.value("materialize", false);
    const bool wantMissing = p.contains("missing_path") || materialize;
    const bool wantExtra = p.contains("extra_path") || materialize;
    // Every refusal before the first file is written. The overlay is drawn
    // in the ACTIVE PART's coordinate space, so it needs a part tab to be
    // drawn on (refusing beats an overlay floating somewhere plausible and
    // wrong); and both paths are read here rather than each between the
    // writes, so a bad second path cannot leave the first file behind a
    // refused call.
    if (materialize && doc == nullptr)
      throw std::runtime_error(
          "materialize needs a part tab — the delta is drawn in the active "
          "part's coordinate space");
    std::optional<std::string> missingPath, extraPath;
    if (p.contains("missing_path"))
      missingPath = p.at("missing_path").get<std::string>();
    if (p.contains("extra_path"))
      extraPath = p.at("extra_path").get<std::string>();
    // Both targets checked before either is written: a good missing_path
    // and a directory for extra_path wrote the first file and then refused.
    for (const auto* target : {&missingPath, &extraPath})
      if (std::string why;
          *target && !DocumentIO::AtomicTargetOk(**target, &why))
        throw std::runtime_error("compare_geometry: " + why);
    // `align`: put the candidate's centre of mass on the reference's before
    // the boolean, and answer about the SHAPE rather than about where it
    // happens to be. Without it a re-drawn port tube whose volume matched
    // its reference to four figures scored an IoU of 0.333, because the
    // reference sits where the cabinet puts it (z -1012..-762) and the part
    // is built about its own origin 900 mm away. Opt-in, because a golden
    // taken AT a position is a real thing to check and this would hide it;
    // `center_offset` still reports how far it moved.
    // Which metrics to compute. The overlap ones — IoU, dice, precision,
    // recall and the diff solids — cost three OCC booleans, which on a part
    // carrying toroidal fillets is SECONDS (13.2 s for one brace of the
    // smart speaker, 0.03 s for a tube with none). A caller reading
    // volume_ratio should not pay for them
    // (docs/inspect/README.md#comparing-against-a-reference).
    const std::string metrics = p.value("metrics", std::string("all"));
    if (metrics != "all" && metrics != "volume")
      throw std::runtime_error("unknown metrics '" + metrics +
                               "': accepted are \"all\" (the default — adds "
                               "iou/dice/precision/recall and the diff "
                               "solids, at the price of three booleans) and "
                               "\"volume\" (size, placement and topology)");
    const bool wantOverlap = metrics == "all";
    if (!wantOverlap &&
        (wantMissing || wantExtra || p.value("materialize", false)))
      throw std::runtime_error(
          "metrics \"volume\" computes no diff solids, so missing_path, "
          "extra_path and materialize have nothing to write — ask for "
          "metrics \"all\"");

    glm::dmat4 alignB(1.0);
    if (p.value("align", false)) {
      // Centres of mass only — the probe never needed the booleans.
      const auto probe = Measure::CompareBodySets(
          refA, glm::dmat4(1.0), candB, glm::dmat4(1.0), nullptr, nullptr,
          /*overlap=*/false);
      if (probe)
        alignB = glm::translate(glm::dmat4(1.0), glm::dvec3(probe->comA) -
                                                     glm::dvec3(probe->comB));
    }
    const auto c = Measure::CompareBodySets(
        refA, glm::dmat4(1.0), candB, alignB,
        wantMissing ? &missingShape : nullptr,
        wantExtra ? &extraShape : nullptr, wantOverlap);
    if (!c)
      throw std::runtime_error(
          "compare failed — an OpenCASCADE boolean threw, usually on an "
          "invalid or empty body; run check_geometry on both sides");

    const double unionV = c->volumeA + c->volumeB - c->common;
    const double iou = unionV > 1e-9 ? c->common / unionV : 0.0;
    const double dice = (c->volumeA + c->volumeB) > 1e-9
                            ? 2.0 * c->common / (c->volumeA + c->volumeB)
                            : 0.0;
    const double precision = c->volumeB > 1e-9 ? c->common / c->volumeB : 0.0;
    const double recall = c->volumeA > 1e-9 ? c->common / c->volumeA : 0.0;
    const double volumeRatio =
        c->volumeA > 1e-9 ? c->volumeB / c->volumeA : 0.0;
    const double centerOffset =
        glm::length(glm::dvec3(c->comA) - glm::dvec3(c->comB));
    const auto boxVol = [](const glm::dvec3& mn, const glm::dvec3& mx) {
      const glm::dvec3 d = glm::max(mx - mn, glm::dvec3(0.0));
      return double(d.x) * d.y * d.z;
    };
    const glm::dvec3 imn = glm::max(c->minA, c->minB);
    const glm::dvec3 imx = glm::min(c->maxA, c->maxB);
    const double boxInter = boxVol(imn, imx);
    const double boxUnion =
        boxVol(c->minA, c->maxA) + boxVol(c->minB, c->maxB) - boxInter;
    const double bboxIou = boxUnion > 1e-9 ? boxInter / boxUnion : 0.0;

    std::vector<std::string> verdicts;
    // Room for the longest sentence below: at 160 the census line lost its
    // ending ("...to compare the SHAPES") whenever the round-trip note was on.
    char buf[320];
    // A shape verdict needs the overlap. Without it this says what it CAN
    // support — size, placement, topology — and never "match", which only a
    // boolean can earn.
    if (!wantOverlap) {
      // The census is stated, not judged. It separates a shape faked at the
      // right volume (a frustum of stacked discs is cylinder:6 plane:7
      // against cone:1 plane:2 —
      // docs/inspect/README.md#comparing-against-a-reference), but a difference
      // is not by itself a difference of SHAPE: a STEP round-trip splits faces,
      // and this project's ring brace comes back 95/223 against the export's
      // 45/171 at an IoU of 0.991.
      snprintf(buf, sizeof buf,
               "size and placement only (metrics \"volume\"): census "
               "%d faces / %d edges against %d / %d%s — ask for metrics "
               "\"all\" to compare the SHAPES",
               c->facesB, c->edgesB, c->facesA, c->edgesA,
               (c->facesA == c->facesB && c->edgesA == c->edgesB)
                   ? " (the same)"
                   : " (a round trip splits faces; not a verdict)");
      verdicts.push_back(buf);
    } else if (iou > 0.99)
      verdicts.push_back("identical within tolerance");
    else if (iou > 0.95)
      verdicts.push_back("excellent match");
    else if (iou > 0.8)
      verdicts.push_back("good match");
    else if (iou > 0.5)
      verdicts.push_back("partial match");
    else
      verdicts.push_back("poor match");
    if (wantOverlap && precision < recall - 0.05) {
      snprintf(buf, sizeof buf,
               "over-generating: %.1f%% of the candidate is extra geometry",
               (1.0 - precision) * 100.0);
      verdicts.push_back(buf);
    } else if (wantOverlap && recall < precision - 0.05) {
      snprintf(buf, sizeof buf,
               "under-generating: %.1f%% of the reference is missing",
               (1.0 - recall) * 100.0);
      verdicts.push_back(buf);
    }
    if (volumeRatio > 1e-9 && (volumeRatio < 0.95 || volumeRatio > 1.05)) {
      snprintf(buf, sizeof buf, "%s by %.1f%%",
               volumeRatio < 1.0 ? "undersized" : "oversized",
               std::abs(1.0 - volumeRatio) * 100.0);
      verdicts.push_back(buf);
    }
    if (centerOffset > 1.0) {
      snprintf(buf, sizeof buf, "center of mass offset by %.1f mm",
               centerOffset);
      verdicts.push_back(buf);
    }

    // The overlap metrics are OMITTED in volume mode rather than reported as
    // zero: an iou of 0 means "these do not overlap at all", which is the
    // opposite of "not measured". `metrics` says which mode produced this.
    CompareGeometryAnswer out;
    out.metrics = metrics;
    out.volume_ratio = volumeRatio;
    out.center_offset = centerOffset;
    out.bbox_iou = bboxIou;
    out.volume_reference = c->volumeA;
    out.volume_candidate = c->volumeB;
    out.surface_reference = c->surfaceA;
    out.surface_candidate = c->surfaceB;
    out.faces = CompareCensus{c->facesA, c->facesB};
    out.edges = CompareCensus{c->edgesA, c->edgesB};
    out.verdicts = verdicts;
    // An uncertain volume says so beside the volumes it compares.
    {
      std::vector<std::string> warnings;
      for (const auto& [who, v, vu, area, au, faces] :
           {std::tuple{"the reference", c->volumeA, c->volumeUncertaintyA,
                       c->surfaceA, c->surfaceUncertaintyA, &c->unconvergedA},
            std::tuple{"the candidate", c->volumeB, c->volumeUncertaintyB,
                       c->surfaceB, c->surfaceUncertaintyB, &c->unconvergedB}})
        if (std::string w =
                UncertainFigureWarning(who, v, vu, area, au, *faces);
            !w.empty())
          warnings.push_back(std::move(w));
      if (!warnings.empty())
        out.warnings = std::move(warnings);
    }
    if (wantOverlap) {
      out.iou = iou;
      out.dice = dice;
      out.precision = precision;
      out.recall = recall;
      out.volume_common = c->common;
      out.volume_missing = c->missing;
      out.volume_extra = c->extra;
    }
    {
      // A boolean diff on the real B-Rep, so VERIFIED — but the claim it
      // supports is "these are the same shape", and that is a judgement with
      // a threshold in it. The threshold is named in the note rather than
      // hidden in a verdict string, so a caller can disagree with it.
      receipt::Receipt receipt;
      constexpr double kSame = 0.999; // IoU at which we call it the same shape
      if (wantOverlap) {
        const receipt::Oracle oracle{"designer/boolean-diff", "1"};
        receipt::Claim same(
            "the candidate is the same shape as the reference", oracle,
            iou >= kSame ? receipt::Verdict::Pass : receipt::Verdict::Fail);
        same.basis = receipt::Basis::Verified;
        same.value = iou;
        same.unit = "IoU";
        same.note = "vol(A and B) / vol(A or B) on the exact solids, called "
                    "the same at " +
                    std::to_string(kSame) +
                    "; the `verdicts` strings say which way it differs";
        receipt.Add(std::move(same));
      } else {
        // No boolean ran, so the SHAPE claim cannot be made — and making it
        // from an unmeasured IoU of zero would fail every comparison that
        // asked for less. Claim what was measured instead.
        const receipt::Oracle oracle{"designer/volume-ratio", "1"};
        constexpr double kTol = 0.001; // 0.1% either way
        receipt::Claim sized(
            "the candidate has the same volume as the reference", oracle,
            std::abs(1.0 - volumeRatio) <= kTol ? receipt::Verdict::Pass
                                                : receipt::Verdict::Fail);
        sized.basis = receipt::Basis::Verified;
        sized.value = volumeRatio;
        sized.unit = "ratio";
        sized.note = "vol(B) / vol(A) on the exact solids. This is NOT a "
                     "shape check — two different shapes can share a volume "
                     "— and metrics \"volume\" ran no boolean; ask for "
                     "metrics \"all\" for that claim";
        receipt.Add(std::move(sized));
      }
      out.receipt = ReceiptOf(receipt);
    }
    if (missingPath) {
      if (!CADKernel::Instance().SaveBREP(*missingPath, missingShape))
        throw std::runtime_error("cannot write " + *missingPath +
                                 " — does the parent directory exist?");
      out.missing_path = *missingPath;
    }
    if (extraPath) {
      if (!CADKernel::Instance().SaveBREP(*extraPath, extraShape))
        throw std::runtime_error("cannot write " + *extraPath +
                                 " — does the parent directory exist?");
      out.extra_path = *extraPath;
    }
    if (materialize) {
      snprintf(buf, sizeof buf,
               "iou %.3f — %.0f mm³ missing (red), %.0f mm³ extra (green)", iou,
               c->missing, c->extra);
      ui::SetGeometryDelta(state, missingShape, extraShape, buf);
      // Say whether it will actually be SEEN: a --headless instance has no
      // renderer until something asks for pixels (and this call does not),
      // and "materialized: true" over an invisible overlay is the kind of
      // half-truth that costs an agent a debugging round.
      out.materialized = static_cast<bool>(state.meshRenderer);
      if (!state.meshRenderer)
        out.note = "delta recorded, but this instance has no renderer up "
                   "to draw it on — a screenshot starts one and draws it";
    }
    return remote::Answer(out);
  }
  if (m == "clear_geometry_delta") {
    // The off-switch for materialize. Separate from compare_geometry because
    // an agent that wants the plain model back should not have to run a
    // comparison to get it.
    ui::ClearGeometryDelta(state);
    return remote::Answer(GeometryDeltaCleared{true});
  }
  if (m == "mass_properties") {
    // Volume, surface area, center of mass, and inertia (about the CoM) per
    // body, plus a document total. Mass assumes model units are millimetres:
    // grams = density[kg/m^3] * volume[mm^3] * 1e-6; bodies without an
    // assigned material report mass null (density unknown), and so does the
    // total if any contributor is unknown. params: {body?: index}
    //
    // On an ASSEMBLY tab there is no part doc: aggregate every visible,
    // non-suppressed occurrence's part mass in WORLD space (each part's CoM
    // carried through its solved occurrence transform — the same placement the
    // interference/BOM paths use). The reply's `bodies` array carries one row
    // per occurrence; `total` is the combined world mass/volume/CoM.
    // An explicit `part` reads THAT part, from any tab and without switching
    // to one — the assembly aggregate below is what you get when you ask from
    // an assembly tab and name no part (W2).
    Document* massDoc = doc;
    // `part` naming an ASSEMBLY (by name or slot id) weighs that assembly
    // as its own tab would, without switching to it.
    const AssemblyDocument* asmTarget = nullptr;
    if (p.contains("part")) {
      ui::EnsureParts(state);
      const json& pp = p.at("part");
      for (const auto& slot : state.parts) {
        if (slot.kind != ui::DocKind::Assembly)
          continue;
        const bool named = pp.is_string() && slot.name == pp.get<std::string>();
        const bool byId = (pp.is_number_unsigned() || pp.is_number_integer()) &&
                          pp.get<int64_t>() >= 0 &&
                          slot.id == pp.get<uint64_t>();
        if (named || byId)
          asmTarget = ui::AssemblyDocById(state, slot.id);
      }
      massDoc = asmTarget != nullptr ? nullptr
                                     : ResolvePartParam(state, p.at("part"));
    }
    if (massDoc == nullptr && (asmTarget != nullptr || state.assembly)) {
      const AssemblyDocument& weighed =
          asmTarget != nullptr ? *asmTarget : *state.assembly;
      const assembly::PartResolver resolve = ui::PartResolverFor(state);
      // Laid up as the BOM weighs it (docs/simulation/README.md
      // #laid-up-mass).
      // The mass items with it, unless asked for the modelled design alone
      // (docs/assemblies/README.md#mass-items).
      assembly::MassOptions options;
      options.items = p.value("items", true);
      // A selection (docs/assemblies/README.md#mass-groups), checked before
      // anything is weighed.
      std::optional<std::vector<std::vector<uint64_t>>> selected;
      std::vector<std::vector<uint64_t>> excepted;
      if (p.contains("occurrences"))
        selected =
            SelectionChains(state, weighed, p.at("occurrences"), "occurrences");
      if (p.contains("excluding"))
        excepted =
            SelectionChains(state, weighed, p.at("excluding"), "excluding");
      const assembly::AssemblyMass am = assembly::MassProperties(
          weighed, resolve, ui::AssemblyResolverFor(state),
          ui::LaidUpResolverFor(state), options);
      const auto flat =
          assembly::Flatten(weighed, resolve, ui::AssemblyResolverFor(state));
      // Each occurrence's printed estimate, by its leaf: MassProperties
      // weighs the visible leaves in Flatten's order, skipping the ones it
      // could not measure, and names each by its path.
      std::vector<const assembly::FlatInstance*> leafOf(am.occurrences.size(),
                                                        nullptr);
      if (flat) {
        size_t k = 0;
        for (const assembly::FlatInstance& inst : *flat)
          if (inst.visible && (!inst.part || !inst.part->IsReference()) &&
              k < am.occurrences.size() && am.occurrences[k].name == inst.path)
            leafOf[k++] = &inst;
      }
      // As built: a printed part's occurrence by its printed estimate, any
      // other by its solid (docs/tolerances/README.md#printed-mass).
      std::vector<assembly::PointInertia> built;
      std::vector<std::string> printedNames, solidNames;
      std::string builtWhy;
      std::map<std::string, double> builtBySource; // as built, by source
      bool anyPrinted = false;
      std::vector<MassOccurrence> rows;
      for (size_t k = 0; k < am.occurrences.size(); k++) {
        const assembly::OccurrenceMass& om = am.occurrences[k];
        MassOccurrence& entry = rows.emplace_back();
        entry.occurrence = om.occurrenceId;
        entry.name = om.name;
        entry.part_id = om.partId;
        entry.volume_mm3 = om.volume;
        entry.center_of_mass_mm = Xyz(om.centerOfMass);
        if (om.massKnown)
          entry.mass_g.emplace(om.massG);
        entry.center_of_mass_from = om.massKnown ? "mass" : "volume";
        if (!om.overridden.empty())
          entry.overridden = om.overridden; // weighed by their override
        if (!om.laidUp.empty())
          entry.laid_up = om.laidUp; // weighed as a simulation lays up
        if (om.massKnown)
          entry.inertia_g_mm2 = Mat3Of(om.inertiaGmm2);
        else
          entry.inertia_why = "its mass is unknown (a body with no "
                              "material)";
        // The leaf's printed bodies, summed in the part's frame.
        std::vector<assembly::PointInertia> bodies;
        std::string why;
        bool printedPart = false;
        if (const assembly::FlatInstance* inst = leafOf[k]) {
          std::string err;
          const auto mass =
              Measure::MassOfPart(*inst->part, &err, inst->material);
          size_t i = 0;
          for (const Body& b : inst->part->GetBodies()) {
            if (b.reference)
              continue;
            const Measure::BodyMass* bm =
                mass && i < mass->bodies.size() ? &mass->bodies[i] : nullptr;
            i++;
            const std::optional<MassPrintedBody> pr = PrintedBodyMassOf(
                state, *inst->part, b, bm && bm->massKnown ? bm->density : 0.0);
            if (!pr)
              continue;
            printedPart = true;
            if (!pr->mass_g || !*pr->mass_g) {
              why = pr->why.value_or("its filament's density is unknown");
              continue;
            }
            const double g = **pr->mass_g;
            const double v = *pr->volume_mm3;
            const std::array<double, 3>& c = *pr->center_of_mass_mm;
            const Mat3Rows& in = *pr->inertia;
            glm::dmat3 own(0.0);
            for (int r = 0; r < 3; r++)
              for (int col = 0; col < 3; col++)
                own[col][r] = in[r][col] * (v > 0 ? g / v : 0.0);
            bodies.push_back({g, {c[0], c[1], c[2]}, own});
          }
          if (printedPart && why.empty()) {
            double g = 0.0;
            glm::dvec3 moment(0.0);
            for (const auto& b : bodies) {
              g += b.massG;
              moment += b.massG * b.centre;
            }
            const glm::dvec3 local = g > 0.0 ? moment / g : glm::dvec3(0.0);
            const glm::dmat3 rot(inst->world);
            const glm::dmat3 I = rot * assembly::InertiaAbout(bodies, local) *
                                 glm::transpose(rot) * om.spreadFactor;
            const glm::dvec3 world =
                glm::dvec3(inst->world * glm::dvec4(local, 1.0));
            // A spread mass item carried by this leaf scales what it
            // weighs printed too.
            g *= om.spreadFactor;
            MassPrintedTotal& printed = entry.printed.emplace();
            printed.mass_g = g;
            printed.center_of_mass_mm = Xyz(world);
            printed.estimate = true;
            built.push_back({g, world, I});
            builtBySource["printed"] += g;
          } else if (printedPart) {
            entry.printed.emplace().why = why;
          }
        }
        if (printedPart) {
          anyPrinted = true;
          entry.mass_from = "printed";
          printedNames.push_back(om.name);
          if (!why.empty() && builtWhy.empty())
            builtWhy = om.name + ": " + why;
        } else {
          entry.mass_from = "solid";
          solidNames.push_back(om.name);
          if (om.massKnown) {
            built.push_back({om.massG, om.centerOfMass, om.inertiaGmm2});
            for (const auto& [key, g] : om.bySource)
              builtBySource[key] += g;
          } else if (builtWhy.empty())
            builtWhy = om.name + ": its solid mass is unknown (a body with "
                                 "no material)";
        }
      }
      // The mass items at a point weigh the same printed or solid.
      std::vector<MassItemRow> itemRows;
      for (const assembly::ItemMass& im : am.items) {
        MassItemRow& row = itemRows.emplace_back();
        row.id = im.id;
        row.name = im.name;
        if (!im.path.empty())
          row.path = im.path;
        row.mass_g = im.massG;
        row.basis = MassBasisName(im.basis);
        if (!im.note.empty())
          row.note = im.note;
        row.place = im.place;
        if (im.resolved && !im.hidden)
          row.center_of_mass_mm = Xyz(im.centerOfMass);
        if (im.place == "spread" && im.resolved && !im.hidden)
          row.factor = im.factor;
        if (im.hidden)
          row.hidden = true;
        if (!im.resolved)
          row.why = im.why;
        if (im.resolved && !im.hidden && im.place != "spread") {
          built.push_back({im.massG, im.centerOfMass, im.inertiaGmm2});
          builtBySource[MassBasisName(im.basis)] += im.massG;
        } else if (!im.resolved && builtWhy.empty()) {
          builtWhy = "mass item '" + im.name + "': " + im.why;
        }
      }
      // Everything weighed, together: every visible leaf where the solve
      // put it.
      Bnd_Box all;
      std::vector<Measure::BoxPiece> pieces; // and along its own axes
      if (flat)
        for (const assembly::FlatInstance& inst : *flat)
          if (inst.visible && inst.part != nullptr) {
            AddMeasuredBox(all, inst.part->GetBodies(), inst.world);
            const auto mass =
                Measure::MassOfPart(*inst.part, nullptr, inst.material);
            if (!mass)
              continue;
            size_t i = 0;
            for (const Body& b : inst.part->GetBodies()) {
              if (b.reference)
                continue;
              if (i < mass->bodies.size())
                pieces.push_back(
                    Measure::PieceOf(b, mass->bodies[i], inst.world));
              i++;
            }
          }
      MassProperties answer;
      answer.occurrences = std::move(rows);
      answer.bbox_mm = BoxOf(all);
      answer.obox_mm = OrientedBoxOf(pieces);
      MassTotal& total = answer.total;
      total.volume_mm3 = am.volume;
      total.center_of_mass_mm = Xyz(am.centerOfMass);
      total.center_of_mass_from = am.massKnown ? "mass" : "volume";
      if (am.massKnown)
        total.mass_g.emplace(am.massG);
      if (!am.overridden.empty())
        total.overridden = am.overridden;
      if (!am.laidUp.empty())
        total.laid_up = am.laidUp;
      if (am.massKnown)
        total.by_source = am.bySource;
      // The solid total's inertia about that centre of mass: each
      // occurrence's own carried there (parallel axis).
      if (am.massKnown) {
        total.inertia_g_mm2 = Mat3Of(am.inertiaGmm2);
      } else {
        std::string why;
        for (const assembly::OccurrenceMass& om : am.occurrences)
          if (!om.massKnown) {
            why = om.name + ": its mass is unknown (a body with no material)";
            break;
          }
        if (why.empty() && !am.skipped.empty())
          why = am.skipped.front() + " could not be weighed";
        if (why.empty() && !am.unknown.empty())
          why = "mass item " + am.unknown.front();
        total.inertia_why = why;
      }
      if (anyPrinted) {
        MassPrintedTotal& tp = total.printed.emplace();
        tp.printed = printedNames;
        tp.solid = solidNames;
        if (builtWhy.empty()) {
          double g = 0.0;
          glm::dvec3 moment(0.0);
          for (const auto& b : built) {
            g += b.massG;
            moment += b.massG * b.centre;
          }
          const glm::dvec3 c = g > 0.0 ? moment / g : glm::dvec3(0.0);
          tp.mass_g = g;
          tp.center_of_mass_mm = Xyz(c);
          tp.inertia_g_mm2 = Mat3Of(assembly::InertiaAbout(built, c));
          tp.estimate = true;
          tp.by_source = builtBySource;
        } else {
          tp.why = builtWhy;
        }
      }
      if (!am.skipped.empty())
        answer.skipped = am.skipped;
      if (options.items && !itemRows.empty())
        answer.items = std::move(itemRows);
      // The groups, and what none holds: they sum to the total. A member
      // that is gone makes its group's mass unknown rather than smaller.
      if (!weighed.GetMassGroups().empty()) {
        const std::vector<assembly::MassShare> shares =
            assembly::GroupShares(am, weighed.GetMassGroups());
        std::vector<MassShareRow> groupRows;
        for (size_t g = 0; g < shares.size(); g++) {
          assembly::MassShare sh = shares[g];
          const std::vector<MassGroup>& groupsHeld = weighed.GetMassGroups();
          if (g < groupsHeld.size())
            for (const MassGroupMember& mem : groupsHeld[g].members) {
              std::string why;
              const bool there =
                  mem.item != 0
                      ? weighed.FindMassItemById(mem.item) != nullptr
                      : ui::OccurrenceAtChain(state, weighed, mem.occurrence,
                                              &why) != nullptr;
              if (!there) {
                if (mem.item != 0)
                  why = "mass item " + std::to_string(mem.item) + " is gone";
                sh.massKnown = false;
                sh.unknown.push_back(why);
              }
            }
          MassShareRow row = ShareRowOf(am, sh);
          if (g < weighed.GetMassGroups().size()) {
            row.id = weighed.GetMassGroups()[g].id;
            groupRows.push_back(std::move(row));
          } else {
            answer.ungrouped = std::move(row);
          }
        }
        answer.groups = std::move(groupRows);
      }
      if (selected || !excepted.empty()) {
        const auto take = [&](const std::vector<uint64_t>& chain) {
          if (chain.empty())
            return !selected; // an item at a point of the top: all only
          for (const auto& e : excepted)
            if (assembly::ChainUnder(chain, e))
              return false;
          if (!selected)
            return true;
          for (const auto& c : *selected)
            if (assembly::ChainUnder(chain, c))
              return true;
          return false;
        };
        answer.selection = ShareRowOf(
            am, assembly::ShareOf(
                    am, "selection", take, [&](const assembly::ItemMass& im) {
                      return take(!im.on.empty() ? im.on : im.via);
                    }));
      }
      if (!am.unknown.empty())
        total.unknown = am.unknown;
      return remote::Answer(answer);
    }
    const auto& bodies = RequirePartDoc(massDoc, "mass_properties").GetBodies();
    const int only = p.value("body", -1);
    if (only >= static_cast<int>(bodies.size()))
      throw std::runtime_error(IndexError("body", p.value("body", -1),
                                          bodies.size(),
                                          "get_state lists bodies"));
    // The math is shared with the BOM (A4): Measure::MassOfBodies. A single
    // body's Body copy is cheap (the shape is a refcounted OCC handle).
    std::vector<Body> subset;
    if (only >= 0)
      subset.push_back(bodies[only]);
    // The function a requirement's mass and a design sweep's point read
    // (core/PartMeasures.h), so the three agree by construction.
    // Laid up as the BOM weighs it (docs/simulation/README.md#laid-up-mass),
    // by index in the list weighed.
    Measure::LaidUpBodies laid = ui::LaidUpOf(state, *massDoc);
    const Measure::LaidUpBodies laidAll = laid;
    if (only >= 0) {
      Measure::LaidUpBodies one;
      if (const auto it = laid.find(static_cast<size_t>(only));
          it != laid.end())
        one.emplace(0, it->second);
      laid = std::move(one);
    }
    if (massDoc->IsReference())
      throw std::runtime_error(
          "this is a reference part, which weighs nothing; call "
          "set_part_reference {reference: false} to weigh it");
    // The part's mass (set_part_mass), shared among its bodies: one body
    // asked for is its share of the whole part's reading.
    std::string shareWhy;
    const std::optional<Measure::PartShare> share =
        Measure::PartShareOf(*massDoc, &shareWhy);
    if (!shareWhy.empty())
      throw std::runtime_error("mass_properties: " + shareWhy);
    std::optional<Measure::DocumentMass> mass;
    if (only >= 0 && share && !bodies[only].reference) {
      const Measure::DocumentMass all =
          partmeasure::MassOf(bodies, &laidAll, &*share);
      size_t at = 0;
      for (int k = 0; k < only; k++)
        at += bodies[k].reference ? 0 : 1;
      mass = Measure::OnlyBody(all, at);
    } else {
      mass = partmeasure::MassOf(only >= 0 ? subset : bodies, &laid,
                                 share ? &*share : nullptr);
    }
    // The bodies MassOfBodies weighed, in its order (it skips references),
    // and each one's index among the part's bodies: a reference body before
    // a real one shifts every row after it.
    std::vector<const Body*> weighed;
    std::vector<size_t> weighedIndex;
    for (size_t k = 0; k < bodies.size(); k++) {
      if (only >= 0 && k != static_cast<size_t>(only))
        continue;
      if (!bodies[k].reference) {
        weighed.push_back(&bodies[k]);
        weighedIndex.push_back(k);
      }
    }
    double printedG = 0.0;
    glm::dvec3 printedMoment(0.0);
    std::string printedWhy;
    bool anyPrinted = false;
    std::vector<MassBody> out;
    std::vector<std::string> warnings;
    std::vector<Measure::BoxPiece> pieces; // every body weighed
    for (size_t i = 0; i < mass->bodies.size(); i++) {
      const Measure::BodyMass& bm = mass->bodies[i];
      const size_t which = i < weighedIndex.size() ? weighedIndex[i] : i;
      MassBody& entry = out.emplace_back();
      entry.body = which;
      entry.name = bm.name;
      entry.volume_mm3 = bm.volume;
      entry.surface_area_mm2 = bm.surfaceArea;
      entry.center_of_mass_mm = Xyz(bm.centerOfMass);
      for (int r = 0; r < 3; r++)
        entry.inertia[r] = {bm.inertia[r][0], bm.inertia[r][1],
                            bm.inertia[r][2]};
      entry.material = bm.material;
      // How far the two figures can be off, where that is not zero: a body
      // with a face the fixed rule can get wrong.
      if (bm.volumeUncertainty > 0.0)
        entry.volume_uncertainty_mm3 = bm.volumeUncertainty;
      if (bm.areaUncertainty > 0.0)
        entry.area_uncertainty_mm2 = bm.areaUncertainty;
      if (std::string w = UncertainFigureWarning(
              "body " + std::to_string(which) + " '" + bm.name + "'", bm.volume,
              bm.volumeUncertainty, bm.surfaceArea, bm.areaUncertainty,
              bm.unconvergedFaces);
          !w.empty())
        warnings.push_back(std::move(w));
      // The MEASURED box, evaluated off the surfaces rather than bounded by
      // their control points -- the same box get_state and the digest
      // report, memoized on the shape. (`which` is always one of `bodies`:
      // it is the index of a body weighed.)
      if (which < bodies.size()) {
        glm::dvec3 bmin, bmax;
        BodyBounds(bodies[which], bmin, bmax, /*tight=*/true);
        entry.bbox_min = Xyz(bmin);
        entry.bbox_max = Xyz(bmax);
        // And the box along its own axes.
        pieces.push_back(Measure::PieceOf(bodies[which], bm));
        entry.obox_mm.emplace(OrientedBoxOf({pieces.back()}));
      }
      // Where the mass came from: the material, or the body's override
      // (set_mass_override), whose value is beside it.
      entry.mass_source = bm.massSource;
      if (bm.massSource == "laid_up") {
        MassLaidUp& lu = entry.laid_up.emplace();
        lu.simulation = bm.laidUpIn;
        if (bm.solidMassG > 0.0)
          lu.solid_mass_g = bm.solidMassG;
      } else if (bm.massSource != "material" && bm.massSource != "part_mass" &&
                 i < weighed.size()) {
        const MassOverride& mo = weighed[i]->massOverride;
        MassOverrideRow& o = entry.mass_override.emplace();
        o.density_kg_m3 = mo.densityKgM3;
        o.mass_g = mo.massG;
        o.basis = MassBasisName(mo.basis);
        if (!mo.note.empty())
          o.note = mo.note;
      }
      // Where a declared mass came from (unset where it does not say).
      if (bm.massSource != "material" && bm.massSource != "laid_up")
        entry.basis = MassBasisName(bm.basis);
      if (bm.massKnown) {
        entry.density = bm.density;
        entry.mass_g.emplace(bm.massG);
        entry.inertia_g_mm2 = Mat3Of(bm.inertiaGmm2);
      } else {
        entry.inertia_why = "no density: the body has no material "
                            "(set_material) and no mass override "
                            "(set_mass_override), so only the volume's "
                            "`inertia` (mm^5) is known";
      }
      // v181: what it weighs PRINTED (walls, shells, infill), beside the
      // solid; null for a part that is not printed.
      if (i < weighed.size()) {
        std::optional<MassPrintedBody> printed = PrintedBodyMassOf(
            state, *massDoc, *weighed[i], bm.massKnown ? bm.density : 0.0);
        if (printed) {
          if (printed->mass_g && *printed->mass_g) {
            printedG += **printed->mass_g;
            const std::array<double, 3>& c = *printed->center_of_mass_mm;
            printedMoment += **printed->mass_g * glm::dvec3(c[0], c[1], c[2]);
          } else {
            printedWhy = printed->why.value_or("a body's mass is unknown");
          }
          anyPrinted = true;
        }
        Nullable<MassPrintedBody>& slot = entry.printed.emplace();
        if (printed)
          slot = std::move(*printed);
      }
    }
    const glm::dvec3& com = mass->centerOfMass;
    // Every body measured, together (the reference ones weigh nothing and
    // are not in it).
    Bnd_Box all;
    AddMeasuredBox(all, only >= 0 ? subset : bodies, glm::dmat4(1.0));
    MassProperties answer;
    MassTotal& total = answer.total;
    total.volume_mm3 = mass->volume;
    total.center_of_mass_mm = Xyz(com);
    total.center_of_mass_from = mass->massKnown ? "mass" : "volume";
    if (mass->massKnown)
      total.mass_g.emplace(mass->massG);
    if (!mass->overridden.empty())
      total.overridden = mass->overridden; // weighed by their override
    if (!mass->laidUp.empty())
      total.laid_up = mass->laidUp; // weighed as a simulation lays up
    if (mass->massKnown)
      total.by_source = mass->bySource;
    if (const PartMass& pm = massDoc->GetPartMass(); pm.Any()) {
      MassPartMass& row = total.part_mass.emplace();
      row.mass_g = pm.massG;
      if (pm.fromSource) {
        row.from_source = true;
        row.catalogue_mass_g = massDoc->PartSource().catalogueMassG;
      }
      row.basis = MassBasisName(pm.basis);
      if (!pm.note.empty())
        row.note = pm.note;
    }
    if (mass->massKnown)
      total.inertia_g_mm2 = Mat3Of(mass->inertiaGmm2);
    else
      total.inertia_why = "a body has no material (set_material), so its "
                          "mass and the total's inertia are unknown";
    if (anyPrinted) {
      MassPrintedTotal& tp = total.printed.emplace();
      if (printedWhy.empty() && printedG > 0.0) {
        tp.mass_g = printedG;
        tp.center_of_mass_mm = Xyz(printedMoment / printedG);
        tp.estimate = true;
        tp.by_source = std::map<std::string, double>{{"printed", printedG}};
      } else {
        tp.why = printedWhy;
      }
    }
    answer.bodies = std::move(out);
    answer.bbox_mm = BoxOf(all);
    answer.obox_mm = OrientedBoxOf(pieces);
    if (!warnings.empty())
      answer.warnings = std::move(warnings);
    return remote::Answer(answer);
  }
  if (m == "check_geometry") {
    // B-Rep validity per body (OCC BRepCheck_Analyzer) — flags invalid faces/
    // edges/wires and the distinct reasons. Read-only; useful on imported STEP
    // and after booleans. params: {body?: index} (all bodies when omitted).
    //
    // `valid` is strictly "every EXISTING body is a valid B-Rep" — vacuously
    // true over zero bodies. The natural "did my model build?" probe is `ok`,
    // which also demands no feature errored; body_count exposes the vacuous
    // case ("valid over nothing") explicitly.
    Document& part = RequirePartDoc(doc, "check_geometry");
    const auto& bodies = part.GetBodies();
    const int only = p.value("body", -1);
    if (only >= static_cast<int>(bodies.size()))
      throw std::runtime_error(IndexError("body", p.value("body", -1),
                                          bodies.size(),
                                          "get_state lists bodies"));
    if (p.contains("deep") && !p.at("deep").is_boolean())
      throw std::runtime_error("deep must be a boolean");
    const bool deep = p.value("deep", false);
    GeometryCheck answer;
    bool allValid = true;
    bool deepChecked = true;
    std::vector<std::string> deepReasons;
    for (size_t i = 0; i < bodies.size(); i++) {
      if (only >= 0 && static_cast<int>(i) != only)
        continue;
      GeometryBodyCheck& row = answer.bodies.emplace_back();
      row.body = i;
      row.name = bodies[i].name;
      // A mesh body is checked as a mesh: well formed when it is
      // edge-manifold and consistently oriented. Open is not invalid -- a
      // scan arrives open -- and says so
      // (docs/interchange/README.md#mesh-bodies).
      if (bodies[i].IsMesh()) {
        const mesh::TriMesh& tm = *bodies[i].mesh;
        const bool wellFormed =
            tm.nonManifoldEdges == 0 && tm.flippedEdges == 0;
        if (tm.nonManifoldEdges)
          row.reasons.push_back(std::to_string(tm.nonManifoldEdges) +
                                " edges on three or more triangles");
        if (tm.flippedEdges)
          row.reasons.push_back(
              std::to_string(tm.flippedEdges) +
              " edges joining triangles facing opposite ways");
        allValid = allValid && wellFormed;
        row.valid = wellFormed;
        row.mesh = GeometryMeshCheck{tm.triangles.size(), tm.Closed(),
                                     tm.boundaryEdges};
        row.bad_faces = row.bad_edges = row.bad_wires = row.free_edges = 0;
        continue;
      }
      Measure::GeometryChecks checks;
      checks.tolerances = true;
      checks.deep = deep;
      const Measure::GeometryReport r =
          Measure::CheckGeometry(bodies[i].shape, checks);
      allValid = allValid && r.valid;
      row.valid = r.valid;
      row.bad_faces = r.badFaces;
      row.bad_edges = r.badEdges;
      row.bad_wires = r.badWires;
      row.free_edges = r.freeEdges;
      row.reasons = r.reasons;
      row.max_tolerance_mm = r.maxToleranceMm;
      std::vector<GeometryLooseTolerance>& loose = row.loose.emplace();
      for (const Measure::LooseTolerance& lt : r.loose) {
        GeometryLooseTolerance item;
        item.kind = lt.kind;
        if (lt.kind == "edge" && lt.index >= 0) {
          if (const std::string* en = bodies[i].elementMap.EdgeNameOf(lt.index))
            item.element = *en;
        }
        item.tolerance_mm = lt.toleranceMm;
        item.reach_mm = lt.reachMm;
        if (lt.vertexMm)
          item.vertex_mm = Xyz(*lt.vertexMm);
        const std::string* targetName =
            lt.targetKind == "face"
                ? bodies[i].elementMap.NameOf(lt.targetIndex)
                : bodies[i].elementMap.EdgeNameOf(lt.targetIndex);
        const std::string label =
            targetName ? *targetName : std::to_string(lt.targetIndex);
        char reasonBuf[256];
        std::snprintf(reasonBuf, sizeof reasonBuf,
                      "a tolerance of %.6g mm at (%.6g, %.6g, %.6g) reaches "
                      "%s '%s', which it does not bound",
                      lt.toleranceMm, lt.atMm.x, lt.atMm.y, lt.atMm.z,
                      lt.targetKind.c_str(), label.c_str());
        item.reason = reasonBuf;
        loose.push_back(std::move(item));
      }
      if (r.deep) {
        row.deep = GeometryDeepCheck{r.deep->checked, r.deep->reasons};
        deepChecked = deepChecked && r.deep->checked;
        for (const std::string& dr : r.deep->reasons) {
          if (std::find(deepReasons.begin(), deepReasons.end(), dr) ==
              deepReasons.end())
            deepReasons.push_back(dr);
        }
      }
    }
    if (deep)
      answer.deep = GeometryDeepCheck{deepChecked, deepReasons};
    answer.feature_errors = RegenSummaryOf(part).failed;
    const size_t errorCount = answer.feature_errors.size();
    answer.valid = allValid;
    answer.body_count = bodies.size();
    answer.ok = allValid && errorCount == 0;
    {
      // `valid` is vacuously true over zero bodies, which the comment above
      // has always said and the flag itself cannot. As a receipt it is a
      // claim that COULD NOT BE CHECKED rather than one that holds.
      receipt::Receipt r;
      const receipt::Oracle brep{"occ/BRepCheck_Analyzer",
                                 BuildInfo::KernelVersion()};
      const size_t examined = answer.bodies.size();
      if (examined == 0) {
        r.Unverifiable("every body is a valid B-Rep", brep,
                       "there are no bodies to check — `valid` is vacuously "
                       "true here, which is not the same as a part that built");
      } else {
        receipt::Claim c("every body is a valid B-Rep", brep,
                         allValid ? receipt::Verdict::Pass
                                  : receipt::Verdict::Fail);
        c.value = static_cast<double>(examined);
        c.unit = "bodies";
        r.Add(std::move(c));
      }
      if (deep) {
        const receipt::Oracle bop{"occ/BOPAlgo_ArgumentAnalyzer",
                                  BuildInfo::KernelVersion()};
        if (!deepChecked) {
          r.Unverifiable("no self-intersection (deep check)", bop,
                         "self-interference check did not complete within "
                         "budget");
        } else if (examined == 0) {
          r.Unverifiable("no self-intersection (deep check)", bop,
                         "there are no bodies to check");
        } else {
          r.Add(receipt::Claim("no self-intersection (deep check)", bop,
                               deepReasons.empty() ? receipt::Verdict::Pass
                                                   : receipt::Verdict::Fail));
        }
      }
      receipt::Claim f("no feature errored", {"designer/regen", "1"},
                       errorCount == 0 ? receipt::Verdict::Pass
                                       : receipt::Verdict::Fail);
      f.value = static_cast<double>(errorCount);
      f.unit = "features";
      r.Add(std::move(f));
      answer.receipt = ReceiptOf(r);
    }
    // Derived copies and hole-pattern copies behind their source (v84):
    // built fine, so `ok` stands, but the geometry is yesterday's — the
    // caller decides whether to update_derived. Present only when there is
    // something to say.
    {
      std::vector<GeometryStaleDerived> stale;
      for (const Feature* d : ui::StaleDerived(state, part))
        stale.push_back(
            {d->GetId(), d->GetName(), derived::LinkSourceName(*d)});
      if (!stale.empty())
        answer.stale_derived = std::move(stale);
    }
    // Template instances behind their library template
    // (docs/modeling/templates.md#revisions): built fine from the revision
    // they record, so `ok` stands; update_template_instances follows.
    {
      std::vector<GeometryTemplateChanged> changed;
      for (const auto& f : part.GetFeatures())
        if (const auto* tf = dynamic_cast<const TemplateFeature*>(f.get());
            tf != nullptr &&
            ui::TemplateChanged(state, *tf) == std::optional<bool>{true})
          changed.push_back({tf->GetId(), tf->GetName(),
                             tf->definition.revision, tf->templateName});
      if (!changed.empty())
        answer.templates_changed = std::move(changed);
    }
    // Round-8 retro: floating geometry INSIDE a part warns by default —
    // the ladder's mount plate passed every opt-in gate because nobody
    // thought to ask. `ok` is untouched (disjoint multi-body parts can be
    // legitimate); scripts assert `connected` where it matters.
    if (bodies.size() >= 2 && only < 0) {
      const auto comps = BodyComponentNames(part.GetBodies(), 1e-3, 1.0);
      answer.body_components = comps;
      answer.connected = comps.size() <= 1;
      if (comps.size() > 1) {
        std::vector<std::string> warnings;
        for (size_t i = 1; i < comps.size(); i++) {
          std::string names;
          for (const std::string& n : comps[i])
            names += (names.empty() ? "" : ", ") + n;
          warnings.push_back(
              "bodies [" + names +
              "] touch nothing else in this part — floating geometry inside "
              "a part is usually a mistake (contact_report on this tab lists "
              "the gaps)");
        }
        answer.warnings = std::move(warnings);
      }
    }
    return remote::Answer(answer);
  }
  if (m == "read_round" || m == "read_thread") {
    // Read-only readers off a scan
    // (docs/modeling/README.md#reading-a-round-off-a-scan): every input
    // checked, then the reading; nothing changes.
    const Document& part = RequirePartDoc(doc, m.c_str());
    const json& fj = p.at("feature_id");
    if (!fj.is_number_integer())
      throw std::runtime_error(m + ": feature_id is the id of the feature "
                                   "whose scan to read (get_state lists them)");
    const uint64_t fid = fj.get<uint64_t>();
    const Feature* feature = part.FindFeatureById(fid);
    if (feature == nullptr)
      throw std::runtime_error("no feature with id " + std::to_string(fid) +
                               " -- get_state lists every feature with its id");
    const json& pj = p.at("point_mm");
    if (!pj.is_array() || pj.size() != 3 || !pj[0].is_number() ||
        !pj[1].is_number() || !pj[2].is_number())
      throw std::runtime_error(m + ": point_mm is [x, y, z] in mm, not " +
                               pj.dump());
    const glm::dvec3 at(pj[0].get<double>(), pj[1].get<double>(),
                        pj[2].get<double>());
    std::vector<const mesh::TriMesh*> meshes;
    for (const Body* b : meshfit::BodiesOf(part.GetBodies(), fid))
      if (b->IsMesh() && b->mesh != nullptr)
        meshes.push_back(b->mesh.get());
    if (meshes.empty())
      throw std::runtime_error(m + ": feature " + std::to_string(fid) + " ('" +
                               feature->GetName() +
                               "') made no mesh body: the readers read a "
                               "scan");
    if (m == "read_round") {
      const mesh::RoundReading r = mesh::ReadRound(meshes, at);
      if (!r.ok)
        throw std::runtime_error("read_round: " + r.why);
      RoundReadingRow answer;
      answer.verdict = mesh::ToString(r.verdict);
      answer.angle_deg = r.angleDeg;
      for (mesh::EdgeReading e : r.alsoFits)
        answer.also_fits.push_back(mesh::ToString(e));
      answer.worse = {r.worse[0], r.worse[1], r.worse[2]};
      answer.noise_mm = r.noiseMm;
      answer.window_mm = r.windowMm;
      answer.points = r.points;
      answer.edge_dir = Xyz(r.edgeDir);
      answer.corner_mm = Xyz(r.corner);
      if (r.verdict == mesh::EdgeReading::Round) {
        answer.radius_mm = r.radiusMm;
        Nullable<double>& sigma = answer.sigma_mm.emplace();
        if (std::isfinite(r.sigmaMm))
          sigma.emplace(r.sigmaMm);
      } else if (r.verdict == mesh::EdgeReading::Chamfer) {
        answer.chamfer_mm =
            std::array<double, 2>{r.chamferMm[0], r.chamferMm[1]};
      }
      return remote::Answer(answer);
    }
    if (m == "read_thread") {
      const mesh::ThreadReading t = mesh::ReadThread(meshes, at);
      if (!t.ok)
        throw std::runtime_error("read_thread: " + t.why);
      return remote::Answer(ThreadReadingRow{
          t.pitchMm, t.pitchSigmaMm, t.majorDiameterMm, t.minorDiameterMm,
          t.flankDeg, t.rightHand ? "right" : "left", t.internal,
          t.windowsAgree, t.windows, t.phaseShare, t.nearest, t.nearestMajorMm,
          t.nearestPitchMm, Xyz(t.axisPoint), Xyz(t.axisDir), t.lengthMm});
    }
  }
  if (m == "fit_primitive") {
    // Read-only: every input checked, then the fit; nothing changes.
    const Document* part = p.contains("part")
                               ? ResolvePartParam(state, p.at("part"))
                               : &RequirePartDoc(doc, "fit_primitive");
    const json& fj = p.at("feature_id");
    if (!fj.is_number_integer())
      throw std::runtime_error("feature_id is the id of the feature whose "
                               "body to fit (get_state lists them)");
    const uint64_t fid = fj.get<uint64_t>();
    const Feature* feature = part->FindFeatureById(fid);
    if (feature == nullptr)
      throw std::runtime_error("no feature with id " + std::to_string(fid) +
                               " -- get_state lists every feature with its id");
    meshfit::Request request;
    const json& pj = p.at("point_mm");
    if (!pj.is_array() || pj.size() != 3 || !pj[0].is_number() ||
        !pj[1].is_number() || !pj[2].is_number())
      throw std::runtime_error("point_mm is [x, y, z] in mm, not " + pj.dump());
    request.pointMm = {pj[0].get<double>(), pj[1].get<double>(),
                       pj[2].get<double>()};
    if (p.contains("kind")) {
      const json& kj = p.at("kind");
      if (!kj.is_string() ||
          !meshfit::KindFromString(kj.get<std::string>(), request.kind))
        throw std::runtime_error("kind: unknown " + kj.dump() +
                                 ". Accepted: " + meshfit::AcceptedKinds());
    }
    if (p.contains("tolerance_mm")) {
      if (!p.at("tolerance_mm").is_number())
        throw std::runtime_error("tolerance_mm is a number of mm");
      request.toleranceMm = p.at("tolerance_mm").get<double>();
    }
    if (p.contains("clip_sigma") &&
        !meshfit::ClipSigmaFromJson(p.at("clip_sigma"), request.clipSigma))
      throw std::runtime_error("clip_sigma: unknown " +
                               p.at("clip_sigma").dump() +
                               ". Accepted: " + meshfit::AcceptedClipSigma());
    // rpc-params: side, radius_mm, axis, axis_tolerance_deg, within
    request.hints = FitHintsParam(p);
    meshfit::CheckRequest(request);
    const std::vector<const Body*> bodies =
        meshfit::BodiesOf(part->GetBodies(), fid);
    if (bodies.empty())
      throw std::runtime_error("feature " + std::to_string(fid) + " ('" +
                               feature->GetName() +
                               "') made no body to fit (a sketch, a datum, "
                               "or it failed: see its error)");
    meshfit::Result result;
    std::string error;
    if (!meshfit::Fit(bodies, request, result, error))
      throw std::runtime_error("fit_primitive: " + error);
    return remote::Answer(FitPrimitiveOf(result, fid));
  }
  if (m == "measure") {
    // A datum on either side: measured as the plane or line it is.
    const auto namesDatum = [&](const char* k) {
      return p.contains(k) && p.at(k).is_object() && p.at(k).contains("datum");
    };
    // `within_mm`: not the distance, only whether the two may come within
    // it, off the triangles -- the walk stops at the first pair that does
    // (docs/inspect/README.md#within-a-distance). Read and refused before
    // anything is resolved.
    std::optional<double> withinMm;
    if (p.contains("within_mm")) {
      const json& w = p.at("within_mm");
      if (!w.is_number() || !std::isfinite(w.get<double>()) ||
          w.get<double>() < 0.0)
        throw std::runtime_error(
            "measure: within_mm is a distance in mm, 0 or more (got " +
            w.dump() + ")");
      if (!p.contains("mode") || p.at("mode") != "mesh")
        throw std::runtime_error(
            "measure: within_mm is a mesh-mode question -- whether the "
            "triangles of a and b come within it, the walk stopping at the "
            "first pair that does; pass mode: mesh (an exact distance has "
            "no such early end)");
      if (!p.contains("b"))
        throw std::runtime_error(
            "measure: within_mm asks whether a and b come within it; pass b");
      if (namesDatum("a") || namesDatum("b"))
        throw std::runtime_error(
            "measure: within_mm is asked of two whole shapes (a body or an "
            "occurrence), not of a datum");
      withinMm = w.get<double>();
    }
    if (namesDatum("a") || namesDatum("b")) {
      const Document* dd = p.contains("part")
                               ? ResolvePartParam(state, p.at("part"))
                               : &RequirePartDoc(doc, "measure");
      return remote::Answer(MeasureDatums(*dd, p));
    }
    // What ONE side of a measurement names. Each of `a` and `b` carries its
    // own {part} / {occurrence}, so a measurement can span two parts or two
    // occurrences — which the GUI has done since assembly measure shipped
    // and the RPC could not, because it resolved a single body set and used
    // it for both refs.
    //
    // NOTE: `interference` has a near-twin of the occurrence resolution
    // below. They are not yet one function; that is a recorded follow-up in
    // docs/inspect/README.md#what-it-does-not-do-yet rather than a refactor
    // smuggled into this change, because interference's version is load-bearing
    // for the contact sweep and shares a prefetched body map with it.
    struct Side {
      std::vector<Body> owned; // world-placed bodies, for an occurrence
      const std::vector<Body>* bodies = nullptr;
      ElementRef ref; // name empty => the whole set
      std::string label;
      // {feature_id, point_mm}: a point on a body, snapped onto its surface
      // (docs/inspect/README.md#mesh-bodies).
      std::optional<glm::dvec3> point;
      MeasureSnap snapped{};
    };
    auto resolveSide = [&](const json& r, const char* which) {
      auto side = std::make_unique<Side>();
      if (r.contains("occurrence")) {
        if (!state.assembly)
          throw std::runtime_error(
              std::string("measure: ") + which +
              ".occurrence needs an assembly tab (or open the assembly and "
              "pass `occurrence`); use `part` for a part document");
        const json& v = r.at("occurrence");
        const Occurrence* occ = nullptr;
        glm::dmat4 world(1.0);
        std::string label;
        std::optional<assembly::PathHit> pathHit; // a part named by path
        if (v.is_number_unsigned() || v.is_number_integer()) {
          occ = state.assembly->FindById(v.get<uint64_t>());
          if (!occ)
            throw std::runtime_error("measure: occurrence id " + v.dump() +
                                     " not found (see list_occurrences)");
          label = occ->name;
        } else {
          const std::string name = v.get<std::string>();
          occ = UniqueNamed(
              state.assembly->GetOccurrences(), name, "measure: occurrence",
              [](const Occurrence& x) -> const std::string& { return x.name; },
              [](const Occurrence& x) { return x.id; });
          if (occ)
            label = occ->name;
          if (!occ && name.find('/') != std::string::npos) {
            // A5: a part INSIDE a sub-assembly, by path.
            auto hit = assembly::ResolvePath(*state.assembly, name,
                                             ui::PartResolverFor(state),
                                             ui::AssemblyResolverFor(state));
            if (!hit)
              throw std::runtime_error(hit.error());
            occ = hit->occ;
            world = hit->world;
            label = name;
            pathHit = *hit;
          }
          if (!occ)
            throw std::runtime_error(
                "measure: occurrence '" + name +
                "' not found (see list_occurrences; a part inside a "
                "sub-assembly is addressed by path, e.g. \"Gangway/Board "
                "19\")");
        }
        // Every leaf under it, placed in world space — a sub-assembly
        // measures as the one thing it looks like, not as its parts.
        if (label == occ->name) {
          for (const assembly::FlatInstance& inst :
               ui::FlattenActiveAssembly(state)) {
            if (inst.rootOccurrenceId != occ->id)
              continue;
            for (const Body& b : inst.part->GetBodies()) {
              Body nb = b;
              nb = PlacedBody(b, inst.world);
              side->owned.push_back(std::move(nb));
            }
          }
        } else if (const Document* pd =
                       pathHit ? PathPartDoc(state, *pathHit)
                               : ui::OccurrencePartDoc(state, *occ)) {
          for (const Body& b : pd->GetBodies()) {
            Body nb = b;
            nb = PlacedBody(b, world);
            side->owned.push_back(std::move(nb));
          }
        }
        if (side->owned.empty())
          throw std::runtime_error("measure: occurrence '" + label +
                                   "' resolved to no geometry");
        side->bodies = &side->owned;
        side->label = label;
      } else {
        const Document* doc2 =
            r.contains("part")   ? ResolvePartParam(state, r.at("part"))
            : p.contains("part") ? ResolvePartParam(state, p.at("part"))
                                 : &RequirePartDoc(doc, "measure");
        side->bodies = &doc2->GetBodies();
        side->label = "";
      }
      // A whole body: {feature_id} with no `element`. A whole occurrence:
      // no `element` either, and featureId 0 means every body under it.
      side->ref = ElementRef{r.value("feature_id", uint64_t{0}),
                             r.value("element", std::string{})};
      // A mesh body's one element is the body.
      if (meshmeasure::IsMeshElement(*side->bodies, side->ref))
        side->ref.name.clear();
      if (r.contains("point_mm")) {
        if (r.contains("element"))
          throw std::runtime_error(std::string("measure: ") + which +
                                   " names a point_mm or an element, not both");
        const json& pj = r.at("point_mm");
        if (!pj.is_array() || pj.size() != 3 || !pj[0].is_number() ||
            !pj[1].is_number() || !pj[2].is_number())
          throw std::runtime_error(std::string("measure: ") + which +
                                   ".point_mm is [x, y, z] in mm");
        const glm::dvec3 asked(pj[0].get<double>(), pj[1].get<double>(),
                               pj[2].get<double>());
        std::string why;
        const auto snap = meshmeasure::SnapPoint(
            *side->bodies, side->ref.featureId, asked, why);
        if (!snap)
          throw std::runtime_error(std::string("measure: ") + which + ": " +
                                   why);
        side->point = snap->point;
        side->snapped.point_mm = Xyz(snap->point);
        side->snapped.moved_mm = snap->moved;
        // Inside the material, the distance it moved is a DEPTH: signed_mm
        // is negative there, so a point buried in a body never reads as
        // clear of it (docs/inspect/README.md#mesh-bodies).
        side->snapped.inside = snap->inside;
        side->snapped.signed_mm = snap->inside ? -snap->moved : snap->moved;
      }
      return side;
    };
    // Geometry queries over stable element names (I1). params:
    // {a: {feature_id, element}, b?: {feature_id, element}, part?}.
    // With `b`: minimum distance between the two elements. Without: the
    // element's own measure (face area / edge length). `part` (name or stable
    // id) resolves the elements against that part's bodies without switching
    // the active tab.
    const auto sideA = resolveSide(p.at("a"), "a");
    const Measure::Target ta{sideA->bodies, glm::dmat4(1.0), sideA->ref};
    if (p.contains("b")) {
      const auto sideB = resolveSide(p.at("b"), "b");
      const Measure::Target tb{sideB->bodies, glm::dmat4(1.0), sideB->ref};
      // A point, or a mesh body, on either side: the distance is to the
      // triangles (exact to a mesh, which IS its geometry) or between the
      // points (docs/inspect/README.md#mesh-bodies).
      if (sideA->point || sideB->point || meshmeasure::HasMesh(ta) ||
          meshmeasure::HasMesh(tb)) {
        if (withinMm)
          throw std::runtime_error(
              "measure: within_mm is asked of two whole B-Rep shapes; a "
              "point or a mesh body measures its distance exactly to the "
              "mesh (drop within_mm)");
        const std::string kind = p.value("kind", "distance");
        if (kind != "distance")
          throw std::runtime_error(
              "measure: a point or a mesh body measures a DISTANCE: a mesh "
              "has no face to take an angle against, and a point has no "
              "direction (kind: distance)");
        if (p.contains("distance_kind") && p.at("distance_kind") != "minimum")
          throw std::runtime_error(
              "measure: a point or a mesh body measures the minimum "
              "distance (distance_kind: minimum)");
        glm::dvec3 pa(0.0), pb(0.0);
        double tolerance = 0.0;
        if (sideA->point && sideB->point) {
          pa = *sideA->point;
          pb = *sideB->point;
        } else if (sideA->point || sideB->point) {
          const glm::dvec3 from = sideA->point ? *sideA->point : *sideB->point;
          const auto on =
              meshmeasure::NearestPoint(sideA->point ? tb : ta, from);
          if (!on)
            throw std::runtime_error("measure: an element did not resolve");
          pa = sideA->point ? from : *on;
          pb = sideA->point ? *on : from;
        } else {
          std::string why;
          const auto gap = meshmeasure::Distance(ta, tb, why);
          if (!gap)
            throw std::runtime_error("measure: " + why);
          pa = gap->pointA;
          pb = gap->pointB;
          tolerance = gap->toleranceMm;
        }
        MeasureAnswer out;
        out.distance = glm::distance(pa, pb);
        out.distance_kind = "minimum";
        out.point_a = Xyz(pa);
        out.point_b = Xyz(pb);
        out.delta = Xyz(pb - pa);
        // A mesh's triangles are its geometry: the only tolerance is a
        // B-Rep side's tessellation.
        out.tolerance_mm = tolerance;
        if (sideA->point)
          out.snapped_a = sideA->snapped;
        if (sideB->point)
          out.snapped_b = sideB->snapped;
        return remote::Answer(out);
      }
      // What to measure between them. Refused, never substituted: a request
      // for an angle answered with a distance is plausible and wrong, and a
      // typo'd kind must not silently become the default.
      const std::string kind = p.value("kind", "distance");
      if (kind != "distance" && kind != "angle" && kind != "both") {
        throw std::runtime_error("measure: unknown kind '" + kind +
                                 "'. Accepted: distance, angle, both.");
      }
      // WHICH distance — minimum (default), maximum (the clearance
      // question), or centre to centre (hole spacing).
      Measure::DistanceKind dk = Measure::DistanceKind::Minimum;
      if (p.contains("distance_kind")) {
        const std::string dks = p.at("distance_kind").get<std::string>();
        if (!Measure::DistanceKindFromString(dks, dk)) {
          std::string names;
          for (const char* n : Measure::DistanceKindNames())
            names += (names.empty() ? "" : ", ") + std::string(n);
          throw std::runtime_error("measure: unknown distance_kind '" + dks +
                                   "'. Accepted: " + names + ".");
        }
      }
      MeasureAnswer out;
      // `mode: mesh` answers the minimum distance from the TRIANGLES, with
      // the deflection it was decided to — the same bargain `interference`
      // offers, for the same reason. An exact distance between two solids
      // whose faces are all about equally far apart is pathological (two
      // lofted propellers 151 mm apart: 55 s), and a clearance question does
      // not need a micron: it needs to know there is 30 mm and not 2.
      const std::string mode = p.value("mode", "exact");
      if (mode != "exact" && mode != "mesh")
        throw std::runtime_error("measure: mode is exact (the default) or "
                                 "mesh, not '" +
                                 mode + "'");
      if (mode == "mesh") {
        if (kind == "angle")
          throw std::runtime_error(
              "measure: an angle is exact or nothing — mesh mode answers a "
              "DISTANCE, and an angle off a tessellation is a lie about a "
              "surface's direction");
        if (!ta.Whole() || !tb.Whole())
          throw std::runtime_error(
              "measure: mesh mode takes two WHOLE shapes (a body or an "
              "occurrence). A face's distance is exact or it is nothing: a "
              "triangle is not on the face it stands for");
        if (dk != Measure::DistanceKind::Minimum)
          throw std::runtime_error(
              "measure: mesh mode answers the MINIMUM distance; " +
              std::string(Measure::ToString(dk)) + " is exact only");
        if (withinMm) {
          const collide::Reach reach = Measure::MeshWithin(ta, tb, *withinMm);
          if (!reach.known)
            throw std::runtime_error(
                "measure: one of these has no triangles to measure — an "
                "empty body, or one whose tessellation failed");
          // No `distance`: the walk did not look for the minimum. `within`
          // false PROVES the exact surfaces further apart than within_mm;
          // true says the triangles come within within_mm + tolerance_mm,
          // so they may.
          out.within = reach.within;
          out.within_mm = *withinMm;
          out.distance_kind = Measure::ToString(dk);
          out.mode = mode;
          out.deflection_mm = reach.deflection;
          out.tolerance_mm = reach.tolerance;
          return remote::Answer(out);
        }
        const collide::Gap gap = Measure::MeshGap(ta, tb);
        if (!gap.known)
          throw std::runtime_error(
              "measure: one of these has no triangles to measure — an empty "
              "body, or one whose tessellation failed");
        out.distance = gap.distance;
        out.distance_kind = Measure::ToString(dk);
        out.mode = mode;
        out.deflection_mm = gap.deflection;
        // What the answer is bounded by, which is the SUM of the two
        // meshes' deflections and not the coarser one: each tessellation
        // can be off by its own, in opposite directions. A caller asking
        // whether there is 2 mm of clearance subtracts THIS.
        out.tolerance_mm = gap.tolerance;
        out.clash = gap.distance <= 0.0;
        return remote::Answer(out);
      }
      if (kind != "angle") {
        const auto d = Measure::DistanceBetween(ta, tb, dk);
        if (!d)
          throw std::runtime_error("measure: an element did not resolve");
        out.distance = d->distance;
        out.distance_kind = Measure::ToString(dk);
        out.point_a = Xyz(d->pointA);
        out.point_b = Xyz(d->pointB);
        // SIGNED, b - a. Which way it is matters: 40 mm in +X and 40 mm in
        // -X are a part and its mirror image.
        const glm::dvec3 delta = d->pointB - d->pointA;
        out.delta = Xyz(delta);
        // Two WHOLE shapes that interpenetrate are 0 apart, which is true
        // and the least useful available fact. Say whether they clash.
        // The minimum just measured is passed on: two shapes measurably
        // apart need no boolean to say they do not overlap.
        const double apart =
            dk == Measure::DistanceKind::Minimum ? d->distance : -1.0;
        if (const auto ov = Measure::OverlapBetween(ta, tb, apart)) {
          out.overlap_volume_mm3 = ov->volume;
          out.clash = ov->volume > 0.0;
        }
      }
      if (kind != "distance") {
        if (ta.Whole() || tb.Whole()) {
          throw std::runtime_error(
              "measure: an angle needs a face or an edge on both sides — a "
              "whole body or occurrence has no single direction to take one "
              "against.");
        }
        const auto ang = Measure::Angle(*ta.bodies, ta.ref, ta.xf, *tb.bodies,
                                        tb.ref, tb.xf);
        if (!ang) {
          // Name WHICH element has no direction, and what does — a bare
          // "could not" leaves the caller guessing which ref to change.
          const bool aOk = Measure::DirectionOf(*ta.bodies, ta.ref).has_value();
          const bool bOk = Measure::DirectionOf(*tb.bodies, tb.ref).has_value();
          const std::string who = !aOk && !bOk ? "neither element"
                                  : !aOk       ? "element a"
                                               : "element b";
          throw std::runtime_error(
              "measure: " + who +
              " defines a direction to take an angle against. A plane, line, "
              "circle, cylinder, cone or torus does; a sphere or a spline "
              "does not.");
        }
        out.angle = ang->degrees;
        out.acute = ang->acute;
        out.parallel = ang->parallel;
        out.perpendicular = ang->perpendicular;
        out.basis = ang->basis;
      }
      return remote::Answer(out);
    }
    if (p.contains("kind") || p.contains("distance_kind")) {
      throw std::runtime_error(
          "measure: `kind` and `distance_kind` choose what to measure BETWEEN "
          "two things — pass `b` as well, or drop them for a's own measure.");
    }
    if (sideA->point) {
      MeasureAnswer out;
      out.kind = "point";
      out.snapped_a = sideA->snapped;
      return remote::Answer(out);
    }
    // A mesh body on its own: what its triangles are, and its volume only
    // when they close (docs/inspect/README.md#mesh-bodies).
    if (ta.Whole() && meshmeasure::HasMesh(ta)) {
      std::vector<const Body*> meshes;
      bool brep = false;
      for (const Body& b : *ta.bodies)
        if (!b.reference &&
            (ta.ref.featureId == 0 || b.createdBy == ta.ref.featureId))
          (b.IsMesh() ? meshes.push_back(&b) : void(brep = true));
      if (brep || meshes.size() != 1)
        throw std::runtime_error(
            "measure: name one mesh body (its feature_id) to read its "
            "statistics; a set mixing mesh and B-Rep bodies has no one "
            "volume to give");
      const meshmeasure::Stats s = meshmeasure::Describe(*meshes[0]->mesh);
      MeasureAnswer out;
      out.kind = "mesh";
      out.name = meshes[0]->name;
      out.triangles = s.triangles;
      out.components = s.components;
      out.closed = s.closed;
      out.surface_area_mm2 = s.area;
      out.size = Xyz(s.hi - s.lo);
      out.boundary_loops = s.loops.size();
      remote::Nullable<double> volume;
      if (s.volume) {
        volume = *s.volume;
      } else {
        out.volume_refused = meshmeasure::OpenWhy(s);
        if (!s.loops.empty())
          out.longest_loop_mm = s.loops.front();
      }
      out.volume_mm3 = volume;
      return remote::Answer(out);
    }
    // A WHOLE body or occurrence on its own reports what a part HAS.
    if (ta.Whole()) {
      const auto d = Measure::DescribeTarget(ta);
      if (!d)
        throw std::runtime_error("measure: that body or occurrence did not "
                                 "resolve to any geometry");
      MeasureAnswer out;
      out.kind = "solid";
      remote::Nullable<double> volume;
      volume = d->volume;
      out.volume_mm3 = volume;
      out.surface_area_mm2 = d->surfaceArea;
      out.size = Xyz(d->size);
      out.solids = d->solids;
      return remote::Answer(out);
    }

    const auto e = Measure::Describe(*ta.bodies, ta.ref);
    if (!e)
      throw std::runtime_error("measure: element did not resolve");
    MeasureAnswer out;
    out.kind = e->kind;
    out.shape = e->shape;
    if (e->kind == "face")
      out.area_mm2 = e->area;
    else
      out.length_mm = e->length;
    // A radius wherever one is defined: a circular/arc edge, and now a
    // cylinder/sphere/torus FACE too — `query_geometry` has returned the
    // face radius all along off the same classification, so an agent could
    // read a bore's diameter and the person clicking that bore could not.
    if (e->hasRadius) {
      out.radius = e->radius;
      out.diameter = e->radius * 2.0;
    }
    if (e->hasAxis)
      out.axis = Xyz(e->axis);
    // How a person would name it, so a caller reporting a measurement can
    // say "the top face" instead of "1/face3".
    out.name = Measure::HumanName(*ta.bodies, ta.ref, state.ActiveUnits());
    return remote::Answer(out);
  }
  if (m == "frame") {
    const auto frameJson = [&](const glm::dmat4& mtx, const char* space,
                               const std::string& source) {
      FrameAnswer out;
      out.origin = Xyz(frame::Origin(mtx));
      out.x = Xyz(frame::XAxis(mtx));
      out.y = Xyz(frame::YAxis(mtx));
      out.z = Xyz(frame::ZAxis(mtx));
      out.space = space;
      out.source = source;
      for (int c = 0; c < 4; c++)
        for (int r = 0; r < 4; r++)
          out.matrix[static_cast<size_t>(c * 4 + r)] = mtx[c][r];
      return out;
    };
    // The frame in a PART's own space: a named Frame, an element, or the
    // origin. The same resolution a mate connector performs.
    const auto localFrame = [&](const Document& part,
                                std::string& source) -> glm::dmat4 {
      if (p.contains("frame")) {
        const json& fv = p.at("frame");
        std::string frames;
        const Feature* hit =
            datumframe::Find(part, fv, frames, /*published=*/true);
        if (hit == nullptr)
          throw std::runtime_error(
              "no Frame, DatumPlane or DatumAxis " + fv.dump() +
              " here; there: " +
              (frames.empty() ? std::string("none (add_feature type Frame, "
                                            "DatumPlane or DatumAxis)")
                              : frames));
        if (!hit->GetError().empty())
          throw std::runtime_error(std::string(datumframe::KindLabel(*hit)) +
                                   " '" + hit->GetName() +
                                   "' did not resolve: " + hit->GetError());
        source = std::string(datumframe::KindLabel(*hit)) + " " +
                 std::to_string(hit->GetId()) + " (" + hit->GetName() + ")";
        return datumframe::Matrix(*hit);
      }
      if (p.contains("feature_id") || p.contains("element")) {
        if (!p.contains("feature_id") || !p.contains("element"))
          throw std::runtime_error(
              "an element frame needs BOTH feature_id (the body's created_by, "
              "get_state) and element (its name, list_elements)");
        const ElementRef ref{p.at("feature_id").get<uint64_t>(),
                             p.at("element").get<std::string>()};
        glm::dvec3 o, z, x;
        bool circular = false;
        std::string why;
        if (!frame::ElementFrame(part.GetBodies(), ref, o, z, x, circular, why))
          throw std::runtime_error(why);
        source = std::string(circular ? "axis of " : "plane of ") + ref.name;
        return frame::Build(o, x, z);
      }
      source = "origin";
      return glm::dmat4(1.0);
    };
    if (p.contains("occurrence")) {
      if (!state.assembly)
        throw std::runtime_error(
            "frame: `occurrence` needs an assembly tab (switch with "
            "set_active_part, see list_parts); on a part tab pass `frame` or "
            "feature_id + element");
      const json& v = p.at("occurrence");
      const Occurrence* occ = nullptr;
      glm::dmat4 world(1.0);
      std::string label;
      bool placed = false;
      bool mirrored = false;       // the hand, the parity down a path
      std::vector<uint64_t> chain; // its ids from the active assembly
      if (v.is_number_unsigned() || v.is_number_integer()) {
        occ = state.assembly->FindById(v.get<uint64_t>());
        if (!occ)
          throw std::runtime_error("frame: occurrence id " + v.dump() +
                                   " not found (see list_occurrences)");
        label = occ->name;
      } else {
        const std::string name = v.get<std::string>();
        occ = UniqueNamed(
            state.assembly->GetOccurrences(), name, "frame: occurrence",
            [](const Occurrence& x) -> const std::string& { return x.name; },
            [](const Occurrence& x) { return x.id; });
        if (occ)
          label = occ->name;
        if (!occ && name.find('/') != std::string::npos) {
          auto hit = assembly::ResolvePath(*state.assembly, name,
                                           ui::PartResolverFor(state),
                                           ui::AssemblyResolverFor(state));
          if (!hit)
            throw std::runtime_error(hit.error());
          occ = hit->occ;
          world = hit->world;
          label = name;
          placed = true;
          mirrored = hit->mirrored;
          std::istringstream ids(hit->path); // canonical: "2/28"
          for (std::string id; std::getline(ids, id, '/');)
            chain.push_back(std::stoull(id));
        }
        if (!occ)
          throw std::runtime_error(
              "frame: occurrence '" + name +
              "' not found (see list_occurrences; a part inside a "
              "sub-assembly is addressed by path, e.g. \"Unit/Part\")");
      }
      if (!placed) {
        mirrored = occ->mirror;
        // The SOLVED placement, from the flattened tree — never the raw
        // transform, which lags the solve.
        for (const assembly::FlatInstance& inst :
             ui::FlattenActiveAssembly(state))
          if (inst.rootOccurrenceId == occ->id && inst.innerIds.empty()) {
            world = inst.world;
            placed = true;
            break;
          }
        if (!placed)
          world = ui::OccurrenceMatrix(*occ);
        chain = {occ->id};
      }
      const bool displayed = p.value("displayed", false);
      if (displayed) {
        ui::DropStaleDisplayPose(state); // one an edit this tick ended
        const std::vector<uint64_t> inner(chain.begin() + 1, chain.end());
        if (!ui::DisplayPoseLeaf(state, chain.front(), inner, world) &&
            !(inner.empty() && ui::DisplayPoseTop(state, chain.front(), world)))
          throw std::runtime_error(
              state.displayPose
                  ? "frame: a display pose places the active assembly's own "
                    "occurrences and the parts inside them, and '" +
                        label + "' is neither"
                  : "frame: no display pose is shown (set_display_pose; an "
                    "edit or a tab switch ends one)");
      }
      std::string source = "placement of " + label;
      glm::dmat4 local(1.0);
      if (p.contains("frame") || p.contains("feature_id") ||
          p.contains("element")) {
        if (occ->refKind == OccurrenceRef::Assembly)
          throw std::runtime_error(
              "'" + label +
              "' is a sub-assembly, which has no frames or faces of its own: "
              "address the part inside it by path (\"Unit/Part\")");
        // Resolved on the part as modelled and, on a mirrored occurrence,
        // handed back as a mate connector there reads it: the mirror image,
        // made proper (hand::MirroredFrame).
        const Document* part =
            ui::PartResolverFor(state)(occ->partId, occ->configurationId);
        if (part == nullptr)
          throw std::runtime_error("the part of '" + label + "' is not loaded");
        std::string inner;
        local = localFrame(*part, inner);
        if (mirrored)
          local = hand::MirroredFrame(local);
        source = inner + " on " + label + (mirrored ? " (mirrored)" : "");
      }
      FrameAnswer out = frameJson(world * local, "world", source);
      out.occurrence = label;
      if (displayed)
        out.displayed = true;
      return remote::Answer(out);
    }
    if (p.value("displayed", false))
      throw std::runtime_error("frame: `displayed` asks where a display pose "
                               "draws an `occurrence`: name one");
    const Document& part = p.contains("part")
                               ? *ResolvePartParam(state, p.at("part"))
                               : RequirePartDoc(doc, "frame");
    std::string source;
    const glm::dmat4 local = localFrame(part, source);
    const FrameAnswer out = frameJson(local, "part", source);
    return remote::Answer(out);
  }
  const auto snapshotRevision = PartRevision;
  if (m == "validate_snapshot") {
    const auto& previous = p.at("revision");
    const auto partId = previous.at("part_id").get<uint64_t>();
    ui::EnsureParts(state);
    auto* part = ui::PartDocById(state, partId);
    if (!part)
      throw ContractError(m, "stale_snapshot", "/params/revision",
                          "an existing stable part ID", previous);
    const auto revision = snapshotRevision(*part, partId);
    if (previous != revision)
      throw ContractError(m, "stale_snapshot", "/params/revision", revision,
                          previous);
    return remote::Answer(SnapshotValid{true, RevisionOf(revision)});
  }
  if (m == "geometry_snapshot") {
    // Main-thread dispatch makes revision capture and measurement atomic.
    const auto partId = p.at("part_id").get<uint64_t>();
    ui::EnsureParts(state);
    auto* part = ui::PartDocById(state, partId);
    if (!part)
      throw ContractError(m, "unknown_part", "/params/part_id",
                          "an existing stable part ID", partId);
    const auto revision = snapshotRevision(*part, partId);
    const auto bodyIndex = p.at("body").get<size_t>();
    const auto& bodies = part->GetBodies();
    if (bodyIndex >= bodies.size())
      throw ContractError(m, "unknown_body", "/params/body",
                          {{"body_count", bodies.size()}}, bodyIndex);
    const auto& body = bodies[bodyIndex];
    const auto budget = p.value("max_elements", size_t{2000});
    if (body.elementMap.edgeNames.size() > budget)
      throw ContractError(m, "budget_exceeded", "/params/max_elements",
                          {{"edges_to_scan", body.elementMap.edgeNames.size()}},
                          budget);
    const bool circular = p.value("circular", false);
    const auto fields = p.value("fields", kSnapshotFields);
    const auto wants = [&](const char* field) {
      return std::find(fields.begin(), fields.end(), field) != fields.end();
    };
    GeometrySnapshot out;
    out.revision = RevisionOf(revision);
    out.body = bodyIndex;
    out.space = "part";
    for (const auto& [index, name] : body.elementMap.edgeNames) {
      const auto edge = Measure::DescribeEdgeAt(body, index);
      if (!edge)
        throw ContractError(m, "unresolved_element", "/params/body",
                            "measurable edge", name);
      if (circular && edge->kind != "circle" && edge->kind != "arc")
        continue;
      const ElementRef ref{body.createdBy, name};
      SnapshotElement entry;
      entry.index = index;
      entry.kind = edge->kind;
      entry.ref = SnapshotElementRef{body.createdBy, name};
      if (wants("radius") && edge->hasRadius)
        entry.radius = edge->radius;
      if (wants("length_mm"))
        entry.length_mm = edge->length;
      if (wants("midpoint"))
        entry.midpoint = Xyz(edge->midpoint);
      if (wants("center")) {
        const auto center = Measure::CentreOf(bodies, ref);
        if (!center)
          throw ContractError(m, "unresolved_element", "/params/body",
                              "edge center", name);
        entry.center = Xyz(*center);
      }
      out.elements.push_back(std::move(entry));
    }
    return remote::Answer(out);
  }
  if (m == "curve_points") {
    const Document& src = SubjectPart(state, doc, p);
    const uint64_t want = p.value("curve", uint64_t{0});
    const CurveFeature* curve = nullptr;
    int found = 0;
    for (size_t i = 0; i < src.FeatureCount(); i++) {
      const auto* c = dynamic_cast<const CurveFeature*>(src.GetFeature(i));
      if (c == nullptr)
        continue;
      found++;
      if (want == 0 || c->GetId() == want)
        curve = c;
    }
    if (curve == nullptr) {
      throw std::runtime_error(
          want == 0
              ? "this part has no Curve3D to sample"
              : "no Curve3D with id " + std::to_string(want) + " in this part");
    }
    if (want == 0 && found > 1) {
      throw std::runtime_error(
          "this part has " + std::to_string(found) +
          " curves, so name the one you mean with `curve` — get_state lists "
          "them with their ids");
    }
    const double deflection = p.value("deflection_mm", 0.1);
    if (deflection <= 0.0)
      throw std::runtime_error("`deflection_mm` must be positive");

    CurvePoints answer;
    answer.length_mm = 0.0;
    for (const auto& [pt, s_mm] :
         tube::SampleCurve(curve->EdgeShape(), deflection)) {
      answer.points.push_back(Xyz(pt));
      answer.at_mm.push_back(s_mm);
      answer.length_mm = s_mm;
    }
    answer.curve = curve->GetId();
    answer.name = curve->GetName();
    answer.kind = Curve3DKindName(curve->kind);
    return remote::Answer(answer);
  }

  if (m == "tube_schedule") {
    const Document& src = SubjectPart(state, doc, p);
    // ONE derivation, shared with export_cut_list and export_bend_schedule,
    // so the schedule an agent queries and the CSV a shop is sent cannot
    // disagree about what the members are or how long they are cut.
    const std::vector<tube::MemberRow> rows =
        tube::Members(src, p.value("curve", uint64_t{0}));

    TubeSchedule answer;
    answer.members = 0;
    for (const tube::MemberRow& row : rows) {
      answer.members += row.quantity;
      TubeMemberRow& t = answer.tubes.emplace_back();
      int n = 0;
      for (const tube::Bend& b : row.bends) {
        TubeBendRow& j = t.bends.emplace_back();
        j.index = ++n;
        j.angle_deg = b.angleDeg;
        j.radius_mm = b.radius;
        j.straight_before_mm = b.straightBefore;
        j.roll_deg = b.rollDeg;
        if (row.outerDiameter > 1e-9) {
          j.radius_over_diameter = b.radius / row.outerDiameter;
          // Against the declared stock where there is some, and only against
          // a bare ratio where there is not — the literal was the complaint
          // (docs/tube/README.md#the-cut-list-and-the-bend-schedule).
          if (src.Tube()) {
            const double minR = tube::MinBendRadius(
                src.Tube()->material, row.outerDiameter, row.wallThickness);
            j.min_radius_mm = minR;
            j.tight = b.radius < minR;
          } else {
            j.tight = b.radius < 1.5 * row.outerDiameter;
            j.tight_rule =
                "no tube rules are set, so this is a bare R < 1.5 x D — "
                "set_tube_rules gives the limit the MATERIAL and the WALL "
                "actually impose, and check_tube is the full answer";
          }
        }
      }
      t.curve = row.curveId;
      t.name = row.name;
      t.quantity = row.quantity;
      t.bodies = row.bodies;
      t.cut_length_mm = row.cutLength;
      t.path_length_mm = row.pathLength;
      t.length_mm = row.cutLength; // the name it shipped with
      if (row.pathLength - row.cutLength > 1e-3)
        t.coped_off_mm = row.pathLength - row.cutLength;
      if (row.outerDiameter > 1e-9) {
        t.outer_diameter_mm = row.outerDiameter;
        t.wall_mm = row.wallThickness;
      }
    }
    answer.count = static_cast<int>(answer.tubes.size());
    return remote::Answer(answer);
  }

  if (m == "grow_faces") {
    Document& part = RequirePartDoc(doc, "grow_faces");
    const json& refs = p.at("faces");
    if (!refs.is_array() || refs.empty())
      throw std::runtime_error(
          "faces is a non-empty list of {feature_id, element}");
    const Body* body = nullptr;
    std::vector<int> seeds;
    std::vector<std::string> given;
    for (const json& r : refs) {
      if (!r.is_object() || !r.contains("feature_id") || !r.contains("element"))
        throw std::runtime_error("each face is {feature_id, element}");
      const ElementRef ref{r.at("feature_id").get<uint64_t>(),
                           r.at("element").get<std::string>()};
      const Body* holding =
          directedit::BodyHolding(part.GetBodies(), ref.featureId, ref.name);
      if (body != nullptr && holding != body)
        throw std::runtime_error("`" + ref.name + "` and `" + given.front() +
                                 "` are on two bodies: a feature is on one");
      body = holding;
      if (body == nullptr)
        throw std::runtime_error("no body is created by feature " +
                                 std::to_string(ref.featureId));
      const auto at = body->elementMap.Resolve(ref.name);
      if (!at)
        throw std::runtime_error(topo::UnresolvedReason(
            part.GetBodies(), ref, topo::ElementKind::Face, "face"));
      seeds.push_back(*at);
      given.push_back(ref.name);
    }
    std::string why;
    const auto grown = directedit::FeatureFaces(*body, seeds, &why);
    if (!grown)
      throw std::runtime_error("grow_faces: " + why);
    GrownFaces answer;
    for (const int i : *grown) {
      const std::string* n = body->elementMap.NameOf(i);
      if (n == nullptr)
        throw std::runtime_error(
            "grow_faces: a face of the feature has no name, so it cannot "
            "be picked (list_elements' unnamed_faces)");
      answer.faces.push_back({body->createdBy, *n});
      if (std::find(given.begin(), given.end(), *n) == given.end())
        answer.added.push_back(*n);
    }
    // The face the feature sits in: the plane a move of it stays in.
    if (const auto n = directedit::HostNormal(*body, *grown))
      answer.host_normal = Xyz(*n);
    return remote::Answer(answer);
  }
  if (m == "list_elements") {
    // Stable element names (topological naming) for each body's faces and
    // edges — what Fillet/Chamfer edge refs {feature_id, element} point at
    // (feature_id = the body's created_by). Each face carries its surface
    // kind + area, each edge its curve kind + length (+ radius when
    // circular), so agents can identify bore rims / seams without
    // measure-probing every name. Document-only: works headless.
    // params: {body?: index, part?: name|stable-id (cross-part, no tab
    // switch)}
    // On a JOB tab there is no active part document and yet there is plenty
    // to list: every part the job cuts. Each body carries the `job_part` it
    // came from, which is the other half of a machining target -- so an agent
    // can go straight from here to add_cam_op without knowing to switch tabs
    // and without a second call to work out which part it is looking at.
    Document* listed =
        p.contains("part")     ? ResolvePartParam(state, p.at("part"))
        : state.job != nullptr ? nullptr
                               : &RequirePartDoc(doc, "list_elements");
    // {configuration}: the part as it is in one of its configurations --
    // what a job part or a placement in it is made of, whose faces carry
    // that configuration's features (v135).
    const Document* shown = listed;
    if (p.contains("configuration")) {
      if (!p.contains("part"))
        throw std::runtime_error("configuration needs `part`: whose?");
      const json& c = p.at("configuration");
      uint64_t cfg = 0;
      std::string known;
      if (c.is_string())
        if (const Configuration* k = UniqueNamed(
                listed->GetConfigurations(), c.get<std::string>(),
                "configuration",
                [](const Configuration& x) -> const std::string& {
                  return x.name;
                },
                [](const Configuration& x) { return x.id; }))
          cfg = k->id;
      for (const Configuration& k : listed->GetConfigurations()) {
        known += (known.empty() ? "" : ", ") + k.name;
        if (c.is_number() && k.id == c.get<uint64_t>())
          cfg = k.id;
      }
      if (cfg == 0)
        throw std::runtime_error(
            "no configuration " + c.dump() +
            " in that part. Known: " + (known.empty() ? "(none)" : known));
      uint64_t slotId = 0; // the slot `listed` is
      for (const ui::PartSlot& slot : state.parts)
        if (slot.kind == ui::DocKind::Part &&
            ui::PartDocById(state, slot.id) == listed)
          slotId = slot.id;
      std::string why;
      shown = ui::ConfiguredPartDocument(state, slotId, cfg, &why);
      if (shown == nullptr)
        throw std::runtime_error(why);
    }
    const auto& bodies =
        shown != nullptr ? shown->GetBodies() : ui::JobBodies(state);
    const ElementFilter filter = ParseElementFilter(state, listed, p);
    const int only = p.value("body", -1);
    if (only >= static_cast<int>(bodies.size()))
      throw std::runtime_error(IndexError("body", p.value("body", -1),
                                          bodies.size(),
                                          "get_state lists bodies"));
    // Describing a face is an OpenCASCADE surface analysis (~10 ms), so
    // this is bounded by how many it would describe, not by how many
    // bodies. A part holding a derived 197-body camera has 17,186 faces:
    // the call took 172 s, when `body` would have made it instant.
    const size_t maxFaces = p.value("max_faces", size_t{4000});
    const bool walls = p.value("walls", false);
    size_t faceCount = 0, describedBodies = 0;
    for (size_t i = 0; i < bodies.size(); i++) {
      if (only >= 0 && i != static_cast<size_t>(only))
        continue;
      for (const auto& [idx, name] : bodies[i].elementMap.names)
        faceCount += filter.Matches(topo::DecodeElementName(name)) ? 1 : 0;
      describedBodies++;
    }
    if (faceCount > maxFaces)
      throw std::runtime_error(
          "that is " + std::to_string(faceCount) + " faces across " +
          std::to_string(describedBodies) +
          (describedBodies == 1 ? " body" : " bodies") +
          ", and describing one is an OCC surface analysis" +
          (only >= 0 ? std::string(" — raise max_faces (now ") +
                           std::to_string(maxFaces) + ") to list it anyway"
                     : std::string(" — pass body: <index> to list ONE body "
                                   "(get_state lists them, in this order), "
                                   "or raise max_faces (now ") +
                           std::to_string(maxFaces) + ")"));
    ElementList answer;
    size_t matchedFaces = 0, matchedEdges = 0;
    for (size_t i = 0; i < bodies.size(); i++) {
      if (only >= 0 && i != static_cast<size_t>(only))
        continue;
      ElementBody& row = answer.bodies.emplace_back();
      for (const auto& [idx, name] : bodies[i].elementMap.names) {
        const topo::ElementOrigin origin = topo::DecodeElementName(name);
        if (!filter.Matches(origin))
          continue;
        matchedFaces++;
        ElementFace& f = row.faces.emplace_back();
        f.index = idx;
        f.name = name;
        // A mesh body's one element, with what its triangles are
        // (docs/interchange/README.md#mesh-bodies).
        if (bodies[i].IsMesh()) {
          const meshmeasure::Stats s = meshmeasure::Describe(*bodies[i].mesh);
          f.kind = "mesh";
          f.triangles = s.triangles;
          f.vertices = s.vertices;
          f.components = s.components;
          f.closed = s.closed;
          f.boundary_loops = s.loops.size();
          if (!s.loops.empty())
            f.longest_loop_mm = s.loops.front();
          f.median_edge_mm = s.medianEdge;
          f.area_mm2 = s.area;
          continue;
        }
        OriginOf(origin, f);
        f.piece = PieceRowOf(name, origin);
        if (const auto fi = Measure::DescribeFaceAt(bodies[i], idx)) {
          f.kind = fi->kind;
          f.area_mm2 = fi->area;
          // Centroid: lets an importer match a specific face geometrically
          // (an importer's shell/draft face queries -> our stable face names).
          f.centroid = Xyz(fi->centroid);
          // Outward unit surface normal at the centroid: lets an agent tell a
          // +X wall from a -X wall without a separate select_face round-trip.
          f.normal = Xyz(fi->normal);
          // Radius/axis of a cylinder, sphere, cone or torus. Computed here
          // since C3 and emitted only by query_geometry until now, so the
          // obvious listing did not carry the obvious number.
          if (fi->hasRadius)
            f.radius = fi->radius;
          if (fi->hasAxis)
            f.axis = Xyz(fi->axis);
        }
        // A point ON a planar face, and how far it is from the face's edge:
        // what a sketch on the face is centred on and sized by. The
        // centroid is neither -- an annulus's lies in its hole. Planar faces
        // only: the search is a sampling, and on a thread's spline faces it
        // cost more than the rest of the listing.
        const auto in = f.kind.value_or("") == "plane"
                            ? Measure::FaceInsetAt(bodies[i], idx)
                            : std::nullopt;
        if (in) {
          f.inside_point = Xyz(in->point);
          if (in->hasInset)
            f.inset_mm = in->inset;
        }
      }
      const std::vector<std::vector<std::string>> joins =
          bodies[i].elementMap.edgeNames.empty()
              ? std::vector<std::vector<std::string>>{}
              : EdgeFaceNames(bodies[i]);
      const std::vector<bool> smooth = bodies[i].elementMap.edgeNames.empty()
                                           ? std::vector<bool>{}
                                           : Measure::SmoothEdges(bodies[i]);
      for (const auto& [idx, name] : bodies[i].elementMap.edgeNames) {
        const topo::ElementOrigin origin = topo::DecodeElementName(name);
        if (!filter.Matches(origin))
          continue;
        matchedEdges++;
        ElementEdge& e = row.edges.emplace_back();
        e.index = idx;
        e.name = name;
        OriginOf(origin, e);
        e.piece = PieceRowOf(name, origin);
        // The faces it joins, by name: "the edges where the top meets the
        // walls" is what a fillet or a chamfer is, and an edge's own name
        // comes from whichever face named it first, so it cannot say.
        if (idx >= 0 && static_cast<size_t>(idx) < joins.size())
          e.faces = joins[static_cast<size_t>(idx)];
        // Nothing to blend: the faces either side meet tangentially, or it
        // is a seam. A fillet there is "no suitable edges", not a radius
        // problem.
        if (idx >= 0 && static_cast<size_t>(idx) < smooth.size())
          e.smooth = static_cast<bool>(smooth[static_cast<size_t>(idx)]);
        if (const auto ei = Measure::DescribeEdgeAt(bodies[i], idx)) {
          e.kind = ei->kind;
          e.length_mm = ei->length;
          if (ei->hasRadius)
            e.radius = ei->radius;
          // Midpoint: lets an importer match a specific edge geometrically
          // (an importer's fillet/chamfer edge queries → our stable edge
          // names).
          e.midpoint = Xyz(ei->midpoint);
        }
      }
      // What is NOT here. This listing walks the element map, so a FACE the
      // map never named is invisible: it cannot be threaded, picked,
      // filleted or fitted, and the listing looks complete. A bore drilled
      // in one end of a handle came back with no cylinder at all while the
      // hole was plainly in the solid, and the only clue anywhere was that a
      // screw in it read as interference
      // (docs/modeling/toponaming.md#how-each-operation-names-its-output).
      //
      // Faces only: an EDGE is named when something needs it, so a plain box
      // has six named faces and no named edges, and counting those would be
      // noise rather than a signal.
      int shapeFaces = 0;
      for (TopExp_Explorer ex(bodies[i].shape.GetShape(), TopAbs_FACE);
           ex.More(); ex.Next())
        ++shapeFaces;
      row.body = i;
      row.name = bodies[i].name;
      row.created_by = bodies[i].createdBy;
      row.job_part = bodies[i].jobPartId;
      row.unnamed_faces = std::max(
          0, shapeFaces - static_cast<int>(bodies[i].elementMap.names.size()));
      if (walls) {
        const auto w = ThinnestWall(bodies[i]);
        if (w)
          row.thinnest_wall_mm = *w;
      }
      if (walls && !bodies[i].IsMesh() && bodies[i].shape.IsValid()) {
        const auto w = row.thinnest_wall_mm;
        DraftAngles draft;
        draft.xy = DefaultDraftAngleDeg(bodies[i], PlaneType::XY, w);
        draft.xz = DefaultDraftAngleDeg(bodies[i], PlaneType::XZ, w);
        draft.yz = DefaultDraftAngleDeg(bodies[i], PlaneType::YZ, w);
        row.draft_angle_deg = draft;
      }
    }
    if (filter.Any()) {
      answer.matched_faces = matchedFaces;
      answer.matched_edges = matchedEdges;
      if (matchedFaces + matchedEdges == 0)
        answer.why = filter.WhyNothing(bodies);
    }
    return remote::Answer(answer);
  }
  return std::nullopt;
}

} // namespace remote
