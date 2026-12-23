// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/OccurrencePanel.h"

#include "ui/AskReference.h"

#include "cad/CADMaterials.h"
#include "core/Angles.h"
#include "core/AssemblySolve.h"
#include "core/ContactFollower.h"
#include "core/DatumFrame.h" // DisplayName (a published Frame connector)
#include "core/Measure.h"
#include "core/PatternMate.h"
#include "core/Spring.h"
#include "core/SpringEquilibrium.h"
#include "core/features/HolePatternFeature.h"
#include "core/fem/SimDocument.h"
#include "ui/AppActionsInternal.h" // SlotSim (a simulation lays a part up)
#include "ui/AssemblyActions.h"
#include "ui/AssemblyCutActions.h"
#include "ui/AssemblyCutTool.h"
#include "ui/AttachTool.h"
#include "ui/BackgroundJobs.h"
#include "ui/DockLayout.h" // PanelHeading
#include "ui/DocumentSlots.h"
#include "ui/ExprInput.h"     // expression-capable numeric fields
#include "ui/FeatureEditor.h" // PickSlot, kMateSessionSlot (mate slot rows)
#include "ui/FileDialogs.h"
#include "ui/FlexibleActions.h"
#include "ui/FloatingWindow.h"
#include "ui/Icons.h"
#include "ui/JointTool.h"
#include "ui/ListSelection.h"
#include "ui/MotionActions.h"
#include "ui/OpeningActions.h"
#include "ui/OpeningTool.h"
#include "ui/PanelLayout.h" // LeftLabel / WrapRow (readable at dock width)
#include "ui/PanelTitles.h"
#include "ui/PreviewFeature.h" // BeginToolWindowFrame (mate session window)
#include "ui/ReactionActions.h"
#include "ui/RouteActions.h"
#include "ui/RoutePanel.h"
#include "ui/RouteTool.h" // UnofferedConnectorNotes
#include "ui/SelectionPipeline.h"
#include "ui/SequencePlayback.h"
#include "ui/SpringActions.h"
#include "ui/TextFit.h"
#include "ui/Theme.h" // ElevatedWindowBorder
#include "ui/ToleranceActions.h"
#include "ui/Widgets.h"

#include "core/io/Serialization.h" // RelationKindToString

#include "imgui.h"

#include <glm/gtc/quaternion.hpp> // eulerAngles, quat(vec3)
#include <glm/trigonometric.hpp>  // degrees, radians

#include <algorithm>
#include <cctype>
#include <cfloat>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <expected>
#include <filesystem>
#include <optional>
#include <string>

namespace ui {

namespace {
std::string PartNameById(const AppState& state, uint64_t partId) {
  for (const PartSlot& s : state.parts)
    if (s.kind == DocKind::Part && s.id == partId)
      return s.name;
  return "(missing part)";
}

// A5: an occurrence references a part OR an assembly, so the panel resolves
// both — and says which, since "Gangway" placed as a unit behaves differently
// from a part (it is one row, one selection, one explode step).
std::string RefNameById(const AppState& state, const Occurrence& o) {
  const DocKind want =
      o.refKind == OccurrenceRef::Assembly ? DocKind::Assembly : DocKind::Part;
  for (const PartSlot& s : state.parts)
    if (s.kind == want && s.id == o.partId)
      return s.name;
  return o.refKind == OccurrenceRef::Assembly ? "(missing assembly)"
                                              : "(missing part)";
}

// The tab index of an occurrence's referenced document, for "Open".
std::optional<size_t> RefSlotIndex(const AppState& state, const Occurrence& o) {
  const DocKind want =
      o.refKind == OccurrenceRef::Assembly ? DocKind::Assembly : DocKind::Part;
  for (size_t i = 0; i < state.parts.size(); i++)
    if (state.parts[i].kind == want && state.parts[i].id == o.partId)
      return i;
  return std::nullopt;
}

const char* MateTypeLabel(MateType t) {
  switch (t) {
  case MateType::Fastened:
    return "fastened";
  case MateType::Revolute:
    return "revolute";
  case MateType::Slider:
    return "slider";
  case MateType::Cylindrical:
    return "cylindrical";
  case MateType::Planar:
    return "planar";
  case MateType::Ball:
    return "ball";
  }
  return "?";
}

// The mate list and its selected-mate editor. The create/edit session's
// controls (connector slot rows, flip, accept/cancel) live in the floating
// Tool window (DrawMateToolWindow below, U7c).
// What a relation row's tail says: the kind and, where it was made from
// teeth, the counts — "gear 14:13", "internal 13:40", "epicyclic 14/40".
std::string RelationTail(const Relation& r) {
  char buf[64];
  if ((r.kind == RelationKind::Gear || r.kind == RelationKind::Chain) &&
      r.teethA > 0 && r.teethB > 0) {
    std::snprintf(buf, sizeof(buf), "%s %d:%d",
                  r.internal ? "internal"
                             : DocumentIO::RelationKindToString(r.kind),
                  r.teethA, r.teethB);
    return buf;
  }
  if (r.kind == RelationKind::Epicyclic && r.terms.size() == 3) {
    if (r.planetTeethSun > 0)
      std::snprintf(buf, sizeof(buf), "epicyclic %d/%d stepped %d:%d",
                    r.terms[0].teeth, r.terms[1].teeth, r.planetTeethSun,
                    r.planetTeethRing);
    else
      std::snprintf(buf, sizeof(buf), "epicyclic %d/%d", r.terms[0].teeth,
                    r.terms[1].teeth);
    return buf;
  }
  if (r.kind == RelationKind::Planet && r.terms.size() == 3) {
    std::snprintf(buf, sizeof(buf), "planet %d on %d", r.terms[2].teeth,
                  r.terms[0].teeth);
    return buf;
  }
  if (r.kind == RelationKind::Table2D) {
    std::snprintf(buf, sizeof(buf), "table 2-D %zux%zu", r.table2d.x.size(),
                  r.table2d.y.size());
    return buf;
  }
  if (r.kind == RelationKind::Intermittent) {
    if (r.intermittent.slots > 0)
      std::snprintf(buf, sizeof(buf), "geneva %d", r.intermittent.slots);
    else
      std::snprintf(buf, sizeof(buf), "%s %.4g",
                    r.intermittent.table.empty() ? "step" : "table step",
                    r.intermittent.step.value);
    return buf;
  }
  return DocumentIO::RelationKindToString(r.kind);
}

// Relations (docs/assemblies/relations.md#in-the-app): listed with what
// they were made from, edited in the tool window from a double-click, and
// made there too — Add relation opens it in create mode.
void DrawRelationsSection(AppState& state) {
  AssemblyDocument& asmDoc = *state.assembly;
  // Shown as soon as there is a mate a relation could couple: Add relation
  // lives here, so an assembly with none yet still needs the section.
  const bool anyDof = std::any_of(
      asmDoc.GetMates().begin(), asmDoc.GetMates().end(), [](const Mate& m) {
        return assembly::MateHasDof(m.type, MateDof::Rotation) ||
               assembly::MateHasDof(m.type, MateDof::Offset);
      });
  if (asmDoc.RelationCount() == 0 && !anyDof)
    return;
  if (!SectionHeader("Relations###rel_section",
                     static_cast<int>(asmDoc.RelationCount()), true))
    return;
  uint64_t remove = 0;
  std::vector<uint64_t> relOrder;
  for (const Relation& r : asmDoc.GetRelations())
    relOrder.push_back(r.id);
  for (Relation& r : asmDoc.GetRelations()) {
    const std::string rid = std::to_string(r.id);
    // A side may be a mate inside a flexible placement (v129).
    const Mate* a = assembly::MateAtPath(asmDoc, r.mateAPath, r.mateA,
                                         AssemblyResolverFor(state));
    const Mate* b = assembly::MateAtPath(asmDoc, r.mateBPath, r.mateB,
                                         AssemblyResolverFor(state));
    const auto mateName = [](const Mate* m) {
      return m == nullptr      ? std::string("?")
             : m->name.empty() ? "mate " + std::to_string(m->id)
                               : m->name;
    };
    ListRowSpec row;
    row.glyph = r.error.empty() ? ICON_FA_GEARS : ICON_FA_TRIANGLE_EXCLAMATION;
    if (!r.error.empty())
      row.glyphColor = ImVec4(0.95f, 0.5f, 0.4f, 1.0f);
    std::string members; // a relation over several mates: every member
    std::string memberTip;
    for (size_t k = 0; k < r.terms.size(); k++) {
      const RelationTerm& t = r.terms[k];
      const std::string m = mateName(assembly::MateAtPath(
          asmDoc, t.path, t.mate, AssemblyResolverFor(state)));
      members += (k ? " – " : "") + m;
      char term[160];
      if (r.kind == RelationKind::Table2D)
        std::snprintf(term, sizeof(term), "%s%s %s", k ? ", " : "",
                      assembly::RelationTermRole(r, k).c_str(), m.c_str());
      else
        std::snprintf(term, sizeof(term), "%s%s %s (%.5g)", k ? ", " : "",
                      assembly::RelationTermRole(r, k).c_str(), m.c_str(),
                      t.coefficient.value);
      memberTip += term;
    }
    // Unnamed, a row reads as what it moves: a planet relation as its
    // planet, an epicyclic as its sun; the tail says the kind.
    if (r.kind == RelationKind::Planet && r.terms.size() == 3)
      members = mateName(assembly::MateAtPath(asmDoc, r.terms[2].path,
                                              r.terms[2].mate,
                                              AssemblyResolverFor(state)));
    else if (r.kind == RelationKind::Epicyclic && !r.terms.empty())
      members = mateName(assembly::MateAtPath(asmDoc, r.terms[0].path,
                                              r.terms[0].mate,
                                              AssemblyResolverFor(state)));
    row.label = (!r.name.empty() ? r.name
                 : r.HasTerms()  ? members
                                 : mateName(a) + " – " + mateName(b)) +
                "###rel_row_" + rid;
    row.selected = IsSelected(state, SelectionItem::Kind::Relation, r.id);
    row.tail = RelationTail(r);
    std::string tip;
    if (r.TwoInputs()) {
      tip = memberTip + (r.kind == RelationKind::Sum
                             ? ": the driven mate follows the sum of x and y"
                             : ": the driven mate follows the table of x "
                               "and y");
    } else if (r.HasTerms()) {
      char k[64];
      std::snprintf(k, sizeof(k), ", constant %.5g", r.phase.value);
      tip = memberTip + k;
    } else if (r.kind == RelationKind::Intermittent) {
      const Relation::Intermittent& im = r.intermittent;
      char buf[256];
      std::snprintf(buf, sizeof(buf),
                    "%s steps %s by %.4g%s once every %.4g deg, over %.4g "
                    "deg from %.4g deg",
                    mateName(a).c_str(), mateName(b).c_str(), im.step.value,
                    r.dofB == MateDof::Rotation ? " deg" : " mm",
                    im.periodDeg.value, im.durationDeg.value,
                    im.startDeg.value);
      tip = buf;
      if (!im.table.empty())
        tip += ", following a table of " + std::to_string(im.table.size()) +
               " points";
    } else {
      char buf[256];
      std::snprintf(buf, sizeof(buf), "%s drives %s, ratio %.5g, phase %.5g",
                    mateName(a).c_str(), mateName(b).c_str(), r.ratio.value,
                    r.phase.value);
      tip = buf;
    }
    if (!r.held.empty())
      tip += "\n" + r.held;
    if (!r.error.empty())
      tip += "\n" + r.error;
    row.tooltip = tip;
    row.menuId = "###rel_ctx_" + rid;
    row.menu = [&state, &remove, id = r.id]() {
      if (ImGui::MenuItem("Edit###rel_edit"))
        EditAssemblyRelation(state, id);
      ImGui::Separator();
      if (ImGui::MenuItem("Delete###rel_delete"))
        remove = id;
    };
    const ListRowResult res = ListRow(row);
    if (res.clicked)
      ListRowClicked(state, SelectionItem::Kind::Relation, r.id, relOrder,
                     /*ownKindOnly=*/true);
    if (res.doubleClicked)
      EditAssemblyRelation(state, r.id);
  }
  if (anyDof && ImGui::Button(ICON_FA_PLUS " Add relation###rel_add"))
    NewAssemblyRelation(state);
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip("Couple mates: a gear pair, an internal gear, a linear "
                      "slide, an epicyclic train with its planets, a "
                      "Geneva carry, a cam contact, or a sum of two "
                      "inputs.");
  if (remove != 0) {
    SnapshotAssembly(state);
    asmDoc.RemoveRelation(remove);
    if (state.asmEditRelation == remove)
      state.asmEditRelation = 0;
    SolveActiveAssembly(state);
  }
}

// The mate's glyph is the glyph of the toolbar button that makes that type,
// so the list and the bar agree (they had drifted apart on four of six).
const char* MateGlyph(MateType t) {
  switch (t) {
  case MateType::Fastened:
    return CommandIcon("assembly.mate_fastened");
  case MateType::Revolute:
    return CommandIcon("assembly.mate_revolute");
  case MateType::Slider:
    return CommandIcon("assembly.mate_slider");
  case MateType::Cylindrical:
    return CommandIcon("assembly.mate_cylindrical");
  case MateType::Planar:
    return CommandIcon("assembly.mate_planar");
  case MateType::Ball:
    return CommandIcon("assembly.mate_ball");
  }
  return kUnknownIcon;
}

// A FLEXIBLE placement's inside, under its row
// (docs/assemblies/README.md#flexible-sub-assemblies): the occurrences that
// move and the mates that move them, read-only and addressed by path. A part
// row selects that part in the viewport -- where it drags within its mate --
// and a mate row selects the part the mate moves. Editing them happens on the
// sub-assembly's own tab; what is posed here is this placement's.
void DrawFlexibleChildren(AppState& state, const Occurrence& F) {
  const std::vector<const Occurrence*> moving =
      MovingInnerOccurrences(state, F);
  const std::vector<const Mate*> mates = InnerDofMates(state, F);
  if (moving.empty() && mates.empty())
    return;
  const std::string fid = std::to_string(F.id);
  ImGui::Indent();
  // No tree push: the rows below keep the flat "###occ_in_<unit>_<part>" ids
  // the rest of the panel uses.
  const std::string head = std::to_string(moving.size()) + " moving, " +
                           std::to_string(mates.size()) +
                           (mates.size() == 1 ? " mate" : " mates") +
                           "###occ_flex_" + fid;
  const bool open =
      ImGui::TreeNodeEx(head.c_str(), ImGuiTreeNodeFlags_DefaultOpen |
                                          ImGuiTreeNodeFlags_NoTreePushOnOpen |
                                          ImGuiTreeNodeFlags_SpanAvailWidth);
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip("What moves inside '%s' in this assembly. Click a part "
                      "to select it; drag it in the viewport to turn or slide "
                      "it within its mate.",
                      F.name.c_str());
  if (open) {
    ImGui::Indent();
    for (const Occurrence* in : moving) {
      const std::string iid = std::to_string(in->id);
      ListRowSpec row;
      row.glyph =
          in->refKind == OccurrenceRef::Assembly ? ICON_FA_CUBES : ICON_FA_CUBE;
      row.label = (in->name.empty() ? "occurrence " + iid : in->name) +
                  "###occ_in_" + fid + "_" + iid;
      row.selected = IsInnerOccurrenceSelected(state, F.id, in->id);
      const Mate* by = InnerMateDriving(state, F, in->id);
      row.tail = by != nullptr ? MateTypeLabel(by->type) : "rides";
      row.tooltip =
          "Moves inside '" + F.name + "' (path [" + fid + "], " + iid + ")" +
          (by != nullptr ? "\nDrag it in the viewport to move it "
                           "within its " +
                               std::string(MateTypeLabel(by->type)) + " mate"
                         : "\nRides on another moving part");
      if (ListRow(row).clicked)
        SelectInnerOccurrence(state, F.id, in->id);
    }
    for (const Mate* m : mates) {
      const std::string mid = std::to_string(m->id);
      ListRowSpec row;
      row.glyph = MateGlyph(m->type);
      row.label = (m->name.empty() ? "mate " + mid : m->name) +
                  "###occ_inmate_" + fid + "_" + mid;
      const bool rot = assembly::MateHasDof(m->type, MateDof::Rotation);
      const std::optional<double> v =
          assembly::MateDofAt(*state.assembly, {F.id}, m->id,
                              rot ? MateDof::Rotation : MateDof::Offset,
                              AssemblyResolverFor(state));
      // What its configuration holds wins: that is where the part stands.
      std::optional<double> held;
      if (const AssemblyDocument* sub = FlexibleSub(state, F))
        if (const Configuration* c = sub->ConfigurationFor(F.configurationId))
          if (const MateOverride* h = c->OverrideForMate(m->id))
            if (rot ? h->rotation.has_value() : h->offset.has_value())
              held = rot ? *h->rotation : *h->offset;
      if (held || v) {
        const double show = held ? *held : *v;
        char tail[48];
        std::snprintf(tail, sizeof(tail), rot ? "%s%.1f deg" : "%s%.2f mm",
                      held ? "held " : "",
                      rot ? angles::ToDegrees(show) : show);
        row.tail = tail;
      }
      row.selected = IsInnerOccurrenceSelected(state, F.id, m->b.occurrenceId);
      row.tooltip = std::string(MateTypeLabel(m->type)) + " inside '" + F.name +
                    "', as this placement has it posed (path [" + fid +
                    "], mate " + mid +
                    ").\nA motion study or a relation can drive it.";
      if (ListRow(row).clicked && IsMovingInner(state, F, m->b.occurrenceId))
        SelectInnerOccurrence(state, F.id, m->b.occurrenceId);
    }
    ImGui::Unindent();
  }
  ImGui::Unindent();
}

// The openings cut in a panel (docs/assemblies/routing.md
// #openings-in-the-gui), under the panel's row: what passes, an error said
// in the row; a click opens it in the Opening tool, the menu removes it.
void DrawOpeningChildren(AppState& state, const Occurrence& panel) {
  AssemblyDocument& a = *state.assembly;
  std::vector<uint64_t> ids;
  for (const Opening& op : a.GetOpenings())
    if (op.panelOccurrence == panel.id)
      ids.push_back(op.id);
  if (ids.empty())
    return;
  ImGui::Indent();
  uint64_t remove = 0;
  for (const uint64_t id : ids) {
    const Opening& op = *a.FindOpeningById(id);
    const std::string sid = std::to_string(id);
    ListRowSpec row;
    row.glyph = ICON_FA_DOOR_OPEN;
    row.label = (op.name.empty() ? "Opening " + sid : op.name) +
                "###occ_opening_" + sid;
    row.selected = OpeningToolOpen(state) && state.openingSession &&
                   state.openingSession->editing == id;
    std::string what;
    for (const OpeningThrough& t : op.through) {
      if (!what.empty())
        what += ", ";
      if (t.route != 0) {
        const Route* r = a.FindRouteById(t.route);
        what += "route '" + (r ? r->name : sid) + "'";
      } else {
        const Occurrence* o = a.FindById(t.occurrenceId);
        what += "'" + (o ? o->name : std::to_string(t.occurrenceId)) + "'";
      }
    }
    if (!op.error.empty()) {
      row.tail = "error";
      row.labelColor = ImVec4(0.95f, 0.45f, 0.40f, 1.0f);
    } else if (op.study != 0) {
      row.tail = "over a motion";
    } else if (op.allowance && op.allowance->part != 0) {
      row.tail = "grommet";
    }
    row.tooltip = "Cut where " + what + " passes" +
                  (op.error.empty() ? "" : "\n" + op.error) +
                  "\nClick to change it in the Opening tool";
    row.menuId = "###occ_opening_ctx_" + sid;
    row.menu = [&remove, id]() {
      if (ImGui::MenuItem("Remove opening###occ_opening_rm"))
        remove = id;
    };
    if (ListRow(row).clicked)
      EditOpeningInTool(state, id);
  }
  ImGui::Unindent();
  if (remove != 0)
    EditRoutesOffFrame(
        state, "Removing the opening",
        [remove](AppState& st, const RouteEditOutcome*) {
          std::string why;
          return RemoveOpening(st, remove, &why) ? std::string() : why;
        },
        nullptr);
}

void DrawMatesSection(AppState& state) {
  AssemblyDocument& asmDoc = *state.assembly;

  if (state.mateTool.active && state.mateTool.previewMateId)
    return; // the Tool window owns the mid-preview UI; hide the transient mate

  if (!SectionHeader("Mates###mate_section",
                     static_cast<int>(asmDoc.MateCount()), true))
    return;
  if (asmDoc.MateCount() == 0) {
    TextDisabledWrapped("None. Use the mate tools in the toolbar.");
    return;
  }

  std::vector<uint64_t> mateOrder;
  for (const Mate& mate : asmDoc.GetMates())
    mateOrder.push_back(mate.id);
  bool wantDelete = false;
  uint64_t wantTorsion = 0;
  for (const Mate& mate : asmDoc.GetMates()) {
    const std::string mid = std::to_string(mate.id);
    ListRowSpec row;
    // A joint mate (docs/assemblies/README.md#joints-and-attachment) shows
    // what it is -- its kind -- and what the last solve said of it: holding,
    // or held apart (its faces pulled off each other: a check, not an error).
    const bool apart = mate.hold == HoldState::HeldApart;
    const bool failed = MateErrored(mate);
    // A pattern mate (docs/assemblies/README.md#pattern-mates) has its own
    // glyph and its hole count in the tail; one whose holes do not line up
    // a broken link, the distance in the tooltip.
    const bool pattern = assembly::IsPatternMate(mate);
    const bool misaligned =
        pattern && mate.error.starts_with("holes do not line up");
    row.glyph = misaligned   ? ICON_FA_LINK_SLASH
                : failed     ? ICON_FA_TRIANGLE_EXCLAMATION
                : apart      ? ICON_FA_LINK_SLASH
                : mate.joint ? ICON_FA_FIRE_FLAME_SIMPLE
                : pattern    ? CommandIcon("assembly.mate_pattern")
                             : MateGlyph(mate.type);
    if (failed)
      row.glyphColor = ImVec4(0.95f, 0.5f, 0.4f, 1.0f);
    else if (apart)
      row.glyphColor = ImVec4(0.95f, 0.75f, 0.25f, 1.0f);
    // WHICH two occurrences: a column of "Mate [revolute]" said nothing
    // until each one was clicked.
    const std::string joins =
        OccurrenceLabel(state, asmDoc, mate.a.occurrenceId) + " – " +
        OccurrenceLabel(state, asmDoc, mate.b.occurrenceId);
    row.label = (mate.name.empty() ? joins : mate.name) + "###mate_row_" + mid;
    row.selected = IsSelected(state, SelectionItem::Kind::Mate, mate.id);
    const std::string kind =
        mate.joint
            ? std::string(DocumentIO::JointKindToString(mate.joint->kind)) +
                  (mate.type == MateType::Fastened
                       ? std::string()
                       : std::string(", ") + MateTypeLabel(mate.type))
            : std::string(MateTypeLabel(mate.type));
    row.tail = kind;
    if (pattern) {
      const auto side = assembly::ResolveConnectorPattern(
          mate.a, asmDoc, PartResolverFor(state), AssemblyResolverFor(state));
      row.tail = side ? std::to_string(side->pattern->Holes().size()) + " holes"
                      : std::string("pattern");
    }
    const char* verdict =
        !mate.joint ? ""
        : apart     ? "\nheld apart"
        : mate.hold == HoldState::Holding || mate.hold == HoldState::Placed
            ? "\nholding"
            : "";
    row.tooltip = joins + " (" + (pattern ? std::string("pattern") : kind) +
                  (mate.joint ? " joint" : "") + ")" + verdict +
                  (!mate.error.empty() ? "\n" + mate.error : std::string()) +
                  "\nDouble-click to edit";
    row.menuId = "###mate_ctx_" + mid;
    row.menu = [&state, &wantDelete, &wantTorsion, id = mate.id]() {
      if (ImGui::MenuItem("Edit###mate_edit"))
        StartMateEdit(state, id);
      // docs/assemblies/README.md#springs-in-the-gui: offered on every
      // mate, so one that does not turn says why under its row.
      if (ImGui::MenuItem("Add torsion spring###mate_add_torsion"))
        wantTorsion = id;
      ImGui::Separator();
      ListRowContext(state, SelectionItem::Kind::Mate, id,
                     /*ownKindOnly=*/true);
      const std::string del =
          DeleteLabel(SelectedIds(state, SelectionItem::Kind::Mate).size(),
                      "mate") +
          "###mate_delete";
      if (ImGui::MenuItem(del.c_str()))
        wantDelete = true;
    };
    const ListRowResult res = ListRow(row);
    if (res.clicked)
      ListRowClicked(state, SelectionItem::Kind::Mate, mate.id, mateOrder,
                     /*ownKindOnly=*/true, /*clickClears=*/true);
    if (res.doubleClicked)
      StartMateEdit(state, mate.id);
    if (state.springsPanel.torsionMate == mate.id &&
        !state.springsPanel.torsionWhy.empty()) {
      ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.45f, 0.40f, 1.0f));
      ImGui::TextWrapped("%s", state.springsPanel.torsionWhy.c_str());
      ImGui::PopStyleColor();
    }
  }
  if (wantTorsion != 0) {
    std::string why;
    AppState::SpringsPanel& panel = state.springsPanel;
    if (const uint64_t id = MakeTorsionSpringOn(state, wantTorsion, &why)) {
      panel.torsionMate = 0;
      panel.torsionWhy.clear();
      panel.open = id; // its rate, free angle and preload, to set
      panel.refusal.clear();
      panel.reveal = true;
    } else {
      panel.torsionMate = wantTorsion;
      panel.torsionWhy = why;
    }
  }
  if (wantDelete)
    DeleteSelection(state);
}

namespace {
// One range row of the Edit Mate window: a checkbox that limits the value
// and its [min, max]. A new range starts CLOSED at where the mate stands --
// the one bound derived from the mate rather than a literal -- and is
// widened from there. An edit that would leave the value outside is not
// applied; `note` says why.
void LimitRow(AppState& state, Mate* sel, RangedValue v, const char* label,
              std::string& note) {
  const bool deg = v == RangedValue::Rotation;
  std::optional<MateRange>* slot =
      v == RangedValue::Rotation ? &sel->rotationRange
      : v == RangedValue::Offset ? &sel->offsetRange
      : v == RangedValue::Dx     ? &sel->dxRange
                                 : &sel->dyRange;
  ImGui::PushID(label);
  bool on = slot->has_value();
  if (ImGui::Checkbox("###limit_on", &on)) {
    SnapshotAssembly(state);
    const double at = assembly::RangedValueOf(*sel, v);
    if (on)
      *slot = MateRange{at, at};
    else
      slot->reset();
    note.clear();
    SolveActiveAssembly(state);
  }
  ImGui::SameLine();
  if (!slot->has_value()) {
    ImGui::TextDisabled("%s: free", label);
    ImGui::PopID();
    return;
  }
  // Each end its own field, and each may be an expression of the variables
  // (docs/assemblies/README.md#numbers-that-are-expressions): Ctrl+click
  // `swing / 2` keeps the link, and the end follows the variable.
  double mm[2] = {(*slot)->min.value, (*slot)->max.value};
  std::string texts[2] = {(*slot)->min.expr, (*slot)->max.expr};
  if (deg) {
    mm[0] = glm::degrees(mm[0]);
    mm[1] = glm::degrees(mm[1]);
  }
  ImGui::TextUnformatted(deg ? "(deg)" : "(mm)");
  bool changed = false;
  for (int end = 0; end < 2; end++) {
    const std::string text = std::string(end == 0 ? "Min" : "Max") +
                             (end == 0 ? "###limit_min" : "###limit_max");
    ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x * 0.5f);
    changed |= ExprBoundDrag(state, text.c_str(), &mm[end], &texts[end],
                             deg ? 1.0f : 0.1f, 0.0, 0.0, "%.3f");
    if (ImGui::IsItemActivated())
      SnapshotAssembly(state);
  }
  if (changed) {
    Mate trial = *sel;
    std::optional<MateRange>* tslot =
        v == RangedValue::Rotation ? &trial.rotationRange
        : v == RangedValue::Offset ? &trial.offsetRange
        : v == RangedValue::Dx     ? &trial.dxRange
                                   : &trial.dyRange;
    *tslot = deg ? MateRange{glm::radians(mm[0]), glm::radians(mm[1])}
                 : MateRange{mm[0], mm[1]};
    (*tslot)->min.expr = texts[0];
    (*tslot)->max.expr = texts[1];
    std::string why = assembly::MateRangeProblem(trial);
    if (why.empty())
      why = assembly::RangeRefusal(trial, v, assembly::RangedValueOf(trial, v));
    if (why.empty()) {
      if ((*slot)->min.expr != texts[0] || (*slot)->max.expr != texts[1])
        SnapshotAssembly(state); // a text committed is one edit
      *slot = *tslot;
      sel->exprError.clear();
      note.clear();
      SolveActiveAssembly(state);
    } else {
      note = why;
    }
  }
  ImGui::PopID();
}

// The cone row of a ball mate: its half-angle, starting at the tilt it has.
void ConeRow(AppState& state, Mate* sel, std::string& note) {
  ImGui::PushID("cone");
  bool on = sel->coneRad.has_value();
  if (ImGui::Checkbox("###cone_on", &on)) {
    SnapshotAssembly(state);
    if (on)
      sel->coneRad = ExprAngle::FromRadians(
          assembly::RangedValueOf(*sel, RangedValue::Cone));
    else
      sel->coneRad.reset();
    note.clear();
    SolveActiveAssembly(state);
  }
  ImGui::SameLine();
  if (!sel->coneRad) {
    ImGui::TextDisabled("Cone: free");
    ImGui::PopID();
    return;
  }
  double d = sel->coneRad->Degrees();
  std::string text = sel->coneRad->expr;
  const bool changed = ExprBoundDrag(state, "Cone (deg)###limit_cone", &d,
                                     &text, 1.0f, 0.0, 180.0, "%.3f");
  if (ImGui::IsItemActivated())
    SnapshotAssembly(state);
  if (changed) {
    Mate trial = *sel;
    trial.coneRad = ExprAngle::FromDegrees(d);
    trial.coneRad->expr = text;
    std::string why = assembly::MateRangeProblem(trial);
    if (why.empty())
      why = assembly::MateOutsideRange(trial);
    if (why.empty()) {
      if (sel->coneRad->expr != text)
        SnapshotAssembly(state); // a text committed is one edit
      sel->coneRad = trial.coneRad;
      note.clear();
      SolveActiveAssembly(state);
    } else {
      note = why;
    }
  }
  ImGui::PopID();
}
} // namespace

// Find range (docs/assemblies/README.md#finding-a-mates-range): the mate's
// DOF driven each way until the parts first collide, as a `mate_range` job.
// While it runs the button is its bar and Cancel; once landed, each end and
// what it hits, and Set as limits (one undo step).
static void DrawFindRange(AppState& state, Mate* sel) {
  if (sel->type != MateType::Revolute && sel->type != MateType::Slider &&
      sel->type != MateType::Cylindrical)
    return;
  if (BackgroundJob* job = FindBackgroundJob(state, "mate_range")) {
    JobProgress bar;
    bar.status = job->label;
    bar.fraction = job->fraction.load();
    bar.cancelAsked = job->cancel.load();
    bar.cancelId = "###mate_range_cancel";
    bar.cancelTip = "Stops the search; nothing is found.";
    if (DrawJobProgress(bar))
      job->cancel.store(true);
    return;
  }
  std::vector<std::pair<MateDof, const char*>> dofs;
  if (sel->type == MateType::Cylindrical) {
    dofs = {{MateDof::Rotation, "Find angle range###mate_find_range_rotation"},
            {MateDof::Offset, "Find offset range###mate_find_range_offset"}};
  } else {
    dofs = {
        {sel->type == MateType::Slider ? MateDof::Offset : MateDof::Rotation,
         "Find range###mate_find_range"}};
  }
  for (size_t k = 0; k < dofs.size(); k++) {
    if (k > 0)
      ImGui::SameLine();
    if (ImGui::SmallButton(dofs[k].second)) {
      std::string why;
      state.mateRangeRefusal.clear();
      if (!StartMateRange(
              state, {sel->id, dofs[k].first},
              [](AppState& s, const MateRangeOutcome& o) {
                if (o.overtaken) {
                  s.mateRangeLast.reset();
                  s.mateRangeRefusal = std::string("Range not found: ") +
                                       kMateRangeOvertaken + "; find it again";
                  return;
                }
                s.mateRangeLast = std::make_shared<MateRangeOutcome>(o);
              },
              &why))
        state.mateRangeRefusal = why;
    }
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("Turn or slide the mate each way from where it "
                        "stands until a part it moves first touches "
                        "another, and say where.");
  }
  if (const MateRangeOutcome* last = ShownMateRange(state, sel->id)) {
    const motion::RangeResult& r = last->result;
    if (!last->error.empty()) {
      TextDisabledWrapped("Range not found: " + last->error);
    } else {
      const auto endLine = [&](const char* word, const motion::RangeEnd& e) {
        const std::string text =
            std::string(word) + ": " + motion::RangeEndText(r, e);
        if (e.state == motion::RangeEnd::State::Collides)
          ImGui::TextWrapped("%s", text.c_str());
        else
          TextDisabledWrapped(text);
      };
      endLine("Max", r.up);
      endLine("Min", r.down);
      for (const motion::RangePair& x : r.excluded)
        TextDisabledWrapped("Left out, already clashing where it stands: " +
                            x.aName + " / " + x.bName);
      std::string why;
      const auto limits = FoundLimits(r, 0.0, &why);
      ImGui::BeginDisabled(!limits.has_value());
      if (ImGui::SmallButton("Set as limits###mate_range_apply") && limits) {
        std::string refused;
        if (!ApplyMateRange(state, sel->id, last->ask.dof, limits->first,
                            limits->second, &refused))
          state.mateRangeRefusal = refused;
        else
          state.mateRangeRefusal.clear();
      }
      ImGui::EndDisabled();
      if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("%s", limits ? "Write the range found as the "
                                         "mate's limits (one undo step)."
                                       : why.c_str());
    }
  }
  if (!state.mateRangeRefusal.empty())
    TextDisabledWrapped(state.mateRangeRefusal);
}

// The limits section of the Edit Mate window: one row per value the type
// frees (docs/assemblies/README.md#mate-limits), and what the last edit
// was held at or refused for.
void DrawMateLimitFields(AppState& state, Mate* sel, std::string& note) {
  const std::vector<RangedValue> freed = assembly::RangedValuesFor(sel->type);
  if (freed.empty())
    return;
  ImGui::SeparatorText("Limits");
  for (RangedValue v : freed) {
    switch (v) {
    case RangedValue::Rotation:
      LimitRow(state, sel, v, sel->type == MateType::Planar ? "Spin" : "Angle",
               note);
      break;
    case RangedValue::Offset:
      LimitRow(state, sel, v, sel->type == MateType::Planar ? "Gap" : "Offset",
               note);
      break;
    case RangedValue::Dx:
      LimitRow(state, sel, v, "Slide x", note);
      break;
    case RangedValue::Dy:
      LimitRow(state, sel, v, "Slide y", note);
      break;
    case RangedValue::Cone:
      ConeRow(state, sel, note);
      break;
    }
  }
  if (!note.empty())
    TextDisabledWrapped(note);
  DrawFindRange(state, sel);
}

// A mate's degrees of freedom, by type -- what the panel's "Selected mate"
// section held, drawn by the mate tool's Edit Mate window now
// (docs/ui/panels.md#assembly-tab-the-model-panel). Each field is one undo step
// per drag.
void DrawMateDofFields(AppState& state, Mate* sel) {
  // Mate limits (docs/assemblies/README.md#mate-limits): a field stops at
  // its range, as a drag does, and says so; a range edit that would leave
  // the mate outside it is not applied, and says why.
  static std::string s_limitNote;
  const auto stopped = [&](RangedValue v, double wanted, double got) {
    if (wanted != got)
      s_limitNote = "held at its " + std::string(assembly::RangedValueName(v)) +
                    " limit " + assembly::FormatRangedValue(v, got);
    else
      s_limitNote.clear();
  };
  auto angleDof = [&](const char* label) {
    double deg = sel->rotation.Degrees();
    std::string text = sel->rotation.expr;
    const std::optional<MateRange> r =
        assembly::RangedValuesFor(sel->type).empty() ||
                sel->type == MateType::Fastened
            ? std::nullopt
            : sel->rotationRange;
    const double lo = r ? glm::degrees(r->min.value) : -DBL_MAX;
    const double hi = r ? glm::degrees(r->max.value) : DBL_MAX;
    const bool changed =
        ExprBoundDrag(state, label, &deg, &text, 1.0f, lo, hi, "%.3f");
    if (ImGui::IsItemActivated())
      SnapshotAssembly(state);
    if (changed) {
      if (text != sel->rotation.expr)
        SnapshotAssembly(state); // a text committed is one edit
      const double want = glm::radians(deg);
      sel->rotation = assembly::ClampToRange(r, want);
      sel->rotation.expr = text;
      stopped(RangedValue::Rotation, want, sel->rotation);
      SolveActiveAssembly(state);
    }
  };
  auto offsetDof = [&](const char* label) {
    const std::optional<MateRange> r = sel->offsetRange;
    double at = sel->offset.value;
    std::string text = sel->offset.expr;
    const bool changed = ExprBoundDrag(state, label, &at, &text, 0.1f,
                                       r ? r->min.value : -DBL_MAX,
                                       r ? r->max.value : DBL_MAX, "%.3f");
    if (ImGui::IsItemActivated())
      SnapshotAssembly(state);
    if (changed) {
      if (text != sel->offset.expr)
        SnapshotAssembly(state); // a text committed is one edit
      const double want = at;
      sel->offset = assembly::ClampToRange(r, want);
      sel->offset.expr = text;
      stopped(RangedValue::Offset, want, sel->offset);
      SolveActiveAssembly(state);
    }
  };
  switch (sel->type) {
  case MateType::Revolute:
    angleDof("Angle (deg)");
    break;
  case MateType::Slider:
    offsetDof("Offset");
    break;
  case MateType::Cylindrical:
    angleDof("Angle (deg)");
    offsetDof("Offset");
    break;
  case MateType::Planar: {
    double dxy[2] = {sel->dx.value, sel->dy.value};
    const bool changed = ExprDragFloat2(state, "Slide (x,y)", dxy, 0.1f);
    if (ImGui::IsItemActivated())
      SnapshotAssembly(state);
    if (changed) {
      // A slide dragged by hand is a number again (bind one from the RPC
      // or the limits).
      sel->dx.expr.clear();
      sel->dy.expr.clear();
      sel->dx = assembly::ClampToRange(sel->dxRange, dxy[0]);
      sel->dy = assembly::ClampToRange(sel->dyRange, dxy[1]);
      stopped(sel->dx != dxy[0] ? RangedValue::Dx : RangedValue::Dy,
              sel->dx != dxy[0] ? dxy[0] : dxy[1],
              sel->dx != dxy[0] ? sel->dx : sel->dy);
      SolveActiveAssembly(state);
    }
    angleDof("Spin (deg)");
    offsetDof("Gap");
    break;
  }
  case MateType::Ball: {
    glm::dvec3 euler = glm::degrees(glm::eulerAngles(sel->ballRotation));
    const bool changed =
        ExprDragFloat3(state, "Rotation (deg)", &euler.x, 1.0f);
    if (ImGui::IsItemActivated())
      SnapshotAssembly(state);
    if (changed) {
      const glm::dquat want = glm::dquat(glm::radians(euler));
      sel->ballRotation = assembly::ClampToCone(sel->coneRad, want);
      if (sel->ballRotation != want)
        s_limitNote =
            "held at its cone " +
            assembly::FormatRangedValue(RangedValue::Cone, sel->coneRad->value);
      else
        s_limitNote.clear();
      SolveActiveAssembly(state);
    }
    break;
  }
  case MateType::Fastened:
    // No DOF, but the twist about the connector axis is still AUTHORED here:
    // Flip answers "which side", this answers "which way up". Without it the
    // tool window's Rotate could set an angle nothing could read back.
    angleDof("Angle (deg)");
    break;
  }
  DrawMateLimitFields(state, sel, s_limitNote);
}

// What the motion row shows while a run is in flight: how far in, how long
// it has been, and a way out. `samples` is the study's, which is what the
// worker's fraction is a fraction OF.
//
// This used not to cover the whole wait: StartMotionRun copies every document
// under the assembly before the worker exists, no frame is drawn while it
// does, and on a real assembly that was seconds. It is ~11 ms since those
// copies stopped re-deriving geometry they were handed
// (docs/assemblies/README.md#background-motion-copies-without-regenerating), so
// the bar now starts about when the button is pressed.
void DrawMotionProgress(BackgroundJob& job, int samples) {
  const double f = job.fraction.load();
  const double elapsed = std::chrono::duration<double>(
                             std::chrono::steady_clock::now() - job.started)
                             .count();
  // The same widget the import modal draws (ui/Widgets.h), which is where
  // the "indeterminate rather than a bar at 0%" rule this used to restate
  // now lives.
  char overlay[64];
  JobProgress bar;
  if (f >= 0.0 && samples > 0) {
    const int done =
        std::clamp(static_cast<int>(f * samples + 0.5), 0, samples);
    std::snprintf(overlay, sizeof(overlay), "sample %d / %d   %.0fs", done,
                  samples, elapsed);
    bar.fraction = f;
  } else {
    std::snprintf(overlay, sizeof(overlay), "starting   %.0fs", elapsed);
  }
  bar.overlay = overlay;
  // The widget's own Cancel, as every job's (ui/Widgets.h): a request the
  // worker reads between samples, disabled once asked, since a second
  // request means nothing.
  const bool asked = job.cancel.load();
  bar.cancelAsked = asked;
  bar.cancelId = "###motion_cancel";
  bar.cancelTip = "Stops after the current sample and keeps the ones already "
                  "checked: the result comes back marked incomplete.";
  if (DrawJobProgress(bar))
    job.cancel.store(true);
  if (asked)
    TextDisabledWrapped("finishing the current sample");
}
} // namespace

// The name of the occurrence an id refers to (its label, else its part name).
// At ui:: scope, not in the anonymous namespace above: the Configurations
// panel's assembly arm lists occurrences and has to name them the same way.
std::string OccurrenceLabel(const AppState& state,
                            const AssemblyDocument& asmDoc, uint64_t occId) {
  const Occurrence* o = asmDoc.FindById(occId);
  if (!o)
    return "(missing)";
  return o->name.empty() ? PartNameById(state, o->partId) : o->name;
}

namespace {

// A study's holds (docs/assemblies/README.md#holding-a-second-mate): a row
// per hold -- the mate, its value in its own unit, Remove -- and an Add
// that holds a mate where it stands. Each change goes through
// SetMotionHolds, which refuses with the words set_motion_study uses, and
// a refusal stays under the rows until the next change.
void DrawMotionHolds(AppState& state, MotionStudy& sel) {
  ImGui::TextDisabled("Holds");
  const std::vector<MotionHold> had = sel.holds;
  const auto apply = [&](std::vector<MotionHold> holds) {
    std::string err;
    if (SetMotionHolds(state, sel.id, std::move(holds), &err))
      state.motionHoldRefusal.clear();
    else
      state.motionHoldRefusal = err;
  };
  std::optional<std::vector<MotionHold>> change;
  for (size_t k = 0; k < had.size(); k++) {
    const MotionHold& h = had[k];
    const bool rot = h.dof == MateDof::Rotation;
    const std::string id = std::to_string(k);
    LeftLabel(MateLabelAt(state, h.path, h.mate).c_str());
    double v = rot ? angles::ToDegrees(h.value) : h.value;
    const float removeW = ButtonWidth("Remove");
    ImGui::SetNextItemWidth(
        std::max(40.0f, ImGui::GetContentRegionAvail().x - removeW -
                            ImGui::GetStyle().ItemSpacing.x));
    if (ExprInputDouble(state, ("###motion_hold_value_" + id).c_str(), &v,
                        rot ? "%.4g deg" : "%.4g mm") &&
        std::isfinite(v)) {
      std::vector<MotionHold> next = had;
      next[k].value = rot ? angles::ToRadians(v) : v;
      if (next[k].value != h.value)
        change = std::move(next);
    }
    ImGui::SameLine();
    if (ImGui::SmallButton(("Remove###motion_hold_remove_" + id).c_str())) {
      std::vector<MotionHold> next = had;
      next.erase(next.begin() + static_cast<std::ptrdiff_t>(k));
      change = std::move(next);
    }
    // A hold that no longer stands (its mate deleted, the configuration
    // now holding it) says so on its row, as the run would refuse it.
    if (const std::string whyNot =
            motion::WhyNotHold(*state.assembly, sel, k, PartResolverFor(state),
                               AssemblyResolverFor(state));
        !whyNot.empty())
      ImGui::TextColored(ImVec4(0.9f, 0.4f, 0.4f, 1.0f), "%s", whyNot.c_str());
  }
  // Add: any mate that turns or slides, held where it stands now. The
  // driver and the mates already held are listed too, and refused in words,
  // as the RPC refuses them.
  LeftLabel("Hold");
  if (ImGui::BeginCombo("###motion_hold_add", "Add a hold...")) {
    for (const DofMateChoice& c : DofMateChoices(state))
      for (const bool turn : {true, false}) {
        if (turn ? !c.rotation : !c.offset)
          continue;
        std::string key = std::to_string(c.mate);
        if (!c.path.empty())
          key = std::to_string(c.path.front()) + "_" + key;
        const std::string item =
            c.label +
            (c.rotation && c.offset ? (turn ? " (turn)" : " (slide)") : "") +
            "###motion_hold_add_" + key + (turn ? "_r" : "_o");
        if (ImGui::Selectable(item.c_str(), false)) {
          MotionHold h;
          h.mate = c.mate;
          h.path = c.path;
          h.dof = turn ? MateDof::Rotation : MateDof::Offset;
          h.value = assembly::MateDofAt(*state.assembly, c.path, c.mate, h.dof,
                                        AssemblyResolverFor(state))
                        .value_or(0.0);
          std::vector<MotionHold> next = had;
          next.push_back(std::move(h));
          change = std::move(next);
        }
      }
    ImGui::EndCombo();
  }
  if (change)
    apply(std::move(*change));
  if (!state.motionHoldRefusal.empty())
    ImGui::TextColored(ImVec4(0.9f, 0.4f, 0.4f, 1.0f), "%s",
                       state.motionHoldRefusal.c_str());
}

// What the Nearest approach asks (motion_clearance's of, against,
// within_mm, limit and mode): a part, or every moving / visible one; the
// distance, a tenth of the assembly's size until one is typed (Auto goes
// back to it); how many pairs; mesh or exact.
void DrawMotionNearestAsk(AppState& state) {
  AppState::MotionNearestAsk& ask = state.motionNearest;
  const AssemblyDocument& asmDoc = *state.assembly;
  const auto pick = [&](const char* label, const char* id, uint64_t& chosen,
                        const char* every) {
    const Occurrence* cur = chosen ? asmDoc.FindById(chosen) : nullptr;
    if (cur == nullptr)
      chosen = 0; // gone: the default again
    LeftLabel(label);
    if (!ImGui::BeginCombo(id, cur ? cur->name.c_str() : every))
      return;
    if (ImGui::Selectable((std::string(every) + id + "_all").c_str(),
                          chosen == 0))
      chosen = 0;
    for (const Occurrence& o : asmDoc.GetOccurrences())
      if (o.visible &&
          ImGui::Selectable((o.name + id + "_" + std::to_string(o.id)).c_str(),
                            chosen == o.id))
        chosen = o.id;
    ImGui::EndCombo();
  };
  pick("Of", "###motion_nearest_of", ask.of, "Every moving part");
  pick("Against", "###motion_nearest_against", ask.against,
       "Every visible part");
  const units::System u = state.ActiveUnits();
  const double per = units::MmPerLength(u.length);
  LeftLabel(
      (std::string("Within (") + units::ToString(u.length) + ")").c_str());
  ImGui::SetNextItemWidth(90.0f);
  double within = MotionNearestWithinMm(state) / per;
  if (ExprInputDouble(state, "###motion_nearest_within", &within, "%.4g") &&
      within > 0.0 && std::isfinite(within))
    ask.withinMm = within * per;
  ImGui::SameLine();
  ImGui::BeginDisabled(!(ask.withinMm > 0.0));
  if (ImGui::SmallButton("Auto###motion_nearest_within_auto"))
    ask.withinMm = 0.0;
  ImGui::EndDisabled();
  if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
    ImGui::SetTooltip("A tenth of the visible assembly's size.");
  LeftLabel("Pairs");
  ImGui::SetNextItemWidth(90.0f);
  if (ExprInputInt(state, "###motion_nearest_limit", &ask.limit))
    ask.limit = std::max(1, ask.limit);
  ImGui::SameLine();
  ImGui::Checkbox("Exact###motion_nearest_exact", &ask.exact);
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip("Ask the kernel at the samples whose mesh distance "
                      "can still hold the least gap (slower; refuses a "
                      "mesh body).");
}

// The Motion window's Nearest approach (docs/assemblies/README.md
// #nearest-approach-over-a-motion): the study's moving parts against every
// visible one, as a `motion_clearance` job. While it runs the button is its
// bar and Cancel; once landed, the nearest pairs with their gap and where.
void DrawMotionNearest(AppState& state, const MotionStudy& sel) {
  if (BackgroundJob* job = FindBackgroundJob(state, "motion_clearance")) {
    JobProgress bar;
    bar.status = job->label;
    bar.fraction = job->fraction.load();
    bar.cancelAsked = job->cancel.load();
    bar.cancelId = "###motion_nearest_cancel";
    bar.cancelTip = "Stops the measure (and a run it started); nothing is "
                    "answered.";
    if (DrawJobProgress(bar))
      job->cancel.store(true);
    return;
  }
  DrawMotionNearestAsk(state);
  const std::string whyNot =
      motion::WhyNot(*state.assembly, sel, AssemblyResolverFor(state));
  ImGui::BeginDisabled(!whyNot.empty());
  if (ImGui::SmallButton("Nearest approach###motion_nearest")) {
    std::string err;
    if (!StartMotionClearanceFromPanel(state, sel.id, &err))
      state.motionAddRefusal = err;
  }
  ImGui::EndDisabled();
  if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
    ImGui::SetTooltip("%s", !whyNot.empty()
                                ? whyNot.c_str()
                                : "What comes nearest to what over this "
                                  "study, with the gap, at each of its "
                                  "samples: the parts and the distance "
                                  "above. Runs the study first when its "
                                  "run is not current.");
  const MotionClearanceOutcome* last = ShownMotionClearance(state, sel.id);
  if (last == nullptr)
    return;
  if (!last->error.empty()) {
    TextDisabledWrapped(
        ("Nearest approach not measured: " + last->error).c_str());
    return;
  }
  const motion::NearestIn& in = *last->in;
  const units::System u = state.ActiveUnits();
  if (last->out.pairs.empty()) {
    TextDisabledWrapped(("Nothing comes within " +
                         units::FormatLength(in.withinMm, u) +
                         " over the study.")
                            .c_str());
    return;
  }
  for (const motion::NearestPair& p : last->out.pairs) {
    const std::string where =
        "sample " + std::to_string(p.sample) + " (" +
        (p.turns ? units::FormatAngle(angles::ToDegrees(p.driver), u)
                 : units::FormatLength(p.driver, u)) +
        ")";
    const std::string text =
        in.leaves[p.a].name + " / " + in.leaves[p.b].name + ": " +
        (p.clash ? "CLASH, " + units::FormatVolume(p.volumeMm3, u)
                 : units::FormatLength(p.gapMm, u)) +
        " at " + where;
    if (p.clash)
      ImGui::TextColored(ImVec4(0.9f, 0.4f, 0.4f, 1.0f), "%s", text.c_str());
    else
      TextDisabledWrapped(text.c_str());
  }
}

// Motion studies (G2): the list, an Add that picks the first mate with a
// degree of freedom, and for the active study a driver combo, a scrub
// slider, Run (a background job) and the last result's verdict. The sample
// count is a field; the range is edited over the RPC for now. A scrub is a
// look, not an edit, and pushes no undo step (the explode slider's rule).
void DrawMotionBody(AppState& state) {
  AssemblyDocument& asmDoc = *state.assembly;
  for (MotionStudy& s : asmDoc.GetMotionStudies()) {
    const bool active = state.activeMotionStudy == s.id;
    const std::string label = (s.name.empty() ? "(unnamed)" : s.name) +
                              "###motion_study_" + std::to_string(s.id);
    if (ImGui::Selectable(label.c_str(), active)) {
      state.activeMotionStudy = s.id;
      state.motionT = 0.0f;
    }
  }
  if (ImGui::SmallButton("Add study###motion_add")) {
    // The first mate that turns or slides -- this assembly's own first, then
    // one inside a flexible placement (v129). A rotation gets a full turn; a
    // slide gets a range derived from the placed part's own size, because a
    // "10 mm" default is right for a drawer and wrong for a dock.
    const std::vector<DofMateChoice> choices = DofMateChoices(state);
    const Mate* driver =
        choices.empty() ? nullptr
                        : assembly::MateAtPath(asmDoc, choices.front().path,
                                               choices.front().mate,
                                               AssemblyResolverFor(state));
    if (driver == nullptr) {
      state.motionAddRefusal =
          "no mate here turns or slides — a motion study drives a revolute, "
          "slider or cylindrical mate";
    } else {
      state.motionAddRefusal.clear();
      const std::vector<uint64_t>& path = choices.front().path;
      MotionStudy s;
      s.name = "Motion " + std::to_string(asmDoc.GetMotionStudies().size() + 1);
      s.driverMate = driver->id;
      s.driverPath = path;
      if (assembly::MateHasDof(driver->type, MateDof::Rotation)) {
        s.driverDof = MateDof::Rotation;
        s.from = 0.0;
        s.to = 2.0 * 3.14159265358979323846;
      } else {
        s.driverDof = MateDof::Offset;
        const double from =
            assembly::MateDofAt(asmDoc, path, driver->id, MateDof::Offset,
                                AssemblyResolverFor(state))
                .value_or(driver->offset);
        s.from = from;
        double reach = 10.0;
        // The placed part lives in the sub-assembly for an inner mate.
        const AssemblyDocument* owner =
            path.empty()
                ? &asmDoc
                : AssemblyDocById(state, asmDoc.FindById(path.front())->partId);
        if (const Occurrence* o =
                owner ? owner->FindById(driver->b.occurrenceId) : nullptr)
          if (const Document* pd = OccurrencePartDoc(state, *o)) {
            glm::dvec3 lo, hi;
            if (Measure::WorldBounds(pd->GetBodies(), glm::dmat4(1.0), lo, hi))
              reach = glm::length(hi - lo);
          }
        s.to = from + reach;
      }
      SnapshotAssembly(state);
      state.activeMotionStudy = asmDoc.AddMotionStudy(std::move(s));
      state.motionT = 0.0f;
    }
  }
  if (!state.motionAddRefusal.empty())
    TextDisabledWrapped(state.motionAddRefusal.c_str());

  MotionStudy* sel = asmDoc.FindMotionStudyById(state.activeMotionStudy);
  if (sel == nullptr)
    return;
  // Driver: every mate with a degree of freedom, by name -- this assembly's
  // own, then those inside each flexible placement, by path ("Pump /
  // camshaft"), which is how driver_path names them (v129).
  LeftLabel("Driver");
  const std::string curLabel =
      MateLabelAt(state, sel->driverPath, sel->driverMate);
  if (ImGui::BeginCombo("###motion_driver", curLabel.c_str())) {
    for (const DofMateChoice& c : DofMateChoices(state)) {
      std::string id = std::to_string(c.mate);
      if (!c.path.empty())
        id = std::to_string(c.path.front()) + "_" + id;
      const std::string item = c.label + "###motion_driver_" + id;
      if (ImGui::Selectable(item.c_str(), sel->driverPath == c.path &&
                                              c.mate == sel->driverMate)) {
        SnapshotAssembly(state);
        sel->driverMate = c.mate;
        sel->driverPath = c.path;
        sel->driverDof = c.rotation ? MateDof::Rotation : MateDof::Offset;
        DropMotionResult(state, sel->id);
        asmDoc.BumpVersion();
      }
    }
    ImGui::EndCombo();
  }
  const bool rot = sel->driverDof == MateDof::Rotation;
  const double k = rot ? angles::kDegPerRad : 1.0;
  // %g, not a fixed decimal: a watch's escape pinion turns one tooth on
  // 0.0104 degrees of its barrel, and "0.0 to 0.0 deg" reads as a study
  // that does nothing.
  ImGui::Text("%.4g to %.4g %s", sel->from * k, sel->to * k,
              rot ? "deg" : "mm");
  // The samples are the study's (set_motion_study {samples}): what a run,
  // its clash check and the nearest approach measure at. One undo step, the
  // run dropped; fewer than two is refused, as the RPC refuses it.
  LeftLabel("Samples");
  ImGui::SetNextItemWidth(90.0f);
  {
    ExprInt samples = sel->samples;
    if (ExprBoundInt(state, "###motion_samples", &samples, 1.0f, 2, 100000) &&
        samples.value >= 2 && !(samples == sel->samples)) {
      SnapshotAssembly(state);
      sel->samples = std::move(samples);
      DropMotionResult(state, sel->id);
      asmDoc.BumpVersion();
    }
  }
  const std::string why =
      motion::WhyNot(asmDoc, *sel, AssemblyResolverFor(state));
  if (!why.empty())
    ImGui::TextColored(ImVec4(0.9f, 0.4f, 0.4f, 1.0f), "%s", why.c_str());

  DrawMotionHolds(state, *sel);

  // The scrub: live, no snapshot.
  LeftLabel("Pose");
  if (ImGui::SliderFloat("###motion_t", &state.motionT, 0.0f, 1.0f)) {
    // The scrub poses the DOCUMENT; playback would paint over it.
    StopMotionPlayback(state);
    std::string err;
    ApplyMotionPose(state, sel->id, state.motionT, &err);
  }

  // A run is off the frame (ui/MotionActions.cpp) and reports a fraction per
  // sample, so while one is going the BUTTON ROW becomes that bar and a
  // Cancel. It used to be three greyed-out buttons and nothing else for the
  // length of the run — a responsive app that looks hung, which is exactly
  // what the STEP-import modal exists to avoid.
  //
  // The button row and nothing more. The verdict below stays up while a run
  // is in flight, because StartMotionRun deliberately does NOT erase the
  // previous result — and the first version of this drew the bar with an
  // early `return`, which threw away the very thing that was being kept. The
  // stale line is what says which run you are reading.
  if (BackgroundJob* job = FindBackgroundJob(state, "motion")) {
    DrawMotionProgress(*job, sel->samples);
  } else {
    WrapRow row;
    for (bool preview : {true, false}) {
      const char* label = preview ? "Preview motion###motion_preview"
                                  : "Validate motion###motion_run";
      row.Next(ButtonWidth(label));
      if (ImGui::SmallButton(label)) {
        // A RUN, not an edit: the study keeps the clash settings a script
        // gave it, and no undo step is pushed for pressing a button.
        RunOverride run;
        run.checkClash = !preview;
        run.clashMode = "exact";
        std::string err;
        if (!StartMotionRun(state, sel->id, &err, &run))
          state.motionAddRefusal = err;
      }
      if (ImGui::IsItemHovered())
        ImGui::SetTooltip(preview
                              ? "Solve sampled poses without collision checks."
                              : "Exact collisions at every study sample. "
                                "Standing assembly checks are separate.");
    }
    row.Next(ButtonWidth("Delete"));
    if (ImGui::SmallButton("Delete###motion_delete")) {
      SnapshotAssembly(state);
      asmDoc.RemoveMotionStudy(sel->id);
      DropMotionResult(state, sel->id);
      state.activeMotionStudy = 0;
      asmDoc.BumpVersion();
      return;
    }
  }
  if (const motion::Result* r = MotionResultFor(state, sel->id)) {
    const bool stale = MotionResultStale(state, sel->id);
    // One verdict, from core (motion::Summarize): whether it MOVED through
    // every sample first, collisions second — a preview that locks at 90
    // degrees must not read like one that works.
    const motion::Verdict v = motion::Summarize(*r, *sel, stale);
    const ImVec4 colour = v.level == motion::Verdict::Level::Good
                              ? ImVec4(0.4f, 0.85f, 0.4f, 1.0f)
                          : v.level == motion::Verdict::Level::Bad
                              ? ImVec4(0.9f, 0.4f, 0.4f, 1.0f)
                              : ImGui::GetStyleColorVec4(ImGuiCol_Text);
    ImGui::PushStyleColor(ImGuiCol_Text, colour);
    ImGui::TextWrapped("%s", v.text.c_str());
    ImGui::PopStyleColor();
    // A spring solid or past its maximum at a sample refuses the run
    // (docs/assemblies/README.md#springs), said under the verdict.
    for (const Spring& sp : asmDoc.GetSprings()) {
      if (!sp.endsResolved)
        continue;
      const spring::OverRun o =
          spring::Over(sp,
                       {sp.endOccA, sp.endOccB, sp.endLocalA, sp.endLocalB,
                        sp.endFrameA, sp.endFrameB},
                       asmDoc, *r);
      if (o.refused.empty())
        continue;
      ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.9f, 0.4f, 0.4f, 1.0f));
      // Its kind named: "Torsion spring 'Return' is wound past ...".
      std::string kind = spring::KindName(sp.kind);
      kind[0] = static_cast<char>(std::toupper(kind[0]));
      if (sp.kind == SpringKind::Torsion)
        kind += " spring";
      ImGui::TextWrapped("%s %s", kind.c_str(), o.refused.c_str());
      ImGui::PopStyleColor();
    }
    if (r->checkedClashes && !stale)
      ImGui::TextDisabled("Reused %zu pair results; executed %zu",
                          r->pairsCached, r->pairsChecked - r->pairsCached);

    // What a run is FOR once it has run: watch it, and take it away. Both
    // refuse the same way the export always has — no result, a stale one,
    // or a sample with no pose.
    const std::string no = MotionPlaybackRefusal(state, sel->id);
    const bool playingThis = state.motionPlaybackStudy == sel->id;
    WrapRow transport;
    // One button whose label changes: one ###id, so the test engine and the
    // widget-id lint see one widget.
    const std::string playLabel =
        std::string(playingThis && state.motionPlaying ? "Pause" : "Play") +
        "###motion_play";
    transport.Next(ButtonWidth(playLabel.c_str()));
    ImGui::BeginDisabled(!no.empty());
    if (ImGui::SmallButton(playLabel.c_str())) {
      if (playingThis && state.motionPlaying) {
        state.motionPlaying = false;
      } else {
        std::string why;
        if (!StartMotionPlayback(state, sel->id, &why))
          state.motionAddRefusal = why;
      }
    }
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
      ImGui::SetTooltip("%s", no.empty() ? "Play the poses this run made, "
                                           "in the viewport only: nothing "
                                           "is solved or changed."
                                         : no.c_str());
    if (playingThis) {
      transport.Next(ButtonWidth("Stop"));
      if (ImGui::SmallButton("Stop###motion_stop"))
        StopMotionPlayback(state);
    }
    const bool canSave = FileDialogsAvailable();
    const char* exportLabel = "Export GLB...###motion_export";
    transport.Next(ButtonWidth(exportLabel));
    ImGui::BeginDisabled(!no.empty() || !canSave);
    if (ImGui::SmallButton(exportLabel))
      ExportMotionDialog(state, sel->id);
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
      ImGui::SetTooltip("%s", !no.empty() ? no.c_str()
                              : !canSave
                                  ? "No file dialog here; export_motion "
                                    "{study, path} writes the same file."
                                  : "An animated GLB of this run (for a 3D "
                                    "viewer), 24 samples "
                                    "a second.");
    if (playingThis) {
      const size_t n = r->samples.size();
      const size_t at =
          std::min(n - 1, static_cast<size_t>(state.motionPlaybackPos + 0.5));
      const bool rotDof = sel->driverDof == MateDof::Rotation;
      ImGui::TextDisabled("%s sample %zu of %zu (%.4g %s)",
                          state.motionPlaying ? "Playing" : "Paused at", at,
                          n - 1, r->samples[at].value * (rotDof ? k : 1.0),
                          rotDof ? "deg" : "mm");
    }
  } else {
    ImGui::TextWrapped("Not run yet: Preview solves every sample, Validate "
                       "also checks collisions.");
  }
  DrawMotionNearest(state, *sel);

  // A video of the study (docs/assemblies/README.md#motion-video). It needs
  // no run — the frames are posed, not replayed — so it sits outside the
  // result's block, under the GLB export. While one is being made the button
  // becomes its bar and Cancel, as the run's buttons do.
  if (BackgroundJob* job = FindBackgroundJob(state, "motion-video")) {
    JobProgress bar;
    bar.status = job->label;
    bar.fraction = job->fraction.load();
    bar.cancelAsked = job->cancel.load();
    bar.cancelId = "###motion_video_cancel";
    bar.cancelTip = "Stops after the frame being captured; no file is left "
                    "behind.";
    if (DrawJobProgress(bar))
      job->cancel.store(true);
  } else {
    const std::string whyNot =
        motion::WhyNot(asmDoc, *sel, AssemblyResolverFor(state));
    const bool canSave =
        FileDialogsAvailable() || state.saveDialogAnswer.has_value();
    const char* videoLabel = "Export animation...###motion_video";
    ImGui::BeginDisabled(!whyNot.empty() || !canSave);
    if (ImGui::SmallButton(videoLabel))
      ExportMotionVideoDialog(state, sel->id);
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
      ImGui::SetTooltip(
          "%s", !whyNot.empty() ? whyNot.c_str()
                : !canSave
                    ? "No file dialog here; export_motion_video {study, "
                      "path} writes the same file."
                    : "A video of the study from this view: MP4, WebM or "
                      "GIF (ffmpeg), or PNG frames. The file type picks.");
    if (const auto& last = state.motionVideoLast) {
      if (last->ok)
        TextDisabledWrapped(
            ("Wrote " +
             std::filesystem::path(last->plan.path).filename().string() + " (" +
             std::to_string(last->framesWritten) + " frames, " +
             std::to_string(last->plan.width) + "x" +
             std::to_string(last->plan.height) + ")")
                .c_str());
      else
        TextDisabledWrapped(("Video not written: " + last->error).c_str());
    }
  }
}

// Exploded views (A4): persistent named views; the ACTIVE one + factor are
// transient display state. Activating (or sliding the factor) never touches
// the document — the offset composes into rendered transforms only.
void DrawExplodeBody(AppState& state) {
  AssemblyDocument& asmDoc = *state.assembly;

  // "None" + one selectable per view; the active one drives the display.
  if (ImGui::Selectable("None##explode", state.activeExplodedView == 0)) {
    state.activeExplodedView = 0;
    state.gpu.syncedDocumentVersion =
        UINT64_MAX; // display change: force resync
  }
  uint64_t deleteId = 0;
  for (ExplodedView& v : asmDoc.GetExplodedViews()) {
    // The id goes in the LABEL, not a PushID(int) scope: an integer scope is
    // not addressable as a path segment, so no test could ever select a view
    // (docs/ui/testing.md#making-a-widget-addressable).
    const bool active = state.activeExplodedView == v.id;
    const std::string label = (v.name.empty() ? "(unnamed)" : v.name) +
                              "###explode_view_" + std::to_string(v.id);
    if (ImGui::Selectable(label.c_str(), active)) {
      state.activeExplodedView = v.id;
      state.gpu.syncedDocumentVersion = UINT64_MAX;
    }
  }
  if (ImGui::SmallButton("Add view###explode_add")) {
    SnapshotAssembly(state);
    ExplodedView v;
    v.name = "Exploded " + std::to_string(asmDoc.GetExplodedViews().size() + 1);
    state.activeExplodedView = asmDoc.AddExplodedView(std::move(v));
    state.gpu.syncedDocumentVersion = UINT64_MAX;
  }

  if (ExplodedView* sel =
          asmDoc.FindExplodedViewById(state.activeExplodedView)) {
    char name[128];
    snprintf(name, sizeof name, "%s", sel->name.c_str());
    LeftLabel("Name");
    if (ImGui::InputText("###explode_name", name, sizeof name,
                         ImGuiInputTextFlags_EnterReturnsTrue)) {
      SnapshotAssembly(state);
      sel->name = name;
      asmDoc.BumpVersion();
    }
    // Factor slider: cheap live path (matrix updates only); picking catches
    // up on the resync forced when the slider is released.
    LeftLabel("Factor");
    if (ImGui::SliderFloat("###explode_factor", &state.explodeFactor, 0.0f,
                           1.0f))
      ApplyExplodeTransforms(state);
    if (ImGui::IsItemDeactivatedAfterEdit())
      state.gpu.syncedDocumentVersion = UINT64_MAX;
    // SameLine does not wrap, so "Delete view" was drawn past the panel edge
    // at the width the dock ships at.
    WrapRow row;
    row.Next(ButtonWidth("Auto-explode"));
    if (ImGui::SmallButton(
            "Auto-explode###explode_auto")) { // radial seed, then drag
      if (AutoExplode(state, sel->id))
        state.gpu.syncedDocumentVersion = UINT64_MAX;
    }
    row.Next(ButtonWidth("Delete view"));
    if (ImGui::SmallButton("Delete view###explode_delete")) {
      SnapshotAssembly(state);
      asmDoc.RemoveExplodedView(sel->id);
      state.activeExplodedView = 0;
      state.gpu.syncedDocumentVersion = UINT64_MAX;
      asmDoc.BumpVersion();
    }
    TextDisabledWrapped("Drag the gizmo to set an occurrence's offset.");
  }
}

} // namespace

// Exploded views and Motion are the assembly's two VIEWPORT MODES: each poses
// the occurrences and is driven with a slider or a drag gizmo while you watch
// the model. They used to be two more sections in the Model dock, scrolled
// off under the occurrence tree that they were moving
// (docs/ui/panels.md#assembly-tab-the-model-panel). The one-at-a-time tool slot
// is the right home twice over — it puts the controls over the thing they move,
// and it makes the two mutually exclusive, which they have to be: both place
// the same occurrences.
void DrawExplodeToolWindow(AppState& state) {
  BeginToolWindowFrame(state, "Exploded view");
  DrawExplodeBody(state);
  ImGui::Separator();
  // Close, not Esc: the window is a way in to a display state that outlives
  // it, and it applies as you go (docs/ui/panels.md).
  if (ImGui::Button("Close###explode_close"))
    state.explodeToolOpen = false;
  ImGui::End();
}

// Where the assembly comes to rest under its springs
// (docs/assemblies/README.md#the-rest-pose-in-the-gui): with its parts'
// weight or without, left there as one undo step, and what it came to --
// each free mate's value and each spring's length and force -- or why it
// has no rest. Only an assembly with a spring shows it.
void DrawMotionSettle(AppState& state) {
  AssemblyDocument& asmDoc = *state.assembly;
  if (asmDoc.GetSprings().empty())
    return;
  static bool weight = true;
  static std::string said;
  static bool refused = false;
  static const void* saidFor = nullptr;
  if (saidFor != static_cast<const void*>(&asmDoc))
    said.clear();
  ImGui::Separator();
  ImGui::Checkbox("Weight###motion_settle_weight", &weight);
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip("Each moving part's weight, 9.81 m/s^2 down -Z, beside "
                      "the springs.");
  ImGui::SameLine();
  if (ImGui::SmallButton("Settle under springs###motion_settle")) {
    StopMotionPlayback(state);
    reactions::Request req;
    req.gravity = weight;
    saidFor = &asmDoc;
    try {
      const equilibrium::Result rest = SettleSprings(state, req, true);
      const units::System u = state.ActiveUnits();
      said = "At rest:";
      for (const equilibrium::Coordinate& c : rest.coordinates)
        said += " " + c.name + " " +
                (c.dof == MateDof::Rotation
                     ? units::FormatAngle(angles::ToDegrees(c.value), u)
                     : units::FormatLength(c.value, u)) +
                ";";
      for (const equilibrium::SpringAt& sp : rest.springs) {
        char f[48];
        if (sp.torsion) {
          std::snprintf(f, sizeof f, "%.4g N*mm", sp.momentNmm);
          said += " torsion spring " + sp.name + " " +
                  units::FormatAngle(angles::ToDegrees(sp.angleRad), u) + ", " +
                  f + ";";
          continue;
        }
        std::snprintf(f, sizeof f, "%.4g N", sp.forceN);
        said += " spring " + sp.name + " " +
                units::FormatLength(sp.lengthMm, u) + ", " + f + ";";
      }
      if (rest.dampers > 0)
        said += " dampers carry nothing at rest.";
      refused = false;
    } catch (const std::exception& e) {
      said = std::string("No rest: ") + e.what();
      refused = true;
    }
  }
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip("Let the free mates settle "
                      "where the springs and the weight balance, and leave "
                      "the assembly there. One undo step.");
  if (said.empty())
    return;
  if (refused) {
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.9f, 0.4f, 0.4f, 1.0f));
    ImGui::TextWrapped("%s", said.c_str());
    ImGui::PopStyleColor();
  } else {
    TextDisabledWrapped(said.c_str());
  }
}

void DrawMotionToolWindow(AppState& state) {
  BeginToolWindowFrame(state, "Motion");
  DrawMotionBody(state);
  DrawMotionSettle(state);
  // The assembly sequence plays on the same playback
  // (docs/assemblies/README.md#playing-and-filming-a-sequence).
  DrawSequenceSection(state);
  ImGui::Separator();
  if (ImGui::Button("Close###motion_close"))
    state.motionToolOpen = false;
  ImGui::End();
}

// Bill of materials (A4): derived rows per referenced part. The mass math
// (OCC volume properties per body) is not per-frame cheap, so the table is
// cached and recomputed only when the assembly or a referenced part changed.
// A mass a 40 px column can hold. The BOM printed raw grams — a 385 kg dock
// totalled "385169.06" — and an ImGui table cell CLIPS rather than elides, so
// what a person read was "385" under a header saying "Total g". A truncated
// number still looks like a number, which is the worst way for a bill of
// materials to be wrong: every unit mass on that screen was out by a factor
// of ten to a thousand while looking perfectly reasonable.
//
// Now core/Units: the g/kg switch this used to make per value is exactly
// what a document unit system replaces. A column of masses has to be
// comparable DOWN THE COLUMN, and "1.2 kg" over "900 g" is not.
std::string MassText(const AppState& state, double grams) {
  return units::FormatMass(grams, state.ActiveUnits());
}

// Full text on hover, for whatever the column still cannot hold. Kept
// alongside TextFit's own tooltip because a TABLE cell clips on its own,
// before any of our text lands — the column width is the table's business,
// not the string's.
void CellTooltip(const std::string& text) {
  if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
    ImGui::SetTooltip("%s", text.c_str());
}

void DrawBomWindow(AppState& state) {
  if (!state.bomWindowOpen)
    return;
  if (!state.assembly) {
    state.bomWindowOpen = false;
    return;
  }

  static BomTable cache;
  static const void* cachedAsm = nullptr;
  static uint64_t cachedKey = 0;
  // While an assembly tab is active every part doc is stashed in its slot, so
  // this folds all referenced-part versions plus the assembly's own.
  uint64_t key = state.assembly->Version();
  for (const PartSlot& s : state.parts)
    if (s.kind == DocKind::Part && s.doc)
      // SaveStamp, not Version: a part's source moves no Version.
      key = key * 1315423911ull + s.doc->SaveStamp();
  // A simulation's shells lay a part up, which its row's mass reads
  // (docs/simulation/README.md#laid-up-mass).
  for (size_t i = 0; i < state.parts.size(); i++)
    if (state.parts[i].kind == DocKind::Simulation)
      if (const fem::SimDocument* sim = SlotSim(state, i))
        for (const fem::ShellRegion& r : sim->Geometry().shells) {
          key = key * 1315423911ull + std::hash<std::string>{}(r.body) +
                r.faces.size();
          for (const fem::PlySpec& ply : r.layup.plies)
            key = key * 31 + std::hash<double>{}(ply.thicknessMm) +
                  std::hash<std::string>{}(ply.material);
          for (const fem::PlyMaterialSpec& pm : r.layup.materials)
            key = key * 31 + std::hash<double>{}(pm.densityKgM3);
        }
  if (cachedAsm != static_cast<const void*>(state.assembly.get()) ||
      cachedKey != key) {
    cache = ComputeBom(state);
    cachedAsm = state.assembly.get();
    cachedKey = key;
  }

  // A floating window, because a bill of materials is a TABLE and wants
  // width (docs/ui/panels.md#assembly-tab-the-model-panel). In the dock it was
  // two columns with material and mass stacked under each name; the five-column
  // form only appeared when the dock was wide, which it never was. The total
  // is in the title, so it reads without scrolling to the bottom.
  const std::string title = "Bill of materials" +
                            (cache.massKnown && !cache.rows.empty()
                                 ? " — " + MassText(state, cache.totalMassG)
                                 : std::string()) +
                            "###BomWindow";
  // Under the tool window when a mate or an occurrence is being edited there,
  // instead of on top of it (ui/FloatingWindow.h).
  static FloatingPlacement placement;
  ImGui::SetNextWindowSize(
      ImVec2(ImGui::GetFontSize() * 36.0f, ImGui::GetFontSize() * 28.0f),
      ImGuiCond_Appearing);
  bool open = true;
  const bool visible = BeginFloatingWindow(
      state, title, &open, placement, FloatAnchor::BelowToolWindow, 0, 0.97f);
  if (!open)
    state.bomWindowOpen = false;
  if (!visible) {
    ImGui::End();
    return;
  }
  if (cache.rows.empty()) {
    ImGui::TextDisabled("No occurrences.");
    ImGui::End();
    return;
  }
  const bool wide = true; // the window is sized for the full table

  // Sorted by the header the person clicked; until they do, bought, then
  // made, then unsourced, each in listed order
  // (docs/assemblies/README.md#part-sources).
  std::vector<const BomRow*> rows;
  for (const BomRow& r : cache.rows)
    rows.push_back(&r);
  const auto rank = [](const BomRow* r) {
    return r->source == "bought" ? 0 : r->source == "made" ? 1 : 2;
  };
  std::stable_sort(
      rows.begin(), rows.end(),
      [&](const BomRow* x, const BomRow* y) { return rank(x) < rank(y); });
  if (ImGui::BeginTable(
          "###bom_table", wide ? 6 : 2,
          ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg |
              ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_Sortable |
              ImGuiTableFlags_ScrollY,
          ImVec2(0.0f, -ImGui::GetFrameHeightWithSpacing() * 3.0f))) {
    ImGui::TableSetupScrollFreeze(0, 1);
    // Narrow: the second column carries a MASS on the stacked row, so it
    // needs room for "385.17 kg", not just for "19".
    ImGui::TableSetupColumn("Part", ImGuiTableColumnFlags_WidthStretch,
                            wide ? 1.6f : 1.3f);
    ImGui::TableSetupColumn("Qty", ImGuiTableColumnFlags_WidthStretch,
                            wide ? 0.4f : 1.0f);
    if (wide) {
      ImGui::TableSetupColumn("Source", ImGuiTableColumnFlags_WidthStretch,
                              0.9f);
      ImGui::TableSetupColumn("Material", ImGuiTableColumnFlags_WidthStretch,
                              1.2f);
      ImGui::TableSetupColumn("Unit", ImGuiTableColumnFlags_WidthStretch, 0.9f);
      ImGui::TableSetupColumn("Total", ImGuiTableColumnFlags_WidthStretch,
                              0.9f);
      ImGui::TableHeadersRow();
    }
    if (ImGuiTableSortSpecs* sort = ImGui::TableGetSortSpecs();
        sort != nullptr && sort->SpecsCount > 0) {
      const ImGuiTableColumnSortSpecs& spec = sort->Specs[0];
      const bool asc = spec.SortDirection == ImGuiSortDirection_Ascending;
      const auto less = [&](const BomRow* x, const BomRow* y) {
        switch (spec.ColumnIndex) {
        case 1:
          return x->quantity < y->quantity;
        case 2:
          return rank(x) != rank(y) ? rank(x) < rank(y)
                                    : x->process < y->process;
        case 3:
          return x->material < y->material;
        case 4:
          return x->unitMassG < y->unitMassG;
        case 5:
          return x->unitMassG * x->quantity < y->unitMassG * y->quantity;
        default:
          return x->partName < y->partName;
        }
      };
      std::stable_sort(rows.begin(), rows.end(),
                       [&](const BomRow* x, const BomRow* y) {
                         return asc ? less(x, y) : less(y, x);
                       });
    }
    for (const BomRow* rp : rows) {
      const BomRow& r = *rp;
      const std::string material = r.material.empty() ? "-" : r.material;
      // A mass that rests on a body's mass override is starred, and the
      // hover names the bodies (docs/inspect/README.md#mass-overrides).
      const char* star = r.overridden.empty() ? "" : "*";
      const std::string unit =
          r.massKnown ? MassText(state, r.unitMassG) + star : "?";
      const std::string total =
          r.massKnown ? MassText(state, r.unitMassG * r.quantity) + star : "?";
      std::string overriddenText;
      for (const std::string& b : r.overridden)
        overriddenText += (overriddenText.empty() ? "" : ", ") + b;
      // Everything about the row, for the hover — the escape hatch for
      // whatever the column still cannot hold.
      // "piece (pawn)": one part in two configurations is two lines
      const std::string label = r.configuration.empty()
                                    ? r.partName
                                    : r.partName + " (" + r.configuration + ")";
      const std::string sourceText =
          r.source == "made" ? "made: " + r.process : r.source;
      const std::string full =
          label + "  x" + std::to_string(r.quantity) + "  " + material + "  " +
          unit + " each, " + total + " total" + "\n" + sourceText +
          (r.output.empty() ? std::string() : " (" + r.output + ")") +
          (overriddenText.empty()
               ? std::string()
               : "\n* weighed by its mass override: " + overriddenText);
      ImGui::TableNextRow();
      ImGui::TableNextColumn();
      ImGui::TextUnformatted(label.c_str());
      CellTooltip(full);
      ImGui::TableNextColumn();
      ImGui::Text("%d", r.quantity);
      CellTooltip(full);
      if (wide) {
        ImGui::TableNextColumn();
        if (r.source == "unsourced")
          ImGui::TextColored(ImVec4(0.95f, 0.75f, 0.25f, 1.0f), "unsourced");
        else
          ImGui::TextUnformatted(sourceText.c_str());
        CellTooltip(full);
        ImGui::TableNextColumn();
        ImGui::TextUnformatted(material.c_str());
        CellTooltip(full);
        ImGui::TableNextColumn();
        if (r.massKnown)
          ImGui::TextUnformatted(unit.c_str());
        else
          ImGui::TextDisabled("?"); // no material/density assigned
        CellTooltip(full);
        ImGui::TableNextColumn();
        if (r.massKnown)
          ImGui::TextUnformatted(total.c_str());
        else
          ImGui::TextDisabled("?");
        CellTooltip(full);
      } else {
        // Second row: what the dropped columns were carrying.
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        ImGui::TextDisabled("%s", material.c_str());
        CellTooltip(full);
        ImGui::TableNextColumn();
        if (r.massKnown)
          ImGui::TextDisabled("%s", total.c_str());
        else
          ImGui::TextDisabled("?");
        CellTooltip(full);
      }
    }
    ImGui::TableNextRow();
    ImGui::TableNextColumn();
    ImGui::TextUnformatted("Total");
    for (int c = 1; c < (wide ? 5 : 1); ++c)
      ImGui::TableNextColumn();
    ImGui::TableNextColumn();
    if (cache.massKnown) {
      ImGui::TextUnformatted(MassText(state, cache.totalMassG).c_str());
      CellTooltip(MassText(state, cache.totalMassG));
    } else {
      ImGui::TextDisabled("?");
    }
    ImGui::EndTable();
  }
  // V2: name the reason for every "?" so a null total explains itself.
  for (const std::string& w : cache.warnings)
    ImGui::TextColored(ImVec4(0.95f, 0.75f, 0.25f, 1.0f), "%s", w.c_str());
  const bool canSave = FileDialogsAvailable();
  ImGui::BeginDisabled(!canSave);
  if (ImGui::Button("Export CSV###bom_export"))
    ExportBomDialog(state);
  ImGui::EndDisabled();
  if (!canSave && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
    ImGui::SetTooltip("Needs a system file dialog (unavailable here) - use "
                      "export_bom over the script API");
  }

  // Every placed fastener, re-derived against the stack it is IN
  // (docs/parts/README.md#checking-placed-fasteners). Next to the BOM because
  // that is where a person looks at what the assembly is MADE of, and because
  // the answer has the same shape as the mass warnings above it.
  //
  // On demand rather than every frame: it walks the whole assembly along a
  // ray per fastener. And ON DEMAND rather than never — a length derived
  // from other documents' geometry cannot be a live binding (A2), so a stack
  // that moved under a screw has to be asked about. Until now it could only
  // be asked over the script API, which means in practice it was not.
  if (ImGui::Button("Check fasteners###bom_check_fasteners")) {
    state.fastenerChecks.clear();
    for (const FastenerCheck& c : CheckFasteners(state).findings)
      state.fastenerChecks.push_back(c.part + " " + c.why);
    state.fastenerChecked = true;
  }
  if (state.fastenerChecked) {
    if (state.fastenerChecks.empty()) {
      ImGui::TextDisabled("Every fastener still fits its stack.");
    } else {
      for (const std::string& w : state.fastenerChecks)
        ImGui::TextColored(ImVec4(0.95f, 0.75f, 0.25f, 1.0f), "%s", w.c_str());
    }
  }

  // What holds each part to the ground
  // (docs/assemblies/README.md#joints-and-attachment): on demand, beside the
  // fastener check, for the same reason -- it measures the whole assembly.
  // The Model panel marks the occurrences holding a floating part.
  // A job: on a car it measures hundreds of seats and screws
  // (docs/ui/long-operations.md#the-attachment-check).
  if (BackgroundJob* job = FindBackgroundJob(state, "attachment")) {
    JobProgress bar;
    bar.status = job->label;
    bar.fraction = job->fraction.load();
    bar.cancellable = job->cancellable;
    bar.cancelAsked = job->cancel.load();
    bar.cancelId = "###bom_cancel_attachment";
    bar.cancelTip = "Stop the check: the marks the last one left stay";
    if (DrawJobProgress(bar))
      CancelBackgroundJobs(state, "attachment");
  } else if (ImGui::Button("Check attachment###bom_check_attachment")) {
    RunAttachmentCheck(state);
  }
  if (state.attachmentChecked) {
    if (!AttachmentMarksCurrent(state))
      ImGui::TextDisabled("(the assembly changed since; check again)");
    if (state.floatingOccurrences.empty() &&
        state.attachmentSummary.starts_with("all "))
      ImGui::TextDisabled("%s", state.attachmentSummary.c_str());
    else
      ImGui::TextColored(ImVec4(0.95f, 0.75f, 0.25f, 1.0f), "%s",
                         state.attachmentSummary.c_str());
  }

  // Fits, beside fasteners for the same reason fasteners are here: it is a
  // question about what the assembly is MADE of, and it is answered by
  // walking the whole thing, so it is asked for rather than run per frame.
  //
  // The assembly's own round mates ARE the pairing — nothing has to be set up
  // first (docs/tolerances/README.md#checks).
  if (ImGui::Button("Check fits###bom_check_fits")) {
    state.fitChecks.clear();
    int pass = 0, warn = 0, fail = 0, reported = 0, unverified = 0;
    for (const FitCheck& c : CheckFits(state)) {
      state.fitChecks.push_back(c.Sentence());
      if (c.status == "pass")
        pass++;
      else if (c.status == "warn")
        warn++;
      else if (c.status == "fail")
        fail++;
      else if (c.status == "reported")
        reported++;
      else
        unverified++;
    }
    // The summary counts each kind APART. An aggregate that hid unknowns
    // behind a green badge would be the one thing this check exists not to do.
    char buf[160];
    std::snprintf(buf, sizeof(buf),
                  "%d passed, %d warned, %d failed, %d reported, %d unverified",
                  pass, warn, fail, reported, unverified);
    state.fitSummary = buf;
    state.fitsChecked = true;
  }
  ImGui::SetItemTooltip(
      "Check every round joint whose two faces carry a tolerance. The mate "
      "type is the intent: a joint that moves cannot be an interference fit.");
  if (state.fitsChecked) {
    if (state.fitChecks.empty()) {
      ImGui::TextDisabled("No round mate here carries a tolerance on both "
                          "sides yet.");
    } else {
      ImGui::TextDisabled("%s", state.fitSummary.c_str());
      for (const std::string& w : state.fitChecks)
        ImGui::TextWrapped("%s", w.c_str());
    }
  }
  ImGui::End();
}

OccurrenceMenuChoice DrawOccurrenceMenu(AppState& state, uint64_t occId) {
  OccurrenceMenuChoice choice;
  const AssemblyDocument* asmDoc = state.assembly.get();
  const Occurrence* live = asmDoc ? asmDoc->FindById(occId) : nullptr;
  if (live == nullptr)
    return choice;
  const bool isSub = live->refKind == OccurrenceRef::Assembly;
  if (ImGui::MenuItem("Edit###occ_edit"))
    EditAssemblyOccurrence(state, occId);
  ListRowContext(state, SelectionItem::Kind::Occurrence, occId,
                 /*ownKindOnly=*/true);
  const std::optional<size_t> slot = RefSlotIndex(state, *live);
  const std::string item =
      std::string("Open ") + (isSub ? "assembly" : "part") + "###occ_open";
  if (ImGui::MenuItem(item.c_str(), nullptr, false, slot.has_value())) {
    choice.verb = OccurrenceMenuChoice::Verb::Open;
    choice.slot = *slot;
  }
  if (!slot && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
    ImGui::SetTooltip("%s", isSub ? "That assembly is not in this project"
                                  : "That part is not in this project");
  const size_t pickedVis = SelectedOccurrenceIds(state).size();
  const std::string visItem =
      RowActionLabel(SelectionWouldHide(state) ? "Hide" : "Show", pickedVis,
                     "occurrence") +
      "###occ_hide";
  if (ImGui::MenuItem(visItem.c_str()))
    ToggleSelectedOccurrencesVisible(state); // rows keep their places
  // One occurrence riding on another
  // (docs/assemblies/README.md#attaching-in-the-gui): the session picks
  // what it rides on; opening it changes nothing.
  if (ImGui::MenuItem(live->attachedTo != 0
                          ? "Attach to another part…###occ_attach"
                          : "Attach to…###occ_attach"))
    OpenAttachTool(state, occId);
  if (live->attachedTo != 0 &&
      ImGui::MenuItem("Detach from its part###occ_detach")) {
    choice.verb = OccurrenceMenuChoice::Verb::Detach;
    choice.occurrenceId = occId;
  }
  // A copy of the other hand where this one's reflection about one of the
  // assembly's planes stands (docs/assemblies/README.md#mirrored-occurrences).
  if (ImGui::BeginMenu("Mirror copy###occ_mirror_copy")) {
    static const struct {
      const char* label;
      glm::dvec3 normal;
    } kPlanes[] = {{"About the XZ plane###occ_mirror_xz", {0, 1, 0}},
                   {"About the YZ plane###occ_mirror_yz", {1, 0, 0}},
                   {"About the XY plane###occ_mirror_xy", {0, 0, 1}}};
    for (const auto& plane : kPlanes)
      if (ImGui::MenuItem(plane.label)) {
        choice.verb = OccurrenceMenuChoice::Verb::MirrorCopy;
        choice.occurrenceId = occId;
        choice.normal = plane.normal;
      }
    ImGui::EndMenu();
  }
  ImGui::Separator();
  const std::string del =
      DeleteLabel(SelectedOccurrenceIds(state).size(), "occurrence") +
      "###occ_delete";
  if (ImGui::MenuItem(del.c_str()))
    choice.verb = OccurrenceMenuChoice::Verb::Delete;
  return choice;
}

bool ApplyOccurrenceMenu(AppState& state, const OccurrenceMenuChoice& choice) {
  switch (choice.verb) {
  case OccurrenceMenuChoice::Verb::Open:
    SetActivePart(state, choice.slot);
    return true;
  case OccurrenceMenuChoice::Verb::Detach:
    if (!state.assembly)
      return false;
    (void)AttachOccurrence(state, choice.occurrenceId, 0, nullptr, false,
                           nullptr); // detaching refuses only what is gone
    return false;
  case OccurrenceMenuChoice::Verb::Delete:
    DeleteSelection(state);
    return true;
  case OccurrenceMenuChoice::Verb::MirrorCopy: {
    std::string why;
    const uint64_t id = AddMirrorCopy(state, choice.occurrenceId,
                                      glm::dvec3(0.0), choice.normal, {}, &why);
    if (id == 0) {
      EditAssemblyOccurrence(state, choice.occurrenceId); // where it shows
      state.asmEditRefusalFor = choice.occurrenceId;
      state.asmEditRefusal = "Mirror copy: " + why;
      return false;
    }
    SelectOccurrence(state, id);
    return true;
  }
  case OccurrenceMenuChoice::Verb::None:
    break;
  }
  return false;
}

void DrawViewportOccurrenceMenu(AppState& state) {
  AppState::OccurrenceMenuRequest& req = state.occurrenceMenu;
  const char* id = "###viewport_occ_ctx";
  if (req.open) {
    ImGui::OpenPopup(id);
    req.open = false;
  }
  if (!ImGui::BeginPopup(id))
    return;
  const Occurrence* live =
      state.assembly ? state.assembly->FindById(req.occurrenceId) : nullptr;
  if (live == nullptr) { // undone, deleted, or the tab changed under it
    ImGui::CloseCurrentPopup();
    ImGui::EndPopup();
    return;
  }
  // Which part this is: the row menu has its row beside it, this has not.
  ImGui::TextDisabled(
      "%s", OccurrenceLabel(state, *state.assembly, req.occurrenceId).c_str());
  ImGui::Separator();
  // The row menu has no such entry: a row says nothing about where.
  if (DrawAskMenuItem(state, req.item))
    req.open = true;
  const OccurrenceMenuChoice choice =
      DrawOccurrenceMenu(state, req.occurrenceId);
  ImGui::EndPopup();
  ApplyOccurrenceMenu(state, choice);
}

// The occurrence list + properties editor, drawn in the "Model" panel (where a
// part tab shows its feature tree) when an assembly tab is active. Edits
// snapshot for undo; a drag is one undo step (snapshot on IsItemActivated).
namespace {
void DrawMassItemsSection(AppState& state);
void DrawAssemblyCutsSection(AppState& state);
void DrawReactionCasesSection(AppState& state);
void DrawSpringsSection(AppState& state);
} // namespace

void DrawOccurrencePanel(AppState& state) {
  BeginModelPanel();
  PanelHeading(kPanelModel);
  if (!state.assembly) {
    ImGui::End();
    return;
  }
  AssemblyDocument& asmDoc = *state.assembly;

  if (SectionHeader("Occurrences###occ_section",
                    static_cast<int>(asmDoc.OccurrenceCount()), true)) {
    if (asmDoc.OccurrenceCount() == 0)
      TextDisabledWrapped("Empty - use Insert part on the toolbar.");

    const std::vector<uint64_t> picked = SelectedOccurrenceIds(state);
    const uint64_t primary = picked.empty() ? 0 : picked.back();
    const uint64_t bringIntoView =
        primary != state.occurrenceScrolledTo ? primary : 0;
    state.occurrenceScrolledTo = primary;

    std::vector<uint64_t> occOrder;
    for (const Occurrence& o : asmDoc.GetOccurrences())
      occOrder.push_back(o.id);
    // What a row's menu asked for, applied after the loop: several of them
    // change the list (or the document) being walked.
    OccurrenceMenuChoice choice;
    for (const Occurrence& o : asmDoc.GetOccurrences()) {
      const std::string suffix = std::to_string(o.id);
      const bool isSub = o.refKind == OccurrenceRef::Assembly;
      ListRowSpec row;
      row.glyph = isSub ? ICON_FA_CUBES : ICON_FA_CUBE;
      row.label = (o.name.empty() ? RefNameById(state, o) : o.name) +
                  "###occ_" + suffix;
      row.selected = IsOccurrenceSelected(state, o.id);
      // Hidden rows grey out, as in other CAD programs, and the eye -- on
      // hover, or always when hidden -- replaces a column of checkboxes that
      // read as "selected" rather than "shown".
      row.dimmed = !o.visible;
      row.eye = o.visible ? ListRowSpec::Eye::Shown : ListRowSpec::Eye::Hidden;
      row.eyeId = "###occ_eye_" + suffix;
      if (o.fixed)
        row.tailGlyph = ICON_FA_ANCHOR; // was "(fixed)" appended to the name
      // A rider whose hole is gone says so in the list, where a person
      // looks for what holds the assembly
      // (docs/parts/README.md#attached-and-mated).
      // It names what it rides on, so the list answers "attached to what"
      // without opening anything (docs/assemblies/README.md
      // #attaching-in-the-gui).
      std::string ridesOn;
      if (o.attachedTo != 0)
        ridesOn = OccurrenceLabel(state, asmDoc, o.attachedTo);
      if (o.attachedTo != 0)
        row.tail = o.attachError.empty()
                       ? "on " + FitText(ridesOn, ImGui::GetFontSize() * 7.0f)
                       : "hole lost";
      else if (o.flexible)
        row.tail = "flexible";
      else if (o.mirror)
        row.tail = "mirrored";
      row.tooltip =
          std::string(isSub ? "Assembly: " : "Part: ") + RefNameById(state, o) +
          (o.attachedTo == 0
               ? ""
               : "\nRides on '" + ridesOn + "'" +
                     (o.attachSeat.IsSet() ? ", seated on its faces" : "")) +
          (o.attachError.empty() ? "" : "\n" + o.attachError) +
          (o.attachWarning.empty() ? "" : "\n" + o.attachWarning) +
          (o.flexible ? "\nFlexible: its mechanism moves here" : "") +
          (o.mirror ? "\nMirrored: the part's opposite hand" : "") +
          (o.fixed ? "\nFixed (grounded)" : "") +
          (o.visible ? "" : "\nHidden") + "\nDouble-click to edit";
      // Not held to the ground, by the last Check attachment
      // (docs/assemblies/README.md#joints-and-attachment): a mark on the
      // row and the reasons in its tooltip.
      if (AttachmentMarksCurrent(state))
        if (const auto it = state.floatingOccurrences.find(o.id);
            it != state.floatingOccurrences.end()) {
          row.dotColor = ImVec4(0.95f, 0.55f, 0.20f, 1.0f);
          if (row.tail.empty())
            row.tail = "floating";
          row.tooltip += "\nNot held to the ground:";
          for (size_t k = 0; k < it->second.size() && k < 8; k++)
            row.tooltip += "\n  " + it->second[k];
          if (it->second.size() > 8)
            row.tooltip +=
                "\n  and " + std::to_string(it->second.size() - 8) + " more";
        }
      row.menuId = "###occ_ctx_" + suffix;
      row.menu = [&, occId = o.id]() {
        const OccurrenceMenuChoice c = DrawOccurrenceMenu(state, occId);
        if (c.verb != OccurrenceMenuChoice::Verb::None)
          choice = c;
      };
      const ListRowResult res = ListRow(row);
      // An armed Attach takes the row as its pick, as it takes a click on
      // the part in the viewport.
      if (res.clicked && AttachToolWantsOccurrence(state))
        AttachToolPicked(state,
                         SelectionItem{SelectionItem::Kind::Occurrence, o.id});
      else if (res.clicked)
        ListRowClicked(state, SelectionItem::Kind::Occurrence, o.id, occOrder,
                       /*ownKindOnly=*/true);
      if (res.doubleClicked)
        EditAssemblyOccurrence(state, o.id);
      if (res.eyeClicked)
        SetOccurrencesVisible(state, {o.id}, !o.visible);
      if (o.id == bringIntoView && !ImGui::IsItemVisible())
        ImGui::SetScrollHereY(0.5f);
      if (choice.verb != OccurrenceMenuChoice::Verb::None)
        break; // the list, or the document, is about to change
      if (o.flexible)
        DrawFlexibleChildren(state, o);
      DrawOpeningChildren(state, o);
    }
    if (ApplyOccurrenceMenu(state, choice)) {
      ImGui::End();
      return; // a different document, or the list we walked just changed
    }
  }

  DrawMatesSection(state);
  DrawRoutesSection(state); // docs/assemblies/routing.md#in-the-gui
  DrawSpringsSection(state);
  DrawAssemblyCutsSection(state); // docs/assemblies/README.md#assembly-cuts
  DrawMassItemsSection(state);
  DrawReactionCasesSection(state);
  DrawRelationsSection(state);

  ImGui::End();
}

namespace {

// The assembly's mass items (docs/assemblies/README.md#mass-items): a row
// each, its mass and basis at the right; the open one's name, mass, basis
// and note edited in place (each an undo step) and a delete. They are added
// by add_mass_item, which says where: a position is never assumed, so the
// panel has no "add here".
// The assembly's cuts (docs/assemblies/README.md#assembly-cuts-in-the-gui):
// what each cuts, an error said in the row; a click opens it in the Cut
// tool, the menu pushes it into the parts or removes it.
void DrawAssemblyCutsSection(AppState& state) {
  AssemblyDocument& a = *state.assembly;
  if (!SectionHeader("Cuts###asm_cuts_section",
                     static_cast<int>(a.GetCuts().size()), false))
    return;
  if (a.GetCuts().empty()) {
    TextDisabledWrapped("None. Cut on the toolbar makes a hole or a slot "
                        "through the parts here, each part left as "
                        "designed.");
    return;
  }
  const auto status = AssemblyCutStatus(state);
  uint64_t remove = 0, open = 0, push = 0;
  bool pushAll = false;
  const AssemblyCutSession* session = state.assemblyCutSession.get();
  for (const AssemblyCut& c : a.GetCuts()) {
    const std::string sid = std::to_string(c.id);
    ListRowSpec row;
    row.glyph = ICON_FA_BORE_HOLE;
    row.label = (c.name.empty() ? "Cut " + sid : c.name) + "###asm_cut_" + sid;
    row.selected = AssemblyCutToolOpen(state) && state.assemblyCutSession &&
                   state.assemblyCutSession->editing == c.id;
    const auto it = status.find(c.id);
    const size_t parts = it == status.end() ? 0 : it->second.leaves.size();
    if (it != status.end() && !it->second.error.empty()) {
      row.tail = "error";
      row.labelColor = ImVec4(0.95f, 0.45f, 0.40f, 1.0f);
      row.tooltip = it->second.error;
    } else {
      row.tail = std::to_string(parts) + (parts == 1 ? " part" : " parts");
      for (const assembly::CutLeaf& leaf : it->second.leaves)
        row.tooltip += (row.tooltip.empty() ? "Cuts " : ", ") + leaf.path;
    }
    row.tooltip += "\nClick to change it in the Cut tool";
    row.menuId = "###asm_cut_ctx_" + sid;
    row.menu = [&remove, &push, id = c.id]() {
      // docs/assemblies/README.md#pushing-a-cut-into-the-parts
      if (ImGui::MenuItem("Push into the parts###asm_cut_push"))
        push = id;
      if (ImGui::MenuItem("Remove cut###asm_cut_rm"))
        remove = id;
    };
    if (ListRow(row).clicked)
      open = c.id;
    // A push refused says why under its row, and when what stopped it is
    // the part's other placements, offers to push into them too.
    if (session != nullptr && session->pushRefused == c.id &&
        !session->pushWhy.empty()) {
      ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.45f, 0.40f, 1.0f));
      ImGui::TextWrapped("%s", session->pushWhy.c_str());
      ImGui::PopStyleColor();
      if (session->pushPlacements &&
          ImGui::SmallButton(
              ("Push into every placement###asm_cut_push_all_" + sid)
                  .c_str())) {
        push = c.id;
        pushAll = true;
      }
    }
  }
  if (open != 0)
    EditAssemblyCutInTool(state, open);
  if (push != 0)
    (void)PushAssemblyCutFromGui(state, push, pushAll);
  if (remove != 0) {
    std::string why;
    (void)DeleteAssemblyCut(state, remove, &why);
  }
}

void DrawMassItemsSection(AppState& state) {
  AssemblyDocument& asmDoc = *state.assembly;
  std::vector<MassItem>& items = asmDoc.GetMassItems();
  if (!SectionHeader("Mass items###mass_items_section",
                     static_cast<int>(items.size()), false))
    return;
  if (items.empty()) {
    TextDisabledWrapped("None. Mass with no body -- what is not modelled "
                        "yet: add_mass_item names its mass and where it "
                        "is.");
    return;
  }
  static uint64_t open = 0;
  uint64_t doomed = 0;
  for (size_t k = 0; k < items.size(); k++) {
    MassItem& item = items[k];
    const std::string id = std::to_string(item.id);
    ListRowSpec row;
    row.label = item.name + "###mass_item_" + id;
    row.selected = open == item.id;
    char tail[64];
    snprintf(tail, sizeof tail, "%.0f g, %s", item.massG,
             MassBasisName(item.basis));
    row.tail = tail;
    row.tooltip = item.place == MassItem::Place::Spread
                      ? "Spread over what it names: their mass scaled"
                  : item.place == MassItem::Place::On
                      ? "At a point of a part, moving with it"
                      : "At a point of the assembly";
    if (!item.note.empty())
      row.tooltip += "\n" + item.note;
    const ListRowResult res = ListRow(row);
    if (res.clicked)
      open = open == item.id ? 0 : item.id;
    if (open != item.id)
      continue;
    ImGui::Indent();
    char name[128];
    snprintf(name, sizeof name, "%s", item.name.c_str());
    LeftLabel("Name");
    if (ImGui::InputText(("###mass_item_name_" + id).c_str(), name, sizeof name,
                         ImGuiInputTextFlags_EnterReturnsTrue) &&
        name[0] != '\0' && item.name != name) {
      SnapshotAssembly(state);
      item.name = name;
      asmDoc.BumpVersion();
    }
    double g = item.massG;
    LeftLabel("Mass (g)");
    if (ExprInputDouble(state, ("###mass_item_mass_" + id).c_str(), &g,
                        "%.1f") &&
        g > 0.0 && std::isfinite(g) && g != item.massG) {
      SnapshotAssembly(state);
      item.massG = g;
      asmDoc.BumpVersion();
    }
    LeftLabel("Basis");
    if (ImGui::BeginCombo(("###mass_item_basis_" + id).c_str(),
                          MassBasisName(item.basis))) {
      for (const MassBasis b : {MassBasis::Unset, MassBasis::Measured,
                                MassBasis::Datasheet, MassBasis::Estimate})
        if (ImGui::Selectable(MassBasisName(b), item.basis == b) &&
            item.basis != b) {
          SnapshotAssembly(state);
          item.basis = b;
          asmDoc.BumpVersion();
        }
      ImGui::EndCombo();
    }
    char note[256];
    snprintf(note, sizeof note, "%s", item.note.c_str());
    LeftLabel("Note");
    if (ImGui::InputText(("###mass_item_note_" + id).c_str(), note, sizeof note,
                         ImGuiInputTextFlags_EnterReturnsTrue) &&
        item.note != note) {
      SnapshotAssembly(state);
      item.note = note;
      asmDoc.BumpVersion();
    }
    if (ImGui::SmallButton(("Delete###mass_item_delete_" + id).c_str()))
      doomed = item.id;
    ImGui::Unindent();
  }
  if (doomed != 0) {
    SnapshotAssembly(state);
    asmDoc.RemoveMassItem(doomed);
    open = 0;
  }
}

// The assembly's springs and dampers (docs/assemblies/README.md
// #springs-in-the-gui): a row each with its length and force where it
// stands (or why it does not stand); the open one edits its free length,
// rate and preload (a damper's damping; a torsion spring's rate, free angle
// and preload) through set_spring's action, and removes it. The Route
// tool's Spring kind makes a spring, a mate row's menu a torsion spring.
void DrawSpringsSection(AppState& state) {
  AssemblyDocument& asmDoc = *state.assembly;
  const std::vector<Spring>& springs = asmDoc.GetSprings();
  uint64_t& open = state.springsPanel.open;
  std::string& refusal = state.springsPanel.refusal;
  const char* header = "Springs###springs_section";
  if (state.springsPanel.reveal) { // a torsion spring just made: open
    ImGui::GetStateStorage()->SetInt(ImGui::GetID(header), 1);
    state.springsPanel.reveal = false;
  }
  if (!SectionHeader(header, static_cast<int>(springs.size()), false))
    return;
  if (springs.empty()) {
    TextDisabledWrapped("None. The Route tool's Spring kind makes one: drag "
                        "from a Frame to another Frame or onto a part. A "
                        "revolute or cylindrical mate's menu adds a torsion "
                        "spring.");
    return;
  }
  uint64_t doomed = 0;
  std::optional<Spring> changed;
  for (const Spring& sp : springs) {
    const std::string id = std::to_string(sp.id);
    ListRowSpec row;
    row.label = sp.name + "###spring_" + id;
    row.selected = open == sp.id;
    char tail[96];
    const auto force = std::isfinite(sp.lengthMm)
                           ? spring::ForceN(sp, sp.lengthMm, nullptr)
                           : std::nullopt;
    if (!sp.error.empty())
      snprintf(tail, sizeof tail, "refused");
    else if (sp.kind == SpringKind::Torsion)
      // Short enough to stand beside its name in the panel: a longer tail
      // is dropped, and its kind is the tooltip's first word.
      snprintf(tail, sizeof tail, "%.1f°, %.1f N*mm",
               angles::ToDegrees(sp.angleRad),
               spring::MomentNmm(sp, sp.angleRad));
    else if (force)
      snprintf(tail, sizeof tail, "%.1f mm, %.1f N", sp.lengthMm, *force);
    else
      snprintf(tail, sizeof tail, "%.1f mm", sp.lengthMm);
    row.tail = tail;
    row.tooltip = !sp.error.empty() ? sp.error : SpringDesignation(sp);
    const ListRowResult res = ListRow(row);
    if (res.clicked) {
      open = open == sp.id ? 0 : sp.id;
      refusal.clear();
    }
    if (open != sp.id)
      continue;
    ImGui::Indent();
    if (!sp.error.empty())
      TextDisabledWrapped(sp.error.c_str());
    Spring edit = sp;
    bool edited = false;
    const auto field = [&](const char* label, const char* key, double* v,
                           const char* fmt) {
      LeftLabel(label);
      double x = *v;
      const std::string wid = std::string("###spring_edit_") + key + "_" + id;
      if (ExprInputDouble(state, wid.c_str(), &x, fmt) && std::isfinite(x) &&
          x != *v) {
        *v = x;
        edited = true;
      }
    };
    if (sp.kind == SpringKind::Torsion) {
      double rate = edit.rateNmmPerRad.value_or(0.0);
      field("Rate (N*mm/rad)", "rate", &rate, "%.4g");
      edit.rateNmmPerRad = rate;
      field("Free angle (deg)", "free", &edit.freeAngleDeg, "%.2f");
      field("Preload (N*mm)", "preload", &edit.preloadNmm, "%.2f");
    } else if (sp.kind == SpringKind::Spring) {
      field("Free length (mm)", "free", &edit.freeLengthMm, "%.2f");
      if (edit.rateNPerMm) {
        double rate = *edit.rateNPerMm;
        field("Rate (N/mm)", "rate", &rate, "%.4g");
        edit.rateNPerMm = rate;
        field("Preload (N)", "preload", &edit.preloadN, "%.2f");
      } else {
        TextDisabledWrapped("Its rate is a table: set_spring changes it.");
      }
    } else {
      field("Damping (N*s/mm)", "damping", &edit.dampingNsPerMm, "%.4g");
    }
    if (edited)
      changed = edit;
    if (!refusal.empty()) {
      ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.45f, 0.40f, 1.0f));
      ImGui::TextWrapped("%s", refusal.c_str());
      ImGui::PopStyleColor();
    }
    if (ImGui::SmallButton(("Remove###spring_remove_" + id).c_str()))
      doomed = sp.id;
    ImGui::Unindent();
  }
  if (changed) {
    std::string why;
    const uint64_t id = changed->id;
    refusal = SetSpring(state, id, std::move(*changed), &why) ? "" : why;
  }
  if (doomed != 0) {
    std::string why;
    if (RemoveSpring(state, doomed, &why))
      open = 0;
    else
      refusal = why;
  }
}

// The assembly's reaction cases (docs/assemblies/README.md
// #reaction-cases-in-the-gui): a row each saying whether it balances and
// whether a mate's share is least-norm; the open one lists what each mate
// carries, draws it in the viewport (AppendReactionCaseArrows) and can be
// deleted. They are written by add_reaction_case, which says what loads
// them: a load is never assumed, so the panel has no "add".
void DrawReactionCasesSection(AppState& state) {
  AssemblyDocument& asmDoc = *state.assembly;
  const std::vector<ReactionCase>& cases = asmDoc.GetReactionCases();
  if (!SectionHeader("Reaction cases###reaction_cases_section",
                     static_cast<int>(cases.size()), false))
    return;
  if (cases.empty()) {
    TextDisabledWrapped("None. What each mate carries under stated loads, "
                        "gravity or an acceleration: add_reaction_case "
                        "names them.");
    return;
  }
  const uint64_t open = ShownReactionCase(state);
  uint64_t doomed = 0;
  for (const ReactionCase& c : cases) {
    const std::string id = std::to_string(c.id);
    std::string why;
    const auto solved = SolvedReactionCase(state, asmDoc, c, &why);
    ListRowSpec row;
    row.label = c.name + "###reaction_case_" + id;
    row.selected = open == c.id;
    row.tail = !solved ? "refused"
               : solved->solution.determinate
                   ? "balanced"
                   : "shared by " +
                         std::to_string(solved->solution.sharedAmong.size());
    row.tooltip = !solved ? why
                  : solved->solution.determinate
                      ? std::string("Every mate's share is the statics' own")
                      : std::string("Some mates share a load the statics "
                                    "cannot split: their shares are the "
                                    "least-norm one");
    if (c.motionStudy != 0) {
      const MotionStudy* st = asmDoc.FindMotionStudyById(c.motionStudy);
      const std::string study =
          st != nullptr ? "'" + st->name + "'" : std::to_string(c.motionStudy);
      if (c.worst) {
        const Mate* mt = asmDoc.FindMateById(c.worst->mate);
        row.tooltip += std::string("\nAt the largest ") +
                       reactions::QuantityName(c.worst->quantity) + " at " +
                       (mt != nullptr ? "'" + mt->name + "'"
                                      : std::to_string(c.worst->mate)) +
                       " over motion study " + study;
        if (solved && solved->sample)
          row.tooltip += ": sample " + std::to_string(*solved->sample);
        if (solved && solved->sample)
          row.tail += "  @" + std::to_string(*solved->sample);
      } else {
        row.tooltip += "\nAt sample " + std::to_string(c.sample) +
                       " of motion study " + study;
      }
      if (c.request.speedRpm || c.request.speedMmS) {
        char speed[64];
        snprintf(speed, sizeof speed, "\nWith the inertia at %g %s",
                 c.request.speedRpm ? *c.request.speedRpm : *c.request.speedMmS,
                 c.request.speedRpm ? "rpm" : "mm/s");
        row.tooltip += speed;
      }
    }
    const ListRowResult res = ListRow(row);
    if (res.clicked)
      ShowReactionCase(state, open == c.id ? 0 : c.id);
    if (open != c.id)
      continue;
    ImGui::Indent();
    if (!solved) {
      TextDisabledWrapped(why.c_str());
    } else {
      for (size_t k = 0; k < solved->problem.joints.size(); k++) {
        const reactions::Joint& j = solved->problem.joints[k];
        const reactions::JointReaction& r = solved->solution.joints[k];
        char line[200];
        snprintf(line, sizeof line, "%s  %.1f N  %.0f N*mm%s", j.name.c_str(),
                 glm::length(r.forceN), glm::length(r.momentNmm),
                 r.indeterminate ? "  (least-norm)" : "");
        ImGui::TextUnformatted(line);
      }
      char balance[96];
      snprintf(balance, sizeof balance, "Left over: %.2g N, %.2g N*mm",
               solved->solution.residualN, solved->solution.residualNmm);
      ImGui::TextDisabled("%s", balance);
    }
    const std::vector<std::string> readers = ReactionCaseReaders(state, c.id);
    ImGui::BeginDisabled(!readers.empty());
    if (ImGui::SmallButton(("Delete###reaction_case_delete_" + id).c_str()))
      doomed = c.id;
    ImGui::EndDisabled();
    if (!readers.empty() &&
        ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
      std::string tip = "A study's load reads it:";
      for (const std::string& r : readers)
        tip += "\n" + r;
      ImGui::SetTooltip("%s", tip.c_str());
    }
    ImGui::Unindent();
  }
  if (doomed != 0) {
    SnapshotAssembly(state);
    asmDoc.RemoveReactionCase(doomed);
    ShowReactionCase(state, 0);
  }
}

} // namespace

// The mate session's Tool-window contents (U7c): two connector slot rows
// (same "###slotN" convention as the feature dialogs), then the preview's
// flip/error/accept/cancel — or a Done button for a re-pick session.
void DrawMateToolWindow(AppState& state) {
  auto& tool = state.mateTool;
  AssemblyDocument& asmDoc = *state.assembly;
  Mate* editM =
      tool.editMateId ? asmDoc.FindMateById(tool.editMateId) : nullptr;
  Mate* pm =
      tool.previewMateId ? asmDoc.FindMateById(tool.previewMateId) : nullptr;
  if (tool.editMateId != 0 && editM == nullptr) {
    CancelMateTool(state); // the edited mate vanished (undo/delete)
    return;
  }

  BeginToolWindowFrame(state, editM != nullptr
                                  ? std::string("Edit Mate")
                                  : std::string(MateTypeLabel(tool.type)));

  // A connector as a slot-row value ("Bracket-2", "+ snapped edge").
  const auto connLabel = [&](const Connector& c, bool have) -> std::string {
    if (!have || c.occurrenceId == 0)
      return "";
    std::string s = OccurrenceLabel(state, asmDoc, c.occurrenceId);
    if (c.anchor.frameId != 0 || c.anchor.patternId != 0) {
      // v86: the mate as designed, by name; or a hole pattern's frame.
      const uint64_t id =
          c.anchor.patternId != 0 ? c.anchor.patternId : c.anchor.frameId;
      std::string fname = (c.anchor.patternId != 0 ? "pattern " : "frame ") +
                          std::to_string(id);
      if (const Occurrence* o = asmDoc.FindById(c.occurrenceId))
        if (const Document* part = OccurrencePartDoc(state, *o)) {
          for (const auto& f : part->GetFeatures())
            if (f->GetId() == id)
              fname = f->GetName();
          // A Frame a Template instance publishes: "Barb / seat".
          if (c.anchor.patternId == 0)
            if (std::string n = datumframe::DisplayName(*part, id); !n.empty())
              fname = std::move(n);
        }
      s += " @ " + fname;
    } else if (c.anchor.snapEdge.IsSet())
      s += " (snapped)";
    return s;
  };
  Connector a{}, b{};
  bool haveA = false, haveB = false;
  if (editM != nullptr) {
    a = editM->a;
    b = editM->b;
    haveA = haveB = true;
  } else if (pm != nullptr) {
    a = pm->a;
    b = pm->b;
    haveA = haveB = true;
  } else {
    a = tool.first;
    haveA = tool.haveFirst;
  }

  // Slot rows: click to (re)arm; the armed row shows in the accent color.
  // Mid-preview re-picking is locked (Cancel first) — except in edit mode,
  // where re-picking IS the session.
  const bool rowsLive = editM != nullptr || pm == nullptr;
  const auto slotRow = [&](PickSlot slot, const char* label,
                           const std::string& value) {
    const bool armed = state.slotPick.featureId == kMateSessionSlot &&
                       state.slotPick.slot == static_cast<int>(slot);
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted(label);
    ImGui::SameLine(ImGui::GetFontSize() * 7.0f);
    if (armed) {
      const ImVec4 accent = ImGui::GetStyleColorVec4(ImGuiCol_NavCursor);
      ImGui::PushStyleColor(ImGuiCol_Button,
                            ImVec4(accent.x, accent.y, accent.z, 0.35f));
      ImGui::PushStyleColor(ImGuiCol_ButtonHovered,
                            ImVec4(accent.x, accent.y, accent.z, 0.55f));
    }
    const std::string text =
        (value.empty() ? std::string(armed ? "(pick in viewport)" : "(none)")
                       : value) +
        "###slot" + std::to_string(static_cast<int>(slot));
    if (ImGui::Button(text.c_str(), ImVec2(ImGui::GetFontSize() * 14.0f, 0)) &&
        rowsLive) {
      if (armed)
        state.slotPick = {};
      else
        ArmMateConnector(state, slot == PickSlot::MateConnectorB);
    }
    if (armed)
      ImGui::PopStyleColor(2);
  };
  slotRow(PickSlot::MateConnectorA, "Connector A", connLabel(a, haveA));
  slotRow(PickSlot::MateConnectorB, "Connector B", connLabel(b, haveB));

  if (!tool.message.empty())
    ImGui::TextDisabled("%s", tool.message.c_str());
  // A Template instance that publishes nothing now: its Frames are not
  // connectors, and the window says why rather than leave them undrawn
  // (docs/modeling/templates.md#in-the-gui), as the Route window does.
  if (const std::vector<std::string>& notes = UnofferedConnectorNotes(state);
      !notes.empty()) {
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.45f, 0.40f, 1.0f));
    for (const std::string& note : notes)
      ImGui::TextWrapped("%s", note.c_str());
    ImGui::PopStyleColor();
  }

  Mate* live = editM != nullptr ? editM : pm;
  if (live != nullptr) {
    // An edit session writes an EXISTING mate, so each change is its own undo
    // step; a preview mate is popped whole by Cancel and snapshots nothing.
    const auto edited = [&]() {
      if (editM != nullptr)
        SnapshotAssembly(state);
      SolveActiveAssembly(state);
    };
    if (editM != nullptr) {
      // Editing: the mate's name, and below its degrees of freedom by type
      // -- what the panel's "Selected mate" section held.
      char name[128];
      std::snprintf(name, sizeof(name), "%s", editM->name.c_str());
      if (ImGui::InputText("Name###mate_name", name, sizeof(name),
                           ImGuiInputTextFlags_EnterReturnsTrue)) {
        SnapshotAssembly(state);
        editM->name = name;
        asmDoc.BumpVersion();
      }
    }
    if (ImGui::Checkbox("Flip", &live->flipped))
      edited();
    // Flip answers "which side", Rotate answers "which way up" — two faces
    // can mate on the right planes and still land a quarter turn out, which
    // no amount of flipping fixes. Ball is the exception: its twist about Z
    // folds into ballRotation, so the control would be a second name for a
    // DOF it already has.
    if (live->type != MateType::Ball) {
      ImGui::SameLine();
      if (ImGui::Button("Rotate 90°###mate_rotate90")) {
        // Wrapped into [0, 360), so four clicks come back to where they
        // started rather than winding the number up.
        const double turned = glm::degrees(live->rotation.value) + 90.0;
        live->rotation =
            glm::radians(turned - 360.0 * std::floor(turned / 360.0));
        live->rotation.expr.clear(); // turned by hand: a number again
        edited();
      }
      if (editM == nullptr) {
        double deg = glm::degrees(live->rotation.value);
        if (ExprDragDouble(state, "Angle (deg)###mateToolAngle", &deg, 1.0f,
                           -DBL_MAX, DBL_MAX, "%.3f")) {
          live->rotation = glm::radians(deg);
          live->rotation.expr.clear();
          edited();
        }
      }
    }
    if (editM != nullptr)
      DrawMateDofFields(state, editM);
    if (!live->error.empty())
      ImGui::TextColored(ImVec4(0.95f, 0.5f, 0.4f, 1.0f), "%s",
                         live->error.c_str());
  }

  ImGui::Separator();
  bool accept = false, cancel = false;
  // The feature tool window's buttons (docs/ui/panels.md):
  // Accept and Cancel where a mate is being made, Close where one is being
  // edited, since those edits are applied as they are made.
  if (editM != nullptr) {
    if (ImGui::Button("Close###mate_close"))
      accept = true; // edits were applied live (each re-pick = one undo step)
  } else {
    ImGui::BeginDisabled(pm == nullptr);
    ImGui::PushStyleColor(ImGuiCol_Button, AccentColor());
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, AccentColorHovered());
    if (ImGui::Button(ICON_FA_CHECK " Accept###tw_accept"))
      accept = true;
    ImGui::PopStyleColor(2);
    ImGui::EndDisabled();
    ImGui::SameLine();
    if (ImGui::Button(ICON_FA_XMARK " Cancel###tw_cancel"))
      cancel = true;
  }
  // Enter accepts / Escape flows through ViewportInput's cascade (slot
  // disarm first, then session cancel).
  if (!ImGui::IsAnyItemActive() && pm != nullptr &&
      (ImGui::IsKeyPressed(ImGuiKey_Enter, /*repeat=*/false) ||
       ImGui::IsKeyPressed(ImGuiKey_KeypadEnter, /*repeat=*/false))) {
    accept = true;
  }
  ImGui::End();

  if (accept)
    AcceptMateTool(state);
  else if (cancel)
    CancelMateTool(state);
}

namespace {
// A relation's two sides, each a mate that turns or slides -- this
// assembly's own or one inside a flexible placement, by path (v129), as
// add_relation's a_path/b_path name them. Changing a side is one undo step
// and a solve; a mate lacking the DOF the side reads is refused in place.
// A screw is one mate's rotation to its own slide, so its sides move together.
void DrawRelationSides(AppState& state, Relation& r) {
  AssemblyDocument& asmDoc = *state.assembly;
  const std::vector<DofMateChoice> choices = DofMateChoices(state);
  struct Side {
    const char* label;
    const char* id;
    bool b;
  };
  for (const Side side : {Side{"Drives", "rel_side_a", false},
                          Side{"Driven", "rel_side_b", true}}) {
    if (r.kind == RelationKind::Screw && side.b)
      continue; // one mate, both DOFs
    const std::vector<uint64_t>& path = side.b ? r.mateBPath : r.mateAPath;
    const uint64_t mate = side.b ? r.mateB : r.mateA;
    const MateDof dof = side.b ? r.dofB : r.dofA;
    LeftLabel(side.label);
    const std::string combo = std::string("###") + side.id;
    const DofMateChoice* pick = nullptr;
    if (ImGui::BeginCombo(combo.c_str(),
                          MateLabelAt(state, path, mate).c_str())) {
      for (const DofMateChoice& c : choices) {
        std::string cid = std::to_string(c.mate);
        if (!c.path.empty())
          cid = std::to_string(c.path.front()) + "_" + cid;
        const std::string item = c.label + "###" + side.id + "_" + cid;
        if (ImGui::Selectable(item.c_str(), c.path == path && c.mate == mate))
          pick = &c;
      }
      ImGui::EndCombo();
    }
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("%s", side.b ? "The mate this relation moves."
                                     : "The mate that drives it.");
    if (pick == nullptr || (pick->path == path && pick->mate == mate))
      continue;
    state.asmEditRefusalFor = r.id;
    const bool has = dof == MateDof::Rotation ? pick->rotation : pick->offset;
    if (!has) {
      state.asmEditRefusal = "'" + pick->label + "' has no " +
                             (dof == MateDof::Rotation ? "rotation" : "slide") +
                             " for the " + (side.b ? "driven" : "driving") +
                             " side of a " +
                             DocumentIO::RelationKindToString(r.kind) +
                             " relation — pick a mate that " +
                             (dof == MateDof::Rotation ? "turns" : "slides");
      continue;
    }
    if (!pick->path.empty() &&
        (r.kind == RelationKind::Freewheel || r.kind == RelationKind::Click)) {
      state.asmEditRefusal =
          std::string("a ") + DocumentIO::RelationKindToString(r.kind) +
          " keeps history (its lead), which would be per-placement state — "
          "a relation into a flexible placement cannot be one";
      continue;
    }
    state.asmEditRefusal.clear();
    SnapshotAssembly(state);
    if (side.b || r.kind == RelationKind::Screw) {
      r.mateB = pick->mate;
      r.mateBPath = pick->path;
    }
    if (!side.b) {
      r.mateA = pick->mate;
      r.mateAPath = pick->path;
    }
    asmDoc.BumpVersion();
    SolveActiveAssembly(state);
  }
  if (state.asmEditRefusalFor == r.id && !state.asmEditRefusal.empty()) {
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.5f, 0.4f, 1.0f));
    ImGui::TextWrapped("%s", state.asmEditRefusal.c_str());
    ImGui::PopStyleColor();
  }
}

void DrawInBomCheckbox(AppState& state, uint64_t occId);

// A part placement's two settings: which of the part's configurations it
// is, and what it is made of
// (docs/assemblies/README.md#configurations-per-placement). The same actions
// set_occurrence_configuration and set_occurrence_material are
// (ui/FlexibleActions.h); a refusal shows under them in the app's words.
void DrawPartPlacement(AppState& state, Occurrence& sel) {
  // the live part: the configurations there are to choose from
  const Document* part = PartDocById(state, sel.partId);
  if (part == nullptr)
    return;
  const uint64_t occId = sel.id;
  const bool refusedHere =
      state.asmEditRefusalFor == occId && !state.asmEditRefusal.empty();
  ImGui::Separator();
  if (!part->GetConfigurations().empty()) {
    LeftLabel("Configuration");
    const auto cfgName = [&](uint64_t id) -> std::string {
      if (id == 0) {
        const Configuration* active =
            part->FindConfiguration(part->ActiveConfiguration());
        return std::string("Its active one (") +
               (active ? active->name : std::string("base")) + ")";
      }
      const Configuration* c = part->FindConfiguration(id);
      return c ? c->name : "(missing " + std::to_string(id) + ")";
    };
    uint64_t pickCfg = UINT64_MAX;
    if (ImGui::BeginCombo("###occ_part_config",
                          cfgName(sel.configurationId).c_str())) {
      if (ImGui::Selectable((cfgName(0) + "###occ_part_config_0").c_str(),
                            sel.configurationId == 0))
        pickCfg = 0;
      for (const Configuration& c : part->GetConfigurations())
        if (ImGui::Selectable(
                (c.name + "###occ_part_config_" + std::to_string(c.id)).c_str(),
                sel.configurationId == c.id))
          pickCfg = c.id;
      ImGui::EndCombo();
    }
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("Which configuration of '%s' this placement is. Two "
                        "placements of one part can be two of them.",
                        RefNameById(state, sel).c_str());
    if (pickCfg != UINT64_MAX && pickCfg != sel.configurationId) {
      std::string why;
      state.asmEditRefusalFor = occId;
      if (SetOccurrenceConfiguration(state, occId, pickCfg, &why))
        state.asmEditRefusal.clear();
      else
        state.asmEditRefusal = why;
      return; // the document moved under `sel`; draw it again next frame
    }
  }
  LeftLabel("Material");
  const auto matName = [](const std::string& slug) -> std::string {
    CADMaterials::MaterialType t;
    if (!CADMaterials::MaterialLibrary::TryMaterialTypeFromString(slug, t))
      return slug;
    return CADMaterials::MaterialLibrary::GetMaterial(t).name;
  };
  std::string pickMat;
  bool picked = false;
  if (ImGui::BeginCombo("###occ_material",
                        sel.material.empty() ? "The part's own"
                                             : matName(sel.material).c_str())) {
    if (ImGui::Selectable("The part's own###occ_material_own",
                          sel.material.empty())) {
      picked = true;
      pickMat.clear();
    }
    for (CADMaterials::MaterialType t :
         CADMaterials::MaterialLibrary::AllTypes()) {
      const std::string slug = CADMaterials::MaterialLibrary::Slug(t);
      if (ImGui::Selectable((matName(slug) + "###occ_material_" + slug).c_str(),
                            sel.material == slug)) {
        picked = true;
        pickMat = slug;
      }
    }
    ImGui::EndCombo();
  }
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip("What this placement is made of, for its mass, the BOM "
                      "and how it draws. One part in two woods is one part.");
  if (picked && pickMat != sel.material) {
    std::string why;
    state.asmEditRefusalFor = occId;
    if (SetOccurrenceMaterial(state, occId, pickMat, &why))
      state.asmEditRefusal.clear();
    else
      state.asmEditRefusal = why;
    return;
  }
  // The opposite hand (docs/assemblies/README.md#mirrored-occurrences), the
  // action set_occurrence_transform's `mirror` is.
  bool mirror = sel.mirror;
  if (ImGui::Checkbox("Mirrored###occ_mirror", &mirror)) {
    std::string why;
    state.asmEditRefusalFor = occId;
    if (SetOccurrenceMirror(state, occId, mirror, &why))
      state.asmEditRefusal.clear();
    else
      state.asmEditRefusal = why;
    return;
  }
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip("Place the part's opposite hand here: its bodies "
                      "reflected about the part's own XZ plane. The BOM "
                      "lists the two hands apart.");
  DrawInBomCheckbox(state, occId);
  if (refusedHere) {
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.5f, 0.4f, 1.0f));
    ImGui::TextWrapped("%s", state.asmEditRefusal.c_str());
    ImGui::PopStyleColor();
  }
}

// In or out of the bill of materials
// (docs/assemblies/README.md#not-in-the-bom), for a part placement and a
// sub-assembly placement alike: the action set_occurrence_in_bom is.
void DrawInBomCheckbox(AppState& state, uint64_t occId) {
  const Occurrence* live = state.assembly->FindById(occId);
  if (live == nullptr)
    return;
  bool inBom = live->inBom;
  if (ImGui::Checkbox("In BOM###occ_in_bom", &inBom)) {
    std::string why;
    state.asmEditRefusalFor = occId;
    if (SetOccurrenceInBom(state, occId, inBom, &why))
      state.asmEditRefusal.clear();
    else
      state.asmEditRefusal = why;
    return;
  }
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip("Part of the product. Off for a stand-in -- a driver "
                      "dummy, a fixture: it leaves the BOM, the parts list "
                      "and the sourcing check, and still weighs in the mass "
                      "and centre of gravity, clashes and renders.");
}

// A sub-assembly placement's two settings
// (docs/assemblies/README.md#flexible-sub-assemblies): which of its
// configurations it uses, and whether its own mechanism moves here. Both go
// through the actions set_occurrence_configuration and
// set_occurrence_flexible are (ui/FlexibleActions.h) -- one undo step each --
// and a refusal is shown under the control that was clicked, in the app's
// words.
void DrawSubAssemblyPlacement(AppState& state, Occurrence& sel) {
  const AssemblyDocument* sub = AssemblyDocById(state, sel.partId);
  if (sub == nullptr)
    return;
  const uint64_t occId = sel.id;
  const bool refusedHere =
      state.asmEditRefusalFor == occId && !state.asmEditRefusal.empty();
  ImGui::Separator();
  LeftLabel("Configuration");
  const auto cfgName = [&](uint64_t id) -> std::string {
    if (id == 0) {
      const Configuration* active = sub->ActiveConfig();
      return std::string("Its active one (") +
             (active ? active->name : std::string("base")) + ")";
    }
    const Configuration* c = sub->FindConfiguration(id);
    return c ? c->name : "(missing " + std::to_string(id) + ")";
  };
  uint64_t pickCfg = UINT64_MAX;
  if (ImGui::BeginCombo("###occ_config",
                        cfgName(sel.configurationId).c_str())) {
    if (ImGui::Selectable((cfgName(0) + "###occ_config_0").c_str(),
                          sel.configurationId == 0))
      pickCfg = 0;
    for (const Configuration& c : sub->GetConfigurations())
      if (ImGui::Selectable(
              (c.name + "###occ_config_" + std::to_string(c.id)).c_str(),
              sel.configurationId == c.id))
        pickCfg = c.id;
    ImGui::EndCombo();
  }
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip(
        "Which configuration of '%s' this placement uses. A flexible "
        "placement's mechanism runs under it: what it holds stays held.",
        RefNameById(state, sel).c_str());
  if (pickCfg != UINT64_MAX && pickCfg != sel.configurationId) {
    std::string why;
    state.asmEditRefusalFor = occId;
    if (SetOccurrenceConfiguration(state, occId, pickCfg, &why))
      state.asmEditRefusal.clear();
    else
      state.asmEditRefusal = why;
    return; // the document moved under `sel`; draw it again next frame
  }
  const Occurrence* live = state.assembly->FindById(occId);
  bool flexible = live->flexible;
  if (ImGui::Checkbox("Flexible###occ_flexible", &flexible)) {
    std::string why;
    state.asmEditRefusalFor = occId;
    if (SetOccurrenceFlexible(state, occId, flexible, &why))
      state.asmEditRefusal.clear();
    else
      state.asmEditRefusal = why;
    return;
  }
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip("Its own mechanism moves in this assembly: its mates "
                      "join the solve and motion studies, posed for this "
                      "placement only. Off, it is one rigid block.");
  // The whole unit as the other hand
  // (docs/assemblies/README.md#mirrored-sub-assemblies).
  bool mirror = live->mirror;
  if (ImGui::Checkbox("Mirrored###occ_sub_mirror", &mirror)) {
    std::string why;
    state.asmEditRefusalFor = occId;
    if (SetOccurrenceMirror(state, occId, mirror, &why))
      state.asmEditRefusal.clear();
    else
      state.asmEditRefusal = why;
    return;
  }
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip("Place the whole unit's opposite hand here: every part "
                      "in it reflected, its standard parts (screws, "
                      "bearings) kept in their own hand.");
  DrawInBomCheckbox(state, occId);
  if (refusedHere) {
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.5f, 0.4f, 1.0f));
    ImGui::TextWrapped("%s", state.asmEditRefusal.c_str());
    ImGui::PopStyleColor();
  } else if (live->flexible) {
    const size_t moving = MovingInnerOccurrences(state, *live).size();
    TextDisabledWrapped(
        (std::to_string(moving) +
         (moving == 1 ? " part moves" : " parts move") +
         " inside it; drag one in the viewport to turn or slide it.")
            .c_str());
  }
}
} // namespace

namespace {
// ---- Add relation (docs/assemblies/relations.md#in-the-app) ---------------

using Draft = AppState::RelationDraft;

// A combo over the mates that have `dof`, this assembly's and each flexible
// placement's; true when one was picked. `mate` 0 reads "(pick a mate)".
bool MemberCombo(AppState& state, const char* label, const std::string& id,
                 MateDof dof, std::vector<uint64_t>& path, uint64_t& mate,
                 const char* tip) {
  LeftLabel(label);
  const std::string preview =
      mate == 0 ? std::string("(pick a mate)") : MateLabelAt(state, path, mate);
  bool picked = false;
  if (ImGui::BeginCombo(("###" + id).c_str(), preview.c_str())) {
    for (const DofMateChoice& c : DofMateChoices(state)) {
      if (!(dof == MateDof::Rotation ? c.rotation : c.offset))
        continue;
      std::string cid = std::to_string(c.mate);
      if (!c.path.empty())
        cid = std::to_string(c.path.front()) + "_" + cid;
      const std::string item = c.label + "###" + id + "_" + cid;
      if (ImGui::Selectable(item.c_str(), c.path == path && c.mate == mate)) {
        path = c.path;
        mate = c.mate;
        picked = true;
      }
    }
    ImGui::EndCombo();
  }
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip("%s", tip);
  return picked;
}

bool NumberField(AppState& state, const char* label, const std::string& id,
                 double* v, const char* fmt) {
  LeftLabel(label);
  return ExprInputDouble(state, ("###" + id).c_str(), v, fmt);
}

// A tooth count as the window holds it (a double, from an expression field):
// "" when it is a whole number above zero, else what is wrong with it.
std::string TeethProblem(double z, const std::string& what) {
  if (z <= 0.0)
    return "give the " + what + " tooth count";
  if (z != std::floor(z))
    return "the " + what + " tooth count is a whole number";
  return {};
}

RelationTerm TermOf(const Draft::Member& m) {
  RelationTerm t;
  t.mate = m.mate;
  t.path = m.path;
  return t;
}

// The sum the draft describes (docs/assemblies/relations.md#sum):
// driven = ratio_x x + ratio_y y + phase, held as sum(c dof) = -phase, each
// ratio in b's unit per its input's (degrees or mm, as the window shows
// them) and the phase in b's.
Relation SumOf(const Draft& d) {
  const Draft::Member* m[3] = {&d.a, &d.y, &d.b};
  Relation r;
  r.kind = RelationKind::Sum;
  r.ratio = 1.0;
  const bool outTurns = d.sumTurns[2];
  for (int k = 0; k < 3; k++) {
    RelationTerm t = TermOf(*m[k]);
    t.dof = d.sumTurns[k] ? MateDof::Rotation : MateDof::Offset;
    if (k < 2) {
      // b's unit per the input's, the solve's radians where they turn.
      const double v = k == 0 ? d.ratioX : d.ratioY;
      const bool turns = d.sumTurns[k];
      t.coefficient = turns == outTurns ? v
                      : turns           ? v / glm::radians(1.0)
                                        : v * glm::radians(1.0);
    } else {
      t.coefficient = -1.0;
    }
    r.terms.push_back(std::move(t));
  }
  r.phase = -(outTurns ? glm::radians(d.phase) : d.phase);
  return r;
}

// The phase that keeps the driven mate where it stands, in b's unit as the
// window shows it: add_relation's default for a sum, so the window's
// default moves nothing either. Nothing until all three mates are picked.
std::optional<double> SumPhaseAsItStands(AppState& state, const Draft& d) {
  if (d.a.mate == 0 || d.y.mate == 0 || d.b.mate == 0)
    return std::nullopt;
  const double k = ConstantAsItStands(state, SumOf(d));
  return d.sumTurns[2] ? glm::degrees(-k) : -k;
}

// The relations the draft makes, or why it cannot make them yet. The same
// checks add_relation makes (assembly::RelationProblem), plus the ones only
// a window can get wrong: a member not picked, a tooth count not given.
std::expected<std::vector<Relation>, std::string>
DraftRelations(AppState& state) {
  const Draft& d = state.relationDraft;
  std::vector<Relation> out;
  if (d.kind == Draft::Kind::Contact) {
    // The follower stands where it first touches the cam
    // (docs/assemblies/relations.md#contact): nothing typed, the shapes
    // decide. Built here, so what is wrong is said before Accept.
    Relation r;
    r.kind = RelationKind::Contact;
    r.dofA = MateDof::Rotation;
    r.dofB = d.followerTurns ? MateDof::Rotation : MateDof::Offset;
    r.mateA = d.a.mate;
    r.mateB = d.b.mate;
    r.ratio = 1.0;
    if (d.a.mate == 0)
      return std::unexpected("pick the cam's mate (the one it turns on)");
    if (d.b.mate == 0)
      return std::unexpected("pick the follower's mate");
    if (!d.a.path.empty() || !d.b.path.empty())
      return std::unexpected("a contact relation couples two mates of this "
                             "assembly, not mates inside a sub-assembly");
    const auto parts = PartResolverFor(state);
    std::string why;
    r.toward = d.toward;
    if (r.toward == 0) {
      r.toward = contact::TowardFromGravity(*state.assembly, r, parts, &why);
      if (r.toward == 0)
        return std::unexpected(why);
    }
    if (!contact::ModelFor(*state.assembly, r, parts, &why))
      return std::unexpected(why);
    out.push_back(std::move(r));
    return out;
  }
  if (d.kind == Draft::Kind::Sum) {
    // driven = ratio_x x + ratio_y y + phase
    // (docs/assemblies/relations.md#sum), each ratio in b's unit per its
    // input's: degrees or mm, as the window shows them.
    const Draft::Member* m[3] = {&d.a, &d.y, &d.b};
    const char* what[3] = {"input x's", "input y's", "driven"};
    for (int k = 0; k < 3; k++)
      if (m[k]->mate == 0)
        return std::unexpected(std::string("pick the ") + what[k] + " mate");
    for (int k = 0; k < 2; k++)
      if ((k == 0 ? d.ratioX : d.ratioY) == 0.0)
        return std::unexpected(std::string("a ratio of zero: ") + what[k] +
                               " input counts for nothing");
    Relation r = SumOf(d);
    if (std::string why = assembly::RelationProblem(*state.assembly, r,
                                                    AssemblyResolverFor(state));
        !why.empty())
      return std::unexpected(why);
    if (std::string why = assembly::DriveCycle(*state.assembly, r);
        !why.empty())
      return std::unexpected(why);
    out.push_back(std::move(r));
    return out;
  }
  if (d.kind == Draft::Kind::Geneva) {
    // A carry (docs/assemblies/relations.md#intermittent): its step and
    // window follow from the slots, and it is made where the parts stand.
    Relation r;
    r.kind = RelationKind::Intermittent;
    r.dofA = r.dofB = MateDof::Rotation;
    r.mateA = d.a.mate;
    r.mateAPath = d.a.path;
    r.mateB = d.b.mate;
    r.mateBPath = d.b.path;
    r.ratio = 1.0;
    if (d.a.mate == 0)
      return std::unexpected("pick the mate that drives");
    if (d.b.mate == 0)
      return std::unexpected("pick the Geneva wheel's mate");
    if (d.slots <= 0.0)
      return std::unexpected("give the Geneva's slot count");
    if (d.slots != std::floor(d.slots) || d.slots < 3.0)
      return std::unexpected("a Geneva has a whole number of slots, at "
                             "least 3");
    Relation::Intermittent& im = r.intermittent;
    im.slots = static_cast<int>(d.slots);
    im.step = -360.0 / im.slots;
    im.durationDeg = 180.0 - 360.0 / im.slots;
    im.periodDeg = 360.0;
    im.startDeg = d.startDeg;
    const auto at = [&](const std::vector<uint64_t>& path, uint64_t mate) {
      return assembly::MateDofAt(*state.assembly, path, mate, MateDof::Rotation,
                                 AssemblyResolverFor(state))
          .value_or(0.0);
    };
    r.phase = at(r.mateBPath, r.mateB) -
              IntermittentValue(r, at(r.mateAPath, r.mateA));
    out.push_back(std::move(r));
  } else if (d.kind != Draft::Kind::Epicyclic) {
    Relation r;
    r.kind = d.kind == Draft::Kind::Linear ? RelationKind::Linear
                                           : RelationKind::Gear;
    r.dofA = r.dofB = d.kind == Draft::Kind::Linear && !d.linearTurns
                          ? MateDof::Offset
                          : MateDof::Rotation;
    r.mateA = d.a.mate;
    r.mateAPath = d.a.path;
    r.mateB = d.b.mate;
    r.mateBPath = d.b.path;
    if (d.a.mate == 0)
      return std::unexpected("pick the mate that drives");
    if (d.b.mate == 0)
      return std::unexpected("pick the driven mate");
    if (d.kind == Draft::Kind::Linear) {
      if (d.ratio == 0.0)
        return std::unexpected("a ratio of zero couples nothing");
      r.ratio = d.ratio;
    } else {
      for (const auto& [z, what] : {std::pair{d.a.teeth, "driving gear's"},
                                    std::pair{d.b.teeth, "driven gear's"}})
        if (std::string why = TeethProblem(z, what); !why.empty())
          return std::unexpected(why);
      r.internal = d.kind == Draft::Kind::InternalGear;
      r.teethA = static_cast<int>(d.a.teeth);
      r.teethB = static_cast<int>(d.b.teeth);
      (void)assembly::DeriveFromTeeth(r);
    }
    r.phase = d.phase;
    out.push_back(std::move(r));
  } else {
    // Every member first, so the line names the one still to pick before
    // it asks for a number.
    struct Named {
      const Draft::Member* m;
      std::string role;
    };
    std::vector<Named> all{
        {&d.sun, "sun"}, {&d.ring, "ring"}, {&d.carrier, "carrier"}};
    for (size_t i = 0; i < d.planets.size(); i++)
      all.push_back({&d.planets[i], "planet " + std::to_string(i + 1)});
    for (const Named& n : all)
      if (n.m->mate == 0)
        return std::unexpected("pick the " + n.role + "'s mate");
    for (size_t i = 0; i < all.size(); i++)
      for (size_t k = 0; k < i; k++)
        if (all[i].m->mate == all[k].m->mate &&
            all[i].m->path == all[k].m->path)
          return std::unexpected(
              "'" + MateLabelAt(state, all[i].m->path, all[i].m->mate) +
              "' is both the " + all[k].role + " and the " + all[i].role +
              " — each member turns on a mate of its own");
    for (const Named& n : all)
      if (n.m != &d.carrier && !(d.stepped && n.role.starts_with("planet")))
        if (std::string why = TeethProblem(n.m->teeth, n.role + "'s");
            !why.empty())
          return std::unexpected(why);
    // Stepped planets all turn by the gear that meshes the sun, so the rows
    // carry no teeth of their own.
    if (d.stepped)
      for (const auto& [z, what] :
           {std::pair{d.planetTeethSun, "planet's gear at the sun's"},
            std::pair{d.planetTeethRing, "planet's gear at the ring's"}})
        if (std::string why = TeethProblem(z, what); !why.empty())
          return std::unexpected(why);
    Relation willis = assembly::MakeEpicyclic(
        TermOf(d.sun), TermOf(d.ring), TermOf(d.carrier),
        static_cast<int>(d.sun.teeth), static_cast<int>(d.ring.teeth),
        d.stepped ? static_cast<int>(d.planetTeethSun) : 0,
        d.stepped ? static_cast<int>(d.planetTeethRing) : 0);
    willis.phase = ConstantAsItStands(state, willis);
    out.push_back(std::move(willis));
    for (const Draft::Member& p : d.planets) {
      Relation planet = assembly::MakePlanet(
          TermOf(p), TermOf(d.sun), TermOf(d.carrier),
          static_cast<int>(d.stepped ? d.planetTeethSun : p.teeth),
          static_cast<int>(d.sun.teeth));
      planet.phase = ConstantAsItStands(state, planet);
      out.push_back(std::move(planet));
    }
  }
  for (const Relation& r : out)
    if (std::string why = assembly::RelationProblem(*state.assembly, r,
                                                    AssemblyResolverFor(state));
        !why.empty())
      return std::unexpected(why);
  return out;
}

// The create mode: the draft, its refusal line, and Accept / Cancel.
void DrawAddRelationWindow(AppState& state) {
  Draft& d = state.relationDraft;
  BeginToolWindowFrame(state, "Add relation");
  static const char* kKinds[] = {"Gear",      "Internal gear", "Linear",
                                 "Epicyclic", "Geneva carry",  "Cam contact",
                                 "Sum of two"};
  static const char* kKindIds[] = {"gear",   "internal", "linear", "epicyclic",
                                   "geneva", "contact",  "sum"};
  LeftLabel("Kind");
  const int kind = static_cast<int>(d.kind);
  if (ImGui::BeginCombo("###rel_kind", kKinds[kind])) {
    for (int i = 0; i < 7; i++) {
      const std::string item =
          std::string(kKinds[i]) + "###rel_kind_" + kKindIds[i];
      if (ImGui::Selectable(item.c_str(), i == kind)) {
        // The sides read a different DOF for a linear relation: a mate
        // picked for a gear's turn is not a slide.
        const bool slides =
            i == static_cast<int>(Draft::Kind::Linear) && !d.linearTurns;
        if (slides != (d.kind == Draft::Kind::Linear && !d.linearTurns))
          d.a = d.b = {};
        // A phase belongs to its kind: one carried from a sum would move
        // a gear, and the sum's follows where its members stand.
        if (i != kind) {
          d.phase = 0.0;
          d.phaseTyped = false;
        }
        d.kind = static_cast<Draft::Kind>(i);
      }
    }
    ImGui::EndCombo();
  }
  if (ImGui::IsItemHovered())
    ImGui::SetTooltip("Gear: meshing outside, the pair counter-rotates. "
                      "Internal gear: one meshing inside a ring, the same "
                      "way round. Linear: one slide drives another, or one "
                      "turn another (a ratio of 1 or -1 couples two arms "
                      "in heave or roll). "
                      "Epicyclic: sun, ring and carrier by Willis, and each "
                      "planet's own turn. Geneva carry: the driver steps the "
                      "wheel once a turn, and it stands still between. Cam "
                      "contact: the follower stands where it touches the "
                      "cam's shape. Sum of two: the driven mate follows "
                      "ratio x * x + ratio y * y + phase, a differential "
                      "or a timing offset by a rack.");
  switch (d.kind) {
  case Draft::Kind::Gear:
  case Draft::Kind::InternalGear:
  case Draft::Kind::Linear: {
    if (d.kind == Draft::Kind::Linear) {
      LeftLabel("Couples");
      const char* what[] = {"Slides", "Turns"};
      int sel = d.linearTurns ? 1 : 0;
      if (ImGui::Combo("###rel_linear_moves", &sel, what, 2) &&
          (sel == 1) != d.linearTurns) {
        d.linearTurns = sel == 1;
        d.a = d.b = {}; // a mate picked for a slide is not a turn
      }
      if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Two slides (mm per mm) or two turns (degrees "
                          "per degree). A turn driving a slide is a rack, "
                          "or add_relation's ratio_mm_per_deg.");
    }
    const MateDof dof = d.kind == Draft::Kind::Linear && !d.linearTurns
                            ? MateDof::Offset
                            : MateDof::Rotation;
    MemberCombo(state, "Drives", "rel_new_a", dof, d.a.path, d.a.mate,
                "The mate that drives.");
    MemberCombo(state, "Driven", "rel_new_b", dof, d.b.path, d.b.mate,
                "The mate this relation moves.");
    if (d.kind == Draft::Kind::Linear) {
      NumberField(state, "Ratio", "rel_new_ratio", &d.ratio, "%.5g");
    } else {
      NumberField(state, "Teeth (drives)", "rel_teeth_a", &d.a.teeth, "%.0f");
      NumberField(state, "Teeth (driven)", "rel_teeth_b", &d.b.teeth, "%.0f");
      LeftLabel("Ratio");
      if (d.a.teeth > 0.0 && d.b.teeth > 0.0)
        ImGui::TextDisabled("%.5g",
                            d.a.teeth / d.b.teeth *
                                (d.kind == Draft::Kind::Gear ? -1.0 : 1.0));
      else
        ImGui::TextDisabled("from the teeth");
    }
    NumberField(state, "Phase", "rel_new_phase", &d.phase, "%.5g");
    break;
  }
  case Draft::Kind::Contact: {
    MemberCombo(state, "Cam turns on", "rel_new_a", MateDof::Rotation, d.a.path,
                d.a.mate, "The mate the cam turns on.");
    {
      LeftLabel("Follower");
      const char* how[] = {"Slides", "Turns"};
      int sel = d.followerTurns ? 1 : 0;
      if (ImGui::Combo("###rel_follower_moves", &sel, how, 2)) {
        d.followerTurns = sel == 1;
        d.b = {};
      }
    }
    MemberCombo(state, "Follower on", "rel_new_b",
                d.followerTurns ? MateDof::Rotation : MateDof::Offset, d.b.path,
                d.b.mate, "The mate the follower moves on.");
    {
      LeftLabel("Held toward");
      const char* senses[] = {"From gravity", "Positive", "Negative"};
      int sel = d.toward == 0 ? 0 : d.toward > 0 ? 1 : 2;
      if (ImGui::Combo("###rel_toward", &sel, senses, 3))
        d.toward = sel == 0 ? 0 : sel == 1 ? 1 : -1;
      if (ImGui::IsItemHovered())
        ImGui::SetTooltip("The way the follower's value moves to reach the "
                          "cam: from gravity, or stated (a spring, a "
                          "horizontal slide).");
    }
    break;
  }
  case Draft::Kind::Sum: {
    // Each member turns or slides, then its mate; a ratio in b's unit per
    // the input's (deg or mm), as it reads.
    const char* role[3] = {"Input x", "Input y", "Driven"};
    const char* ids[3] = {"rel_sum_x", "rel_sum_y", "rel_sum_b"};
    Draft::Member* m[3] = {&d.a, &d.y, &d.b};
    for (int k = 0; k < 3; k++) {
      LeftLabel((std::string(role[k]) + " moves").c_str());
      const char* how[] = {"Slides", "Turns"};
      int sel = d.sumTurns[k] ? 1 : 0;
      if (ImGui::Combo(("###" + std::string(ids[k]) + "_moves").c_str(), &sel,
                       how, 2) &&
          (sel == 1) != d.sumTurns[k]) {
        d.sumTurns[k] = sel == 1;
        *m[k] = {}; // a mate picked for a slide is not a turn
      }
      MemberCombo(state, role[k], ids[k],
                  d.sumTurns[k] ? MateDof::Rotation : MateDof::Offset,
                  m[k]->path, m[k]->mate,
                  k < 2 ? "A mate this relation reads."
                        : "The mate this relation moves.");
    }
    const auto unit = [&](int k) {
      return std::string(d.sumTurns[2] ? "deg" : "mm") + " per " +
             (d.sumTurns[k] ? "deg" : "mm");
    };
    NumberField(state, ("Ratio x (" + unit(0) + ")").c_str(), "rel_sum_ratio_x",
                &d.ratioX, "%.5g");
    NumberField(state, ("Ratio y (" + unit(1) + ")").c_str(), "rel_sum_ratio_y",
                &d.ratioY, "%.5g");
    // Where the three stand until a phase is typed, as add_relation's
    // default: making it moves nothing.
    if (!d.phaseTyped)
      if (const auto atRest = SumPhaseAsItStands(state, d))
        d.phase = *atRest;
    if (NumberField(state, d.sumTurns[2] ? "Phase (deg)" : "Phase (mm)",
                    "rel_new_phase", &d.phase, "%.5g"))
      d.phaseTyped = true;
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("In the driven mate's unit. Starts where the three "
                        "stand, so making it moves nothing; follows the "
                        "members and ratios until typed.");
    break;
  }
  case Draft::Kind::Geneva: {
    MemberCombo(state, "Drives", "rel_new_a", MateDof::Rotation, d.a.path,
                d.a.mate, "The mate of the wheel that carries the pin.");
    MemberCombo(state, "Geneva", "rel_new_b", MateDof::Rotation, d.b.path,
                d.b.mate, "The mate of the slotted wheel it steps.");
    NumberField(state, "Slots", "rel_slots", &d.slots, "%.0f");
    NumberField(state, "Window opens (deg)", "rel_start", &d.startDeg, "%.5g");
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("Where in the driver's turn the pin enters a slot.");
    LeftLabel("Step");
    if (d.slots >= 3.0)
      ImGui::TextDisabled("%.5g deg over %.5g deg of the driver",
                          -360.0 / d.slots, 180.0 - 360.0 / d.slots);
    else
      ImGui::TextDisabled("from the slots");
    break;
  }
  case Draft::Kind::Epicyclic: {
    MemberCombo(state, "Sun", "rel_sun", MateDof::Rotation, d.sun.path,
                d.sun.mate, "The sun gear's mate.");
    MemberCombo(state, "Ring", "rel_ring", MateDof::Rotation, d.ring.path,
                d.ring.mate,
                "The ring gear's mate: the one held when only the sun is "
                "driven.");
    MemberCombo(state, "Carrier", "rel_carrier", MateDof::Rotation,
                d.carrier.path, d.carrier.mate,
                "The carrier's mate, turning on the same axis.");
    NumberField(state, "Teeth (sun)", "rel_teeth_sun", &d.sun.teeth, "%.0f");
    NumberField(state, "Teeth (ring)", "rel_teeth_ring", &d.ring.teeth, "%.0f");
    LeftLabel("Stepped planets");
    ImGui::Checkbox("###rel_stepped", &d.stepped);
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("Each planet is two gears on one shaft: one meshes "
                        "the sun, the other the ring.");
    if (d.stepped) {
      NumberField(state, "Planet teeth (at sun)", "rel_teeth_planet_sun",
                  &d.planetTeethSun, "%.0f");
      NumberField(state, "Planet teeth (at ring)", "rel_teeth_planet_ring",
                  &d.planetTeethRing, "%.0f");
    }
    ImGui::SeparatorText("Planets");
    int remove = -1;
    for (size_t i = 0; i < d.planets.size(); i++) {
      const Draft::Member& pm = d.planets[i];
      ListRowSpec row;
      row.glyph = ICON_FA_GEARS;
      row.label = (pm.mate == 0 ? std::string("(pick a mate)")
                                : MateLabelAt(state, pm.path, pm.mate)) +
                  "###rel_planet_row_" + std::to_string(i);
      row.selected = d.planetPick == static_cast<int>(i);
      if (pm.teeth > 0.0 && !d.stepped)
        row.tail = std::to_string(static_cast<int>(pm.teeth)) + " teeth";
      row.menuId = "###rel_planet_ctx_" + std::to_string(i);
      row.menu = [&remove, i]() {
        if (ImGui::MenuItem("Remove###rel_planet_remove"))
          remove = static_cast<int>(i);
      };
      if (ListRow(row).clicked)
        d.planetPick = static_cast<int>(i);
    }
    if (remove >= 0) {
      d.planets.erase(d.planets.begin() + remove);
      d.planetPick =
          std::min(d.planetPick, static_cast<int>(d.planets.size()) - 1);
    }
    if (ImGui::Button(ICON_FA_PLUS " Add planet###rel_planet_add")) {
      // A planet usually has the teeth the last one had.
      Draft::Member pm;
      if (!d.planets.empty())
        pm.teeth = d.planets.back().teeth;
      d.planets.push_back(pm);
      d.planetPick = static_cast<int>(d.planets.size()) - 1;
    }
    if (d.planetPick >= 0 &&
        d.planetPick < static_cast<int>(d.planets.size())) {
      Draft::Member& pm = d.planets[static_cast<size_t>(d.planetPick)];
      MemberCombo(state, "Planet", "rel_planet_mate", MateDof::Rotation,
                  pm.path, pm.mate,
                  "The planet's mate on the carrier: its turn is relative "
                  "to the carrier.");
      if (!d.stepped)
        NumberField(state, "Teeth (planet)", "rel_planet_teeth", &pm.teeth,
                    "%.0f");
    }
    break;
  }
  }
  const auto made = DraftRelations(state);
  state.asmEditRefusalFor = 0;
  state.asmEditRefusal = made ? std::string() : made.error();
  if (!made) {
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.5f, 0.4f, 1.0f));
    ImGui::TextWrapped("%s", state.asmEditRefusal.c_str());
    ImGui::PopStyleColor();
  }
  ImGui::Separator();
  ImGui::BeginDisabled(!made);
  const bool accept = ImGui::Button("Accept###rel_new_accept");
  ImGui::EndDisabled();
  ImGui::SameLine();
  const bool cancel = ImGui::Button("Cancel###rel_new_cancel");
  ImGui::End();
  if (accept && made) {
    SnapshotAssembly(state);
    for (Relation r : *made)
      state.assembly->AddRelation(std::move(r));
    SolveActiveAssembly(state);
    state.asmNewRelation = false;
    state.asmEditRefusal.clear();
  } else if (cancel) {
    state.asmNewRelation = false;
    state.asmEditRefusal.clear();
  }
}

// The editor's members for a relation over several mates: each a combo
// (its role's), its teeth, and the constant. A member that would make the
// relation unmakeable is refused in place, like a side.
void DrawRelationTerms(AppState& state, Relation& r) {
  AssemblyDocument& asmDoc = *state.assembly;
  for (size_t i = 0; i < r.terms.size(); i++) {
    std::string role = assembly::RelationTermRole(r, i);
    std::string label = role;
    label[0] = static_cast<char>(std::toupper(label[0]));
    RelationTerm t = r.terms[i];
    if (!MemberCombo(state, label.c_str(), "rel_term_" + std::to_string(i),
                     t.dof, t.path, t.mate,
                     "The mate this member turns or slides on."))
      continue;
    Relation edited = r;
    edited.terms[i] = t;
    state.asmEditRefusalFor = r.id;
    state.asmEditRefusal =
        assembly::RelationProblem(asmDoc, edited, AssemblyResolverFor(state));
    if (state.asmEditRefusal.empty())
      state.asmEditRefusal = assembly::DriveCycle(asmDoc, edited);
    if (!state.asmEditRefusal.empty())
      continue;
    SnapshotAssembly(state);
    r.terms[i] = t;
    asmDoc.BumpVersion();
    SolveActiveAssembly(state);
  }
  if (r.kind != RelationKind::LinearN)
    for (size_t i = 0; i < r.terms.size(); i++) {
      if (!assembly::RelationTermHasTeeth(r, i))
        continue;
      const std::string role = assembly::RelationTermRole(r, i);
      double z = r.terms[i].teeth;
      if (!NumberField(state, ("Teeth (" + role + ")").c_str(),
                       "rel_teeth_" + role, &z, "%.0f") ||
          z == r.terms[i].teeth)
        continue;
      state.asmEditRefusalFor = r.id;
      state.asmEditRefusal = TeethProblem(z, role + "'s");
      if (!state.asmEditRefusal.empty())
        continue;
      SnapshotAssembly(state);
      r.terms[i].teeth = static_cast<int>(z);
      (void)assembly::DeriveFromTeeth(r);
      asmDoc.BumpVersion();
      SolveActiveAssembly(state);
    }
  if (r.kind == RelationKind::Epicyclic && r.planetTeethSun > 0) {
    // A stepped planet's two gears, edited as the sun's and the ring's
    // teeth are (docs/assemblies/relations.md#stepped-planets).
    for (const auto& [count, what, id] :
         {std::tuple{&r.planetTeethSun, "Planet teeth (at sun)",
                     "rel_teeth_planet_sun"},
          std::tuple{&r.planetTeethRing, "Planet teeth (at ring)",
                     "rel_teeth_planet_ring"}}) {
      double z = *count;
      if (!NumberField(state, what, id, &z, "%.0f") || z == *count)
        continue;
      state.asmEditRefusalFor = r.id;
      state.asmEditRefusal = TeethProblem(z, "stepped planet's");
      if (!state.asmEditRefusal.empty())
        continue;
      SnapshotAssembly(state);
      *count = static_cast<int>(z);
      (void)assembly::DeriveFromTeeth(r);
      asmDoc.BumpVersion();
      SolveActiveAssembly(state);
    }
  }
  if (r.kind == RelationKind::LinearN)
    for (size_t i = 0; i < r.terms.size(); i++)
      ImGui::TextDisabled("%s: coefficient %.5g on its %s",
                          assembly::RelationTermRole(r, i).c_str(),
                          r.terms[i].coefficient.value,
                          DocumentIO::MateDofToString(r.terms[i].dof));
  if (r.kind == RelationKind::Table2D) {
    // The table is add_relation's, as a cam's lift table is: shown, not
    // edited here.
    ImGui::TextDisabled("a table of %zu x %zu values over x and y%s",
                        r.table2d.x.size(), r.table2d.y.size(),
                        r.table2d.periodicX || r.table2d.periodicY
                            ? ", periodic over a turn"
                            : "");
  }
  if (r.kind == RelationKind::Sum && r.terms.size() == 3) {
    // driven = cx x + cy y + phase; the phase in b's unit, degrees for a
    // turn, as a pair relation's.
    const bool turn = r.terms[2].dof == MateDof::Rotation;
    for (size_t i = 0; i < 2; i++)
      ImGui::TextDisabled("ratio %s: %.5g",
                          assembly::RelationTermRole(r, i).c_str(),
                          r.terms[i].coefficient.value);
    double shown = turn ? glm::degrees(-r.phase.value) : -r.phase.value;
    if (NumberField(state, turn ? "Phase (deg)" : "Phase (mm)", "rel_phase",
                    &shown, "%.5g")) {
      const double v = -(turn ? glm::radians(shown) : shown);
      if (v != r.phase) {
        SnapshotAssembly(state);
        r.phase = v;
        asmDoc.BumpVersion();
        SolveActiveAssembly(state);
      }
    }
  }
  double k = r.phase;
  if (!r.TwoInputs() &&
      NumberField(state, "Constant", "rel_constant", &k, "%.5g") &&
      k != r.phase) {
    SnapshotAssembly(state);
    r.phase = k;
    asmDoc.BumpVersion();
    SolveActiveAssembly(state);
  }
  if (state.asmEditRefusalFor == r.id && !state.asmEditRefusal.empty()) {
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.5f, 0.4f, 1.0f));
    ImGui::TextWrapped("%s", state.asmEditRefusal.c_str());
    ImGui::PopStyleColor();
  }
}
} // namespace

void NewAssemblyRelation(AppState& state) {
  if (!state.assembly)
    return;
  if (state.mateTool.active)
    CancelMateTool(state);
  state.asmEditOccurrence = 0;
  state.asmEditRelation = 0;
  state.asmNewRelation = true;
  state.relationDraft = {};
  state.asmEditRefusal.clear();
  // A gear pair is the common case, so its two sides start on the first two
  // mates that turn — visible in the combos, and changed there. Teeth have
  // no default: a count is read off the part, never invented.
  std::vector<DofMateChoice> turning;
  for (const DofMateChoice& c : DofMateChoices(state))
    if (c.rotation)
      turning.push_back(c);
  if (turning.size() >= 2) {
    state.relationDraft.a = {turning[0].path, turning[0].mate, 0.0};
    state.relationDraft.b = {turning[1].path, turning[1].mate, 0.0};
  }
}

void EditAssemblyOccurrence(AppState& state, uint64_t occId) {
  if (!state.assembly)
    return;
  // One tool window at a time: an open mate session or relation editor ends.
  if (state.mateTool.active)
    CancelMateTool(state);
  state.asmEditRelation = 0;
  state.asmNewRelation = false;
  state.asmEditOccurrence = occId;
  state.asmEditRefusal.clear();
}

void EditAssemblyRelation(AppState& state, uint64_t relId) {
  if (!state.assembly)
    return;
  if (state.mateTool.active)
    CancelMateTool(state);
  state.asmEditOccurrence = 0;
  state.asmNewRelation = false;
  state.asmEditRelation = relId;
  state.asmEditRefusal.clear();
}

void DrawAssemblyEditWindow(AppState& state) {
  if (!state.assembly) {
    state.asmEditOccurrence = state.asmEditRelation = 0;
    state.asmNewRelation = false;
    return;
  }
  AssemblyDocument& asmDoc = *state.assembly;
  if (state.asmNewRelation) {
    DrawAddRelationWindow(state);
    return;
  }

  if (state.asmEditOccurrence != 0) {
    Occurrence* sel = asmDoc.FindById(state.asmEditOccurrence);
    if (sel == nullptr) { // deleted, or undone away
      state.asmEditOccurrence = 0;
      return;
    }
    const bool isSub = sel->refKind == OccurrenceRef::Assembly;
    BeginToolWindowFrame(state,
                         isSub ? "Edit sub-assembly" : "Edit occurrence");
    ImGui::TextDisabled("%s: %s", isSub ? "Assembly" : "Part",
                        RefNameById(state, *sel).c_str());
    if (const auto slot = RefSlotIndex(state, *sel)) {
      ImGui::SameLine();
      if (ImGui::SmallButton(isSub ? "Open###open_ref"
                                   : "Edit part###open_ref")) {
        state.asmEditOccurrence = 0;
        ImGui::End();
        SetActivePart(state, *slot);
        return;
      }
    }
    char name[128];
    std::snprintf(name, sizeof(name), "%s", sel->name.c_str());
    if (ImGui::InputText("Name###occ_name", name, sizeof(name),
                         ImGuiInputTextFlags_EnterReturnsTrue)) {
      SnapshotAssembly(state);
      sel->name = name;
      asmDoc.BumpVersion();
    }
    // Each coordinate may be an expression of the variables -- on an
    // occurrence nothing else places (a mated one is where its mates put it).
    bool placedByMates = false;
    if (!sel->fixed)
      for (const Mate& mm : asmDoc.GetMates())
        placedByMates = placedByMates || mm.a.occurrenceId == sel->id ||
                        mm.b.occurrenceId == sel->id;
    static const char* const kAxes[3] = {"X###occ_px", "Y###occ_py",
                                         "Z###occ_pz"};
    ImGui::TextUnformatted("Position (mm)");
    for (int k = 0; k < 3; k++) {
      double at = sel->position[k];
      std::string text = sel->positionExpr[k];
      bool changed = false;
      if (placedByMates) {
        changed = ExprDragDouble(state, kAxes[k], &at, 0.1f, 0.0, 0.0, "%.3f");
      } else {
        changed =
            ExprBoundDrag(state, kAxes[k], &at, &text, 0.1f, 0.0, 0.0, "%.3f");
      }
      if (ImGui::IsItemActivated())
        SnapshotAssembly(state); // one snapshot per drag session
      if (changed) {
        if (text != sel->positionExpr[k])
          SnapshotAssembly(state);
        sel->position[k] = at;
        sel->positionExpr[k] = text;
        asmDoc.BumpVersion();
      }
    }
    glm::dvec3 euler = glm::degrees(glm::eulerAngles(sel->orientation));
    const bool rotChanged =
        ExprDragFloat3(state, "Rotation (deg)###occ_rot", &euler.x, 1.0f);
    if (ImGui::IsItemActivated())
      SnapshotAssembly(state);
    if (rotChanged) {
      sel->orientation = glm::dquat(glm::radians(euler));
      asmDoc.BumpVersion();
    }
    bool fixed = sel->fixed;
    if (ImGui::Checkbox("Fixed (grounded)###occ_fixed", &fixed)) {
      SnapshotAssembly(state);
      sel->fixed = fixed;
      asmDoc.BumpVersion();
    }
    // What it rides on (docs/assemblies/README.md#attaching-in-the-gui),
    // and the way to change it.
    if (sel->attachedTo != 0) {
      ImGui::TextUnformatted(
          ("Rides on '" + OccurrenceLabel(state, asmDoc, sel->attachedTo) +
           "'" + (sel->attachSeat.IsSet() ? ", seated on its faces" : ""))
              .c_str());
      ImGui::SameLine();
      if (ImGui::SmallButton("Detach###occ_edit_detach")) {
        (void)AttachOccurrence(state, sel->id, 0, nullptr, false, nullptr);
        ImGui::End();
        return; // the document moved under `sel`
      }
      if (!sel->attachError.empty()) {
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.5f, 0.4f, 1.0f));
        ImGui::TextWrapped("%s", sel->attachError.c_str());
        ImGui::PopStyleColor();
      }
    } else if (ImGui::SmallButton("Attach to…###occ_edit_attach")) {
      const uint64_t rider = sel->id;
      ImGui::End();
      OpenAttachTool(state, rider); // takes the tool window
      return;
    }
    bool visible = sel->visible;
    if (ImGui::Checkbox("Visible###occ_visible", &visible))
      SetOccurrencesVisible(state, {sel->id}, visible);
    if (isSub)
      DrawSubAssemblyPlacement(state, *sel);
    else
      DrawPartPlacement(state, *sel);
    ImGui::Separator();
    bool remove = false;
    ImGui::BeginDisabled(sel->mirror);
    const bool inContext = ImGui::Button("Edit in context###occ_in_context");
    ImGui::EndDisabled();
    if (sel->mirror)
      ImGui::SetItemTooltip("Placed mirrored: edit the part through an "
                            "occurrence of it as modelled");
    if (inContext) {
      // A4: the part tab, with the assembly ghosted around it.
      const uint64_t id = sel->id;
      state.asmEditOccurrence = 0;
      ImGui::End();
      EnterInContextEdit(state, id);
      return;
    }
    ImGui::SameLine();
    if (ImGui::Button("Delete###occ_edit_delete"))
      remove = true;
    ImGui::SameLine();
    if (ImGui::Button("Close###occ_edit_done"))
      state.asmEditOccurrence = 0;
    const uint64_t id = sel->id;
    ImGui::End();
    if (remove) {
      // Through the Delete verb, so mates on it and the undo step behave
      // as they do from the list.
      state.selection.items = {
          SelectionItem{SelectionItem::Kind::Occurrence, id}};
      state.asmEditOccurrence = 0;
      DeleteSelection(state);
    }
    return;
  }

  if (state.asmEditRelation != 0) {
    Relation* r = nullptr;
    for (Relation& rel : asmDoc.GetRelations())
      if (rel.id == state.asmEditRelation)
        r = &rel;
    if (r == nullptr) {
      state.asmEditRelation = 0;
      return;
    }
    BeginToolWindowFrame(state, "Edit relation");
    ImGui::TextDisabled("%s", RelationTail(*r).c_str());
    if (r->HasTerms()) {
      DrawRelationTerms(state, *r);
    } else {
      DrawRelationSides(state, *r);
      if (r->kind == RelationKind::Intermittent) {
        // Its timing is what is edited; the step and window are its kind's
        // (a Geneva's follow from its slots).
        const Relation::Intermittent& im = r->intermittent;
        LeftLabel("Step");
        ImGui::TextDisabled("%.5g over %.5g deg, once every %.5g deg%s",
                            im.step.value, im.durationDeg.value,
                            im.periodDeg.value,
                            im.slots > 0 ? " (Geneva)" : "");
        double start = im.startDeg;
        if (NumberField(state, "Window opens (deg)", "rel_start", &start,
                        "%.5g") &&
            start != im.startDeg) {
          SnapshotAssembly(state);
          r->intermittent.startDeg = start;
          asmDoc.BumpVersion();
          SolveActiveAssembly(state);
        }
      }
      if (r->kind == RelationKind::Contact) {
        // The shapes decide; what is edited is the sense it is held in,
        // and what is shown is the table they filled.
        LeftLabel("Held toward");
        const char* senses[] = {"Positive", "Negative"};
        int sel = r->toward > 0 ? 0 : 1;
        if (ImGui::Combo("###rel_toward_edit", &sel, senses, 2) &&
            (sel == 0 ? 1 : -1) != r->toward) {
          SnapshotAssembly(state);
          r->toward = sel == 0 ? 1 : -1;
          asmDoc.BumpVersion();
          SolveActiveAssembly(state);
        }
        if (r->contactModel)
          ImGui::TextDisabled(
              "%zu points, within %.2g %s; %zu drop(s)",
              r->contactModel->table.nodes.size(),
              r->contactModel->table.bound *
                  (r->contactModel->turn ? angles::kDegPerRad : 1.0),
              r->contactModel->turn ? "deg" : "mm",
              r->contactModel->table.drops.size());
      }
      if (r->kind == RelationKind::Freewheel)
        ImGui::TextDisabled("drives %s, lead %.4g deg",
                            DocumentIO::FreewheelDrivesToString(r->drives),
                            angles::ToDegrees(r->lead));
      double ratio = r->ratio, phase = r->phase;
      if (r->teethA > 0 && r->teethB > 0) {
        // Made from teeth: the teeth are what is edited, and the ratio
        // follows from them (with the sign an internal gear keeps).
        for (int side = 0; side < 2; side++) {
          double z = side == 0 ? r->teethA : r->teethB;
          if (!NumberField(
                  state, side == 0 ? "Teeth (drives)" : "Teeth (driven)",
                  side == 0 ? "rel_teeth_a" : "rel_teeth_b", &z, "%.0f") ||
              z == (side == 0 ? r->teethA : r->teethB))
            continue;
          state.asmEditRefusalFor = r->id;
          state.asmEditRefusal =
              TeethProblem(z, side == 0 ? "driving gear's" : "driven gear's");
          if (!state.asmEditRefusal.empty())
            continue;
          SnapshotAssembly(state);
          (side == 0 ? r->teethA : r->teethB) = static_cast<int>(z);
          (void)assembly::DeriveFromTeeth(*r);
          asmDoc.BumpVersion();
          SolveActiveAssembly(state);
        }
        LeftLabel("Ratio");
        ImGui::TextDisabled("%.5g", r->ratio.value);
        if (state.asmEditRefusalFor == r->id && !state.asmEditRefusal.empty()) {
          ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.5f, 0.4f, 1.0f));
          ImGui::TextWrapped("%s", state.asmEditRefusal.c_str());
          ImGui::PopStyleColor();
        }
      } else if (r->kind == RelationKind::Linear && r->dofA != r->dofB) {
        // A turn to a slide or back: the ratio in the unit it was stated in
        // (docs/assemblies/relations.md#linear), never the solve's radians.
        const bool turnDrives = r->dofA == MateDof::Rotation;
        const double perDeg = glm::radians(1.0);
        double shown = turnDrives ? r->ratio * perDeg : r->ratio / perDeg;
        if (NumberField(
                state, turnDrives ? "Ratio (mm per deg)" : "Ratio (deg per mm)",
                "rel_ratio_unit", &shown, "%.5g") &&
            shown != 0.0) {
          SnapshotAssembly(state);
          r->ratio = turnDrives ? shown / perDeg : shown * perDeg;
          asmDoc.BumpVersion();
          SolveActiveAssembly(state);
        }
      } else if (r->kind != RelationKind::Intermittent &&
                 r->kind != RelationKind::Contact) {
        std::string text = r->ratio.expr;
        if (ExprBoundDrag(state, "Ratio###rel_ratio", &ratio, &text, 0.01f, 0.0,
                          0.0, "%.5g") &&
            ratio != 0.0 && (ratio != r->ratio || text != r->ratio.expr)) {
          SnapshotAssembly(state);
          r->ratio = ratio;
          r->ratio.expr = text;
          asmDoc.BumpVersion();
          SolveActiveAssembly(state);
        }
      }
      if (r->kind != RelationKind::Contact) {
        // In b's unit, its text in degrees for a turn as every angle's is:
        // the field shows degrees for a turn.
        const bool turn = r->HasTerms() || r->dofB == MateDof::Rotation;
        double shown = turn ? glm::degrees(phase) : phase;
        std::string text = r->phase.expr;
        if (ExprBoundDrag(
                state, turn ? "Phase (deg)###rel_phase" : "Phase###rel_phase",
                &shown, &text, turn ? 1.0f : 0.1f, 0.0, 0.0, "%.5g")) {
          const double v = turn ? glm::radians(shown) : shown;
          if (v != r->phase || text != r->phase.expr) {
            SnapshotAssembly(state);
            r->phase = v;
            r->phase.expr = text;
            asmDoc.BumpVersion();
            SolveActiveAssembly(state);
          }
        }
      }
    }
    if (!r->held.empty())
      ImGui::TextDisabled("%s", r->held.c_str());
    if (!r->error.empty())
      ImGui::TextColored(ImVec4(0.95f, 0.5f, 0.4f, 1.0f), "%s",
                         r->error.c_str());
    ImGui::Separator();
    bool remove = false;
    if (ImGui::Button("Delete###rel_edit_delete"))
      remove = true;
    ImGui::SameLine();
    if (ImGui::Button("Close###rel_edit_done"))
      state.asmEditRelation = 0;
    const uint64_t id = r->id;
    ImGui::End();
    if (remove) {
      SnapshotAssembly(state);
      asmDoc.RemoveRelation(id);
      state.asmEditRelation = 0;
      SolveActiveAssembly(state);
    }
  }
}

} // namespace ui
