// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/PatternMateActions.h"

#include "core/AssemblyLoopSolve.h" // MateAdjustFor
#include "core/Attachment.h"        // LeafOf
#include "core/Command.h"
#include "core/Document.h"
#include "core/features/HolePatternFeature.h"
#include "core/io/ReadContext.h"   // CheckFeatureRoom
#include "ui/AppActionsInternal.h" // LineVertex
#include "ui/AssemblyActions.h"
#include "ui/DerivedActions.h" // PatternFromPlacement
#include "ui/DocumentSlots.h"  // SetActivePart
#include "ui/DragMath.h"       // GizmoScale
#include "ui/FeatureEditor.h"  // PickSlot, kPatternMateToolSlot
#include "ui/JointTool.h"      // SamePlacementRefusal, PlanJointWhereTouching
#include "ui/PreviewFeature.h" // BeginToolWindowFrame

#include "imgui.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <map>
#include <optional>
#include <set>

namespace ui {

namespace {

std::string SlotNameOf(const AppState& state, uint64_t slotId) {
  for (const PartSlot& s : state.parts)
    if (s.id == slotId)
      return s.name;
  return std::to_string(slotId);
}

bool SameLeaf(const Connector& x, const Connector& y) {
  return x.occurrenceId == y.occurrenceId && x.innerPath == y.innerPath;
}

// The holes of a side in its top-level occurrence's space.
std::vector<glm::dvec3>
HolesInOccurrence(const assembly::PlacedPatternSide& s) {
  std::vector<glm::dvec3> out;
  for (const PatternHole& h : s.pattern->Holes())
    out.push_back(glm::dvec3(
        s.innerXf *
        glm::dvec4(assembly::HandedPoint(h.position, s.mirrored), 1.0)));
  return out;
}

// Where a mate puts b's top-level occurrence in a's: Fa · Adjust · Fb^-1.
glm::dmat4 Relative(const glm::dmat4& fa, const glm::dmat4& adjust,
                    const glm::dmat4& fb) {
  return fa * adjust * glm::inverse(fb);
}

// The one line every hole lies on along its own axis -- {a point of it, its
// direction} -- or nullopt when they do not. Holes like that (two
// single-hole mates at the two ends of one pin) fix the line and not the
// turn about it, however many there are.
std::optional<std::pair<glm::dvec3, glm::dvec3>>
CommonHoleAxis(const std::vector<std::pair<glm::dvec3, glm::dvec3>>& holes) {
  if (holes.size() < 2)
    return std::nullopt;
  const glm::dvec3 p0 = holes.front().first;
  const glm::dvec3 d = glm::normalize(holes.front().second);
  constexpr double kParallelSin = 1e-6;
  for (const auto& [p, axis] : holes) {
    if (glm::length(glm::cross(glm::normalize(axis), d)) > kParallelSin)
      return std::nullopt;
    if (glm::length(glm::cross(p - p0, d)) > assembly::kPatternAlignMm)
      return std::nullopt;
  }
  return std::make_pair(p0, d);
}

int HolesOfMate(AppState& state, const Mate& m) {
  const auto side = assembly::ResolveConnectorPattern(
      m.a, *state.assembly, PartResolverFor(state), AssemblyResolverFor(state));
  return side ? static_cast<int>(side->pattern->Holes().size()) : 0;
}

// A fastener mate fit_fastener made: by its mark, which a rename keeps
// (an older file's "Bolted ..." names were read as the mark on load).
bool IsBolted(const Mate& m) {
  return m.bolted && m.type == MateType::Fastened && !m.joint &&
         !assembly::IsPatternMate(m);
}

} // namespace

std::vector<PlacedPattern>
PlacedPatterns(AppState& state, const std::vector<uint64_t>& occurrences) {
  std::vector<PlacedPattern> out;
  if (!state.assembly)
    return out;
  const assembly::PartResolver partById = PartResolverFor(state);
  for (const assembly::FlatInstance& leaf : FlattenActiveAssembly(state)) {
    if (!occurrences.empty() &&
        std::find(occurrences.begin(), occurrences.end(),
                  leaf.rootOccurrenceId) == occurrences.end())
      continue;
    const Document* part = partById(leaf.partId, leaf.configurationId);
    if (part == nullptr)
      continue;
    const glm::dmat4& m = leaf.world;
    // The leaf's geometry is its part's, or the mirror image of it.
    const auto handed = [&](const glm::dvec3& v) {
      return assembly::HandedPoint(v, leaf.mirrored);
    };
    for (const auto& f : part->GetFeatures()) {
      const auto* hp = dynamic_cast<const HolePatternFeature*>(f.get());
      if (hp == nullptr)
        continue;
      PlacedPattern p;
      p.occurrence = leaf.rootOccurrenceId;
      p.innerPath = leaf.innerIds;
      p.path = leaf.path;
      p.partId = leaf.partId;
      p.partName = SlotNameOf(state, leaf.partId);
      p.pattern = hp;
      p.error = hp->IsSuppressed() ? std::string("suppressed") : hp->GetError();
      if (p.error.empty()) {
        for (const PatternHole& h : hp->Holes())
          p.holes.push_back(
              {h.id, glm::dvec3(m * glm::dvec4(handed(h.position), 1.0))});
        const glm::dmat4& j = hp->JointFrame();
        p.axis = glm::normalize(
            glm::dvec3(m * glm::dvec4(handed(glm::dvec3(j[2])), 0.0)));
        p.origin = glm::dvec3(m * glm::dvec4(handed(glm::dvec3(j[3])), 1.0));
      }
      out.push_back(std::move(p));
    }
  }
  return out;
}

PatternMatePlan PlanPatternMates(AppState& state,
                                 const std::vector<PatternPair>& pairs,
                                 bool replaceFastenerMates, double offset) {
  PatternMatePlan plan;
  const auto refuse = [&](std::string why) {
    plan.ok = false;
    plan.why = std::move(why);
    return plan;
  };
  if (!state.assembly)
    return refuse("the active document is not an assembly");
  if (pairs.empty())
    return refuse("name at least one pair of patterns");
  const AssemblyDocument& doc = *state.assembly;
  const assembly::PartResolver partById = PartResolverFor(state);
  const assembly::AssemblyResolver asmById = AssemblyResolverFor(state);
  const auto pairName = [&](size_t k) {
    return pairs.size() == 1 ? std::string()
                             : "pair " + std::to_string(k + 1) + ": ";
  };
  std::vector<assembly::PlacedPatternSide> sidesA, sidesB;
  for (size_t k = 0; k < pairs.size(); k++) {
    const PatternPair& pr = pairs[k];
    if (std::string w = SamePlacementRefusal(state, pr.a, pr.b); !w.empty()) {
      plan.badPair = static_cast<int>(k);
      return refuse(pairName(k) + w);
    }
    std::string whyA, whyB;
    const auto a =
        assembly::ResolveConnectorPattern(pr.a, doc, partById, asmById, &whyA);
    const auto b =
        assembly::ResolveConnectorPattern(pr.b, doc, partById, asmById, &whyB);
    if (!a || !b) {
      plan.badPair = static_cast<int>(k);
      return refuse(pairName(k) + "side " + (!a ? "a: " + whyA : "b: " + whyB));
    }
    const assembly::PatternComparison cmp = assembly::ComparePatterns(*a, *b);
    plan.comparisons.push_back(cmp);
    plan.holes.push_back(static_cast<int>(cmp.holesA));
    if (!cmp.ok) {
      plan.badPair = static_cast<int>(k);
      std::string why =
          pairName(k) + "the layouts of '" + a->label + "' and '" + b->label +
          "' do not match: " + cmp.text + " (they must agree within " +
          std::format("{:.2f}", assembly::kPatternAlignMm) + " mm)";
      if (!cmp.behind.empty())
        why += "; " + cmp.behind +
               " -- update_derived on the copy takes "
               "its source as it is now";
      return refuse(std::move(why));
    }
    sidesA.push_back(*a);
    sidesB.push_back(*b);
  }

  // Two holes in all: one fixes a point and not the turn about it. The part
  // located is b's, unless b's occurrence is fixed and a's is not.
  for (size_t k = 0; k < pairs.size(); k++) {
    const Occurrence* oa = doc.FindById(pairs[k].a.occurrenceId);
    const Occurrence* ob = doc.FindById(pairs[k].b.occurrenceId);
    const uint64_t located =
        (ob != nullptr && ob->fixed && oa != nullptr && !oa->fixed)
            ? pairs[k].a.occurrenceId
            : pairs[k].b.occurrenceId;
    int holes = 0;
    for (size_t j = 0; j < pairs.size(); j++)
      if (pairs[j].a.occurrenceId == located ||
          pairs[j].b.occurrenceId == located)
        holes += plan.holes[j];
    for (const Mate& m : doc.GetMates())
      if (assembly::IsPatternMate(m) &&
          (m.a.occurrenceId == located || m.b.occurrenceId == located))
        holes += HolesOfMate(state, m);
    if (holes < 2) {
      plan.oneHole = true;
      const Occurrence* o = doc.FindById(located);
      return refuse(pairName(k) + "'" + (o ? o->name : std::string("?")) +
                    "' would be located by one hole in all: one hole fixes "
                    "a point and not the turn about it. Name a second pair, "
                    "or use a revolute mate on the hole");
    }
    // Two holes or more, but all on one axis: the part still turns about it.
    std::vector<std::pair<glm::dvec3, glm::dvec3>> located_holes;
    const auto collect = [&](const assembly::PlacedPatternSide& side) {
      const glm::dvec3 axis(assembly::PlacedJointFrame(side)[2]);
      for (const glm::dvec3& q : HolesInOccurrence(side))
        located_holes.emplace_back(q, axis);
    };
    for (size_t j = 0; j < pairs.size(); j++) {
      if (pairs[j].a.occurrenceId == located)
        collect(sidesA[j]);
      else if (pairs[j].b.occurrenceId == located)
        collect(sidesB[j]);
    }
    for (const Mate& m : doc.GetMates()) {
      if (!assembly::IsPatternMate(m) ||
          (m.a.occurrenceId != located && m.b.occurrenceId != located))
        continue;
      const auto side = assembly::ResolveConnectorPattern(
          m.a.occurrenceId == located ? m.a : m.b, doc, partById, asmById);
      if (side)
        collect(*side);
    }
    if (const auto line = CommonHoleAxis(located_holes)) {
      plan.oneAxis = true;
      const Occurrence* o = doc.FindById(located);
      const glm::dmat4 place = o ? o->Rigid() : glm::dmat4(1.0);
      const glm::dvec3 at(place * glm::dvec4(line->first, 1.0));
      const glm::dvec3 along =
          glm::normalize(glm::dvec3(place * glm::dvec4(line->second, 0.0)));
      return refuse(std::format(
          "{}'{}' would be located by {} holes all on one axis, through "
          "({:.2f}, {:.2f}, {:.2f}) mm along ({:.3f}, {:.3f}, {:.3f}) in the "
          "assembly: holes on one axis fix that line and not the turn about "
          "it. Name a pair off that axis, or use a revolute mate on it",
          pairName(k), o ? o->name : std::string("?"), located_holes.size(),
          at.x, at.y, at.z, along.x, along.y, along.z));
    }
  }

  // Bolted mates on the same two leaves: the ones that hold them where the
  // patterns would not put them refuse the plan, or are replaced.
  const glm::dmat4 adjust = assembly::MateAdjustFor(
      true, 0.0, offset, 0.0, 0.0, glm::dquat(1.0, 0.0, 0.0, 0.0));
  for (size_t k = 0; k < pairs.size(); k++) {
    const glm::dmat4 want =
        Relative(assembly::PlacedJointFrame(sidesA[k]), adjust,
                 assembly::PlacedJointFrame(sidesB[k]));
    const std::vector<glm::dvec3> probe = HolesInOccurrence(sidesB[k]);
    for (const Mate& m : doc.GetMates()) {
      if (!IsBolted(m))
        continue;
      const bool same = SameLeaf(m.a, pairs[k].a) && SameLeaf(m.b, pairs[k].b);
      const bool swapped =
          SameLeaf(m.a, pairs[k].b) && SameLeaf(m.b, pairs[k].a);
      if (!same && !swapped)
        continue;
      const auto fa = assembly::MateConnectorFrame(m, false, doc, partById,
                                                   nullptr, asmById);
      const auto fb = assembly::MateConnectorFrame(m, true, doc, partById,
                                                   nullptr, asmById);
      if (!fa || !fb)
        continue; // errored already, and says so; it places nothing
      glm::dmat4 held =
          Relative(*fa,
                   assembly::MateAdjustFor(m.flipped, m.rotation, m.offset,
                                           m.dx, m.dy, m.ballRotation),
                   *fb);
      if (swapped)
        held = glm::inverse(held);
      double worst = 0.0;
      for (const glm::dvec3& q : probe)
        worst =
            std::max(worst, glm::length(glm::dvec3(want * glm::dvec4(q, 1.0)) -
                                        glm::dvec3(held * glm::dvec4(q, 1.0))));
      if (worst <= assembly::kPatternAlignMm)
        continue; // consistent: it stays, and the solve finds it redundant
      plan.conflicting.push_back(m.id);
      plan.conflictText += (plan.conflictText.empty() ? "" : ", ") + m.name +
                           " (" + std::to_string(m.id) + ") by " +
                           std::format("{:.2f}", worst) + " mm";
    }
  }
  if (!plan.conflicting.empty() && !replaceFastenerMates)
    return refuse("fastener mates already hold these parts where the "
                  "patterns would not put them: " +
                  plan.conflictText +
                  ". replace_fastener_mates: true removes them in the same "
                  "step");
  plan.ok = true;
  return plan;
}

std::vector<uint64_t> ReplacedBolted(const PatternMatePlan& plan) {
  return plan.conflicting;
}

std::vector<uint64_t>
AddPatternMates(AppState& state, const std::vector<PatternPair>& pairs,
                const PatternMatePlan& plan, const std::string& name,
                double offset, const std::string& offsetExpr, bool replace) {
  std::vector<uint64_t> ids;
  if (!state.assembly || !plan.ok)
    return ids;
  SnapshotAssembly(state);
  if (replace)
    for (uint64_t id : plan.conflicting)
      state.assembly->RemoveMate(id);
  const std::string base = name.empty() ? std::string("Pattern") : name;
  for (size_t k = 0; k < pairs.size(); k++) {
    Mate m;
    m.type = MateType::Fastened;
    m.flipped = true;
    m.offset = offset;
    m.offset.expr = offsetExpr;
    m.a = pairs[k].a;
    m.b = pairs[k].b;
    m.name = k == 0 ? base : base + " " + std::to_string(k + 1);
    ids.push_back(state.assembly->AddMate(std::move(m)));
  }
  if (!offsetExpr.empty())
    (void)assembly::EvaluateExprs(*state.assembly, state.projectSymbols);
  SolveActiveAssembly(state);
  return ids;
}

// ---- The tool
// -----------------------------------------------------------------

PatternMateTool& PatternMateToolOf(AppState& state) {
  if (!state.patternMateTool)
    state.patternMateTool = std::make_shared<PatternMateTool>();
  return *state.patternMateTool;
}

bool PatternMateToolOpen(const AppState& state) {
  return state.patternMateTool && state.patternMateTool->open;
}

namespace {

void ArmPatternSide(AppState& state, bool second) {
  state.slotPick = {
      kPatternMateToolSlot,
      static_cast<int>(second ? PickSlot::PatternPartB
                              : PickSlot::PatternPartA),
      SelectionKindBit(SelectionItem::Kind::Connector), /*multi=*/false,
      second ? "Pick the part it is placed on" : "Pick the part to place"};
}

// The pairs listed plus the pending one when both its sides are set.
std::vector<PatternPair> ToolPairs(const PatternMateTool& tool) {
  std::vector<PatternPair> out = tool.pairs;
  if (tool.haveA && tool.haveB)
    out.push_back(tool.pending);
  return out;
}

void Recheck(AppState& state) {
  PatternMateTool& tool = PatternMateToolOf(state);
  tool.why.clear();
  const std::vector<PatternPair> pairs = ToolPairs(tool);
  if (pairs.empty())
    return;
  const PatternMatePlan plan = PlanPatternMates(state, pairs, false);
  if (!plan.ok)
    tool.why = plan.why;
}

std::string PatternLabel(AppState& state, const Connector& c) {
  if (!state.assembly)
    return "?";
  std::string why;
  const auto side = assembly::ResolveConnectorPattern(
      c, *state.assembly, PartResolverFor(state), AssemblyResolverFor(state),
      &why);
  if (!side)
    return why;
  return side->label + " (" + std::to_string(side->pattern->Holes().size()) +
         " holes)";
}

} // namespace

void OpenPatternMateTool(AppState& state) {
  PatternMateTool& tool = PatternMateToolOf(state);
  tool = PatternMateTool{};
  tool.open = true;
  ArmPatternSide(state, /*second=*/false);
}

void ClosePatternMateTool(AppState& state) {
  if (state.patternMateTool)
    state.patternMateTool->open = false;
  if (state.slotPick.featureId == kPatternMateToolSlot)
    state.slotPick = {};
}

void SetPatternSide(AppState& state, bool second, const PlacedPattern& pick) {
  PatternMateTool& tool = PatternMateToolOf(state);
  Connector c;
  c.occurrenceId = pick.occurrence;
  c.innerPath = pick.innerPath;
  c.anchor.patternId = pick.pattern->GetId();
  (second ? tool.pending.b : tool.pending.a) = c;
  (second ? tool.haveB : tool.haveA) = true;
  if (!second && !tool.haveB)
    ArmPatternSide(state, true);
  else if (state.slotPick.featureId == kPatternMateToolSlot)
    state.slotPick = {};
  Recheck(state);
}

void PatternMatePartPicked(AppState& state, const SelectionItem& item) {
  if (item.kind != SelectionItem::Kind::Connector) {
    state.slotPick.miss = "that is not a part -- click a part";
    return;
  }
  const bool second =
      state.slotPick.slot == static_cast<int>(PickSlot::PatternPartB);
  // The part's patterns: the one on the clicked face, else the first.
  const std::vector<PlacedPattern> placed = PlacedPatterns(state, {item.id});
  const PlacedPattern* chosen = nullptr;
  for (const PlacedPattern& p : placed) {
    if (p.innerPath != item.innerPath || !p.error.empty())
      continue;
    if (chosen == nullptr)
      chosen = &p;
    if (item.element.IsSet() &&
        p.pattern->face.featureId == item.element.featureId &&
        p.pattern->face.name == item.element.name)
      chosen = &p;
  }
  if (chosen == nullptr) {
    // No pattern there: the side is the part, so Copy can offer itself.
    PatternMateTool& tool = PatternMateToolOf(state);
    if (second && tool.haveA) {
      Connector c;
      c.occurrenceId = item.id;
      c.innerPath = item.innerPath;
      tool.pending.b = c;
      tool.haveB = false;
      tool.why = "that part has no hole pattern: copy the first part's "
                 "pattern into it, or pick another part";
      state.slotPick.miss.clear();
      return;
    }
    state.slotPick.miss = "that part has no hole pattern to place it by";
    return;
  }
  state.slotPick.miss.clear();
  SetPatternSide(state, second, *chosen);
}

bool AddPatternMatesFromTool(AppState& state) {
  PatternMateTool& tool = PatternMateToolOf(state);
  const std::vector<PatternPair> pairs = ToolPairs(tool);
  const PatternMatePlan plan = PlanPatternMates(state, pairs, false);
  if (!plan.ok) {
    tool.why = plan.why;
    return false;
  }
  const std::vector<uint64_t> ids =
      AddPatternMates(state, pairs, plan, "Pattern", 0.0, "", false);
  tool.added += static_cast<int>(ids.size());
  tool.pairs.clear();
  tool.pending = PatternPair{};
  tool.haveA = tool.haveB = false;
  tool.why.clear();
  int errored = 0;
  for (uint64_t id : ids)
    if (const Mate* m = state.assembly->FindMateById(id); m && MateErrored(*m))
      errored++;
  tool.status = std::to_string(ids.size()) + " pattern mate(s) added" +
                (errored ? ", " + std::to_string(errored) + " in error" : "");
  ArmPatternSide(state, false);
  return true;
}

std::string CopyPatternIntoPart(AppState& state) {
  PatternMateTool& tool = PatternMateToolOf(state);
  if (!state.assembly)
    return "the active document is not an assembly";
  if (!tool.haveA || tool.pending.b.occurrenceId == 0)
    return "pick the part with the pattern, then the part to copy it into";
  const Connector src = tool.pending.a;
  Connector dst = tool.pending.b;
  dst.anchor = ConnectorAnchor{};
  // Where the two parts touch: the face of the second part the copy stands on.
  Mate asked;
  asked.a.occurrenceId = src.occurrenceId;
  asked.a.innerPath = src.innerPath;
  asked.b = dst;
  const TouchingPlan touch = PlanJointWhereTouching(state, asked, false);
  if (touch.chosen.empty())
    return "the two parts do not stand in contact (" + touch.why +
           "): a copy is made on the face where they touch";
  const std::vector<assembly::FlatInstance> leaves =
      FlattenActiveAssembly(state);
  const auto leafOf = [&](const Connector& c) {
    std::vector<uint64_t> path{c.occurrenceId};
    path.insert(path.end(), c.innerPath.begin(), c.innerPath.end());
    return attach::LeafOf(leaves, path);
  };
  const auto la = leafOf(src), lb = leafOf(dst);
  if (!la || !lb)
    return "a side names no part";
  const assembly::FlatInstance& A = leaves[*la];
  const assembly::FlatInstance& B = leaves[*lb];
  if (B.mirrored)
    return "'" + B.path +
           "' is placed mirrored: copy the pattern into its "
           "part from the part's own tab";
  PatternSource source;
  source.slotId = A.partId;
  source.partName = A.path;
  source.patternId = src.anchor.patternId;
  source.occurrenceId = A.rootOccurrenceId;
  source.placement = glm::inverse(B.world) * A.world;
  source.mirrored = A.mirrored;
  // The copy is made on the second part's own tab, as a part edit is, and
  // the assembly is shown again for the mate.
  size_t asmSlot = SIZE_MAX, partSlot = SIZE_MAX;
  for (size_t i = 0; i < state.parts.size(); i++) {
    if (state.parts[i].id == B.partId)
      partSlot = i;
    if (static_cast<int>(i) == state.activePart)
      asmSlot = i;
  }
  if (partSlot == SIZE_MAX || asmSlot == SIZE_MAX)
    return "the second part has no tab";
  SetActivePart(state, partSlot);
  std::string why;
  uint64_t copyId = 0;
  if (!state.document) {
    why = "the second part could not be opened";
  } else if (std::string room = readctx::CheckFeatureRoom(*state.document, 1);
             !room.empty()) {
    why = std::move(room);
  } else {
    auto hp = std::make_unique<HolePatternFeature>("Pattern copy");
    hp->copy = true;
    why = PatternFromPlacement(state, source, touch.chosen.front().b, *hp);
    if (why.empty()) {
      hp->SetName(hp->sourceName.empty() ? "Pattern copy"
                                         : "Holes from " + hp->sourceName);
      if (state.commands->Execute(
              std::make_unique<AddFeatureCommand>(std::move(hp)),
              *state.document))
        copyId = state.document->GetFeature(state.document->FeatureCount() - 1)
                     ->GetId();
      else
        why = "the copy could not be added";
    }
  }
  SetActivePart(state, asmSlot);
  if (!why.empty())
    return why;
  dst.anchor.patternId = copyId;
  tool.pending.b = dst;
  tool.haveB = true;
  Recheck(state);
  if (!tool.why.empty())
    return tool.why;
  (void)AddPatternMatesFromTool(state);
  return {};
}

void DrawPatternMateToolWindow(AppState& state) {
  BeginToolWindowFrame(state, "Fasten by pattern");
  PatternMateTool& tool = PatternMateToolOf(state);
  if (state.assembly == nullptr) {
    ImGui::TextWrapped("A pattern mate places a part of an ASSEMBLY by its "
                       "holes. Switch to an assembly tab.");
    if (ImGui::Button("Close###pmate_done_notab"))
      ClosePatternMateTool(state);
    ImGui::End();
    return;
  }
  const std::vector<PlacedPattern> placed = PlacedPatterns(state);
  // Each side: picked in the viewport, or chosen from the placed patterns.
  const auto side = [&](bool second) {
    const bool have = second ? tool.haveB : tool.haveA;
    const Connector& c = second ? tool.pending.b : tool.pending.a;
    ImGui::TextDisabled("%s", second ? "On" : "Place");
    ImGui::SameLine();
    const std::string preview =
        have
            ? PatternLabel(state, c)
            : std::string(second ? "the part it goes on" : "the part to place");
    const std::string combo =
        std::string("###pmate_side_") + (second ? "b" : "a");
    ImGui::SetNextItemWidth(-1.0f);
    if (ImGui::BeginCombo(combo.c_str(), preview.c_str())) {
      for (size_t i = 0; i < placed.size(); i++) {
        const PlacedPattern& p = placed[i];
        if (!p.error.empty())
          continue;
        const std::string label = p.path + "/" + p.pattern->GetName() + " (" +
                                  std::to_string(p.holes.size()) +
                                  " holes)###pmate_pick_" +
                                  (second ? "b" : "a") + std::to_string(i);
        if (ImGui::Selectable(label.c_str()))
          SetPatternSide(state, second, p);
      }
      ImGui::EndCombo();
    }
  };
  ImGui::TextDisabled("Click a part in the viewport, or choose its pattern.");
  side(false);
  side(true);
  if (!tool.pairs.empty()) {
    ImGui::Separator();
    for (size_t k = 0; k < tool.pairs.size(); k++)
      ImGui::BulletText("%s  on  %s",
                        PatternLabel(state, tool.pairs[k].a).c_str(),
                        PatternLabel(state, tool.pairs[k].b).c_str());
  }
  ImGui::BeginDisabled(!(tool.haveA && tool.haveB) || !tool.why.empty());
  if (ImGui::Button("Add another pair###pmate_more")) {
    tool.pairs.push_back(tool.pending);
    tool.pending = PatternPair{};
    tool.haveA = tool.haveB = false;
    ArmPatternSide(state, false);
  }
  ImGui::EndDisabled();

  ImGui::Separator();
  const std::vector<PatternPair> pairs = ToolPairs(tool);
  if (pairs.empty()) {
    ImGui::TextDisabled("Pick the pattern of the part to place, and the "
                        "pattern it goes on.");
  } else if (tool.why.empty()) {
    int holes = 0;
    const PatternMatePlan plan = PlanPatternMates(state, pairs, false);
    for (int h : plan.holes)
      holes += h;
    ImGui::Text("%zu pair(s), %d holes line up", pairs.size(), holes);
  } else {
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.75f, 0.25f, 1.0f));
    ImGui::TextWrapped("%s", tool.why.c_str());
    ImGui::PopStyleColor();
  }
  if (!state.slotPick.miss.empty()) {
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.75f, 0.25f, 1.0f));
    ImGui::TextWrapped("%s", state.slotPick.miss.c_str());
    ImGui::PopStyleColor();
  }
  // The second part has no pattern: the first's copied into it, then mated.
  if (tool.haveA && !tool.haveB && tool.pending.b.occurrenceId != 0) {
    const Occurrence* o = state.assembly->FindById(tool.pending.b.occurrenceId);
    const std::string label = "Copy the pattern into " +
                              (o ? o->name : std::string("the part")) +
                              "###pmate_copy";
    if (ImGui::Button(label.c_str()))
      if (const std::string why = CopyPatternIntoPart(state); !why.empty())
        tool.why = why;
  }
  ImGui::Separator();
  ImGui::BeginDisabled(pairs.empty() || !tool.why.empty());
  if (ImGui::Button("Add###pmate_add"))
    (void)AddPatternMatesFromTool(state);
  ImGui::EndDisabled();
  if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled) &&
      !tool.why.empty())
    ImGui::SetTooltip("%s", tool.why.c_str());
  ImGui::SameLine();
  if (ImGui::Button("Close###pmate_done"))
    ClosePatternMateTool(state);
  if (!tool.status.empty())
    ImGui::TextDisabled("%s", tool.status.c_str());
  ImGui::End();
}

void AppendPatternMarks(AppState& state, std::vector<LineVertex3D>& lines) {
  if (!PatternMateToolOpen(state) || !state.assembly)
    return;
  const PatternMateTool& tool = *state.patternMateTool;
  const float r = GizmoScale(state) * 0.04f;
  const auto chosen = [&](const PlacedPattern& p) {
    for (const PatternPair& pr : ToolPairs(tool))
      for (const Connector* c : {&pr.a, &pr.b})
        if (c->occurrenceId == p.occurrence && c->innerPath == p.innerPath &&
            c->anchor.patternId == p.pattern->GetId())
          return true;
    for (const auto& [have, c] : {std::pair{tool.haveA, &tool.pending.a},
                                  std::pair{tool.haveB, &tool.pending.b}})
      if (have && c->occurrenceId == p.occurrence &&
          c->innerPath == p.innerPath &&
          c->anchor.patternId == p.pattern->GetId())
        return true;
    return false;
  };
  for (const PlacedPattern& p : PlacedPatterns(state)) {
    if (!p.error.empty())
      continue;
    const glm::vec3 color = chosen(p) ? glm::vec3(0.35f, 0.95f, 0.55f)
                                      : glm::vec3(0.95f, 0.80f, 0.30f);
    const glm::dvec3 z = p.axis;
    const glm::dvec3 x = glm::normalize(
        std::abs(z.x) < 0.9 ? glm::cross(z, glm::dvec3(1, 0, 0))
                            : glm::cross(z, glm::dvec3(0, 1, 0)));
    const glm::dvec3 y = glm::cross(z, x);
    constexpr int kSegments = 16;
    for (const PlacedPattern::Hole& h : p.holes)
      for (int s = 0; s < kSegments; s++) {
        const double t0 = 2.0 * glm::pi<double>() * s / kSegments;
        const double t1 = 2.0 * glm::pi<double>() * (s + 1) / kSegments;
        const glm::dvec3 a =
            h.world + double(r) * (std::cos(t0) * x + std::sin(t0) * y);
        const glm::dvec3 b =
            h.world + double(r) * (std::cos(t1) * x + std::sin(t1) * y);
        lines.push_back(LineVertex(glm::vec3(a), color));
        lines.push_back(LineVertex(glm::vec3(b), color));
      }
  }
}

} // namespace ui
