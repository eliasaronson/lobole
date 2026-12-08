// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/JointTool.h"

#include "cad/CADKernel.h"         // ArmOccSignalHandlers
#include "core/AssemblySolve.h"    // FollowedFace
#include "core/io/Serialization.h" // JointKindToString
#include "ui/AssemblyActions.h"
#include "ui/BackgroundJobs.h"
#include "ui/FeatureEditor.h"  // PickSlot, kJointToolSlot
#include "ui/PreviewFeature.h" // BeginToolWindowFrame

#include "imgui.h"

#include <Standard_Failure.hxx>

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <format>
#include <optional>
#include <stdexcept>
#include <thread>

namespace ui {

namespace {

assembly::AssemblyResolver Resolver(AppState& state) {
  return [&state](uint64_t id) -> const AssemblyDocument* {
    return AssemblyDocById(state, id);
  };
}

// Every check's: the bodies' copies and the answers, kept between checks,
// so a second after a small edit measures only what moved.
std::shared_ptr<attach::Cache> TheCache() {
  static const std::shared_ptr<attach::Cache> cache = attach::NewCache();
  return cache;
}

} // namespace

void ForgetAttachmentChecks() { attach::Clear(*TheCache()); }

namespace {

void Record(AppState& state, const attach::Report& rep, uint64_t version) {
  state.floatingOccurrences.clear();
  for (const std::vector<size_t>& piece : rep.floating)
    for (size_t i : piece)
      state.floatingOccurrences[rep.roots[i]].push_back(rep.has.at(i).line);
  size_t floating = 0;
  for (const auto& piece : rep.floating)
    floating += piece.size();
  state.attachmentSummary =
      floating == 0
          ? std::format("all {} parts are held to the ground", rep.checked)
          : std::format("{} of {} parts are not held to the ground, in {} "
                        "piece{}",
                        floating, rep.checked, rep.floating.size(),
                        rep.floating.size() == 1 ? "" : "s");
  state.attachmentChecked = true;
  state.attachmentVersion = version;
}

const char* KindLabel(JointKind k) {
  switch (k) {
  case JointKind::Weld:
    return "Weld";
  case JointKind::Braze:
    return "Braze";
  case JointKind::Bond:
    return "Bond";
  case JointKind::Press:
    return "Press fit";
  case JointKind::Clamp:
    return "Clamp";
  case JointKind::Clip:
    return "Clip";
  }
  return "Weld";
}

// The joint mate the tool's picks make.
Mate ToolJoint(const AppState& state) {
  Mate j;
  j.joint = MateJoint{state.jointTool.kind, std::nullopt};
  j.name = KindLabel(state.jointTool.kind);
  j.a = state.jointTool.a;
  j.b = state.jointTool.b;
  return j;
}

// The picked faces' gap, and why Add is refused when it is; where they
// touch, the pair Add joins.
void Refresh(AppState& state) {
  AppState::JointTool& tool = state.jointTool;
  tool.gapMm.reset();
  tool.why.clear();
  tool.found.clear();
  tool.alike = false;
  if (!(tool.haveA && tool.haveB) || !state.assembly)
    return;
  if (tool.touching) {
    const TouchingPlan plan =
        PlanJointWhereTouching(state, ToolJoint(state), /*all=*/false);
    tool.why = plan.why;
    tool.alike = plan.alike;
    if (!plan.chosen.empty()) {
      tool.gapMm = plan.chosen.front().gapMm;
      tool.found = TouchingPairText(plan.chosen.front());
    }
    return;
  }
  const attach::FaceGap g =
      attach::JointGap(ToolJoint(state), FlattenActiveAssembly(state));
  tool.gapMm = g.mm;
  if (!g.mm)
    tool.why = g.why;
  else if (*g.mm > attach::kJointTouchMm)
    tool.why = std::format("the faces are {:.2f} mm apart; a joint holds "
                           "faces that touch (within {:.2f} mm). Move the "
                           "part onto the face, or pick the face it is on",
                           *g.mm, attach::kJointTouchMm);
}

} // namespace

attach::Report CheckActiveAttachment(AppState& state,
                                     const std::vector<attach::LeafRef>& ground,
                                     const std::vector<attach::LeafRef>& only) {
  if (!state.assembly)
    throw std::runtime_error("the active document is not an assembly");
  const uint64_t version = state.assembly->Version();
  const attach::Report rep =
      attach::Check(*state.assembly, FlattenActiveAssembly(state),
                    Resolver(state), ground, only, TheCache());
  Record(state, rep, version);
  return rep;
}

AttachmentRun
PrepareActiveAttachment(AppState& state,
                        const std::vector<attach::LeafRef>& ground,
                        const std::vector<attach::LeafRef>& only) {
  if (!state.assembly)
    throw std::runtime_error("the active document is not an assembly");
  AttachmentRun run;
  run.version = state.assembly->Version();
  run.input = attach::Prepare(*state.assembly, FlattenActiveAssembly(state),
                              Resolver(state), ground, only, TheCache(),
                              /*copies=*/true);
  return run;
}

uint64_t StartAttachmentJob(AppState& state, AttachmentRun run,
                            AttachmentDone done) {
  struct Out {
    std::optional<attach::Report> report;
    std::string error;
  };
  auto out = std::make_shared<Out>();
  auto bg = std::make_unique<BackgroundJob>();
  bg->kind = "attachment";
  bg->label = "Checking what holds each part";
  bg->cancellable = true;
  bg->fraction.store(0.0);
  BackgroundJob* raw = bg.get();
  // Holds the job before it runs (tests only), so a smoke can watch it
  // wait off the frame and cancel it.
  int holdMs = 0;
  if (const char* ms = std::getenv("LOBOLE_TEST_ATTACHMENT_MS"))
    holdMs = std::max(0, std::atoi(ms));
  bg->thread = std::thread([out, raw, holdMs, input = run.input]() mutable {
    ArmOccSignalHandlers();
    for (int waited = 0; waited < holdMs && !raw->cancel.load(); waited += 10)
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    try {
      out->report = attach::Run(*input, &raw->cancel, &raw->fraction);
    } catch (const attach::Cancelled&) {
      out->error = "cancelled";
    } catch (const Standard_Failure& e) {
      out->error =
          std::string("the attachment check failed: ") +
          (e.GetMessageString() ? e.GetMessageString() : "OpenCASCADE failure");
    } catch (const std::exception& e) {
      out->error = e.what();
    }
    input.reset();         // the copies go on the worker, not the frame
    raw->done.store(true); // last
  });
  const uint64_t version = run.version;
  bg->finish = [out, version, done = std::move(done)](AppState& s) {
    if (out->report)
      Record(s, *out->report, version);
    if (done)
      done(s, out->report ? &*out->report : nullptr, out->error);
    return true;
  };
  return StartBackgroundJob(state, std::move(bg)).id;
}

void RunAttachmentCheck(AppState& state) {
  if (BackgroundJobRunning(state, "attachment"))
    return;
  const uint64_t version = state.assembly ? state.assembly->Version() : 0;
  const auto refuse = [version](AppState& s, const std::string& why) {
    s.floatingOccurrences.clear();
    s.attachmentSummary = why;
    s.attachmentChecked = true;
    s.attachmentVersion = version;
  };
  try {
    StartAttachmentJob(state, PrepareActiveAttachment(state, {}, {}),
                       [refuse](AppState& s, const attach::Report* rep,
                                const std::string& error) {
                         // A cancelled check changes nothing: the marks
                         // the last one left stay, for what they were.
                         if (rep == nullptr && error != "cancelled")
                           refuse(s, error);
                       });
  } catch (const std::exception& e) {
    refuse(state, e.what());
  }
}

bool AttachmentMarksCurrent(const AppState& state) {
  return state.attachmentChecked && state.assembly &&
         state.attachmentVersion == state.assembly->Version();
}

std::vector<std::vector<std::string>> ActiveWeldments(AppState& state) {
  std::vector<std::vector<std::string>> out;
  if (!state.assembly)
    return out;
  const std::vector<assembly::FlatInstance> leaves =
      FlattenActiveAssembly(state);
  for (const std::vector<size_t>& piece :
       attach::Weldments(*state.assembly, leaves, Resolver(state))) {
    std::vector<std::string> names;
    for (size_t i : piece)
      names.push_back(leaves[i].path);
    out.push_back(std::move(names));
  }
  return out;
}

std::string TouchingPairText(const attach::Touching::Pair& pr) {
  return "a " + std::to_string(pr.a.featureId) + " '" + pr.a.name +
         "' with b " + std::to_string(pr.b.featureId) + " '" + pr.b.name + "'" +
         (pr.contactMm2 > 0.0
              ? std::format(" (about {:.0f} mm2 in contact)", pr.contactMm2)
              : std::string(" (along a line)"));
}

TouchingPlan PlanJointWhereTouching(AppState& state, const Mate& asked,
                                    bool all) {
  TouchingPlan plan;
  if (!state.assembly) {
    plan.why = "the active document is not an assembly";
    return plan;
  }
  const std::vector<assembly::FlatInstance> leaves =
      FlattenActiveAssembly(state);
  const auto leafOf = [&](const Connector& c) {
    std::vector<uint64_t> path{c.occurrenceId};
    path.insert(path.end(), c.innerPath.begin(), c.innerPath.end());
    return attach::LeafOf(leaves, path);
  };
  const std::optional<size_t> la = leafOf(asked.a), lb = leafOf(asked.b);
  if (!la || !lb) {
    plan.why = std::string("side ") + (!la ? "a" : "b") +
               " names no part (a sub-assembly needs an inner_path down to "
               "a part)";
    return plan;
  }
  if (*la == *lb) {
    plan.why = "both sides are the same part";
    return plan;
  }
  const assembly::FlatInstance& A = leaves[*la];
  const assembly::FlatInstance& B = leaves[*lb];
  plan.aPath = A.path;
  plan.bPath = B.path;
  attach::Touching t = attach::TouchingFaces(A, B);
  // A face named on a side keeps the pairs on that face (followed, as the
  // check follows it, through later modifications).
  const auto onFace = [](const assembly::FlatInstance& leaf,
                         const ElementRef& given, const ElementRef& found) {
    if (given.featureId != found.featureId)
      return false;
    for (const Body& b : leaf.part->GetBodies())
      if (b.createdBy == given.featureId) {
        const auto want = assembly::FollowedFace(b.elementMap, given.name);
        const auto have = b.elementMap.Resolve(found.name);
        if (want && have && *want == *have)
          return true;
      }
    return false;
  };
  const size_t before = t.pairs.size();
  std::erase_if(t.pairs, [&](const attach::Touching::Pair& pr) {
    return (asked.a.anchor.face.IsSet() &&
            !onFace(A, asked.a.anchor.face, pr.a)) ||
           (asked.b.anchor.face.IsSet() &&
            !onFace(B, asked.b.anchor.face, pr.b));
  });
  plan.pairs = t.pairs.size();
  if (t.pairs.empty()) {
    if (before > 0)
      plan.why = "'" + A.path + "' and '" + B.path +
                 "' touch, but not on the face named; they touch on " +
                 std::to_string(before) +
                 " face pair(s) -- leave the face out to see them";
    else if (t.gapMm)
      plan.why = "'" + A.path + "' and '" + B.path + "' are " +
                 std::format("{:.3f}", *t.gapMm) +
                 " mm apart; a joint joins faces that touch (within " +
                 std::format("{:.2f}", attach::kJointTouchMm) +
                 " mm). Place the part on the other first";
    else
      plan.why = "'" + A.path + "' and '" + B.path +
                 "' have no named faces that touch";
    return plan;
  }
  if (all || t.pairs.size() == 1) {
    plan.chosen = t.pairs;
  } else if (t.pairs[0].contactMm2 > 0.0 &&
             t.pairs[0].contactMm2 >= 4.0 * t.pairs[1].contactMm2) {
    plan.chosen.push_back(t.pairs[0]); // most of the contact is on one pair
  } else {
    std::string list;
    for (size_t k = 0; k < t.pairs.size() && k < 6; k++)
      list += (k ? "; " : "") + TouchingPairText(t.pairs[k]);
    if (t.pairs.size() > 6)
      list += "; and " + std::to_string(t.pairs.size() - 6) + " more";
    plan.alike = true;
    plan.why = "'" + A.path + "' and '" + B.path + "' touch on " +
               std::to_string(t.pairs.size()) + " face pairs alike: " + list;
  }
  return plan;
}

std::string SamePlacementRefusal(const AppState& state, const Connector& a,
                                 const Connector& b) {
  if (a.occurrenceId != b.occurrenceId || !state.assembly)
    return {};
  const Occurrence* o = state.assembly->FindById(a.occurrenceId);
  const std::string name =
      o != nullptr ? o->name : std::to_string(a.occurrenceId);
  return "both sides lie in one placement, '" + name +
         "', which is placed whole here, so a mate between them can place "
         "nothing; author it in the lowest sub-assembly that holds both "
         "parts, in its own document (open it in its tab)";
}

std::vector<uint64_t> AddJointMates(AppState& state, std::vector<Mate> asked,
                                    std::string* why) {
  std::vector<uint64_t> ids;
  const auto fail = [&](std::string text) {
    if (why != nullptr)
      *why = std::move(text);
    return std::vector<uint64_t>{};
  };
  if (!state.assembly)
    return fail("the active document is not an assembly");
  if (asked.empty())
    return fail("nothing to add");
  // Everything checked, and every pose read, before the first is added: a
  // refused call changes nothing.
  for (Mate& m : asked) {
    if (!m.joint)
      return fail("a joint mate carries a joint");
    if (std::string w = SamePlacementRefusal(state, m.a, m.b); !w.empty())
      return fail(std::move(w));
    try {
      DocumentIO::CheckJointMate(m);
    } catch (const std::exception& e) {
      return fail(e.what());
    }
    if (m.type == MateType::Fastened &&
        !DeriveMateFromPlacement(state, m, assembly::MateDerive::Pose))
      return fail("a side's face does not resolve to a connector frame");
  }
  SnapshotAssembly(state);
  for (Mate& m : asked)
    ids.push_back(state.assembly->AddMate(std::move(m)));
  SolveActiveAssembly(state);
  return ids;
}

std::vector<uint64_t> AddJointsWhereTouching(AppState& state, const Mate& asked,
                                             const TouchingPlan& plan,
                                             std::string* why) {
  std::vector<Mate> mates;
  for (const attach::Touching::Pair& pr : plan.chosen) {
    Mate j = asked;
    j.a.anchor.face = pr.a;
    j.b.anchor.face = pr.b;
    mates.push_back(std::move(j));
  }
  return AddJointMates(state, std::move(mates), why);
}

void ArmJointFace(AppState& state, bool second) {
  const bool touching = state.jointTool.touching;
  state.slotPick = {
      kJointToolSlot,
      static_cast<int>(second ? PickSlot::JointFaceB : PickSlot::JointFaceA),
      SelectionKindBit(SelectionItem::Kind::Connector), /*multi=*/false,
      touching ? (second ? "Pick the part it is joined to"
                         : "Pick the first part of the joint")
               : (second ? "Pick the face it is joined to, on another part"
                         : "Pick a face of the joint, on the first part")};
}

void OpenJointTool(AppState& state) {
  // The last kind and mode stay chosen.
  const JointKind kind = state.jointTool.kind;
  const bool touching = state.jointTool.touching;
  state.jointTool = AppState::JointTool{};
  state.jointTool.kind = kind;
  state.jointTool.touching = touching;
  state.jointTool.open = true;
  ArmJointFace(state, /*second=*/false);
}

void CloseJointTool(AppState& state) {
  state.jointTool.open = false;
  if (state.slotPick.featureId == kJointToolSlot)
    state.slotPick = {};
}

void JointFacePicked(AppState& state, const SelectionItem& item) {
  AppState::JointTool& tool = state.jointTool;
  if (item.kind != SelectionItem::Kind::Connector || !item.element.IsSet()) {
    state.slotPick.miss = "that is not a named face — pick a face of a part";
    return;
  }
  const bool second =
      state.slotPick.slot == static_cast<int>(PickSlot::JointFaceB);
  Connector c;
  c.occurrenceId = item.id;
  c.innerPath = item.innerPath;
  // Where they touch, the click names the PART; the faces are found.
  if (!tool.touching)
    c.anchor.face = item.element;
  const Connector& other = second ? tool.a : tool.b;
  if ((second ? tool.haveA : tool.haveB) &&
      other.occurrenceId == c.occurrenceId && other.innerPath == c.innerPath) {
    state.slotPick.miss =
        tool.touching ? "that is the same part — pick the part it is joined to"
                      : "both faces are on the same part — pick a face on "
                        "the part it is joined to";
    return;
  }
  if ((second ? tool.haveA : tool.haveB))
    if (std::string why = SamePlacementRefusal(state, other, c); !why.empty()) {
      state.slotPick.miss = why;
      return;
    }
  (second ? tool.b : tool.a) = c;
  (second ? tool.haveB : tool.haveA) = true;
  state.slotPick = {};
  if (!second && !tool.haveB)
    ArmJointFace(state, /*second=*/true);
  Refresh(state);
}

bool AddJointFromTool(AppState& state, bool all) {
  AppState::JointTool& tool = state.jointTool;
  Refresh(state);
  if (!state.assembly || !(tool.haveA && tool.haveB))
    return false;
  if (tool.touching) {
    if (!tool.why.empty() && !(all && tool.alike))
      return false;
    const TouchingPlan plan =
        PlanJointWhereTouching(state, ToolJoint(state), all);
    if (plan.chosen.empty())
      return false;
    const size_t n =
        AddJointsWhereTouching(state, ToolJoint(state), plan, &tool.why).size();
    if (n == 0)
      return false;
    tool.added += static_cast<int>(n);
  } else {
    if (!tool.why.empty())
      return false;
    if (AddJointMates(state, {ToolJoint(state)}, &tool.why).empty())
      return false;
    tool.added++;
  }
  // Back to picking: a tab is welded along more than one face, and a frame
  // carries many tabs.
  const JointKind kind = tool.kind;
  const int added = tool.added;
  const bool touching = tool.touching;
  tool = AppState::JointTool{};
  tool.open = true;
  tool.kind = kind;
  tool.added = added;
  tool.touching = touching;
  ArmJointFace(state, /*second=*/false);
  return true;
}

void DrawJointToolWindow(AppState& state) {
  BeginToolWindowFrame(state, "Joint");
  AppState::JointTool& tool = state.jointTool;
  if (state.assembly == nullptr) {
    ImGui::TextWrapped("A joint holds two parts of an ASSEMBLY together. "
                       "Switch to an assembly tab.");
    if (ImGui::Button("Close###joint_done_notab"))
      CloseJointTool(state);
    ImGui::End();
    return;
  }

  ImGui::TextDisabled("Kind");
  for (JointKind k : {JointKind::Weld, JointKind::Braze, JointKind::Bond,
                      JointKind::Press, JointKind::Clamp, JointKind::Clip}) {
    if (k != JointKind::Weld && k != JointKind::Press)
      ImGui::SameLine();
    const bool active = tool.kind == k;
    ImGui::BeginDisabled(active);
    const std::string id = std::string(KindLabel(k)) + "###joint_kind_" +
                           DocumentIO::JointKindToString(k);
    if (ImGui::Button(id.c_str()))
      tool.kind = k;
    ImGui::EndDisabled();
  }

  // What a side is: a face picked on each part, or the two parts, joined
  // where they touch (docs/assemblies/README.md#joints-and-attachment).
  ImGui::TextDisabled("Join");
  for (const bool touching : {false, true}) {
    if (touching)
      ImGui::SameLine();
    ImGui::BeginDisabled(tool.touching == touching);
    if (ImGui::Button(touching ? "Where they touch###joint_mode_touch"
                               : "Picked faces###joint_mode_faces")) {
      tool.touching = touching;
      tool.haveA = tool.haveB = false;
      tool.a = tool.b = Connector{};
      tool.why.clear();
      tool.found.clear();
      tool.alike = false;
      tool.gapMm.reset();
      state.slotPick.miss.clear();
      ArmJointFace(state, /*second=*/false);
    }
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip(touching ? "Pick the two parts; the faces they touch "
                                   "on are found."
                                 : "Pick the face on each part the joint "
                                   "holds.");
  }

  const bool armedA =
      state.slotPick.featureId == kJointToolSlot &&
      state.slotPick.slot == static_cast<int>(PickSlot::JointFaceA);
  const bool armedB =
      state.slotPick.featureId == kJointToolSlot &&
      state.slotPick.slot == static_cast<int>(PickSlot::JointFaceB);
  const auto side = [&](bool second) {
    const bool have = second ? tool.haveB : tool.haveA;
    const bool armed = second ? armedB : armedA;
    const Connector& c = second ? tool.b : tool.a;
    const char* label = tool.touching ? (second ? "Part B" : "Part A")
                                      : (second ? "Face B" : "Face A");
    ImGui::TextDisabled("%s", label);
    ImGui::SameLine();
    const std::string id = std::string(have ? "Re-pick" : "Pick") +
                           (second ? "###joint_pick_b" : "###joint_pick_a");
    if (ImGui::Button(id.c_str()))
      ArmJointFace(state, second);
    ImGui::SameLine();
    if (armed)
      ImGui::TextDisabled(tool.touching ? "click the part…" : "click a face…");
    else if (have) {
      const Occurrence* o = state.assembly->FindById(c.occurrenceId);
      ImGui::Text("%s", o != nullptr ? o->name.c_str() : "?");
    } else
      ImGui::TextDisabled("nothing picked");
  };
  ImGui::Separator();
  side(false);
  side(true);

  ImGui::Separator();
  if (!(tool.haveA && tool.haveB)) {
    ImGui::TextDisabled(tool.touching
                            ? "Pick the two parts; the faces they touch on "
                              "are found."
                            : "Pick a face on each part; a joint holds faces "
                              "that touch.");
  } else if (tool.why.empty()) {
    if (tool.touching)
      ImGui::TextWrapped("joins %s", tool.found.c_str());
    else
      ImGui::Text("faces touch (%.3f mm)", tool.gapMm.value_or(0.0));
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

  ImGui::Separator();
  ImGui::BeginDisabled(!(tool.haveA && tool.haveB) || !tool.why.empty());
  if (ImGui::Button("Add###joint_add"))
    (void)AddJointFromTool(state);
  ImGui::EndDisabled();
  // Several pairs alike: each its own joint, or a face picked instead.
  if (tool.touching && tool.alike) {
    ImGui::SameLine();
    if (ImGui::Button("Join each pair###joint_add_all"))
      (void)AddJointFromTool(state, /*all=*/true);
  }
  ImGui::SameLine();
  if (ImGui::Button("Close###joint_done"))
    CloseJointTool(state);
  if (tool.added > 0) {
    ImGui::SameLine();
    ImGui::TextDisabled("%d added", tool.added);
  }
  ImGui::End();
}

} // namespace ui
