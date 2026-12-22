// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "ui/JointTool.h"

#include "cad/CADKernel.h"         // ArmOccSignalHandlers
#include "core/AssemblySolve.h"    // FollowedFace
#include "core/io/Serialization.h" // JointKindToString
#include "core/sketch/ExternalPrint.h"
#include "ui/AssemblyActions.h"
#include "ui/BackgroundJobs.h"
#include "ui/FeatureEditor.h"     // PickSlot, kJointToolSlot
#include "ui/PreviewFeature.h"    // BeginToolWindowFrame
#include "ui/SelectionPipeline.h" // SelectedOccurrenceIds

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

std::vector<attach::LeafRef> LeafRefsFor(const std::vector<Connector>& set) {
  std::vector<attach::LeafRef> refs;
  refs.reserve(set.size());
  for (const Connector& c : set) {
    attach::LeafRef r;
    r.occurrence = c.occurrenceId;
    r.innerPath = c.innerPath;
    refs.push_back(std::move(r));
  }
  return refs;
}

std::string OccurrenceLabel(AppState& state, const Connector& c) {
  if (!state.assembly)
    return "?";
  const Occurrence* o = state.assembly->FindById(c.occurrenceId);
  if (o == nullptr)
    return "?";
  if (c.innerPath.empty())
    return o->name;
  std::string out = o->name;
  const AssemblyDocument* sub = AssemblyDocById(state, o->partId);
  for (uint64_t id : c.innerPath) {
    if (sub == nullptr)
      break;
    const Occurrence* inner = sub->FindById(id);
    if (inner == nullptr)
      break;
    out += "/" + inner->name;
    sub = inner->refKind == OccurrenceRef::Assembly
              ? AssemblyDocById(state, inner->partId)
              : nullptr;
  }
  return out;
}

const Document* UnmirroredLeafPart(AppState& state, const Connector& c) {
  if (!state.assembly)
    return nullptr;
  const Occurrence* o = state.assembly->FindById(c.occurrenceId);
  if (o == nullptr)
    return nullptr;
  for (uint64_t id : c.innerPath) {
    if (o->refKind != OccurrenceRef::Assembly)
      return nullptr;
    const AssemblyDocument* sub = AssemblyDocById(state, o->partId);
    if (sub == nullptr)
      return nullptr;
    o = sub->FindById(id);
    if (o == nullptr)
      return nullptr;
  }
  if (o->refKind != OccurrenceRef::Part)
    return nullptr;
  return PartResolverFor(state)(o->partId, o->configurationId);
}

std::optional<sketch::ElementPrint>
PrintForFace(AppState& state, const Connector& c, const ElementRef& ref) {
  const Document* modelPart = UnmirroredLeafPart(state, c);
  if (modelPart == nullptr ||
      !sketch::IsFileOwn(
          [modelPart](uint64_t id) { return modelPart->FindFeatureById(id); },
          ref.name))
    return std::nullopt;
  for (const Body& b : modelPart->GetBodies()) {
    if (b.createdBy != ref.featureId)
      continue;
    if (const auto idx = b.elementMap.Resolve(ref.name))
      return sketch::PrintAt(b, true, *idx, ref.name);
  }
  return std::nullopt;
}

bool SameConnectorTarget(const Connector& l, const Connector& r) {
  return l.occurrenceId == r.occurrenceId && l.innerPath == r.innerPath;
}

void SyncSingleFromSets(AppState::JointTool& tool) {
  tool.haveA = !tool.setA.empty();
  tool.a = tool.haveA ? tool.setA.front() : Connector{};
  tool.haveB = !tool.setB.empty();
  tool.b = tool.haveB ? tool.setB.front() : Connector{};
}

// The picked faces' gap, and why Add is refused when it is; where they
// touch, the plan (pairs to join, apart, alike, same-placement refusals).
void Refresh(AppState& state) {
  AppState::JointTool& tool = state.jointTool;
  tool.gapMm.reset();
  tool.why.clear();
  tool.found.clear();
  tool.alike = false;
  tool.setPlan.reset();
  if (!state.assembly)
    return;
  if (tool.touching) {
    std::vector<Connector> effA = tool.setA;
    if (effA.empty() && tool.haveA)
      effA.push_back(tool.a);
    std::vector<Connector> effB = tool.setB;
    if (effB.empty() && tool.haveB)
      effB.push_back(tool.b);
    if (effA.empty() || (effA.size() == 1 && effB.empty()))
      return;
    const std::vector<assembly::FlatInstance> leaves =
        FlattenActiveAssembly(state);
    const std::vector<attach::LeafRef> refsA = LeafRefsFor(effA);
    const std::vector<attach::LeafRef> refsB = LeafRefsFor(effB);
    auto setPlan = std::make_shared<JointToolSetPlan>();
    try {
      setPlan->plan =
          attach::PlanJoinSets(*state.assembly, leaves, refsA, refsB,
                               /*all=*/false, tool.perBody, TheCache());
    } catch (const std::exception& e) {
      tool.why = e.what();
      return;
    }
    const bool singlePair =
        effA.size() == 1 && effB.size() == 1 && !tool.perBody &&
        state.assembly->FindById(effA.front().occurrenceId) != nullptr &&
        state.assembly->FindById(effB.front().occurrenceId) != nullptr &&
        (state.assembly->FindById(effA.front().occurrenceId)->refKind ==
             OccurrenceRef::Part ||
         !effA.front().innerPath.empty()) &&
        (state.assembly->FindById(effB.front().occurrenceId)->refKind ==
             OccurrenceRef::Part ||
         !effB.front().innerPath.empty());
    if (singlePair) {
      // Preserve single-pair messages and PlanJointWhereTouching behavior.
      const TouchingPlan single =
          PlanJointWhereTouching(state, ToolJoint(state), /*all=*/false);
      tool.why = single.why;
      tool.alike = single.alike;
      if (!single.chosen.empty()) {
        tool.gapMm = single.chosen.front().gapMm;
        tool.found = TouchingPairText(single.chosen.front());
      }
      tool.setPlan = std::move(setPlan);
      return;
    }
    setPlan->refusal =
        SamePlacementSetRefusal(state, setPlan->plan.samePlacement);
    tool.alike = !setPlan->plan.alike.empty();
    if (!setPlan->refusal.empty()) {
      tool.why = setPlan->refusal;
    } else if (setPlan->plan.mates.empty() && !setPlan->plan.alike.empty()) {
      const auto& al = setPlan->plan.alike.front();
      tool.why = "'" + al.pathA + "' and '" + al.pathB + "' touch on " +
                 std::to_string(al.pairs.size()) + " face pairs alike";
    } else if (setPlan->plan.mates.empty() && !setPlan->plan.apart.empty()) {
      const auto& ap = setPlan->plan.apart.front();
      if (ap.nearestPath && ap.gapMm)
        tool.why = "'" + ap.path + "' and '" + *ap.nearestPath + "' are " +
                   std::format("{:.3f}", *ap.gapMm) +
                   " mm apart; a joint joins faces that touch";
      else
        tool.why = "no touching faces found";
    }
    tool.setPlan = std::move(setPlan);
    return;
  }
  if (!(tool.haveA && tool.haveB))
    return;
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
  return PrepareAttachment(state, *state.assembly, FlattenActiveAssembly(state),
                           ground, only);
}

AttachmentRun
PrepareAttachment(AppState& state, const AssemblyDocument& top,
                  const std::vector<assembly::FlatInstance>& leaves,
                  const std::vector<attach::LeafRef>& ground,
                  const std::vector<attach::LeafRef>& only,
                  const assembly::AssemblyResolver& asms) {
  AttachmentRun run;
  run.version = top.Version();
  run.input = attach::Prepare(top, leaves, asms ? asms : Resolver(state),
                              ground, only, TheCache(), /*copies=*/true);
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
  attach::Touching t = attach::TouchingFaces(A, B, TheCache().get());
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
    if (before == 0)
      plan.crossings = std::move(t.crossings);
    if (before > 0)
      plan.why = "'" + A.path + "' and '" + B.path +
                 "' touch, but not on the face named; they touch on " +
                 std::to_string(before) +
                 " face pair(s) -- leave the face out to see them";
    else if (!plan.crossings.empty())
      plan.why = "'" + A.path + "' and '" + B.path +
                 "' run into each other: their faces cross and none lies on "
                 "another, so there is no pair to join. Place the part on the "
                 "other, or name the face on each side to join them as they "
                 "stand";
    else if (t.gapMm && *t.gapMm <= attach::kJointTouchMm)
      plan.why = "'" + A.path + "' and '" + B.path + "' touch, but " +
                 (t.unnamed ? "on a face without a name, which cannot carry a "
                              "joint"
                            : "no two of their faces face each other there");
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
        !DeriveMateFromPlacement(state, m, assembly::MateDerive::Pose)) {
      // Which side, which face, and why: the resolver's own reason.
      for (const Connector* c : {&m.a, &m.b}) {
        std::string reason;
        if (assembly::ConnectorLocalFrame(
                *c, *state.assembly, PartResolverFor(state), &reason,
                AssemblyResolverFor(state), /*followModified=*/false,
                /*prints=*/nullptr, /*jointFrame=*/true))
          continue;
        const Occurrence* o = state.assembly->FindById(c->occurrenceId);
        return fail(std::string("side ") + (c == &m.a ? "a" : "b") +
                    "'s face '" + c->anchor.face.name + "' on '" +
                    (o != nullptr ? o->name : std::to_string(c->occurrenceId)) +
                    "' does not resolve to a connector frame: " + reason);
      }
      return fail("the two sides' frames give no pose to hold");
    }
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

FaceAtPointResult FaceAtPoint(AppState& state, const Connector& connector,
                              const glm::dvec3& atMm,
                              const std::optional<glm::dvec3>& toward) {
  FaceAtPointResult out;
  if (!state.assembly) {
    out.why = "the active document is not an assembly";
    return out;
  }
  if (!std::isfinite(atMm.x) || !std::isfinite(atMm.y) ||
      !std::isfinite(atMm.z)) {
    out.why = "at_mm must hold finite numbers";
    return out;
  }
  if (toward && (!std::isfinite(toward->x) || !std::isfinite(toward->y) ||
                 !std::isfinite(toward->z) || glm::length(*toward) < 1e-9)) {
    out.why = "toward must be a non-zero [dx, dy, dz] direction";
    return out;
  }
  const std::vector<assembly::FlatInstance> leaves =
      FlattenActiveAssembly(state);
  std::vector<uint64_t> path{connector.occurrenceId};
  path.insert(path.end(), connector.innerPath.begin(),
              connector.innerPath.end());
  const std::optional<size_t> li = attach::LeafOf(leaves, path);
  if (!li) {
    const Occurrence* o = state.assembly->FindById(connector.occurrenceId);
    out.why = (o != nullptr ? "'" + o->name + "'" : "occurrence") +
              " names no part (a sub-assembly needs an inner_path down to a "
              "part)";
    return out;
  }
  const assembly::FlatInstance& leaf = leaves[*li];
  const attach::PointFaceResult pts = attach::NamedFacesAtPoint(leaf, atMm);
  if (pts.candidates.empty()) {
    if (pts.nearestFace) {
      out.why = "'" + leaf.path + "': no named face within " +
                std::format("{:.2f}", attach::kJointTouchMm) + " mm of [" +
                std::format("{:.3f}, {:.3f}, {:.3f}", atMm.x, atMm.y, atMm.z) +
                "]; nearest is '" + pts.nearestFace->name + "' (feature_id " +
                std::to_string(pts.nearestFace->featureId) + ") at " +
                std::format("{:.3f} mm", *pts.nearestMm);
    } else {
      out.why = pts.why;
    }
    return out;
  }
  for (const attach::PointFaceCandidate& c : pts.candidates) {
    FaceAtPointResult::Candidate fc;
    fc.face = c.face;
    fc.print = PrintForFace(state, connector, c.face);
    fc.normal = c.normal;
    fc.distanceMm = c.distanceMm;
    out.candidates.push_back(std::move(fc));
  }
  if (out.candidates.size() == 1) {
    out.face = out.candidates[0].face;
    out.print = out.candidates[0].print;
    out.normal = out.candidates[0].normal;
    return out;
  }
  std::string names;
  for (size_t k = 0; k < out.candidates.size(); k++) {
    names += (k ? ", " : "") +
             std::to_string(out.candidates[k].face.featureId) + " '" +
             out.candidates[k].face.name + "'";
  }
  if (toward) {
    const glm::dvec3 dir = glm::normalize(*toward);
    size_t bestIdx = 0;
    double bestDot = -2.0;
    double secondDot = -2.0;
    for (size_t k = 0; k < out.candidates.size(); k++) {
      const double d = glm::dot(out.candidates[k].normal, dir);
      if (d > bestDot) {
        secondDot = bestDot;
        bestDot = d;
        bestIdx = k;
      } else if (d > secondDot) {
        secondDot = d;
      }
    }
    if (bestDot > 1e-3 && bestDot - secondDot > 1e-3) {
      out.face = out.candidates[bestIdx].face;
      out.print = out.candidates[bestIdx].print;
      out.normal = out.candidates[bestIdx].normal;
      return out;
    }
    out.why = "'" + leaf.path + "': point touches " +
              std::to_string(out.candidates.size()) + " named faces (" + names +
              ") and `toward` does not pick one cleanly";
    return out;
  }
  out.why = "'" + leaf.path + "': point touches " +
            std::to_string(out.candidates.size()) + " named faces (" + names +
            "); pass `toward: [dx, dy, dz]` or name `face`";
  return out;
}

void ResolveJointPointConnectors(AppState& state, Mate& mate,
                                 const std::optional<glm::dvec3>& atA,
                                 const std::optional<glm::dvec3>& towardA,
                                 const std::optional<glm::dvec3>& atB,
                                 const std::optional<glm::dvec3>& towardB,
                                 const char* caller) {
  if (!atA && !atB)
    return;
  std::optional<FaceAtPointResult> resA, resB;
  if (atA) {
    resA = FaceAtPoint(state, mate.a, *atA, towardA);
    if (resA->candidates.empty())
      throw std::runtime_error(std::string(caller) + ": side a: " + resA->why);
    if (resA->face.IsSet()) {
      mate.a.anchor.face = resA->face;
      mate.a.anchor.facePrint = resA->print;
    }
  }
  if (atB) {
    resB = FaceAtPoint(state, mate.b, *atB, towardB);
    if (resB->candidates.empty())
      throw std::runtime_error(std::string(caller) + ": side b: " + resB->why);
    if (resB->face.IsSet()) {
      mate.b.anchor.face = resB->face;
      mate.b.anchor.facePrint = resB->print;
    }
  }
  if ((!atA || mate.a.anchor.face.IsSet()) &&
      (!atB || mate.b.anchor.face.IsSet()))
    return;

  const std::vector<assembly::FlatInstance> leaves =
      FlattenActiveAssembly(state);
  const auto leafFor =
      [&](const Connector& c) -> const assembly::FlatInstance* {
    std::vector<uint64_t> p{c.occurrenceId};
    p.insert(p.end(), c.innerPath.begin(), c.innerPath.end());
    const auto li = attach::LeafOf(leaves, p);
    return li ? &leaves[*li] : nullptr;
  };
  const auto pickFacing = [&](const FaceAtPointResult& res,
                              const glm::dvec3& wantDir,
                              const char* sideName) -> size_t {
    size_t bestIdx = 0;
    double bestDot = -2.0;
    double secondDot = -2.0;
    for (size_t k = 0; k < res.candidates.size(); k++) {
      const double d = glm::dot(res.candidates[k].normal, wantDir);
      if (d > bestDot) {
        secondDot = bestDot;
        bestDot = d;
        bestIdx = k;
      } else if (d > secondDot) {
        secondDot = d;
      }
    }
    if (bestDot > 0.1 && bestDot - secondDot > 1e-3)
      return bestIdx;
    throw std::runtime_error(std::string(caller) + ": side " + sideName + ": " +
                             res.why);
  };

  if (atA && !mate.a.anchor.face.IsSet() && mate.b.anchor.face.IsSet()) {
    if (towardA)
      throw std::runtime_error(std::string(caller) + ": side a: " + resA->why);
    const assembly::FlatInstance* leafB = leafFor(mate.b);
    const std::optional<glm::dvec3> nB =
        leafB ? attach::FaceNormalNear(*leafB, mate.b.anchor.face, *atA)
              : std::nullopt;
    if (!nB)
      throw std::runtime_error(std::string(caller) + ": side a: " + resA->why);
    const size_t idx = pickFacing(*resA, -*nB, "a");
    mate.a.anchor.face = resA->candidates[idx].face;
    mate.a.anchor.facePrint = resA->candidates[idx].print;
    return;
  }
  if (atB && !mate.b.anchor.face.IsSet() && mate.a.anchor.face.IsSet()) {
    if (towardB)
      throw std::runtime_error(std::string(caller) + ": side b: " + resB->why);
    const assembly::FlatInstance* leafA = leafFor(mate.a);
    const std::optional<glm::dvec3> nA =
        leafA ? attach::FaceNormalNear(*leafA, mate.a.anchor.face, *atB)
              : std::nullopt;
    if (!nA)
      throw std::runtime_error(std::string(caller) + ": side b: " + resB->why);
    const size_t idx = pickFacing(*resB, -*nA, "b");
    mate.b.anchor.face = resB->candidates[idx].face;
    mate.b.anchor.facePrint = resB->candidates[idx].print;
    return;
  }
  if (atA && atB && !mate.a.anchor.face.IsSet() &&
      !mate.b.anchor.face.IsSet()) {
    if (towardA)
      throw std::runtime_error(std::string(caller) + ": side a: " + resA->why);
    if (towardB)
      throw std::runtime_error(std::string(caller) + ": side b: " + resB->why);
    std::vector<std::pair<size_t, size_t>> opposing;
    for (size_t ia = 0; ia < resA->candidates.size(); ia++)
      for (size_t ib = 0; ib < resB->candidates.size(); ib++)
        if (glm::dot(resA->candidates[ia].normal,
                     resB->candidates[ib].normal) <= -0.9)
          opposing.emplace_back(ia, ib);
    if (opposing.size() == 1) {
      mate.a.anchor.face = resA->candidates[opposing[0].first].face;
      mate.a.anchor.facePrint = resA->candidates[opposing[0].first].print;
      mate.b.anchor.face = resB->candidates[opposing[0].second].face;
      mate.b.anchor.facePrint = resB->candidates[opposing[0].second].print;
      return;
    }
    throw std::runtime_error(std::string(caller) + ": side a: " + resA->why);
  }
  // One side has `at_mm` (ambiguous) and the other side omitted both `face`
  // and `at_mm` ("where they touch"): pick the one candidate touching the
  // other leaf if unique.
  const bool aMissing = atA && !mate.a.anchor.face.IsSet();
  const FaceAtPointResult& res = aMissing ? *resA : *resB;
  const char* sideLabel = aMissing ? "a" : "b";
  if ((aMissing && towardA) || (!aMissing && towardB))
    throw std::runtime_error(std::string(caller) + ": side " + sideLabel +
                             ": " + res.why);
  const assembly::FlatInstance* leafA = leafFor(mate.a);
  const assembly::FlatInstance* leafB = leafFor(mate.b);
  if (leafA && leafB) {
    const attach::Touching t =
        attach::TouchingFaces(*leafA, *leafB, TheCache().get());
    std::vector<size_t> hits;
    for (size_t k = 0; k < res.candidates.size(); k++) {
      const ElementRef& cf = res.candidates[k].face;
      for (const attach::Touching::Pair& pr : t.pairs) {
        const ElementRef& other = aMissing ? pr.a : pr.b;
        if (other.featureId == cf.featureId && other.name == cf.name) {
          hits.push_back(k);
          break;
        }
      }
    }
    if (hits.size() == 1) {
      Connector& dst = aMissing ? mate.a : mate.b;
      dst.anchor.face = res.candidates[hits[0]].face;
      dst.anchor.facePrint = res.candidates[hits[0]].print;
      return;
    }
  }
  throw std::runtime_error(std::string(caller) + ": side " + sideLabel + ": " +
                           res.why);
}

std::string
SamePlacementSetRefusal(const AppState& state,
                        const std::vector<attach::JoinPlanSamePlacement>& same,
                        const std::map<uint64_t, std::string>* asmNames) {
  if (same.empty())
    return {};
  std::vector<std::string> docs;
  const auto docName = [&](const attach::JoinPlanSamePlacement& sp) {
    if (asmNames != nullptr) {
      if (const auto it = asmNames->find(sp.documentId); it != asmNames->end())
        return it->second;
    }
    for (const PartSlot& slot : state.parts)
      if (slot.id == sp.documentId && !slot.name.empty())
        return slot.name;
    return !sp.placementName.empty() ? sp.placementName
                                     : std::to_string(sp.documentId);
  };
  for (const auto& sp : same) {
    const std::string nm = docName(sp);
    if (std::find(docs.begin(), docs.end(), nm) == docs.end())
      docs.push_back(nm);
  }
  std::string docList;
  for (size_t k = 0; k < docs.size(); k++)
    docList += (k ? ", " : "") + std::string("'") + docs[k] + "'";
  const auto& ex = same.front();
  return std::to_string(same.size()) + " pair" + (same.size() == 1 ? "" : "s") +
         " (e.g. '" + ex.pathA + "' and '" + ex.pathB +
         "') lie in one top-level placement, so a mate between them cannot "
         "place anything here; author them in the sub-assembly document " +
         docList + " (open it in its tab)";
}

JoinSetsRun PrepareActiveJoinSets(AppState& state,
                                  const std::vector<attach::LeafRef>& a,
                                  const std::vector<attach::LeafRef>& b,
                                  bool all, bool perBody) {
  if (!state.assembly)
    throw std::runtime_error("the active document is not an assembly");
  JoinSetsRun run;
  run.input = attach::PrepareJoin(*state.assembly, FlattenActiveAssembly(state),
                                  a, b, all, perBody, TheCache(),
                                  /*copies=*/true);
  for (const PartSlot& slot : state.parts)
    if (slot.kind == DocKind::Assembly)
      run.asmNames[slot.id] = slot.name;
  run.stamp = ProjectStamp(state);
  return run;
}

uint64_t StartJoinSetsJob(AppState& state, JoinSetsRun run, JoinSetsDone done) {
  struct Out {
    std::optional<attach::JoinPlan> plan;
    std::string error;
  };
  auto out = std::make_shared<Out>();
  auto bg = std::make_unique<BackgroundJob>();
  bg->kind = "join";
  bg->label = "Finding touching faces";
  bg->cancellable = true;
  bg->fraction.store(0.0);
  BackgroundJob* raw = bg.get();
  // Holds the job briefly when LOBOLE_TEST_ATTACHMENT_MS is set (tests only),
  // so a smoke can observe and cancel a waiting `join` job off the frame.
  int holdMs = 0;
  if (const char* ms = std::getenv("LOBOLE_TEST_ATTACHMENT_MS"))
    holdMs = std::max(0, std::atoi(ms));
  bg->thread = std::thread([out, raw, holdMs, input = run.input]() mutable {
    ArmOccSignalHandlers();
    for (int waited = 0; waited < holdMs && !raw->cancel.load(); waited += 10)
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    try {
      out->plan = attach::RunJoin(*input, &raw->cancel, &raw->fraction);
    } catch (const attach::Cancelled&) {
      out->error = "cancelled";
    } catch (const Standard_Failure& e) {
      out->error =
          std::string("joining sets failed: ") +
          (e.GetMessageString() ? e.GetMessageString() : "OpenCASCADE failure");
    } catch (const std::exception& e) {
      out->error = e.what();
    }
    input.reset();
    raw->done.store(true);
  });
  bg->finish = [out, asmNames = std::move(run.asmNames), stamp = run.stamp,
                done = std::move(done)](AppState& s) {
    // The plan's leaves are places in the flattening it was planned on:
    // landed on anything else they name the wrong parts, or another
    // assembly's.
    if (out->plan && ProjectStamp(s) != stamp) {
      out->plan.reset();
      out->error = kJoinSetsOvertaken;
    }
    if (done)
      done(s, out->plan ? &*out->plan : nullptr, asmNames, out->error);
    return true;
  };
  return StartBackgroundJob(state, std::move(bg)).id;
}

std::vector<uint64_t> AddJointsFromPlan(AppState& state,
                                        const Mate& templateMate,
                                        const attach::JoinPlan& plan,
                                        bool includeAlike, std::string* why) {
  std::vector<Mate> mates;
  const std::vector<assembly::FlatInstance> leaves =
      FlattenActiveAssembly(state);
  const auto idPathFor = [&](size_t idx, const std::vector<uint64_t>& fallback,
                             Connector& dst) {
    if (!fallback.empty()) {
      dst.occurrenceId = fallback.front();
      dst.innerPath.assign(fallback.begin() + 1, fallback.end());
      return;
    }
    if (idx < leaves.size()) {
      dst.occurrenceId = leaves[idx].rootOccurrenceId;
      dst.innerPath = leaves[idx].innerIds;
    }
  };
  for (const attach::JoinPlanMate& jm : plan.mates) {
    Mate j = templateMate;
    idPathFor(jm.leafA, jm.idPathA, j.a);
    idPathFor(jm.leafB, jm.idPathB, j.b);
    j.a.anchor.face = jm.pair.a;
    j.b.anchor.face = jm.pair.b;
    mates.push_back(std::move(j));
  }
  if (includeAlike) {
    for (const attach::JoinPlanAlike& al : plan.alike) {
      for (const attach::Touching::Pair& pr : al.pairs) {
        Mate j = templateMate;
        idPathFor(al.leafA, {}, j.a);
        idPathFor(al.leafB, {}, j.b);
        j.a.anchor.face = pr.a;
        j.b.anchor.face = pr.b;
        mates.push_back(std::move(j));
      }
    }
  }
  if (mates.empty())
    return {};
  return AddJointMates(state, std::move(mates), why);
}

void ArmJointFace(AppState& state, bool second) {
  const bool touching = state.jointTool.touching;
  state.jointTool.addingToSet = false;
  state.slotPick = {
      kJointToolSlot,
      static_cast<int>(second ? PickSlot::JointFaceB : PickSlot::JointFaceA),
      SelectionKindBit(SelectionItem::Kind::Connector), /*multi=*/false,
      touching
          ? (second ? "Pick part(s) for side B" : "Pick part(s) for side A")
          : (second ? "Pick the face it is joined to, on another part"
                    : "Pick a face of the joint, on the first part")};
}

void ArmJointSetAdd(AppState& state, bool second) {
  state.jointTool.addingToSet = true;
  state.slotPick = {
      kJointToolSlot,
      static_cast<int>(second ? PickSlot::JointFaceB : PickSlot::JointFaceA),
      SelectionKindBit(SelectionItem::Kind::Connector), /*multi=*/true,
      second ? "Click parts to add/remove on side B (click Done or Add when "
               "ready)"
             : "Click parts to add/remove on side A (click Done or pick side "
               "B)"};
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
  state.jointTool.addingToSet = false;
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
  if (tool.touching) {
    const bool ctrl =
        ImGui::GetCurrentContext() != nullptr && ImGui::GetIO().KeyCtrl;
    const bool multiMode = tool.addingToSet || ctrl;
    std::vector<Connector>& target = second ? tool.setB : tool.setA;
    if (multiMode) {
      const auto it =
          std::find_if(target.begin(), target.end(), [&](const Connector& x) {
            return SameConnectorTarget(x, c);
          });
      if (it != target.end())
        target.erase(it);
      else
        target.push_back(c);
      SyncSingleFromSets(tool);
      state.slotPick.miss.clear();
      Refresh(state);
      return;
    }
    const std::vector<Connector>& otherSet = second ? tool.setA : tool.setB;
    if (otherSet.size() == 1 && SameConnectorTarget(otherSet.front(), c)) {
      state.slotPick.miss =
          "that is the same part — pick the part it is joined to";
      return;
    }
    if (otherSet.size() == 1) {
      if (std::string why = SamePlacementRefusal(state, otherSet.front(), c);
          !why.empty()) {
        state.slotPick.miss = why;
        return;
      }
    }
    target = {c};
    SyncSingleFromSets(tool);
    state.slotPick = {};
    if (!second && tool.setB.empty())
      ArmJointFace(state, /*second=*/true);
    Refresh(state);
    return;
  }

  c.anchor.face = item.element;
  const Connector& other = second ? tool.a : tool.b;
  if ((second ? tool.haveA : tool.haveB) &&
      other.occurrenceId == c.occurrenceId && other.innerPath == c.innerPath) {
    state.slotPick.miss = "both faces are on the same part — pick a face on "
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
  if (!state.assembly)
    return false;
  if (tool.touching) {
    std::vector<Connector> effA = tool.setA;
    if (effA.empty() && tool.haveA)
      effA.push_back(tool.a);
    std::vector<Connector> effB = tool.setB;
    if (effB.empty() && tool.haveB)
      effB.push_back(tool.b);
    if (effA.empty() || (effA.size() == 1 && effB.empty()))
      return false;
    const std::vector<assembly::FlatInstance> leaves =
        FlattenActiveAssembly(state);
    const attach::JoinPlan plan =
        attach::PlanJoinSets(*state.assembly, leaves, LeafRefsFor(effA),
                             LeafRefsFor(effB), all, tool.perBody, TheCache());
    if (const std::string sameWhy =
            SamePlacementSetRefusal(state, plan.samePlacement);
        !sameWhy.empty()) {
      tool.why = sameWhy;
      return false;
    }
    if (plan.mates.empty())
      return false;
    const size_t n =
        AddJointsFromPlan(state, ToolJoint(state), plan, all, &tool.why).size();
    if (n == 0)
      return false;
    tool.added += static_cast<int>(n);
  } else {
    if (!(tool.haveA && tool.haveB) || !tool.why.empty())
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
  const bool perBody = tool.perBody;
  tool = AppState::JointTool{};
  tool.open = true;
  tool.kind = kind;
  tool.added = added;
  tool.touching = touching;
  tool.perBody = perBody;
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

  // What a side is: a face picked on each part, or the parts, joined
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
      tool.setA.clear();
      tool.setB.clear();
      tool.setPlan.reset();
      tool.why.clear();
      tool.found.clear();
      tool.alike = false;
      tool.gapMm.reset();
      state.slotPick.miss.clear();
      ArmJointFace(state, /*second=*/false);
    }
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip(touching ? "Pick parts on each side; the faces they "
                                   "touch on are found."
                                 : "Pick the face on each part the joint "
                                   "holds.");
  }

  const bool armedA =
      state.slotPick.featureId == kJointToolSlot &&
      state.slotPick.slot == static_cast<int>(PickSlot::JointFaceA);
  const bool armedB =
      state.slotPick.featureId == kJointToolSlot &&
      state.slotPick.slot == static_cast<int>(PickSlot::JointFaceB);
  const std::vector<uint64_t> selectedOccs = SelectedOccurrenceIds(state);
  bool changed = false;

  const auto drawSide = [&](bool second) {
    const bool armed = second ? armedB : armedA;
    std::vector<Connector>& set = second ? tool.setB : tool.setA;
    const bool have = second ? tool.haveB : tool.haveA;
    const bool hasPick = tool.touching ? !set.empty() : have;
    const char* label = tool.touching ? (second ? "Side B" : "Side A")
                                      : (second ? "Face B" : "Face A");
    ImGui::TextDisabled("%s", label);
    ImGui::SameLine();
    const std::string pickId = std::string(hasPick ? "Re-pick" : "Pick") +
                               (second ? "###joint_pick_b" : "###joint_pick_a");
    if (ImGui::Button(pickId.c_str()))
      ArmJointFace(state, second);
    if (!tool.touching) {
      const Connector& c = second ? tool.b : tool.a;
      ImGui::SameLine();
      if (armed)
        ImGui::TextDisabled("click a face…");
      else if (have) {
        const Occurrence* o = state.assembly->FindById(c.occurrenceId);
        ImGui::Text("%s", o != nullptr ? o->name.c_str() : "?");
      } else
        ImGui::TextDisabled("nothing picked");
      return;
    }
    ImGui::SameLine();
    if (ImGui::Button(second ? "+ Add###joint_add_b" : "+ Add###joint_add_a"))
      ArmJointSetAdd(state, second);
    ImGui::BeginDisabled(selectedOccs.empty());
    if (ImGui::Button(second ? "Use selection###joint_use_sel_b"
                             : "Use selection###joint_use_sel_a")) {
      set.clear();
      for (uint64_t occId : selectedOccs) {
        Connector c;
        c.occurrenceId = occId;
        set.push_back(std::move(c));
      }
      SyncSingleFromSets(tool);
      state.slotPick = {};
      tool.addingToSet = false;
      changed = true;
    }
    ImGui::EndDisabled();
    if (!set.empty()) {
      ImGui::SameLine();
      if (ImGui::Button(second ? "Clear###joint_clear_b"
                               : "Clear###joint_clear_a")) {
        set.clear();
        SyncSingleFromSets(tool);
        changed = true;
      }
    }
    if (armed)
      ImGui::TextDisabled(tool.addingToSet ? "click parts to add/remove…"
                                           : "click a part (Ctrl+click adds)…");
    if (set.empty()) {
      ImGui::TextDisabled(second ? "  empty (joins within Side A)"
                                 : "  nothing picked");
    } else {
      for (size_t k = 0; k < set.size(); k++) {
        ImGui::PushID(static_cast<int>(k) + (second ? 1000 : 0));
        if (ImGui::SmallButton("x")) {
          set.erase(set.begin() + static_cast<long>(k));
          SyncSingleFromSets(tool);
          changed = true;
          ImGui::PopID();
          break;
        }
        ImGui::SameLine();
        ImGui::TextUnformatted(OccurrenceLabel(state, set[k]).c_str());
        ImGui::PopID();
      }
    }
  };

  ImGui::Separator();
  drawSide(false);
  drawSide(true);
  if (tool.touching) {
    if (ImGui::Checkbox("Per body###joint_per_body", &tool.perBody))
      changed = true;
    if (changed)
      Refresh(state);
  }

  ImGui::Separator();
  bool canAdd = false;
  if (!tool.touching) {
    if (!(tool.haveA && tool.haveB)) {
      ImGui::TextDisabled("Pick a face on each part; a joint holds faces "
                          "that touch.");
    } else if (tool.why.empty()) {
      ImGui::Text("faces touch (%.3f mm)", tool.gapMm.value_or(0.0));
      canAdd = true;
    } else {
      ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.75f, 0.25f, 1.0f));
      ImGui::TextWrapped("%s", tool.why.c_str());
      ImGui::PopStyleColor();
    }
  } else {
    const size_t nA =
        tool.setA.size() + (tool.setA.empty() && tool.haveA ? 1 : 0);
    const size_t nB =
        tool.setB.size() + (tool.setB.empty() && tool.haveB ? 1 : 0);
    if (nA == 0 || (nA == 1 && nB == 0)) {
      ImGui::PushStyleColor(ImGuiCol_Text,
                            ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
      ImGui::TextWrapped("Pick parts on each side (or multiple on Side A); "
                         "the faces they touch on are found.");
      ImGui::PopStyleColor();
    } else if (!tool.setPlan) {
      if (!tool.why.empty()) {
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.75f, 0.25f, 1.0f));
        ImGui::TextWrapped("%s", tool.why.c_str());
        ImGui::PopStyleColor();
      }
    } else if (!tool.found.empty() && tool.why.empty() && nA == 1 && nB == 1 &&
               !tool.perBody) {
      ImGui::TextWrapped("joins %s", tool.found.c_str());
      canAdd = true;
    } else {
      const attach::JoinPlan& plan = tool.setPlan->plan;
      if (!tool.setPlan->refusal.empty()) {
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.75f, 0.25f, 1.0f));
        ImGui::TextWrapped("%s", tool.setPlan->refusal.c_str());
        ImGui::PopStyleColor();
      } else if (!tool.why.empty() && plan.mates.empty()) {
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.75f, 0.25f, 1.0f));
        ImGui::TextWrapped("%s", tool.why.c_str());
        ImGui::PopStyleColor();
      }
      ImGui::Text("%zu pair%s to join", plan.mates.size(),
                  plan.mates.size() == 1 ? "" : "s");
      for (size_t k = 0; k < plan.mates.size() && k < 8; k++) {
        const auto& pm = plan.mates[k];
        ImGui::TextDisabled("  %s <-> %s (%.3f mm)", pm.pathA.c_str(),
                            pm.pathB.c_str(), pm.pair.gapMm);
      }
      if (plan.mates.size() > 8)
        ImGui::TextDisabled("  ... and %zu more", plan.mates.size() - 8);
      if (!plan.apart.empty()) {
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.75f, 0.25f, 1.0f));
        ImGui::Text("%zu apart", plan.apart.size());
        ImGui::PopStyleColor();
        for (size_t k = 0; k < plan.apart.size() && k < 8; k++) {
          const auto& ap = plan.apart[k];
          std::string label = ap.path;
          if (ap.body)
            label += " (" + *ap.body + ")";
          if (ap.nearestPath && ap.gapMm)
            ImGui::TextDisabled("  %s: %.3f mm from %s", label.c_str(),
                                *ap.gapMm, ap.nearestPath->c_str());
          else
            ImGui::TextDisabled("  %s: no neighbour", label.c_str());
        }
        if (plan.apart.size() > 8)
          ImGui::TextDisabled("  ... and %zu more", plan.apart.size() - 8);
      }
      if (!plan.alike.empty()) {
        ImGui::TextDisabled("%zu pair%s alike (unjoined unless Join each)",
                            plan.alike.size(),
                            plan.alike.size() == 1 ? "" : "s");
      }
      canAdd = !plan.mates.empty() && tool.setPlan->refusal.empty();
    }
  }
  if (!state.slotPick.miss.empty()) {
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.75f, 0.25f, 1.0f));
    ImGui::TextWrapped("%s", state.slotPick.miss.c_str());
    ImGui::PopStyleColor();
  }

  ImGui::Separator();
  ImGui::BeginDisabled(!canAdd);
  if (ImGui::Button("Add###joint_add"))
    (void)AddJointFromTool(state);
  ImGui::EndDisabled();
  // Several pairs alike: each its own joint, or a face picked instead.
  if (tool.touching && tool.alike &&
      (!tool.setPlan || tool.setPlan->refusal.empty())) {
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
