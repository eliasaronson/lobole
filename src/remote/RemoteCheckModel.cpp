// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/RemoteCheckModel.h"

#include "cad/CADKernel.h"
#include "common/Logger.h"
#include "core/AssemblyQueries.h"
#include "core/Attachment.h"
#include "core/CollisionCache.h"
#include "core/Document.h"
#include "core/Literals.h"
#include "core/Measure.h"
#include "core/MotionStudy.h"
#include "core/Parallel.h"
#include "core/Requirements.h"
#include "core/features/DerivedFeature.h"
#include "core/features/TemplateFeature.h"
#include "core/fem/SimDocument.h"
#include "core/mesh/TriMesh.h"
#include "remote/RemoteAssembly.h"
#include "remote/RemoteContact.h"
#include "remote/RemoteMeasure.h"
#include "remote/RemoteMotion.h"
#include "remote/RemoteProject.h"
#include "remote/RemoteRequirements.h"
#include "remote/RemoteSimulation.h"
#include "remote/results/CheckModelResults.h"
#include "ui/AppActionsInternal.h"
#include "ui/AppState.h"
#include "ui/AssemblyActions.h"
#include "ui/BackgroundJobs.h"
#include "ui/DerivedActions.h"
#include "ui/DocumentSlots.h"
#include "ui/JointTool.h"
#include "ui/LiteralActions.h"
#include "ui/MotionActions.h"
#include "ui/OpeningActions.h"
#include "ui/PartSources.h"
#include "ui/PrintCheckActions.h"
#include "ui/SimRunActions.h"
#include "ui/TemplateActions.h"

#include <Standard_Failure.hxx>

#include <algorithm>
#include <chrono>
#include <deque>
#include <format>
#include <functional>
#include <map>
#include <set>
#include <thread>

using nlohmann::json;

namespace remote {

namespace {

// --- the vocabulary
// ----------------------------------------------------------

// Every check, in the order the answer lists them.
constexpr const char* kFeatures = "features";
constexpr const char* kGeometry = "geometry";
constexpr const char* kLiterals = "literals";
constexpr const char* kContact = "contact";
constexpr const char* kAttachment = "attachment";
constexpr const char* kMates = "mates";
constexpr const char* kRoutes = "routes";
constexpr const char* kMass = "mass";
constexpr const char* kRequirements = "requirements";
constexpr const char* kPrint = "print";
constexpr const char* kFasteners = "fasteners";
constexpr const char* kMotion = "motion";
constexpr const char* kStudies = "studies";
constexpr std::array kChecks{kFeatures,     kGeometry, kLiterals,  kContact,
                             kAttachment,   kMates,    kRoutes,    kMass,
                             kRequirements, kPrint,    kFasteners, kMotion,
                             kStudies};

enum class Severity { Error, Warning, Note };
const char* ToString(Severity s) {
  return s == Severity::Error     ? "error"
         : s == Severity::Warning ? "warning"
                                  : "note";
}

// Every finding there is, worst first: the order of the answer
// (docs/inspect/README.md#checking-a-whole-model has the same table, and
// tests/check_model_smoke.py holds the two together). `many` names several
// of them when they are answered as one.
struct Code {
  const char* code;
  Severity severity;
  const char* check;
  const char* many;
  const char* fix;
};
constexpr Code kCodes[] = {
    {"feature_failed", Severity::Error, kFeatures, "features did not build",
     "get_state on the part has the feature and its error; modify_feature"},
    {"feature_not_built", Severity::Error, kFeatures,
     "features are not built yet",
     "wait for the build (get_state's `build`), or run it again if it was "
     "cancelled"},
    {"expression_failed", Severity::Error, kFeatures,
     "expressions do not evaluate",
     "list_variables; the owner named keeps its last good value until then"},
    {"part_missing", Severity::Error, kMass, "placements have no part",
     "remove_occurrence, or replace the part it names"},
    {"geometry_invalid", Severity::Error, kGeometry, "bodies are not valid",
     "check_geometry on the part names the faces; rebuild the feature that "
     "made them"},
    {"placement_failed", Severity::Error, kMates,
     "placements could not be resolved",
     "list_occurrences has each one's error; attach or mate it again"},
    {"mate_unsolved", Severity::Error, kMates, "mates do not close",
     "list_mates has each one's error and residual_mm; set_mate or "
     "remove_mate"},
    {"joint_apart", Severity::Error, kMates,
     "joints join faces that do not meet",
     "move the part until the faces meet, or name the faces that do "
     "(add_mate {joint})"},
    {"route_failed", Severity::Error, kRoutes, "routes do not solve",
     "list_routes has each one's error; set_route"},
    {"clash", Severity::Error, kContact, "pairs of parts overlap",
     "interference {a: a_ref, b: b_ref, separate: true} says how far to move "
     "one"},
    {"motion_clash", Severity::Error, kMotion,
     "motion studies clash or do not solve",
     "run_motion_study {study} answers with the pairs and the samples"},
    {"requirement_failed", Severity::Error, kRequirements,
     "requirements are not met",
     "list_requirements has the value and the limit; change the model, not "
     "the limit"},
    {"feature_warning", Severity::Warning, kFeatures,
     "features built and warn that they did little or nothing",
     "get_state on the part has the warning; fix the feature or delete it"},
    {"floating_part", Severity::Warning, kContact,
     "pieces touch nothing, and no mate reaches them",
     "move it to what it sits on, or mate it"},
    {"not_held", Severity::Warning, kAttachment, "pieces are held by nothing",
     "add_mate {joint} or a screw where it is fastened "
     "(check_attachment says what it has instead)"},
    {"hold_refused", Severity::Warning, kAttachment,
     "screws and mates hold nothing where they are",
     "check_attachment's `refused` says why each one is not a hold"},
    {"route_problem", Severity::Warning, kRoutes, "routes fail a check",
     "route_report has each check's value and limit"},
    {"print_problem", Severity::Warning, kPrint,
     "printed parts fail a print check",
     "check_print on the part has every face and pair"},
    {"fastener_problem", Severity::Warning, kFasteners,
     "fasteners do not do their job",
     "check_fasteners has each one; fit_fastener picks a length that fits"},
    {"requirement_unmet", Severity::Warning, kRequirements,
     "requirements have no current answer",
     "check_requirements measures them; one that is `reported` waits for its "
     "script"},
    {"source_changed", Severity::Warning, kFeatures,
     "copies are behind their source",
     "update_derived, or update_template_instances for a template"},
    {"mass_unknown", Severity::Warning, kMass, "parts have no known mass",
     "set_material on the feature that makes the body"},
    {"floating_body", Severity::Note, kContact,
     "parts are in pieces that do not touch",
     "contact_report on the part lists the gaps; one part is usually one "
     "piece"},
    {"near_miss", Severity::Note, kContact,
     "pieces touch nothing and stop just short of a neighbour",
     "a gap this small is usually an arithmetic slip: "
     "interference {a: a_ref, b: b_ref} has the exact one"},
    {"mated_apart", Severity::Note, kContact,
     "pieces are placed by a mate and touch nothing",
     "check that the gap is meant"},
    {"loose_tolerance", Severity::Note, kGeometry,
     "bodies carry a tolerance that reaches past its edge",
     "check_geometry on the part names it; a boolean there may fail"},
    {"mass_doubtful", Severity::Note, kMass, "masses are known only in part",
     "bom's `warnings` has the sentence"},
    {"print_position", Severity::Note, kPrint,
     "printed parts are not laid out for printing",
     "derive them into a plate part, laid on z = 0, and check that; how a "
     "part lies was not judged"},
    {"literal_dimension", Severity::Note, kLiterals,
     "numbers equal a variable they do not use",
     "set_active_part there, then check_literals lists them; "
     "extract_variables or set the expression"},
    {"world_placement", Severity::Note, kLiterals,
     "sketches are placed in the world on a face they could follow",
     "set_active_part there, then check_literals names the face to attach "
     "each one to"},
};

size_t CodeIndex(std::string_view code) {
  for (size_t i = 0; i < std::size(kCodes); ++i)
    if (code == kCodes[i].code)
      return i;
  throw std::runtime_error("check_model: no code '" + std::string(code) + "'");
}

// More findings of one code than this become one, listing the worst.
constexpr size_t kApart = 5;
constexpr size_t kItemsDefault = 10;
constexpr double kNearMm = 1.0;
// How long a frame may be held reading documents.
constexpr double kSliceS = 0.015;

using Clock = std::chrono::steady_clock;
double Since(Clock::time_point t) {
  return std::chrono::duration<double>(Clock::now() - t).count();
}

using Chain = std::vector<uint64_t>;
std::variant<uint64_t, std::string> RefOf(const Chain& c) {
  if (c.size() == 1)
    return c[0];
  std::string s;
  for (uint64_t id : c)
    s += (s.empty() ? "" : "/") + std::to_string(id);
  return s;
}
Chain ChainOf(const assembly::FlatInstance& inst) {
  Chain c{inst.rootOccurrenceId};
  c.insert(c.end(), inst.innerIds.begin(), inst.innerIds.end());
  return c;
}

std::string Num(double v) { return std::format("{:.4g}", v); }

// How many digits a number was typed with: 31.7 equals a variable on purpose
// far more often than 8 does.
double Digits(double v) {
  const std::string s = std::format("{:.6g}", std::abs(v));
  const std::string mantissa = s.substr(0, s.find('e'));
  std::string d;
  for (char c : mantissa)
    if (c != '.')
      d += c;
  const size_t a = d.find_first_not_of('0'), b = d.find_last_not_of('0');
  return a == std::string::npos ? 0.0 : static_cast<double>(b - a + 1);
}

std::string Plural(size_t n, const char* one) {
  return std::to_string(n) + " " + one + (n == 1 ? "" : "s");
}

std::string BodyCount(size_t n) {
  return std::to_string(n) + (n == 1 ? " body" : " bodies");
}

// "'a', 'b' and 3 more"
std::string Some(const std::vector<std::string>& names, size_t shown = 3) {
  std::string out;
  for (size_t i = 0; i < names.size() && i < shown; ++i)
    out += (i == 0 ? "'" : ", '") + names[i] + "'";
  if (names.size() > shown)
    out += " and " + std::to_string(names.size() - shown) + " more";
  return out;
}

// --- one review
// --------------------------------------------------------------

struct Ask {
  uint64_t target = 0; // a part's or an assembly's tab id
  std::vector<attach::LeafRef> ground;
  double deadlineS = 120.0;
  size_t maxItems = kItemsDefault;
  bool fasteners = false, motion = false, studies = false;
};

// One fault, before like ones are grouped: `group` is what it is grouped
// under within its code (its part; a pair of parts), `rank` what orders it.
struct Raw {
  size_t code = 0;
  std::string group;
  std::string message;
  double rank = 0.0;
  CheckModelItem item;
};

struct CheckState {
  std::string status, why, covered;
  double seconds = 0.0;
  // It did its work: a check that neither ran nor said why it did not is
  // answered `could_not_run`, never `passed`.
  bool ran = false;
};

// A distinct part placed in the tree, in one configuration.
struct Placed {
  uint64_t partId = 0, configurationId = 0;
  std::string name;
  Chain first; // one placement of it; empty for the part checked itself
};

struct Refused : std::runtime_error {
  using std::runtime_error::runtime_error;
};

class Review {
public:
  Review(Ask ask, bool inlineRun, uint64_t owner)
      : m_ask(std::move(ask)), m_inline(inlineRun), m_owner(owner) {}
  ~Review() {
    m_cancel.store(true);
    if (m_worker.joinable())
      m_worker.join();
  }

  // One slice on the main thread. True when the answer is ready.
  bool Step(ui::AppState& state);
  void Cancel(ui::AppState& state) {
    m_cancel.store(true);
    if (m_waitJob != 0)
      ui::CancelBackgroundJobById(state, m_waitJob, "check_model cancelled");
  }
  [[nodiscard]] double Fraction() const {
    if (m_tasksTotal == 0)
      return 0.0;
    const double read =
        static_cast<double>(m_tasksDone) / static_cast<double>(m_tasksTotal);
    return 0.4 * read + 0.6 * m_fraction.load();
  }
  CheckModelAnswer Answer() const;

private:
  using Fn = std::function<void(ui::AppState&)>;
  struct Task {
    const char* check;
    Fn run;
  };
  void Add(const char* check, Fn fn) {
    m_tasks.push_back({check, std::move(fn)});
    m_tasksTotal++;
  }
  void PlanSolves(ui::AppState& state);
  void Plan(ui::AppState& state);
  void PlanPart(const Placed& p);
  void PlanAssembly(ui::AppState& state, const AssemblyDocument& top);
  void PlanLiterals(ui::AppState& state);
  void PlanContact();
  void PlanMass(ui::AppState& state);
  void PlanRequirements(ui::AppState& state);
  void PlanPrint(ui::AppState& state);
  void PlanStudies(ui::AppState& state);
  void PlanSlow(ui::AppState& state);
  void ReadMates(ui::AppState& state, uint64_t docId, const Chain& prefix,
                 bool own);
  void ReadMotion(ui::AppState& state);
  bool StepSlow(ui::AppState& state);
  void StartJob(ui::AppState& state, const char* check, const char* method,
                json params, const std::string& name);

  void Work();
  void WorkContact();
  void WorkAttachment();
  void WorkGeometry();
  void WorkPrint();
  void WorkBodies();
  // The worker's time left, <= 0 past the deadline.
  [[nodiscard]] double Left() const {
    return m_ask.deadlineS - Since(m_workStart);
  }
  // A deep copy to compute on, one per distinct shape.
  Body Copied(const Body& b);

  void Found(const char* code, std::string group, std::string message,
             CheckModelItem item, double rank = 0.0) {
    m_raws.push_back({CodeIndex(code), std::move(group), std::move(message),
                      rank, std::move(item)});
  }
  CheckState& Of(const char* check) { return m_checks[check]; }
  void Say(const char* check, const char* status, std::string why) {
    CheckState& c = Of(check);
    c.status = status;
    c.why = std::move(why);
  }

  const Document* DocOf(ui::AppState& state, const Placed& p) const {
    if (p.configurationId == 0) // the live part
      return ui::PartDocById(state, p.partId);
    return ui::PartResolverFor(state)(p.partId, p.configurationId);
  }
  // An assembly of the tree: the solved copy of one this session has not
  // solved as it stands, else the project's own.
  const AssemblyDocument* AsmOf(ui::AppState& state, uint64_t id) const {
    const auto it = m_solved.find(id);
    return it != m_solved.end() ? it->second.get()
                                : ui::AssemblyDocById(state, id);
  }
  assembly::AssemblyResolver Asms(ui::AppState& state) const {
    return [this, &state](uint64_t id) { return AsmOf(state, id); };
  }
  static CheckModelItem PartItem(const Placed& p) {
    CheckModelItem it;
    it.part = p.name;
    it.part_id = p.partId;
    if (!p.first.empty())
      it.occurrence = RefOf(p.first);
    return it;
  }

  Ask m_ask;
  bool m_inline = false;
  uint64_t m_owner = 0;
  std::atomic<bool> m_cancel{false};
  std::atomic<double> m_fraction{0.0};

  enum class Phase { Start, Slow, Read, Work, Done };
  Phase m_phase = Phase::Start;
  Clock::time_point m_begun = Clock::now(), m_workStart = Clock::now();
  double m_seconds = 0.0;
  uint64_t m_stamp = 0;
  int m_restarts = 0;
  bool m_changed = false;
  std::deque<Task> m_tasks;
  size_t m_tasksTotal = 0, m_tasksDone = 0;

  // Slow checks run through their own calls.
  std::deque<Fn> m_slow;
  uint64_t m_waitJob = 0;
  std::string m_waitName;
  const char* m_waitCheck = nullptr;
  std::map<std::string, std::vector<std::string>> m_slowFailed;

  std::map<uint64_t, std::unique_ptr<AssemblyDocument>> m_solved;
  size_t m_routesUnsolved = 0;
  bool m_isAssembly = false;
  std::string m_name;
  std::vector<Placed> m_parts;
  std::map<uint64_t, std::pair<std::string, Chain>> m_assemblies; // below top
  size_t m_references = 0;
  bool m_hasStandard = false;
  std::vector<Raw> m_raws;
  std::map<std::string, CheckState> m_checks;

  literals::Kinds m_projectKinds;
  size_t m_literalFields = 0;

  // What the worker computes on: its own copies.
  std::map<const void*, std::pair<CADShape, CADShape>> m_copies; // of, copy
  std::vector<asmquery::Leaf> m_leaves;
  std::vector<uint64_t> m_leafPart; // aligned: the part's tab id
  std::vector<std::string> m_leafPartName;
  std::vector<std::pair<Chain, Chain>> m_links; // what each mate joins
  std::shared_ptr<const attach::Input> m_attach;
  std::vector<Chain> m_flatChains;
  std::set<Chain> m_floating;
  std::set<uint64_t> m_apart; // joint mates already found apart
  struct Bodies {
    Placed part;
    std::vector<Body> bodies;
    std::vector<size_t> index; // into the part's bodies
    bool pieces = false;       // ask whether they touch
  };
  std::vector<Bodies> m_bodies;
  struct Print {
    Placed part;
    ui::PrintCheckPlan plan;
    std::vector<Body> bodies;
    bool plate = false;
  };
  std::vector<std::shared_ptr<Print>> m_prints;

  std::thread m_worker;
  std::atomic<bool> m_workDone{false};
};

// --- reading the documents, on the main thread
// -------------------------------

// A mate's error and a flexible placement's poses are what the last solve
// left, and are not saved: an assembly that was never in front since the
// project opened has none, which reads as every mate closing. Those are
// solved here on copies, the deepest first, so a tab answers the same
// whether it is in front or not. The rest is planned after them.
void Review::PlanSolves(ui::AppState& state) {
  std::vector<uint64_t> order;
  std::set<uint64_t> seen;
  const std::function<void(uint64_t)> visit = [&](uint64_t id) {
    const AssemblyDocument* a = ui::AssemblyDocById(state, id);
    if (a == nullptr || !seen.insert(id).second)
      return;
    for (const Occurrence& o : a->GetOccurrences())
      visit(o.partId);
    order.push_back(id);
  };
  visit(m_ask.target);
  for (uint64_t id : order)
    Add(kMates, [this, id](ui::AppState& s) {
      const auto slot = ui::SlotIndexById(s, id);
      if (!slot || !ui::SlotAssemblyStale(s, *slot))
        return;
      auto copy =
          std::make_unique<AssemblyDocument>(*ui::AssemblyDocById(s, id));
      const assembly::PartResolver parts = ui::PartResolverFor(s);
      assembly::BindRidersToHoles(*copy, parts, Asms(s));
      assembly::Solve(*copy, parts, Asms(s));
      m_solved[id] = std::move(copy);
    });
  Add(kFeatures, [this](ui::AppState& s) { Plan(s); });
}

void Review::Plan(ui::AppState& state) {
  const auto slot = ui::SlotIndexById(state, m_ask.target);
  if (!slot)
    throw Refused("check_model: the tab it was checking was closed");
  m_name = state.parts[*slot].name;
  m_isAssembly = state.parts[*slot].kind == ui::DocKind::Assembly;
  if (m_isAssembly) {
    PlanAssembly(state, *AsmOf(state, m_ask.target));
  } else {
    const Document* doc = ui::PartDocById(state, m_ask.target);
    if (doc == nullptr)
      throw Refused("check_model: '" + m_name + "' is not loaded");
    m_parts.push_back({m_ask.target, 0, m_name, {}});
    if (doc->GetBodies().empty() && doc->FeatureCount() == 0) {
      Say(kFeatures, "not_applicable", "the part is empty");
    }
    Say(kAttachment, "not_applicable", "a part is not an assembly");
    Say(kMates, "not_applicable", "a part has no mates");
    Say(kRoutes, "not_applicable", "a part has no routes");
    Say(kFasteners, "not_applicable", "a part places no fasteners");
    Say(kMotion, "not_applicable", "a part does not move");
  }
  for (const Placed& p : m_parts)
    PlanPart(p);
  PlanLiterals(state);
  PlanMass(state);
  PlanRequirements(state);
  PlanPrint(state);
  PlanStudies(state);
}

void Review::PlanAssembly(ui::AppState& state, const AssemblyDocument& top) {
  const auto flat =
      assembly::Flatten(top, ui::PartResolverFor(state), Asms(state));
  if (!flat)
    throw Refused("check_model: '" + m_name +
                  "' cannot be walked: " + flat.error());
  std::set<std::pair<uint64_t, uint64_t>> seen;
  std::set<uint64_t> references;
  std::map<Chain, uint64_t> levels;
  for (const assembly::FlatInstance& inst : *flat) {
    m_flatChains.push_back(ChainOf(inst));
    Chain at;
    for (const assembly::FlatInstance::Level& l : inst.levels) {
      at.push_back(l.occurrenceId);
      levels.emplace(at, l.assemblyId);
      if (l.assemblyId != m_ask.target &&
          !m_assemblies.contains(l.assemblyId)) {
        const auto s = ui::SlotIndexById(state, l.assemblyId);
        m_assemblies.emplace(
            l.assemblyId,
            std::pair{s ? state.parts[*s].name : std::string("(gone)"), at});
      }
    }
    if (inst.part == nullptr) {
      CheckModelItem it;
      it.what = inst.path;
      it.occurrence = RefOf(ChainOf(inst));
      Found("part_missing", inst.path,
            "'" + inst.path + "' places a part that is not in the project", it);
      continue;
    }
    if (inst.part->IsReference()) {
      references.insert(inst.partId);
      continue;
    }
    if (!inst.visible)
      continue;
    std::string standard, designation;
    m_hasStandard =
        m_hasStandard || ui::StandardOf(inst.part, standard, designation);
    if (!seen.insert({inst.partId, inst.configurationId}).second)
      continue;
    const auto s = ui::SlotIndexById(state, inst.partId);
    std::string name = s ? state.parts[*s].name : inst.name;
    if (inst.configurationId != 0)
      for (const Configuration& c : inst.part->GetConfigurations())
        if (c.id == inst.configurationId)
          name += " [" + c.name + "]";
    m_parts.push_back({inst.partId, inst.configurationId, name, ChainOf(inst)});
  }
  m_references = references.size();

  // Every assembly of the tree: its own mates, placements and routes once,
  // and what its mates join at each placement of it.
  Add(kMates,
      [this](ui::AppState& s) { ReadMates(s, m_ask.target, {}, true); });
  std::set<uint64_t> read{m_ask.target};
  for (const auto& [prefix, id] : levels) {
    const bool own = read.insert(id).second;
    Add(kMates, [this, prefix, id, own](ui::AppState& s) {
      ReadMates(s, id, prefix, own);
    });
  }

  if (m_flatChains.empty()) {
    Say(kContact, "not_applicable", "nothing is placed");
    Say(kAttachment, "not_applicable", "nothing is placed");
  } else {
    PlanContact();
    const bool joints = !attach::JointMates(top, Asms(state)).empty();
    if (!joints && m_ask.ground.empty()) {
      Say(kAttachment, "not_applicable",
          "no joint is declared, so nothing says what holds what: a part that "
          "touches nothing is under `contact`. Declare joints "
          "(add_mate {joint}) or give `ground` to have it judged");
    } else {
      Add(kAttachment, [this](ui::AppState& s) {
        const AssemblyDocument* a = AsmOf(s, m_ask.target);
        const auto leaves =
            assembly::Flatten(*a, ui::PartResolverFor(s), Asms(s));
        if (leaves)
          m_attach =
              ui::PrepareAttachment(s, *a, *leaves, m_ask.ground, {}, Asms(s))
                  .input;
      });
    }
  }
  if (!m_hasStandard)
    Say(kFasteners, "not_applicable", "no standard fastener is placed");
  else if (!m_ask.fasteners)
    Say(kFasteners, "not_checked",
        "it holds the app while it runs: check_model {run: [\"fasteners\"]}, "
        "or check_fasteners on the assembly's tab");
  else
    Add(kFasteners, [this](ui::AppState& s) {
      const ui::FastenerReport r = ui::CheckFasteners(s);
      Of(kFasteners).ran = true;
      Of(kFasteners).covered = Plural(r.examined, "fastener");
      if (r.examined == 0)
        Say(kFasteners, "not_applicable", "no screw is placed");
      for (const ui::FastenerCheck& c : r.findings) {
        CheckModelItem it;
        it.what = c.part;
        it.occurrence = c.occurrence;
        Found("fastener_problem", c.kind, "'" + c.part + "': " + c.why, it,
              c.overlapMm.value_or(c.distanceMm.value_or(0.0)));
      }
    });
  Add(kMotion, [this](ui::AppState& s) { ReadMotion(s); });
}

Body Review::Copied(const Body& b) {
  if (b.IsMesh() || !b.shape.IsValid())
    return b; // immutable triangles, shared
  auto it = m_copies.find(b.shape.GeometryId());
  if (it == m_copies.end())
    it = m_copies
             .emplace(b.shape.GeometryId(),
                      std::pair{b.shape, b.shape.DetachedUnlocated(true)})
             .first;
  Body out = b;
  out.shape = it->second.second.LocatedLike(b.shape);
  return out;
}

void Review::PlanContact() {
  Add(kContact, [this](ui::AppState& s) {
    const AssemblyDocument* a = AsmOf(s, m_ask.target);
    auto flat = assembly::Flatten(*a, ui::PartResolverFor(s), Asms(s));
    if (!flat)
      return;
    std::erase_if(*flat, [](const assembly::FlatInstance& f) {
      return f.part == nullptr || f.part->IsReference();
    });
    std::map<Chain, uint64_t> part;
    for (const assembly::FlatInstance& f : *flat)
      part[ChainOf(f)] = f.partId;
    m_leaves = asmquery::Leaves(*flat, /*bounds=*/false);
    for (size_t i = 0; i < m_leaves.size(); ++i) {
      const uint64_t id = part[m_leaves[i].chain];
      const auto slot = ui::SlotIndexById(s, id);
      m_leafPart.push_back(id);
      m_leafPartName.push_back(slot ? s.parts[*slot].name : m_leaves[i].label);
    }
    // One leaf at a time: a copy of a big part is a fifth of a second.
    for (size_t i = 0; i < m_leaves.size(); ++i)
      Add(kContact, [this, i](ui::AppState&) {
        for (Body& b : m_leaves[i].bodies)
          b = Copied(b);
      });
  });
}

void Review::PlanPart(const Placed& p) {
  Add(kFeatures, [this, p](ui::AppState& s) {
    Of(kFeatures).ran = true;
    const Document* doc = DocOf(s, p);
    if (doc == nullptr)
      return;
    const RegenSummary r = RegenSummaryOf(*doc);
    const auto at = [&](size_t index) {
      CheckModelItem it = PartItem(p);
      it.feature_id = doc->GetFeature(index)->GetId();
      return it;
    };
    const size_t after = static_cast<size_t>(
        std::count_if(r.failed.begin(), r.failed.end(), [](const auto& f) {
          return f.after_earlier_failure.value_or(false);
        }));
    bool first = true;
    for (const RegenFailed& f : r.failed) {
      if (f.after_earlier_failure.value_or(false))
        continue; // the first one is the fault
      CheckModelItem it = at(f.index);
      it.what = p.name + " / " + f.name;
      std::string m =
          "'" + f.name + "' in '" + p.name + "' did not build: " + f.error;
      if (first && after > 0)
        m += " (" + Plural(after, "later feature") + " failed after it)";
      first = false;
      Found("feature_failed", p.name, m, it, static_cast<double>(after));
    }
    if (r.unbuilt)
      for (const RegenUnbuilt& u : *r.unbuilt) {
        CheckModelItem it = at(u.index);
        it.what = p.name + " / " + u.name;
        Found("feature_not_built", p.name,
              "'" + u.name + "' in '" + p.name + "' is not built (" + u.state +
                  "): the bodies are those before it",
              it);
      }
    if (r.owners)
      for (const RegenOwner& o : *r.owners) {
        CheckModelItem it = PartItem(p);
        it.what = p.name + " / " + o.owner;
        Found("expression_failed", p.name,
              o.owner + " in '" + p.name + "': " + o.error, it);
      }
    for (const auto& w : r.warnings) {
      CheckModelItem it = at(w.index);
      it.what = p.name + " / " + w.name;
      Found("feature_warning", p.name,
            "'" + w.name + "' in '" + p.name + "': " + w.warning, it);
    }
    for (const Feature* d : ui::StaleDerived(s, *doc)) {
      CheckModelItem it = PartItem(p);
      it.feature_id = d->GetId();
      it.what = p.name + " / " + d->GetName();
      Found("source_changed", p.name,
            "'" + d->GetName() + "' in '" + p.name + "' is a copy of '" +
                derived::LinkSourceName(*d) + "' as it was before it changed",
            it);
    }
    for (const auto& f : doc->GetFeatures())
      if (const auto* tf = dynamic_cast<const TemplateFeature*>(f.get());
          tf != nullptr &&
          ui::TemplateChanged(s, *tf) == std::optional<bool>{true}) {
        CheckModelItem it = PartItem(p);
        it.feature_id = tf->GetId();
        it.what = p.name + " / " + tf->GetName();
        Found("source_changed", p.name,
              "'" + tf->GetName() + "' in '" + p.name +
                  "' is behind its template '" + tf->templateName + "'",
              it);
      }
  });
  Add(kGeometry, [this, p](ui::AppState& s) {
    const Document* doc = DocOf(s, p);
    if (doc == nullptr)
      return;
    Bodies b;
    b.part = p;
    const auto& all = doc->GetBodies();
    for (size_t i = 0; i < all.size(); ++i)
      if (!all[i].reference) {
        b.bodies.push_back(Copied(all[i]));
        b.index.push_back(i);
      }
    // What is printed is judged by its print check: a plate is many pieces.
    b.pieces = b.bodies.size() > 1 && !doc->PrintProcess().has_value();
    if (!b.bodies.empty())
      m_bodies.push_back(std::move(b));
  });
}

void Review::PlanLiterals(ui::AppState& state) {
  // What every part of the project uses each variable as, once.
  for (const ui::PartSlot& slot : state.parts)
    if (slot.kind == ui::DocKind::Part)
      Add(kLiterals, [this, id = slot.id](ui::AppState& s) {
        if (const Document* d = ui::PartDocById(s, id))
          literals::AddProjectKinds(m_projectKinds, *d,
                                    literals::KindsUsed(*d));
      });
  std::set<uint64_t> seen;
  for (const Placed& p : m_parts)
    if (seen.insert(p.partId).second)
      Add(kLiterals, [this, p](ui::AppState& s) {
        // A configuration overrides variables, not typed numbers: the live part
        const Document* d = ui::PartDocById(s, p.partId);
        if (d == nullptr)
          return;
        const literals::Report r =
            literals::Lint(*d, literals::VariablesInScope(
                                   *d, &s.projectParameters,
                                   literals::KindsUsed(*d), m_projectKinds));
        m_literalFields += r.fieldsChecked;
        Of(kLiterals).ran = true;
        for (const literals::LiteralFinding& f : r.literals) {
          CheckModelItem it = PartItem(p);
          it.feature_id = f.featureId;
          it.what = p.name + " / " + f.feature + " " + f.field.label;
          Found("literal_dimension", p.name,
                "'" + f.feature + "' in '" + p.name + "': " + f.field.label +
                    " is the number " + Num(f.field.value) + ", which is '" +
                    f.variables.front() + "'",
                it, Digits(f.field.value));
        }
        for (const literals::PlacementFinding& f : r.placements) {
          CheckModelItem it = PartItem(p);
          it.feature_id = f.featureId;
          it.what = p.name + " / " + f.feature;
          Found("world_placement", p.name,
                "'" + f.feature + "' in '" + p.name + "' is placed on " + f.on +
                    " where a face of " +
                    (f.faceFeature.empty() ? "the part"
                                           : "'" + f.faceFeature + "'") +
                    " lies",
                it);
        }
      });
  // An assembly's own numbers: mate values, positions, patterns.
  std::vector<std::pair<uint64_t, std::string>> asms;
  if (m_isAssembly)
    asms.emplace_back(m_ask.target, m_name);
  for (const auto& [id, named] : m_assemblies)
    asms.emplace_back(id, named.first);
  for (const auto& [id, name] : asms)
    Add(kLiterals, [this, id, name](ui::AppState& s) {
      AssemblyDocument* a = ui::AssemblyDocById(s, id);
      if (a == nullptr)
        return;
      size_t checked = 0;
      for (const literals::LiteralFinding& f :
           ui::LintAssembly(s, *a, &checked)) {
        CheckModelItem it;
        it.part = name;
        it.part_id = id;
        it.what = name + " / " + f.feature + " " + f.field.label;
        Found("literal_dimension", name,
              "'" + f.feature + "' in '" + name + "': " + f.field.label +
                  " is the number " + Num(f.field.value) + ", which is '" +
                  f.variables.front() + "'",
              it, Digits(f.field.value));
      }
      m_literalFields += checked;
    });
}

void Review::ReadMates(ui::AppState& state, uint64_t docId, const Chain& prefix,
                       bool own) {
  const AssemblyDocument* a = AsmOf(state, docId);
  if (a == nullptr)
    return;
  const auto side = [&](const Connector& c) {
    Chain out = prefix;
    out.push_back(c.occurrenceId);
    out.insert(out.end(), c.innerPath.begin(), c.innerPath.end());
    return out;
  };
  for (const Mate& m : a->GetMates())
    if (!a->MateSuppressed(m.id))
      m_links.emplace_back(side(m.a), side(m.b));
  if (!own)
    return;
  const std::string where = docId == m_ask.target ? "" : " in '" + [&] {
    const auto it = m_assemblies.find(docId);
    return it == m_assemblies.end() ? std::string("?") : it->second.first;
  }() + "'";
  const auto item = [&](const std::string& what) {
    CheckModelItem it;
    it.what = what;
    if (docId != m_ask.target) {
      it.part_id = docId;
      it.part = m_assemblies.at(docId).first;
    }
    return it;
  };
  const auto below = [&](uint64_t occurrence) {
    Chain c = prefix;
    c.push_back(occurrence);
    return RefOf(c);
  };
  size_t mates = 0, routes = 0;
  for (const Mate& m : a->GetMates()) {
    if (a->MateSuppressed(m.id))
      continue;
    mates++;
    if (m.error.empty())
      continue;
    CheckModelItem it = item(m.name);
    it.mate_id = m.id;
    it.a_ref = RefOf(side(m.a));
    it.b_ref = RefOf(side(m.b));
    const bool apart = m.hold == HoldState::HeldApart;
    if (apart)
      m_apart.insert(m.id);
    if (m.residualMm > 0.0)
      it.gap_mm = m.residualMm;
    Found(apart ? "joint_apart" : "mate_unsolved", where + "/" + m.name,
          "mate '" + m.name + "'" + where +
              (apart ? " is held apart: " : " does not close: ") + m.error,
          it, m.residualMm);
  }
  for (const Relation& r : a->GetRelations()) {
    if (r.error.empty() || a->RelationSuppressed(r.id))
      continue;
    CheckModelItem it = item(r.name);
    it.relation_id = r.id;
    Found("mate_unsolved", where + "/" + r.name,
          "relation '" + r.name + "'" + where + " does not hold: " + r.error,
          it);
  }
  for (const Occurrence& o : a->GetOccurrences()) {
    if (a->OccurrenceSuppressed(o.id))
      continue;
    const auto failed = [&](const std::string& what, const std::string& why) {
      CheckModelItem it = item(o.name);
      it.occurrence = below(o.id);
      Found("placement_failed", where + "/" + o.name,
            "'" + o.name + "'" + where + " " + what + ": " + why, it);
    };
    if (!o.attachError.empty())
      failed("could not be attached", o.attachError);
    for (const InnerError& e : o.innerErrors)
      if (e.kind == InnerError::Kind::Placement)
        failed("could not move inside", e.error);
      else
        failed("does not solve inside ('" + e.name + "')", e.error);
  }
  for (const Route& r : a->GetRoutes()) {
    routes++;
    CheckModelItem it = item(r.name);
    it.route_id = r.id;
    if (!r.error.empty()) {
      Found("route_failed", where + "/" + r.name,
            "route '" + r.name + "'" + where + " does not solve: " + r.error,
            it);
      continue;
    }
    if (!r.solved) {
      m_routesUnsolved++;
      continue;
    }
    std::vector<route::Check> checks = r.solved->checks;
    for (route::Check& c : ui::OpeningFitChecks(*a, r))
      checks.push_back(std::move(c));
    for (const route::Check& c : checks)
      if (c.status == "fail") {
        CheckModelItem at = it;
        if (c.where && prefix.empty())
          at.at_mm = {c.where->x, c.where->y, c.where->z};
        Found("route_problem", where + "/" + r.name,
              "route '" + r.name + "'" + where + ", " + c.name + ": " +
                  (c.note.empty() ? Num(c.value) + " against " + Num(c.limit)
                                  : c.note),
              at);
      }
  }
  CheckState& cm = Of(kMates);
  CheckState& cr = Of(kRoutes);
  const auto count = [](CheckState& c, size_t n) {
    const size_t was = c.covered.empty() ? 0 : std::stoul(c.covered);
    c.covered = std::to_string(was + n);
  };
  count(cm, mates);
  count(cr, routes);
  cm.ran = cr.ran = true;
}

void Review::ReadMotion(ui::AppState& state) {
  const AssemblyDocument* a = ui::AssemblyDocById(state, m_ask.target);
  if (a == nullptr || a->GetMotionStudies().empty()) {
    Say(kMotion, "not_applicable", "the assembly has no motion study");
    return;
  }
  if (a != state.assembly.get()) {
    Say(kMotion, "not_checked",
        "a motion study is read on its own tab: set_active_part, then "
        "check_model");
    return;
  }
  Of(kMotion).ran = true;
  std::vector<std::string> notRun, stale, unchecked;
  for (const MotionStudy& st : a->GetMotionStudies()) {
    const motion::Result* r = ui::MotionResultFor(state, st.id);
    if (r == nullptr) {
      notRun.push_back(st.name);
      continue;
    }
    if (ui::MotionResultStale(state, st.id)) {
      stale.push_back(st.name);
      continue;
    }
    size_t clashing = 0, unsolved = 0;
    const motion::Clash* first = nullptr;
    for (const motion::Sample& sm : r->samples) {
      clashing += sm.clashes.empty() ? 0 : 1;
      unsolved += sm.solved ? 0 : 1;
      if (first == nullptr && !sm.clashes.empty())
        first = &sm.clashes.front();
    }
    if (!r->clean) {
      CheckModelItem it;
      it.what = st.name;
      it.study_id = st.id;
      std::string m = "motion study '" + st.name + "': ";
      if (first != nullptr) {
        it.a_ref = first->aInner ? RefOf({first->a, first->aInner})
                                 : RefOf({first->a});
        it.b_ref = first->bInner ? RefOf({first->b, first->bInner})
                                 : RefOf({first->b});
        m += "'" + first->aName + "' and '" + first->bName +
             "' overlap, clashes at " + std::to_string(clashing) + " of " +
             Plural(r->samples.size(), "sample");
      }
      if (unsolved > 0)
        m += std::string(first != nullptr ? "; " : "") +
             Plural(unsolved, "sample") + " did not solve";
      if (first == nullptr && unsolved == 0)
        m += "a sample jumped to another branch";
      Found("motion_clash", st.name, m, it,
            static_cast<double>(clashing + unsolved));
    } else if (!r->checkedClashes) {
      unchecked.push_back(st.name);
    }
  }
  std::string why;
  const auto say = [&](const std::vector<std::string>& v, const char* what) {
    if (!v.empty())
      why += (why.empty() ? "" : "; ") + Some(v) + " " + what;
  };
  say(notRun, "not run");
  say(stale, "run before the model changed");
  say(unchecked, "run without a clash check");
  for (const std::string& f : m_slowFailed[kMotion])
    why += (why.empty() ? "" : "; ") + f;
  const size_t left = notRun.size() + stale.size() + unchecked.size();
  Of(kMotion).covered =
      Plural(a->GetMotionStudies().size() - left, "current result") + " of " +
      std::to_string(a->GetMotionStudies().size());
  if (left == 0)
    return;
  Say(kMotion, left == a->GetMotionStudies().size() ? "not_checked" : "partial",
      why +
          (m_ask.motion ? "" : ". check_model {run: [\"motion\"]} runs them"));
}

void Review::PlanStudies(ui::AppState& state) {
  struct Tally {
    size_t all = 0;
    std::vector<std::string> notRun, stale;
  };
  auto tally = std::make_shared<Tally>();
  std::vector<uint64_t> docs{m_ask.target};
  for (const Placed& p : m_parts)
    docs.push_back(p.partId);
  for (const auto& [id, _] : m_assemblies)
    docs.push_back(id);
  std::sort(docs.begin(), docs.end());
  docs.erase(std::unique(docs.begin(), docs.end()), docs.end());
  for (uint64_t id : docs)
    for (size_t k : ui::SimulationSlotsFor(state, id)) {
      const fem::SimDocument* sim = ui::SlotSim(state, k);
      if (sim == nullptr)
        continue;
      for (const fem::Study& st : sim->GetStudies())
        Add(kStudies, [this, tally, slot = state.parts[k].id, sid = st.id,
                       name = st.name](ui::AppState& s) {
          const fem::SimDocument* d = ui::SimBySlotId(s, slot);
          if (d == nullptr)
            return;
          tally->all++;
          if (d->StudyResults(sid) == nullptr)
            tally->notRun.push_back(name);
          else if (ui::SimStudyStale(s, *d, sid))
            tally->stale.push_back(name);
        });
    }
  Add(kStudies, [this, tally](ui::AppState&) {
    if (tally->all == 0) {
      Say(kStudies, "not_applicable", "nothing here has a simulation study");
      return;
    }
    Of(kStudies).ran = true;
    const size_t left = tally->notRun.size() + tally->stale.size();
    Of(kStudies).covered = Plural(tally->all - left, "current result") +
                           " of " + std::to_string(tally->all) +
                           "; what a result must reach is a requirement";
    if (left == 0)
      return;
    std::string why;
    if (!tally->notRun.empty())
      why = Some(tally->notRun) + " not run";
    if (!tally->stale.empty())
      why += (why.empty() ? "" : "; ") + Some(tally->stale) +
             " run before the model changed";
    for (const std::string& f : m_slowFailed[kStudies])
      why += "; " + f;
    Say(kStudies, left == tally->all ? "not_checked" : "partial",
        why + (m_ask.studies ? std::string()
                             : ". run_study, or check_model {run: "
                               "[\"studies\"]} for this tab's own"));
  });
}

void Review::PlanMass(ui::AppState& state) {
  // One leaf of each part, configuration and material: a part's mass is
  // known or it is not, however often it is placed.
  std::vector<assembly::FlatInstance> one;
  if (m_isAssembly) {
    const auto flat = assembly::Flatten(
        *AsmOf(state, m_ask.target), ui::PartResolverFor(state), Asms(state));
    std::set<std::tuple<uint64_t, uint64_t, std::string>> seen;
    if (flat)
      for (const assembly::FlatInstance& f : *flat)
        if (f.part != nullptr && f.visible && f.inBom &&
            !f.part->IsReference() &&
            seen.insert({f.partId, f.configurationId, f.material}).second)
          one.push_back(f);
  } else {
    assembly::FlatInstance f;
    f.partId = m_ask.target;
    f.name = f.path = m_name;
    one.push_back(f);
  }
  Of(kMass).covered = Plural(one.size(), "distinct part");
  if (one.empty()) {
    Say(kMass, "not_applicable", "nothing here is in the bill of materials");
    return;
  }
  for (assembly::FlatInstance& f : one) {
    f.part = nullptr; // looked up again when it is read
    f.mirrored = false;
    f.cutKey = 0;
  }
  // One at a time, so a frame is held by one part's integration at most.
  constexpr size_t kBatch = 1;
  for (size_t i = 0; i < one.size(); i += kBatch)
    Add(kMass, [this, batch = std::vector<assembly::FlatInstance>(
                          one.begin() + static_cast<long>(i),
                          one.begin() + static_cast<long>(
                                            std::min(i + kBatch, one.size())))](
                   ui::AppState& s) mutable {
      const assembly::PartResolver partOf = ui::PartResolverFor(s);
      Of(kMass).ran = true;
      for (assembly::FlatInstance& f : batch)
        f.part = partOf(f.partId, f.configurationId);
      std::erase_if(batch, [](const assembly::FlatInstance& f) {
        return f.part == nullptr || f.part->GetBodies().empty();
      });
      const ui::BomTable bom = ui::ComputeBomOf(s, batch);
      std::set<std::string> said;
      const auto itemOf = [&](const ui::BomRow& row) {
        for (const Placed& p : m_parts)
          if (p.partId == row.partId &&
              p.configurationId == row.configurationId)
            return PartItem(p);
        return CheckModelItem{};
      };
      for (const ui::BomRow& row : bom.rows) {
        std::string why;
        for (const std::string& w : bom.warnings)
          if (w.find("'" + row.partName + "'") != std::string::npos) {
            why += (why.empty() ? "" : "; ") + w;
            said.insert(w);
          }
        if (row.massKnown && why.empty())
          continue;
        CheckModelItem it = itemOf(row);
        it.what = row.partName;
        Found(row.massKnown ? "mass_doubtful" : "mass_unknown", row.partName,
              why.empty() ? "'" + row.partName + "' has no known mass" : why,
              it);
      }
    });
}

void Review::PlanRequirements(ui::AppState& state) {
  std::set<uint64_t> docs{m_ask.target};
  for (const Placed& p : m_parts)
    docs.insert(p.partId);
  for (const auto& [id, _] : m_assemblies)
    docs.insert(id);
  std::vector<uint64_t> ids;
  for (const req::Requirement& r : state.requirements)
    if (r.Document() == 0 || docs.contains(r.Document()))
      ids.push_back(r.id);
  const size_t others = state.requirements.size() - ids.size();
  if (ids.empty()) {
    Say(kRequirements, "not_applicable",
        others > 0 ? "the project's " + Plural(others, "requirement") +
                         (others == 1 ? " is" : " are") + " about other tabs"
                   : "none is stated: add_requirement says what the design is "
                     "for");
    return;
  }
  Of(kRequirements).covered =
      Plural(ids.size(), "requirement") + " here" +
      (others > 0 ? ", " + std::to_string(others) + " about other tabs"
                  : std::string());
  for (uint64_t id : ids)
    Add(kRequirements, [this, id](ui::AppState& s) {
      const auto it =
          std::find_if(s.requirements.begin(), s.requirements.end(),
                       [&](const req::Requirement& r) { return r.id == id; });
      if (it == s.requirements.end())
        return;
      Of(kRequirements).ran = true;
      const req::Requirement& r = *it;
      const RequirementStanding st = StandingOf(s, r);
      if (st.state == "pass" || st.state == "pass_reported")
        return;
      CheckModelItem item;
      item.what = r.name;
      item.requirement_id = r.id;
      if (st.state != "fail") {
        Found("requirement_unmet", st.state,
              "requirement '" + r.name + "' is " + st.state +
                  (st.note.empty() ? std::string() : ": " + st.note),
              item);
        return;
      }
      const req::Evidence& e = r.evidence;
      std::string m = "requirement '" + r.name + "' fails";
      if (e.value) {
        m += ": " + Num(*e.value) +
             (e.unit.empty() || e.unit == "1" ? "" : " " + e.unit);
        if (e.limit)
          m += (r.bound.kind == "at_least" ? ", at least " : ", at most ") +
               Num(*e.limit);
        else if (e.limitMin && e.limitMax)
          m += ", within " + Num(*e.limitMin) + " to " + Num(*e.limitMax);
      }
      if (!st.note.empty())
        m += ": " + st.note;
      Found("requirement_failed", r.name, m, item);
    });
}

void Review::PlanPrint(ui::AppState& state) {
  // A plate carries copies of other parts: those are judged as they lie on
  // it, and not where they were modelled.
  std::map<uint64_t, std::vector<uint64_t>> plates; // part -> its plates
  for (const ui::PartSlot& slot : state.parts) {
    if (slot.kind != ui::DocKind::Part)
      continue;
    const Document* d = ui::PartDocById(state, slot.id);
    if (d == nullptr || !d->PrintProcess())
      continue;
    for (const auto& f : d->GetFeatures())
      if (const auto* c = dynamic_cast<const DerivedFeature*>(f.get());
          c != nullptr && !c->reference && c->sourcePart != slot.id)
        plates[c->sourcePart].push_back(slot.id);
  }
  std::vector<std::pair<Placed, bool>> judged; // and whether it is a plate
  std::set<uint64_t> seen;
  std::vector<std::string> onPlate;
  const auto isPlate = [&](uint64_t id) {
    return std::any_of(plates.begin(), plates.end(), [&](const auto& e) {
      return std::find(e.second.begin(), e.second.end(), id) != e.second.end();
    });
  };
  for (const Placed& p : m_parts) {
    const Document* d = DocOf(state, p);
    if (d == nullptr || !d->PrintProcess())
      continue;
    const auto it = plates.find(p.partId);
    if (it == plates.end()) {
      judged.emplace_back(p, isPlate(p.partId));
      continue;
    }
    for (uint64_t plate : it->second) {
      const auto slot = ui::SlotIndexById(state, plate);
      if (!m_isAssembly)
        onPlate.push_back(state.parts[*slot].name);
      else if (seen.insert(plate).second)
        judged.emplace_back(Placed{plate, 0, state.parts[*slot].name, {}},
                            true);
    }
  }
  if (judged.empty()) {
    Say(kPrint, "not_applicable",
        onPlate.empty()
            ? "nothing here is printed (set_print_process says what is)"
            : "it is printed from " + Some(onPlate) + ": check that tab");
    return;
  }
  Of(kPrint).covered = Plural(judged.size(), "printed tab");
  for (const auto& [part, plate] : judged)
    Add(kPrint, [this, part, plate](ui::AppState& s) {
      const Document* d = DocOf(s, part);
      if (d == nullptr || d->GetBodies().empty())
        return;
      auto job = std::make_shared<Print>();
      job->part = part;
      job->plate = plate;
      try {
        job->plan = ui::PreparePrintCheck(s, *d, nullptr, {});
      } catch (const std::exception& e) {
        CheckModelItem it = PartItem(part);
        it.what = part.name;
        Found("print_problem", part.name,
              "'" + part.name + "' cannot be checked for printing: " + e.what(),
              it);
        return;
      }
      for (const Body* b : job->plan.bodies)
        job->bodies.push_back(Copied(*b));
      for (size_t i = 0; i < job->bodies.size(); ++i)
        job->plan.bodies[i] = &job->bodies[i];
      m_prints.push_back(std::move(job));
    });
}

// --- the slow checks, through their own calls
// --------------------------------

void Review::StartJob(ui::AppState& state, const char* check,
                      const char* method, json params,
                      const std::string& name) {
  if (!m_inline)
    params["async"] = true;
  // The job belongs to whoever asked for the review, and dies with them.
  const uint64_t was = state.rpcConnection;
  state.rpcConnection = m_owner;
  try {
    const RpcParams p{params};
    const auto r =
        std::string_view(check) == kMotion
            ? HandleMotionRpc(state, method, p)
            : HandleSimulationRpc(state, state.document.get(), method, p);
    if (r && r->contains("job") && !r->value("reused", false)) {
      m_waitJob = r->at("job").get<uint64_t>();
      m_waitName = name;
      m_waitCheck = check;
    }
  } catch (const std::exception& e) {
    m_slowFailed[check].push_back("'" + name + "' did not run: " + e.what());
  }
  state.rpcConnection = was;
}

void Review::PlanSlow(ui::AppState& state) {
  const bool front =
      state.activePart >= 0 &&
      state.parts[static_cast<size_t>(state.activePart)].id == m_ask.target;
  if (!front && (m_ask.fasteners || m_ask.motion || m_ask.studies))
    throw Refused("check_model `run` runs on the tab in front: "
                  "set_active_part there first. Nothing was run");
  if (m_ask.motion && state.assembly)
    for (const MotionStudy& st : state.assembly->GetMotionStudies())
      if (ui::MotionResultFor(state, st.id) == nullptr ||
          ui::MotionResultStale(state, st.id))
        m_slow.push_back([this, id = st.id, name = st.name](ui::AppState& s) {
          StartJob(s, kMotion, "run_motion_study", {{"study", id}}, name);
        });
  if (m_ask.studies)
    for (size_t k : ui::SimulationSlotsFor(state, m_ask.target))
      if (const fem::SimDocument* sim = ui::SlotSim(state, k))
        for (const fem::Study& st : sim->GetStudies())
          if (sim->StudyResults(st.id) == nullptr ||
              ui::SimStudyStale(state, *sim, st.id))
            m_slow.push_back([this, id = st.id, name = st.name,
                              slot = state.parts[k].id](ui::AppState& s) {
              StartJob(s, kStudies, "run_study",
                       {{"id", id}, {"simulation", slot}}, name);
            });
}

bool Review::StepSlow(ui::AppState& state) {
  if (m_waitJob != 0) {
    if (ui::FindBackgroundJobById(state, m_waitJob) != nullptr)
      return false;
    const ui::FinishedJob* f = ui::FinishedJobById(state, m_waitJob);
    m_waitJob = 0;
    if (f != nullptr && f->outcome != "done")
      m_slowFailed[m_waitCheck].push_back(
          "'" + m_waitName + "' " + f->outcome +
          (f->error.empty() ? std::string() : ": " + f->error));
  }
  if (m_slow.empty())
    return true;
  const Fn next = std::move(m_slow.front());
  m_slow.pop_front();
  next(state);
  return false;
}

// --- computing, off the main thread
// ------------------------------------------

void Review::Work() {
  m_workStart = Clock::now();
  const auto run = [&](const char* check, void (Review::*fn)(), double upTo) {
    if (m_cancel.load())
      return;
    const auto t = Clock::now();
    std::string why;
    try {
      if (Left() > 0.0)
        (this->*fn)();
      else if (!Of(check).ran)
        Say(check, "not_checked",
            "the time ran out before it began (deadline_s " +
                Num(m_ask.deadlineS) + ")");
      else if (Of(check).status.empty()) // the second half of a check
        Say(check, "partial",
            "the time ran out before it was done: deadline_s");
      Of(check).ran = true;
    } catch (const attach::Cancelled&) {
    } catch (const std::exception& e) {
      why = e.what();
    } catch (const Standard_Failure& e) {
      why = std::string("OpenCASCADE: ") + e.GetMessageString();
    }
    if (!why.empty())
      Say(check, "could_not_run", why);
    Of(check).seconds += Since(t);
    m_fraction.store(upTo);
  };
  run(kGeometry, &Review::WorkGeometry, 0.15);
  if (!m_leaves.empty())
    run(kContact, &Review::WorkContact, 0.6);
  run(kContact, &Review::WorkBodies, 0.65);
  if (m_attach)
    run(kAttachment, &Review::WorkAttachment, 0.75);
  if (!m_prints.empty())
    run(kPrint, &Review::WorkPrint, 1.0);
  // The copies' meshes go with them (collide::Forget says why).
  for (const auto& [id, shapes] : m_copies)
    collide::Forget(shapes.second);
}

void Review::WorkGeometry() {
  struct One {
    const Bodies* of;
    size_t i;
    Measure::GeometryReport report;
    bool done = false;
  };
  std::vector<One> todo;
  size_t scans = 0;
  for (const Bodies& b : m_bodies)
    for (size_t i = 0; i < b.bodies.size(); ++i) {
      const Body& body = b.bodies[i];
      if (!body.IsMesh()) {
        todo.push_back({&b, i, {}});
        continue;
      }
      scans++;
      const mesh::TriMesh& tm = *body.mesh;
      if (tm.nonManifoldEdges == 0 && tm.flippedEdges == 0)
        continue;
      CheckModelItem it = PartItem(b.part);
      it.body = b.index[i];
      it.what = b.part.name + " / " + body.name;
      Found("geometry_invalid", b.part.name,
            "mesh body '" + body.name + "' in '" + b.part.name + "' has " +
                std::to_string(tm.nonManifoldEdges) +
                " edges on three or more triangles and " +
                std::to_string(tm.flippedEdges) + " facing opposite ways",
            it);
    }
  Measure::GeometryChecks checks;
  checks.tolerances = true;
  parallel::For(todo.size(), [&](size_t k) {
    if (m_cancel.load() || Left() <= 0.0)
      return;
    todo[k].report =
        Measure::CheckGeometry(todo[k].of->bodies[todo[k].i].shape, checks);
    todo[k].done = true;
  });
  size_t left = 0;
  for (const One& o : todo) {
    if (!o.done) {
      left++;
      continue;
    }
    const Placed& p = o.of->part;
    const Body& body = o.of->bodies[o.i];
    CheckModelItem it = PartItem(p);
    it.body = o.of->index[o.i];
    it.what = p.name + " / " + body.name;
    if (!o.report.valid) {
      std::string why;
      for (const std::string& r : o.report.reasons)
        why += (why.empty() ? ": " : ", ") + r;
      Found("geometry_invalid", p.name,
            "body '" + body.name + "' in '" + p.name +
                "' is not a valid solid" + why,
            it);
    } else if (!o.report.loose.empty()) {
      const Measure::LooseTolerance& l = o.report.loose.front();
      it.at_mm = {l.atMm.x, l.atMm.y, l.atMm.z};
      Found("loose_tolerance", p.name,
            "body '" + body.name + "' in '" + p.name + "' has a tolerance of " +
                Num(l.toleranceMm) + " mm that reaches a " + l.targetKind +
                " it does not bound",
            it, l.toleranceMm);
    }
  }
  Of(kGeometry).covered = BodyCount(todo.size() - left + scans) + " of " +
                          Plural(m_bodies.size(), "part");
  if (todo.empty() && scans == 0)
    Say(kGeometry, "could_not_run",
        "there is no body to check, which is not the same as a valid one");
  if (left > 0)
    Say(kGeometry, "partial",
        "the time ran out with " + BodyCount(left) + " left: deadline_s");
}

void Review::WorkContact() {
  for (asmquery::Leaf& l : m_leaves)
    asmquery::Bound(l);
  const LeafContact c =
      // None left is not no limit, which is what 0 means there.
      SweepLeaves(m_leaves, kNearMm, std::max(Left(), 1e-3), &m_cancel,
                  nullptr);
  const auto pairItem = [&](const LeafContact::Pair& p) {
    CheckModelItem it;
    it.what = m_leaves[p.a].label + " x " + m_leaves[p.b].label;
    it.a_ref = RefOf(m_leaves[p.a].chain);
    it.b_ref = RefOf(m_leaves[p.b].chain);
    return it;
  };
  const auto box = [](CheckModelItem& it, const glm::dvec3& lo,
                      const glm::dvec3& hi) {
    it.bbox_min_mm = {lo.x, lo.y, lo.z};
    it.bbox_max_mm = {hi.x, hi.y, hi.z};
  };
  for (const LeafContact::Pair& p : c.clashes) {
    CheckModelItem it = pairItem(p);
    it.volume_mm3 = p.volumeMm3;
    if (p.depthMm > 0.0)
      it.depth_mm = p.depthMm;
    if (p.volumeMm3 > 0.0) {
      it.at_mm = {p.atMm.x, p.atMm.y, p.atMm.z};
      box(it, p.loMm, p.hiMm);
    }
    // Eight of one screw in one plate are one fault.
    std::string x = m_leafPartName[p.a], y = m_leafPartName[p.b];
    if (y < x)
      std::swap(x, y);
    Found("clash", x + " x " + y,
          "'" + m_leaves[p.a].label + "' and '" + m_leaves[p.b].label +
              "' overlap by " + Num(p.volumeMm3) + " mm3" +
              (p.depthMm > 0.0 ? ", " + Num(p.depthMm) + " mm deep" : "") +
              (p.note.empty() ? "" : " (" + p.note + ")"),
          it, p.depthMm > 0.0 ? p.depthMm : std::cbrt(p.volumeMm3));
  }

  // Which pieces stand free. Joined by touch alone, by touch or a gap under
  // a millimetre, and by those or a mate: what each step joins is what the
  // finding says of the piece it leaves out.
  const size_t n = m_leaves.size();
  CheckState& st = Of(kContact);
  st.covered = Plural(n, "placed part") + ", " + Plural(c.pairs, "pair") +
               " within " + Num(kNearMm) + " mm, " + std::to_string(c.weighed) +
               " weighed exactly; " + Plural(c.close.size(), "gap") +
               " under " + Num(kNearMm) + " mm";
  std::string why;
  if (c.unchecked > 0)
    why = "the time ran out with " + Plural(c.unchecked, "pair") +
          " left (deadline_s), so what floats was not judged";
  if (!c.refused.empty())
    why += (why.empty() ? "" : "; ") + Plural(c.refused.size(), "pair") +
           " could not be weighed, the first '" +
           m_leaves[c.refused[0].a].label + "' and '" +
           m_leaves[c.refused[0].b].label + "': " + c.refused[0].note;
  if (!why.empty())
    Say(kContact, "partial", why);
  // A pair not looked at may be the one that touches.
  if (c.unchecked > 0)
    return;
  struct Union {
    std::vector<size_t> up;
    explicit Union(size_t k) : up(k) {
      for (size_t i = 0; i < k; ++i)
        up[i] = i;
    }
    size_t Find(size_t i) {
      while (up[i] != i)
        i = up[i] = up[up[i]];
      return i;
    }
    void Join(size_t a, size_t b) { up[Find(a)] = Find(b); }
  };
  Union touch(n);
  for (const auto* v : {&c.touching, &c.clashes})
    for (const LeafContact::Pair& p : *v)
      touch.Join(p.a, p.b);
  // A pair nothing could answer for may well touch.
  for (const LeafContact::Pair& p : c.refused)
    touch.Join(p.a, p.b);
  Union within = touch, held = touch;
  for (const LeafContact::Pair& p : c.close)
    within.Join(p.a, p.b);
  std::map<Chain, size_t> byChain;
  for (size_t i = 0; i < n; ++i)
    byChain.emplace(m_leaves[i].chain, i);
  for (const auto& [a, b] : m_links) {
    const std::vector<size_t> ua = asmquery::Under(m_leaves, a),
                              ub = asmquery::Under(m_leaves, b);
    if (!ua.empty() && !ub.empty())
      held.Join(ua.front(), ub.front());
  }
  std::map<size_t, std::vector<size_t>> pieces;
  for (size_t i = 0; i < n; ++i)
    if (m_leaves[i].bounded)
      pieces[touch.Find(i)].push_back(i);
  size_t main = 0, most = 0;
  for (const auto& [root, leaves] : pieces)
    if (leaves.size() > most) {
      most = leaves.size();
      main = root;
    }
  // What a mate or a gap joins is joined through whole pieces.
  std::map<size_t, const LeafContact::Pair*> closest;
  for (const LeafContact::Pair& p : c.close)
    for (size_t side : {p.a, p.b}) {
      const LeafContact::Pair*& at = closest[touch.Find(side)];
      if (touch.Find(p.a) != touch.Find(p.b) &&
          (at == nullptr || p.gapMm < at->gapMm))
        at = &p;
    }
  size_t free = 0;
  for (const auto& [root, leaves] : pieces) {
    if (root == main)
      continue;
    free++;
    std::string who = "'" + m_leaves[leaves.front()].label + "'";
    if (leaves.size() > 1)
      who += " with " + std::to_string(leaves.size() - 1) + " more";
    CheckModelItem it;
    it.what = m_leaves[leaves.front()].label;
    it.occurrence = RefOf(m_leaves[leaves.front()].chain);
    it.part = m_leafPartName[leaves.front()];
    it.part_id = m_leafPart[leaves.front()];
    if (leaves.size() > 1)
      it.count = leaves.size();
    glm::dvec3 lo = m_leaves[leaves.front()].lo,
               hi = m_leaves[leaves.front()].hi;
    for (size_t i : leaves) {
      lo = glm::min(lo, m_leaves[i].lo);
      hi = glm::max(hi, m_leaves[i].hi);
    }
    box(it, lo, hi);
    if (const auto at = closest.find(root);
        at != closest.end() && at->second != nullptr) {
      const LeafContact::Pair& p = *at->second;
      it.a_ref = RefOf(m_leaves[p.a].chain);
      it.b_ref = RefOf(m_leaves[p.b].chain);
      it.gap_mm = p.gapMm;
      Found("near_miss", who,
            who + " touches nothing: " + Num(p.gapMm) + " mm between '" +
                m_leaves[p.a].label + "' and '" + m_leaves[p.b].label + "'",
            it, -p.gapMm);
      continue;
    }
    const bool mated = held.Find(leaves.front()) == held.Find(main);
    // The neighbour it is nearest to, by the boxes and then the meshes.
    size_t other = n;
    double gap = std::numeric_limits<double>::infinity();
    size_t from = leaves.front();
    const std::set<size_t> mine(leaves.begin(), leaves.end());
    for (size_t i : leaves)
      for (size_t j = 0; j < n; ++j)
        if (!mine.contains(j)) {
          const double g = asmquery::BoxGap(m_leaves[i], m_leaves[j]);
          if (g < gap) {
            gap = g;
            from = i;
            other = j;
          }
        }
    std::string nearest;
    if (other < n && free <= 50) {
      const asmquery::Reach r =
          asmquery::Distance(m_leaves[from], m_leaves[other], /*exact=*/false);
      if (r.known) {
        it.gap_mm = r.distance;
        nearest =
            ", " + Num(r.distance) + " mm from '" + m_leaves[other].label + "'";
      }
    }
    if (!mated)
      for (size_t i : leaves)
        m_floating.insert(m_leaves[i].chain);
    Found(mated ? "mated_apart" : "floating_part", who,
          who +
              (mated ? " is placed by a mate and touches nothing"
                     : " touches nothing, and no mate reaches it") +
              nearest,
          it, static_cast<double>(leaves.size()));
  }
}

void Review::WorkBodies() {
  std::vector<const Bodies*> todo;
  for (const Bodies& b : m_bodies)
    if (b.pieces)
      todo.push_back(&b);
  if (todo.empty()) {
    if (!m_isAssembly)
      Say(kContact, "not_applicable",
          m_bodies.empty() ? "the part has no body"
          : m_bodies.front().bodies.size() > 1
              ? "it is printed: `print` judges its pieces"
              : "the part is one body");
    return;
  }
  std::vector<std::vector<std::vector<std::string>>> found(todo.size());
  parallel::For(todo.size(), [&](size_t i) {
    if (!m_cancel.load())
      found[i] = BodyComponentNames(todo[i]->bodies, 1e-3, kNearMm);
  });
  for (size_t i = 0; i < todo.size(); ++i) {
    if (found[i].size() < 2)
      continue;
    CheckModelItem it = PartItem(todo[i]->part);
    it.what = todo[i]->part.name;
    it.count = found[i].size();
    std::vector<std::string> loose;
    for (size_t k = 1; k < found[i].size(); ++k)
      loose.push_back(found[i][k].front());
    Found("floating_body", todo[i]->part.name,
          "'" + todo[i]->part.name + "' is " + std::to_string(found[i].size()) +
              " pieces that do not touch: " + Some(loose) +
              " apart from the rest",
          it, static_cast<double>(found[i].size()));
  }
  if (!m_isAssembly)
    Of(kContact).covered = BodyCount(todo.front()->bodies.size());
}

void Review::WorkAttachment() {
  attach::Report r;
  try {
    r = attach::Run(*m_attach, &m_cancel, nullptr);
  } catch (const attach::Cancelled&) {
    throw;
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string(e.what()) +
                             ". `ground` names what stands still");
  }
  Of(kAttachment).covered = Plural(r.checked, "part") + " to reach the ground";
  for (size_t i = 0; i < r.floating.size(); ++i) {
    const std::vector<size_t>& piece = r.floating[i];
    // Said already, and there it has a distance.
    if (std::all_of(piece.begin(), piece.end(), [&](size_t k) {
          return k < m_flatChains.size() &&
                 m_floating.contains(m_flatChains[k]);
        }))
      continue;
    CheckModelItem it;
    it.what = r.paths[piece.front()];
    if (piece.front() < m_flatChains.size())
      it.occurrence = RefOf(m_flatChains[piece.front()]);
    if (piece.size() > 1)
      it.count = piece.size();
    std::string line =
        i < r.pieceLines.size() ? r.pieceLines[i] : "'" + it.what + "'";
    Found("not_held", it.what, line, it, static_cast<double>(piece.size()));
  }
  for (const attach::Refusal& x : r.refused) {
    if (x.id != 0 && m_apart.contains(x.id))
      continue;
    CheckModelItem it;
    it.what = x.name;
    const bool joint =
        x.kind != attach::kHoldFastener && x.kind != attach::kHoldMate;
    if (x.id != 0)
      it.mate_id = x.id;
    if (x.gapMm)
      it.gap_mm = *x.gapMm;
    Found(joint ? "joint_apart" : "hold_refused", x.name,
          x.kind + " '" + x.name + "' holds nothing: " + x.why, it,
          x.gapMm.value_or(0.0));
  }
}

void Review::WorkPrint() {
  using printcheck::Status;
  size_t left = 0;
  for (const std::shared_ptr<Print>& job : m_prints) {
    if (m_cancel.load())
      return;
    if (Left() <= 0.0) {
      left++;
      continue;
    }
    const std::string& name = job->part.name;
    const ui::PrintCheckRun run = ui::RunPrintCheck(job->plan);
    const printcheck::Report& r = run.report;
    // A part modelled where it is used says nothing about how it is printed.
    const bool laid = job->plate || r.bed.status != Status::Fail;
    const auto body = [&](int i) {
      return i >= 0 && static_cast<size_t>(i) < job->bodies.size()
                 ? "'" + job->bodies[static_cast<size_t>(i)].name + "'"
                 : std::string("a body");
    };
    const auto say = [&](const std::string& text,
                         const printcheck::Where* where = nullptr) {
      CheckModelItem it = PartItem(job->part);
      it.what = name;
      if (where != nullptr && where->body >= 0) {
        it.body = static_cast<size_t>(
            run.bodyIndex[static_cast<size_t>(where->body)]);
        // Only on the part's own tab are its places the tab's.
        if (job->part.partId == m_ask.target)
          it.at_mm = {where->point.x, where->point.y, where->point.z};
      }
      Found("print_problem", name, "'" + name + "': " + text, it);
    };
    if (r.shells.status == Status::Fail)
      say(!r.shells.watertight ? "a shell is open, so it does not slice"
          : !r.shells.joined.empty()
              ? "bodies that should be separate print as one"
              : "prints as " +
                    Plural(static_cast<size_t>(r.shells.pieces), "piece") +
                    ", " + std::to_string(r.shells.expected) + " modelled");
    if (r.clearance.status == Status::Fail) {
      std::string pair;
      if (!r.clearance.pairs.empty())
        pair = " between " + body(r.clearance.pairs[0].a) + " and " +
               body(r.clearance.pairs[0].b);
      say("the gap" + pair + " is " +
          (r.clearance.minMm ? Num(*r.clearance.minMm) : "unknown") +
          " mm; this print needs " + Num(r.clearance.requiredMm) +
          " mm or it fuses");
    }
    if (r.chords.status == Status::Fail)
      say("its STL is " + Num(r.chords.deflectionMm) +
          " mm off the curve, more than the " + Num(r.chords.limitMm) +
          " mm its gap allows");
    if (r.flex.status == Status::Fail && !r.flex.members.empty())
      say("'" + r.flex.members[0].name +
              "' bends across its layers: " + Num(r.flex.members[0].acrossMPa) +
              " MPa against " + Num(r.flex.members[0].limitMPa),
          &r.flex.members[0].where);
    const glm::dvec3& over = r.bedFit.shortfallMm;
    if (r.bedFit.status == Status::Fail &&
        (over.x > 0.0 || over.y > 0.0 || over.z > 0.0))
      say("it is " + Num(r.bedFit.extentMm.x) + " x " +
          Num(r.bedFit.extentMm.y) + " x " + Num(r.bedFit.extentMm.z) +
          " mm, more than the printer's " + Num(r.bedFit.bedMm.x) + " x " +
          Num(r.bedFit.bedMm.y) + " x " + Num(r.bedFit.bedMm.z));
    else if (r.bedFit.status == Status::Fail && job->plate)
      say(r.bedFit.intrusions.empty()
              ? "it lies off the printer's bed"
              : body(r.bedFit.intrusions[0].body) +
                    " is off the bed or in a zone it keeps clear");
    if (!laid) {
      CheckModelItem it = PartItem(job->part);
      it.what = name;
      Found("print_position", name,
            "'" + name + "' is printed and stands " +
                Num(std::abs(r.bed.lowestMm)) +
                " mm off the bed, so its overhangs, bridges and footing "
                "were not judged",
            it);
      continue;
    }
    if (r.bed.status == Status::Fail)
      say("it does not lie on the bed: its lowest point is at " +
          Num(r.bed.lowestMm) + " mm");
    if (r.stacking.status == Status::Fail)
      say(!r.stacking.lifted.empty()
              ? "a piece starts " + Num(r.stacking.lifted[0].heightMm) +
                    " mm above the bed"
              : "two pieces lie over each other with " +
                    (r.stacking.pairs.empty()
                         ? std::string("too little")
                         : Num(r.stacking.pairs[0].minAirMm) + " mm of") +
                    " air",
          !r.stacking.lifted.empty()  ? &r.stacking.lifted[0].where
          : !r.stacking.pairs.empty() ? &r.stacking.pairs[0].where
                                      : nullptr);
    if (r.overhang.status == Status::Fail)
      say("overhang: " + Num(r.overhang.areaMm2) + " mm2 past " +
              Num(r.overhang.limitDeg) + " degrees, the worst " +
              Num(r.overhang.worstDeg),
          r.overhang.worst ? &*r.overhang.worst : nullptr);
    if (r.bridges.status == Status::Fail)
      say("a bridge of " + Num(r.bridges.worstSpanMm) + " mm, past " +
              Num(r.bridges.limitMm),
          r.bridges.faces.empty() ? nullptr : &r.bridges.faces[0].where);
    if (r.slender.status == Status::Fail && !r.slender.pieces.empty())
      say(body(r.slender.pieces[0].bodies.empty()
                   ? -1
                   : r.slender.pieces[0].bodies[0]) +
              " stands " + Num(r.slender.pieces[0].heightMm) +
              " mm tall on too little to stay up",
          &r.slender.pieces[0].where);
  }
  if (left > 0)
    Say(kPrint, left == m_prints.size() ? "not_checked" : "partial",
        "the time ran out with " + std::to_string(left) + " left: deadline_s");
}

// --- the machine
// -------------------------------------------------------------

bool Review::Step(ui::AppState& state) {
  const auto begun = Clock::now();
  if (m_phase == Phase::Start) {
    PlanSlow(state);
    m_phase = Phase::Slow;
  }
  if (m_phase == Phase::Slow) {
    while (!StepSlow(state))
      if (!m_inline)
        return false;
    m_phase = Phase::Read;
    m_stamp = 0;
  }
  if (m_phase == Phase::Read) {
    const uint64_t now = ui::ProjectStamp(state);
    if (m_stamp != now) {
      // The first time, or a model edited while it was being read: what was
      // read is of a document that is gone.
      if (m_stamp != 0 && ++m_restarts > 20)
        throw Refused("check_model: the model kept changing while it was "
                      "read; ask again when it stands still");
      m_stamp = now;
      m_tasks.clear();
      m_tasksTotal = m_tasksDone = 0;
      m_raws.clear();
      m_checks.clear();
      m_parts.clear();
      m_assemblies.clear();
      m_hasStandard = false;
      m_projectKinds.clear();
      m_literalFields = 0;
      m_copies.clear();
      m_leaves.clear();
      m_leafPart.clear();
      m_leafPartName.clear();
      m_links.clear();
      m_attach.reset();
      m_flatChains.clear();
      m_apart.clear();
      m_bodies.clear();
      m_prints.clear();
      m_solved.clear();
      m_routesUnsolved = 0;
      PlanSolves(state);
    }
    while (!m_tasks.empty()) {
      if (m_cancel.load())
        return true;
      const Task t = std::move(m_tasks.front());
      m_tasks.pop_front();
      const auto at = Clock::now();
      try {
        t.run(state);
      } catch (const std::exception& e) {
        Say(t.check, "could_not_run", e.what());
      }
      const double held = Since(at);
      if (held > 0.25)
        LOG_INFO("check_model: '{}' held the frame {:.2f} s", t.check, held);
      Of(t.check).seconds += held;
      m_tasksDone++;
      if (!m_inline && Since(begun) > kSliceS)
        return false;
    }
    Of(kLiterals).covered = Plural(m_literalFields, "typed number");
    Of(kFeatures).covered = Plural(m_parts.size(), "part");
    if (m_isAssembly && Of(kMates).covered == "0")
      Say(kMates, "not_applicable", "nothing here is mated");
    if (m_isAssembly && Of(kRoutes).covered == "0")
      Say(kRoutes, "not_applicable", "there is no hose, pipe or loom");
    if (m_routesUnsolved > 0)
      Say(kRoutes, "partial",
          Plural(m_routesUnsolved, "route") +
              " not solved since the project opened: set_active_part to the "
              "assembly that holds it solves them");
    if (m_references > 0)
      Of(kFeatures).covered +=
          " (" + Plural(m_references, "reference part") + " left out)";
    m_phase = Phase::Work;
    if (m_inline) {
      Work();
    } else {
      m_worker = std::thread([this] {
        ArmOccSignalHandlers();
        // Holds the checks before they run (tests only), so the smoke sees
        // the call wait off the frame and cancels it.
        int holdMs = 0;
        if (const char* ms = std::getenv("LOBOLE_TEST_CHECK_MODEL_MS"))
          holdMs = std::max(0, std::atoi(ms));
        for (int waited = 0; waited < holdMs && !m_cancel.load(); waited += 10)
          std::this_thread::sleep_for(std::chrono::milliseconds(10));
        Work();
        m_workDone.store(true);
      });
      return false;
    }
  }
  if (m_phase == Phase::Work) {
    if (!m_inline) {
      if (!m_workDone.load())
        return false;
      m_worker.join();
    }
    m_changed = ui::ProjectStamp(state) != m_stamp;
    m_seconds = Since(m_begun);
    m_phase = Phase::Done;
  }
  return true;
}

// --- the answer
// --------------------------------------------------------------

CheckModelAnswer Review::Answer() const {
  CheckModelAnswer out;
  // Like findings together: by code, then by what they are about, then --
  // when that is still many -- one for the whole code.
  std::map<size_t, std::map<std::string, std::vector<const Raw*>>> grouped;
  for (const Raw& r : m_raws)
    grouped[r.code][r.group].push_back(&r);
  std::map<std::string, size_t> perCheck;
  std::set<std::string> withError;
  out.counts = {0, 0, 0};
  for (auto& [code, groups] : grouped) {
    const Code& c = kCodes[code];
    std::vector<std::vector<const Raw*>> lists;
    for (auto& [_, v] : groups) {
      std::stable_sort(v.begin(), v.end(), [](const Raw* a, const Raw* b) {
        return a->rank > b->rank;
      });
      lists.push_back(v);
    }
    std::stable_sort(lists.begin(), lists.end(),
                     [](const auto& a, const auto& b) {
                       if (a.front()->rank != b.front()->rank)
                         return a.front()->rank > b.front()->rank;
                       return a.size() > b.size();
                     });
    size_t total = 0;
    for (const auto& v : lists)
      total += v.size();
    perCheck[c.check] += total;
    if (c.severity == Severity::Error)
      withError.insert(c.check);
    (c.severity == Severity::Error     ? out.counts.errors
     : c.severity == Severity::Warning ? out.counts.warnings
                                       : out.counts.notes) += total;
    const auto finding = [&](std::string message, size_t count) {
      CheckModelFinding f;
      f.severity = ToString(c.severity);
      f.code = c.code;
      f.check = c.check;
      f.message = std::move(message);
      f.count = count;
      f.fix = c.fix;
      return f;
    };
    const auto fill = [&](CheckModelFinding& f,
                          const std::vector<const Raw*>& from,
                          const std::vector<size_t>* counts) {
      for (size_t i = 0; i < from.size() && i < m_ask.maxItems; ++i) {
        f.items.push_back(from[i]->item);
        if (counts != nullptr && (*counts)[i] > 1) {
          // The item stands for its part's (or its pair's) others.
          if (from[i]->item.part)
            f.items.back().what = *from[i]->item.part;
          f.items.back().count = (*counts)[i];
        }
      }
      if (from.size() > f.items.size())
        f.more = from.size() - f.items.size();
    };
    // A note never takes a line for each part it is about.
    const size_t apart = c.severity == Severity::Note ? 1 : kApart;
    if (lists.size() <= apart) {
      for (const auto& v : lists) {
        CheckModelFinding f = finding(
            v.front()->message +
                (v.size() > 1 ? " -- and " + std::to_string(v.size() - 1) +
                                    " more like it"
                              : std::string()),
            v.size());
        fill(f, v, nullptr);
        out.findings.push_back(std::move(f));
      }
      continue;
    }
    std::vector<const Raw*> firsts;
    std::vector<size_t> counts;
    for (const auto& v : lists) {
      firsts.push_back(v.front());
      counts.push_back(v.size());
    }
    CheckModelFinding f = finding(std::to_string(total) + " " + c.many +
                                      ". The worst: " + firsts.front()->message,
                                  total);
    fill(f, firsts, &counts);
    out.findings.push_back(std::move(f));
  }

  receipt::Receipt rec;
  out.complete = true;
  for (const char* name : kChecks) {
    const auto it = m_checks.find(name);
    const CheckState st = it == m_checks.end() ? CheckState{} : it->second;
    CheckModelCheck row;
    row.check = name;
    row.findings = perCheck[name];
    row.status = !st.status.empty() ? st.status
                 : row.findings > 0 ? "found"
                 : st.ran           ? "passed"
                                    : "could_not_run";
    // Something was found although the check could not finish or apply:
    // never read as nothing to see.
    if (row.status == "not_applicable" && row.findings > 0)
      row.status = "found";
    if (!st.why.empty())
      row.why = st.why;
    else if (row.status == "could_not_run")
      row.why = "it did not run, and gave no reason: a fault in check_model";
    if (!st.covered.empty() && st.covered != "0")
      row.covered = st.covered;
    row.seconds = st.seconds;
    const bool open = row.status == "partial" || row.status == "not_checked" ||
                      row.status == "could_not_run";
    out.complete = out.complete && !open;
    const receipt::Oracle oracle{std::string("lobole/check_model/") + name,
                                 "1"};
    if (withError.contains(name))
      rec.Add(receipt::Claim(std::string(name) + ": no error", oracle,
                             receipt::Verdict::Fail));
    else if (open)
      rec.Unverifiable(std::string(name) + ": no error", oracle,
                       row.why.value_or(""));
    else if (row.status != "not_applicable")
      rec.Add(receipt::Claim(std::string(name) + ": no error", oracle,
                             receipt::Verdict::Pass));
    out.checks.push_back(std::move(row));
  }

  out.ok = out.counts.errors == 0;
  out.part = m_name;
  out.part_id = m_ask.target;
  out.type = m_isAssembly ? "assembly" : "part";
  out.seconds = m_seconds;
  if (m_changed)
    out.changed = true;
  std::vector<std::string> open;
  for (const CheckModelCheck& c : out.checks)
    if (c.status == "partial" || c.status == "not_checked" ||
        c.status == "could_not_run")
      open.push_back(c.check);
  out.summary = (m_raws.empty() ? std::string("nothing found")
                                : Plural(out.counts.errors, "error") + ", " +
                                      Plural(out.counts.warnings, "warning") +
                                      ", " + Plural(out.counts.notes, "note")) +
                " in '" + m_name + "'" +
                (open.empty() ? std::string() : "; not fully checked: " + [&] {
                  std::string s;
                  for (const std::string& o : open)
                    s += (s.empty() ? "" : ", ") + o;
                  return s;
                }());
  if (m_changed)
    out.summary += "; the model changed meanwhile, so check again";

  out.to_look_at = {
      {"it looks like the thing it is", "render_sheet, then screenshot close "
                                        "up beside a photograph"},
      {"the mass and its centre are plausible for the object",
       "mass_properties"},
      {"what the design is for is stated, with a source",
       "add_requirement; list_requirements"},
  };
  if (m_isAssembly) {
    out.to_look_at.push_back(
        {"every fastened pair touches, and every clearance is the one meant",
         "interference {a, b}, or a contact or clearance requirement"});
    out.to_look_at.push_back(
        {"bought parts show their real shape, hoses end on their fittings, "
         "and each system is a sub-assembly of its own",
         "screenshot each system; set_section through a hose or a tank"});
    out.to_look_at.push_back(
        {"every loaded structure has a study for each direction it is loaded",
         "list_studies"});
  }
  out.receipt = ReceiptOf(rec);
  return out;
}

// --- the request
// -------------------------------------------------------------

Ask ReadAsk(ui::AppState& state, const RpcParams& p) {
  Ask ask;
  size_t slot = 0;
  if (p.contains("part")) {
    slot = ResolveSlotIndex(state, p.at("part"));
  } else {
    if (state.activePart < 0 ||
        static_cast<size_t>(state.activePart) >= state.parts.size())
      throw std::runtime_error("check_model: nothing is open");
    slot = static_cast<size_t>(state.activePart);
  }
  const ui::PartSlot& s = state.parts[slot];
  if (s.kind != ui::DocKind::Part && s.kind != ui::DocKind::Assembly) {
    const char* instead = s.kind == ui::DocKind::Drawing ? "check_drawing"
                          : s.kind == ui::DocKind::Job   ? "cam_verify"
                                                         : "check_study";
    throw std::runtime_error(
        "check_model checks a part or an assembly, and '" + s.name +
        "' is neither: name one with `part` (list_parts), or use " + instead +
        " for this tab");
  }
  ask.target = s.id;
  ask.ground = GroundRefs(p, "check_model"); // rpc-params: ground
  if (!ask.ground.empty() && s.kind != ui::DocKind::Assembly)
    throw std::runtime_error("check_model: `ground` is an assembly's, and '" +
                             s.name + "' is a part");
  if (p.contains("deadline_s")) {
    const json& v = p.at("deadline_s");
    if (!v.is_number() || !(v.get<double>() > 0.0) || v.get<double>() > 3600.0)
      throw std::runtime_error("check_model: deadline_s is a number of seconds "
                               "above 0 and up to 3600, not " +
                               v.dump());
    ask.deadlineS = v.get<double>();
  }
  if (p.contains("max_items"))
    ask.maxItems = static_cast<size_t>(
        IntParam(p.at("max_items"), "check_model: max_items", 1, 100000));
  if (p.contains("run")) {
    const json& v = p.at("run");
    if (!v.is_array())
      throw std::runtime_error("check_model: `run` is a list of fasteners, "
                               "motion, studies; not " +
                               v.dump());
    for (const json& e : v) {
      const std::string w = e.is_string() ? e.get<std::string>() : e.dump();
      if (w == kFasteners)
        ask.fasteners = true;
      else if (w == kMotion)
        ask.motion = true;
      else if (w == kStudies)
        ask.studies = true;
      else
        throw std::runtime_error("check_model: `run` takes fasteners, motion "
                                 "and studies, not '" +
                                 w + "'");
    }
    if ((ask.fasteners || ask.motion || ask.studies) &&
        static_cast<int>(slot) != state.activePart)
      throw std::runtime_error(
          "check_model: `run` runs on the tab in front, and '" + s.name +
          "' is not: set_active_part there first");
  }
  return ask;
}

struct Running {
  std::unique_ptr<Review> review;
  std::string error;
  bool done = false;
};

class CheckModelWait : public Parking {
public:
  CheckModelWait(uint64_t job, std::shared_ptr<Running> run)
      : m_job(job), m_run(std::move(run)) {}
  Next Poll(ui::AppState& state, const RpcParams& p, json& answer) override {
    if (!m_run->done && ui::FindBackgroundJobById(state, m_job) != nullptr)
      return Next::Wait;
    // Read as the handler reads them, so the server finds no unknown key.
    for (const char* key : {"part", "ground", "deadline_s", "max_items", "run"})
      (void)p.contains(key);
    if (!m_run->error.empty())
      throw std::runtime_error(m_run->error);
    if (!m_run->done)
      throw std::runtime_error("check_model was cancelled");
    const CheckModelAnswer found = m_run->review->Answer();
    answer = remote::Answer(found);
    return Next::Answer;
  }
  [[nodiscard]] std::string Waiting(const ui::AppState&) const override {
    return "the model's checks";
  }

private:
  uint64_t m_job;
  std::shared_ptr<Running> m_run;
};

constexpr MethodDoc CheckModelMethods[] = {
    {"check_model",
     "The review checklist in one call, on the tab in front or the part or "
     "assembly `part` names (it is not brought forward): what is wrong, "
     "worst first (docs/inspect/README.md#checking-a-whole-model). An "
     "assembly is checked over its whole tree. {ok: no error, complete: "
     "nothing left unchecked, summary, counts, findings: [{severity: error | "
     "warning | note, code, check, message, count, items: [{what, and the "
     "ids to act on: part_id, feature_id, occurrence, a_ref, b_ref, mate_id, "
     "requirement_id, at_mm, ...}], more?, fix: the next call}], checks: "
     "[{check, status: passed | found | partial | not_checked | "
     "not_applicable | could_not_run, why?, covered?, seconds}], to_look_at: "
     "what needs eyes, receipt}. Findings of one kind come as one with a "
     "`count`; `max_items` (10) is how many of them are listed. It runs off "
     "the frame as a `check_model` job; `deadline_s` (120) stops the "
     "geometry checks and says what was left. The slow ones run only when "
     "`run` names them: fasteners (holds the app while it runs), motion and "
     "studies (each study that has no current result is run and its result "
     "kept, as run_motion_study and run_study do; the tab in front only). "
     "Requirements are read as they stand, not measured: "
     "check_requirements measures. `ground`: as check_attachment's",
     "part?:any, ground?:any[], deadline_s?:number, max_items?:int, "
     "run?:string[]",
     remote::ReadOnly, remote::Returns<CheckModelAnswer>()},
};

} // namespace

std::span<const MethodDoc> CheckModelMethodDocs() { return CheckModelMethods; }

std::optional<json> HandleCheckModelRpc(ui::AppState& state,
                                        const std::string& m,
                                        const RpcParams& p) {
  if (m == "check_model") {
    Review review(ReadAsk(state, p), /*inlineRun=*/true, state.rpcConnection);
    while (!review.Step(state)) {
    }
    const CheckModelAnswer found = review.Answer();
    return remote::Answer(found);
  }
  return std::nullopt;
}

std::unique_ptr<Parking> ParkCheckModelRequest(ui::AppState& state,
                                               const std::string& method,
                                               const RpcParams& params) {
  if (method != "check_model")
    return nullptr;
  auto run = std::make_shared<Running>();
  try {
    Ask ask = ReadAsk(state, params);
    if (!params.UnknownKeys().empty())
      return nullptr; // refused by the server, against what was read
    run->review =
        std::make_unique<Review>(std::move(ask), false, state.rpcConnection);
  } catch (const std::exception&) {
    return nullptr; // the handler refuses it, in its own words
  }
  auto job = std::make_unique<ui::BackgroundJob>();
  job->kind = "check_model";
  job->label = "Checking the model";
  job->cancellable = true;
  job->owner = state.rpcConnection;
  job->started = Clock::now();
  job->fraction.store(0.0);
  ui::BackgroundJob* raw = job.get();
  // `finish` is the job, stepped once a frame: the worker it starts is the
  // review's, joined before it returns true or when the review goes.
  job->finish = [run, raw](ui::AppState& s) {
    if (raw->cancel.load()) {
      run->review->Cancel(s);
      run->error = "check_model was cancelled";
    }
    try {
      if (!run->review->Step(s)) {
        raw->fraction.store(run->review->Fraction());
        return false;
      }
    } catch (const std::exception& e) {
      if (run->error.empty())
        run->error = e.what();
      raw->error = run->error;
    }
    run->done = true;
    raw->fraction.store(1.0);
    return true;
  };
  job->done.store(true);
  const uint64_t id = ui::StartBackgroundJob(state, std::move(job)).id;
  return std::make_unique<CheckModelWait>(id, std::move(run));
}

} // namespace remote
