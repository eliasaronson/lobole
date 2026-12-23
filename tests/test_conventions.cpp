// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// Conventions the codebase relies on, checked against the source itself.
//
// These exist because the alternative is a comment, and comments do not fail
// the build. Every rule here was written after the same bug class arrived a
// second time:
//
//   - kFeatureTypes said "Keep in lockstep with the FeatureFromJson chain
//     below" and nothing enforced it, so a type could load fine and be
//     invisible to `describe`. That one is now enforced at runtime by
//     FeatureFromJson itself (test_serialization.cpp).
//
//   - Six string-to-enum parsers silently substituted a default where eight
//     others threw. A drawing's A2 sheet loaded as A4; add_mate(type:
//     "revolut") produced a RIGID joint that solved perfectly well with the
//     wrong degrees of freedom. Two of the six had ALREADY been fixed for
//     exactly this reason years apart, which is what makes a scanning test
//     worth its ugliness: the sweep stopped early and nothing noticed.
//
//   - A seventh, MaterialLibrary::FromSlug, went on substituting for another
//     year after that sweep — it was named FromSlug, and the scan below keys
//     off the name. An unknown material became DEFAULT, an ALUMINIUM
//     appearance carrying density 0. It is MaterialTypeFromString now, and
//     the patterns below accept a `Class::` qualifier and decl-specifiers so
//     a member parser cannot hide from them the way it did.
//
// A source-scanning test is a blunt instrument, so it is deliberately narrow:
// one clearly-named family (`*FromString`), two mechanical properties. It
// catches the NEXT parser someone adds, which no amount of fixing the current
// ones can do — provided it is NAMED into the family, which is the one way
// FromSlug escaped. A new string-to-enum parser goes in as `*FromString`.

#include "MallocPerturb.h"
#include "TestPaths.h"
#include "common/RuntimePaths.h"
#include "core/cam/CamNames.h"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <regex>
#include <set>
#include <sstream>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {

struct SourceFile {
  fs::path path;
  std::string text;
};

std::vector<SourceFile> SourcesUnder(const std::string& subdir,
                                     const std::string& ext) {
  std::vector<SourceFile> out;
  const fs::path root = fs::path(TestSourceDir()) / subdir;
  REQUIRE(fs::exists(root));
  for (const auto& e : fs::recursive_directory_iterator(root)) {
    if (!e.is_regular_file() || e.path().extension() != ext)
      continue;
    if (e.path().string().find("thirdparty") != std::string::npos)
      continue;
    std::ifstream f(e.path());
    std::stringstream ss;
    ss << f.rdbuf();
    out.push_back({e.path(), ss.str()});
  }
  REQUIRE(!out.empty());
  return out;
}

std::string Relative(const fs::path& p) {
  return fs::relative(p, fs::path(TestSourceDir())).string();
}

} // namespace

TEST_CASE("every bool *FromString parser is [[nodiscard]]", "[convention]") {
  // A parser that reports failure through its return value is useless if the
  // caller can drop it silently, which is exactly what SheetFromJson and
  // StudyFromJson did. [[nodiscard]] moves that from "spot it in review" to
  // "the compiler says so".
  const std::regex decl(
      R"((\[\[nodiscard\]\]\s*)?(?:static\s+|inline\s+|virtual\s+)*bool\s+([\w:]*FromString)\s*\()");
  std::vector<std::string> unmarked;
  for (const SourceFile& f : SourcesUnder("src", ".h")) {
    for (std::sregex_iterator it(f.text.begin(), f.text.end(), decl), end;
         it != end; ++it) {
      if ((*it)[1].matched)
        continue;
      unmarked.push_back(Relative(f.path) + ": " + (*it)[2].str());
    }
  }
  INFO("mark these [[nodiscard]] — a dropped result is a silent wrong value:\n"
       << [&] {
            std::string s;
            for (const std::string& u : unmarked)
              s += "  " + u + "\n";
            return s;
          }());
  CHECK(unmarked.empty());
}

// An RPC parameter naming an occurrence reaches assembly::ResolvePath as a
// name, an id or a path it was given, never as JSON text: route_clip_sites
// passed a list of ids on as "[3]" and refused it as no such occurrence,
// though its row takes one. The text handed over is built within a few
// lines of the call; none of them may print JSON.
TEST_CASE("no RPC resolves an occurrence path from JSON text", "[convention]") {
  const std::regex call(R"(assembly::ResolvePath\()");
  std::vector<std::string> offenders;
  for (const SourceFile& f : SourcesUnder("src/remote", ".cpp")) {
    std::vector<std::string> lines;
    std::istringstream in(f.text);
    for (std::string l; std::getline(in, l);)
      lines.push_back(l);
    for (size_t i = 0; i < lines.size(); i++) {
      if (!std::regex_search(lines[i], call))
        continue;
      for (size_t k = i >= 3 ? i - 3 : 0; k <= i; k++)
        if (lines[k].find(": ") != std::string::npos &&
            lines[k].find(".dump()") != std::string::npos &&
            lines[k].find("is_string()") != std::string::npos)
          offenders.push_back(Relative(f.path) + ":" + std::to_string(k + 1));
    }
  }
  std::string where;
  for (const std::string& o : offenders)
    where += o + " ";
  INFO("pass a name, an id or a path; refuse anything else, naming them: "
       << where);
  CHECK(offenders.empty());
}

TEST_CASE("an enum-returning *FromString parser has no silent fallback",
          "[convention]") {
  // The other shape of the same bug. MateTypeFromString returned MateType
  // directly and ended `return MateType::Fastened; // default / "fastened"`,
  // so ANY unrecognised string became a rigid joint — there was no bool for a
  // caller to check even if it wanted to. A parser that cannot report failure
  // must therefore throw.
  // std::multiline, or `^` only anchors at the start of the whole FILE — the
  // first version of this test silently matched nothing and passed against
  // the very bug it was written for. Sabotage said so.
  const std::regex def(
      R"(^([A-Za-z_][\w:]*)\s+([\w:]*FromString)\s*\(([^)]*)\)\s*\{)",
      std::regex_constants::ECMAScript | std::regex_constants::multiline);
  std::vector<std::string> silent;
  for (const SourceFile& f : SourcesUnder("src", ".cpp")) {
    for (std::sregex_iterator it(f.text.begin(), f.text.end(), def), end;
         it != end; ++it) {
      const std::string ret = (*it)[1].str();
      if (ret == "bool" || ret == "std::string" || ret == "const")
        continue; // bool reports failure; string parsers are not enums
      const size_t bodyStart = static_cast<size_t>(it->position()) +
                               static_cast<size_t>(it->length());
      const size_t bodyEnd = f.text.find("\n}\n", bodyStart);
      const std::string body = f.text.substr(
          bodyStart, bodyEnd == std::string::npos ? std::string::npos
                                                  : bodyEnd - bodyStart);
      if (body.find("throw ") != std::string::npos)
        continue;
      silent.push_back(Relative(f.path) + ": " + ret + " " + (*it)[2].str());
    }
  }
  INFO("these return an enum with no way to report an unrecognised string, "
       "and do not throw:\n"
       << [&] {
            std::string s;
            for (const std::string& u : silent)
              s += "  " + u + "\n";
            return s;
          }());
  CHECK(silent.empty());
}

TEST_CASE("no numeric field in src/ui bypasses ui::ExprInput", "[convention]") {
  // A raw ImGui::DragFloat/InputInt/... takes a number and CANNOT take an
  // expression — and worse, ImGui's own Ctrl+click text entry runs a bare
  // sscanf on whatever is typed. "10/2" reads as 10 and commits, silently:
  // the same plausible-wrong-value shape as the enum parsers above, in the
  // GUI instead of a parser. Thirty-two fields were like this
  // (docs/ui/numeric-input.md#the-widgets), CAM's entire panel among them.
  //
  // ui::ExprInput's wrappers are drop-ins with the same signatures, so the
  // fix for anything this catches is to add the Expr prefix and pass state.
  const std::regex raw(
      R"(ImGui::(Drag|Input)(Float|Double|Int|Scalar)[234N]?\s*\()");
  std::vector<std::string> offenders;
  for (const std::string& ext : {".cpp", ".h"}) {
    for (const SourceFile& f : SourcesUnder("src/ui", ext)) {
      // ExprInput.cpp is where the wrappers call ImGui; that is the point.
      if (f.path.filename() == "ExprInput.cpp")
        continue;
      std::istringstream lines(f.text);
      std::string line;
      int n = 0;
      while (std::getline(lines, line)) {
        n++;
        if (line.find("//") != std::string::npos &&
            line.find("//") < line.find("ImGui::"))
          continue; // a comment showing the old spelling
        if (std::regex_search(line, raw))
          offenders.push_back(Relative(f.path) + ":" + std::to_string(n));
      }
    }
  }
  INFO("use ui::ExprInput's wrapper instead — a raw one accepts \"10/2\" as "
       "10:\n"
       << [&] {
            std::string s;
            for (const std::string& o : offenders)
              s += "  " + o + "\n";
            return s;
          }());
  CHECK(offenders.empty());
}

TEST_CASE("a placed part is read in the configuration it is placed in",
          "[convention][configuration]") {
  // PartDocById(occ.partId) is the part in its ACTIVE configuration,
  // whatever the placement asked for: a rook placed from the piece part
  // measured, picked and weighed as a pawn. Reading a placed part's geometry
  // goes through ui::OccurrencePartDoc / MeshPartDoc / FlatInstance::part
  // (docs/assemblies/README.md#configurations-per-placement). A read that
  // means the live document -- whether it exists, a stamp that covers every
  // configuration -- says so with "the live part" on the line above.
  const std::regex byOwnId(
      R"(PartDocById\([^,]+,\s*[A-Za-z_]+(\.|->)partId\))");
  std::vector<std::string> offenders;
  for (const std::string& ext : {".cpp", ".h"}) {
    for (const SourceFile& f : SourcesUnder("src", ext)) {
      std::istringstream lines(f.text);
      std::string line, previous;
      int n = 0;
      while (std::getline(lines, line)) {
        n++;
        if (std::regex_search(line, byOwnId) &&
            previous.find("the live part") == std::string::npos &&
            line.find("the live part") == std::string::npos)
          offenders.push_back(Relative(f.path) + ":" + std::to_string(n));
        previous = line;
      }
    }
  }
  INFO("read a placed part through ui::OccurrencePartDoc (its "
       "configuration), or say \"the live part\" above the line:\n"
       << [&] {
            std::string s;
            for (const std::string& o : offenders)
              s += "  " + o + "\n";
            return s;
          }());
  CHECK(offenders.empty());
}

TEST_CASE("no bare degree/radian conversion outside core/Angles.h",
          "[convention]") {
  // The same shape as the world up-axis before core/Conventions.h: a constant
  // every subsystem retyped, so no two agreed and nothing could tell. There
  // were FOUR definitions of the deg/rad factor (Expression.cpp,
  // SerializeFeatures.cpp, RemoteAssembly.cpp, RemoteMotion.cpp) and eleven
  // more sites spelling `180.0 / M_PI` inline.
  //
  // That matters more here than tidiness, because the boundary those literals
  // sit on is where every angle bug this project shipped actually lived —
  // set_mate's 60 radians, the arc's `end_angle: 90`, pattern's per-step
  // radians documented as a total sweep in degrees. A conversion routed
  // through angles::ToRadians/ToDegrees says which direction it goes at the
  // call site; `* 180.0 / M_PI` does not, and reads the same either way.
  //
  // glm::radians/glm::degrees are FINE and deliberately not matched: they
  // name their direction too. This catches the hand-rolled spelling only.
  const std::regex bare(R"((180(\.0)?f?\s*[*/]\s*(M_PI|3\.14[0-9]*))|)"
                        R"(((M_PI|3\.14[0-9]*)\s*[*/]\s*180(\.0)?f?)|)"
                        R"((57\.29577951)|(0\.01745329))");
  std::vector<std::string> offenders;
  for (const std::string& ext : {".cpp", ".h"}) {
    for (const SourceFile& f : SourcesUnder("src", ext)) {
      // Where the factor is DEFINED; that is the point.
      if (f.path.filename() == "Angles.h")
        continue;
      std::istringstream lines(f.text);
      std::string line;
      int n = 0;
      while (std::getline(lines, line)) {
        n++;
        const size_t slashes = line.find("//");
        if (slashes != std::string::npos && slashes < 4)
          continue; // a comment quoting the old spelling
        if (std::regex_search(line, bare))
          offenders.push_back(Relative(f.path) + ":" + std::to_string(n));
      }
    }
  }
  INFO("use angles::ToRadians / angles::ToDegrees (core/Angles.h) — a bare "
       "factor does not say which way it converts:\n"
       << [&] {
            std::string s;
            for (const std::string& o : offenders)
              s += "  " + o + "\n";
            return s;
          }());
  CHECK(offenders.empty());
}

TEST_CASE("the RPC's op-type list matches the table", "[convention]") {
  // `add_cam_op`'s row spells the op types out for the agent reading it --
  // "profile|pocket|face|drill|adaptive|edge_round" -- because a row that
  // says "one of the types below" helps nobody. A MethodDoc row is a compile
  // -time literal, so it cannot call OpTypeNameList(); this is what keeps the
  // two from drifting. Adding a type without touching the row leaves the
  // agent-facing documentation quietly wrong about what it may ask for.
  const fs::path path = fs::path(TestSourceDir()) / "src/remote/RemoteCam.cpp";
  std::ifstream f(path);
  REQUIRE(f.good());
  std::stringstream ss;
  ss << f.rdbuf();
  std::string src = ss.str();

  // Join adjacent string literals before searching. The row is one logical
  // string that clang-format wraps across source lines, so a grep of the raw
  // text would fail on the line break rather than on the content -- which is
  // the gate crying wolf about its own formatting.
  src = std::regex_replace(src, std::regex("\"[ \t\r\n]*\""), "");

  std::string expected;
  for (const cam::OpTypeRow& row : cam::OpTypes())
    expected += (expected.empty() ? "" : "|") + std::string(row.name);
  INFO("expected the row to spell: " << expected);
  CHECK(src.find(expected) != std::string::npos);
}

TEST_CASE("the adaptive key covers every field the pass reads",
          "[convention]") {
  // docs/ui/long-operations.md#cam-toolpath-passes: an adaptive pass runs on a
  // worker from a COPY of its inputs and its result is cached by a hash of
  // them. The one drift that design is exposed to is a new
  // `setup.`/`op.`/`tool.` read inside CamAdaptive.cpp that the key does not
  // know about — the cache would then answer a changed pass with the old moves,
  // which is a wrong toolpath that looks right. Invisible in review, so checked
  // here: every such field read anywhere in the file appears inside
  // AdaptiveKey.
  const fs::path path =
      fs::path(TestSourceDir()) / "src/core/cam/CamAdaptive.cpp";
  std::ifstream f(path);
  REQUIRE(f.good());
  std::stringstream ss;
  ss << f.rdbuf();
  const std::string text = ss.str();

  const size_t keyAt = text.find("uint64_t AdaptiveKey(");
  REQUIRE(keyAt != std::string::npos);
  const size_t keyEnd = text.find("\n}\n", keyAt);
  REQUIRE(keyEnd != std::string::npos);
  const std::string key = text.substr(keyAt, keyEnd - keyAt);

  const std::regex read(R"(\b(setup|op|tool)\.([A-Za-z_][A-Za-z0-9_]*)\b)");
  std::set<std::string> everywhere, inKey;
  for (auto it = std::sregex_iterator(text.begin(), text.end(), read);
       it != std::sregex_iterator(); ++it)
    everywhere.insert((*it)[1].str() + "." + (*it)[2].str());
  for (auto it = std::sregex_iterator(key.begin(), key.end(), read);
       it != std::sregex_iterator(); ++it)
    inKey.insert((*it)[1].str() + "." + (*it)[2].str());
  REQUIRE(inKey.size() >= 7); // the seven scalars the pass reads today

  std::vector<std::string> missing;
  for (const std::string& field : everywhere)
    if (!inKey.count(field))
      missing.push_back(field);
  INFO("CamAdaptive.cpp reads these and AdaptiveKey does not hash them:\n"
       << [&] {
            std::string s;
            for (const std::string& m : missing)
              s += "  " + m + "\n";
            return s;
          }());
  CHECK(missing.empty());
}

TEST_CASE("the surface key covers every field the pass reads", "[convention]") {
  // The twin of the adaptive gate above, for phase 5. A surfacing operation
  // now runs on a worker from a COPY of its inputs and its result is cached
  // by a hash of them, so the same drift applies: a `setup.`/`op.`/`tool.`
  // read inside the surfacing strategies that `SurfaceKey` does not know
  // about means the cache answers a changed operation with the old moves.
  //
  // Read against the SURFACING FUNCTIONS only (CamSurfaceStrategies.cpp) --
  // hashing the fields a profile reads would be a key that invalidates on
  // things surfacing never looks at.
  const fs::path strategies =
      fs::path(TestSourceDir()) / "src/core/cam/CamSurfaceStrategies.cpp";
  const fs::path surface =
      fs::path(TestSourceDir()) / "src/core/cam/CamSurface.cpp";
  const auto slurp = [](const fs::path& p) {
    std::ifstream f(p);
    REQUIRE(f.good());
    std::stringstream ss;
    ss << f.rdbuf();
    return ss.str();
  };
  const std::string text = slurp(strategies);
  const std::string keyText = slurp(surface);

  const size_t keyAt = keyText.find("uint64_t SurfaceKey(");
  REQUIRE(keyAt != std::string::npos);
  const size_t keyEnd = keyText.find("\n}\n", keyAt);
  REQUIRE(keyEnd != std::string::npos);
  const std::string key = keyText.substr(keyAt, keyEnd - keyAt);

  // The generators, from their signatures to the next one.
  std::string bodies;
  // ...and the grid a rotary pass is planned on, which reads the op.
  for (const char* fn :
       {"void GenerateSurface(const Setup& setup",
        "void GenerateRotarySurface(", "RotaryGrid RotaryPassGrid("}) {
    const size_t at = text.find(fn);
    REQUIRE(at != std::string::npos);
    const size_t end = text.find("\n}\n", at);
    REQUIRE(end != std::string::npos);
    bodies += text.substr(at, end - at);
  }

  const std::regex read(R"(\b(setup|op|tool)\.([A-Za-z_][A-Za-z0-9_]*)\b)");
  std::set<std::string> everywhere, inKey;
  for (auto it = std::sregex_iterator(bodies.begin(), bodies.end(), read);
       it != std::sregex_iterator(); ++it)
    everywhere.insert((*it)[1].str() + "." + (*it)[2].str());
  for (auto it = std::sregex_iterator(key.begin(), key.end(), read);
       it != std::sregex_iterator(); ++it)
    inKey.insert((*it)[1].str() + "." + (*it)[2].str());
  // The key hashes the op-field table whole (`OpFieldValues(op)`), so every
  // member the table names counts as hashed -- read from the table's own
  // source, the way this gate reads everything else.
  if (key.find("OpFieldValues(op)") != std::string::npos) {
    const std::string table =
        slurp(fs::path(TestSourceDir()) / "src/core/cam/CamOpFields.cpp");
    const std::regex member(R"(&Operation::([A-Za-z_][A-Za-z0-9_]*))");
    size_t named = 0;
    for (auto it = std::sregex_iterator(table.begin(), table.end(), member);
         it != std::sregex_iterator(); ++it, ++named)
      inKey.insert("op." + (*it)[1].str());
    REQUIRE(named >= 15); // or the table moved and this reads nothing
  }
  REQUIRE(inKey.size() >= 10);

  std::vector<std::string> missing;
  for (const std::string& field : everywhere)
    if (!inKey.count(field))
      missing.push_back(field);
  INFO("the surfacing generators read these and SurfaceKey does not hash "
       "them:\n"
       << [&] {
            std::string s;
            for (const std::string& m : missing)
              s += "  " + m + "\n";
            return s;
          }());
  CHECK(missing.empty());
}

TEST_CASE("the frame never waits for a drawing's projection", "[convention]") {
  // Switching to the pan/tilt head's drawing tab projected its three views
  // inside the click's frame and froze the app for 43.7 s; reopening the
  // project on that tab froze it again after the open modal closed
  // (docs/drawings/README.md#projection-off-the-frame). The GUI asks for an
  // update (RequestDrawingUpdate) and a `drawing` job projects; the waiting
  // form, UpdateDrawingRendersNow, is for the callers that may wait -- an
  // RPC in a batch or on --headless, a test -- and only DrawingActions.cpp,
  // where both live, may call it under src/ui. A call from a panel or a
  // command would look equally at home and hold the frame for minutes.
  std::vector<std::string> offenders;
  for (const SourceFile& f : SourcesUnder("src/ui", ".cpp")) {
    if (f.path.filename() == "DrawingActions.cpp")
      continue;
    if (f.text.find("UpdateDrawingRendersNow(") != std::string::npos)
      offenders.push_back(Relative(f.path));
  }
  INFO("Call RequestDrawingUpdate (or ReassembleDrawingViews) instead:\n"
       << [&] {
            std::string s;
            for (const std::string& o : offenders)
              s += "  " + o + " calls UpdateDrawingRendersNow\n";
            return s;
          }());
  CHECK(offenders.empty());
}

TEST_CASE("every long operation draws the one progress bar", "[convention]") {
  // A long operation's bar is ui::DrawJobProgress (src/ui/Widgets.h): the
  // same bar, the same overlay text and the same Cancel wherever the work
  // runs -- opening a project, a toolpath, a still, a drawing's projection
  // (docs/ui/long-operations.md#the-registry). The requirements panel grew a
  // bar of its own with no way to stop the check; a raw ImGui::ProgressBar
  // anywhere but the widget is how the next one would.
  std::vector<std::string> offenders;
  for (const char* dir : {"src/ui", "src/app", "src/remote"})
    for (const SourceFile& f : SourcesUnder(dir, ".cpp")) {
      if (f.path.filename() == "Widgets.cpp")
        continue; // the one place it belongs
      if (f.text.find("ImGui::ProgressBar(") != std::string::npos)
        offenders.push_back(Relative(f.path));
    }
  INFO("Draw it with ui::DrawJobProgress:\n"
       << [&] {
            std::string s;
            for (const std::string& o : offenders)
              s += "  " + o + " calls ImGui::ProgressBar\n";
            return s;
          }());
  CHECK(offenders.empty());
}

TEST_CASE("a background job is polled by the loop, never by a panel",
          "[convention]") {
  // Whether a long-running operation can FINISH must not depend on which
  // panel is open. It used to, twice (docs/ui/long-operations.md#the-registry):
  //
  //   PollSync was called inside `if (ImGui::TreeNode("Sharing"))`, so
  //   collapsing that section during a push meant nothing ever joined the
  //   worker — the operation finished and the app never found out.
  //
  //   PollTopologyRun/PollStudyRun were called from DrawTopoResults, drawn
  //   only in Simulation mode, so leaving that mode stranded a finished solve.
  //   An RPC client still reaped it, which is why it survived every scripted
  //   test and only bit a person clicking.
  //
  // Both are the same mistake and it is invisible in review — a poll call
  // looks equally at home in a draw function. So it is checked here rather
  // than remembered: the joins live in ui/BackgroundJobs.cpp, which the three
  // loops call once each, and nothing under src/ui may call them directly.
  //
  // The REMOTE layer is deliberately exempt: a handler must apply a finished
  // result before it answers a question about it, so it polls on the way in.
  // (PollSync, PollTopologyRun, PollStudyRun and PollImport left the list
  // 2026-09-02: those jobs moved onto the registry — A3 phases 2-4 — and
  // have no join of their own to misplace. The registry's own reap is
  // ReapBackgroundJobs, which the REMOTE layer may also call.)
  const std::vector<std::string> joins = {"PumpRenderJob",
                                          "ReapBackgroundJobs"};
  std::vector<std::string> offenders;
  for (const SourceFile& f : SourcesUnder("src/ui", ".cpp")) {
    if (f.path.filename() == "BackgroundJobs.cpp")
      continue; // the one place they belong
    for (const std::string& join : joins) {
      // The definition itself is not a call: skip the file that defines it.
      const std::string definition = "void " + join + "(";
      if (f.text.find(definition) != std::string::npos)
        continue;
      if (f.text.find(join + "(") != std::string::npos)
        offenders.push_back(Relative(f.path) + " calls " + join);
    }
  }
  INFO("Poll these from ui::PollBackgroundJobs, which every loop already "
       "calls, not from a draw function that may not run:\n"
       << [&] {
            std::string s;
            for (const std::string& o : offenders)
              s += "  " + o + "\n";
            return s;
          }());
  CHECK(offenders.empty());
}

TEST_CASE("every tool-session sentinel is in the registry", "[convention]") {
  // A pick slot for a non-feature tool used to answer two questions in two
  // files — routing in SlotPickClicked, liveness in ViewportInput's per-frame
  // chain — with nothing joining them. Missing from the SECOND, a session is
  // disarmed the same frame it is armed: no error, no log, no assertion, the
  // tool just ignores every click. That is what the fastener session did, and
  // diagnosing it cost a round because the symptom names nothing.
  //
  // One table answers both now. This gate is the thing that keeps a fifth
  // session from being half-registered — the same move, and the same reason,
  // as the scene-renderer registry below.
  const auto read = [](const char* rel) {
    std::ifstream f(fs::path(TestSourceDir()) / rel);
    std::stringstream ss;
    ss << f.rdbuf();
    return ss.str();
  };
  const std::string header = read("src/ui/FeatureEditor.h");
  const std::string impl = read("src/ui/FeatureEditor.cpp");
  REQUIRE(!header.empty());
  REQUIRE(!impl.empty());

  // Every sentinel the header declares...
  std::vector<std::string> sentinels;
  for (size_t at = header.find("inline constexpr uint64_t k");
       at != std::string::npos;
       at = header.find("inline constexpr uint64_t k", at + 1)) {
    const size_t nameAt = at + std::strlen("inline constexpr uint64_t ");
    const size_t nameEnd = header.find(' ', nameAt);
    if (nameEnd == std::string::npos)
      continue;
    const std::string name = header.substr(nameAt, nameEnd - nameAt);
    if (name.size() > 4 && name.compare(name.size() - 4, 4, "Slot") == 0)
      sentinels.push_back(name);
  }
  INFO("sentinels found: " << sentinels.size());
  REQUIRE(sentinels.size() >= 4); // mate, section, cam, fastener

  // ...appears in the one table that routes AND validates it.
  const size_t at = impl.find("const ToolSession kToolSessions[]");
  REQUIRE(at != std::string::npos);
  const size_t end = impl.find("\n};", at);
  REQUIRE(end != std::string::npos);
  const std::string table = impl.substr(at, end - at);
  for (const std::string& name : sentinels) {
    INFO(name << " is declared in FeatureEditor.h but missing from "
                 "kToolSessions — its tool will ignore every click, silently");
    CHECK(table.find(name) != std::string::npos);
  }

  // And nothing hand-rolls the chain the table replaced.
  const std::string viewport = read("src/ui/ViewportInput.cpp");
  REQUIRE(!viewport.empty());
  INFO("ViewportInput should ask ToolSessionFor, not compare sentinels itself");
  CHECK(viewport.find("ToolSessionFor(") != std::string::npos);
  for (const std::string& name : sentinels) {
    INFO(name << " is compared directly in ViewportInput.cpp — that is the "
                 "second chain this registry exists to remove");
    CHECK(viewport.find("== " + name) == std::string::npos);
  }
}

// --- The owner table (docs/rendering/README.md#rebuilding-the-device) ------

namespace {

std::string ReadSource(const std::string& rel) {
  std::ifstream f(fs::path(TestSourceDir()) / rel);
  REQUIRE(f.good());
  std::stringstream ss;
  ss << f.rdbuf();
  return ss.str();
}

// The code of `text`, with // and /* */ comments blanked (newlines kept, so
// line numbers survive). String literals are left: none of the patterns
// below can be spelled inside one by accident that matters.
std::string CodeOnly(const std::string& text) {
  std::string out = text;
  bool inLine = false, inBlock = false, inString = false;
  for (size_t i = 0; i < out.size(); ++i) {
    const char c = out[i], n = i + 1 < out.size() ? out[i + 1] : '\0';
    if (inLine) {
      if (c == '\n')
        inLine = false;
      else
        out[i] = ' ';
    } else if (inBlock) {
      if (c == '*' && n == '/') {
        out[i] = out[i + 1] = ' ';
        ++i;
        inBlock = false;
      } else if (c != '\n') {
        out[i] = ' ';
      }
    } else if (inString) {
      if (c == '\\')
        ++i;
      else if (c == '"' || c == '\n')
        inString = false;
    } else if (c == '/' && n == '/') {
      inLine = true;
      out[i] = ' ';
    } else if (c == '/' && n == '*') {
      inBlock = true;
      out[i] = out[i + 1] = ' ';
      ++i;
    } else if (c == '"') {
      inString = true;
    }
  }
  return out;
}

// The text of the brace block that starts at the first '{' after `at`.
std::string BlockAfter(const std::string& text, size_t at) {
  const size_t open = text.find('{', at);
  REQUIRE(open != std::string::npos);
  int depth = 0;
  for (size_t i = open; i < text.size(); ++i) {
    if (text[i] == '{')
      ++depth;
    else if (text[i] == '}' && --depth == 0)
      return text.substr(open, i - open + 1);
  }
  FAIL("unbalanced braces after " << text.substr(at, 40));
  return {};
}

// Files (relative path -> code) that make a Vulkan object, ImGui's backend
// included, and are neither a row's file nor a named transient user.
std::vector<std::string>
UnclassifiedVulkanOwners(const std::map<std::string, std::string>& code,
                         const std::set<std::string>& rowFiles,
                         const std::set<std::string>& transient) {
  static const std::regex makes(
      R"(\b(vkCreate\w*|vkAllocate\w*|ImGui_ImplVulkan\w*)\s*\()");
  std::vector<std::string> out;
  for (const auto& [rel, text] : code)
    if (std::regex_search(text, makes) && !rowFiles.contains(rel) &&
        !transient.contains(rel))
      out.push_back(rel);
  return out;
}

// Lines of `code` calling `fn(` whose own line and the three before it name
// none of `beside`.
std::vector<int> CallsNotBeside(const std::string& code, const std::string& fn,
                                const std::vector<std::string>& beside) {
  std::vector<std::string> lines;
  std::stringstream ss(code);
  for (std::string l; std::getline(ss, l);)
    lines.push_back(l);
  const std::regex call("\\b" + fn + "\\s*\\(");
  std::vector<int> out;
  for (size_t i = 0; i < lines.size(); ++i) {
    if (!std::regex_search(lines[i], call))
      continue;
    bool ok = false;
    for (size_t k = i >= 3 ? i - 3 : 0; k <= i && !ok; ++k)
      for (const std::string& b : beside)
        ok = ok || lines[k].find(b) != std::string::npos;
    if (!ok)
      out.push_back(static_cast<int>(i + 1));
  }
  return out;
}

// AppState.h's fields that name something a renderer holds -- an instance or
// mesh id, a "drawn" stamp -- declared outside AppState::GpuProjection.
std::vector<std::string> GpuBeliefsOutsideProjection(const std::string& code) {
  const size_t at = code.find("struct GpuProjection");
  const std::string inside =
      at == std::string::npos ? std::string() : BlockAfter(code, at);
  const size_t insideAt =
      at == std::string::npos ? std::string::npos : code.find(inside, at);
  // The element type of GpuProjection::documentMeshes, declared at namespace
  // scope because the pick and the selection pipeline name it.
  const size_t elemAt = code.find("struct DocumentRenderMesh {");
  const std::string elem =
      elemAt == std::string::npos ? std::string() : BlockAfter(code, elemAt);
  const size_t elemPos =
      elemAt == std::string::npos ? std::string::npos : code.find(elem, elemAt);
  // Names that match and are not the renderers': sketch entity ids, and a
  // document's own identity.
  static const std::set<std::string> notGpu = {"lastDrawnStage",
                                               "sourceInstance"};
  static const std::regex decl(
      R"(^\s*(?:const\s+|static\s+|mutable\s+)*[\w:]+(?:<[^;]*>)?\s+([^;(){}]*);)");
  static const std::regex gpu(
      R"(\b(\w*Instances?|meshId|outlineId|\w*Drawn[A-Z]\w*)\b)");
  std::vector<std::string> out;
  size_t lineStart = 0;
  while (lineStart < code.size()) {
    size_t lineEnd = code.find('\n', lineStart);
    if (lineEnd == std::string::npos)
      lineEnd = code.size();
    const std::string line = code.substr(lineStart, lineEnd - lineStart);
    const bool inProjection = insideAt != std::string::npos &&
                              lineStart >= insideAt &&
                              lineStart < insideAt + inside.size();
    const bool inElement = elemPos != std::string::npos &&
                           lineStart >= elemPos &&
                           lineStart < elemPos + elem.size();
    std::smatch m;
    if (!inProjection && !inElement && std::regex_search(line, m, decl)) {
      const std::string names = m[1];
      for (std::sregex_iterator it(names.begin(), names.end(), gpu), end;
           it != end; ++it)
        if (!notGpu.contains((*it)[1].str()))
          out.push_back((*it)[1].str());
    }
    lineStart = lineEnd + 1;
  }
  return out;
}

} // namespace

TEST_CASE("every scene renderer has a row and a place in the draw order",
          "[convention]") {
  // `RegisterSceneRenderers` in app/GpuOwners.cpp is the draw order, and
  // every per-frame duty loops over it. A renderer that implements the frame
  // contract and is not in it draws nothing at all, in every mode, which is
  // at least loud. Being missing from the OLD per-frame list was worse and is
  // what this gate was written for: it drew full-window while the camera
  // aspect was the sub-region between the panels, and shipped twice.
  //
  //   - 0346a8e, the FEM field: every field silently offset.
  //   - 4a3083d, the CAM stock: a workpiece not parallel to the part.
  //
  // And a row in the owner table, which is its construction AND its
  // teardown: the underlay was once missing from the teardown list and
  // destructed at process exit on a freed device (a222bc8, "the
  // long-standing shutdown crash"); one with no row would survive a device
  // rebuild holding the old device's handles.
  //
  // The discriminator is deriving from SceneRenderer -- the frame contract
  // itself. The prepass renderers (shadow, SSAO, ray tracing) do not
  // implement it, and have rows of their own.
  const std::string owners = CodeOnly(ReadSource("src/app/GpuOwners.cpp"));
  const size_t at = owners.find("void RegisterSceneRenderers()");
  REQUIRE(at != std::string::npos);
  const std::string body = BlockAfter(owners, at);
  const size_t tat = owners.find("const Row kRows[]");
  REQUIRE(tat != std::string::npos);
  const std::string table = BlockAfter(owners, tat);

  int checked = 0;
  for (const SourceFile& f : SourcesUnder("src/render", ".h")) {
    const std::string name = f.path.stem().string(); // e.g. StockRenderer
    if (name.size() < 9 || name.substr(name.size() - 8) != "Renderer")
      continue;
    if (f.text.find(": public SceneRenderer") == std::string::npos)
      continue; // a prepass renderer, or the interface itself
    INFO(Relative(f.path)
         << " implements the frame contract but RegisterSceneRenderers() "
            "never adds it — it will draw nothing. Add g_"
         << name << " in draw order.");
    CHECK(body.find("g_" + name) != std::string::npos);
    INFO(Relative(f.path) << " has no row in GpuOwners.cpp's kRows: it is "
                             "neither built by a rebuild nor torn down "
                             "while the device is alive. Add \"g_"
                          << name << "\" with its create and destroy.");
    CHECK(table.find("\"g_" + name + "\"") != std::string::npos);
    checked++;
  }
  // If the discriminator ever stops matching anything, this test would pass
  // by doing nothing at all.
  CHECK(checked >= 6);
}

TEST_CASE("every file that makes a Vulkan object is an owner's or named",
          "[convention]") {
  // A rebuild in place destroys every row and makes it again
  // (docs/rendering/README.md#rebuilding-the-device). A Vulkan object made
  // anywhere else outlives its device: a handle used after the rebuild, on a
  // device that no longer exists. So a file that calls vkCreate*,
  // vkAllocate* or ImGui's Vulkan backend is the file of a row, or a
  // transient user whose objects live inside one call -- and a new one fails
  // here until someone decides which.
  const std::string owners = CodeOnly(ReadSource("src/app/GpuOwners.cpp"));
  const std::string table =
      BlockAfter(owners, owners.find("const Row kRows[]"));
  std::set<std::string> rowFiles = {"src/app/GpuOwners.cpp"};
  // A row named g_<Class> (or g_SkyIBL, more IBLTextures) is <Class>.cpp's.
  std::map<std::string, std::string> code;
  std::map<std::string, std::string> byStem;
  for (const char* dir : {"src/render", "src/cad", "src/app", "src/ui",
                          "src/remote", "src/core", "src/common"})
    for (const std::string ext : {".cpp", ".h"})
      for (const SourceFile& f : SourcesUnder(dir, ext)) {
        const std::string rel = Relative(f.path);
        code[rel] = CodeOnly(f.text);
        if (ext == ".cpp")
          byStem[f.path.stem().string()] = rel;
      }
  const std::regex rowName("\"g_(\\w+)\"");
  int rows = 0;
  for (std::sregex_iterator it(table.begin(), table.end(), rowName), end;
       it != end; ++it, ++rows) {
    const std::string cls =
        (*it)[1] == "SkyIBL" ? std::string("IBLTextures") : (*it)[1].str();
    INFO("row g_" << cls << " names no source file " << cls << ".cpp");
    REQUIRE(byStem.contains(cls));
    rowFiles.insert(byStem[cls]);
    // A class's header is its own (inline helpers, function pointers).
    std::string h = byStem[cls];
    rowFiles.insert(h.substr(0, h.size() - 4) + ".h");
  }
  CHECK(rows >= 12);
  // Transient users: what they make lives inside one call, or is a row's
  // object remade in place by the frame.
  const std::set<std::string> transient = {
      // One capture each: its image, memory and command buffer go before it
      // returns.
      "src/render/Screenshot.cpp",
      // A motion video's frames, behind ViewportFrameCapture, which lives
      // for one slice of the frame loop.
      "src/render/FrameStream.cpp",
      // The helpers every renderer calls (a buffer, an image, a one-shot
      // command buffer): the CALLER owns what they make.
      "src/render/VulkanCommon.cpp",
      "src/render/VulkanCommon.h",
      // The frame loop: it recreates the window row's swapchain in place
      // (ImGui_ImplVulkanH_CreateOrResizeWindow) and draws with ImGui's
      // backend; it owns nothing.
      "src/app/main.cpp",
  };
  const std::vector<std::string> unclassified =
      UnclassifiedVulkanOwners(code, rowFiles, transient);
  for (const std::string& f : unclassified)
    INFO(f << " makes a Vulkan object but is neither a row's file in "
              "GpuOwners.cpp nor a named transient user: a device rebuild "
              "would leave its objects on the old device. Give it a row, or "
              "name it here with why it owns nothing.");
  CHECK(unclassified.empty());

  // The gate fails on what it is for: a file that makes a buffer and is
  // nobody's.
  const std::map<std::string, std::string> planted = {
      {"src/render/Stray.cpp", "void F() { vkCreateBuffer(d, &i, a, &b); }"},
      {"src/ui/Thumb.cpp", "x = ImGui_ImplVulkan_AddTexture(s, v, l);"},
      {"src/render/Quiet.cpp", "// vkCreateBuffer( in a comment only\n"},
  };
  std::map<std::string, std::string> plantedCode;
  for (const auto& [k, v] : planted)
    plantedCode[k] = CodeOnly(v);
  CHECK(UnclassifiedVulkanOwners(plantedCode, rowFiles, transient) ==
        std::vector<std::string>{"src/render/Stray.cpp", "src/ui/Thumb.cpp"});
}

TEST_CASE("a device rebuild has exactly the two triggers", "[convention]") {
  // RequestDeviceRebuild has two reasons and two calls, both at the frame
  // boundary (docs/rendering/README.md#rebuilding-the-device): a lost device,
  // and a gpu_device change that moves the first rung. Nothing else rebuilds
  // -- not a lost surface, not a failed swapchain recreate, not out of
  // memory, a renderer that will not start, a slow frame or a stall -- or a
  // problem a rebuild cannot fix becomes a rebuild every frame.
  std::map<std::string, std::string> code;
  for (const char* dir :
       {"src/app", "src/ui", "src/remote", "src/render", "src/core", "src/cad"})
    for (const std::string ext : {".cpp", ".h"})
      for (const SourceFile& f : SourcesUnder(dir, ext))
        code[Relative(f.path)] = CodeOnly(f.text);
  const std::regex request(R"(\bRequestDeviceRebuild\s*\(([^)]*)\))");
  std::vector<std::string> calls;
  for (const auto& [rel, text] : code)
    for (std::sregex_iterator it(text.begin(), text.end(), request), end;
         it != end; ++it) {
      const std::string args = (*it)[1];
      if (args.find("startup::RebuildReason reason") != std::string::npos)
        continue; // the definition
      calls.push_back(rel + ": " + args);
    }
  std::sort(calls.begin(), calls.end());
  CHECK(calls ==
        std::vector<std::string>{
            "src/app/GpuOwners.cpp: startup::RebuildReason::DeviceLost",
            "src/app/GpuOwners.cpp: startup::RebuildReason::GpuPreference"});

  // DeviceLost is set by MarkDeviceLost alone, beside the result that says
  // so: VK_ERROR_DEVICE_LOST, or vkutil::DeviceLostSeen() for a one-shot
  // submit's. InjectDeviceLoss is the one other caller, for debug_fault and
  // the GUI test of a rebuild.
  const std::vector<std::string> beside = {"VK_ERROR_DEVICE_LOST",
                                           "DeviceLostSeen"};
  for (const auto& [rel, text] : code) {
    if (rel == "src/ui/RendererSync.h")
      continue; // the declarations
    std::string body = text;
    if (rel == "src/ui/RendererSync.cpp") {
      // Its definition, and InjectDeviceLoss's body, which calls it.
      for (const char* fn :
           {"void MarkDeviceLost(", "void InjectDeviceLoss("}) {
        const size_t at = body.find(fn);
        REQUIRE(at != std::string::npos);
        const size_t end = body.find("\n}", at);
        body.replace(
            at, end - at,
            std::string(static_cast<size_t>(std::count(
                            body.begin() + at, body.begin() + end, '\n')),
                        '\n'));
      }
    }
    for (int line : CallsNotBeside(body, "MarkDeviceLost", beside))
      FAIL_CHECK(rel << ":" << line
                     << " calls MarkDeviceLost away from a "
                        "VK_ERROR_DEVICE_LOST result or DeviceLostSeen(): a "
                        "loss that is not one rebuilds a healthy device");
    if (std::regex_search(text, std::regex(R"(\bInjectDeviceLoss\s*\()")) &&
        rel != "src/ui/RendererSync.cpp" && rel != "src/ui/RendererSync.h" &&
        rel != "src/remote/RemoteDispatch.cpp" &&
        rel.rfind("src/app/guitests/", 0) != 0)
      FAIL_CHECK(rel << " injects a device loss: only debug_fault and the "
                        "GUI tests may");
    // And nothing else sets the flag by hand.
    if (std::regex_search(text, std::regex(R"(renderer\.lost\s*=\s*true)")) &&
        rel != "src/ui/RendererSync.cpp" && rel != "src/app/GpuOwners.cpp")
      FAIL_CHECK(rel << " sets renderer.lost itself: ui::MarkDeviceLost is "
                        "the one way a loss is recorded");
  }

  // The gate sees what it is for.
  CHECK(CallsNotBeside("if (r == VK_ERROR_OUT_OF_DATE_KHR)\n"
                       "  ui::MarkDeviceLost(app, \"x\");\n",
                       "MarkDeviceLost", beside) == std::vector<int>{2});
  CHECK(CallsNotBeside("if (r == VK_ERROR_DEVICE_LOST) {\n"
                       "  ui::MarkDeviceLost(app, \"x\");\n",
                       "MarkDeviceLost", beside)
            .empty());
}

TEST_CASE("only EnsureStarted builds the renderer outside the window",
          "[convention]") {
  // --headless starts with no Vulkan and brings the renderer up the first
  // time something asks for pixels, through gpuowners::EnsureStarted alone
  // (docs/rendering/README.md#starting-the-renderer-when-first-asked): the
  // autosave before a driver loads, the attempt file, the in-process retry
  // and the remembered failure are all there. A second Build call would skip
  // them -- a driver crash with an unsaved document, an execv that drops it.
  std::vector<std::string> calls;
  const std::regex build(R"(\bgpuowners::Build\s*\()");
  for (const char* dir : {"src/app", "src/ui", "src/remote"})
    for (const std::string ext : {".cpp", ".h"})
      for (const SourceFile& f : SourcesUnder(dir, ext)) {
        const std::string text = CodeOnly(f.text);
        for (std::sregex_iterator it(text.begin(), text.end(), build), end;
             it != end; ++it) {
          const size_t at = static_cast<size_t>(it->position());
          // The function the call sits in: the last definition above it.
          const std::regex def(
              R"(\n(?:static )?(?:int|bool|void) ([A-Za-z_:]+)\()");
          std::string in;
          const std::string before = text.substr(0, at);
          for (std::sregex_iterator d(before.begin(), before.end(), def), e;
               d != e; ++d)
            in = (*d)[1];
          calls.push_back(Relative(f.path) + ": " + in);
        }
      }
  std::sort(calls.begin(), calls.end());
  CHECK(calls ==
        std::vector<std::string>{"src/app/main.cpp: RunWindowed",
                                 "src/app/main.cpp: gpuowners::EnsureStarted"});
}

TEST_CASE("no source says --offscreen outside its refusal", "[convention]") {
  // --offscreen promised a renderer at start or exit 3; --headless renders,
  // starting the renderer when first asked, and --offscreen is refused at
  // exit 2. A mention anywhere else is a launcher, a text or a comment
  // still describing the mode that went.
  for (const char* dir : {"src", "python", "tools", "generators"})
    for (const std::string ext : {".cpp", ".h", ".py", ".sh", ".json"}) {
      const fs::path root = fs::path(TestSourceDir()) / dir;
      for (const auto& e : fs::recursive_directory_iterator(root)) {
        if (!e.is_regular_file() || e.path().extension() != ext ||
            e.path().string().find("thirdparty") != std::string::npos)
          continue;
        std::ifstream in(e.path());
        std::stringstream ss;
        ss << in.rdbuf();
        const std::string text = ss.str();
        size_t n = 0;
        for (size_t at = text.find("--offscreen"); at != std::string::npos;
             at = text.find("--offscreen", at + 1))
          n++;
        const std::string rel = Relative(e.path());
        // main.cpp: the parser's flag, and the refusal (its comment and
        // its text).
        const size_t allowed = rel == "src/app/main.cpp" ? 3 : 0;
        if (n != allowed)
          FAIL_CHECK(rel << " says --offscreen " << n << " time(s) (allowed "
                         << allowed << "): --headless is the mode now");
      }
    }
}

TEST_CASE("a smoke that renders holds the gpu and skips without one",
          "[convention]") {
  // smoke_app.launch(..., renders=True) asks renderer_start, and raises
  // NoRendererError (skip 77) where no device can be had: its ctest needs
  // SKIP_RETURN_CODE 77, or a container with no ICD fails it, and
  // RESOURCE_LOCK gpu, or two of them contend for one device.
  std::ifstream cm(fs::path(TestSourceDir()) / "tests" / "CMakeLists.txt");
  std::stringstream ss;
  ss << cm.rdbuf();
  const std::string cmake = ss.str();
  size_t checked = 0;
  for (const SourceFile& f : SourcesUnder("tests", ".py")) {
    if (f.text.find("renders=True") == std::string::npos)
      continue;
    const std::string file = f.path.filename().string();
    const std::regex addTest(
        "add_test\\(NAME ([A-Za-z0-9_]+)[^)]*?" +
        std::regex_replace(file, std::regex("\\."), "\\.") + "[^)]*\\)");
    for (std::sregex_iterator it(cmake.begin(), cmake.end(), addTest), end;
         it != end; ++it) {
      const std::string name = (*it)[1];
      const std::regex props("set_tests_properties\\(" + name +
                             "\\s+PROPERTIES([^)]*)\\)");
      std::smatch m;
      if (!std::regex_search(cmake, m, props)) {
        FAIL_CHECK(name << " (" << file
                        << ") renders and has no set_tests_properties");
        continue;
      }
      const std::string p = m[1];
      checked++;
      if (p.find("RESOURCE_LOCK gpu") == std::string::npos)
        FAIL_CHECK(name << " (" << file
                        << ") renders without RESOURCE_LOCK gpu");
      if (p.find("SKIP_RETURN_CODE 77") == std::string::npos)
        FAIL_CHECK(name << " (" << file
                        << ") renders without SKIP_RETURN_CODE 77");
    }
  }
  CHECK(checked > 0);
}

TEST_CASE("every id a renderer holds is in AppState::GpuProjection",
          "[convention]") {
  // A rebuilt device makes new renderers that hold none of what the old
  // ones did, and ui::ForgetGpuProjection forgets it all with `gpu = {}`
  // (docs/rendering/README.md#rebuilding-the-device). An instance id, a mesh
  // id or a "drawn" stamp declared anywhere else in AppState survives the
  // rebuild and names something that no longer exists: the renderers' ids
  // start above the last generation's, so it is a no-op rather than an alias,
  // but the thing it stood for is then never drawn again.
  const std::string appState = CodeOnly(ReadSource("src/ui/AppState.h"));
  const std::vector<std::string> outside =
      GpuBeliefsOutsideProjection(appState);
  for (const std::string& f : outside)
    INFO("AppState.h declares " << f
                                << " outside GpuProjection: move it "
                                   "into AppState::GpuProjection, which "
                                   "a device rebuild forgets whole");
  CHECK(outside.empty());
  // DocumentRenderMesh is allowed only because GpuProjection holds it.
  const std::string projection =
      BlockAfter(appState, appState.find("struct GpuProjection"));
  CHECK(projection.find("std::vector<DocumentRenderMesh>") !=
        std::string::npos);
  size_t uses = 0;
  for (size_t at = appState.find("DocumentRenderMesh"); at != std::string::npos;
       at = appState.find("DocumentRenderMesh", at + 1))
    ++uses;
  CHECK(uses == 2); // its definition, and documentMeshes

  // The gate fails on what it is for.
  CHECK(GpuBeliefsOutsideProjection("struct AppState {\n"
                                    "  uint32_t thumbnailInstance = 0;\n"
                                    "  uint64_t gizmoDrawnKey = 0;\n"
                                    "  struct GpuProjection {\n"
                                    "    uint32_t cutterInstance = 0;\n"
                                    "  };\n"
                                    "};\n") ==
        std::vector<std::string>{"thumbnailInstance", "gizmoDrawnKey"});
}

// --- The binary you are testing is the source you are looking at -----------

TEST_CASE("conventions: this binary is not older than the source",
          "[conventions]") {
  // Twice in one round a commit from a PARALLEL SESSION changed C++ under a
  // build tree, and the suite failed in a way that read as the round's own
  // work: first the frozen CAM golden, then three version/golden gates. Both
  // times the answer was `ninja`, and both times it cost a diagnosis detour
  // to get there — a stale binary produces failures that are indistinguishable
  // from real regressions, because for the source in front of you they ARE
  // wrong answers.
  //
  // Rebuilds here are ccache-warm, so a false positive costs seconds and a
  // false negative costs what it cost twice.
  const fs::path exe = fs::path(TestBinaryPath());
  if (!fs::exists(exe))
    return; // installed or relocated: nothing to compare against
  const auto built = fs::last_write_time(exe);
  fs::path newest;
  fs::file_time_type newestAt{};
  for (const char* dir : {"src", "tests"}) {
    const fs::path root = fs::path(TestSourceDir()) / dir;
    if (!fs::exists(root))
      continue;
    for (const auto& e : fs::recursive_directory_iterator(root)) {
      if (!e.is_regular_file())
        continue;
      const std::string ext = e.path().extension().string();
      if (ext != ".cpp" && ext != ".h" && ext != ".hpp")
        continue;
      // These link into the APP binary only, never into this one, so a
      // change to them leaves this binary complete. Worse than a false
      // alarm: the rebuild the message asks for cannot clear it, because
      // `ninja designer designer_tests` has no work to do for designer_tests
      // — the gate would then keep failing while telling you to do the thing
      // you just did.
      //
      // SanitizerDefaults.cpp is here for a subtler reason: tests/CMakeLists
      // DOES list ${SANITIZER_DEFAULTS_SRC}, but that variable is only set
      // inside the ENABLE_SANITIZERS / ENABLE_TSAN blocks, so in a normal
      // build it expands to nothing and editing the file can never rebuild
      // this binary. In a sanitizer build it is a real dependency, ninja
      // rebuilds, and the check would pass anyway — so excluding it
      // unconditionally costs no coverage.
      const std::string rel = Relative(e.path());
      if (rel == "src/app/main.cpp" || rel == "src/app/CrashHandler.cpp" ||
          rel == "src/common/SanitizerDefaults.cpp")
        continue;
      const auto at = fs::last_write_time(e.path());
      if (newest.empty() || at > newestAt) {
        newest = e.path();
        newestAt = at;
      }
    }
  }
  if (newest.empty())
    return;
  INFO(Relative(newest)
       << " is newer than the test binary — you are running a build that "
          "does not contain it, and any failure below may be its absence "
          "rather than a regression. Rebuild: nix-shell shell.nix --run "
          "\"cd build && ninja designer designer_tests\"");
  CHECK((newestAt <= built));
}

// Feature-to-feature references (the sketch-edit rollback, U-round): a feature
// that names another one by stable id must report it from VisitFeatureRefs, or
// the dependency graph has an edge missing. The compiler forces the OVERRIDE
// to exist (pure virtual, like Clone) but cannot check that it mentions every
// id-bearing field, and the failure is silent — a sketch edit simply leaves
// the solid built from that sketch sitting in front of the sketch, looking
// like the rollback does not work rather than like a reference was dropped.
//
// Narrow on purpose: only src/core/features/*.h, only members whose TYPE is
// one of the three that carry a feature id. The three primitives in Feature.h
// (Box/Sphere/Cylinder) and the Import are built from numbers and a file path
// and have no such member for this to check.
TEST_CASE("every feature reference is reported by VisitFeatureRefs",
          "[convention]") {
  // Fields that hold an id naming something OUTSIDE this feature list, which
  // VisitFeatureRefs must NOT report. Each needs a reason, not just a name.
  const std::set<std::string> kNotThisHistory = {
      "sourcePart",          // Derived: a part SLOT, not a feature
      "bodies",              // Derived: created_by ids in the SOURCE document
      "sourceCreatedBy",     // Derived: ditto, per snapshot body
      "sourceConfiguration", // Derived: a configuration OF the source part
      "sketches",            // Derived: sketch ids in the SOURCE document
      "sourceSketch",        // Derived: ditto, per copied sketch
      "sourceKey",           // Derived: a content key, not an id at all
      "sourcePattern",       // HolePattern copy: a feature of the SOURCE part
      "key",                 // derived::Taken: the same content key
      "planeRefSketch",      // Sketch: a SOURCE sketch id, within the
                             // Derived its planeRef names (reported)
      "assembly",            // Opening: the assembly's part SLOT that
                             // writes it, not a feature; SweptVolume: the
                             // assembly it sweeps
      "studies",             // SweptVolume: motion studies OF the assembly
      "frame",               // SweptVolume: an occurrence chain of it
  };

  std::vector<std::string> problems;
  for (const auto& f : SourcesUnder("src/core/features", ".h")) {
    const size_t at = f.text.find("VisitFeatureRefs");
    if (at == std::string::npos) {
      problems.push_back(Relative(f.path) + ": no VisitFeatureRefs");
      continue;
    }
    // The override's body, brace-matched from its opening '{'. An empty
    // one-liner ("... override {}") is the common case here and is exactly
    // what a line-based scan gets wrong: it runs on to the next '}' in the
    // file and swallows the member declarations it is supposed to check.
    const size_t open = f.text.find('{', at);
    REQUIRE(open != std::string::npos);
    size_t close = open;
    for (int depth = 0; close < f.text.size(); close++) {
      if (f.text[close] == '{')
        depth++;
      else if (f.text[close] == '}' && --depth == 0)
        break;
    }
    std::string body = f.text.substr(open, close - open);
    // Strip // comments: a field NAMED in the prose explaining why it is not
    // reported must not read as reported (DerivedFeature says exactly that
    // about sourcePart), and the reverse would let a comment satisfy the rule.
    body = std::regex_replace(body, std::regex(R"(//[^\n]*)"), "");

    // A MEMBER of one of the id-bearing types: the name is followed by '=',
    // ';' or '[', which a constructor parameter (followed by ',' or ')')
    // never is.
    const std::regex member(
        R"(^[ \t]+(?:std::vector<)?(?:uint64_t|ElementRef|AxisRef)>?[ \t]+)"
        R"((\w+)[ \t]*(?:=|;|\[))",
        std::regex::multiline);
    for (auto it = std::sregex_iterator(f.text.begin(), f.text.end(), member);
         it != std::sregex_iterator(); ++it) {
      const std::string name = (*it)[1];
      if (name.rfind("m_", 0) == 0)
        continue; // private state, not a reference
      if (kNotThisHistory.count(name) != 0) {
        if (body.find(name) != std::string::npos)
          problems.push_back(Relative(f.path) + ": VisitFeatureRefs reports '" +
                             name + "', which names another document");
        continue;
      }
      if (body.find(name) == std::string::npos)
        problems.push_back(Relative(f.path) + ": '" + name +
                           "' is not reported by VisitFeatureRefs");
    }
  }

  INFO([&] {
    std::string s;
    for (const std::string& p : problems)
      s += "\n  " + p;
    return s;
  }());
  CHECK(problems.empty());
}

namespace {
std::string ReadSource(const char* rel) {
  const fs::path p = fs::path(TestSourceDir()) / rel;
  REQUIRE(fs::exists(p));
  std::ifstream f(p);
  std::stringstream ss;
  ss << f.rdbuf();
  return ss.str();
}

// The text from the '{' at or after `from` to its matching '}'; empty when a
// ';' comes first (a declaration, not a definition).
std::string BodyFrom(const std::string& text, size_t from) {
  const size_t open = text.find_first_of("{;", from);
  if (open == std::string::npos || text[open] == ';')
    return {};
  int depth = 0;
  for (size_t i = open; i < text.size(); i++) {
    if (text[i] == '{')
      depth++;
    else if (text[i] == '}' && --depth == 0)
      return text.substr(open, i - open + 1);
  }
  return {};
}
} // namespace

TEST_CASE("every feature restores its whole evaluation on a cache hit",
          "[convention][regen]") {
  // A regeneration cache hit may come from another history (an undo, a
  // value set back), so it restores everything Execute leaves on the
  // object through CopyDerivedState
  // (docs/architecture.md#the-document-model-and-regeneration). PURE virtual
  // makes a new feature SAY something; this holds what it says to
  // RestoreExecuted<itself>, which copies the whole object, so a member added
  // to the feature later cannot be left out of the restore. The exceptions copy
  // by hand, and each needs a reason.
  const std::map<std::string, std::string> kByHand = {
      {"ImportFeature", "its parse seed is an owning one-shot hand-off"},
      {"TemplateFeature", "its expansion is owning pointers, cloned"},
  };
  const std::regex cls(
      R"(class\s+(\w+)\s*(?:final\s*)?:\s*public\s+Feature\b)");
  std::vector<std::string> problems;
  size_t seen = 0;
  for (const auto& f : SourcesUnder("src", ".h")) {
    std::vector<std::pair<size_t, std::string>> classes;
    for (auto it = std::sregex_iterator(f.text.begin(), f.text.end(), cls);
         it != std::sregex_iterator(); ++it)
      classes.emplace_back(static_cast<size_t>(it->position()), (*it)[1]);
    for (size_t c = 0; c < classes.size(); c++) {
      const auto& [at, name] = classes[c];
      const size_t end =
          c + 1 < classes.size() ? classes[c + 1].first : f.text.size();
      const std::string body = f.text.substr(at, end - at);
      seen++;
      if (body.find("CopyDerivedState") == std::string::npos) {
        problems.push_back(Relative(f.path) + ": " + name +
                           " declares no CopyDerivedState");
        continue;
      }
      if (kByHand.count(name) != 0)
        continue;
      if (body.find("RestoreExecuted<" + name + ">") == std::string::npos)
        problems.push_back(Relative(f.path) + ": " + name +
                           "::CopyDerivedState is not RestoreExecuted<" + name +
                           ">");
    }
  }
  INFO("feature classes scanned: " << seen);
  CHECK(seen > 40);
  for (const std::string& p : problems)
    FAIL_CHECK(p);
}

TEST_CASE("every Document mutator of saved state moves the save stamp",
          "[convention]") {
  // Dirty tracking and autosave compare Document::SaveStamp() against the
  // stamp the last save took. It moves on a regeneration and on MarkEdited;
  // a mutator that does neither changes the file without the project ever
  // reading unsaved, and closing it drops the change without a prompt. That
  // was a tolerance, the units, the tube and print process, every study and
  // every configuration that was not the active one — each added as a
  // "document-level object outside the regen chain" and each silently
  // outside the dirty check too.
  //
  // So every public mutator (named Set/Add/Remove/Replace/Restore/Rename/
  // Move/Insert/Take/Rewrite) must regenerate, mark the edit, delegate to one
  // that does — or be listed below with the reason it is not a saved edit.
  const std::map<std::string, std::string> exempt = {
      {"SetProjectSymbols", "a borrowed pointer, never saved"},
      {"SetProjectParameters", "a borrowed pointer, never saved"},
      {"SetParametersRaw", "save scaffolding: swapped in and back out"},
      {"TakeParameters", "save/promote scaffolding, restored by the caller"},
      {"SetCatalogsRaw", "save scaffolding: swapped in and back out"},
      {"TakeCatalogs", "save/promote scaffolding, restored by the caller"},
      {"SetTablesRaw", "save scaffolding: swapped in and back out"},
      {"TakeTables", "save/promote scaffolding, restored by the caller"},
      {"SetRequirementsRaw", "save scaffolding: swapped in and back out"},
      {"TakeRequirementsRaw",
       "save/promote scaffolding, restored by the caller"},
      {"SetTemplatesRaw", "save scaffolding: swapped in and back out"},
      {"TakeTemplates", "save/promote scaffolding, restored by the caller"},
      {"SetActiveConfigurationRaw",
       "a loader's (baseline taken after) or a throwaway copy's"},
      {"RewriteProjectVarRefs", "the caller regenerates every document"},
      {"SetBuildsOffFrame", "how the app builds the part, never saved"},
      {"RestoredTo", "the revision a rollback reports, never saved"},
      {"SetOldStudies", "an old file's studies, read for the move, never "
                        "saved by the part"},
      {"TakeOldStudies", "the open moves them into a simulation, which is "
                         "saved"},
  };
  const std::string header = ReadSource("src/core/Document.h");
  const std::string impl = ReadSource("src/core/Document.cpp");

  // The public section of class Document: its members sit at two spaces.
  const size_t begin = header.find("\nclass Document {");
  REQUIRE(begin != std::string::npos);
  const size_t end = header.find("\nprivate:", begin);
  REQUIRE(end != std::string::npos);
  const std::regex decl(
      R"(^  (?=\S)(?:\[\[nodiscard\]\]\s*)?[\w:<>,&*\s]*?[\s&*]((?:Set|Add|Remove|Replace|Restore|Rename|Move|Insert|Take|Rewrite)\w*)\s*\()");

  std::map<std::string, std::string> bodies; // name -> every body, joined
  size_t pos = begin;
  while (pos < end) {
    const size_t eol = header.find('\n', pos + 1);
    const std::string line = header.substr(pos + 1, eol - pos - 1);
    std::smatch m;
    if (std::regex_search(line, m, decl)) {
      const std::string name = m[1];
      std::string body = BodyFrom(header, pos + 1);
      if (body.empty()) { // defined in Document.cpp
        const std::string def = "Document::" + name + "(";
        for (size_t at = impl.find(def); at != std::string::npos;
             at = impl.find(def, at + 1))
          body += BodyFrom(impl, at);
      }
      bodies[name] += body;
    }
    pos = eol;
  }
  REQUIRE(bodies.count("SetTolerance")); // the scan found the mutators
  REQUIRE(bodies.count("SetUnits"));

  std::vector<std::string> silent;
  for (const auto& [name, body] : bodies) {
    if (exempt.count(name))
      continue;
    bool stamps = body.find("MarkEdited()") != std::string::npos ||
                  body.find("Regenerate()") != std::string::npos ||
                  body.find("SetMarker(") != std::string::npos;
    for (const auto& [other, unused] : bodies)
      if (other != name && body.find(other + "(") != std::string::npos &&
          !exempt.count(other))
        stamps = true;
    if (!stamps)
      silent.push_back(name + (body.empty() ? " (no body found)" : ""));
  }
  INFO("Document mutators that neither regenerate nor MarkEdited() — an edit "
       "through one never reads unsaved "
       "(docs/versioning/README.md#unsaved-changes):\n"
       << [&] {
            std::string s;
            for (const std::string& n : silent)
              s += "  " + n + "\n";
            return s;
          }());
  CHECK(silent.empty());

  // And no mutable door around them: a non-const reference or pointer into
  // saved state lets an edit skip every mutator above. These are the ones
  // there are, each for a stated reason (Document.h); a new one is a
  // decision, not a convenience.
  const std::set<std::string> doors = {
      "GetFeature",      // features: every edit regenerates
      "FindFeatureById", // (same)
      "StudyForRun",     // a run's transient fields
      "AddStudy",        // the stamp moved with the add
      "AddConfiguration" // (same)
  };
  const std::regex mutableReturn(
      R"(^  (?=\S)(?:\[\[nodiscard\]\]\s*)?(?!const\b)[\w:<>, ]*[\w>]\s*[&*]\s*(\w+)\s*\()");
  std::vector<std::string> extra;
  pos = begin;
  while (pos < end) {
    const size_t eol = header.find('\n', pos + 1);
    const std::string line = header.substr(pos + 1, eol - pos - 1);
    std::smatch m;
    if (std::regex_search(line, m, mutableReturn) && !doors.count(m[1]))
      extra.push_back(m[1]);
    pos = eol;
  }
  INFO("new mutable accessors on Document:\n"
       << [&] {
            std::string s;
            for (const std::string& n : extra)
              s += "  " + n + "\n";
            return s;
          }());
  CHECK(extra.empty());
}

TEST_CASE("CADShape replaces its shape only through SetShape", "[convention]") {
  // GetBoundingBox memoizes on the shape, so whatever replaces `m_shape` has
  // to forget the boxes. SetShape is that one place. A bare `m_shape = `
  // added later would keep a box describing the shape it USED to be — and
  // that number reaches CAM as a stock size, which is the wrong place to
  // discover it.
  const fs::path src = fs::path(TestSourceDir()) / "src/cad/CADKernel.cpp";
  REQUIRE(fs::exists(src));
  std::ifstream f(src);
  std::stringstream ss;
  ss << f.rdbuf();
  const std::string text = ss.str();

  // The definition of SetShape itself is the one allowed assignment; count
  // by line so the message can point at the offender.
  std::vector<int> offenders;
  int line = 0;
  bool inSetShape = false;
  std::istringstream lines(text);
  for (std::string l; std::getline(lines, l);) {
    line++;
    if (l.find("void CADShape::SetShape(") != std::string::npos)
      inSetShape = true;
    else if (inSetShape && l.rfind("}", 0) == 0)
      inSetShape = false;
    if (l.find("m_shape =") == std::string::npos || inSetShape)
      continue;
    offenders.push_back(line);
  }
  INFO("CADKernel.cpp assigns m_shape outside SetShape at line(s):\n"
       << [&] {
            std::string s;
            for (int n : offenders)
              s += "  " + std::to_string(n) + "\n";
            return s;
          }());
  CHECK(offenders.empty());
}

TEST_CASE("the model is double: no float type in a model header",
          "[convention]") {
  // docs/conventions.md#the-model-is-double. A primitive placed at z = 24.7
  // through a glm::vec3 sat at 24.70000076, and a pocket cut from a plane
  // typed at that height kept a 0.8 um skin over itself; an occurrence
  // placed through float moved by its own rounding on every save. Bulk
  // DERIVED data -- meshes, height maps, GPU buffers -- is float on purpose,
  // and so is what only the renderer reads; everything else in src/core and
  // src/cad is the model, so a float there is refused unless this table names
  // it and says why.
  struct Allowed {
    const char* file; // relative to the repo
    const char* code; // a substring of the offending line, comment stripped
    const char* why;
  };
  static const Allowed kAllowed[] = {
      // Appearance: what the shaders light, never what the kernel builds.
      {"src/core/Feature.h", "std::optional<glm::vec3> color;",
       "appearance override colour, not geometry"},
      {"src/core/Feature.h", "std::optional<float> roughness;",
       "appearance override, not geometry"},
      {"src/core/Feature.h", "std::optional<float> metallic;",
       "appearance override, not geometry"},
      {"src/core/Feature.h", "std::optional<float> anisotropy;",
       "appearance override, not geometry"},
      {"src/core/Feature.h", "std::optional<float> clearcoat",
       "appearance override, not geometry"},
      {"src/core/Feature.h", "glm::vec3 displayColor{0.0f};",
       "an imported body's viewport colour"},
      {"src/core/features/ImportFeature.h", "glm::vec3 color{0.0f};",
       "an import's display colour"},
      {"src/core/features/DerivedFeature.h", "glm::vec3 displayColor{0.0f};",
       "a derived body's viewport colour"},
      {"src/core/io/ImportAssembly.h", "glm::vec3 color{0.0f};",
       "a product's display colour"},
      {"src/cad/CADKernel.h", "glm::vec3 color{0.0f};",
       "an XCAF product's display colour"},
      {"src/cad/CADKernel.h", "std::optional<glm::vec3> color;",
       "a STEP product's colour"},
      {"src/cad/CADKernel.h", "std::vector<std::pair<int, glm::vec3>>",
       "a STEP body's face colours"},
      {"src/core/mesh/MeshReaders.h", "std::optional<glm::vec3> color;",
       "a PLY's uniform vertex colour, the body's display colour"},
      {"src/cad/CADMaterials.h", "glm::vec3 baseColor;",
       "render material, not a physical property"},
      {"src/cad/CADMaterials.h", "float metallic;", "render material"},
      {"src/cad/CADMaterials.h", "float roughness;", "render material"},
      {"src/cad/CADMaterials.h", "float specular;", "render material"},
      {"src/cad/CADMaterials.h", "float reflectance;", "render material"},
      {"src/cad/CADMaterials.h", "float patternScale", "procedural texture"},
      {"src/cad/CADMaterials.h", "float patternContrast", "procedural texture"},
      {"src/cad/CADMaterials.h", "float transmission", "glass shading"},
      {"src/cad/CADMaterials.h", "float ior", "glass shading"},
      {"src/cad/CADMaterials.h", "float ViewportAlpha(",
       "how see-through the viewport draws it"},
      {"src/cad/CADMaterials.h", "int PatternAxis(",
       "texture axis from a mesh extent"},
      {"src/cad/CADMaterials.h", "int BrushAxis(",
       "brushing axis from a mesh extent"},
      {"src/cad/CADMaterials.h", "float anisotropy", "surface finish"},
      {"src/cad/CADMaterials.h", "std::optional<glm::vec3> brushAxis;",
       "surface finish, narrowed from the model's dvec3"},
      {"src/cad/CADMaterials.h", "float clearcoat", "surface finish"},
      {"src/cad/CADMaterials.h", "glm::vec4", "a finish's shader row"},
      {"src/cad/CADMaterials.h", "FinishRow RowOf(", "a finish's shader row"},
      {"src/cad/CADMaterials.h", "const glm::vec3& localMax);",
       "a finish's shader row, from a mesh extent"},
      // The renderers' float mirrors of model constants, and the lights'
      // colours (their placement is core/LightRig.h, not the model at all).
      {"src/core/Conventions.h", "kWorldUpF", "float mirror for the renderers"},
      {"src/core/Conventions.h", "kWorldFrontF",
       "float mirror for the renderers"},
      {"src/core/Conventions.h", "kWorldRightF",
       "float mirror for the renderers"},
      {"src/core/Conventions.h", "Light{", "studio lights"},
      // Meshes: tessellations the GPU draws and the picker hits.
      {"src/cad/CADKernel.h", "glm::vec3 position;", "a mesh vertex"},
      {"src/cad/CADKernel.h", "glm::vec3 normal;", "a mesh vertex normal"},
      {"src/cad/CADKernel.h", "std::vector<std::vector<glm::vec3>>",
       "edge polylines drawn as outlines"},
      {"src/core/ElementHistory.h", "PolylineArcMidpoint(",
       "a probe on a drawn edge polyline, matched with a tolerance"},
      {"src/core/ElementHistory.h", "const glm::vec3& probe",
       "a probe on a drawn edge polyline, matched with a tolerance"},
      {"src/core/fem/FemTopo.h", "std::vector<glm::vec3>&",
       "the optimised density's iso-surface mesh"},
      {"src/core/fem/FemMeshReport.h", "std::vector<float> quality;",
       "one value an element, which the mesh view colours by"},
      {"src/core/fem/FemMeshReport.h", "std::vector<float> size;",
       "one value an element, which the mesh view colours by"},
      // Bounds a distance query prunes by, never a distance it answers.
      {"src/core/MeshCollide.h", "glm::vec3 n{0.0f};",
       "a triangle's plane bound, taken less a margin for the rounding"},
      {"src/core/MeshCollide.h", "std::vector<std::array<float, 6>> boxes;",
       "a grid entry's box rounded outward: a lower bound only"},
      {"src/core/RouteAsked.h", "glm::vec3 lo{0.0f}, hi{0.0f};",
       "where a solve asked, rounded outward: only whether to solve again"},
      {"src/core/RouteAsked.h", "float reach = 0.0f;",
       "how far from there it looked, rounded up"},
      // What the viewport draws over a feature.
      {"src/core/features/ThreadFeature.h", "glm::vec3 origin{0.0f};",
       "the cosmetic thread the viewport draws"},
      {"src/core/features/ThreadFeature.h", "glm::vec3 dir{",
       "the cosmetic thread the viewport draws"},
      {"src/core/features/ThreadFeature.h", "float radius",
       "the cosmetic thread the viewport draws"},
      {"src/core/features/ThreadFeature.h", "float faceRadius",
       "the cosmetic thread the viewport draws"},
      {"src/core/features/ThreadFeature.h", "float v0",
       "the cosmetic thread the viewport draws"},
      {"src/cad/SketchPlane.h", "glm::mat4 GetPlaneMatrix()",
       "the plane, narrowed for the renderers"},
      {"src/cad/SketchPlane.h", "glm::mat4 GetInversePlaneMatrix()",
       "the plane, narrowed for the renderers"},
      // CAM's bulk: grids and meshes of the stock, sampled not modelled.
      {"src/core/cam/CamVerify.h", "std::vector<float> z;",
       "the verifier's height map"},
      {"src/core/cam/CamVerify.h", "float At(", "the verifier's height map"},
      {"src/core/cam/CamVerify.h", "float v)", "the verifier's height map"},
      {"src/core/cam/CamRotary.h", "std::vector<float> r;",
       "the rotary stock's radius map"},
      {"src/core/cam/CamRotary.h", "float At(", "the rotary stock's map"},
      {"src/core/cam/CamRotary.h", "float v)", "the rotary stock's map"},
      {"src/core/cam/CamSim.h", "std::vector<std::vector<float>> m_keys;",
       "the simulation's keyframed height maps"},
      {"src/core/cam/CamThreadMill.h", "std::vector<float>",
       "a per-cell excuse grid over the height map"},
      // A scan's deviation: one derived distance a vertex, bulk like the
      // mesh it colours (docs/inspect/README.md#the-map).
      {"src/core/mesh/Deviation.h", "std::vector<float> distanceMm;",
       "a scan's per-vertex distance, which the map colours by"},
      // A sampled distance field contoured into a mesh: bulk derived data,
      // a float a node like the mesh it becomes
      // (docs/assemblies/README.md#swept-volumes).
      {"src/core/mesh/Field.h", "bool Contour(const std::vector<float>& field,",
       "a sampled distance field, contoured into a mesh"},
      {"src/core/cam/CamStockMesh.h", "glm::vec3 position;",
       "the simulated stock's mesh"},
      {"src/core/cam/CamStockMesh.h", "glm::vec3 normal;",
       "the simulated stock's mesh"},
      {"src/core/cam/CamStockMesh.h", "glm::vec3 bbox",
       "the simulated stock's mesh bounds"},
  };
  // Whole headers that are not the model at all.
  static const Allowed kNotModel[] = {
      {"src/cad/FaceSelector.h", "", "picking against the render meshes"},
      {"src/cad/CADMeshConverter.h", "", "mesh to GPU vertices"},
      {"src/cad/MeshExport.h", "", "tessellated export (GLB, OBJ)"},
      {"src/core/io/GlbAnimation.h", "", "glTF is float by specification"},
      {"src/core/io/ThreeMf.h", "glm::vec3 srgb", "3MF's display colours"},
      {"src/core/io/ThreeMf.h", "const glm::vec3& srgb",
       "3MF's display colours"},
      {"src/core/io/Settings.h", "", "preferences"},
      {"src/core/LightRig.h", "", "where the viewport's lights stand"},
      {"src/core/io/WindowGeometry.h", "", "the window's size and place"},
  };

  const auto notModel = [&](const std::string& rel) {
    for (const Allowed& a : kNotModel)
      if (rel == a.file)
        return true;
    return false;
  };
  static const std::regex floatType(
      R"((^|[^A-Za-z0-9_])(float|glm::(vec[234]|mat[234]|mat[234]x[234]|quat))([^A-Za-z0-9_]|$))");
  std::vector<std::string> offenders;
  std::set<size_t> used;
  for (const char* dir : {"src/core", "src/cad"})
    for (const SourceFile& src : SourcesUnder(dir, ".h")) {
      const std::string rel = Relative(src.path);
      if (notModel(rel))
        continue;
      std::istringstream lines(src.text);
      int n = 0;
      for (std::string row; std::getline(lines, row);) {
        n++;
        if (const size_t c = row.find("//"); c != std::string::npos)
          row.erase(c);
        if (!std::regex_search(row, floatType))
          continue;
        bool ok = false;
        for (size_t i = 0; i < std::size(kAllowed); i++)
          if (rel == kAllowed[i].file &&
              row.find(kAllowed[i].code) != std::string::npos) {
            used.insert(i);
            ok = true;
          }
        if (!ok)
          offenders.push_back(rel + ":" + std::to_string(n) + ": " + row);
      }
    }
  INFO("A model header holds a float type. The model is double "
       "(glm::dvec3, glm::dquat, glm::dmat4, double); narrow where a "
       "renderer is filled, or allow-list a derived/display value with its "
       "reason:\n"
       << [&] {
            std::string s;
            for (const std::string& o : offenders)
              s += "  " + o + "\n";
            return s;
          }());
  CHECK(offenders.empty());
  // An entry that matches nothing is a hole waiting for the next float.
  std::vector<std::string> stale;
  for (size_t i = 0; i < std::size(kAllowed); i++)
    if (!used.contains(i))
      stale.push_back(std::string(kAllowed[i].file) + ": " + kAllowed[i].code);
  INFO("allow-list entries that match no line; remove them:\n"
       << [&] {
            std::string s;
            for (const std::string& o : stale)
              s += "  " + o + "\n";
            return s;
          }());
  CHECK(stale.empty());
  for (const Allowed& a : kNotModel)
    CHECK(fs::exists(fs::path(TestSourceDir()) / a.file));
}

TEST_CASE("every verdict RPC attaches a receipt", "[convention][receipt]") {
  // A verdict RPC is one that answers "is this all right?" — and there are
  // twelve of them. Each used to report a clean result and a result it could
  // not compute in the same shape, so a caller had to know which flag to read
  // before believing the headline: `truncated` beside `clash: false`, `stale`
  // beside a factor of safety, `valid` over zero bodies.
  //
  // A receipt makes the standing unmissable (core/Receipt.h). The list below
  // is the surface, and it is deliberately explicit: the failure this catches
  // is a THIRTEENTH verdict RPC arriving with no receipt and nobody noticing,
  // which no amount of fixing the current twelve prevents. Add the row when
  // you add the RPC — `pending` is a to-do the build reminds you of, not a
  // way to opt out.
  struct Verdict {
    const char* method;
    const char* file;
    bool wired;
  };
  const std::vector<Verdict> kVerdictRpcs = {
      {"interference", "src/remote/RemoteContact.cpp", true},
      {"clash", "src/remote/RemoteContact.cpp", true},
      {"check_geometry", "src/remote/RemoteMeasure.cpp", true},
      {"study_results", "src/remote/RemoteSimulation.cpp", true},
      {"contact_report", "src/remote/RemoteContact.cpp", true},
      {"check_fasteners", "src/remote/RemoteAssembly.cpp", true},
      {"check_drawing", "src/remote/RemoteDrawings.cpp", true},
      {"check_layout", "src/remote/RemoteCam.cpp", true},
      {"cam_verify", "src/remote/RemoteCam.cpp", true},
      // cam_simulate was on this list by its NAME. It is not a verdict RPC:
      // it plays the posted file to a cursor and reports what has come off by
      // that point — a scrubber, not a check, and its own doc row says so.
      // The verdict over the same simulation is cam_verify's, and that one
      // carries the receipt. A receipt manufactured here would be a claim
      // nobody made.
      {"compare_geometry", "src/remote/RemoteMeasure.cpp", true},
      {"run_motion_study", "src/remote/RemoteMotion.cpp", true},
      // Arrived with the tolerances round, and this list is why it did not
      // arrive unnoticed. Its own doc row had already reached the rule —
      // "anything not fully answerable is `unverified` WITH the reason and
      // never a pass" — in its own words; the receipt makes it the common
      // ones.
      {"check_fits", "src/remote/RemotePrintFit.cpp", true},
      // A requirement that is stale, unresolved or unchecked is an
      // unverifiable claim, never a pass (docs/requirements/README.md).
      {"check_requirements", "src/remote/RemoteRequirements.cpp", true},
      {"report_evidence", "src/remote/RemoteRequirements.cpp", true},
      // A study's setup against the planner's rules. Its pass never rolls
      // up verified: what a run refuses only after meshing is unverifiable
      // from here, and the receipt says so
      // (docs/simulation/README.md#checking-a-study).
      {"check_study", "src/remote/RemoteSimulation.cpp", true},
      {"verify_assertions", "src/remote/RemoteRequirements.cpp", true},
  };

  std::set<std::string> attachesReceipt;
  for (const SourceFile& f : SourcesUnder("src/remote", ".cpp"))
    // Every verdict answer's Receipt field is filled by ReceiptOf
    // (docs/scripting/rpc.md#an-answer-is-a-struct).
    if (f.text.find("ReceiptOf(") != std::string::npos)
      attachesReceipt.insert(Relative(f.path));

  std::vector<std::string> missing;
  for (const Verdict& v : kVerdictRpcs) {
    if (!v.wired)
      continue;
    if (!attachesReceipt.count(v.file))
      missing.push_back(std::string(v.method) + " (" + v.file + ")");
  }
  INFO("these are marked wired but their module attaches no receipt:\n"
       << [&] {
            std::string s;
            for (const std::string& m : missing)
              s += "  " + m + "\n";
            return s;
          }());
  CHECK(missing.empty());

  // The roll-up is only honest if `Unverifiable` is actually reachable. A
  // receipt surface where nothing is ever unverifiable has re-invented a
  // boolean with more words.
  bool anyUnverifiable = false;
  for (const SourceFile& f : SourcesUnder("src/remote", ".cpp"))
    if (f.text.find(".Unverifiable(") != std::string::npos)
      anyUnverifiable = true;
  CHECK(anyUnverifiable);
}

// Every boolean in core/Measure.cpp goes through BuildQuery.
//
// A measurement is a QUESTION, and OpenCASCADE's default answers it by
// EDITING the thing being measured — a boolean writes the p-curves it
// computes onto its arguments' edges. Two sweep threads asking about two
// pairs that share a body then write to the same edge at once, which cost
// about one run in five of tests/cncest6090_smoke.py as a heap corruption
// with no visible connection to any of this (see Measure.cpp's note above
// BuildQuery, and docs/inspect/README.md#query-booleans-are-non-destructive).
//
// The check is deliberately shallow: it does not try to see whether
// SetNonDestructive was called, only that no boolean is built the other way.
// The two-shape constructor `BRepAlgoAPI_Cut cut(a, b)` builds IMMEDIATELY,
// so it is exactly the form that cannot be corrected afterwards — and the
// form someone reaches for, because it is the short one. Default-construct
// and hand it to BuildQuery.
// Anywhere in src/: a boolean built by its two-shape constructor and THEN
// told to be non-destructive is destructive — the constructor has already
// built, and the flag is ignored. JogFeature and four sheet-metal helpers did
// exactly this; cad::BuildNonDestructive (cad/NonDestructiveBoolean.h) sets
// the flag before the build.
TEST_CASE("no boolean asks to be non-destructive after it has built",
          "[convention]") {
  const std::regex late(
      R"(BRepAlgoAPI_[A-Za-z]+\s+([A-Za-z_][A-Za-z0-9_]*)\s*\([^;]*\);\s*\n[^\n]*\b\1\.SetNonDestructive)");
  std::vector<std::string> offenders;
  for (const char* ext : {".cpp", ".h"})
    for (const SourceFile& f : SourcesUnder("src", ext))
      for (std::sregex_iterator it(f.text.begin(), f.text.end(), late), end;
           it != end; ++it)
        offenders.push_back(Relative(f.path) + ": " +
                            it->str().substr(0, it->str().find('\n')));
  INFO([&] {
    std::string s = "Build through cad::BuildNonDestructive instead:\n";
    for (const std::string& o : offenders)
      s += "  " + o + "\n";
    return s;
  }());
  CHECK(offenders.empty());
}

// Every section is built by cad::BuildSection. A BRepAlgoAPI_Section leaves
// the p-curves and the approximation out unless asked, and one plane through
// a thread flank then cost 609 s of CPU instead of 39
// (docs/performance/README.md#sections): a new call that builds one its own
// way brings that back, with the right answer, on parts no test reads.
TEST_CASE("every section is built through cad::BuildSection", "[convention]") {
  const std::regex decl(
      R"(\bBRepAlgoAPI_Section\s+([A-Za-z_][A-Za-z0-9_]*)\s*([;({]))");
  std::vector<std::string> offenders;
  size_t sections = 0;
  for (const char* ext : {".cpp", ".h"})
    for (const SourceFile& f : SourcesUnder("src", ext))
      for (std::sregex_iterator it(f.text.begin(), f.text.end(), decl), end;
           it != end; ++it) {
        sections++;
        const std::string name = (*it)[1].str();
        const std::string rest =
            f.text.substr(static_cast<size_t>(it->position()), 400);
        if ((*it)[2].str() != ";" ||
            rest.find("cad::BuildSection(" + name + ",") == std::string::npos)
          offenders.push_back(Relative(f.path) + ": " + it->str());
      }
  INFO([&] {
    std::string s = "Default-construct it and build through "
                    "cad::BuildSection (cad/NonDestructiveBoolean.h):\n";
    for (const std::string& o : offenders)
      s += "  " + o + "\n";
    return s;
  }());
  CHECK(sections > 0); // the pattern still finds the sections
  CHECK(offenders.empty());
}

// Every blend maker is declared under cad::LockBlendBuilder, on the line
// before it. OpenCASCADE's blend builder keeps scratch state in statics
// every thread shares, so two rounds building at once -- two parts of a
// project regenerating side by side as it opens -- read each other's
// numbers: the same file built a round in one session and failed it in the
// next (cad/KernelThreads.h, docs/modeling/README.md#one-blend-at-a-time).
// Shallow on purpose, like the boolean checks above: the lock is a local
// whose scope is the maker's, and the line before is where it goes.
TEST_CASE("every blend maker is built under the blend lock", "[convention]") {
  const std::regex maker(
      R"(\bBRepFilletAPI_Make(Fillet|Chamfer)\s+[A-Za-z_][A-Za-z0-9_]*\s*\()");
  std::vector<std::string> offenders;
  size_t makers = 0;
  for (const char* ext : {".cpp", ".h"})
    for (const SourceFile& f : SourcesUnder("src", ext))
      for (std::sregex_iterator it(f.text.begin(), f.text.end(), maker), end;
           it != end; ++it) {
        makers++;
        // The line before the maker's.
        const size_t at = static_cast<size_t>(it->position());
        const size_t eol = at == 0 ? std::string::npos : f.text.rfind('\n', at);
        std::string prev;
        if (eol != std::string::npos && eol > 0) {
          const size_t before = f.text.rfind('\n', eol - 1);
          const size_t from = before == std::string::npos ? 0 : before + 1;
          prev = f.text.substr(from, eol - from);
        }
        if (prev.find("cad::LockBlendBuilder()") == std::string::npos)
          offenders.push_back(Relative(f.path) + ": " + it->str());
      }
  INFO([&] {
    std::string s = "Declare `const auto blendLock = cad::LockBlendBuilder();` "
                    "on the line before:\n";
    for (const std::string& o : offenders)
      s += "  " + o + "\n";
    return s;
  }());
  CHECK(makers > 0); // the pattern still finds the makers
  CHECK(offenders.empty());
}

TEST_CASE("every boolean in Measure.cpp is built through BuildQuery",
          "[convention]") {
  const fs::path path =
      fs::path(TestSourceDir()) / "src" / "core" / "Measure.cpp";
  REQUIRE(fs::exists(path));
  std::ifstream f(path);
  std::stringstream ss;
  ss << f.rdbuf();
  const std::string text = ss.str();

  // `BRepAlgoAPI_Something name(` — the constructor-with-arguments form.
  // A bare `BRepAlgoAPI_Something name;` has no parenthesis and passes.
  const std::regex ctor(
      R"(BRepAlgoAPI_[A-Za-z]+\s+[A-Za-z_][A-Za-z0-9_]*\s*\()");
  std::vector<std::string> offenders;
  size_t line = 1;
  for (size_t i = 0, start = 0; i <= text.size(); i++) {
    if (i != text.size() && text[i] != '\n')
      continue;
    const std::string row = text.substr(start, i - start);
    // Comment lines are not code, and this rule has to be explainable in a
    // comment that names the form it forbids.
    const size_t firstNonSpace = row.find_first_not_of(" \t");
    const bool isComment = firstNonSpace != std::string::npos &&
                           row.compare(firstNonSpace, 2, "//") == 0;
    if (!isComment && std::regex_search(row, ctor))
      offenders.push_back(std::to_string(line) + ": " + row);
    start = i + 1;
    line++;
  }
  INFO("src/core/Measure.cpp builds a boolean without BuildQuery:\n" + [&] {
    std::string s;
    for (const std::string& o : offenders)
      s += "  " + o + "\n";
    return s;
  }());
  CHECK(offenders.empty());

  // ...and BuildQuery is still the thing that makes them safe. Without this
  // the rule above could be satisfied by a helper that forgot the flag.
  CHECK(text.find("op.SetNonDestructive(Standard_True);") != std::string::npos);
}

TEST_CASE("a check offers a fix only through fem::OfferFix", "[convention]") {
  // check_study's typed row reads every fix's params back strictly
  // (remote::StudyFixParams), and its test iterates fem::FixShape: a params
  // object built anywhere else is a shape that test never sees, refused
  // only when a user's study first hits it.
  std::vector<std::string> offenders;
  // A member written through an object (`p.fixParams = `), not the
  // declaration's own default.
  static const std::regex assign(
      R"((\.|->)fix(Params|Method)\s*(=[^=]|\[|\.(push_back|emplace|update|merge_patch)))");
  for (const std::string& ext : {".cpp", ".h"})
    for (const SourceFile& src : SourcesUnder("src", ext)) {
      const bool home = Relative(src.path) == "src/core/fem/FemCheck.cpp";
      bool inOffer = false;
      size_t line = 1;
      for (size_t i = 0, start = 0; i <= src.text.size(); i++) {
        if (i != src.text.size() && src.text[i] != '\n')
          continue;
        std::string row = src.text.substr(start, i - start);
        start = i + 1;
        const size_t n = line++;
        if (home && row.rfind("void OfferFix(", 0) == 0)
          inOffer = true;
        else if (inOffer && row.rfind("}", 0) == 0)
          inOffer = false;
        if (const size_t c = row.find("//"); c != std::string::npos)
          row.erase(c);
        if (!inOffer && std::regex_search(row, assign))
          offenders.push_back(Relative(src.path) + ":" + std::to_string(n) +
                              ": " + row);
      }
    }
  INFO("build a fix with fem::OfferFix (a new shape is a FixShape):\n" + [&] {
    std::string s;
    for (const std::string& o : offenders)
      s += "  " + o + "\n";
    return s;
  }());
  CHECK(offenders.empty());
}

TEST_CASE("nothing in src/ is named `near` or `far`", "[convention]") {
  // `windows.h` defines both as EMPTY macros — `#define far` / `#define near`,
  // unconditionally, in minwindef.h — and OpenCASCADE's headers pull it in on
  // Windows. A local called `far` therefore compiles everywhere we test and
  // fails only on the one platform nothing in CI builds: `double far = -1.0;`
  // expands to `double = -1.0;`.
  //
  // Found by hand on 2026-09-14 in Measure.cpp, MeshCollide.cpp,
  // FastenerActions.cpp and two GUI-test files — every one written long after
  // the Windows port proved it worked, because nothing since had cross-built.
  // Undefining the macros centrally does not survive the next `#include
  // <windows.h>`, so the rule is the name.
  std::vector<std::string> offenders;
  for (const std::string& ext : {".cpp", ".h"})
    for (const SourceFile& src : SourcesUnder("src", ext)) {
      size_t line = 1;
      for (size_t i = 0, start = 0; i <= src.text.size(); i++) {
        if (i != src.text.size() && src.text[i] != '\n')
          continue;
        std::string row = src.text.substr(start, i - start);
        start = i + 1;
        const size_t n = line++;
        // Prose says "near" and "far" constantly — this rule is about code,
        // so drop line comments and string literals before looking.
        if (const size_t c = row.find("//"); c != std::string::npos)
          row.erase(c);
        row = std::regex_replace(row, std::regex(R"("(\\.|[^"\\])*")"), "\"\"");
        // An identifier, not a word: `near` alone, never `nearest` or
        // `Mesh::Near`. `.near`/`->near` count — a member named `near` breaks
        // at its uses just the same.
        static const std::regex ident(R"((^|[^A-Za-z0-9_:])(near|far)\b)");
        if (std::regex_search(row, ident))
          offenders.push_back(Relative(src.path) + ":" + std::to_string(n) +
                              ": " + row);
      }
    }
  INFO("`near`/`far` are windows.h macros; rename these:\n" + [&] {
    std::string s;
    for (const std::string& o : offenders)
      s += "  " + o + "\n";
    return s;
  }());
  CHECK(offenders.empty());
}

TEST_CASE("a reference that does not resolve says why in one place",
          "[convention][toponaming]") {
  // "<what> '<name>' no longer exists" was built at every site that resolves
  // a face or an edge, so a face a cut had split in two said only that it
  // was gone, and the error could not name the pieces to choose between.
  // topo::UnresolvedReason (core/ElementHistory.h) is the one builder: it
  // says a split is a split, naming the cut and the pieces
  // (docs/modeling/toponaming.md#resolving-a-name).
  std::vector<std::string> offenders;
  for (const std::string& ext : {".cpp", ".h"})
    for (const SourceFile& src : SourcesUnder("src", ext)) {
      if (src.path.filename() == "ElementHistory.cpp")
        continue;
      std::istringstream lines(src.text);
      std::string line;
      int n = 0;
      while (std::getline(lines, line)) {
        n++;
        if (const size_t c = line.find("//"); c != std::string::npos)
          line.erase(c);
        if (line.find("' no longer exists") != std::string::npos)
          offenders.push_back(Relative(src.path) + ":" + std::to_string(n));
      }
    }
  INFO("build the message with topo::UnresolvedReason:\n" + [&] {
    std::string s;
    for (const std::string& o : offenders)
      s += "  " + o + "\n";
    return s;
  }());
  CHECK(offenders.empty());
}

TEST_CASE("a pick whose count changed says so in one place",
          "[convention][toponaming]") {
  // A reference that covers more or less than was picked is refused
  // (docs/modeling/toponaming.md#pick-counts) in one sentence per case,
  // built by topo::PickCountChanged and PieceNowWhole (core/PickCounts.cpp):
  // a feature building its own would say it differently, or not name the
  // re-pick its error row offers.
  std::vector<std::string> offenders;
  for (const std::string& ext : {".cpp", ".h"})
    for (const SourceFile& src : SourcesUnder("src", ext)) {
      if (src.path.filename() == "PickCounts.cpp")
        continue;
      std::istringstream lines(src.text);
      std::string line;
      int n = 0;
      while (std::getline(lines, line)) {
        n++;
        if (const size_t c = line.find("//"); c != std::string::npos)
          line.erase(c);
        for (const char* literal : {" when picked and is ", " picked) are one ",
                                    " no longer splits it"})
          if (line.find(literal) != std::string::npos)
            offenders.push_back(Relative(src.path) + ":" + std::to_string(n));
      }
    }
  INFO("build the message with topo::PickCountChanged:\n" + [&] {
    std::string s;
    for (const std::string& o : offenders)
      s += "  " + o + "\n";
    return s;
  }());
  CHECK(offenders.empty());
}

TEST_CASE("a toolbar glyph means one thing and a feature has one glyph",
          "[convention]") {
  // docs/ui/README.md#icons. The toolbars had grown five glyphs
  // that meant two different things each (Unfold and Fit, Loft and the arcs,
  // Thread and the sketch Circle, Derive and Offset, "more constraints" and
  // "pattern callout") and more beside, and the feature tree drew some
  // features with a different glyph from the button that creates them
  // (Revolve, Hole, Draft, Split). A glyph is how a person finds a tool
  // without reading, so neither kind of drift is cosmetic.
  //
  // Both now come from ONE table, ui/Icons.cpp (docs/ui/README.md#icons): the
  // tree answers through CommandIcon, so it cannot disagree with the button,
  // and what is left to check is the table itself.
  auto read = [](const char* rel) {
    std::ifstream f(fs::path(TestSourceDir()) / rel);
    std::stringstream ss;
    ss << f.rdbuf();
    return ss.str();
  };
  const std::string table = read("src/ui/Icons.cpp");
  REQUIRE(!table.empty());
  std::map<std::string, std::set<std::string>> commandsByGlyph;
  std::set<std::string> commands;
  const std::regex entry(
      R"re(\{"([a-z0-9_]+\.[a-z0-9_]+)",\s*(ICON_(?:FA|DS)_[A-Z0-9_]+)\})re");
  for (std::sregex_iterator it(table.begin(), table.end(), entry), end;
       it != end; ++it) {
    commandsByGlyph[(*it)[2]].insert((*it)[1]);
    commands.insert((*it)[1]);
  }
  REQUIRE(commands.size() > 100); // the parse found the table, not a handful

  // Commands that share a glyph because they are the SAME idea on different
  // bars. Anything else sharing one is a clash.
  const std::vector<std::set<std::string>> sameIdea = {
      {"view.section", "sketch.toggle_slice"}, // a cut at a plane
      {"part.simulation", "assembly.simulation"},
      {"part.extrude", "sketch.extrude"},
      {"part.revolve", "sketch.revolve"},
      {"part.hole", "sketch.hole", "drawing.dim_hole_callout", "job.drill"},
      {"part.mirror", "sketch.mirror"},
      {"part.pattern", "sketch.pattern", "drawing.dim_pattern_callout"},
      {"part.fillet", "sketch.fillet", "job.edge"},
      {"part.split", "sketch.split"}, // cut in two
      {"view.toggle_planes", "sketch.toggle_glyphs",
       "view.toggle_reference_geometry"},      // show or hide
      {"assembly.insert", "drawing.add_view"}, // put a thing in
      {"sim.run", "job.simulate"},             // run it
  };
  const auto groupOf = [&](const std::string& id) -> int {
    for (size_t g = 0; g < sameIdea.size(); g++)
      if (sameIdea[g].count(id))
        return static_cast<int>(g);
    return -1;
  };
  std::vector<std::string> clashes;
  for (const auto& [glyph, ids] : commandsByGlyph) {
    std::set<std::string> ideas; // a group index, or the command itself
    for (const std::string& id : ids) {
      const int g = groupOf(id);
      ideas.insert(g >= 0 ? "group" + std::to_string(g) : id);
    }
    if (ideas.size() > 1) {
      std::string line = glyph + ":";
      for (const std::string& id : ids)
        line += " " + id;
      clashes.push_back(line);
    }
  }
  INFO("One glyph, different tools. Pick a distinct glyph, or -- if they "
       "really are one idea on two bars -- add them to a group above:\n"
       << [&] {
            std::string s;
            for (const std::string& c : clashes)
              s += "  " + c + "\n";
            return s;
          }());
  CHECK(clashes.empty());

  // Every command a panel asks the table for is IN it: a misspelt one would
  // quietly show the unknown-command glyph on its tree row.
  std::vector<std::string> unknown;
  int asked = 0;
  const std::regex ask(
      R"re((?:CommandIcon\(|\{"[A-Za-z0-9]+", )"([a-z]+\.[a-z0-9_]+)")re");
  for (const char* rel :
       {"src/ui/FeatureTreePanel.cpp", "src/ui/OccurrencePanel.cpp",
        "src/ui/CamPanel.cpp", "src/ui/SketchToolbar.cpp"}) {
    const std::string text = read(rel);
    for (std::sregex_iterator it(text.begin(), text.end(), ask), end; it != end;
         ++it) {
      asked++;
      if (!commands.count((*it)[1]))
        unknown.push_back(std::string(rel) + ": " + std::string((*it)[1]));
    }
  }
  CHECK(asked > 40); // the tree's table, six mates, nine op types
  INFO("Not in src/ui/Icons.cpp:\n"
       << [&] {
            std::string s;
            for (const std::string& u : unknown)
              s += "  " + u + "\n";
            return s;
          }());
  CHECK(unknown.empty());
}

TEST_CASE("a command's icon comes from ui/Icons.cpp alone", "[convention]") {
  // Four hand-kept copies of "which glyph is this" had drifted: the mate list
  // disagreed with the assembly bar on four of six mates, and OpGlyph claimed
  // the job bar's glyphs while showing others (docs/ui/README.md#icons). The
  // glyph is now CommandIcon's, and nothing else may name one for a command:
  // not a toolbar button, a flyout variant, or the three tree-row tables.
  const auto read = [](const char* rel) {
    std::ifstream f(fs::path(TestSourceDir()) / rel);
    std::stringstream ss;
    ss << f.rdbuf();
    REQUIRE(!ss.str().empty());
    return ss.str();
  };
  std::vector<std::string> named;

  // A glyph literal as the first argument of a command button — it still
  // compiles, since "###tb_*" concatenates onto it, and would show two
  // glyphs — or as a flyout variant's first field.
  const std::string toolbar = read("src/ui/Toolbar.cpp");
  const std::regex button(
      R"(\b(CommandButton|btn|mateBtn|bcBtn|dimBtn|conBtn|toolBtn)\(\s*(state,\s*)?ICON_(FA|DS)_\w+)");
  const std::regex variant(R"(\{\{?\s*ICON_(FA|DS)_\w+)");
  for (const std::regex* re : {&button, &variant})
    for (std::sregex_iterator it(toolbar.begin(), toolbar.end(), *re), end;
         it != end; ++it)
      named.push_back("src/ui/Toolbar.cpp: " + it->str());

  // The tree-row tables: each must answer through CommandIcon.
  for (const auto& [rel, fn] :
       {std::pair{"src/ui/FeatureTreePanel.cpp", "const char* FeatureIcon("},
        std::pair{"src/ui/OccurrencePanel.cpp", "const char* MateGlyph("},
        std::pair{"src/ui/CamPanel.cpp", "const char* OpGlyph("}}) {
    const std::string text = read(rel);
    const size_t at = text.find(fn);
    REQUIRE(at != std::string::npos); // renamed? then follow it here
    const std::string body = text.substr(at, text.find("\n}\n", at) - at);
    for (const char* prefix : {"ICON_FA_", "ICON_DS_"})
      if (body.find(prefix) != std::string::npos)
        named.push_back(std::string(rel) + ": " + fn + " names a glyph");
  }
  INFO([&] {
    std::string s = "Name the glyph in src/ui/Icons.cpp instead:\n";
    for (const std::string& n : named)
      s += "  " + n + "\n";
    return s;
  }());
  CHECK(named.empty());
}

// A doc cited from the code, a test, a tool or another doc must exist, and
// so must the heading an `#anchor` names. 1,129 such references explain WHY
// the code is shaped the way it is, and nothing checked them: a doc that was
// renamed or folded into another left every comment citing it pointing at
// nothing (docs/README.md says how the docs are organised).
TEST_CASE("every doc a file cites exists, down to its heading",
          "[convention][docs]") {
  const fs::path repo(TestSourceDir());
  const auto slurp = [](const fs::path& p) {
    std::ifstream f(p);
    std::stringstream ss;
    ss << f.rdbuf();
    return ss.str();
  };
  // GitHub's heading anchor: lower case, punctuation dropped (hyphens and
  // underscores kept), spaces to hyphens.
  const auto anchorsOf = [&](const fs::path& md) {
    std::set<std::string> out;
    std::istringstream in(slurp(md));
    std::map<std::string, int> seen;
    bool fence = false;
    for (std::string line; std::getline(in, line);) {
      if (line.rfind("```", 0) == 0)
        fence = !fence;
      if (fence || line.empty() || line[0] != '#')
        continue;
      size_t i = line.find_first_not_of('#');
      std::string slug;
      for (char c : line.substr(i)) {
        const unsigned char u = static_cast<unsigned char>(c);
        if (std::isalnum(u) || u >= 0x80)
          slug += static_cast<char>(std::tolower(u));
        else if (c == ' ' || c == '-')
          slug += '-';
        else if (c == '_')
          slug += '_';
      }
      while (!slug.empty() && slug.front() == '-')
        slug.erase(slug.begin());
      // Non-ASCII punctuation (dashes, ›, quotes, …, ×) is dropped by
      // GitHub; the bytes were kept above only so letters like "ö" survive.
      for (const std::string dash :
           {"\xe2\x80\x94", "\xe2\x80\x93", "\xe2\x80\xba", "\xe2\x80\xb9",
            "\xc2\xbb", "\xc2\xab", "\xe2\x80\x9c", "\xe2\x80\x9d",
            "\xe2\x80\x98", "\xe2\x80\x99", "\xe2\x80\xa6", "\xc3\x97"})
        for (size_t at; (at = slug.find(dash)) != std::string::npos;)
          slug.erase(at, dash.size());
      const int n = seen[slug]++;
      out.insert(n == 0 ? slug : slug + "-" + std::to_string(n));
    }
    return out;
  };

  std::vector<std::string> broken;
  const auto check = [&](const std::string& from, const fs::path& target,
                         const std::string& anchor, const std::string& as) {
    std::error_code ec;
    if (!fs::exists(target, ec)) {
      broken.push_back(from + ": " + as + " does not exist");
      return;
    }
    if (!anchor.empty() && target.extension() == ".md" &&
        !anchorsOf(target).contains(anchor))
      broken.push_back(from + ": " + as + " has no heading #" + anchor);
  };

  // Repo-rooted citations, anywhere: a path under docs/ or generators/
  // ending in .md, optionally followed by `#anchor`.
  // Optionally written relative to the citing file (`../../docs/...`).
  const std::regex cited(
      R"((?:^|[^A-Za-z0-9_./-])((?:\.\./)*)((?:docs|generators)/[A-Za-z0-9_./-]+\.md)(#[a-z0-9_-]+)?)");
  // Relative links inside markdown: [text](target).
  const std::regex link(R"(\]\(([^)\s]+)\))");

  const std::set<std::string> exts = {
      ".cpp",  ".h",     ".py",    ".md",   ".sh",    ".txt",  ".yml",
      ".rgen", ".rchit", ".frag",  ".vert", ".glsl",  ".json", ".csv",
      ".comp", ".rmiss", ".rahit", ".rint", ".rcall", ".nix",  ".toml"};
  std::vector<fs::path> files;
  for (const char* top : {"src", "tests", "tools", "benchmarks", "generators",
                          "docs", ".github", "assets"}) {
    const fs::path root = repo / top;
    if (!fs::exists(root))
      continue;
    for (const auto& e : fs::recursive_directory_iterator(root)) {
      const std::string s = e.path().string();
      if (!e.is_regular_file() || !exts.contains(e.path().extension()) ||
          s.find("thirdparty") != std::string::npos ||
          s.find("/golden/") != std::string::npos ||
          s.find("/results/") != std::string::npos ||
          // Copied unchanged from another repository, citing its docs
          // (docs/modeling/README.md#kernel-cases).
          s.find("/kernel_cases/solidc") != std::string::npos)
        continue;
      files.push_back(e.path());
    }
  }
  for (const char* top : {"CLAUDE.md", "README.md", "CONTRIBUTING.md",
                          "CMakeLists.txt", "THIRD_PARTY.md", "shell.nix"})
    files.push_back(repo / top);

  // A path broken across two comment lines is invisible to the check above
  // (and to any search for the page), so it is refused outright.
  const std::regex split(
      R"(((?:docs|generators)/[A-Za-z0-9_/-]*)[ \t]*\n[ \t]*(?://|#)[ \t]*([A-Za-z0-9_./-]*\.md))");

  for (const fs::path& file : files) {
    const std::string text = slurp(file);
    const std::string from = Relative(file);
    for (std::sregex_iterator it(text.begin(), text.end(), split), end;
         it != end; ++it)
      broken.push_back(from + ": " + (*it)[1].str() + (*it)[2].str() +
                       " is split across two lines; keep a path on one");
    for (std::sregex_iterator it(text.begin(), text.end(), cited), end;
         it != end; ++it) {
      const std::string up = (*it)[1].str(), path = (*it)[2].str();
      const std::string anchor =
          (*it)[3].matched ? (*it)[3].str().substr(1) : std::string();
      const fs::path target =
          up.empty() ? repo / path
                     : (file.parent_path() / up / path).lexically_normal();
      check(from, target, anchor, up + path + (*it)[3].str());
    }
    if (file.extension() != ".md")
      continue;
    for (std::sregex_iterator it(text.begin(), text.end(), link), end;
         it != end; ++it) {
      std::string target = (*it)[1].str();
      if (target.rfind("http", 0) == 0 || target.rfind("mailto:", 0) == 0)
        continue;
      std::string anchor;
      if (const size_t hash = target.find('#'); hash != std::string::npos) {
        anchor = target.substr(hash + 1);
        target = target.substr(0, hash);
      }
      const fs::path resolved =
          target.empty() ? file : (file.parent_path() / target);
      check(from, resolved.lexically_normal(), anchor, (*it)[1].str());
    }
  }
  INFO([&] {
    std::string s = "Broken doc references:\n";
    for (const std::string& b : broken)
      s += "  " + b + "\n";
    return s;
  }());
  CHECK(broken.empty());
}

namespace {
// Each line of `text` with its line comment dropped, numbered from 1.
std::vector<std::pair<size_t, std::string>> CodeLines(const std::string& text) {
  std::vector<std::pair<size_t, std::string>> out;
  size_t line = 1;
  for (size_t i = 0, start = 0; i <= text.size(); i++) {
    if (i != text.size() && text[i] != '\n')
      continue;
    std::string row = text.substr(start, i - start);
    start = i + 1;
    if (const size_t c = row.find("//"); c != std::string::npos)
      row.erase(c);
    out.emplace_back(line++, row);
  }
  return out;
}
} // namespace

TEST_CASE("OCC's signal handlers are armed in one place", "[convention]") {
  // A signal's disposition is per PROCESS, and OCC's handler, outside an
  // OCC_CATCH_SIGNALS scope, prints "no catch was found" and calls exit(1).
  // A dozen call sites armed it directly, and after the first one a crash
  // anywhere left no crash report and no stack -- found by
  // hostile_params_smoke --self-test, whose planted SIGSEGV came back
  // "ended without a crash report". ArmOccSignalHandlers (cad/OccSignals.cpp)
  // puts the crash handler back and defers to OCC's only inside its scopes.
  std::vector<std::string> offenders;
  for (const std::string& ext : {".cpp", ".h"})
    for (const SourceFile& src : SourcesUnder("src", ext)) {
      if (Relative(src.path) == "src/cad/OccSignals.cpp")
        continue;
      for (const auto& [n, row] : CodeLines(src.text))
        if (row.find("SetSignal(") != std::string::npos ||
            row.find("SetThreadLocalSignal(") != std::string::npos)
          offenders.push_back(Relative(src.path) + ":" + std::to_string(n) +
                              ": " + row);
    }
  INFO("call ArmOccSignalHandlers() (cad/CADKernel.h) instead:\n" + [&] {
    std::string s;
    for (const std::string& o : offenders)
      s += "  " + o + "\n";
    return s;
  }());
  CHECK(offenders.empty());
}

TEST_CASE("a volume is integrated through cad::Integrate", "[convention]") {
  // BRepGProp's fixed rule runs one Gauss rule across a trimmed face's knots
  // and is wrong there without saying so: a tube with nine bars through its
  // wall measured 0.56 mm3 heavy. cad::Integrate checks such a face with a
  // second estimate and says how far off it can be
  // (docs/inspect/README.md#the-face-by-face-integrator); a direct caller
  // would bring the silent figure back. A face's area used to choose or
  // sort faces may still call SurfaceProperties.
  const std::regex use(
      R"(\bBRepGProp::VolumeProperties(Gen)?\b|\bBRepGProp_Vinert\b(?!\.hxx))");
  std::vector<std::string> offenders;
  for (const std::string& ext : {".cpp", ".h"})
    for (const SourceFile& src : SourcesUnder("src", ext)) {
      if (Relative(src.path) == "src/cad/Integrate.cpp")
        continue;
      for (const auto& [n, row] : CodeLines(src.text))
        if (std::regex_search(row, use))
          offenders.push_back(Relative(src.path) + ":" + std::to_string(n) +
                              ": " + row);
    }
  INFO("measure through CADShape::Volume / ComputeMassProps, or "
       "cad::Integrate / cad::VolumeOf (cad/Integrate.h), instead:\n" +
       [&] {
         std::string s;
         for (const std::string& o : offenders)
           s += "  " + o + "\n";
         return s;
       }());
  CHECK(offenders.empty());
}

TEST_CASE("a spline's knots and domain come from SplineKnots and "
          "SplineDomain alone",
          "[convention][sketch]") {
  // A spline carries its own knots (docs/sketching/README.md#representation).
  // Code that rebuilt the clamped-uniform vector from the pole count, or
  // took the domain as `poles - degree`, read a spline with stored knots as
  // another curve -- right on every old file, wrong on the new ones.
  const std::regex use(
      R"(\bClampedUniformKnots\s*\(|-\s*(sketch::)?BSplineDegree\s*\()");
  std::vector<std::string> offenders;
  for (const std::string& ext : {".cpp", ".h"})
    for (const SourceFile& src : SourcesUnder("src", ext)) {
      const std::string rel = Relative(src.path);
      // The accessors themselves, and the writer's "is it the default?".
      const bool owner = rel == "src/core/features/SketchFeature.h";
      for (const auto& [n, row] : CodeLines(src.text)) {
        if (!std::regex_search(row, use))
          continue;
        if (owner || (rel == "src/core/io/SerializeFeatures.cpp" &&
                      row.find("ClampedUniformKnots") != std::string::npos))
          continue;
        offenders.push_back(rel + ":" + std::to_string(n) + ": " + row);
      }
    }
  INFO("read a spline's knots through sketch::SplineKnots and its domain "
       "through sketch::SplineDomain (core/features/SketchFeature.h):\n" +
       [&] {
         std::string s;
         for (const std::string& o : offenders)
           s += "  " + o + "\n";
         return s;
       }());
  CHECK(offenders.empty());
}

TEST_CASE("a curve is sampled through cad::SampleCurve", "[convention]") {
  // GCPnts_QuasiUniformDeflection judges a span by its end tangents, and on
  // OCC 7.6 (what Ubuntu 24.04 ships, and CI tests) a span that ends where
  // it began comes back as its two ends: a cam's section became a chord
  // across the cam. cad::SampleCurve checks each chord and resamples one
  // that strays; a direct caller would bring the collapse back unseen,
  // because nix's OCC 7.9 does not show it.
  const std::regex use(R"(\bGCPnts_QuasiUniformDeflection\b(?!\.hxx))");
  std::vector<std::string> offenders;
  for (const std::string& ext : {".cpp", ".h"})
    for (const SourceFile& src : SourcesUnder("src", ext)) {
      if (Relative(src.path) == "src/cad/CurveSample.cpp")
        continue;
      for (const auto& [n, row] : CodeLines(src.text))
        if (std::regex_search(row, use))
          offenders.push_back(Relative(src.path) + ":" + std::to_string(n) +
                              ": " + row);
    }
  INFO("sample through cad::SampleCurve (cad/CurveSample.h) instead:\n" + [&] {
    std::string s;
    for (const std::string& o : offenders)
      s += "  " + o + "\n";
    return s;
  }());
  CHECK(offenders.empty());
}

TEST_CASE("a deliberate refusal throws std::runtime_error", "[convention]") {
  // The dispatcher labels a logic_error (invalid_argument, out_of_range, ...)
  // `internal`: the handler fell over rather than refused
  // (remote/RpcErrors.h, docs/scripting/rpc.md#structured-errors). So code
  // that refuses a caller throws runtime_error, and a logic_error is thrown
  // only where reaching it IS a bug: an enum value no table names, a
  // MethodDoc row the grammar cannot read, a reflection handed to a
  // placement write-back (hand::RequireProper).
  const std::set<std::string> internalOnly = {
      "src/core/Handedness.h", "src/core/cam/CamNames.cpp",
      "src/remote/RpcContract.cpp", "src/remote/RemoteDispatch.cpp",
      "src/remote/ReturnsCheck.cpp",
      // an answer built as JSON elsewhere read into its result struct, or a
      // material/kind list a struct names member by member: a miss is a
      // struct out of step with its builder (docs/scripting/rpc.md
      // #an-answer-is-a-struct)
      "src/remote/RpcResult.h", "src/remote/RemoteAssembly.cpp",
      "src/remote/RemoteCatalog.cpp", "src/remote/RemoteMeasure.cpp",
      "src/remote/RemoteRequirementDetail.cpp", "src/remote/RemoteModeling.cpp",
      "src/remote/RemotePrint.cpp", "src/remote/RemoteSheetMetal.cpp",
      "src/remote/RemoteTube.cpp"};
  static const std::regex logicThrow(
      R"(throw\s+std::(logic_error|invalid_argument|out_of_range|)"
      R"(length_error|domain_error)\b)");
  std::vector<std::string> offenders;
  for (const std::string& ext : {".cpp", ".h"})
    for (const SourceFile& src : SourcesUnder("src", ext)) {
      if (internalOnly.contains(Relative(src.path)))
        continue;
      for (const auto& [n, row] : CodeLines(src.text))
        if (std::regex_search(row, logicThrow))
          offenders.push_back(Relative(src.path) + ":" + std::to_string(n) +
                              ": " + row);
    }
  INFO("a refusal is a std::runtime_error, or the dispatcher reports it as "
       "an internal error:\n" +
       [&] {
         std::string s;
         for (const std::string& o : offenders)
           s += "  " + o + "\n";
         return s;
       }());
  CHECK(offenders.empty());
}

TEST_CASE("an RPC integer parameter is read through remote::IntParam",
          "[convention]") {
  // `.get<int>()` on a parameter NARROWS: 2^64 arrives as a double and came
  // out INT_MIN, so compare_geometry {a: 2^64} was refused as "body index
  // -2147483648 out of range" -- a value nobody sent -- and an integer past
  // 2^31 wraps to a small one, a valid index nobody asked for
  // (hostile_params_smoke). IntParam refuses what is not a whole number in
  // range and names the value given. A site that has range-checked the value
  // as a long long first, or reads the app's own JSON, says so on its line.
  std::vector<std::string> offenders;
  for (const SourceFile& src : SourcesUnder("src/remote", ".cpp")) {
    size_t line = 1;
    for (size_t i = 0, start = 0; i <= src.text.size(); i++) {
      if (i != src.text.size() && src.text[i] != '\n')
        continue;
      const std::string row = src.text.substr(start, i - start);
      start = i + 1;
      const size_t n = line++;
      if (row.find(".get<int>()") != std::string::npos &&
          row.find("// checked") == std::string::npos)
        offenders.push_back(Relative(src.path) + ":" + std::to_string(n) +
                            ": " + row);
    }
  }
  INFO("read these through remote::IntParam (RemoteHelpers.h):\n" + [&] {
    std::string s;
    for (const std::string& o : offenders)
      s += "  " + o + "\n";
    return s;
  }());
  CHECK(offenders.empty());
}

TEST_CASE("no environment variable or CMake option keeps the old prefix",
          "[convention]") {
  // Users set these (the MCP server's port, the watchdog, packagers' build
  // options), so a second prefix is a second name for one thing. Spelt in
  // two halves so this file does not match itself.
  const std::string old = std::string("DESIGN") + "ER_";
  const fs::path repo(TestSourceDir());
  const std::set<std::string> exts = {
      ".cpp", ".h",    ".py",  ".md",  ".sh", ".txt",   ".yml", ".yaml",
      ".nix", ".toml", ".xml", ".nsi", ".in", ".cmake", ".json"};
  std::vector<fs::path> files;
  for (const char* top :
       {"src", "tests", "tools", "python", "packaging", "nix", "benchmarks",
        "generators", "docs", ".github", ".githooks", "cmake"}) {
    const fs::path root = repo / top;
    if (!fs::exists(root))
      continue;
    for (const auto& e : fs::recursive_directory_iterator(root)) {
      const std::string s = e.path().string();
      if (e.is_regular_file() && exts.contains(e.path().extension()) &&
          s.find("thirdparty") == std::string::npos &&
          s.find("__pycache__") == std::string::npos &&
          s.find("/.flatpak-builder/") == std::string::npos)
        files.push_back(e.path());
    }
  }
  for (const char* top :
       {"CMakeLists.txt", "flake.nix", "shell.nix", "pyproject.toml",
        "README.md", "CLAUDE.md", "CONTRIBUTING.md", "THIRD_PARTY.md"})
    files.push_back(repo / top);

  std::vector<std::string> found;
  for (const fs::path& file : files) {
    std::ifstream f(file);
    size_t n = 0;
    for (std::string line; std::getline(f, line);) {
      ++n;
      if (line.find(old) != std::string::npos)
        found.push_back(Relative(file) + ":" + std::to_string(n));
    }
  }
  INFO([&] {
    std::string s = "Rename to LOBOLE_:\n";
    for (const std::string& h : found)
      s += "  " + h + "\n";
    return s;
  }());
  CHECK(found.empty());
}

TEST_CASE("the version is written once, in VERSION", "[convention]") {
  const fs::path repo(TestSourceDir());
  const auto slurp = [&](const char* rel) {
    std::ifstream f(repo / rel);
    std::stringstream ss;
    ss << f.rdbuf();
    return ss.str();
  };
  std::string version = slurp("VERSION");
  while (!version.empty() &&
         std::isspace(static_cast<unsigned char>(version.back())))
    version.pop_back();
  REQUIRE(std::regex_match(version, std::regex(R"(\d+\.\d+\.\d+)")));

  // The newest <release> comes first; it is what a tag of this version
  // ships, and release.yml refuses a tag the metainfo does not name.
  const std::string meta = slurp("packaging/org.lobole.Lobole.metainfo.xml");
  std::smatch m;
  REQUIRE(
      std::regex_search(meta, m, std::regex(R"(<release version="([^"]+)\")")));
  CHECK(m[1].str() == version);

  // Everything else reads the file; a literal would drift from it. The
  // cross build also pins its Boost, so there only the reading is checked.
  for (const char* rel :
       {"flake.nix", "pyproject.toml", "packaging/windows/installer.nix",
        "packaging/windows/cross-app.nix"}) {
    INFO(rel);
    const std::string text = slurp(rel);
    CHECK(std::regex_search(
        text, std::regex(R"((fileContents |file = ")\S*VERSION)")));
    if (std::string(rel) != "packaging/windows/cross-app.nix")
      CHECK_FALSE(
          std::regex_search(text, std::regex(R"((^|\n)\s*version\s*=\s*"\d)")));
  }
  CHECK(slurp("CMakeLists.txt").find("project(designer VERSION ${") !=
        std::string::npos);
}

namespace {
// Every background-job kind the code gives a job, kind -> the file that does:
// `->kind = "x"`, a `k...Kind = "x"` constant (a header's too), or a payload's
// `std::string kind = "x"` default that the job copies (`insertion`).
std::map<std::string, std::string> JobKinds() {
  const std::regex assigned(R"re(->kind = "([a-z_-]+)";)re");
  const std::regex constant(
      R"re(constexpr const char\* k\w*Kind = "([a-z_-]+)";)re");
  const std::regex member(R"re(std::string kind = "([a-z_-]+)";)re");
  std::map<std::string, std::string> kinds;
  for (const char* dir : {"src/ui", "src/remote"})
    for (const char* ext : {".cpp", ".h"})
      for (const SourceFile& f : SourcesUnder(dir, ext))
        for (const std::regex* re : {&assigned, &constant, &member})
          for (std::sregex_iterator it(f.text.begin(), f.text.end(), *re), end;
               it != end; ++it)
            kinds.emplace((*it)[1].str(), Relative(f.path));
  return kinds;
}
} // namespace

TEST_CASE("every background job kind is in background_jobs' row",
          "[convention]") {
  // background_jobs lists the kinds a caller can see and cancel_background_job
  // takes; a kind missing from its row is a job a caller meets and cannot
  // look up (`contact`, contact_report's async sweep, was). Every kind a
  // job is given -- `->kind = "x"` or a `k...Kind = "x"` constant -- must be
  // named in the row as `x`.
  const std::map<std::string, std::string> kinds = JobKinds();
  REQUIRE(kinds.size() > 10);

  std::string row;
  for (const SourceFile& f : SourcesUnder("src/remote", ".cpp")) {
    const size_t at = f.text.find("{\"background_jobs\",");
    if (at == std::string::npos)
      continue;
    const size_t stop = f.text.find("\n    {\"", at + 1);
    // The literals joined, so a name split across two of them still reads.
    row = std::regex_replace(f.text.substr(at, stop - at),
                             std::regex("\"\\s*\n\\s*\""), "");
  }
  REQUIRE(!row.empty());
  std::string missing;
  for (const auto& [kind, where] : kinds)
    if (row.find("`" + kind + "`") == std::string::npos)
      missing += "  `" + kind + "` (" + where + ")\n";
  INFO("background_jobs' row does not name these job kinds:\n" << missing);
  CHECK(missing.empty());
}

TEST_CASE("every job kind states its cancel and names a test of it",
          "[convention]") {
  // docs/ui/long-operations.md#the-cancel-rule: one rule for every kind, and
  // one table saying what a cancel of each keeps. A kind registered without
  // a row is a cancel nobody decided; a row without a test is a decision
  // nothing holds. Each row names, in backticks, at least one test that
  // exercises the cancel: a Catch2 title, a GUI test `category/name`, or a
  // smoke `file.py::function`.
  const std::map<std::string, std::string> kinds = JobKinds();
  REQUIRE(kinds.count("feature") == 1);
  std::ifstream in(fs::path(TestSourceDir()) / "docs/ui/long-operations.md");
  REQUIRE(in.good());
  std::map<std::string, std::pair<std::string, std::string>> rows;
  bool inSection = false;
  for (std::string line; std::getline(in, line);) {
    if (line.rfind("## ", 0) == 0)
      inSection = line == "## The cancel rule";
    if (!inSection || line.rfind("| `", 0) != 0)
      continue;
    std::vector<std::string> cells;
    std::stringstream ss(line.substr(1));
    for (std::string c; std::getline(ss, c, '|');)
      cells.push_back(c);
    if (cells.size() < 3)
      continue;
    std::smatch m;
    if (std::regex_search(cells[0], m, std::regex("`([a-z_-]+)`")))
      rows[m[1].str()] = {cells[1], cells[2]};
  }
  REQUIRE(rows.size() > 10);

  // What the tests hold, the literals joined so a title split across two
  // of them still reads.
  std::string catchText, guiText;
  for (const SourceFile& f : SourcesUnder("tests", ".cpp"))
    catchText += std::regex_replace(f.text, std::regex("\"\\s*\n\\s*\""), "");
  for (const SourceFile& f : SourcesUnder("src/app/guitests", ".cpp"))
    guiText += f.text;
  const auto resolves = [&](const std::string& ref) {
    if (const size_t at = ref.find(".py::"); at != std::string::npos) {
      const fs::path py =
          fs::path(TestSourceDir()) / "tests" / (ref.substr(0, at) + ".py");
      std::ifstream f(py);
      const std::string text((std::istreambuf_iterator<char>(f)),
                             std::istreambuf_iterator<char>());
      return !text.empty() &&
             text.find("def " + ref.substr(at + 5) + "(") != std::string::npos;
    }
    if (const size_t slash = ref.find('/');
        slash != std::string::npos && ref.find(' ') == std::string::npos)
      return std::regex_search(
          guiText, std::regex("\"" + ref.substr(0, slash) + "\",\\s*\"" +
                              ref.substr(slash + 1) + "\""));
    return catchText.find("TEST_CASE(\"" + ref + "\"") != std::string::npos;
  };
  std::string problems;
  for (const auto& [kind, where] : kinds) {
    const auto row = rows.find(kind);
    if (row == rows.end()) {
      problems += "  `" + kind + "` (" + where + "): no row\n";
      continue;
    }
    if (row->second.first.find_first_not_of(" ") == std::string::npos)
      problems += "  `" + kind + "`: no outcome stated\n";
    const std::string& tests = row->second.second;
    size_t named = 0;
    const std::regex tick("`([^`]+)`");
    for (std::sregex_iterator it(tests.begin(), tests.end(), tick), end;
         it != end; ++it) {
      named++;
      if (!resolves((*it)[1].str()))
        problems += "  `" + kind + "`: no test `" + (*it)[1].str() + "`\n";
    }
    if (named == 0)
      problems += "  `" + kind + "`: names no test of its cancel\n";
  }
  for (const auto& [kind, row] : rows)
    if (kinds.count(kind) == 0)
      problems += "  `" + kind + "`: a row for a kind no job is given\n";
  INFO("the cancel table (docs/ui/long-operations.md#the-cancel-rule):\n"
       << problems);
  CHECK(problems.empty());
}

namespace {
// `code` with every string and character literal's contents blanked (raw
// strings too), so a brace inside one -- "{feature_id}" -- does not count.
std::string WithoutLiterals(const std::string& code) {
  std::string out = code;
  for (size_t i = 0; i < out.size(); ++i) {
    if (out[i] == 'R' && i + 1 < out.size() && out[i + 1] == '"' &&
        (i == 0 || !(std::isalnum(static_cast<unsigned char>(out[i - 1])) ||
                     out[i - 1] == '_'))) {
      const size_t open = out.find('(', i + 2);
      if (open == std::string::npos)
        break;
      const std::string close = ")" + out.substr(i + 2, open - (i + 2)) + "\"";
      const size_t end = out.find(close, open);
      if (end == std::string::npos)
        break;
      for (size_t k = open + 1; k < end; ++k)
        if (out[k] != '\n')
          out[k] = ' ';
      i = end + close.size() - 1;
      continue;
    }
    if (out[i] != '"' && out[i] != '\'')
      continue;
    // A digit separator (1'000) is not a character literal.
    if (out[i] == '\'' && i > 0 &&
        std::isxdigit(static_cast<unsigned char>(out[i - 1])))
      continue;
    const char quote = out[i];
    size_t k = i + 1;
    for (; k < out.size() && out[k] != quote && out[k] != '\n'; ++k) {
      if (out[k] == '\\' && k + 1 < out.size()) {
        out[k] = ' ';
        ++k;
      }
      out[k] = ' ';
    }
    i = k;
  }
  return out;
}

// The body of the outermost FUNCTION around `pos` in `code` (comments and
// literals already blanked): the outermost enclosing brace that does not
// open a namespace, class, struct, union or enum. A lambda inside a function
// is part of the function. Empty at namespace or class scope.
std::string EnclosingFunctionBody(const std::string& code, size_t pos) {
  static const std::regex scope(R"(\b(namespace|class|struct|union|enum)\b)");
  std::vector<size_t> open;
  for (size_t i = 0; i < pos && i < code.size(); ++i) {
    if (code[i] == '{')
      open.push_back(i);
    else if (code[i] == '}' && !open.empty())
      open.pop_back();
  }
  for (const size_t brace : open) {
    const size_t headStart = code.find_last_of(";{}", brace - 1);
    const std::string head = code.substr(
        headStart == std::string::npos ? 0 : headStart + 1,
        brace - (headStart == std::string::npos ? 0 : headStart + 1));
    if (std::regex_search(head, scope) ||
        head.find("extern") != std::string::npos)
      continue;
    return BlockAfter(code, brace);
  }
  return {};
}
} // namespace

TEST_CASE("every path that adds a feature checks the feature limit first",
          "[convention]") {
  // A part holds at most readctx::kMaxPartFeatures, and a file listing more
  // is refused on load. add_feature, batch, derive_occurrence and the tool
  // window refused past it, but beginning a sketch, importing a DXF into a
  // sketch, inserting a template and split_for_printing built their
  // AddFeatureCommand without asking, so the app could save a part it would
  // not open (docs/versioning/README.md#what-a-load-refuses). Every
  // function that builds one calls readctx::CheckFeatureRoom.
  const std::string sample =
      "namespace a { struct S { int x; };\n"
      "void f() { auto l = [&] { g(\"{\"); h<AddFeatureCommand>(1); }; }\n"
      "void k() { CheckFeatureRoom(d, 1); }\n}";
  const std::string clean = WithoutLiterals(CodeOnly(sample));
  const std::string body =
      EnclosingFunctionBody(clean, clean.find("AddFeatureCommand"));
  REQUIRE(body.rfind("{ auto l", 0) == 0); // f's body, lambda and all
  CHECK(body.find("CheckFeatureRoom(") == std::string::npos);
  CHECK(EnclosingFunctionBody(clean, clean.find("CheckFeatureRoom"))
            .find("CheckFeatureRoom(") != std::string::npos);

  static const std::regex builds(
      R"(\bAddFeatureCommand\s*>\s*\(|\bnew\s+AddFeatureCommand\b|)"
      R"(\bAddFeatureCommand\s+[A-Za-z_]\w*\s*[({])");
  const std::set<std::string> exempt = {"src/core/Command.h",
                                        "src/core/Command.cpp"};
  std::vector<std::string> offenders;
  size_t sites = 0;
  for (const std::string& ext : {".cpp", ".h"})
    for (const SourceFile& src : SourcesUnder("src", ext)) {
      const std::string rel = Relative(src.path);
      // The GUI suite builds its fixtures; it is not a path a person takes.
      if (exempt.contains(rel) || rel.rfind("src/app/guitests/", 0) == 0)
        continue;
      const std::string code = WithoutLiterals(CodeOnly(src.text));
      for (std::sregex_iterator it(code.begin(), code.end(), builds), end;
           it != end; ++it) {
        ++sites;
        const size_t at = static_cast<size_t>(it->position());
        if (EnclosingFunctionBody(code, at).find("CheckFeatureRoom(") ==
            std::string::npos)
          offenders.push_back(
              rel + ":" +
              std::to_string(std::count(code.begin(), code.begin() + at, '\n') +
                             1));
      }
    }
  CHECK(sites > 5); // the scan still finds the paths it guards
  INFO("call readctx::CheckFeatureRoom(doc, n) (core/io/ReadContext.h) in "
       "the function, before its first change:\n" +
       [&] {
         std::string s;
         for (const std::string& o : offenders)
           s += "  " + o + "\n";
         return s;
       }());
  CHECK(offenders.empty());
}

TEST_CASE("no range-for iterates into a temporary through a call",
          "[convention]") {
  // `for (const json& r : Call(...).at("rows"))` binds the range to what
  // at() returns, a reference into Call's result -- a temporary that is gone
  // before the loop's first step. C++23's P2718 extends it, and GCC 15 does,
  // so the nix build (GCC 16) and Ubuntu 26.04 passed; Ubuntu 24.04's GCC 13
  // read freed memory: five requirement tests found no row, and the reader
  // cases crashed in `expect.value("counts", ...).items()`. A MEMBER of
  // the temporary (`f().rows`) is fine: that extends it in every standard.
  // `*f()` is the same, where f() returns a shared_ptr or an optional.
  // Name the result first. The accessors listed return a reference into
  // something that outlives the loop, so are not the temporary.
  static const std::set<std::string> intoNamed = {"GetBodies", "GetMates",
                                                  "at"};
  const auto check = [](const std::string& code,
                        std::vector<std::string>* hits) {
    static const std::regex head(R"(\bfor\s*\()");
    for (std::sregex_iterator it(code.begin(), code.end(), head), end;
         it != end; ++it) {
      size_t i = static_cast<size_t>(it->position() + it->length());
      int depth = 1;
      size_t colon = std::string::npos;
      const size_t from = i;
      for (; i < code.size() && depth > 0; ++i) {
        const char c = code[i];
        if (c == '(' || c == '[' || c == '{')
          ++depth;
        else if (c == ')' || c == ']' || c == '}')
          --depth;
        else if (c == ';' && depth == 1)
          break; // a plain for
        else if (c == ':' && depth == 1 && colon == std::string::npos &&
                 code[i - 1] != ':' && code[i + 1] != ':')
          colon = i;
      }
      if (depth != 0 || colon == std::string::npos)
        continue;
      const std::string range = code.substr(colon + 1, i - 1 - colon - 1);
      // What a call's result points to: `*name(...)`, whole.
      static const std::regex pointed(
          R"(^\s*\*\s*[A-Za-z_][\w:.]*(->[\w:.]+)*\s*\(([^()]|\([^()]*\))*\)\s*$)");
      if (std::regex_match(range, pointed))
        hits->push_back(
            std::to_string(std::count(code.begin(), code.begin() + from, '\n') +
                           1) +
            ": " + range);
      // name(...) followed by an accessor that returns into its result.
      static const std::regex into(
          R"(([A-Za-z_][A-Za-z0-9_]*)\s*\(([^()]|\([^()]*\))*\)\s*(\.|->)\s*(at|value|items|front|back)\s*\(|([A-Za-z_][A-Za-z0-9_]*)\s*\(([^()]|\([^()]*\))*\)\s*\[)");
      for (std::sregex_iterator m(range.begin(), range.end(), into), e; m != e;
           ++m) {
        const std::string name =
            (*m)[1].matched ? (*m)[1].str() : (*m)[5].str();
        if (intoNamed.contains(name) || name == "for" || name == "if")
          continue;
        hits->push_back(
            std::to_string(std::count(code.begin(), code.begin() + from, '\n') +
                           1) +
            ": " + range);
      }
    }
  };
  // The scan sees the case it is for, and passes what it must.
  std::vector<std::string> probe;
  check("for (const json& r : Call(\"x\", y).at(\"rows\")) {}\n"
        "for (const auto& c : Scan(p).conflicts) {}\n"
        "for (const Body& b : doc.GetBodies()[0].names) {}\n"
        "for (int i = 0; i < f().at(0); ++i) {}\n"
        "for (const int f : *s.FacesOf(e)) {}\n"
        "for (const auto& b : *f->Snapshot()) {}\n"
        "for (const auto& b : *swept) {}\n",
        &probe);
  REQUIRE(probe.size() == 3);
  CHECK(probe[0].rfind("1: ", 0) == 0);
  CHECK(probe[1].rfind("5: ", 0) == 0);
  CHECK(probe[2].rfind("6: ", 0) == 0);

  std::vector<std::string> offenders;
  for (const char* dir : {"src", "tests"})
    for (const std::string& ext : {".cpp", ".h"})
      for (const SourceFile& src : SourcesUnder(dir, ext)) {
        std::vector<std::string> hits;
        check(WithoutLiterals(CodeOnly(src.text)), &hits);
        for (const std::string& h : hits)
          offenders.push_back(Relative(src.path) + ":" + h);
      }
  INFO("name the call's result before the loop:\n" + [&] {
    std::string s;
    for (const std::string& o : offenders)
      s += "  " + o + "\n";
    return s;
  }());
  CHECK(offenders.empty());
}

// ctest hands every discovered case XDG_STATE_HOME and XDG_CONFIG_HOME inside
// the build tree (LOBOLE_TEST_ENV in tests/CMakeLists.txt), so no test reads
// or writes the developer's preferences, recent list or autosaves. The config
// half was dropped for every case for weeks -- an escaped `;` that
// catch_discover_tests split anyway -- and nothing noticed, because a test
// that reads the real settings passes on the machine whose settings they are.
// Run under ctest, this case has what every other case has. (Run by hand,
// the binary gets whatever the shell has; name a case to skip this one.)
TEST_CASE("a test process sees neither the developer's config nor state",
          "[convention]") {
  const char* home = std::getenv("HOME");
  for (const char* var : {"XDG_CONFIG_HOME", "XDG_STATE_HOME"}) {
    INFO(var << " is not set: tests/CMakeLists.txt LOBOLE_TEST_ENV did not "
                "reach this process");
    const char* v = std::getenv(var);
    REQUIRE(v != nullptr);
    REQUIRE(*v != '\0');
  }
  if (home == nullptr || *home == '\0')
    return;
  const fs::path h = fs::weakly_canonical(home);
  const fs::path config = fs::weakly_canonical(RuntimePaths::UserConfigDir());
  const fs::path state = fs::weakly_canonical(RuntimePaths::UserStateDir());
  INFO("config " << config << ", state " << state);
  CHECK(config != h / ".config" / "lobole");
  CHECK(state != h / ".local" / "state" / "lobole");
}

// A merge's suites fill freed memory, so a read after free fails every run
// (tests/MallocPerturb.cpp). Checked where it lands, in glibc's blocks:
// a variable that stopped reaching the process, or a byte that stopped
// reaching the allocator, would leave every merge unfilled and green.
TEST_CASE("a test process fills freed memory when asked", "[convention]") {
  const char* asked = std::getenv("LOBOLE_MALLOC_PERTURB");
  const char* byHand = std::getenv("MALLOC_PERTURB_");
#if defined(__GLIBC__) && !defined(__SANITIZE_ADDRESS__) &&                    \
    !defined(__SANITIZE_THREAD__)
  if (byHand == nullptr && asked != nullptr && std::strcmp(asked, "1") == 0)
    CHECK(MallocPerturbByte() != 0);
  if (byHand == nullptr && (asked == nullptr || std::strcmp(asked, "1") != 0))
    CHECK(MallocPerturbByte() == 0);
#else
  (void)asked;
  (void)byHand;
#endif
  const int byte = MallocPerturbByte();
  if (byte == 0)
    return;
  // Past the size the per-thread cache keeps (which glibc hands back
  // unfilled), so the block comes from the heap proper: glibc fills it with
  // the byte's complement. Read through volatile, as the allocator wrote it.
  constexpr size_t kSize = 64 * 1024;
  auto* block = static_cast<volatile unsigned char*>(std::malloc(kSize));
  REQUIRE(block != nullptr);
  INFO("fill byte 0x" << std::hex << byte);
  CHECK(block[kSize / 2] == static_cast<unsigned char>(byte ^ 0xff));
  std::free(const_cast<unsigned char*>(block));
}

TEST_CASE("a test process writes its temp files in its own build tree",
          "[convention]") {
  // Two trees running suites at once shared /tmp/<name>.lob, and one
  // deleted the other's project mid-case (tests/TestPaths.cpp).
  REQUIRE(TestTempIsOwn());
  const fs::path tmp = fs::weakly_canonical(fs::temp_directory_path());
  const fs::path tree =
      fs::weakly_canonical(fs::path(TestBinaryPath()).parent_path());
  INFO("temp " << tmp << ", tree " << tree);
  CHECK(tmp == tree / "test-home" / "tmp");
}

namespace {
// Where `open` (an opening bracket) closes in `code`, or npos.
size_t Closing(const std::string& code, size_t open) {
  const char o = code[open], c = o == '(' ? ')' : o == '{' ? '}' : ']';
  int depth = 0;
  for (size_t i = open; i < code.size(); ++i) {
    if (code[i] == o)
      ++depth;
    else if (code[i] == c && --depth == 0)
      return i;
  }
  return std::string::npos;
}

size_t SkipSpace(const std::string& code, size_t i) {
  while (i < code.size() && std::isspace(static_cast<unsigned char>(code[i])))
    ++i;
  return i;
}

// The test cases in `code` (comments and literals blanked; `named` the same
// text with its literals kept, for the names) that read CPU time, directly
// or through a function or lambda of the file that does, and neither state
// a budget with CHECK_COST nor say with NOT_A_COST_CHECK why not. Hidden
// cases ("[.") are measurements run by name, and judge nothing.
std::vector<std::string> UnstatedCostReads(const std::string& code,
                                           const std::string& named) {
  static const std::regex readsCpu(
      R"(std::clock\s*\(|CLOCK_(PROCESS|THREAD)_CPUTIME_ID|\bgetrusage\s*\()");
  // Every function and named lambda the file defines, by name.
  std::map<std::string, std::string> bodies;
  static const std::regex callee(
      R"(\b([A-Za-z_]\w*)\s*(=\s*\[[^\]]*\]\s*)?\()");
  static const std::regex bareLambda(
      R"(\b([A-Za-z_]\w*)\s*=\s*\[[^\]]*\]\s*\{)");
  static const std::set<std::string> notNames = {
      "if",        "for",     "while",  "switch", "catch",
      "TEST_CASE", "SECTION", "return", "sizeof", "decltype"};
  for (std::sregex_iterator it(code.begin(), code.end(), callee), end;
       it != end; ++it) {
    const std::string name = (*it)[1].str();
    if (notNames.contains(name))
      continue;
    const size_t paren = static_cast<size_t>(it->position() + it->length() - 1);
    const size_t closed = Closing(code, paren);
    if (closed == std::string::npos)
      continue;
    size_t i = SkipSpace(code, closed + 1);
    for (const char* word : {"const", "mutable", "noexcept", "override"})
      if (code.compare(i, std::strlen(word), word) == 0)
        i = SkipSpace(code, i + std::strlen(word));
    if (code.compare(i, 2, "->") == 0)
      i = code.find_first_of("{;", i);
    if (i == std::string::npos || i >= code.size() || code[i] != '{')
      continue;
    const size_t shut = Closing(code, i);
    if (shut != std::string::npos)
      bodies[name] += code.substr(i, shut - i + 1);
  }
  for (std::sregex_iterator it(code.begin(), code.end(), bareLambda), end;
       it != end; ++it) {
    const size_t brace = static_cast<size_t>(it->position() + it->length() - 1);
    const size_t shut = Closing(code, brace);
    if (shut != std::string::npos)
      bodies[(*it)[1].str()] += code.substr(brace, shut - brace + 1);
  }
  std::set<std::string> readers;
  std::vector<std::regex> calls;
  const auto callsReader = [&](const std::string& body) {
    if (std::regex_search(body, readsCpu))
      return true;
    for (const std::regex& r : calls)
      if (std::regex_search(body, r))
        return true;
    return false;
  };
  for (bool grew = true; grew;) {
    grew = false;
    for (const auto& [name, body] : bodies)
      if (!readers.contains(name) && callsReader(body)) {
        readers.insert(name);
        calls.emplace_back("\\b" + name + "\\s*\\(");
        grew = true;
      }
  }
  std::vector<std::string> out;
  static const std::regex testCase(R"(\bTEST_CASE\s*\()");
  for (std::sregex_iterator it(code.begin(), code.end(), testCase), end;
       it != end; ++it) {
    const size_t paren = static_cast<size_t>(it->position() + it->length() - 1);
    const size_t closed = Closing(code, paren);
    if (closed == std::string::npos)
      continue;
    const std::string head = named.substr(paren, closed - paren + 1);
    if (head.find("[.") != std::string::npos)
      continue;
    const size_t brace = SkipSpace(code, closed + 1);
    if (brace >= code.size() || code[brace] != '{')
      continue;
    const size_t shut = Closing(code, brace);
    if (shut == std::string::npos)
      continue;
    const std::string body = code.substr(brace, shut - brace + 1);
    if (!callsReader(body) || body.find("CHECK_COST(") != std::string::npos ||
        body.find("NOT_A_COST_CHECK(") != std::string::npos)
      continue;
    const size_t q = head.find('"');
    out.push_back(head.substr(q, head.find('"', q + 1) - q + 1));
  }
  return out;
}
} // namespace

// A budget measured on the build that ships means nothing in a sanitized
// one, where only our code is instrumented: nine cost checks failed the
// ASan suite at 2 to 170 times their budgets, one of them already given ten
// times its budget there. CHECK_COST (tests/CostCheck.h) is CHECK in a
// normal build and is not judged under the sanitizers, while the work and
// every other check still run; a case that reads CPU time uses it, or says
// why what it reads is not a budget.
TEST_CASE("a test case that reads CPU time states its budget with CHECK_COST",
          "[convention]") {
  // The scan sees the cases it is for, through a helper, and passes the rest.
  const std::string probe =
      "double Cpu() { return double(std::clock()) / CLOCKS_PER_SEC; }\n"
      "double Twice() { return 2 * Cpu(); }\n"
      "TEST_CASE(\"a\", \"[x]\") { const double t = Twice(); CHECK(t < 1); }\n"
      "TEST_CASE(\"b\", \"[x]\") { const double t = Cpu(); CHECK_COST(t < 1); "
      "}\n"
      "TEST_CASE(\"c\", \"[x]\") { CHECK(1 + 1 == 2); }\n"
      "TEST_CASE(\"d\", \"[.][x]\") { (void)Cpu(); }\n"
      "TEST_CASE(\"e\", \"[x]\") { auto now = [] { return std::clock(); };\n"
      "  NOT_A_COST_CHECK(\"a deadline\"); (void)now(); }\n";
  const std::vector<std::string> seen =
      UnstatedCostReads(WithoutLiterals(CodeOnly(probe)), CodeOnly(probe));
  REQUIRE(seen == std::vector<std::string>{"\"a\""});

  std::vector<std::string> offenders;
  for (const SourceFile& src : SourcesUnder("tests", ".cpp")) {
    if (src.path.filename() == "test_conventions.cpp")
      continue;
    // Only a file that reads CPU time somewhere can have a case that does.
    static const std::regex anyRead(
        R"(std::clock\s*\(|_CPUTIME_ID|\bgetrusage\s*\()");
    if (!std::regex_search(src.text, anyRead))
      continue;
    const std::string named = CodeOnly(src.text);
    for (const std::string& name :
         UnstatedCostReads(WithoutLiterals(named), named))
      offenders.push_back(Relative(src.path) + ": " + name);
  }
  INFO("state the budget with CHECK_COST (tests/CostCheck.h), or say why "
       "it is none with NOT_A_COST_CHECK:\n" +
       [&] {
         std::string s;
         for (const std::string& o : offenders)
           s += "  " + o + "\n";
         return s;
       }());
  CHECK(offenders.empty());
}

// Mirrored occurrences (docs/assemblies/README.md#mirrored-occurrences): a
// placement is a rotation and a translation, and the reflection a mirrored
// occurrence means lives in its GEOMETRY (Document::Mirrored) and its
// connector frames (hand::MirroredFrame), never in a placement matrix. Eight
// copies of translate(position) * mat4_cast(orientation) had grown in the
// solver, the motion code and the UI; one of them composing S, or a
// quat_cast handed a det -1 matrix, would turn a reflection into some
// rotation silently. So: one builder, and S applied in the places that are
// about geometry.
TEST_CASE("an occurrence's placement matrix is built by Occurrence::Rigid",
          "[convention][mirror]") {
  const std::regex composed(
      R"(translate\([^;]{0,80}position\)\s*\*\s*(glm::)?mat4_cast\([^;]{0,40}orientation\))");
  // Not occurrence placements: a Derived feature's own placement in its
  // part, and two tools' preview poses.
  const std::set<std::string> allowed = {
      "src/core/Occurrence.h", "src/core/features/DerivedFeature.cpp",
      "src/ui/BearingTool.cpp", "src/ui/FastenerTool.cpp"};
  std::vector<std::string> offenders;
  for (const char* ext : {".cpp", ".h"})
    for (const SourceFile& f : SourcesUnder("src", ext))
      if (std::regex_search(f.text, composed) &&
          allowed.count(Relative(f.path)) == 0)
        offenders.push_back(Relative(f.path));
  INFO([&] {
    std::string s = "compose an occurrence's placement with o.Rigid():\n";
    for (const std::string& o : offenders)
      s += "  " + o + "\n";
    return s;
  }());
  CHECK(offenders.empty());
}

TEST_CASE("the mirror reflection is applied only to geometry",
          "[convention][mirror]") {
  // Document::Mirrored reflects a part's bodies; hand::MirroredFrame a
  // connector's frame; AddMirrorCopy composes it to place a copy and
  // decomposes the (proper) product at once through DecomposeRigid.
  // PatternMate.cpp puts a pattern's holes where a mirrored leaf's bores
  // stand (assembly::HandedPoint), which is geometry; AssemblySolve.cpp
  // puts a mass item, its point and its inertia tensor, where a mirrored
  // placement carries it (docs/assemblies/README.md#mass-items).
  // MateReactions.cpp carries a load's point and vectors between a mirrored
  // placement and the part as modelled (docs/assemblies/README.md
  // #mate-reactions), which is geometry too. AssemblyCutPush.cpp carries a
  // cut placed on a mirrored placement back into the part's own hand
  // (docs/assemblies/README.md#pushing-a-cut-into-the-parts): geometry.
  const std::set<std::string> allowed = {
      "src/core/Handedness.h",       "src/core/Document.cpp",
      "src/ui/FlexibleActions.cpp",  "src/core/PatternMate.cpp",
      "src/core/AssemblySolve.cpp",  "src/core/MateReactions.cpp",
      "src/core/AssemblyCutPush.cpp"};
  // And no file keeps a write-back of its own: DecomposeRigid refuses a
  // reflection, a local copy would not.
  const std::regex localDecompose(R"(\bvoid\s+Decompose\s*\()");
  std::vector<std::string> offenders;
  for (const char* ext : {".cpp", ".h"})
    for (const SourceFile& f : SourcesUnder("src", ext)) {
      if (f.text.find("hand::Reflection()") != std::string::npos &&
          allowed.count(Relative(f.path)) == 0)
        offenders.push_back(Relative(f.path) + ": hand::Reflection()");
      if (std::regex_search(f.text, localDecompose))
        offenders.push_back(Relative(f.path) +
                            ": a local Decompose (use DecomposeRigid)");
    }
  INFO([&] {
    std::string s;
    for (const std::string& o : offenders)
      s += "  " + o + "\n";
    return s;
  }());
  CHECK(offenders.empty());
}

TEST_CASE("a results header holds result structs and their macros only",
          "[convention]") {
  // src/remote/results/*.h are read by tools/rpc_results_scan.py, without a
  // build, to make the rows' `returns` for the SDK and the gates
  // (docs/scripting/rpc.md#an-answer-is-a-struct); a function or a helper
  // type there is something the scanner cannot read, and the header is
  // included by its module alone so that a field edit rebuilds one .cpp.
  const std::regex allowed(
      R"(^(|//.*|#pragma once|#include "remote/[A-Za-z/]+\.h"|)"
      R"(namespace remote \{|\} // namespace remote|\};?|)"
      R"(struct [A-Z]\w* (: [A-Z]\w* )?\{|)"
      R"([A-Za-z_][\w:<>, ]*[\w>] \w+( = [^;{}]+)?;|)"
      R"(LOBOLE_RESULT(_EXTENDS|_OPEN)?\([\w, ]*\))$)");
  const auto trim = [](const std::string& s) {
    const size_t b = s.find_first_not_of(" \t\r");
    if (b == std::string::npos)
      return std::string{};
    const size_t e = s.find_last_not_of(" \t\r");
    return s.substr(b, e - b + 1);
  };
  std::vector<std::string> offenders;
  for (const SourceFile& f : SourcesUnder("src/remote/results", ".h")) {
    std::istringstream lines(f.text);
    std::string line;
    std::string pending;
    int pendingLine = 0;
    const auto check = [&](int at, const std::string& stmt) {
      if (!std::regex_match(stmt, allowed))
        offenders.push_back(Relative(f.path) + ":" + std::to_string(at) + ": " +
                            stmt);
    };
    int n = 0;
    while (std::getline(lines, line)) {
      n++;
      const std::string t = trim(line);
      // clang-format wraps long member types and LOBOLE_RESULT* field lists
      // across lines; join continuation lines until `;` or `)` while keeping
      // comments, directives and braces line-scoped.
      if (!pending.empty()) {
        if (t.empty() || t.rfind("//", 0) == 0 || t.front() == '#' ||
            t.find('{') != std::string::npos ||
            t.find('}') != std::string::npos) {
          check(pendingLine, pending);
          pending.clear();
        } else {
          pending += " " + t;
          const bool isMacro = pending.rfind("LOBOLE_RESULT", 0) == 0;
          if ((isMacro && t.back() == ')') || (!isMacro && t.back() == ';')) {
            check(pendingLine, pending);
            pending.clear();
          }
          continue;
        }
      }
      if (t.empty() || t.rfind("//", 0) == 0 || t.front() == '#' ||
          t.find('{') != std::string::npos ||
          t.find('}') != std::string::npos) {
        check(n, t);
      } else if (t.rfind("LOBOLE_RESULT", 0) == 0) {
        if (t.back() == ')')
          check(n, t);
        else {
          pending = t;
          pendingLine = n;
        }
      } else if (t.back() == ';') {
        check(n, t);
      } else {
        pending = t;
        pendingLine = n;
      }
    }
    if (!pending.empty())
      check(pendingLine, pending);
  }
  INFO([&] {
    std::string s;
    for (const std::string& o : offenders)
      s += "  " + o + "\n";
    return s;
  }());
  CHECK(offenders.empty());
}

// A build off the frame regenerates a copy of the part's tail on a worker
// (Document::SnapshotRest), and every B-rep that copy's features hold must
// be its own: a builder writes to its arguments while the frame meshes the
// part's shapes (docs/architecture.md#threading). A Clone shares them, so a
// feature whose derived state holds a CADShape deep-copies it in
// DetachDerivedShapes -- and a member added without one is shared silently,
// a heap corruption frames away from anything of ours.
TEST_CASE("a feature holding a B-rep detaches it for a build off the frame",
          "[convention]") {
  const std::regex member(
      R"(^[ \t]+(?:mutable[ \t]+)?[\w:<>, ]*\bCADShape\b[\w:<>, ]*[ \t]+(\w+)[ \t]*;)",
      std::regex::multiline);
  std::vector<std::string> problems;
  for (const SourceFile& f : SourcesUnder("src/core/features", ".h")) {
    std::smatch m;
    if (!std::regex_search(f.text, m, member))
      continue;
    if (f.text.find("DetachDerivedShapes() override") == std::string::npos)
      problems.push_back(Relative(f.path) + ": '" + m[1].str() +
                         "' holds a CADShape and the feature has no "
                         "DetachDerivedShapes override");
  }
  INFO([&] {
    std::string s;
    for (const std::string& p : problems)
      s += "  " + p + "\n";
    return s;
  }());
  CHECK(problems.empty());
}

// The camera's depth is reversed (render/DepthConvention.h): nearer is
// GREATER and a cleared buffer holds 0. A pipeline that writes its own
// VK_COMPARE_OP_LESS, or a pass that clears to 1, draws nothing or draws
// through everything -- and one that writes the right raw value today is
// the next one missed. Only the shadow map keeps the standard convention.
TEST_CASE("only the shadow map names a raw depth compare, clear or bias",
          "[convention]") {
  const std::regex raw(
      R"(VK_COMPARE_OP_(?:LESS|GREATER)\w*|depthStencil\s*=\s*\{[^}]*\}|depthBias(?:Constant|Slope)Factor\s*=\s*[-\d][^;]*|glm::perspective\w*)");
  std::vector<std::string> problems;
  for (const char* dir : {"src/render", "src/app", "src/ui", "src/cad"}) {
    for (const char* ext : {".h", ".cpp"}) {
      for (const SourceFile& f : SourcesUnder(dir, ext)) {
        const std::string name = f.path.filename().string();
        if (name == "ShadowRenderer.cpp" || name == "DepthState.h")
          continue;
        for (std::sregex_iterator it(f.text.begin(), f.text.end(), raw), end;
             it != end; ++it)
          problems.push_back(Relative(f.path) + ": " + it->str());
      }
    }
  }
  INFO([&] {
    std::string s = "take these from render/DepthState.h (camdepth::):\n";
    for (const std::string& p : problems)
      s += "  " + p + "\n";
    return s;
  }());
  CHECK(problems.empty());
}
