// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// The evidence a bound kind refuses on (fit::Refuses,
// docs/modeling/README.md#bounds-that-refuse): every edge of every body in a
// directory of BREP files, alone and with the edge its face's width ends at,
// filleted and chamfered past its least bound -- a thousandth, a
// hundredth, a tenth, a half, twice and four times -- and past its least
// refusing bound where that is not the least ("not least <kind>"), and every
// build that gives a valid solid there counted. A bound kind refuses only while
// this finds none of its own.
//
// Hidden: it builds a few failing blends an edge, minutes on the matrix's
// bodies. The bodies come from `tools/action_matrix.py export-breps DIR`
// (every design of the matrix's corpus) and `tools/kernel_cases.py
// export-breps DIR` (the fillet and chamfer cases' bodies before their
// blend):
//
//   LOBOLE_FIT_SWEEP_DIR=DIR [LOBOLE_FIT_SWEEP_SHARD=k/n] \
//     build/tests/designer_tests '[.fit_sweep]'

#include <catch2/catch_test_macros.hpp>

#include "blend_exists.h"
#include "core/BlendFit.h"
#include "core/ElementHistory.h"
#include "core/Measure.h"
#include "core/MeasureBlend.h"
#include "core/blend/BlendCheck.h"
#include "core/features/FilletFeature.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <ChFi3d.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#if !defined(_WIN32)
#include <csignal>
#include <sys/resource.h>
#include <sys/time.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

namespace {

const char* KindName(fit::BoundKind k) {
  switch (k) {
  case fit::BoundKind::Width:
    return "width";
  case fit::BoundKind::Between:
    return "between";
  case fit::BoundKind::Curvature:
    return "curvature";
  case fit::BoundKind::Rim:
    return "rim";
  case fit::BoundKind::Meet:
    return "meet";
  case fit::BoundKind::Bend:
    return "bend";
  }
  return "?";
}

// The factors past the least bound each edge set is built at.
constexpr double kFactors[] = {
    1.0 + fit::kRefuseMargin, 1.0 + fit::kMeetRefuseMargin, 1.1, 1.5, 2.0, 4.0};
constexpr int kLevels = static_cast<int>(std::size(kFactors));

struct Tally {
  int tried = 0;           // edge sets whose least bound is of this kind
  int built[kLevels] = {}; // of them, built at that factor past it
};

} // namespace

TEST_CASE("Nothing builds past a refusing bound", "[.fit_sweep]") {
  const char* dir = std::getenv("LOBOLE_FIT_SWEEP_DIR");
  if (dir == nullptr)
    SKIP("LOBOLE_FIT_SWEEP_DIR names no directory of BREP files");
  int shardK = 0, shardN = 1;
  if (const char* s = std::getenv("LOBOLE_FIT_SWEEP_SHARD"))
    REQUIRE(std::sscanf(s, "%d/%d", &shardK, &shardN) == 2);
  std::vector<std::filesystem::path> files;
  for (const auto& e : std::filesystem::recursive_directory_iterator(dir))
    if (e.path().extension() == ".brep")
      files.push_back(e.path());
  std::sort(files.begin(), files.end());
  REQUIRE_FALSE(files.empty());

  std::map<std::string, Tally> tally; // "<op> <kind>"
  std::vector<std::string> past;
  for (size_t fi = 0; fi < files.size(); fi++) {
    if (static_cast<int>(fi % shardN) != shardK)
      continue;
    TopoDS_Shape whole;
    BRep_Builder builder;
    if (!BRepTools::Read(whole, files[fi].c_str(), builder))
      continue;
    int solidNo = 0;
    for (TopExp_Explorer sx(whole, TopAbs_SOLID); sx.More();
         sx.Next(), solidNo++) {
      Body body;
      body.shape = CADShape(sx.Current());
      body.createdBy = 1;
      topo::NamePrimitiveElements(body.shape, "1", body.elementMap);
      TopTools_IndexedMapOfShape edges;
      TopExp::MapShapes(sx.Current(), TopAbs_EDGE, edges);
      Measure::BlendProbe probe(body);
      // The edge sets: each edge alone, and with the edge each of its
      // faces' widths ends at.
      std::vector<std::vector<int>> sets;
      for (int e = 0; e < edges.Extent(); e++) {
        sets.push_back({e});
        if (const auto faces = probe.Faces(e))
          for (const int f : *faces)
            if (const auto w = probe.Width(e, f);
                w && w->endsAt >= 0 && w->endsAt > e)
              sets.push_back({e, w->endsAt});
      }
      for (const auto& set : sets)
        for (const EdgeBlendOp op :
             {EdgeBlendOp::Fillet, EdgeBlendOp::Chamfer}) {
          // The least bound, and the least that refuses where it is not
          // that one: a refusing bound is asked before the build whether
          // or not anything measures less.
          const auto least = fit::BlendBound(body, set, op);
          if (!least)
            continue;
          std::vector<std::pair<std::string, fit::Bound>> tested;
          const std::string opName =
              op == EdgeBlendOp::Chamfer ? "chamfer " : "fillet ";
          tested.emplace_back(opName + KindName(least->kind), *least);
          if (const auto refusing = fit::Least(fit::RefusingBounds(
                  body, set, op, std::numeric_limits<double>::infinity()));
              refusing && refusing->size > least->size * (1.0 + 1e-9))
            tested.emplace_back(
                opName + "not least " + KindName(refusing->kind), *refusing);
          for (const auto& [key, bound] : tested) {
            Tally& t = tally[key];
            t.tried++;
            for (int level = 0; level < kLevels; level++) {
              const double size = bound.size * kFactors[level];
              const CADShape built =
                  topo::EdgeBlendUnnamed(body.shape, set, op, size);
              if (!built.IsValid() || !Measure::InvalidReasons(built).empty())
                continue;
              t.built[level]++;
              std::string edgesText;
              for (const int e : set)
                edgesText += (edgesText.empty() ? "" : ",") + std::to_string(e);
              past.push_back(files[fi].filename().string() + " solid " +
                             std::to_string(solidNo) + " edges " + edgesText +
                             ": " + key + " " + fit::Mm(bound.size) +
                             " mm, built at " + fit::Mm(size) + " (" +
                             bound.why + ")");
            }
          }
        }
    }
  }
  for (const auto& [key, t] : tally) {
    std::printf("fit_sweep %-20s tried %6d  built at", key.c_str(), t.tried);
    for (int level = 0; level < kLevels; level++)
      std::printf("  x%g: %d", kFactors[level], t.built[level]);
    std::printf("\n");
  }
  for (const std::string& p : past)
    std::printf("fit_sweep past: %s\n", p.c_str());
  for (const auto& [key, t] : tally) {
    INFO(key);
    // A kind that refuses builds nothing past its refusal margin.
    for (const auto k : {fit::BoundKind::Width, fit::BoundKind::Between,
                         fit::BoundKind::Curvature, fit::BoundKind::Rim,
                         fit::BoundKind::Meet, fit::BoundKind::Bend})
      if (key.ends_with(KindName(k)) && fit::Refuses(k))
        for (int level = 0; level < kLevels; level++)
          if (kFactors[level] >= 1.0 + fit::RefuseMargin(k))
            CHECK(t.built[level] == 0);
  }
}

// The evidence for fit::kReachMargin
// (docs/modeling/README.md#a-blend-moves-the-volume-it-can): every edge set
// of the same bodies, filleted and
// chamfered at a quarter, a half and nine tenths of its least bound, and
// every build the validity check passes held to the volume its blend can
// move. Prints the most each way, as a fraction of the reach, and every
// build the objection would refuse; one it refuses that is a blend is a
// margin too tight.
TEST_CASE("A blend that builds moves the volume within its reach",
          "[.fit_sweep]") {
  const char* dir = std::getenv("LOBOLE_FIT_SWEEP_DIR");
  if (dir == nullptr)
    SKIP("LOBOLE_FIT_SWEEP_DIR names no directory of BREP files");
  int shardK = 0, shardN = 1;
  if (const char* s = std::getenv("LOBOLE_FIT_SWEEP_SHARD"))
    REQUIRE(std::sscanf(s, "%d/%d", &shardK, &shardN) == 2);
  std::vector<std::filesystem::path> files;
  for (const auto& e : std::filesystem::recursive_directory_iterator(dir))
    if (e.path().extension() == ".brep")
      files.push_back(e.path());
  std::sort(files.begin(), files.end());
  REQUIRE_FALSE(files.empty());

  int built = 0, held = 0;
  double most = 0.0; // |change| / reach on the side it moved
  std::string mostAt;
  std::vector<std::string> refused;
  for (size_t fi = 0; fi < files.size(); fi++) {
    if (static_cast<int>(fi % shardN) != shardK)
      continue;
    TopoDS_Shape whole;
    BRep_Builder builder;
    if (!BRepTools::Read(whole, files[fi].c_str(), builder))
      continue;
    int solidNo = 0;
    for (TopExp_Explorer sx(whole, TopAbs_SOLID); sx.More();
         sx.Next(), solidNo++) {
      Body body;
      body.shape = CADShape(sx.Current());
      body.createdBy = 1;
      topo::NamePrimitiveElements(body.shape, "1", body.elementMap);
      TopTools_IndexedMapOfShape edges;
      TopExp::MapShapes(sx.Current(), TopAbs_EDGE, edges);
      const double before = body.shape.Volume();
      for (int e = 0; e < edges.Extent(); e++)
        for (const EdgeBlendOp op :
             {EdgeBlendOp::Fillet, EdgeBlendOp::Chamfer}) {
          std::vector<int> on;
          const Body base = topo::BlendBody(body, {e}, op, on);
          const auto least = fit::BlendBound(base, on, op);
          if (!least)
            continue;
          std::vector<int> all = on;
          for (const topo::BlendContour& c :
               topo::EdgeBlendContours(base.shape, on, op))
            for (const int x : c.edges)
              if (std::find(all.begin(), all.end(), x) == all.end())
                all.push_back(x);
          const auto reach = fit::ReachOf(base, all);
          for (const double factor : {0.25, 0.5, 0.9}) {
            const double size = least->size * factor;
            const CADShape result =
                topo::EdgeBlendUnnamed(base.shape, on, op, size, false);
            if (!result.IsValid() || !Measure::InvalidReasons(result).empty())
              continue;
            built++;
            if (!reach)
              continue;
            held++;
            const fit::VolumeReach r = fit::ReachAt(*reach, op, size);
            const double change = result.Volume() - before;
            const double side = change < 0.0 ? r.remove : r.add;
            const double ratio =
                side > 0.0 ? std::abs(change) / side
                           : (std::abs(change) > 1e-9 * before ? HUGE_VAL : 0);
            const std::string at =
                files[fi].filename().string() + " solid " +
                std::to_string(solidNo) + " edge " + std::to_string(e) +
                (op == EdgeBlendOp::Chamfer ? " chamfer " : " fillet ") +
                fit::Mm(size) + ": change " + std::to_string(change) +
                " mm3, reach -" + std::to_string(r.remove) + " +" +
                std::to_string(r.add);
            if (ratio > most) {
              most = ratio;
              mostAt = at;
            }
            if (const std::string why =
                    fit::VolumeObjection(op, size, base.shape, result, r);
                !why.empty())
              refused.push_back(at);
          }
        }
    }
  }
  std::printf("reach_sweep: %d valid builds, %d held to a reach; the most "
              "%.4g of its reach (%s)\n",
              built, held, most, mostAt.c_str());
  // Each one refused is to be looked at: a blend it refuses is a reach too
  // tight. The four of the corpus are wrong bodies (README).
  for (const std::string& r : refused)
    std::printf("reach_sweep refused: %s\n", r.c_str());
  CHECK(held > 0);
}

// The blend scoreboard's sweep (docs/modeling/README.md#the-blend-scoreboard):
// what the Fillet feature does with edge sets of real bodies, each result
// held to the rolling-ball check, and whether a blend exists there at all.
// tools/blend_scoreboard.py exports the bodies, runs this over them in
// several processes and keeps the rows:
//
//   LOBOLE_BLEND_SCORE_DIR    a source's BREP files
//   LOBOLE_BLEND_SCORE_SETS   what to round: "case" (what each body's
//                             .fillet file asks), "matrix" (every sharp edge
//                             and every pair at a vertex), "nist" (every
//                             sharp edge, and all of them at once)
//   LOBOLE_BLEND_SCORE_OUT    the rows, appended, a line each
//   LOBOLE_BLEND_SCORE_SHARD  k/n: the edge sets counted off in turn
//   LOBOLE_BLEND_SCORE_SAMPLE one edge set in this many, by its key's hash
//   LOBOLE_BLEND_SCORE_ONLY   only the keys holding this text
//   LOBOLE_BLEND_SCORE_REVERSE 1: last row first
//   LOBOLE_BLEND_SCORE_CPU_S  the CPU one build may take
//   LOBOLE_BLEND_SCORE_KEEP   a directory: each row's input and result there
#if !defined(_WIN32)
namespace {

std::string Env(const char* name, const std::string& otherwise = {}) {
  const char* v = std::getenv(name);
  return v != nullptr ? v : otherwise;
}

// 64-bit FNV-1a: the same on every machine and in the driver.
std::uint64_t KeyHash(const std::string& s) {
  std::uint64_t h = 14695981039346656037ull;
  for (const char c : s)
    h = (h ^ static_cast<unsigned char>(c)) * 1099511628211ull;
  return h;
}

struct ScoreSet {
  std::string key;
  size_t body = 0;
  std::vector<int> edges;
  std::vector<std::pair<std::string, double>> sizes; // label, mm
  // A second Fillet's: `first` is built at half this set's size before it.
  int first = -1;
  std::string answer; // "yes" | "no" of the case it is from, or empty
};

struct ScoreBody {
  std::string name;
  Body body;
};

Body Named(const TopoDS_Shape& s) {
  Body body;
  body.shape = CADShape(s);
  body.createdBy = 1;
  topo::NamePrimitiveElements(body.shape, "1", body.elementMap);
  return body;
}

// Whether the blend builder starts a blend on the edge: two faces, not
// tangent by its own test (the feature refuses the others, and there is
// nothing to round).
bool Sharp(const TopTools_IndexedMapOfShape& edges,
           const TopTools_IndexedMapOfShape& faces, int e,
           Measure::BlendProbe& probe) {
  const TopoDS_Edge edge = TopoDS::Edge(edges(e + 1));
  if (BRep_Tool::Degenerated(edge))
    return false;
  const auto two = probe.Faces(e);
  return two && (*two)[0] != (*two)[1] &&
         !ChFi3d::IsTangentFaces(edge, TopoDS::Face(faces((*two)[0] + 1)),
                                 TopoDS::Face(faces((*two)[1] + 1)));
}

double DistanceToEdge(const TopoDS_Shape& edge, const gp_Pnt& p) {
  BRepExtrema_DistShapeShape d(BRepBuilderAPI_MakeVertex(p).Vertex(), edge);
  return d.IsDone() ? d.Value() : HUGE_VAL;
}

// The edges of `after` that lie on edge `e` of `before`.
std::vector<int> LeftOf(const TopoDS_Shape& before, int e,
                        const TopoDS_Shape& after) {
  TopTools_IndexedMapOfShape was, is;
  TopExp::MapShapes(before, TopAbs_EDGE, was);
  TopExp::MapShapes(after, TopAbs_EDGE, is);
  std::vector<int> out;
  for (int i = 1; i <= is.Extent(); i++) {
    const TopoDS_Edge x = TopoDS::Edge(is(i));
    if (BRep_Tool::Degenerated(x))
      continue;
    const BRepAdaptor_Curve c(x);
    const double a = c.FirstParameter(), b = c.LastParameter();
    if (DistanceToEdge(was(e + 1), c.Value(0.5 * (a + b))) < 1e-6 &&
        DistanceToEdge(was(e + 1), c.Value(a)) < 1e-6 &&
        DistanceToEdge(was(e + 1), c.Value(b)) < 1e-6)
      out.push_back(i - 1);
  }
  return out;
}

// What the feature does with the set at `r`: its own Execute, the size
// search answered beforehand (a stopped search), since only the build at
// the size asked is scored.
struct FeatureBuild {
  std::string outcome; // "built" or how it failed
  std::string detail;
  CADShape shape;
};
FeatureBuild BuildFeature(const Body& body, const std::vector<int>& edges,
                          double r) {
  std::vector<ElementRef> refs;
  for (const int e : edges)
    refs.push_back({1, *body.elementMap.EdgeNameOf(e)});
  FilletFeature fillet("Fillet", refs, r);
  fillet.SetId(2);
  // Known to fail at r and nothing said of below: a stopped answer is not
  // reused (fit::Memo::For), and one failing below r would look for the
  // edges that stop it.
  fit::Answer none;
  none.asked = r;
  none.fails = r;
  fillet.fitMemo =
      fit::Memo{body.shape, edges, static_cast<int>(EdgeBlendOp::Fillet), none};
  std::vector<Body> bodies{body};
  const std::vector<std::unique_ptr<Feature>> before;
  RegenContext ctx{bodies, before, 0};
  FeatureBuild out;
  if (fillet.Execute(ctx)) {
    out.outcome = "built";
    out.shape = bodies[0].shape;
    out.detail = fillet.GetWarning();
    return out;
  }
  out.outcome = BlendStopName(fillet.stoppedBy);
  out.detail = fillet.GetError();
  return out;
}

std::string Clean(std::string s) {
  for (char& c : s)
    if (c == '\t' || c == '\n')
      c = ' ';
  return s;
}

void SetCpuCap(double seconds) {
  // Of the process, user and system: SIGPROF ends it.
  itimerval t{};
  t.it_value.tv_sec = static_cast<time_t>(seconds);
  t.it_value.tv_usec =
      static_cast<suseconds_t>((seconds - std::floor(seconds)) * 1e6);
  setitimer(ITIMER_PROF, &t, nullptr);
}

// One row, in a process of its own: a build that never ends is ended at its
// CPU cap, one that dies takes nothing with it, and no build sees what
// another left behind. Fields go to `fd` as they are known. With `build`
// false, only what the edges are: the second look at a row whose build was
// ended.
void ScoreRow(const Body& start, const ScoreSet& set, double size, double capS,
              const std::string& keep, bool build, int fd) {
  const auto say = [&](const std::string& s) {
    const std::string line = s + "\n";
    if (write(fd, line.data(), line.size()) < 0)
      _exit(3);
  };
  Body body = start;
  std::vector<int> edges = set.edges;
  SetCpuCap(capS);
  if (set.first >= 0) {
    const FeatureBuild one = BuildFeature(start, {set.first}, 0.5 * size);
    if (one.outcome != "built") {
      say("outcome\tno_first"); // the single edge's row says why
      return;
    }
    edges = LeftOf(start.shape.GetShape(), set.edges[0], one.shape.GetShape());
    if (edges.empty()) {
      say("outcome\tno_edge"); // the first round took it whole
      return;
    }
    body = Named(one.shape.GetShape());
    SetCpuCap(capS);
  }
  FeatureBuild built;
  if (build) {
    const double before = fit::ThreadCpuS();
    built = BuildFeature(body, edges, size);
    char cpu[32];
    std::snprintf(cpu, sizeof cpu, "%.4f", fit::ThreadCpuS() - before);
    say("cpu\t" + std::string(cpu));
    say("outcome\t" + built.outcome);
    say("detail\t" + Clean(built.detail));
  }
  if (!keep.empty()) {
    BRepTools::Write(body.shape.GetShape(), (keep + "/input.brep").c_str());
    if (built.shape.IsValid())
      BRepTools::Write(built.shape.GetShape(), (keep + "/built.brep").c_str());
    std::ofstream e(keep + "/edges");
    for (const int x : edges)
      e << x << " ";
    e << "\n" << size << "\n";
  }

  // The verdict and the decision are not the build's to pay for; thirty
  // seconds is a hang.
  SetCpuCap(30.0);
  const auto contoursOf = [](const Body& on, const std::vector<int>& picked) {
    std::vector<std::vector<int>> out;
    for (const topo::BlendContour& c :
         topo::EdgeBlendContours(on.shape, picked, EdgeBlendOp::Fillet)) {
      std::vector<int> one; // an edge the walk met twice, once
      for (const int e : c.edges)
        if (std::find(one.begin(), one.end(), e) == one.end())
          one.push_back(e);
      out.push_back(one);
    }
    return out;
  };
  const auto contours = contoursOf(body, edges);
  if (built.shape.IsValid()) {
    std::vector<int> all = edges;
    for (const auto& c : contours)
      for (const int e : c)
        if (std::find(all.begin(), all.end(), e) == all.end())
          all.push_back(e);
    const blend::CheckResult c =
        blend::Check(body.shape.GetShape(), all, size, built.shape.GetShape());
    char num[96];
    std::snprintf(num, sizeof num, "%.3g\t%.3g\t%.3g", c.worstMm,
                  c.worstCurvature, c.worstContactRad);
    say(std::string("verdict\t") + blend::VerdictName(c.verdict) +
        (c.cornersG1Only > 0 ? "+g1_only" : ""));
    say(std::string("worst\t") + num);
    say("why\t" + Clean(c.why));
  }
  // The body as it is, or as the feature builds it merged beside a split.
  blendscore::Decision d =
      blendscore::Decide(body.shape.GetShape(), edges, contours, size);
  if (d.exists != blendscore::Exists::Yes) {
    std::vector<int> on;
    const Body base = topo::BlendBody(body, edges, EdgeBlendOp::Fillet, on);
    if (!base.shape.GetShape().IsSame(body.shape.GetShape())) {
      const blendscore::Decision m = blendscore::Decide(
          base.shape.GetShape(), on, contoursOf(base, on), size);
      if (m.exists == blendscore::Exists::Yes || (m.v1 && !d.v1))
        d = m;
    }
  }
  say("class\t" + d.cls);
  say(std::string("v1\t") + (d.v1 ? "1" : "0"));
  say(std::string("exists\t") + (set.answer.empty()
                                     ? blendscore::ExistsName(d.exists)
                                     : set.answer.c_str()));
  say(std::string("decided\t") + blendscore::ExistsName(d.exists));
  say("because\t" + Clean(d.why));
  say("end\t1");
}

// The row as the driver reads it: "key<TAB>size<TAB>mm" and its fields as
// JSON-free pairs.
std::string RunRow(const Body& body, const ScoreSet& set,
                   const std::pair<std::string, double>& size, double capS,
                   const std::string& keepRoot) {
  std::string keep;
  if (!keepRoot.empty()) {
    keep = keepRoot + "/" + std::to_string(KeyHash(set.key + size.first));
    std::filesystem::create_directories(keep);
    std::ofstream(keep + "/key") << set.key << "\t" << size.first << "\n";
  }
  const auto look = [&](bool build, std::string& got) {
    int fds[2];
    REQUIRE(pipe(fds) == 0);
    std::fflush(nullptr);
    const pid_t child = fork();
    REQUIRE(child >= 0);
    if (child == 0) {
      close(fds[0]);
      std::signal(SIGPROF, SIG_DFL);
      try {
        ScoreRow(body, set, size.second, capS, keep, build, fds[1]);
      } catch (...) {
        _exit(4);
      }
      _exit(0);
    }
    close(fds[1]);
    char buf[4096];
    for (ssize_t n; (n = read(fds[0], buf, sizeof buf)) > 0;)
      got.append(buf, static_cast<size_t>(n));
    close(fds[0]);
    int status = 0;
    REQUIRE(waitpid(child, &status, 0) == child);
    return status;
  };
  std::string got;
  int status = look(true, got);
  const auto capped = [&] {
    return WIFSIGNALED(status) && WTERMSIG(status) == SIGPROF;
  };
  if (got.find("outcome\t") == std::string::npos) {
    got = std::string("outcome\t") + (capped() ? "stopped" : "crash") + "\n";
    status = look(false, got);
  }
  std::ostringstream row;
  row.precision(17);
  row << set.key << "\t" << size.first << "\tmm=" << size.second;
  std::istringstream lines(got);
  for (std::string line; std::getline(lines, line);) {
    const size_t tab = line.find('\t');
    std::string value = line.substr(tab + 1);
    std::replace(value.begin(), value.end(), '\t', ' ');
    row << "\t" << line.substr(0, tab) << "=" << value;
  }
  if (capped())
    row << "\tcut=1"; // the check or the decision ran out
  else if (status != 0)
    row << "\tdied=" << status;
  return row.str();
}

} // namespace

TEST_CASE("The blend scoreboard's sweep", "[.blend_score]") {
  const std::string dir = Env("LOBOLE_BLEND_SCORE_DIR");
  if (dir.empty())
    SKIP("LOBOLE_BLEND_SCORE_DIR names no directory of BREP files");
  const std::string how = Env("LOBOLE_BLEND_SCORE_SETS", "matrix");
  REQUIRE((how == "case" || how == "matrix" || how == "nist"));
  int shardK = 0, shardN = 1;
  REQUIRE(std::sscanf(Env("LOBOLE_BLEND_SCORE_SHARD", "0/1").c_str(), "%d/%d",
                      &shardK, &shardN) == 2);
  const auto sample = static_cast<std::uint64_t>(
      std::max(1, std::atoi(Env("LOBOLE_BLEND_SCORE_SAMPLE", "1").c_str())));
  const std::string only = Env("LOBOLE_BLEND_SCORE_ONLY");
  const double capS = std::atof(Env("LOBOLE_BLEND_SCORE_CPU_S", "10").c_str());
  REQUIRE(capS > 0.0);

  std::vector<std::filesystem::path> files;
  for (const auto& e : std::filesystem::recursive_directory_iterator(dir))
    if (e.path().extension() == ".brep")
      files.push_back(e.path());
  std::sort(files.begin(), files.end());
  REQUIRE_FALSE(files.empty());

  std::vector<ScoreBody> bodies;
  std::vector<ScoreSet> sets;
  size_t unbounded = 0, counted = 0;
  // This process's share, told before anything of the set is measured.
  const auto wanted = [&](const std::string& key) {
    return KeyHash(key) % sample == 0 &&
           (only.empty() || key.find(only) != std::string::npos) &&
           static_cast<int>(counted++ % static_cast<size_t>(shardN)) == shardK;
  };
  for (const std::filesystem::path& file : files) {
    TopoDS_Shape whole;
    BRep_Builder builder;
    REQUIRE(BRepTools::Read(whole, file.c_str(), builder));
    int solidNo = 0;
    for (TopExp_Explorer sx(whole, TopAbs_SOLID); sx.More();
         sx.Next(), solidNo++) {
      const std::string name =
          file.stem().string() +
          (solidNo > 0 ? "@" + std::to_string(solidNo) : std::string());
      bodies.push_back({name, Named(sx.Current())});
      const Body& body = bodies.back().body;
      const size_t at = bodies.size() - 1;
      TopTools_IndexedMapOfShape edges, faces;
      TopExp::MapShapes(sx.Current(), TopAbs_EDGE, edges);
      TopExp::MapShapes(sx.Current(), TopAbs_FACE, faces);
      Measure::BlendProbe probe(body);

      if (how == "case") {
        std::filesystem::path asked = file;
        asked.replace_extension(".fillet");
        std::ifstream in(asked);
        std::string word;
        ScoreSet set;
        double radius = 0.0;
        bool all = true;
        while (in >> word) {
          if (word == "radius")
            in >> radius;
          else if (word == "exists")
            in >> set.answer;
          else if (word == "at") {
            double x, y, z;
            in >> x >> y >> z;
            // The edge through the point; where a seam or a tangent join
            // passes there too, the real one, as the translator picks.
            std::vector<int> on;
            for (int e = 0; e < edges.Extent(); e++)
              if (!BRep_Tool::Degenerated(TopoDS::Edge(edges(e + 1))) &&
                  DistanceToEdge(edges(e + 1), gp_Pnt(x, y, z)) < 1e-4)
                on.push_back(e);
            if (on.size() > 1)
              std::erase_if(
                  on, [&](int e) { return !Sharp(edges, faces, e, probe); });
            if (on.size() == 1)
              set.edges.push_back(on[0]);
            else
              all = false;
          }
        }
        // The body the case rounds: a part of several has one that holds
        // every point.
        if (!all || set.edges.empty() || !(radius > 0.0))
          continue;
        std::sort(set.edges.begin(), set.edges.end());
        set.edges.erase(std::unique(set.edges.begin(), set.edges.end()),
                        set.edges.end());
        if (set.answer == "unknown")
          set.answer.clear();
        set.key = name;
        set.body = at;
        set.sizes = {{"r", radius}};
        if (wanted(set.key))
          sets.push_back(set);
        continue;
      }

      std::vector<int> sharp;
      for (int e = 0; e < edges.Extent(); e++)
        if (Sharp(edges, faces, e, probe))
          sharp.push_back(e);
      std::map<int, double> bound;
      const auto boundOf = [&](int e) {
        if (const auto it = bound.find(e); it != bound.end())
          return it->second;
        const auto b = fit::BlendBound(body, {e}, EdgeBlendOp::Fillet);
        return bound[e] = b ? b->size : 0.0;
      };
      for (const int e : sharp) {
        ScoreSet set;
        set.key = name + ":" + std::to_string(e);
        set.body = at;
        set.edges = {e};
        if (!wanted(set.key))
          continue;
        const double b = boundOf(e);
        if (!(b > 0.0)) {
          unbounded++;
          continue;
        }
        for (const auto& [label, f] :
             {std::pair<const char*, double>{"0.1", 0.1},
              {"0.25", 0.25},
              {"0.5", 0.5},
              {"0.9", 0.9}})
          set.sizes.emplace_back(label, f * b);
        sets.push_back(set);
      }
      if (how == "matrix") {
        // Two Fillets, r on one edge and then 2r on the other, each way
        // round, r a tenth of the lesser of their bounds.
        for (size_t i = 0; i < sharp.size(); i++)
          for (size_t j = 0; j < sharp.size(); j++) {
            if (i == j)
              continue;
            TopoDS_Vertex v;
            if (!TopExp::CommonVertex(TopoDS::Edge(edges(sharp[i] + 1)),
                                      TopoDS::Edge(edges(sharp[j] + 1)), v))
              continue;
            ScoreSet set;
            set.key = name + ":" + std::to_string(sharp[i]) + ">" +
                      std::to_string(sharp[j]);
            if (!wanted(set.key))
              continue;
            const double b = std::min(boundOf(sharp[i]), boundOf(sharp[j]));
            if (!(b > 0.0)) {
              unbounded++;
              continue;
            }
            set.body = at;
            set.first = sharp[i];
            set.edges = {sharp[j]};
            set.sizes = {{"0.2", 0.2 * b}};
            sets.push_back(set);
          }
      } else if (!sharp.empty()) {
        ScoreSet set;
        set.key = name + ":all";
        set.body = at;
        set.edges = sharp;
        // The solid's diagonal, and nine sizes even in their logarithm.
        glm::dvec3 lo, hi;
        body.shape.GetBoundingBox(lo, hi);
        const double diagonal = glm::length(hi - lo);
        for (int k = 0; k < 9; k++) {
          const double share = 1e-3 * std::pow(20.0, k / 8.0);
          char label[16];
          std::snprintf(label, sizeof label, "%.3g%%", 100.0 * share);
          set.sizes.emplace_back(label, share * diagonal);
        }
        if (wanted(set.key))
          sets.push_back(set);
      }
    }
  }
  if (Env("LOBOLE_BLEND_SCORE_REVERSE") == "1")
    std::reverse(sets.begin(), sets.end());
  std::printf(
      "blend_score %s: %zu bodies, %zu edge sets, %zu without a bound\n",
      how.c_str(), bodies.size(), sets.size(), unbounded);
  if (Env("LOBOLE_BLEND_SCORE_OUT").empty())
    return; // the count alone
  std::ofstream out(Env("LOBOLE_BLEND_SCORE_OUT"), std::ios::app);
  REQUIRE(out);
  for (size_t i = 0; i < sets.size(); i++) {
    // Integrated once here, as an evaluated document has it, not by each
    // row's process again (CADShape caches it).
    (void)bodies[sets[i].body].body.shape.Volume();
    for (const auto& size : sets[i].sizes)
      out << RunRow(bodies[sets[i].body].body, sets[i], size, capS,
                    Env("LOBOLE_BLEND_SCORE_KEEP"))
          << "\n"
          << std::flush;
  }
}
#endif
