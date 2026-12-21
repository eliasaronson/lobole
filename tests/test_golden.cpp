// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "TestPaths.h"
#include "core/features/ImportFeature.h"
#include "core/mesh/TriMesh.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "TestIO.h"
#include "core/Document.h"
#include "core/Feature.h"
#include "core/MassProps.h"
#include "core/Occurrence.h"
#include "core/PrintAllowance.h"
#include "core/Requirements.h"
#include "core/Units.h"
#include "core/cam/CamJob.h"
#include "core/cam/CamNames.h"
#include "core/cam/CamToolpath.h"
#include "core/drawing/DrawingDocument.h"
#include "core/features/CurveFeature.h"
#include "core/features/ExtrudeFeature.h"
#include "core/features/FrameFeature.h"
#include "core/features/HoleFeature.h"
#include "core/features/SketchFeature.h"
#include "core/features/TemplateFeature.h"
#include "core/features/ThreadFeature.h"
#include "core/fem/FemSolver.h" // OldStudies
#include "core/fem/FemStudy.h"
#include "core/fem/SimDocument.h"
#include "core/fem/SimMigration.h"
#include "core/io/Serialization.h"
#include "core/io/SerializePrintSettings.h"
#include "core/io/SerializeSimulation.h"
#include "core/sketch/SketchOrientation.h"
#include "core/tube/Rules.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <vector>

using Catch::Matchers::WithinRel;
namespace fs = std::filesystem;

// The golden corpus (docs/versioning/format.md): one frozen file per format
// era, each derived from the loader migration it exercises. A failure here
// means a BROKEN MIGRATION — fix the loader, do not update the golden file
// (new goldens are only added when kVersion bumps).

namespace {

// The side a clearing operation clears on, per operation, in file order.
// Optional: only the goldens that carry CAM say anything about it.
//
// Worth checking because the corpus could not previously catch a CAM
// regression at all, and one hid here: `side` was written for profiles only,
// so a saved pocket reloaded as "clear OUTSIDE its boundary" — where there is
// nothing — and produced no toolpath. v60-cam-arcs.json is a real pre-fix
// file whose pocket and adaptive ops carry no `side` key, which makes it the
// document the `side` load default has to repair
// (docs/cam/operations.md#the-capability-table-and-the-field-table).
void AssertCamSides(const std::vector<cam::Setup>& setups,
                    const nlohmann::json& expect) {
  if (!expect.contains("cam_op_sides"))
    return;
  const auto want = expect.at("cam_op_sides").get<std::vector<std::string>>();
  std::vector<std::string> got;
  for (const cam::Setup& setup : setups)
    for (const cam::Operation& op : setup.operations)
      got.push_back(op.side == cam::Side::Inside ? "inside"
                    : op.side == cam::Side::On   ? "on"
                                                 : "outside");
  REQUIRE(got.size() == want.size());
  for (size_t i = 0; i < got.size(); i++) {
    INFO("operation " << i);
    CHECK(got[i] == want[i]);
  }
}

// The SHAPE of each tool, and the type of each operation (v66). A V-bit that
// reloads as a flat mill is a chamfer that reloads as a square step, and an
// edge break that reloads as a profile is a full-depth cut round the part —
// both are the silent substitution this project refuses, so both are gated.
void AssertCamShapes(const std::vector<cam::Setup>& setups,
                     const nlohmann::json& expect) {
  if (expect.contains("cam_tool_types")) {
    const auto want =
        expect.at("cam_tool_types").get<std::vector<std::string>>();
    std::vector<std::string> got;
    for (const cam::Setup& setup : setups)
      for (const cam::Tool& t : setup.tools)
        // Through the name table, which refuses a type with no row rather
        // than censusing it as a flat mill.
        got.push_back(cam::ToolTypeName(t.type));
    REQUIRE(got.size() == want.size());
    for (size_t i = 0; i < got.size(); i++) {
      INFO("tool " << i);
      CHECK(got[i] == want[i]);
    }
  }
  if (expect.contains("cam_tool_thread_heads")) {
    // v145: a thread mill's head -- its flat, its neck and the neck's length.
    // A head that reloads without its neck is a cutter the thread mill
    // refuses, and one whose flat reloads as 0 aims every thread a flat's
    // reach too deep.
    const auto want = expect.at("cam_tool_thread_heads")
                          .get<std::vector<std::vector<double>>>();
    std::vector<std::vector<double>> got;
    for (const cam::Setup& setup : setups)
      for (const cam::Tool& t : setup.tools)
        got.push_back({t.tipFlat, t.neckDiameter, t.neckLength});
    REQUIRE(got.size() == want.size());
    for (size_t i = 0; i < got.size(); i++) {
      INFO("tool " << i);
      CHECK(got[i] == want[i]);
    }
  }
  if (expect.contains("cam_op_thread_passes")) {
    const auto want = expect.at("cam_op_thread_passes").get<std::vector<int>>();
    std::vector<int> got;
    for (const cam::Setup& setup : setups)
      for (const cam::Operation& op : setup.operations)
        got.push_back(op.threadPasses);
    CHECK(got == want);
  }
  if (expect.contains("cam_op_climb")) {
    const auto want = expect.at("cam_op_climb").get<std::vector<bool>>();
    std::vector<bool> got;
    for (const cam::Setup& setup : setups)
      for (const cam::Operation& op : setup.operations)
        got.push_back(op.climb);
    CHECK(got == want);
  }
  // v158: cutter compensation in the controller, by name; an op that says
  // nothing loads as off.
  if (expect.contains("cam_op_cutter_comp")) {
    const auto want =
        expect.at("cam_op_cutter_comp").get<std::vector<std::string>>();
    std::vector<std::string> got;
    for (const cam::Setup& setup : setups)
      for (const cam::Operation& op : setup.operations)
        got.push_back(cam::CutterCompName(op.cutterComp));
    CHECK(got == want);
  }
  if (expect.contains("cam_op_types")) {
    const auto want = expect.at("cam_op_types").get<std::vector<std::string>>();
    std::vector<std::string> got;
    for (const cam::Setup& setup : setups)
      for (const cam::Operation& op : setup.operations)
        // Through the table, not a ternary chain ending in "profile" -- that
        // chain would have censused an unhandled type AS a profile and passed,
        // which is a test telling the reader the opposite of the truth.
        got.push_back(cam::OpTypeNameOrThrow(op.type));
    REQUIRE(got.size() == want.size());
    for (size_t i = 0; i < got.size(); i++) {
      INFO("operation " << i);
      CHECK(got[i] == want[i]);
    }
  }
  // v139: each setup's own traverse rate, and its machine's beside it -- the
  // setup's used to reload as 0 while the machine's copy survived, and the
  // two differing in the golden is what shows which one was read.
  if (expect.contains("cam_setup_rapid_feeds")) {
    const auto want =
        expect.at("cam_setup_rapid_feeds").get<std::vector<double>>();
    REQUIRE(setups.size() == want.size());
    for (size_t i = 0; i < setups.size(); i++) {
      INFO("setup " << i);
      CHECK_THAT(setups[i].rapidFeed,
                 Catch::Matchers::WithinAbs(want[i], 1e-9));
    }
  }
  if (expect.contains("cam_machine_rapid_feeds")) {
    const auto want =
        expect.at("cam_machine_rapid_feeds").get<std::vector<double>>();
    REQUIRE(setups.size() == want.size());
    for (size_t i = 0; i < setups.size(); i++) {
      INFO("setup " << i);
      CHECK_THAT(setups[i].machine.rapidFeed,
                 Catch::Matchers::WithinAbs(want[i], 1e-9));
    }
  }
}

// The workpiece and where zero is on it (v68). The stock box is what every
// derived depth, the verifier and the simulator read; the origin is what the
// POST subtracts from every coordinate it writes. A fixed-size sheet that
// reloads as a shrink-wrap, or an origin that reloads at the model origin, is
// a file whose numbers are all offset by however much the box moved — and the
// part comes out looking right in the viewport either way.
void AssertCamStock(const std::vector<cam::Setup>& setups,
                    const std::vector<Body>& bodies,
                    const nlohmann::json& expect) {
  if (expect.contains("cam_stock_boxes")) {
    const auto& want = expect.at("cam_stock_boxes");
    size_t i = 0;
    for (const cam::Setup& setup : setups) {
      REQUIRE(i < want.size());
      glm::dvec3 lo(0.0), hi(0.0);
      INFO("setup " << i);
      REQUIRE(cam::StockBounds(setup, bodies, lo, hi));
      for (int c = 0; c < 3; c++) {
        CHECK_THAT(lo[c], Catch::Matchers::WithinAbs(
                              want[i]["min"][c].get<double>(), 1e-6));
        CHECK_THAT(hi[c], Catch::Matchers::WithinAbs(
                              want[i]["max"][c].get<double>(), 1e-6));
      }
      i++;
    }
    CHECK(i == want.size());
  }
  if (expect.contains("cam_origins")) {
    const auto want =
        expect.at("cam_origins").get<std::vector<std::vector<double>>>();
    size_t i = 0;
    for (const cam::Setup& setup : setups) {
      REQUIRE(i < want.size());
      INFO("setup " << i);
      // Recomputed rather than read: the origin is DERIVED, and the golden
      // asserts the derivation still lands where the file said it did.
      cam::Setup copy = setup;
      REQUIRE(cam::RecomputeOrigin(copy, bodies));
      for (int c = 0; c < 3; c++)
        CHECK_THAT(copy.origin[c], Catch::Matchers::WithinAbs(
                                       want[i][static_cast<size_t>(c)], 1e-6));
      i++;
    }
    CHECK(i == want.size());
  }
}

// How the part is fixtured, and whether the machine has a rotary axis (v67).
// The frame decides the coordinates of every cut, so a setup that reloads
// "as modelled" cuts a laid-flat job in the orientation it was NOT clamped
// in. And the rotary flag is what keeps an A word out of a 3-axis file: the
// two were one number until they were separated
// (docs/cam/setup.md#fixturing-frame-and-rotary-index), and a golden is how the
// separation stays separated.
void AssertCamFrames(const std::vector<cam::Setup>& setups,
                     const nlohmann::json& expect) {
  if (expect.contains("cam_setup_frames")) {
    const auto want =
        expect.at("cam_setup_frames").get<std::vector<std::vector<double>>>();
    std::vector<std::vector<double>> got;
    for (const cam::Setup& setup : setups)
      got.push_back({setup.frame.x, setup.frame.y, setup.frame.z,
                     setup.frame.w}); // [x, y, z, w], as written
    REQUIRE(got.size() == want.size());
    for (size_t i = 0; i < got.size(); i++) {
      INFO("setup " << i);
      REQUIRE(want[i].size() == 4);
      for (int c = 0; c < 4; c++)
        CHECK_THAT(
            got[i][static_cast<size_t>(c)],
            Catch::Matchers::WithinAbs(want[i][static_cast<size_t>(c)], 1e-12));
    }
  }
  if (expect.contains("cam_setup_rotary")) {
    const auto want = expect.at("cam_setup_rotary").get<std::vector<bool>>();
    std::vector<bool> got;
    for (const cam::Setup& setup : setups)
      got.push_back(setup.machine.hasRotaryAxis);
    REQUIRE(got.size() == want.size());
    for (size_t i = 0; i < got.size(); i++) {
      INFO("setup " << i);
      CHECK(got[i] == want[i]);
    }
  }
  // v77: the machine a setup embeds — its name (empty = the job's own), its
  // post, arc fitting, work area and tool library — and, for a file that
  // predates the block, the three keys that used to be the setup's own,
  // read into an unnamed machine.
  if (expect.contains("cam_machine_names")) {
    const auto want =
        expect.at("cam_machine_names").get<std::vector<std::string>>();
    REQUIRE(setups.size() == want.size());
    for (size_t i = 0; i < setups.size(); i++) {
      INFO("setup " << i);
      CHECK(setups[i].machine.name == want[i]);
    }
  }
  if (expect.contains("cam_posts")) {
    const auto want = expect.at("cam_posts").get<std::vector<std::string>>();
    REQUIRE(setups.size() == want.size());
    for (size_t i = 0; i < setups.size(); i++) {
      INFO("setup " << i);
      CHECK(setups[i].machine.post == want[i]);
    }
  }
  if (expect.contains("cam_fit_arcs")) {
    const auto want = expect.at("cam_fit_arcs").get<std::vector<bool>>();
    REQUIRE(setups.size() == want.size());
    for (size_t i = 0; i < setups.size(); i++) {
      INFO("setup " << i);
      CHECK(setups[i].machine.fitArcs == want[i]);
    }
  }
  if (expect.contains("cam_machine_travel_max")) {
    const auto& want = expect.at("cam_machine_travel_max");
    REQUIRE(setups.size() == want.size());
    for (size_t i = 0; i < setups.size(); i++) {
      INFO("setup " << i);
      if (want[i].is_null()) {
        CHECK(!setups[i].machine.HasWorkArea());
        continue;
      }
      REQUIRE(setups[i].machine.HasWorkArea());
      for (int c = 0; c < 3; c++)
        CHECK_THAT(setups[i].machine.travelMax[c],
                   Catch::Matchers::WithinAbs(want[i][c].get<double>(), 1e-9));
    }
  }
  if (expect.contains("cam_op_finish_tools")) {
    const auto want = expect.at("cam_op_finish_tools").get<std::vector<int>>();
    std::vector<int> got;
    for (const cam::Setup& setup : setups)
      for (const cam::Operation& op : setup.operations)
        got.push_back(op.finishTool);
    REQUIRE(got.size() == want.size());
    for (size_t i = 0; i < got.size(); i++) {
      INFO("op " << i);
      CHECK(got[i] == want[i]);
    }
  }
  if (expect.contains("cam_op_lead_arcs")) {
    const auto want = expect.at("cam_op_lead_arcs").get<std::vector<bool>>();
    std::vector<bool> got;
    for (const cam::Setup& setup : setups)
      for (const cam::Operation& op : setup.operations)
        got.push_back(op.leadArcs);
    REQUIRE(got.size() == want.size());
    for (size_t i = 0; i < got.size(); i++) {
      INFO("op " << i);
      CHECK(got[i] == want[i]);
    }
  }
  if (expect.contains("cam_op_drilled_bores")) {
    const auto want =
        expect.at("cam_op_drilled_bores").get<std::vector<double>>();
    std::vector<double> got;
    for (const cam::Setup& setup : setups)
      for (const cam::Operation& op : setup.operations)
        got.push_back(op.drilledBores);
    REQUIRE(got.size() == want.size());
    for (size_t i = 0; i < got.size(); i++) {
      INFO("op " << i);
      CHECK(std::abs(got[i] - want[i]) < 1e-9);
    }
  }
  if (expect.contains("cam_op_reliefs")) {
    const auto want =
        expect.at("cam_op_reliefs").get<std::vector<std::string>>();
    std::vector<std::string> got;
    for (const cam::Setup& setup : setups)
      for (const cam::Operation& op : setup.operations)
        got.push_back(op.cornerRelief == cam::CornerRelief::Dogbone ? "dogbone"
                      : op.cornerRelief == cam::CornerRelief::TBone ? "tbone"
                                                                    : "none");
    REQUIRE(got.size() == want.size());
    for (size_t i = 0; i < got.size(); i++) {
      INFO("op " << i);
      CHECK(got[i] == want[i]);
    }
  }
  if (expect.contains("cam_op_pecks")) {
    const auto want = expect.at("cam_op_pecks").get<std::vector<double>>();
    std::vector<double> got;
    for (const cam::Setup& setup : setups)
      for (const cam::Operation& op : setup.operations)
        got.push_back(op.peck);
    REQUIRE(got.size() == want.size());
    for (size_t i = 0; i < got.size(); i++) {
      INFO("op " << i);
      CHECK_THAT(got[i], Catch::Matchers::WithinAbs(want[i], 1e-9));
    }
  }
  if (expect.contains("cam_split_output")) {
    const auto want = expect.at("cam_split_output").get<std::vector<bool>>();
    REQUIRE(setups.size() == want.size());
    for (size_t i = 0; i < setups.size(); i++) {
      INFO("setup " << i);
      CHECK(setups[i].splitOutput == want[i]);
    }
  }
  if (expect.contains("cam_machine_library_sizes")) {
    const auto want =
        expect.at("cam_machine_library_sizes").get<std::vector<size_t>>();
    REQUIRE(setups.size() == want.size());
    for (size_t i = 0; i < setups.size(); i++) {
      INFO("setup " << i);
      CHECK(setups[i].machine.library.size() == want[i]);
    }
  }
}

// What a job HOLDS (v74): the parts it cuts, where each sits in the stock,
// and which part each machining selection is on. The qualifier is the whole
// point of the bump -- a target that reloads without it resolves against
// whatever body answers to the same element name, which is the wrong part,
// cut for real.
void AssertJobParts(const cam::JobDocument& job, const nlohmann::json& expect) {
  // v224: every expression text the job holds -- owner, path, text -- in
  // walk order (docs/cam/README.md#numbers-that-are-expressions).
  if (expect.contains("expr_texts")) {
    nlohmann::json got = nlohmann::json::array();
    const_cast<cam::JobDocument&>(job).VisitExprs(
        [&](const std::string& owner, const ExprSlot& slot) {
          if (slot.Bound())
            got.push_back({owner, slot.Path(), slot.Expr()});
        });
    CHECK(got == expect.at("expr_texts"));
  }
  if (expect.contains("job_parts")) {
    const auto want = expect.at("job_parts").get<std::vector<std::string>>();
    std::vector<std::string> got;
    for (const cam::JobPart& p : job.GetParts())
      got.push_back(p.name);
    CHECK(got == want);
  }
  // v135: which configuration of its source each job part cuts.
  if (expect.contains("job_part_configurations")) {
    const auto want =
        expect.at("job_part_configurations").get<std::vector<uint64_t>>();
    std::vector<uint64_t> got;
    for (const cam::JobPart& p : job.GetParts())
      got.push_back(p.configuration);
    CHECK(got == want);
  }
  if (expect.contains("job_target_parts")) {
    const auto want =
        expect.at("job_target_parts").get<std::vector<uint64_t>>();
    std::vector<uint64_t> got;
    for (const cam::Setup& s : job.GetSetups())
      for (const cam::Operation& op : s.operations)
        for (const cam::Target& t : op.targets)
          got.push_back(t.jobPartId);
    CHECK(got == want);
  }
  // What order it CUTS in (v75), and the order that produces. Both, because
  // the field is only worth having if it reaches the list the post walks.
  if (expect.contains("cam_order")) {
    const std::string want = expect.at("cam_order").get<std::string>();
    REQUIRE(!job.GetSetups().empty());
    const cam::OrderOutputBy o = job.GetSetups()[0].order;
    const std::string got = o == cam::OrderOutputBy::Tool   ? "tool"
                            : o == cam::OrderOutputBy::Part ? "part"
                                                            : "authored";
    CHECK(got == want);
  }
  if (expect.contains("cam_cutting_order")) {
    const auto want =
        expect.at("cam_cutting_order").get<std::vector<uint64_t>>();
    REQUIRE(!job.GetSetups().empty());
    const cam::Setup& s = job.GetSetups()[0];
    std::vector<uint64_t> got;
    for (size_t i : cam::CuttingOrder(s))
      got.push_back(s.operations[i].id);
    CHECK(got == want);
  }
  // Which parts are clamped differently from the setup, and how (v76). A
  // null entry is a placement with no frame of its own -- which must reload
  // as ABSENT, not as an identity that quietly un-clamps the part.
  if (expect.contains("job_placement_frames")) {
    const auto& want = expect.at("job_placement_frames");
    std::vector<const cam::Placement*> got;
    for (const cam::Setup& s : job.GetSetups())
      for (const cam::Placement& p : s.placements)
        got.push_back(&p);
    REQUIRE(got.size() == want.size());
    for (size_t i = 0; i < got.size(); i++) {
      INFO("placement " << i);
      if (want[i].is_null()) {
        CHECK_FALSE(got[i]->frame.has_value());
        continue;
      }
      REQUIRE(got[i]->frame.has_value());
      const glm::dquat& q = *got[i]->frame;
      const double c[4] = {q.x, q.y, q.z, q.w};
      for (int k = 0; k < 4; k++)
        CHECK_THAT(c[k],
                   Catch::Matchers::WithinAbs(
                       want[i][static_cast<size_t>(k)].get<double>(), 1e-12));
    }
  }
  if (expect.contains("job_placements")) {
    const auto& want = expect.at("job_placements");
    std::vector<cam::Placement> got;
    for (const cam::Setup& s : job.GetSetups())
      for (const cam::Placement& p : s.placements)
        got.push_back(p);
    REQUIRE(got.size() == want.size());
    for (size_t i = 0; i < got.size(); i++) {
      INFO("placement " << i);
      CHECK(got[i].jobPartId == want[i].at("part").get<uint64_t>());
      CHECK_THAT(got[i].pos.x, Catch::Matchers::WithinAbs(
                                   want[i].at("pos")[0].get<double>(), 1e-9));
      CHECK_THAT(got[i].pos.y, Catch::Matchers::WithinAbs(
                                   want[i].at("pos")[1].get<double>(), 1e-9));
      CHECK_THAT(got[i].rotZdeg, Catch::Matchers::WithinAbs(
                                     want[i].at("rot_z").get<double>(), 1e-9));
      CHECK(got[i].enabled == want[i].at("enabled").get<bool>());
    }
  }
}

// Which face Z zero was picked from. On the SETUP, so a job reopened from its
// own file still knows — the panel used to ask a session field and answered
// "Z zero is not set yet" about an origin it had saved and was using.
// v91: where the bed sits on the sheet, and which corner X0Y0 is measured
// from. Both decide where the cutting ends up; a setup that loses either
// comes back cutting somewhere else.
void AssertCamReach(const std::vector<cam::Setup>& setups,
                    const nlohmann::json& expect) {
  if (expect.contains("cam_origin_at")) {
    const auto& want = expect.at("cam_origin_at");
    REQUIRE(want.size() == setups.size());
    for (size_t i = 0; i < setups.size(); i++) {
      const std::string at =
          setups[i].originAt == cam::OriginAt::StockCentre ? "stock_centre"
          : setups[i].originAt == cam::OriginAt::ModelMin  ? "model_min"
          : setups[i].originAt == cam::OriginAt::StockMax  ? "stock_max"
                                                           : "stock_min";
      INFO("setup " << i << " origin_at");
      CHECK(at == want[i].get<std::string>());
    }
  }
  if (expect.contains("cam_tool_chiploads")) {
    // v92: a cutter's own chip-load figures. A tool that loses them falls
    // back to a rule off its diameter, silently cutting the citation off
    // every finding it appears in.
    const auto& want = expect.at("cam_tool_chiploads");
    std::vector<std::pair<double, double>> got;
    for (const cam::Setup& s : setups)
      for (const cam::Tool& t : s.tools)
        got.emplace_back(t.chiploadMin, t.chiploadMax);
    REQUIRE(got.size() == want.size());
    for (size_t i = 0; i < got.size(); i++) {
      INFO("tool " << i << " chipload");
      CHECK_THAT(got[i].first,
                 Catch::Matchers::WithinAbs(want[i][0].get<double>(), 1e-12));
      CHECK_THAT(got[i].second,
                 Catch::Matchers::WithinAbs(want[i][1].get<double>(), 1e-12));
    }
  }
  if (expect.contains("cam_op_sample_steps")) {
    // v122: a rotary pass's spacing ALONG the axis. Checked because the
    // surfacing round shipped a bug of exactly this shape -- an adaptive
    // op's `stepover` was written only for some op types, so it reloaded as
    // the default, in a golden that carried the real value and compared only
    // op type NAMES.
    const auto& want = expect.at("cam_op_sample_steps");
    std::vector<double> got;
    for (const cam::Setup& s : setups)
      for (const cam::Operation& o : s.operations)
        got.push_back(o.sampleStep);
    REQUIRE(got.size() == want.size());
    for (size_t i = 0; i < got.size(); i++) {
      INFO("op " << i << " sample_step_mm");
      CHECK_THAT(got[i],
                 Catch::Matchers::WithinAbs(want[i].get<double>(), 1e-12));
    }
  }
  if (expect.contains("cam_op_rotary_patterns")) {
    // v123: parallel passes or one spiral. A spiral that reloads as parallel
    // is a different cut from the same file, and nothing else would say so.
    const auto& want = expect.at("cam_op_rotary_patterns");
    std::vector<std::string> got;
    for (const cam::Setup& s : setups)
      for (const cam::Operation& o : s.operations)
        got.push_back(cam::RotaryPatternName(o.rotaryPattern));
    REQUIRE(got.size() == want.size());
    for (size_t i = 0; i < got.size(); i++) {
      INFO("op " << i << " rotary_pattern");
      CHECK(got[i] == want[i].get<std::string>());
    }
  }
  if (expect.contains("cam_op_leads")) {
    // v124: a helical pass's lead, signed for the hand. A lead that reloads
    // as 0 follows the part's own twist instead -- a different cut, and on a
    // part with no twist, a different PATTERN.
    const auto& want = expect.at("cam_op_leads");
    std::vector<double> got;
    for (const cam::Setup& s : setups)
      for (const cam::Operation& o : s.operations)
        got.push_back(o.leadMm);
    REQUIRE(got.size() == want.size());
    for (size_t i = 0; i < got.size(); i++) {
      INFO("op " << i << " lead_mm");
      CHECK_THAT(got[i],
                 Catch::Matchers::WithinAbs(want[i].get<double>(), 1e-12));
    }
  }
  if (expect.contains("cam_op_index_a")) {
    // v136: the indices one operation is cut at. A list that reloads empty
    // cuts ONE crenel of four, at the setup's own index, and verifies clean.
    const auto& want = expect.at("cam_op_index_a");
    std::vector<std::vector<double>> got;
    for (const cam::Setup& s : setups)
      for (const cam::Operation& o : s.operations)
        got.push_back(o.indexA);
    REQUIRE(got.size() == want.size());
    for (size_t i = 0; i < got.size(); i++) {
      INFO("op " << i << " index_a_deg");
      CHECK(got[i] == want[i].get<std::vector<double>>());
    }
  }
  if (expect.contains("cam_op_engrave_widths") ||
      expect.contains("cam_op_engrave_depths")) {
    // v138: an engraving's groove, stated as its width or its depth. One
    // that reloads as 0 is refused at the next generate ("state width_mm or
    // depth_mm"); one that reloads as the OTHER statement is a different
    // groove for any tool but the one it was typed for.
    std::vector<double> widths, depths;
    for (const cam::Setup& s : setups)
      for (const cam::Operation& o : s.operations) {
        widths.push_back(o.engraveWidth);
        depths.push_back(o.engraveDepth);
      }
    const auto check = [](const char* key, const std::vector<double>& got,
                          const nlohmann::json& want) {
      REQUIRE(got.size() == want.size());
      for (size_t i = 0; i < got.size(); i++) {
        INFO("op " << i << " " << key);
        CHECK_THAT(got[i],
                   Catch::Matchers::WithinAbs(want[i].get<double>(), 1e-12));
      }
    };
    if (expect.contains("cam_op_engrave_widths"))
      check("width_mm", widths, expect.at("cam_op_engrave_widths"));
    if (expect.contains("cam_op_engrave_depths"))
      check("depth_mm", depths, expect.at("cam_op_engrave_depths"));
  }
  if (expect.contains("cam_op_rest_from_tools")) {
    // v125: a rest pass's reference cutter. One that reloads as 0 cuts the
    // whole region again with the small tool -- hours, for a corner.
    const auto want =
        expect.at("cam_op_rest_from_tools").get<std::vector<int>>();
    std::vector<int> got;
    for (const cam::Setup& s : setups)
      for (const cam::Operation& o : s.operations)
        got.push_back(o.restFromTool);
    CHECK(got == want);
  }
  if (expect.contains("cam_op_stepdowns")) {
    // v123: a rotary op reads its stepdown, as the depth between layers;
    // v125: so does a raster, which then roughs.
    const auto& want = expect.at("cam_op_stepdowns");
    std::vector<double> got;
    for (const cam::Setup& s : setups)
      for (const cam::Operation& o : s.operations)
        got.push_back(o.stepdown);
    REQUIRE(got.size() == want.size());
    for (size_t i = 0; i < got.size(); i++) {
      INFO("op " << i << " stepdown");
      CHECK_THAT(got[i],
                 Catch::Matchers::WithinAbs(want[i].get<double>(), 1e-12));
    }
  }
  if (expect.contains("cam_tool_holders")) {
    // v121: the stickout and the collet nut. A tool that loses either stops
    // being checked against holder collisions ENTIRELY and silently -- the
    // check reads "nobody stated a holder", which is indistinguishable from
    // a job that never had one.
    const auto& want = expect.at("cam_tool_holders");
    std::vector<std::pair<double, double>> got;
    for (const cam::Setup& s : setups)
      for (const cam::Tool& t : s.tools)
        got.emplace_back(t.overallLength, t.collarDiameter);
    REQUIRE(got.size() == want.size());
    for (size_t i = 0; i < got.size(); i++) {
      INFO("tool " << i << " holder");
      CHECK_THAT(got[i].first,
                 Catch::Matchers::WithinAbs(want[i][0].get<double>(), 1e-12));
      CHECK_THAT(got[i].second,
                 Catch::Matchers::WithinAbs(want[i][1].get<double>(), 1e-12));
    }
  }
  if (expect.contains("cam_rotary_mounts")) {
    // v132: how the rotary is installed. Lost on a load, a Y-mounted B axis
    // posts as an X-mounted A -- across the part -- or does not post at all.
    const auto& want = expect.at("cam_rotary_mounts");
    REQUIRE(setups.size() == want.size());
    for (size_t i = 0; i < setups.size(); i++) {
      const cam::RotaryMount& r = setups[i].machine.rotary;
      CHECK(std::string(1, r.along) == want[i][0].get<std::string>());
      CHECK(r.chuckEnd == want[i][1].get<int>());
      CHECK(std::string(1, r.word) == want[i][2].get<std::string>());
      CHECK(std::string(r.topSign < 0 ? "-" : "+") + r.topAxis ==
            want[i][3].get<std::string>());
    }
  }
  if (expect.contains("cam_holdings")) {
    // v132: the chuck and the tailstock every rotary path is kept out of.
    const auto& want = expect.at("cam_holdings");
    REQUIRE(setups.size() == want.size());
    for (size_t i = 0; i < setups.size(); i++) {
      const cam::RotaryHolding& h = setups[i].machine.holding;
      CHECK(h.chuckDiameter == want[i][0].get<double>());
      CHECK(h.gripLength == want[i][1].get<double>());
      CHECK(h.hasTailstock == want[i][2].get<bool>());
      CHECK(h.centreLength == want[i][3].get<double>());
      CHECK(h.centreDiameter == want[i][4].get<double>());
      CHECK(h.tailBodyDiameter == want[i][5].get<double>());
      CHECK(h.clearance == want[i][6].get<double>());
    }
  }
  if (expect.contains("cam_setup_holding")) {
    // v132: where a setup's part is held, and by what.
    const auto& want = expect.at("cam_setup_holding");
    REQUIRE(setups.size() == want.size());
    for (size_t i = 0; i < setups.size(); i++) {
      const cam::Setup& s = setups[i];
      const std::string held = s.heldIn == cam::Setup::HeldIn::Rotary ? "rotary"
                               : s.heldIn == cam::Setup::HeldIn::Bed
                                   ? "bed"
                                   : "derived";
      CHECK(held == want[i][0].get<std::string>());
      CHECK(s.gripLength == want[i][1].get<double>());
      CHECK(s.tailstock == want[i][2].get<int>());
      CHECK(s.chuck == want[i][3].get<int>());
    }
  }
  if (expect.contains("cam_tool_shanks")) {
    // v131: how wide the tool is above its flutes. Lost on a load, a 3 mm
    // cutter on a 6 mm shank reads as a plain 3 mm one again, and the op
    // that drives that shank into a wall stops being refused.
    const auto& want = expect.at("cam_tool_shanks");
    std::vector<double> got;
    for (const cam::Setup& s : setups)
      for (const cam::Tool& t : s.tools)
        got.push_back(t.shankDiameter);
    REQUIRE(got.size() == want.size());
    for (size_t i = 0; i < got.size(); i++) {
      INFO("tool " << i << " shank");
      CHECK_THAT(got[i],
                 Catch::Matchers::WithinAbs(want[i].get<double>(), 1e-12));
    }
  }
  if (expect.contains("cam_fixtures")) {
    // v126: what holds the stock (docs/cam/setup.md#workholding-fixtures). A
    // fixture that loses its place or its size stops being where the clamp is,
    // and the verifier then signs off a path through the real one.
    const auto& want = expect.at("cam_fixtures");
    std::vector<const cam::Fixture*> got;
    for (const cam::Setup& s : setups)
      for (const cam::Fixture& f : s.fixtures)
        got.push_back(&f);
    REQUIRE(got.size() == want.size());
    for (size_t i = 0; i < got.size(); i++) {
      INFO("fixture " << i);
      const cam::Fixture& f = *got[i];
      const nlohmann::json& w = want[i];
      CHECK(f.name == w.at("name").get<std::string>());
      CHECK(f.sourceDocId == w.value("part", uint64_t{0}));
      CHECK(f.IsBox() == w.contains("box"));
      for (int k = 0; k < 3; k++) {
        CHECK_THAT(f.pos[k], Catch::Matchers::WithinAbs(
                                 w.at("pos")[k].get<double>(), 1e-12));
        if (w.contains("box"))
          CHECK_THAT(f.box[k], Catch::Matchers::WithinAbs(
                                   w.at("box")[k].get<double>(), 1e-12));
      }
      CHECK_THAT(f.rotZdeg,
                 Catch::Matchers::WithinAbs(w.value("rot_z", 0.0), 1e-12));
      CHECK(f.enabled == w.value("enabled", true));
      // v127: resting on the stock (docs/cam/setup.md#seats). A seat
      // that loses its edge or its distances puts the clamp somewhere else
      // on the board, and the verifier then checks the wrong place.
      CHECK(f.seat.has_value() == w.contains("seat"));
      if (f.seat && w.contains("seat")) {
        const nlohmann::json& ws = w.at("seat");
        CHECK(f.seat->face.featureId == ws.at("feature").get<uint64_t>());
        CHECK(f.seat->face.name == ws.at("name").get<std::string>());
        CHECK(cam::StockEdgeName(f.seat->edge) ==
              ws.at("edge").get<std::string>());
        CHECK_THAT(
            f.seat->alongMm,
            Catch::Matchers::WithinAbs(ws.at("along_mm").get<double>(), 1e-12));
        CHECK_THAT(f.seat->overMm, Catch::Matchers::WithinAbs(
                                       ws.at("over_mm").get<double>(), 1e-12));
        CHECK_THAT(f.seat->spinDeg, Catch::Matchers::WithinAbs(
                                        ws.value("spin_deg", 0.0), 1e-12));
      }
    }
  }
  if (expect.contains("cam_reach_offsets")) {
    const auto& want = expect.at("cam_reach_offsets");
    REQUIRE(want.size() == setups.size());
    for (size_t i = 0; i < setups.size(); i++) {
      INFO("setup " << i << " reach_offset");
      CHECK_THAT(setups[i].reachOffset.x,
                 Catch::Matchers::WithinAbs(want[i][0].get<double>(), 1e-9));
      CHECK_THAT(setups[i].reachOffset.y,
                 Catch::Matchers::WithinAbs(want[i][1].get<double>(), 1e-9));
    }
  }
}

void AssertCamTopFace(const std::vector<cam::Setup>& setups,
                      const nlohmann::json& expect) {
  if (!expect.contains("cam_top_face"))
    return;
  REQUIRE(!setups.empty());
  CHECK(setups[0].topFace.ref.name ==
        expect.at("cam_top_face").get<std::string>());
}

// The document's display units (v64). Optional, like the CAM assertions:
// only the goldens that say anything about units are checked. Worth a golden
// of its own because the failure mode is silent — a file that says "in" and
// loads as mm is wrong in every dimension it shows and looks entirely
// reasonable, which is why the loader REFUSES an unknown string rather than
// substituting one.
void AssertUnits(const Document& doc, const nlohmann::json& expect) {
  if (!expect.contains("units"))
    return;
  const nlohmann::json& want = expect.at("units");
  const units::System& got = doc.Units();
  CHECK(std::string(units::ToString(got.length)) ==
        want.at("length").get<std::string>());
  CHECK(std::string(units::ToString(got.mass)) ==
        want.at("mass").get<std::string>());
  CHECK(std::string(units::ToString(got.angle)) ==
        want.at("angle").get<std::string>());
}

// Tolerances (v98). Optional, like the CAM and units assertions. Worth
// gating because the failure is silent in a particular way: a tolerance that
// fails to reload does not break the document or move a surface — the part
// looks exactly right and is simply no longer the size anybody decided on.
// The ELEMENT ref is checked as well as the class, since a tolerance that
// reloads pointing at the wrong face is worse than one that is missing.
void AssertTolerances(const Document& doc, const nlohmann::json& expect) {
  if (!expect.contains("tolerances"))
    return;
  const nlohmann::json& want = expect.at("tolerances");
  REQUIRE(doc.GetTolerances().size() == want.size());
  for (size_t i = 0; i < want.size(); i++) {
    INFO("tolerance " << i);
    const Tolerance& got = doc.GetTolerances()[i];
    CHECK(got.ref.name == want[i].at("element").get<std::string>());
    CHECK(got.ref.featureId == want[i].at("feature_id").get<uint64_t>());
    // The second ref is what makes it a DISTANCE rather than a size, so a
    // golden that loses it reloads as a tolerance on the wrong thing
    // entirely — with limits that still look plausible.
    CHECK(got.ref2.name == want[i].value("b_element", std::string{}));
    CHECK(got.ref2.featureId == want[i].value("b_feature_id", uint64_t{0}));
    CHECK(got.IsDistance() == want[i].contains("b_element"));
    CHECK(got.isoClass == want[i].value("class", std::string{}));
    // v179: a printed press. Lost, the cap and its pin reload as two
    // unbanded faces, and their press is a clash again.
    CHECK(got.printedPress ==
          (want[i].value("printed", std::string{}) == "press"));
    CHECK_THAT(got.lower,
               Catch::Matchers::WithinAbs(want[i].value("lower", 0.0), 1e-12));
    CHECK_THAT(got.upper,
               Catch::Matchers::WithinAbs(want[i].value("upper", 0.0), 1e-12));
  }
}

// Datum features and geometric tolerances (v308): the letter on its face,
// the frame on its faces with its zone, Ø, modifier and datums in order. A
// frame reloaded against other datums is a different requirement on the
// part, and the STEP file would carry it.
void AssertGdt(const Document& doc, const nlohmann::json& expect) {
  if (!expect.contains("gdt")) {
    CHECK(doc.GetDatumFeatures().empty());
    CHECK(doc.GetGeometricTolerances().empty());
    return;
  }
  const nlohmann::json& want = expect.at("gdt");
  const nlohmann::json& datums = want.at("datum_features");
  REQUIRE(doc.GetDatumFeatures().size() == datums.size());
  for (size_t i = 0; i < datums.size(); i++) {
    const DatumFeature& got = doc.GetDatumFeatures()[i];
    CHECK(got.letter == datums[i].at("letter").get<std::string>());
    CHECK(got.ref.featureId == datums[i].at("feature_id").get<uint64_t>());
    CHECK(got.ref.name == datums[i].at("element").get<std::string>());
  }
  const nlohmann::json& frames = want.at("geometric_tolerances");
  REQUIRE(doc.GetGeometricTolerances().size() == frames.size());
  for (size_t i = 0; i < frames.size(); i++) {
    const GeometricTolerance& got = doc.GetGeometricTolerances()[i];
    CHECK(std::string(GeoSymbolToString(got.fcf.symbol)) ==
          frames[i].at("symbol").get<std::string>());
    CHECK_THAT(got.fcf.tolerance.value,
               Catch::Matchers::WithinAbs(
                   frames[i].at("tolerance_mm").get<double>(), 1e-12));
    CHECK(got.fcf.diameterZone == frames[i].value("diameter", false));
    CHECK(std::string(MaterialModifierToString(got.fcf.modifier)) ==
          frames[i].value("modifier", std::string("none")));
    CHECK(got.fcf.datums ==
          frames[i].value("datums", std::vector<std::string>{}));
    REQUIRE(got.refs.size() == frames[i].at("faces").size());
    for (size_t k = 0; k < got.refs.size(); k++)
      CHECK(got.refs[k].name == frames[i].at("faces")[k].get<std::string>());
  }
}

// The sheet-metal rules, and — the half a stored field cannot show — the
// numbers they RESOLVE to. A golden that reloads its gauge but derives a
// different K bends the same part to a different flat length, and the
// document looks identical either way.
void AssertSheetMetal(const Document& doc, const nlohmann::json& expect) {
  if (!expect.contains("sheet_metal")) {
    CHECK_FALSE(doc.SheetMetal().has_value());
    return;
  }
  const nlohmann::json& want = expect.at("sheet_metal");
  REQUIRE(doc.SheetMetal().has_value());
  const sheet::SheetMetalRules& got = *doc.SheetMetal();
  CHECK(got.material == want.at("material").get<std::string>());
  CHECK(got.gauge == want.at("gauge").get<std::string>());
  CHECK_THAT(got.thickness, Catch::Matchers::WithinAbs(
                                want.at("thickness").get<double>(), 1e-9));
  const double radius = got.EffectiveBendRadius();
  CHECK_THAT(radius, Catch::Matchers::WithinAbs(
                         want.at("bend_radius").get<double>(), 1e-9));
  CHECK_THAT(
      got.EffectiveKFactor(radius),
      Catch::Matchers::WithinAbs(want.at("k_factor").get<double>(), 1e-9));
  CHECK(sheet::ReliefStyleName(got.reliefStyle) ==
        want.value("relief", std::string("rectangular")));
  if (want.contains("relief_width"))
    CHECK_THAT(got.EffectiveReliefWidth(),
               Catch::Matchers::WithinAbs(want.at("relief_width").get<double>(),
                                          1e-9));
  if (want.contains("relief_depth"))
    CHECK_THAT(got.EffectiveReliefDepth(radius),
               Catch::Matchers::WithinAbs(want.at("relief_depth").get<double>(),
                                          1e-9));
}

// The studies a golden part carries: an old file's as read for the move
// (Document::OldStudiesRead) -- or `studiesIn`, those studies as a
// simulation saved and read them back, for a part that went through the
// current writer, which keeps none (StudiesThroughSimulation).
void AssertMatchesExpect(const Document& doc, const nlohmann::json& expect,
                         const std::vector<fem::Study>* studiesIn = nullptr) {
  const std::vector<fem::Study> none;
  const std::vector<fem::Study>& studies = studiesIn != nullptr ? *studiesIn
                                           : doc.OldStudiesRead() != nullptr
                                               ? doc.OldStudiesRead()->studies
                                               : none;
  // How many studies the file carries: from v226 none (a part keeps none),
  // before it those an open moves into a simulation.
  if (expect.contains("old_studies"))
    CHECK(studies.size() == expect.at("old_studies").get<size_t>());
  if (expect.contains("generator"))
    CHECK(doc.Generator() == expect.at("generator"));
  if (expect.contains("catalogs"))
    CHECK(doc.GetCatalogs() == expect.at("catalogs"));
  // v161: the template library a lone part carries, by name and revision,
  // and each instance's template and the revision it expands.
  if (expect.contains("templates")) {
    nlohmann::json got = nlohmann::json::array();
    for (const tmpl::Template& t : doc.GetTemplates())
      got.push_back({t.name, t.revision});
    CHECK(got == expect.at("templates"));
  }
  if (expect.contains("template_instances")) {
    nlohmann::json got = nlohmann::json::array();
    for (const auto& f : doc.GetFeatures())
      if (const auto* tf = dynamic_cast<const TemplateFeature*>(f.get()))
        got.push_back({tf->templateName, tf->definition.revision,
                       tf->GetError().empty()});
    CHECK(got == expect.at("template_instances"));
  }
  // v291: the Frames each instance publishes, by its name and the
  // template's, and where they stand.
  if (expect.contains("template_frames")) {
    nlohmann::json got = nlohmann::json::array();
    for (const auto& f : doc.GetFeatures())
      if (const auto* tf = dynamic_cast<const TemplateFeature*>(f.get()))
        for (const FrameFeature* fr : tf->PublishedFrames()) {
          const glm::dvec3 o = fr->Origin();
          got.push_back(
              {tf->GetName(),
               fr->GetName(),
               {std::round(o.x * 1e6) / 1e6, std::round(o.y * 1e6) / 1e6,
                std::round(o.z * 1e6) / 1e6}});
        }
    CHECK(got == expect.at("template_frames"));
  }
  AssertTolerances(doc, expect);
  AssertGdt(doc, expect);
  AssertSheetMetal(doc, expect);
  // v222: every expression text the part holds, with its owner, in walk
  // order -- the rules', the tolerances' and the feature gaps' among them.
  if (expect.contains("expr_texts")) {
    nlohmann::json got = nlohmann::json::array();
    const_cast<Document&>(doc).ForEachExprText(
        [&](const std::string& owner, const std::string& text) {
          got.push_back({owner, text});
        });
    CHECK(got == expect.at("expr_texts"));
  }
  // v249: where the part comes from, read back as declared
  // (docs/assemblies/README.md#part-sources); absent when unsourced.
  if (expect.contains("source"))
    CHECK(partsource::ToJson(doc.PartSource()) == expect.at("source"));
  // v260: the route a part is the output of, and each Frame's route block
  // (docs/assemblies/routing.md#saved-form).
  if (expect.contains("route_owner")) {
    CHECK(doc.RouteOwnerOf().assembly ==
          expect.at("route_owner").at("assembly").get<uint64_t>());
    CHECK(doc.RouteOwnerOf().route ==
          expect.at("route_owner").at("route").get<uint64_t>());
  }
  if (expect.contains("frame_routes")) {
    nlohmann::json got = nlohmann::json::object();
    for (size_t i = 0; i < doc.FeatureCount(); i++)
      if (const auto* fr = dynamic_cast<const FrameFeature*>(doc.GetFeature(i));
          fr != nullptr && fr->route) {
        nlohmann::json b{{"bore_mm", fr->route->boreMm.value}};
        if (fr->route->stubMm)
          b["stub_mm"] = fr->route->stubMm->value;
        if (fr->route->internalMm)
          b["internal_mm"] = fr->route->internalMm->value;
        got[fr->GetName()] = b;
      }
    CHECK(got == expect.at("frame_routes"));
  }
  // v272: datums on datums (docs/modeling/README.md#datums-on-datums). A
  // through Frame resolves where its points put it, and a point read as
  // something else -- the frame id lost, a stale coordinate kept -- moves
  // the frame; the golden states each frame's origin and axes.
  if (expect.contains("frames")) {
    for (const auto& [name, want] : expect.at("frames").items()) {
      INFO("frame " << name);
      const FrameFeature* fr = nullptr;
      for (const auto& f : doc.GetFeatures())
        if (f->GetName() == name)
          fr = dynamic_cast<const FrameFeature*>(f.get());
      REQUIRE(fr != nullptr);
      CHECK(fr->GetError().empty());
      const auto near = [](const glm::dvec3& got, const nlohmann::json& w) {
        for (int k = 0; k < 3; k++)
          CHECK_THAT(got[k],
                     Catch::Matchers::WithinAbs(w.at(k).get<double>(), 1e-9));
      };
      near(fr->Origin(), want.at("origin"));
      near(fr->ZAxis(), want.at("z"));
      near(fr->XAxis(), want.at("x"));
    }
  }
  // v160: the project's requirements a lone part carries, read back as
  // the requirements they are (docs/requirements/README.md#saved-form).
  {
    const auto list = req::ListFromJson(doc.GetRequirementsRaw());
    const nlohmann::json want =
        expect.value("requirements", nlohmann::json::array());
    REQUIRE(list.size() == want.size());
    for (size_t i = 0; i < list.size(); i++) {
      INFO("requirement " << i);
      CHECK(list[i].name == want[i].at("name").get<std::string>());
      CHECK(list[i].Kind() == want[i].at("kind").get<std::string>());
      CHECK(list[i].bound.kind == want[i].at("bound").get<std::string>());
      CHECK(list[i].revision == want[i].at("revision").get<int>());
      CHECK(list[i].evidence.taken == want[i].at("evidence").get<bool>());
    }
  }
  // v275: whole-part reference flag
  // (docs/modeling/derived.md#reference-parts).
  if (expect.contains("reference")) {
    const bool want = expect.at("reference").get<bool>();
    CHECK(doc.IsReference() == want);
    for (const Body& body : doc.GetBodies())
      CHECK(body.reference == want);
  }
  CHECK(doc.FeatureCount() == expect.at("features").get<size_t>());
  REQUIRE(doc.GetBodies().size() == expect.at("bodies").get<size_t>());
  // v165: the building materials, each slug read back as itself.
  if (expect.contains("body_materials")) {
    std::vector<std::string> got;
    for (const auto& body : doc.GetBodies())
      got.push_back(body.material);
    std::sort(got.begin(), got.end());
    CHECK(got == expect.at("body_materials").get<std::vector<std::string>>());
  }
  // v240: what each body weighs, its mass override's where it has one
  // (v280: its share of the part mass).
  if (expect.contains("body_masses_g")) {
    const auto mass = Measure::MassOfPart(doc);
    REQUIRE(mass.has_value());
    std::vector<double> got;
    for (const Measure::BodyMass& bm : mass->bodies) {
      REQUIRE(bm.massKnown);
      got.push_back(bm.massG);
    }
    auto want = expect.at("body_masses_g").get<std::vector<double>>();
    std::sort(got.begin(), got.end());
    std::sort(want.begin(), want.end());
    REQUIRE(got.size() == want.size());
    for (size_t i = 0; i < got.size(); i++)
      CHECK_THAT(got[i], Catch::Matchers::WithinRel(want[i], 1e-6));
  }
  // v182: a Derived copy's size bands, carried from its source in the
  // snapshot and stamped on the copy under its own face names.
  if (expect.contains("fit_bands")) {
    std::vector<std::string> got;
    for (const auto& body : doc.GetBodies())
      for (const FitBand& f : body.fitBands) {
        CHECK(f.face.featureId == body.createdBy);
        CHECK(body.elementMap.Resolve(f.face.name));
        char buf[160];
        std::snprintf(buf, sizeof buf, "%s %s %+.4f/%+.4f%s", f.label.c_str(),
                      f.side == FitBand::Side::Hole    ? "hole"
                      : f.side == FitBand::Side::Shaft ? "shaft"
                                                       : "either",
                      f.upper, f.lower, f.printedPress ? " press" : "");
        got.push_back(buf);
      }
    CHECK(got == expect.at("fit_bands").get<std::vector<std::string>>());
  }
  std::vector<double> volumes;
  for (const auto& body : doc.GetBodies())
    // A mesh body's volume is its triangles' (a Cradle's result, v211).
    volumes.push_back(body.IsMesh() ? body.mesh->Volume()
                                    : body.shape.Volume());
  std::sort(volumes.begin(), volumes.end());
  auto expected = expect.at("volumes").get<std::vector<double>>();
  std::sort(expected.begin(), expected.end());
  REQUIRE(volumes.size() == expected.size());
  for (size_t i = 0; i < volumes.size(); i++)
    CHECK_THAT(volumes[i], WithinRel(expected[i], 1e-3));
  // v117: a bent path's FORMER. The corners survive a round trip as points
  // whatever happens, but `radius` is the one field a bender is set from —
  // lost, the path refuses to build at all, and read as a spline's the same
  // tube comes back with no radius to quote. So the golden states the
  // radius, the bend angles and the exact path length the arcs give.
  if (expect.contains("bent_path")) {
    const CurveFeature* curve = nullptr;
    for (const auto& f : doc.GetFeatures())
      if (const auto* c = dynamic_cast<const CurveFeature*>(f.get()))
        if (c->kind == Curve3DKind::BentPath)
          curve = c;
    REQUIRE(curve != nullptr);
    const nlohmann::json& want = expect.at("bent_path");
    CHECK_THAT(curve->radius, WithinRel(want.at("radius").get<double>(), 1e-9));
    const std::vector<CurveFeature::Bend> bends = curve->Bends();
    REQUIRE(bends.size() == want.at("bends").get<size_t>());
    const auto angles = want.at("angles_deg").get<std::vector<double>>();
    REQUIRE(angles.size() == bends.size());
    for (size_t i = 0; i < bends.size(); i++) {
      INFO("bend " << i);
      CHECK_THAT(bends[i].angleDeg, WithinRel(angles[i], 1e-6));
      CHECK_THAT(bends[i].radius,
                 WithinRel(want.at("radius").get<double>(), 1e-9));
    }
    CHECK_THAT(curve->Length(),
               WithinRel(want.at("length_mm").get<double>(), 1e-9));
  }
  // v261: a flexible route's centreline. Its tangents are the shape: lost,
  // the curve refuses to build (two per piece), and read as a spline's the
  // same points come back as another curve. The golden states its length.
  if (expect.contains("hermite")) {
    const CurveFeature* curve = nullptr;
    for (const auto& f : doc.GetFeatures())
      if (const auto* c = dynamic_cast<const CurveFeature*>(f.get()))
        if (c->kind == Curve3DKind::Hermite)
          curve = c;
    REQUIRE(curve != nullptr);
    const nlohmann::json& want = expect.at("hermite");
    CHECK(curve->tangents.size() == want.at("tangents").get<size_t>());
    CHECK_THAT(curve->Length(),
               WithinRel(want.at("length_mm").get<double>(), 1e-9));
  }
  // v118: the stock a part is BENT from. The derived fields are the point:
  // a minimum straight and a tail length are 2 x OD and 1.5 x OD, so a golden
  // that states them in millimetres catches a literal creeping back in, and
  // stating the die set catches a former list quietly dropped on the way
  // through the envelope.
  if (expect.contains("tube")) {
    REQUIRE(doc.Tube().has_value());
    const tube::TubeRules& r = *doc.Tube();
    const nlohmann::json& want = expect.at("tube");
    CHECK(r.material == want.at("material").get<std::string>());
    CHECK(r.formerRadii ==
          want.at("former_radii_mm").get<std::vector<double>>());
    // The straight a clamp needs and the tail a bender grips are multiples
    // of the MEMBER's diameter, so the golden states them against one — and
    // that is the point: a tube part carries no size of its own.
    const double od = want.at("member_od_mm").get<double>();
    CHECK_THAT(r.EffectiveMinStraight(od),
               WithinRel(want.at("min_straight_mm").get<double>(), 1e-9));
    CHECK_THAT(r.EffectiveTailLength(od),
               WithinRel(want.at("tail_length_mm").get<double>(), 1e-9));
    CHECK_THAT(r.EffectiveMaxThinning(),
               WithinRel(want.at("max_thinning").get<double>(), 1e-9));
  }
  // v164: a face's own appearance. Cosmetic, so the volumes say nothing
  // about it; dropped on the way through the envelope, the faces reload
  // unpainted and look like any other part. Each [element, colour] must be
  // on the feature AND resolve to a face of its body, painted that colour.
  if (expect.contains("face_appearance")) {
    for (const auto& want : expect.at("face_appearance")) {
      const std::string element = want.at(0).get<std::string>();
      const glm::vec3 color(want.at(1).at(0).get<float>(),
                            want.at(1).at(1).get<float>(),
                            want.at(1).at(2).get<float>());
      INFO("face appearance " << element);
      bool painted = false;
      for (const Body& body : doc.GetBodies())
        for (const auto& [index, fa] : body.faceAppearances)
          if (fa.element == element) {
            REQUIRE(fa.look.color.has_value());
            CHECK(glm::length(*fa.look.color - color) < 1e-5f);
            painted = true;
          }
      CHECK(painted);
    }
    for (const auto& f : doc.GetFeatures())
      CHECK(f->UnresolvedFaceLooks().empty());
  }
  // vNEXT: brushing and a clear coat, on a body and on a face. Cosmetic too:
  // each [body, appearance] must come back as it was written.
  if (expect.contains("appearance_finish")) {
    for (const auto& want : expect.at("appearance_finish")) {
      const std::string name = want.at(0).get<std::string>();
      INFO("finish of " << name);
      bool found = false;
      for (const auto& f : doc.GetFeatures())
        if (f->GetName() == name) {
          found = true;
          const nlohmann::json out = DocumentIO::FeatureToJson(*f);
          const nlohmann::json& got =
              out.contains(want.at(1).get<std::string>())
                  ? out.at(want.at(1).get<std::string>())
                  : out;
          for (const auto& [key, value] : want.at(2).items()) {
            const nlohmann::json& field = got.is_array() ? got.at(0) : got;
            REQUIRE(field.contains(key));
            if (value.is_number())
              CHECK_THAT(field.at(key).get<double>(),
                         WithinRel(value.get<double>(), 1e-6));
            else
              CHECK(field.at(key) == value);
          }
        }
      CHECK(found);
    }
  }
  // v166: an underlay that shows outside sketch edit. Cosmetic, so the
  // volumes say nothing about it; dropped on the way through the envelope,
  // the plan reloads drawing only in sketch edit and nothing says so. Each
  // [sketch name, image id, show_always] must hold, the false ones included,
  // so a flag that defaults ON cannot pass either.
  if (expect.contains("underlay_show_always")) {
    for (const auto& want : expect.at("underlay_show_always")) {
      const std::string sketchName = want.at(0).get<std::string>();
      const uint32_t imageId = want.at(1).get<uint32_t>();
      INFO("underlay " << sketchName << "/" << imageId);
      const SketchFeature* sk = nullptr;
      for (const auto& f : doc.GetFeatures())
        if (const auto* s = dynamic_cast<const SketchFeature*>(f.get());
            s && s->GetName() == sketchName)
          sk = s;
      REQUIRE(sk != nullptr);
      const size_t i = sk->IndexOfImage(imageId);
      REQUIRE(i < sk->images.size());
      CHECK(sk->images[i].showAlways == want.at(2).get<bool>());
    }
  }
  // v170: torque and remote loads. Neither changes a volume, and a torque's
  // axis or a remote load's point dropped on load would solve as a different
  // load; each [type, magnitude, axis_dir or null, point or null,
  // fix_rotation?] of the first study must hold.
  if (expect.contains("study_loads")) {
    REQUIRE_FALSE(studies.empty());
    const auto& loads = studies.front().loads;
    const auto& want = expect.at("study_loads");
    REQUIRE(loads.size() == want.size());
    for (size_t i = 0; i < loads.size(); ++i) {
      INFO("load " << i);
      const fem::Load& l = loads[i];
      CHECK(std::string(fem::LoadTypeToString(l.type)) ==
            want[i].at(0).get<std::string>());
      CHECK_THAT(l.magnitude, WithinRel(want[i].at(1).get<double>(), 1e-9));
      CHECK(l.HasAxis() == !want[i].at(2).is_null());
      if (l.HasAxis())
        for (int k = 0; k < 3; ++k)
          CHECK(l.axisDirection[k] == want[i].at(2).at(k).get<double>());
      CHECK(l.hasPoint == !want[i].at(3).is_null());
      if (l.hasPoint)
        for (int k = 0; k < 3; ++k)
          CHECK(l.point[k] == want[i].at(3).at(k).get<double>());
      // v196: a fifth entry, when there is one, is a pin's fix_rotation.
      if (want[i].size() > 4)
        CHECK(l.fixRotation == want[i].at(4).get<bool>());
    }
  }
  // v221: a roller, held or cylindrical support's directions, a held
  // one's displacements and frame. None changes a volume, and a direction
  // dropped on load solves a different support; each [type, hold,
  // [dx, dy, dz] mm, frame] of the first study's frame supports must hold.
  if (expect.contains("study_supports")) {
    REQUIRE_FALSE(studies.empty());
    std::vector<const fem::Load*> supports;
    const fem::Study& first = studies.front();
    for (const fem::Load& l : first.loads)
      if (fem::IsFrameSupport(l.type))
        supports.push_back(&l);
    const auto& want = expect.at("study_supports");
    REQUIRE(supports.size() == want.size());
    for (size_t i = 0; i < supports.size(); ++i) {
      INFO("support " << i);
      const fem::Load& l = *supports[i];
      CHECK(std::string(fem::LoadTypeToString(l.type)) ==
            want[i].at(0).get<std::string>());
      for (int k = 0; k < 3; ++k) {
        CHECK(l.hold[k] == want[i].at(1).at(k).get<bool>());
        CHECK(l.prescribedMm[k].value == want[i].at(2).at(k).get<double>());
      }
      CHECK(l.frame == want[i].at(3).get<uint64_t>());
    }
  }
  // v204: which program solves each study
  // (docs/simulation/README.md#calculix). A solver dropped on load would
  // solve a CalculiX study in-house and say nothing; each [study name,
  // solver] must hold, auto included.
  if (expect.contains("study_solvers")) {
    for (const auto& want : expect.at("study_solvers")) {
      const std::string name = want.at(0).get<std::string>();
      INFO("study " << name);
      const fem::Study* st = nullptr;
      for (const fem::Study& s : studies)
        if (s.name == name)
          st = &s;
      REQUIRE(st != nullptr);
      CHECK(std::string(fem::SolverToString(st->solver)) ==
            want.at(1).get<std::string>());
    }
  }
  // v206: a static study's `converge`. It changes no volume, and a mode
  // dropped on load would quietly run the check the file turned off (or
  // skip one it asked for); each [study name, converge] must hold, the
  // default included.
  if (expect.contains("study_converge")) {
    for (const auto& want : expect.at("study_converge")) {
      const std::string name = want.at(0).get<std::string>();
      INFO("study " << name);
      const fem::Study* found = nullptr;
      for (const fem::Study& st : studies)
        if (st.name == name)
          found = &st;
      REQUIRE(found != nullptr);
      CHECK(std::string(fem::ConvergeModeToString(found->converge)) ==
            want.at(1).get<std::string>());
    }
  }
  // v207: a buckling study, its number of factors and its base state's
  // converge. A study read back as static would answer a factor of safety
  // where a buckling factor was asked for; each [study name, analysis,
  // num_modes, converge] must hold, the default number of factors included.
  // v212: a thermal study and a static study's thermal_load. A thermal
  // study read back as static would answer a stress where a temperature was
  // asked for; each [study name, analysis, load count, thermal_load kind]
  // must hold, and every thermal load keep its quantities.
  if (expect.contains("study_thermal")) {
    for (const auto& want : expect.at("study_thermal")) {
      const std::string name = want.at(0).get<std::string>();
      INFO("study " << name);
      const fem::Study* found = nullptr;
      for (const fem::Study& st : studies)
        if (st.name == name)
          found = &st;
      REQUIRE(found != nullptr);
      CHECK(std::string(fem::AnalysisTypeToString(found->type)) ==
            want.at(1).get<std::string>());
      CHECK(found->loads.size() == want.at(2).get<size_t>());
      const fem::ThermalLoad& tl = found->thermalLoad;
      const std::string kind =
          tl.kind == fem::ThermalLoad::Kind::FromStudy ? "from_study"
          : tl.kind == fem::ThermalLoad::Kind::Uniform ? "uniform"
                                                       : "none";
      CHECK(kind == want.at(3).get<std::string>());
      for (const fem::Load& l : found->loads)
        if (fem::IsThermalLoad(l.type))
          CHECK(fem::ThermalLoadRefusal(l).empty());
    }
  }
  if (expect.contains("study_buckling")) {
    for (const auto& want : expect.at("study_buckling")) {
      const std::string name = want.at(0).get<std::string>();
      INFO("study " << name);
      const fem::Study* found = nullptr;
      for (const fem::Study& st : studies)
        if (st.name == name)
          found = &st;
      REQUIRE(found != nullptr);
      CHECK(std::string(fem::AnalysisTypeToString(found->type)) ==
            want.at(1).get<std::string>());
      CHECK(found->numModes == want.at(2).get<int>());
      CHECK(std::string(fem::ConvergeModeToString(found->converge)) ==
            want.at(3).get<std::string>());
    }
  }
  // v208: a static study's nonlinear options. A study read back linear
  // would answer a small-deflection stress where a large one was asked
  // for; each [study name, large_deformation, increments, snap_through,
  // imperfection_mm | null, deflection_limit_mm | null, the solver it runs
  // on] must hold -- auto with a nonlinear option is CalculiX.
  if (expect.contains("study_nonlinear")) {
    for (const auto& want : expect.at("study_nonlinear")) {
      const std::string name = want.at(0).get<std::string>();
      INFO("study " << name);
      const fem::Study* found = nullptr;
      for (const fem::Study& st : studies)
        if (st.name == name)
          found = &st;
      REQUIRE(found != nullptr);
      const fem::Nonlinear& nl = found->nonlinear;
      CHECK(nl.largeDeformation == want.at(1).get<bool>());
      CHECK(nl.increments == want.at(2).get<int>());
      CHECK(nl.snapThrough == want.at(3).get<bool>());
      CHECK(nl.hasImperfection == !want.at(4).is_null());
      if (!want.at(4).is_null())
        CHECK(nl.imperfectionMm == want.at(4).get<double>());
      CHECK(nl.hasDeflectionLimit == !want.at(5).is_null());
      if (!want.at(5).is_null())
        CHECK(nl.deflectionLimitMm == want.at(5).get<double>());
      const fem::Solver runs = fem::EffectiveSolver(*found);
      CHECK((runs == fem::Solver::Calculix ? "calculix" : "in_house") ==
            want.at(6).get<std::string>());
    }
  }
  // v210: a plastic study (docs/simulation/README.md#plasticity). Read
  // back without it, the study is an elastic one that solves; each [study
  // name, plasticity, large_deformation, solver it runs on].
  if (expect.contains("study_plasticity")) {
    for (const auto& want : expect.at("study_plasticity")) {
      const std::string name = want.at(0).get<std::string>();
      INFO("study " << name);
      const fem::Study* found = nullptr;
      for (const fem::Study& st : studies)
        if (st.name == name)
          found = &st;
      REQUIRE(found != nullptr);
      CHECK(found->nonlinear.plasticity == want.at(1).get<bool>());
      CHECK(found->nonlinear.largeDeformation == want.at(2).get<bool>());
      const fem::Solver runs = fem::EffectiveSolver(*found);
      CHECK((runs == fem::Solver::Calculix ? "calculix" : "in_house") ==
            want.at(3).get<std::string>());
    }
  }
  // v209: a study's contact supports (docs/simulation/README.md#contact).
  // A contact read back as another support, or its friction dropped, is a
  // different study that solves; each [study name, [[load type, friction]]
  // of its supports, its nonlinear increments, the solver it runs on] must
  // hold -- auto with a contact is CalculiX.
  if (expect.contains("study_contacts")) {
    for (const auto& want : expect.at("study_contacts")) {
      const std::string name = want.at(0).get<std::string>();
      INFO("study " << name);
      const fem::Study* found = nullptr;
      for (const fem::Study& st : studies)
        if (st.name == name)
          found = &st;
      REQUIRE(found != nullptr);
      std::vector<std::pair<std::string, double>> supports;
      for (const fem::Load& l : found->loads)
        if (fem::IsSupport(l.type))
          supports.push_back({fem::LoadTypeToString(l.type), l.friction});
      const auto& ws = want.at(1);
      REQUIRE(supports.size() == ws.size());
      for (size_t i = 0; i < ws.size(); ++i) {
        CHECK(supports[i].first == ws.at(i).at(0).get<std::string>());
        CHECK(supports[i].second == ws.at(i).at(1).get<double>());
      }
      CHECK(found->nonlinear.increments == want.at(2).get<int>());
      const fem::Solver runs = fem::EffectiveSolver(*found);
      CHECK((runs == fem::Solver::Calculix ? "calculix" : "in_house") ==
            want.at(3).get<std::string>());
    }
  }
  // v168: an extrude's twist. A twisted rectangle has the prism's volume, so
  // the volumes above cannot see a twist dropped on load; each [extrude
  // name, twist_deg, twist_expr, herringbone] must hold.
  if (expect.contains("extrude_twists")) {
    for (const auto& want : expect.at("extrude_twists")) {
      const std::string name = want.at(0).get<std::string>();
      INFO("extrude " << name);
      const ExtrudeFeature* ext = nullptr;
      for (const auto& f : doc.GetFeatures())
        if (const auto* e = dynamic_cast<const ExtrudeFeature*>(f.get());
            e && e->GetName() == name)
          ext = e;
      REQUIRE(ext != nullptr);
      CHECK_THAT(ext->twistDeg, WithinRel(want.at(1).get<double>(), 1e-9));
      CHECK(ext->twistDeg.expr == want.at(2).get<std::string>());
      CHECK(ext->herringbone == want.at(3).get<bool>());
    }
  }
  // v183: an extrude's taper, a hole's printed roof and a load's region.
  // The volumes see the first two; each [name, value] must still hold, and
  // each [load index, region json] of the first study.
  if (expect.contains("extrude_tapers")) {
    for (const auto& want : expect.at("extrude_tapers")) {
      const ExtrudeFeature* ext = nullptr;
      for (const auto& f : doc.GetFeatures())
        if (const auto* e = dynamic_cast<const ExtrudeFeature*>(f.get());
            e && e->GetName() == want.at(0).get<std::string>())
          ext = e;
      REQUIRE(ext != nullptr);
      CHECK_THAT(ext->taperDeg, WithinRel(want.at(1).get<double>(), 1e-9));
    }
  }
  if (expect.contains("hole_printed")) {
    for (const auto& want : expect.at("hole_printed")) {
      const HoleFeature* hole = nullptr;
      for (const auto& f : doc.GetFeatures())
        if (const auto* h = dynamic_cast<const HoleFeature*>(f.get());
            h && h->GetName() == want.at(0).get<std::string>())
          hole = h;
      REQUIRE(hole != nullptr);
      CHECK(std::string(HolePrintedName(hole->printed)) ==
            want.at(1).get<std::string>());
    }
  }
  if (expect.contains("load_regions")) {
    REQUIRE_FALSE(studies.empty());
    const nlohmann::json saved = DocumentIO::StudyToJson(studies.front());
    for (const auto& want : expect.at("load_regions")) {
      const size_t i = want.at(0).get<size_t>();
      REQUIRE(i < saved.at("loads").size());
      CHECK(saved.at("loads")[i].at("region") == want.at(1));
    }
  }
  // v173: a custom thread's flank angle. The volume above sees the groove,
  // but a flank dropped on load would read back as ISO's 30 and cut a deeper
  // groove than the golden's; each [thread name, flank_angle_deg] holds.
  if (expect.contains("thread_flanks")) {
    for (const auto& want : expect.at("thread_flanks")) {
      const std::string name = want.at(0).get<std::string>();
      INFO("thread " << name);
      const ThreadFeature* th = nullptr;
      for (const auto& f : doc.GetFeatures())
        if (const auto* t = dynamic_cast<const ThreadFeature*>(f.get());
            t && t->GetName() == name)
          th = t;
      REQUIRE(th != nullptr);
      CHECK(th->flankDeg == want.at(1).get<double>());
      CHECK(th->GetError().empty());
    }
  }
  // v143: how the part is printed. Drives no geometry, so the volumes above
  // say nothing about it; a pair dropped on the way through the envelope
  // would read back as an unprinted part and every fit report would stop
  // naming the allowance.
  if (expect.contains("print")) {
    REQUIRE(doc.PrintProcess().has_value());
    CHECK(doc.PrintProcess()->process ==
          expect.at("print").at("process").get<std::string>());
    CHECK(doc.PrintProcess()->material ==
          expect.at("print").at("material").get<std::string>());
    // v169: a print profile's embedded copy. Lost, the part would read the
    // built-in table under the profile's name, and every allowance would be
    // the default again (docs/tolerances/README.md#print-profiles).
    const nlohmann::json& pe = expect.at("print");
    if (pe.contains("profile")) {
      REQUIRE(doc.PrintProcess()->profile.has_value());
      const printfit::Profile& pr = *doc.PrintProcess()->profile;
      CHECK(pr.name == pe.at("profile").get<std::string>());
      CHECK(pr.table.rows.size() == pe.at("rows").get<size_t>());
      CHECK_THAT(pr.stlDeflectionMm,
                 WithinRel(pe.at("stl_deflection_mm").get<double>(), 1e-12));
      const auto gap = printfit::ForBasic(
          *doc.PrintProcess(), printfit::Printed::Gap, 10.0, nullptr);
      REQUIRE(gap);
      CHECK_THAT(gap->allowanceMm,
                 WithinRel(pe.at("gap_allowance_mm").get<double>(), 1e-12));
      CHECK_THAT(gap->row->toMm,
                 WithinRel(pe.at("gap_to_mm").get<double>(), 1e-12));
      // v175: the layer height and the Z gap. Dropped, a print-in-place
      // generator would stack its parts by a rule instead of the
      // measurement.
      CHECK(pr.layerHeightMm == pe.value("layer_height_mm", 0.0));
      CHECK(pr.zGapMm == pe.value("z_gap_mm", 0.0));
      // v178: a press row (docs/tolerances/README.md#press-allowance).
      // Dropped, a cap would be modelled at the built-in default instead of
      // what the coupon's press row measured.
      if (pe.contains("press_allowance_mm")) {
        const auto press = printfit::ForBasic(
            *doc.PrintProcess(), printfit::Printed::Press, 3.0, nullptr);
        REQUIRE(press);
        CHECK_FALSE(press->builtinFallback);
        CHECK_THAT(press->allowanceMm,
                   WithinRel(pe.at("press_allowance_mm").get<double>(), 1e-12));
      }
      // v179: the printer's build volume. Dropped, check_print's bed_fit
      // would skip, and a plate too big for the printer would pass.
      if (pe.contains("bed_mm")) {
        REQUIRE(pr.bedMm.has_value());
        for (int k = 0; k < 3; k++)
          CHECK((*pr.bedMm)[k] == pe.at("bed_mm")[k].get<double>());
      } else {
        CHECK_FALSE(pr.bedMm.has_value());
      }
      // v181: the bed's keep-out zones and the wall line width. Dropped,
      // bed_fit would pass a piece in the printer's wiper corner, and the
      // printed mass would have no wall to weigh.
      if (pe.contains("bed_exclude_mm")) {
        REQUIRE(pr.bedExcludeMm.size() == pe.at("bed_exclude_mm").size());
        for (size_t z = 0; z < pr.bedExcludeMm.size(); z++)
          for (int k = 0; k < 4; k++)
            CHECK(pr.bedExcludeMm[z][k] ==
                  pe.at("bed_exclude_mm")[z][k].get<double>());
      }
      CHECK(pr.lineWidthMm == pe.value("line_width_mm", 0.0));
      // v185: the slender limit and its source. Dropped, check_print would
      // judge a piece by the unmeasured default the profile replaced.
      CHECK(pr.slenderRatio == pe.value("slender_ratio", 0.0));
      CHECK(pr.slenderSource ==
            pe.value("slender_ratio_source", std::string()));
      // v237: the strain a flexing member survived, each way, and their
      // source. Dropped, a snap hook would be sized by a datasheet the
      // user's own print had replaced.
      CHECK(pr.snapStrainInLayerPct ==
            pe.value("snap_strain_in_layer_pct", 0.0));
      CHECK(pr.snapStrainAcrossLayersPct ==
            pe.value("snap_strain_across_layers_pct", 0.0));
      CHECK(pr.snapStrainSource ==
            pe.value("snap_strain_source", std::string()));
    } else {
      CHECK_FALSE(doc.PrintProcess()->profile.has_value());
    }
  }
  // v181: the slicer settings (core/PrintSettings.h), the part's and a
  // body's override. Dropped, the pendulum prints at the slicer's 15 % and
  // swings at another period.
  if (expect.contains("print_settings")) {
    const nlohmann::json& se = expect.at("print_settings");
    const printset::PartSettings& ps = doc.PrintSettings();
    CHECK(DocumentIO::PrintSettingsToJson(ps.part) == se.at("part"));
    CHECK(ps.bodies.size() == se.at("bodies").size());
    for (const auto& [id, want] : se.at("bodies").items()) {
      const auto it = ps.bodies.find(std::stoull(id));
      REQUIRE(it != ps.bodies.end());
      CHECK(DocumentIO::PrintSettingsToJson(it->second) == want);
    }
  }
  // v177: driven (reference) dimensions, [constraint index, measure] in the
  // first sketch. Reloaded driving, a reference dimension becomes an input
  // the sketch now has to meet -- one more equation, and a conflict the
  // file never had; so the flag is checked, and the value against what the
  // geometry measures, since that is what a driven one is.
  if (expect.contains("driven_dimensions")) {
    const SketchFeature* sk = nullptr;
    for (const auto& f : doc.GetFeatures())
      if ((sk = dynamic_cast<const SketchFeature*>(f.get())) != nullptr)
        break;
    REQUIRE(sk != nullptr);
    size_t drivenCount = 0;
    for (const sketch::Constraint& c : sk->constraints)
      drivenCount += c.driven ? 1 : 0;
    CHECK(drivenCount == expect.at("driven_dimensions").size());
    for (const auto& want : expect.at("driven_dimensions")) {
      const auto k = want.at(0).get<size_t>();
      REQUIRE(k < sk->constraints.size());
      CHECK(sk->constraints[k].driven);
      const auto measured = sketch::MeasureDimension(*sk, k);
      REQUIRE(measured.has_value());
      CHECK_THAT(*measured, WithinRel(want.at(1).get<double>(), 1e-9));
    }
  }
  // v97: whether an Import keeps the file's own coordinates. A flag that
  // round-trips as `false` is an import that silently moves — the whole
  // reason the flag exists — so the golden states it and the round-trip has
  // to preserve it.
  if (expect.contains("import_keep_origin")) {
    const auto* imp = [&]() -> const ImportFeature* {
      for (const auto& f : doc.GetFeatures())
        if (const auto* i = dynamic_cast<const ImportFeature*>(f.get()))
          return i;
      return nullptr;
    }();
    REQUIRE(imp != nullptr);
    CHECK(imp->keepOrigin == expect.at("import_keep_origin").get<bool>());
  }
  // v103: the unit an STL/BREP import was drawn in. Lost on a round trip,
  // the part reloads 25.4x (or 1000x) off and looks fine.
  if (expect.contains("import_units")) {
    const ImportFeature* imp = nullptr;
    for (const auto& f : doc.GetFeatures())
      if (const auto* i = dynamic_cast<const ImportFeature*>(f.get()))
        imp = i;
    REQUIRE(imp != nullptr);
    CHECK(std::string(units::ToString(imp->lengthUnit)) ==
          expect.at("import_units").get<std::string>());
  }
  // v190: which axis of an imported file is up, and the turn after it. An
  // Import saved before v190 reloads as `none` (golden v97, v103): the
  // default is now `auto`, and reading an old SolidWorks part as auto would
  // stand it up on reload.
  if (expect.contains("import_up_axis") || expect.contains("import_turn_deg")) {
    const ImportFeature* imp = nullptr;
    for (const auto& f : doc.GetFeatures())
      if (const auto* i = dynamic_cast<const ImportFeature*>(f.get()))
        imp = i;
    REQUIRE(imp != nullptr);
    if (expect.contains("import_up_axis"))
      CHECK(std::string(interchange::ToString(imp->upAxis)) ==
            expect.at("import_up_axis").get<std::string>());
    CHECK(imp->turnDeg == expect.value("import_turn_deg", 0.0));
  }
  // v200: what an imported mesh becomes. An Import saved before it reads as
  // facets (golden v103), which is how its faces were named; lost on a
  // round trip, a recognised part would reload as thousands of triangles
  // and every reference to its faces would land on another.
  if (expect.contains("import_representation") ||
      expect.contains("import_min_sides")) {
    const ImportFeature* imp = nullptr;
    for (const auto& f : doc.GetFeatures())
      if (const auto* i = dynamic_cast<const ImportFeature*>(f.get()))
        imp = i;
    REQUIRE(imp != nullptr);
    if (expect.contains("import_representation"))
      CHECK(std::string(mesh::ToString(imp->representation)) ==
            expect.at("import_representation").get<std::string>());
    CHECK(imp->minSides ==
          expect.value("import_min_sides", mesh::kDefaultMinSides));
  }
  // v213: where an Import is put. Lost on a round trip, an aligned scan
  // reloads tilted, off its floor and at the photogrammetry's scale.
  if (expect.contains("import_translate_mm") ||
      expect.contains("import_rotate_deg") || expect.contains("import_scale")) {
    const ImportFeature* imp = nullptr;
    for (const auto& f : doc.GetFeatures())
      if (const auto* i = dynamic_cast<const ImportFeature*>(f.get()))
        imp = i;
    REQUIRE(imp != nullptr);
    const auto vec = [&](const char* key) {
      const auto v = expect.value(key, std::vector<double>{0.0, 0.0, 0.0});
      return glm::dvec3(v.at(0), v.at(1), v.at(2));
    };
    CHECK(imp->placement.translateMm == vec("import_translate_mm"));
    CHECK(imp->placement.rotateDeg == vec("import_rotate_deg"));
    CHECK(imp->placement.scale == expect.value("import_scale", 1.0));
  }
  // v267: an Import's stored copy of its file, and split_shells. Lost on
  // a round trip, a part whose file is gone opens with no bodies.
  if (expect.contains("import_stored")) {
    const ImportFeature* imp = nullptr;
    for (const auto& f : doc.GetFeatures())
      if (const auto* i = dynamic_cast<const ImportFeature*>(f.get()))
        imp = i;
    REQUIRE(imp != nullptr);
    CHECK(imp->stored == expect.at("import_stored").get<std::string>());
    CHECK(imp->splitShells == expect.value("import_split_shells", false));
    REQUIRE(doc.GetAsset(imp->stored) != nullptr);
  }
  // v195: a projection's fingerprint. Lost on a round trip, a reopened part
  // takes the print from whatever the file then holds under the name.
  if (expect.contains("projection_fingerprint_area_mm2")) {
    const SketchFeature* sk = nullptr;
    for (const auto& f : doc.GetFeatures())
      if (const auto* s = dynamic_cast<const SketchFeature*>(f.get()))
        if (!s->external.empty())
          sk = s;
    REQUIRE(sk != nullptr);
    REQUIRE(sk->external.front().print.has_value());
    const sketch::ElementPrint& p = *sk->external.front().print;
    CHECK(p.element == sk->external.front().ref.name);
    CHECK(p.size == expect.at("projection_fingerprint_area_mm2").get<double>());
    CHECK(p.centroid == glm::dvec3(20, 15, 20));
  }
}

} // namespace

// The corpus reaches the CURRENT version — not "every bump has a golden",
// which is what the policy prose says and what the repo has never done.
//
// Measured 2026-08-25: 11 of the 35 documented bumps have no golden, almost
// all of them v2-v16, from before the practice settled. A strict per-bump
// gate would fail on arrival and be deleted, which is how a gate teaches
// people to ignore gates. The two modern gaps (v27 exploded views, v53
// drawing dim kinds) were plain misses, not bumps that could not be frozen.
//
// So gate the thing that actually protects the next bump: the newest golden
// must BE the current version. It passes today with no backfill, and fails
// the moment someone bumps kVersion without freezing an artifact at it —
// which is the drift worth catching.
//
// Both corpora count. The single-document goldens live in tests/golden/ and
// the assembly-schema ones in tests/golden/assembly/, and forgetting the
// second is not hypothetical: the audit that produced this test first
// reported v65's golden MISSING because it looked only in the first.
// The JOB corpus (v73, docs/cam/README.md#the-model). CAM setups left the part
// document, so the assertions that used to ride on a part golden ride here.
//
// A job owns no geometry, and two of the assertions -- the stock box and the
// derived origin -- are claims ABOUT geometry. So each job golden's expect
// file names the part golden whose bodies its setups cut; without that pairing
// the only honest thing left to check would be that the JSON round-trips,
// which is the half that never caught anything.
//
// The setups inside these files are the historical ones, verbatim, including
// the key shapes that predate their own repairs: v73-cam-arcs.json still has
// a pocket with no `side` key, which is the exact document the `side` load
// default (docs/cam/operations.md#the-capability-table-and-the-field-table)
// exists for.
TEST_CASE("Job golden corpus loads and round-trips", "[golden][cam]") {
  const fs::path root = fs::path(TestSourceDir()) / "tests" / "golden";
  const fs::path dir = root / "job";
  REQUIRE(fs::exists(dir));

  std::vector<fs::path> goldens;
  for (const auto& entry : fs::directory_iterator(dir)) {
    const fs::path& p = entry.path();
    if (p.extension() == ".json" && !p.stem().string().ends_with(".expect"))
      goldens.push_back(p);
  }
  std::sort(goldens.begin(), goldens.end());
  CHECK(goldens.size() >= 6); // one per CAM era that had a golden

  for (const fs::path& golden : goldens) {
    DYNAMIC_SECTION(golden.filename().string()) {
      fs::path expectPath = golden;
      expectPath.replace_extension(".expect.json");
      REQUIRE(fs::exists(expectPath));
      nlohmann::json expect;
      std::ifstream(expectPath) >> expect;

      auto job = DocumentIO::LoadJob(golden.string());
      REQUIRE(job.has_value());
      REQUIRE((*job) != nullptr);

      // The bodies these setups cut, from the paired part golden.
      std::vector<Body> bodies;
      if (expect.contains("part")) {
        const fs::path partPath = root / expect.at("part").get<std::string>();
        auto part = testio::Load(partPath.string());
        REQUIRE(part != nullptr);
        bodies = part->GetBodies();
      }

      // The op FIELDS as loaded, so the round trip below can fail when the
      // writer drops one. `stepover` was written only for three op types and
      // adaptive was not among them, so a 0.25 engagement reloaded at 0.45 --
      // in a golden that carries a 0.25, checked by a gate that only ever
      // compared op type names.
      const auto fields = [](const cam::JobDocument& j) {
        std::vector<double> v;
        for (const cam::Setup& setup : j.GetSetups())
          for (const cam::Operation& op : setup.operations) {
            v.insert(v.end(),
                     {op.topZ, op.bottomZ, op.stepdown, op.stockToLeave,
                      op.stepover, op.edgeSize, op.peck, op.drilledBores,
                      op.finishStock, static_cast<double>(op.finishTool),
                      static_cast<double>(op.tabCount), op.tabWidth,
                      op.tabHeight, static_cast<double>(op.climb),
                      static_cast<double>(op.useOutline),
                      static_cast<double>(op.leadArcs)});
          }
        return v;
      };
      const std::vector<double> before = fields(**job);

      auto check = [&](const cam::JobDocument& j) {
        AssertCamSides(j.GetSetups(), expect);
        AssertCamTopFace(j.GetSetups(), expect);
        AssertCamShapes(j.GetSetups(), expect);
        AssertCamFrames(j.GetSetups(), expect);
        AssertCamStock(j.GetSetups(), bodies, expect);
        AssertCamReach(j.GetSetups(), expect);
        AssertJobParts(j, expect);
      };
      check(**job);

      // Round-trip through the CURRENT writer: migrations must compose.
      const fs::path tmp = fs::temp_directory_path() /
                           ("golden_job_rt_" + golden.filename().string());
      REQUIRE(DocumentIO::SaveJob(**job, tmp.string()).has_value());
      auto reloaded = DocumentIO::LoadJob(tmp.string());
      REQUIRE(reloaded.has_value());
      check(**reloaded);
      const std::vector<double> after = fields(**reloaded);
      REQUIRE(after.size() == before.size());
      for (size_t i = 0; i < before.size(); i++) {
        INFO("golden " << golden.filename().string() << ", op field " << i);
        CHECK_THAT(after[i], Catch::Matchers::WithinAbs(before[i], 1e-9));
      }
      fs::remove(tmp);
    }
  }
}

TEST_CASE("The golden corpus reaches the current kVersion", "[golden]") {
  const fs::path root = fs::path(TestSourceDir()) / "tests" / "golden";
  int newest = 0;
  std::string newestFile;
  // Four corpora, not three. The comment above warns that forgetting one is
  // how an audit reported a present golden as missing — and tests/golden/
  // drawing/ was missing from this very list, so a drawing-only bump could
  // freeze an artifact the gate would never look at (found adding v89).
  for (const fs::path& dir : {root, root / "assembly", root / "job",
                              root / "drawing", root / "simulation"}) {
    if (!fs::exists(dir))
      continue;
    for (const auto& entry : fs::directory_iterator(dir)) {
      const fs::path& p = entry.path();
      if (p.extension() != ".json" || p.stem().string().ends_with(".expect"))
        continue;
      std::ifstream in(p);
      if (!in)
        continue;
      nlohmann::json j;
      try {
        in >> j;
      } catch (...) {
        continue;
      }
      const int v = j.value("version", 0);
      if (v > newest) {
        newest = v;
        newestFile = p.filename().string();
      }
    }
  }
  INFO("newest golden is v" << newest << " (" << newestFile
                            << "), kVersion is v"
                            << DocumentIO::DocumentFormatVersion()
                            << ". A kVersion bump ships a golden AT that "
                               "version — tests/golden/ for a document, "
                               "tests/golden/assembly/ for assembly schema, "
                               "tests/golden/job/ for a CAM job, "
                               "tests/golden/simulation/ for a "
                               "simulation.");
  CHECK(newest == DocumentIO::DocumentFormatVersion());
}

TEST_CASE("The version history covers every kVersion", "[golden]") {
  // docs/versioning/format.md's migration policy says a bump ships a loader
  // migration, a golden and a round-trip test. The migration and round-trip
  // are enforced by the corpus test below, and the golden AT the current
  // version by the test above (added 2026-08-25 — this comment used to claim
  // all three were covered here, and the golden's existence was not). The
  // version-history table was the other unchecked item, and it quietly
  // stopped at v60 while the code reached v65: five bumps of rot, each of
  // which had shipped its golden correctly. A policy nobody checks is a
  // wish.
  const fs::path doc =
      fs::path(TestSourceDir()) / "docs" / "versioning" / "format.md";
  REQUIRE(fs::exists(doc));
  std::ifstream in(doc);
  REQUIRE(in);
  std::string line;
  int highest = 0;
  // A branch's bumps are rows of the Pending changes table, whose first cell
  // is a placeholder the merge replaces with the number
  // (docs/versioning/format.md#a-bump-takes-its-number-when-it-lands).
  int pending = 0;
  while (std::getline(in, line)) {
    // Table rows read "| <n> | <what changed> |".
    if (line.size() < 3 || line[0] != '|')
      continue;
    const size_t bar = line.find('|', 1);
    if (bar == std::string::npos)
      continue;
    const std::string cell = line.substr(1, bar - 1);
    if (cell.find("NEXT") != std::string::npos) {
      pending++;
      continue;
    }
    try {
      const int v = std::stoi(cell);
      highest = std::max(highest, v);
    } catch (...) {
      continue; // the header row and anything else
    }
  }
  INFO("format.md's version history reaches v"
       << highest << " with " << pending << " pending, kVersion is v"
       << DocumentIO::DocumentFormatVersion());
  CHECK(highest + pending == DocumentIO::DocumentFormatVersion());
}

namespace {
// An old part's studies moved into a simulation (fem::SimulationsFromPart),
// saved and read back: where the current writer keeps them.
std::vector<fem::Study> StudiesThroughSimulation(const Document& doc,
                                                 const std::string& name) {
  const fem::OldStudies* old = doc.OldStudiesRead();
  if (old == nullptr)
    return {};
  auto moved = fem::SimulationsFromPart(*old, 1, name);
  REQUIRE(moved.size() == 1);
  const fs::path tmp =
      fs::temp_directory_path() / ("golden_sim_" + name + ".json");
  REQUIRE(DocumentIO::SaveSimulation(moved[0].sim, tmp.string()));
  auto back = DocumentIO::LoadSimulation(tmp.string());
  fs::remove(tmp);
  REQUIRE(back.has_value());
  return (*back)->GetStudies();
}
} // namespace

TEST_CASE("Golden corpus loads, regenerates, and round-trips",
          "[golden][slow]") {
  const fs::path dir = fs::path(TestSourceDir()) / "tests" / "golden";
  REQUIRE(fs::exists(dir));

  std::vector<fs::path> goldens;
  for (const auto& entry : fs::directory_iterator(dir)) {
    const fs::path& p = entry.path();
    if (p.extension() == ".json" && !p.stem().string().ends_with(".expect"))
      goldens.push_back(p);
  }
  std::sort(goldens.begin(), goldens.end());
  CHECK(goldens.size() >= 8); // one per documented era — see format.md

  for (const fs::path& golden : goldens) {
    DYNAMIC_SECTION(golden.filename().string()) {
      fs::path expectPath = golden;
      expectPath.replace_extension(".expect.json");
      REQUIRE(fs::exists(expectPath));
      nlohmann::json expect;
      std::ifstream(expectPath) >> expect;

      // Load + regenerate (AddFeature regenerates during Load)
      std::string error;
      auto doc = testio::Load(golden.string());
      REQUIRE((doc != nullptr && error.empty()));
      AssertMatchesExpect(*doc, expect);
      AssertUnits(*doc, expect);

      // Round-trip through the CURRENT writer: migrations must compose. A
      // study goes through its simulation's writer; the part keeps none.
      const std::vector<fem::Study> moved =
          StudiesThroughSimulation(*doc, golden.stem().string());
      const fs::path tmp = fs::temp_directory_path() /
                           ("golden_rt_" + golden.filename().string());
      REQUIRE(testio::Save(*doc, tmp.string()));
      auto reloaded = testio::Load(tmp.string());
      REQUIRE((reloaded != nullptr && error.empty()));
      CHECK(reloaded->OldStudiesRead() == nullptr);
      AssertMatchesExpect(*reloaded, expect, &moved);
      AssertUnits(*reloaded, expect); // survives a save/load round trip
      fs::remove(tmp);
    }
  }
}

TEST_CASE("Golden corpus round-trips through the directory format (F3)",
          "[golden][dirformat]") {
  const fs::path dir = fs::path(TestSourceDir()) / "tests" / "golden";
  std::vector<fs::path> goldens;
  for (const auto& entry : fs::directory_iterator(dir)) {
    const fs::path& p = entry.path();
    if (p.extension() == ".json" && !p.stem().string().ends_with(".expect"))
      goldens.push_back(p);
  }
  std::sort(goldens.begin(), goldens.end());

  for (const fs::path& golden : goldens) {
    DYNAMIC_SECTION(golden.filename().string()) {
      fs::path expectPath = golden;
      expectPath.replace_extension(".expect.json");
      nlohmann::json expect;
      std::ifstream(expectPath) >> expect;

      std::string error;
      auto doc = testio::Load(golden.string());
      REQUIRE(doc != nullptr);

      const fs::path proj = fs::temp_directory_path() /
                            ("golden_dir_" + golden.stem().string() + ".lob");
      fs::remove_all(proj);
      const std::vector<fem::Study> moved =
          StudiesThroughSimulation(*doc, golden.stem().string());
      REQUIRE(testio::Save(*doc, proj.string()));
      CHECK(fs::exists(proj / "index.json"));
      auto reloaded = testio::Load(proj.string());
      REQUIRE((reloaded != nullptr && error.empty()));
      CHECK(reloaded->OldStudiesRead() == nullptr);
      AssertMatchesExpect(*reloaded, expect, &moved);
      AssertUnits(*reloaded, expect); // survives a save/load round trip
      fs::remove_all(proj);
    }
  }
}

TEST_CASE("Directory format: editing one feature touches one file",
          "[dirformat]") {
  Document doc;
  doc.AddFeature(std::make_unique<BoxFeature>("A", glm::vec3(0), 1, 1, 1));
  doc.AddFeature(
      std::make_unique<BoxFeature>("B", glm::vec3(5, 0, 0), 2, 1, 1));
  const fs::path proj = fs::temp_directory_path() / "onefile.lob";
  fs::remove_all(proj);
  std::string error;
  REQUIRE(testio::Save(doc, proj.string()));

  // The recipe and the baked geometry are counted apart: the property F3
  // exists for is that an edit rewrites only the files it must, and the
  // geometry blob legitimately changes whenever the geometry does.
  auto mtimes = [&](bool geometry) {
    std::map<std::string, fs::file_time_type> m;
    for (const auto& e : fs::recursive_directory_iterator(proj))
      if (e.is_regular_file() &&
          (e.path().parent_path().filename() == "geometry") == geometry)
        m[e.path().string()] = fs::last_write_time(e.path());
    return m;
  };
  const auto countChanged = [](const auto& before, const auto& after) {
    int changed = 0;
    for (const auto& [path, t] : after)
      if (!before.contains(path) || before.at(path) != t)
        changed++;
    return changed;
  };

  // A save that changes nothing must touch nothing at all — including the
  // megabytes of baked geometry, which would otherwise churn git history on
  // every Ctrl+S (docs/versioning/README.md#baked-geometry).
  const auto idleRecipe = mtimes(false);
  const auto idleGeometry = mtimes(true);
  REQUIRE(testio::Save(doc, proj.string()));
  CHECK(countChanged(idleRecipe, mtimes(false)) <= 1); // the index is rewritten
  CHECK(countChanged(idleGeometry, mtimes(true)) == 0);

  const auto before = mtimes(false);
  const auto beforeGeometry = mtimes(true);
  dynamic_cast<BoxFeature*>(doc.GetFeature(1))->width = 3.0;
  doc.Regenerate();
  REQUIRE(testio::Save(doc, proj.string()));
  const auto after = mtimes(false);
  REQUIRE(before.size() == after.size());
  // The edited feature's file and the (always-rewritten) index. This is the
  // git-friendliness property that justifies F3.
  CHECK(countChanged(before, after) <= 2);
  // …and the geometry it produced is rebaked, because it really did change.
  CHECK(countChanged(beforeGeometry, mtimes(true)) >= 1);

  // Deleting a feature removes its file.
  doc.RemoveFeature(0);
  REQUIRE(testio::Save(doc, proj.string()));
  int featureFiles = 0;
  for (const auto& e : fs::directory_iterator(proj / "features"))
    featureFiles++;
  CHECK(featureFiles == 1);
  fs::remove_all(proj);
}

TEST_CASE("Opening the index.json inside a .lob opens the project",
          "[dirformat]") {
  Document doc;
  doc.AddFeature(std::make_unique<BoxFeature>("A", glm::vec3(0), 2, 2, 2));
  const fs::path proj = fs::temp_directory_path() / "viaindex.lob";
  fs::remove_all(proj);
  std::string error;
  REQUIRE(testio::Save(doc, proj.string()));
  auto loaded = testio::Load((proj / "index.json").string());
  REQUIRE(loaded != nullptr);
  CHECK(loaded->FeatureCount() == 1);
  fs::remove_all(proj);
}

namespace {

std::string ReadBytes(const fs::path& p) {
  std::ifstream in(p, std::ios::binary);
  return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

// Every golden of one kind under tests/golden/<sub>, the .expect files left
// out.
std::vector<fs::path> GoldensIn(const fs::path& dir) {
  std::vector<fs::path> out;
  for (const auto& entry : fs::directory_iterator(dir)) {
    const fs::path& p = entry.path();
    if (entry.is_regular_file() && p.extension() == ".json" &&
        !p.stem().string().ends_with(".expect"))
      out.push_back(p);
  }
  std::sort(out.begin(), out.end());
  return out;
}

// Saves `load(golden)` with `save`, loads that and saves it again: the two
// files are byte-identical. A field the reader drops, or one the writer
// spells differently from what the reader reads, moves a byte here even
// when no .expect file names it — which is the check that moving a field
// onto another type (ExprValue) lost nothing. LOBOLE_GOLDEN_DUMP_DIR, when
// set, keeps the first save of each golden there, so two builds' writers
// can be compared file by file.
template <class Load, class Save>
void CheckWriterFixpoint(const fs::path& dir, const std::string& kind,
                         Load load, Save save) {
  const char* dumpDir = std::getenv("LOBOLE_GOLDEN_DUMP_DIR");
  for (const fs::path& golden : GoldensIn(dir)) {
    DYNAMIC_SECTION(kind << "/" << golden.filename().string()) {
      auto doc = load(golden);
      REQUIRE(doc != nullptr);
      const fs::path a =
          fs::temp_directory_path() /
          ("golden_fix_a_" + kind + "_" + golden.filename().string());
      const fs::path b =
          fs::temp_directory_path() /
          ("golden_fix_b_" + kind + "_" + golden.filename().string());
      REQUIRE(save(*doc, a));
      auto again = load(a);
      REQUIRE(again != nullptr);
      REQUIRE(save(*again, b));
      const std::string first = ReadBytes(a), second = ReadBytes(b);
      CHECK(!first.empty());
      CHECK(first == second);
      if (dumpDir != nullptr) {
        fs::create_directories(fs::path(dumpDir) / kind);
        fs::copy_file(a, fs::path(dumpDir) / kind / golden.filename(),
                      fs::copy_options::overwrite_existing);
      }
      fs::remove(a);
      fs::remove(b);
    }
  }
}

} // namespace

TEST_CASE("Every golden's written form reads and writes back identical",
          "[golden]") {
  const fs::path root = fs::path(TestSourceDir()) / "tests" / "golden";
  CheckWriterFixpoint(
      root, "part", [](const fs::path& p) { return testio::Load(p.string()); },
      [](const Document& d, const fs::path& p) {
        return testio::Save(d, p.string());
      });
  CheckWriterFixpoint(
      root / "assembly", "assembly",
      [](const fs::path& p) { return testio::LoadAssembly(p.string()); },
      [](const AssemblyDocument& d, const fs::path& p) {
        return testio::SaveAssembly(d, p.string());
      });
  CheckWriterFixpoint(
      root / "drawing", "drawing",
      [](const fs::path& p) { return testio::LoadDrawing(p.string()); },
      [](const DrawingDocument& d, const fs::path& p) {
        return testio::SaveDrawing(d, p.string());
      });
  CheckWriterFixpoint(
      root / "job", "job",
      [](const fs::path& p) -> std::unique_ptr<cam::JobDocument> {
        auto r = DocumentIO::LoadJob(p.string());
        return r ? std::move(*r) : nullptr;
      },
      [](const cam::JobDocument& d, const fs::path& p) {
        return DocumentIO::SaveJob(d, p.string()).has_value();
      });
  CheckWriterFixpoint(
      root / "simulation", "simulation",
      [](const fs::path& p) -> std::unique_ptr<fem::SimDocument> {
        auto r = DocumentIO::LoadSimulation(p.string());
        return r ? std::move(*r) : nullptr;
      },
      [](const fem::SimDocument& d, const fs::path& p) {
        return DocumentIO::SaveSimulation(d, p.string()).has_value();
      });
}

// The SIMULATION corpus (v223, docs/simulation/README.md
// #how-a-simulation-is-saved): what each golden's expect file says it holds,
// as loaded and after a save through the current writer.
TEST_CASE("Simulation golden corpus loads and round-trips",
          "[golden][fem][simdoc]") {
  const fs::path dir =
      fs::path(TestSourceDir()) / "tests" / "golden" / "simulation";
  REQUIRE(fs::exists(dir));
  for (const fs::path& golden : GoldensIn(dir)) {
    DYNAMIC_SECTION(golden.filename().string()) {
      fs::path expectPath = golden;
      expectPath.replace_extension(".expect.json");
      REQUIRE(fs::exists(expectPath));
      nlohmann::json expect;
      std::ifstream(expectPath) >> expect;
      const auto check = [&](const fem::SimDocument& sim) {
        if (expect.contains("subject")) {
          const nlohmann::json& s = expect.at("subject");
          CHECK(fem::SubjectKindToString(sim.Subject().kind) ==
                s.at("kind").get<std::string>());
          CHECK(sim.Subject().docId == s.at("document").get<uint64_t>());
          CHECK(sim.Subject().configuration ==
                s.value("configuration", uint64_t{0}));
          CHECK(sim.Subject().name == s.at("name").get<std::string>());
        }
        if (expect.contains("roles")) {
          const nlohmann::json& want = expect.at("roles");
          REQUIRE(sim.Roles().size() == want.size());
          for (size_t i = 0; i < want.size(); ++i) {
            CHECK(sim.Roles()[i].occurrenceId == want[i][0].get<uint64_t>());
            CHECK(fem::ParticipantRoleToString(sim.Roles()[i].role) ==
                  want[i][1].get<std::string>());
          }
        }
        if (expect.contains("mesh_size"))
          CHECK(sim.Mesh().size.value == expect.at("mesh_size").get<double>());
        if (expect.contains("mesh_size_expr"))
          CHECK(sim.Mesh().size.expr ==
                expect.at("mesh_size_expr").get<std::string>());
        if (expect.contains("mesh_refinements"))
          CHECK(sim.Mesh().refinements.size() ==
                expect.at("mesh_refinements").get<size_t>());
        if (expect.contains("studies")) {
          const nlohmann::json& want = expect.at("studies");
          REQUIRE(sim.GetStudies().size() == want.size());
          for (size_t i = 0; i < want.size(); ++i) {
            const fem::Study& s = sim.GetStudies()[i];
            CHECK(s.id == want[i][0].get<uint64_t>());
            CHECK(s.name == want[i][1].get<std::string>());
            CHECK(fem::SimDocument::SharesMesh(s) == want[i][2].get<bool>());
          }
        }
        // v227: a study's own material, or null for each body's library
        // material (docs/simulation/README.md
        // #a-study-states-its-own-material).
        if (expect.contains("study_materials"))
          for (const nlohmann::json& row : expect.at("study_materials")) {
            const fem::Study* s = sim.FindStudy(row[0].get<uint64_t>());
            REQUIRE(s != nullptr);
            if (row[1].is_null()) {
              CHECK_FALSE(s->material.has_value());
            } else {
              REQUIRE(s->material.has_value());
              CHECK(DocumentIO::StudyMaterialToJson(*s->material) == row[1]);
            }
          }
        // v228: the geometry step (docs/simulation/README.md
        // #the-geometry-step): what is suppressed, as [document, feature],
        // and the symmetry plane.
        if (expect.contains("geometry")) {
          const nlohmann::json& g = expect.at("geometry");
          const fem::SimGeometry& have = sim.Geometry();
          const nlohmann::json& sup =
              g.value("suppressed", nlohmann::json::array());
          REQUIRE(have.suppressed.size() == sup.size());
          for (size_t i = 0; i < sup.size(); ++i) {
            CHECK(have.suppressed[i].document == sup[i][0].get<uint64_t>());
            CHECK(have.suppressed[i].feature == sup[i][1].get<uint64_t>());
          }
          if (g.contains("symmetry")) {
            const nlohmann::json& sy = g.at("symmetry");
            CHECK(have.symmetry.datum == sy.value("datum", uint64_t{0}));
            CHECK(have.symmetry.flip == sy.value("flip", false));
          } else {
            CHECK_FALSE(have.symmetry.On());
          }
          // v247: the shells (docs/simulation/README.md#shell-studies),
          // each [body, [face elements], thickness_mm]
          // (v247-shell-geometry).
          const nlohmann::json& sh = g.value("shells", nlohmann::json::array());
          REQUIRE(have.shells.size() == sh.size());
          for (size_t i = 0; i < sh.size(); ++i) {
            CHECK(have.shells[i].body == sh[i][0].get<std::string>());
            REQUIRE(have.shells[i].faces.size() == sh[i][1].size());
            for (size_t k = 0; k < sh[i][1].size(); ++k)
              CHECK(have.shells[i].faces[k].name ==
                    sh[i][1][k].get<std::string>());
            CHECK(have.shells[i].thickness.value == sh[i][2].get<double>());
            // v252: a laminate and the tied solids, {plies, materials,
            // tie} (v252-shell-layup); absent, neither.
            if (sh[i].size() > 3) {
              const nlohmann::json& x = sh[i][3];
              CHECK(have.shells[i].layup.plies.size() ==
                    x.value("plies", size_t{0}));
              CHECK(have.shells[i].layup.materials.size() ==
                    x.value("materials", size_t{0}));
              CHECK(have.shells[i].tie ==
                    x.value("tie", std::vector<std::string>{}));
              // v258: the ply that is a sandwich's core
              // (v258-sandwich-core); absent, none.
              for (size_t k = 0; k < have.shells[i].layup.plies.size(); ++k)
                CHECK(have.shells[i].layup.plies[k].core ==
                      (static_cast<int>(k) == x.value("core", -1)));
              // v259: the core's shear strengths and flatwise modulus,
              // [tau_l, tau_w, e3] (v259-sandwich-core-strength); absent,
              // none stated.
              const int core = x.value("core", -1);
              if (x.contains("core_strength")) {
                REQUIRE(core >= 0);
                const std::string& name =
                    have.shells[i].layup.plies[core].material;
                const fem::PlyMaterialSpec* cm = nullptr;
                for (const fem::PlyMaterialSpec& m :
                     have.shells[i].layup.materials)
                  if (m.name == name)
                    cm = &m;
                REQUIRE(cm != nullptr);
                CHECK(cm->coreStrengths);
                CHECK(cm->tauLMpa == x.at("core_strength")[0].get<double>());
                CHECK(cm->tauWMpa == x.at("core_strength")[1].get<double>());
                CHECK(cm->e3Gpa == x.at("core_strength")[2].get<double>());
              } else {
                for (const fem::PlyMaterialSpec& m :
                     have.shells[i].layup.materials)
                  CHECK_FALSE(m.coreStrengths);
              }
            } else {
              CHECK_FALSE(have.shells[i].layup.On());
              CHECK(have.shells[i].tie.empty());
            }
          }
        }
        // v229: a free-free modal study and what a study's result keeps
        // (docs/simulation/README.md#free-free-modes, #a-full-result), as
        // [study, free, keep]; and a bearing load, [study, load, force N,
        // direction] (docs/simulation/README.md#bearing-loads).
        if (expect.contains("study_settings"))
          for (const nlohmann::json& row : expect.at("study_settings")) {
            const fem::Study* s = sim.FindStudy(row[0].get<uint64_t>());
            REQUIRE(s != nullptr);
            CHECK(s->freeFree == row[1].get<bool>());
            CHECK(fem::KeepModeToString(s->keep) == row[2].get<std::string>());
          }
        if (expect.contains("bearing_loads"))
          for (const nlohmann::json& row : expect.at("bearing_loads")) {
            const fem::Study* s = sim.FindStudy(row[0].get<uint64_t>());
            REQUIRE(s != nullptr);
            const fem::Load* l = nullptr;
            for (const fem::Load& x : s->loads)
              if (x.id == row[1].get<uint64_t>())
                l = &x;
            REQUIRE(l != nullptr);
            CHECK(l->type == fem::LoadType::Bearing);
            CHECK(l->magnitude.value == row[2].get<double>());
            for (int k = 0; k < 3; ++k)
              CHECK(l->direction[k] == row[3][k].get<double>());
          }
        // v243: a beam study and its point loads
        // (docs/simulation/README.md#beam-studies): [study, model, type],
        // and per load [study, load, type, points, link, joint, the six
        // held DOF].
        if (expect.contains("beam_studies"))
          for (const nlohmann::json& row : expect.at("beam_studies")) {
            const fem::Study* s = sim.FindStudy(row[0].get<uint64_t>());
            REQUIRE(s != nullptr);
            CHECK(fem::StudyModelToString(s->model) ==
                  row[1].get<std::string>());
            CHECK(fem::AnalysisTypeToString(s->type) ==
                  row[2].get<std::string>());
          }
        const auto loadOf = [&](uint64_t study,
                                uint64_t load) -> const fem::Load* {
          const fem::Study* s = sim.FindStudy(study);
          if (s == nullptr)
            return nullptr;
          for (const fem::Load& x : s->loads)
            if (x.id == load)
              return &x;
          return nullptr;
        };
        if (expect.contains("beam_loads"))
          for (const nlohmann::json& row : expect.at("beam_loads")) {
            const fem::Load* l =
                loadOf(row[0].get<uint64_t>(), row[1].get<uint64_t>());
            REQUIRE(l != nullptr);
            CHECK(fem::LoadTypeToString(l->type) == row[2].get<std::string>());
            REQUIRE(l->pointsMm.size() == row[3].size());
            for (size_t i = 0; i < l->pointsMm.size(); ++i)
              for (int k = 0; k < 3; ++k)
                CHECK(l->pointsMm[i][k].value == row[3][i][k].get<double>());
            CHECK(l->link == row[4].get<bool>());
            CHECK(l->joint[0] == row[5][0].get<std::string>());
            CHECK(l->joint[1] == row[5][1].get<std::string>());
            for (int k = 0; k < 3; ++k) {
              CHECK(l->hold[k] == row[6][k].get<bool>());
              CHECK(l->holdRotation[k] == row[6][3 + k].get<bool>());
            }
          }
        if (expect.contains("beam_point_exprs"))
          for (const nlohmann::json& row : expect.at("beam_point_exprs")) {
            const fem::Load* l =
                loadOf(row[0].get<uint64_t>(), row[1].get<uint64_t>());
            REQUIRE(l != nullptr);
            CHECK(l->pointsMm[row[2].get<size_t>()][row[3].get<int>()].expr ==
                  row[4].get<std::string>());
          }
        // v285: a mate_reaction load's source, [study, load, assembly,
        // reaction case, mate, side ("" for none), its face's element ("" for
        // the mate's own)]; a load's own wrench, [study, load, force_n,
        // moment_n_mm, a spread load's point_mm]; a spread point's
        // expression, [study, load, axis, text].
        if (expect.contains("reaction_loads"))
          for (const nlohmann::json& row : expect.at("reaction_loads")) {
            const fem::Load* l =
                loadOf(row[0].get<uint64_t>(), row[1].get<uint64_t>());
            REQUIRE(l != nullptr);
            CHECK(l->type == fem::LoadType::MateReaction);
            CHECK(l->reaction.assembly == row[2].get<uint64_t>());
            CHECK(l->reaction.reactionCase == row[3].get<uint64_t>());
            CHECK(l->reaction.mate == row[4].get<uint64_t>());
            const std::string side = row[5].get<std::string>();
            CHECK(l->reaction.side == (side.empty() ? 0 : side[0]));
            CHECK(l->face.name == row[6].get<std::string>());
          }
        // v295: a screw's preload, [study, load, screw, preload_n,
        // its expression] -- 0 and "" its own tightening
        // (docs/simulation/README.md#bolt-preload).
        if (expect.contains("preloads"))
          for (const nlohmann::json& row : expect.at("preloads")) {
            const fem::Load* l =
                loadOf(row[0].get<uint64_t>(), row[1].get<uint64_t>());
            REQUIRE(l != nullptr);
            CHECK(l->type == fem::LoadType::Preload);
            CHECK(l->occurrenceId == row[2].get<uint64_t>());
            CHECK(l->magnitude.value == row[3].get<double>());
            CHECK(l->magnitude.expr == row[4].get<std::string>());
            CHECK(fem::PreloadStated(*l) == (row[3].get<double>() != 0.0));
            CHECK(l->face.name.empty());
          }
        if (expect.contains("load_wrenches"))
          for (const nlohmann::json& row : expect.at("load_wrenches")) {
            const fem::Load* l =
                loadOf(row[0].get<uint64_t>(), row[1].get<uint64_t>());
            REQUIRE(l != nullptr);
            for (int k = 0; k < 3; ++k) {
              CHECK(l->forceN[k] == row[2][k].get<double>());
              CHECK(l->momentNmm[k] == row[3][k].get<double>());
              CHECK(l->atMm[k].value == row[4][k].get<double>());
            }
          }
        if (expect.contains("point_forces")) // v286
          for (const nlohmann::json& row : expect.at("point_forces")) {
            const fem::Load* l =
                loadOf(row[0].get<uint64_t>(), row[1].get<uint64_t>());
            REQUIRE(l != nullptr);
            CHECK(l->type == fem::LoadType::Force);
            CHECK(l->hasPoint);
            for (int k = 0; k < 3; ++k)
              CHECK(l->point[k] == row[2][k].get<double>());
          }
        // v309: a thermal load that is a field, [study, text, stress-free].
        if (expect.contains("thermal_fields"))
          for (const nlohmann::json& row : expect.at("thermal_fields")) {
            const fem::Study* st = sim.FindStudy(row[0].get<uint64_t>());
            REQUIRE(st != nullptr);
            CHECK(st->thermalLoad.kind == fem::ThermalLoad::Kind::Field);
            CHECK(st->thermalLoad.fieldC == row[1].get<std::string>());
            CHECK(st->thermalLoad.hasStressFree);
            CHECK(st->thermalLoad.stressFreeC == row[2].get<double>());
          }
        // v290: a shell region's fill meshed as tets, [region, fill].
        if (expect.contains("shell_fill"))
          for (const nlohmann::json& row : expect.at("shell_fill")) {
            const size_t r = row[0].get<size_t>();
            REQUIRE(r < sim.Geometry().shells.size());
            CHECK(sim.Geometry().shells[r].fill == row[1].get<bool>());
          }
        if (expect.contains("spread_point_exprs"))
          for (const nlohmann::json& row : expect.at("spread_point_exprs")) {
            const fem::Load* l =
                loadOf(row[0].get<uint64_t>(), row[1].get<uint64_t>());
            REQUIRE(l != nullptr);
            CHECK(l->atMm[row[2].get<int>()].expr == row[3].get<std::string>());
          }
        if (expect.contains("beam_couple_direction"))
          for (const nlohmann::json& row : expect.at("beam_couple_direction")) {
            const fem::Load* l =
                loadOf(row[0].get<uint64_t>(), row[1].get<uint64_t>());
            REQUIRE(l != nullptr);
            CHECK(l->hasDirection == row[2].get<bool>());
          }
        // What a beam study, or the case named, allows its members (v303).
        if (expect.contains("beam_limits"))
          for (const nlohmann::json& row : expect.at("beam_limits")) {
            const fem::Study* st = sim.FindStudy(row[0].get<uint64_t>());
            REQUIRE(st != nullptr);
            const std::string name = row[1].get<std::string>();
            const int c = st->FindLoadCase(name);
            REQUIRE((name.empty() || c >= 0));
            const fem::BeamLimits& l =
                name.empty() ? st->limits : st->loadCases[c].limits;
            CHECK(l.allowableMPa.value == row[2].get<double>());
            CHECK(l.allowableMPa.expr == row[3].get<std::string>());
            CHECK(l.bucklingSafety.value == row[4].get<double>());
            CHECK(l.bucklingSafety.expr == row[5].get<std::string>());
          }
        if (expect.contains("next_id_above"))
          CHECK(sim.NextId() > expect.at("next_id_above").get<uint64_t>());
      };
      auto sim = DocumentIO::LoadSimulation(golden.string());
      REQUIRE(sim.has_value());
      check(**sim);
      for (const char* form : {".json", ".lob"}) {
        const fs::path tmp = fs::temp_directory_path() /
                             ("golden_sim_rt_" + golden.stem().string() + form);
        fs::remove_all(tmp);
        REQUIRE(DocumentIO::SaveSimulation(**sim, tmp.string()).has_value());
        auto reloaded = DocumentIO::LoadSimulation(tmp.string());
        REQUIRE(reloaded.has_value());
        check(**reloaded);
        fs::remove_all(tmp);
      }
    }
  }
}
