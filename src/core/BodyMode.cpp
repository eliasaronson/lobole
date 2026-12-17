// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/BodyMode.h"

#include "common/Logger.h"
#include "core/ElementHistory.h"
#include "core/Measure.h" // LooseGapAt, ToleranceGrowth
#include "core/Parallel.h"

#include <BOPTools_AlgoTools3D.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <IntTools_Context.hxx>
#include <Precision.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <gp_Pnt2d.hxx>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <exception>
#include <memory>
#include <optional>
#include <unordered_set>

namespace {
// Do two axis-aligned bounding boxes overlap?
bool BoxesOverlap(const glm::dvec3& minA, const glm::dvec3& maxA,
                  const glm::dvec3& minB, const glm::dvec3& maxB) {
  return minA.x <= maxB.x && maxA.x >= minB.x && minA.y <= maxB.y &&
         maxA.y >= minB.y && minA.z <= maxB.z && maxA.z >= minB.z;
}
} // namespace

namespace {
// Two volumes that agree to a relative tolerance — the boolean did nothing.
bool VolumeUnchanged(double before, double after) {
  return before > 1e-9 &&
         std::abs(before - after) < 1e-6 * std::max(before, 1.0);
}

// Did a cut whose volume reads as unchanged still take material? The volume
// alone cannot say: a groove 0.001 mm deep along a 60 x 40 x 20 block is
// 0.0113 mm3, 2e-7 of it, under VolumeUnchanged's floor, and was dropped
// as "removed no material". A tool that only TOUCHED leaves every face of
// the result on the body's own boundary (a face split by the imprint lies
// where it lay); one that removed something leaves a face of its own inside
// the material that was there. So: a face the result did not keep whole,
// at a point inside it, classified against the body before the cut. The
// tolerance is the checker's, 1e-6 of the part's size and never under ten
// times the kernel's confusion: a groove that shallow is at the kernels'
// tolerance, where a groove and no change are both right. An add is the
// same question the other way out (`where` OUT): a pin 0.11 mm across
// standing 2 mm off a 14,000 mm3 body adds 0.019 mm3, 1.4e-6 of it, and was
// dropped as "the tool lies entirely inside the target body".
bool LeftAFace(const CADShape& before, const CADShape& after,
               TopAbs_State where) {
  try {
    TopTools_IndexedMapOfShape kept;
    TopExp::MapShapes(before.GetShape(), TopAbs_FACE, kept);
    Bnd_Box box;
    BRepBndLib::Add(before.GetShape(), box);
    const double diag = box.IsVoid() ? 1.0 : std::sqrt(box.SquareExtent());
    const double ptol = std::max(1e-6 * diag, 10.0 * Precision::Confusion());
    BRepClass3d_SolidClassifier inBefore(before.GetShape());
    Handle(IntTools_Context) ctx = new IntTools_Context();
    for (TopExp_Explorer ex(after.GetShape(), TopAbs_FACE); ex.More();
         ex.Next()) {
      const TopoDS_Face face = TopoDS::Face(ex.Current());
      if (kept.Contains(face))
        continue;
      gp_Pnt p;
      gp_Pnt2d uv;
      if (BOPTools_AlgoTools3D::PointInFace(face, p, uv, ctx) != 0)
        continue;
      inBefore.Perform(p, ptol);
      if (inBefore.State() == where)
        return true;
    }
  } catch (const Standard_Failure&) {
  }
  return false;
}

// Route a failure reason to the caller when it wants one, else to the log
// (Document logs the caller-surfaced text again, so never both).
void Fail(std::string* error, std::string message) {
  if (error)
    *error = std::move(message);
  else
    LOG_ERROR("{}", message);
}
} // namespace

namespace {
// How far two volumes may differ and still be "the same": relative to the
// larger, because a kernel's volume integral is good to a fraction of the
// volume, not to a fixed number of cubic millimetres.
constexpr double kVolumeRel = 1e-6;

const char* OpNoun(BooleanOp op) {
  switch (op) {
  case BooleanOp::Union:
    return "add";
  case BooleanOp::Subtract:
    return "cut";
  case BooleanOp::Intersect:
    return "intersect";
  }
  return "boolean";
}

std::string Mm3(double v) {
  char buf[48];
  std::snprintf(buf, sizeof buf, "%.1f mm3", v);
  return buf;
}

std::string At(const gp_Pnt& p) {
  char buf[96];
  std::snprintf(buf, sizeof buf, "(%.2f, %.2f, %.2f)", p.X(), p.Y(), p.Z());
  return buf;
}

Bnd_Box BoxOf(const CADShape& shape) {
  glm::dvec3 lo, hi;
  shape.GetBoundingBox(lo, hi); // memoised on the shape
  Bnd_Box box;
  box.Update(lo.x, lo.y, lo.z, hi.x, hi.y, hi.z);
  return box;
}

// Where a point is relative to a body that may be several solids: IN any of
// them wins, then ON any, else OUT. The classifiers are built on first use.
class Where {
public:
  Where(const TopoDS_Shape& shape, double tol) : m_shape(shape), m_tol(tol) {}
  TopAbs_State Of(const gp_Pnt& p) {
    if (!m_built) {
      for (TopExp_Explorer ex(m_shape, TopAbs_SOLID); ex.More(); ex.Next())
        m_solids.push_back(
            std::make_unique<BRepClass3d_SolidClassifier>(ex.Current()));
      m_built = true;
    }
    TopAbs_State best = TopAbs_OUT;
    for (auto& c : m_solids) {
      c->Perform(p, m_tol);
      if (c->State() == TopAbs_IN)
        return TopAbs_IN;
      if (c->State() == TopAbs_ON)
        best = TopAbs_ON;
    }
    return best;
  }

private:
  TopoDS_Shape m_shape;
  double m_tol;
  bool m_built = false;
  std::vector<std::unique_ptr<BRepClass3d_SolidClassifier>> m_solids;
};

// A closed shell the wrong way round. Per solid, exactly one shell encloses
// positive volume (the outer one) and every other (a void) negative. The
// shells' volumes sum to the total, which is already known, so the shell
// with the most faces — almost always the outer one, and the costliest to
// integrate — is inferred from the rest instead of integrated; the others
// go through CADShape::Volume, whose cache makes a void the boolean did not
// touch free. A single solid of a single shell is covered by the total's
// sign and costs nothing here.
std::string ShellDefect(const TopoDS_Shape& shape, double total, double tol) {
  struct Shell {
    TopoDS_Shape shape;
    int solid = 0;
    int faces = 0;
    double volume = 0.0;
  };
  std::vector<Shell> shells;
  int solids = 0;
  for (TopExp_Explorer ex(shape, TopAbs_SOLID); ex.More(); ex.Next()) {
    for (TopExp_Explorer sh(ex.Current(), TopAbs_SHELL); sh.More(); sh.Next()) {
      Shell s{sh.Current(), solids, 0, 0.0};
      for (TopExp_Explorer f(sh.Current(), TopAbs_FACE); f.More(); f.Next())
        s.faces++;
      shells.push_back(std::move(s));
    }
    solids++;
  }
  if (shells.size() <= 1)
    return {};
  const auto biggest = std::max_element(
      shells.begin(), shells.end(),
      [](const Shell& a, const Shell& b) { return a.faces < b.faces; });
  double rest = 0.0;
  for (auto it = shells.begin(); it != shells.end(); ++it) {
    if (it == biggest)
      continue;
    it->volume = CADShape(it->shape).Volume();
    rest += it->volume;
  }
  biggest->volume = total - rest;
  for (int s = 0; s < solids; s++) {
    int outward = 0;  // shells enclosing more than the tolerance
    int positive = 0; // shells enclosing anything at all
    double inward = 0.0;
    for (const Shell& sh : shells) {
      if (sh.solid != s)
        continue;
      if (sh.volume > tol)
        outward++;
      if (sh.volume > 0.0)
        positive++;
      else
        inward = std::min(inward, sh.volume);
    }
    // A sliver smaller than the tolerance is a solid, not an inverted one: a
    // cylinder cut passing 0.1 mm inside a box's corner leaves the corner as
    // a tiny solid of its own, which this used to refuse as turned inside out
    // (tools/fuzz.py, tests/fuzz/cases/boolean_failed-772.jsonl).
    if (positive == 0 && inward < -tol)
      return "a solid whose outer shell is oriented INWARD (it encloses " +
             Mm3(inward) + ")";
    if (outward > 1)
      return "a solid with a void oriented OUTWARD, adding material where "
             "there should be a hole";
  }
  return {};
}

// Whether `p` is within `tol` of a face of `shape`.
bool OnBoundary(const gp_Pnt& p, const TopoDS_Shape& shape, double tol) {
  const TopoDS_Vertex v = BRepBuilderAPI_MakeVertex(p).Vertex();
  Bnd_Box at;
  at.Add(p);
  for (TopExp_Explorer f(shape, TopAbs_FACE); f.More(); f.Next()) {
    Bnd_Box box;
    BRepBndLib::Add(f.Current(), box);
    if (box.Distance(at) > tol)
      continue;
    const BRepExtrema_DistShapeShape d(v, f.Current(), Extrema_ExtFlag_MIN);
    if (d.IsDone() && d.Value() <= tol)
      return true;
  }
  return false;
}

// Whether `face`, which the classifier put on the wrong side of `tool` at
// `p`, lies on its boundary all the same: there, at its vertices and at the
// middle of its edges, no point is both on that side and further than `tol`
// from the tool's faces. BRepClass3d_SolidClassifier answers IN, not ON, for
// points well inside the tolerance it is given: 7e-7 mm under a cylinder at
// 5.8e-5 (docs/modeling/README.md#a-face-on-the-tools-boundary).
bool LiesOnTool(const TopoDS_Face& face, const gp_Pnt& p,
                const TopoDS_Shape& tool, TopAbs_State wrong, double tol) {
  Where inTool(tool, tol);
  const auto off = [&](const gp_Pnt& q) {
    return inTool.Of(q) == wrong && !OnBoundary(q, tool, tol);
  };
  if (off(p))
    return false;
  for (TopExp_Explorer v(face, TopAbs_VERTEX); v.More(); v.Next())
    if (off(BRep_Tool::Pnt(TopoDS::Vertex(v.Current()))))
      return false;
  for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next()) {
    const TopoDS_Edge& e = TopoDS::Edge(ex.Current());
    if (BRep_Tool::Degenerated(e))
      continue;
    const BRepAdaptor_Curve c(e);
    if (off(c.Value(0.5 * (c.FirstParameter() + c.LastParameter()))))
      return false;
  }
  return true;
}

// Whether a boolean left a tolerance its operands did not have, reaching a
// face or an edge it does not bound (check_geometry's `loose`, which makes
// the body invalid there) or closing a wide gap (Measure::ToleranceGrowth).
// A result no looser than its operands, the usual one, costs a read of its
// tolerances; `strict` looks there too, for a result already in doubt.
bool LeftLoose(const CADShape& target, const CADShape& tool,
               const CADShape& result, bool strict) {
  const double left = Measure::MaxToleranceMm(result);
  if (left <= Measure::kLooseWatchFloorMm)
    return false;
  if (!strict && left <= std::max(Measure::MaxToleranceMm(target),
                                  Measure::MaxToleranceMm(tool)))
    return false;
  return (Measure::LooseGapAt(result) && !Measure::LooseGapAt(target) &&
          !Measure::LooseGapAt(tool)) ||
         !Measure::ToleranceGrowth({target, tool}, {result}).empty();
}

bool AnyVertexIn(const TopoDS_Face& face, const Bnd_Box& box) {
  for (TopExp_Explorer v(face, TopAbs_VERTEX); v.More(); v.Next())
    if (!box.IsOut(BRep_Tool::Pnt(TopoDS::Vertex(v.Current()))))
      return true;
  return false;
}
} // namespace

std::string BooleanRefusal(const std::string& feature, BooleanOp op,
                           const std::string& body, const CADShape& target,
                           const CADShape& tool, const CADShape& result,
                           bool wholeChecked,
                           const topo::BooleanOperands* ranOn) {
  if (!result.IsValid())
    return {}; // a failed boolean is the caller's to report
  const double before = target.Volume();
  const double after = result.Volume();
  const std::string head = std::string(OpNoun(op)) + " '" + feature + "' ";
  const std::string volumes = " (body '" + body + "': " + Mm3(before) +
                              " before, " + Mm3(after) + " after)";
  const double scale = std::max(std::abs(before), std::abs(after));
  const double tol = kVolumeRel * scale;

  // 1. Volume, from the cached integrals (the callers need the result's
  // volume anyway, so this adds no integral of its own).
  if (after < -tol)
    return head + "turned body '" + body +
           "' INSIDE OUT: its volume is negative" + volumes +
           ". Nothing measured on a shape that encloses less than nothing "
           "would be right";
  if (op == BooleanOp::Subtract && after > before + tol)
    return head + "ADDED material to body '" + body + "'" + volumes +
           ": a cut cannot make a body larger, so the kernel got this cut "
           "wrong. A tool sharing a surface with the body is the usual "
           "cause: stop the tool at that surface, or move it clear";
  if (op == BooleanOp::Union && before > 1e-9 && after < before - tol)
    return "add LOST material from body '" + body + "' (" + Mm3(before) +
           " to " + Mm3(after) + ") in '" + feature +
           "': a union cannot shrink what it joins, so the kernel could "
           "not do this fuse; move the tool so it meets the body across a "
           "face rather than ending inside it";
  if (op == BooleanOp::Intersect) {
    const double toolVol = tool.Volume();
    if (after > std::min(before, toolVol) +
                    kVolumeRel * std::max(scale, std::abs(toolVol)))
      return head + "came out LARGER than " +
             (toolVol < before ? "the tool (" + Mm3(toolVol) + ")"
                               : std::string("the body")) +
             volumes +
             ": an intersection lies inside both, so the kernel got it "
             "wrong";
  }
  try {
    if (const std::string why = ShellDefect(result.GetShape(), after, tol);
        !why.empty())
      return head + "left body '" + body + "' with " + why + volumes;

    // 2. Where the faces are, judged against the TOOL: a sound solid, and
    // for a feature's cut a small one, so asking it is cheap where asking
    // the target (hundreds of faces) is not. A cut or a union keeps no
    // face strictly inside its tool, and an intersection none outside it.
    // Judged: every face the boolean made, and every face of the target it
    // kept whole that reaches into the tool's box — which is where the
    // dogfood's mistake was: the bores' floors kept inside the slot, and
    // "removed no material" from a slot that enclosed them.
    const Bnd_Box toolBox = BoxOf(tool);
    Bnd_Box both = BoxOf(target);
    both.Add(toolBox);
    const double diag = both.IsVoid() ? 1.0 : std::sqrt(both.SquareExtent());
    const double ptol = std::max(1e-6 * diag, 10.0 * Precision::Confusion());
    Bnd_Box reach = toolBox;
    reach.Enlarge(ptol);
    TopTools_IndexedMapOfShape fromTarget, fromTool;
    TopExp::MapShapes(ranOn ? ranOn->target : target.GetShape(), TopAbs_FACE,
                      fromTarget);
    TopExp::MapShapes(ranOn ? ranOn->tool : tool.GetShape(), TopAbs_FACE,
                      fromTool);
    TopTools_IndexedMapOfShape faces;
    TopExp::MapShapes(result.GetShape(), TopAbs_FACE, faces);

    // Each face judged on its own, on every core; the first wrong one in
    // the result's face order is the one reported, as the serial walk did,
    // and a face the kernel failed on stops the check where it stopped
    // that walk. The shapes are only read. A fused wing's 400 faces, each
    // classified against the tool, were a fifth of its regeneration.
    enum class Verdict { Fine, Invalid, Outside, Inside };
    struct Judged {
      Verdict verdict = Verdict::Fine;
      bool at = false; // `p` is known (an invalid face's interior point)
      bool kept = false;
      bool threw = false; // the kernel failed on it
      gp_Pnt p;
    };
    std::vector<Judged> judged(static_cast<size_t>(faces.Extent()));
    const auto judge = [&](size_t k, Where& inTool,
                           const Handle(IntTools_Context) & ctx) {
      const TopoDS_Face face = TopoDS::Face(faces(static_cast<int>(k) + 1));
      Judged& j = judged[k];
      // A face the boolean MADE, or took whole from the tool, must be a
      // valid one. The volume and the places below were all right on a cut
      // through a thin shelled wall that left a self-intersecting wire,
      // which check_geometry then called invalid (tools/fuzz.py). Not the
      // target's kept faces: each was checked when it was made, and asking
      // BRepCheck about a whole part of hundreds of faces per boolean is not
      // cheap. Nor when the caller checked the whole result (`wholeChecked`).
      if (!wholeChecked && !fromTarget.Contains(face) &&
          !BRepCheck_Analyzer(face).IsValid()) {
        gp_Pnt2d cuv;
        j.at = BOPTools_AlgoTools3D::PointInFace(face, j.p, cuv, ctx) == 0;
        j.verdict = Verdict::Invalid;
        return;
      }
      if (fromTool.Contains(face))
        return; // the tool's own face, on the tool by definition
      j.kept = fromTarget.Contains(face);
      if (j.kept && (op == BooleanOp::Intersect || !AnyVertexIn(face, reach)))
        return;
      gp_Pnt2d uv;
      if (BOPTools_AlgoTools3D::PointInFace(face, j.p, uv, ctx) != 0)
        return; // no interior point to judge it by
      const TopAbs_State where = inTool.Of(j.p);
      if (op == BooleanOp::Intersect && where == TopAbs_OUT)
        j.verdict = Verdict::Outside;
      else if (op != BooleanOp::Intersect && where == TopAbs_IN)
        j.verdict = Verdict::Inside;
    };
    // Interleaved strands, each with its own classifier and context (both
    // keep per-query state): strand s judges faces s, s + n, s + 2n...
    const size_t count = judged.size();
    // A strand builds its own classifier on the tool, so a strand earns its
    // keep only over many faces: a part's small features stay on one.
    const size_t strands =
        count < 64 ? 1 : std::min(parallel::Workers(), count / 32);
    parallel::For(strands, [&](size_t strand) {
      Where inTool(tool.GetShape(), ptol);
      Handle(IntTools_Context) ctx = new IntTools_Context();
      for (size_t k = strand; k < count; k += strands) {
        try {
          judge(k, inTool, ctx);
        } catch (...) {
          // Where the serial walk gave up (a worker must not throw).
          judged[k].threw = true;
        }
      }
    });

    std::optional<bool> loose;
    for (size_t k = 0; k < judged.size(); k++) {
      const Judged& j = judged[k];
      if (j.threw)
        throw Standard_Failure("a face of the result could not be judged");
      if (j.verdict == Verdict::Fine)
        continue;
      if (j.verdict == Verdict::Invalid)
        return head + "left body '" + body + "' with an INVALID face" +
               (j.at ? " at " + At(j.p) : std::string()) +
               " (BRepCheck rejects it)" + volumes +
               ". A tool that grazes a thin wall, or meets a face along a "
               "seam, is the usual cause: move it clear of the wall's "
               "other side, or through it";
      // On the tool's boundary after all: not wrong for that. Only where the
      // boolean left no tolerance wide enough to hide a fault, which the
      // classifier's answer was then the one sign of.
      if (!loose)
        loose = LeftLoose(target, tool, result, /*strict=*/true);
      if (!*loose &&
          LiesOnTool(TopoDS::Face(faces(static_cast<int>(k) + 1)), j.p,
                     tool.GetShape(),
                     j.verdict == Verdict::Outside ? TopAbs_OUT : TopAbs_IN,
                     ptol))
        continue;
      const std::string why =
          j.verdict == Verdict::Outside
              ? "a face at " + At(j.p) +
                    " lies OUTSIDE the tool it was intersected with"
              : std::string(j.kept ? "a face of the body" : "a face") + " at " +
                    At(j.p) + " lies INSIDE the tool, where the " + OpNoun(op) +
                    " should have " +
                    (op == BooleanOp::Subtract ? "removed it" : "absorbed it");
      return head + "made body '" + body +
             "' WRONG though it passes BRepCheck: " + why + volumes +
             ". A tool that shares a surface with the body (a slot whose "
             "round end is a bore's own cylinder) is the usual cause: "
             "stop the tool at the face where the surfaces meet, or make "
             "it clearly larger or smaller than what it coincides with";
    }
  } catch (const Standard_Failure& e) {
    LOG_WARN("BooleanRefusal '{}': could not check the result: {}", feature,
             e.GetMessageString());
  }
  return {};
}

namespace {
// The retry's tolerance, as a fraction of the smaller operand's diagonal.
// It has a window, and both edges of it pass the check while being WRONG,
// so the number is measured, not guessed (tests/test_boolean_volume.cpp;
// both operands about 290 mm across):
//   - too small, and the kernel still misreads the near-coincidence: the
//     chassis jig's slot, tangent to its seat, came out 50-70 mm3 heavy
//     at 1e-5..1e-4 mm and right from 1e-3 mm up;
//   - too large, and it merges geometry it should keep: the wheel's two
//     spokes and flange came out right up to 0.01 mm and 14 mm3 light at
//     0.029 mm (1e-4 of their size).
// 1e-5 puts both at 0.0029 mm, inside the window with room either way, and
// far under anything a drawing would dimension.
constexpr double kFuzzyRel = 1e-5;

std::string Mm(double v) {
  char buf[48];
  std::snprintf(buf, sizeof buf, "%.3g mm", v);
  return buf;
}
} // namespace

// What a retried result's volume must lie between, which BooleanRefusal asks
// only one side of: a union holds each operand and no more than both, a cut
// takes no more than the tool. Why not, or empty.
static std::string OutOfBounds(BooleanOp op, const CADShape& target,
                               const CADShape& tool, const CADShape& result) {
  const double a = target.Volume(), b = tool.Volume(), v = result.Volume();
  const double tol = kVolumeRel * std::max({a, b, v});
  if (op == BooleanOp::Union && (v < b - tol || v > a + b + tol))
    return "its volume, " + Mm3(v) + ", is not between the larger operand's " +
           "and the sum of both (" + Mm3(a) + " and " + Mm3(b) + ")";
  if (op == BooleanOp::Subtract && v < a - b - tol)
    return "it took more than the tool's volume (" + Mm3(a - v) + " of " +
           Mm3(b) + ")";
  return {};
}

// The solids of a union's operands that a fuzzy fuse joined though they stand
// apart: a fuzzy value wider than a gap the model was given closes it, and
// two parts 0.1 um apart come back as one. Asked of a retry only. Operands of
// one solid each whose union weighs less than both overlap, and nothing more
// is asked; otherwise the solids that touch, measured, say how many the
// result may be.
static std::string ClosedGap(const CADShape& target, const CADShape& tool,
                             const CADShape& result, double fuzzy) {
  const int had = target.SolidCount() + tool.SolidCount();
  const int left = result.SolidCount();
  if (left >= had)
    return {};
  const double both = target.Volume() + tool.Volume();
  if (had == 2 && result.Volume() < both - kVolumeRel * both)
    return {};
  std::vector<TopoDS_Shape> solids;
  std::vector<Bnd_Box> boxes;
  for (const CADShape* s : {&target, &tool})
    for (TopExp_Explorer ex(s->GetShape(), TopAbs_SOLID); ex.More();
         ex.Next()) {
      solids.push_back(ex.Current());
      BRepBndLib::Add(ex.Current(), boxes.emplace_back());
    }
  // What stands closer than the operands are known to is one to the exact
  // boolean too.
  const double touch =
      std::max(Measure::MaxToleranceMm(target) + Measure::MaxToleranceMm(tool),
               10.0 * Precision::Confusion());
  std::vector<size_t> group(solids.size());
  for (size_t i = 0; i < group.size(); i++)
    group[i] = i;
  const auto root = [&](size_t i) {
    while (group[i] != i)
      i = group[i];
    return i;
  };
  double gap = 0.0;
  for (size_t i = 0; i < solids.size(); i++)
    for (size_t j = i + 1; j < solids.size(); j++) {
      if (root(i) == root(j) || boxes[i].Distance(boxes[j]) > fuzzy)
        continue;
      const BRepExtrema_DistShapeShape d(solids[i], solids[j],
                                         Extrema_ExtFlag_MIN);
      if (!d.IsDone() || d.Value() <= touch)
        group[root(j)] = root(i);
      else if (d.Value() <= fuzzy && (gap == 0.0 || d.Value() < gap))
        gap = d.Value();
    }
  int apart = 0;
  for (size_t i = 0; i < group.size(); i++)
    apart += group[i] == i ? 1 : 0;
  if (left >= apart || gap == 0.0)
    return {};
  return "it closed a gap of " + Mm(gap) + " between solids that stand apart";
}

double FuzzyTolerance(const CADShape& target, const CADShape& tool) {
  // The TIGHT box: the conservative one bounds a B-spline face by every pole
  // of its surface, so a 10 mm face cut from a 2000 mm surface (as some
  // exporters write one) read 2828 mm across where it is 17, and its fuzzy
  // value 0.028 mm -- past where the window above starts merging geometry.
  // Only a refused boolean's retry asks, so the tight box's cost is paid
  // rarely.
  const auto diag = [](const CADShape& s) {
    glm::dvec3 lo, hi;
    s.GetBoundingBox(lo, hi, /*tight=*/true);
    return static_cast<double>(glm::length(hi - lo));
  };
  const double small = std::min(diag(target), diag(tool));
  return std::max(kFuzzyRel * small, 10.0 * Precision::Confusion());
}

CheckedBoolean
CheckedBooleanNamed(const std::string& feature, BooleanOp op,
                    const std::string& body, const CADShape& target,
                    const ElementMap& targetMap, const CADShape& tool,
                    const ElementMap& toolMap, uint64_t featureTag,
                    const std::function<std::string(const CADShape&)>& extra,
                    const topo::RefineResult& refine, bool extraChecksWhole,
                    double fuzzyFirst) {
  CheckedBoolean out;
  // The caller's check and BooleanRefusal side by side: both only READ the
  // result (and BooleanRefusal the operands), and neither waits on the
  // other. A fused wing's well-formedness (BRepCheck and the cavity check,
  // which meshes its skin) and its refusal check (the volume integral, every
  // face against the tool) were each a third of its fuse, one after the
  // other. The answer is the one the serial order gives -- the caller's
  // reason first, then the refusal's -- whichever finishes first; on one
  // thread (LOBOLE_SWEEP_THREADS=1, or a share of one) For runs them in turn.
  // The copies the kernel ran on, for the kept faces' identity.
  topo::BooleanOperands ranOn;
  const auto check = [&](const CADShape& result) {
    if (!extra)
      return BooleanRefusal(feature, op, body, target, tool, result, false,
                            &ranOn);
    std::string why[2];
    std::exception_ptr thrown[2];
    parallel::For(2, [&](size_t k) {
      try {
        why[k] = k == 0 ? extra(result)
                        : BooleanRefusal(feature, op, body, target, tool,
                                         result, extraChecksWhole, &ranOn);
      } catch (...) {
        thrown[k] = std::current_exception(); // a worker must not throw
      }
    });
    for (size_t k = 0; k < 2; k++) {
      if (thrown[k])
        std::rethrow_exception(thrown[k]);
      if (!why[k].empty())
        return why[k];
    }
    return std::string();
  };
  out.shape =
      topo::BooleanNamed(op, target, targetMap, tool, toolMap, featureTag,
                         out.map, &out.error, fuzzyFirst, refine, {}, &ranOn);
  // The kernel failed outright, its result is refused, or it passes and is
  // loose where its operands were not, which check_geometry calls invalid.
  if (!target.IsValid() || !tool.IsValid())
    return out;
  const bool failed = !out.shape.IsValid();
  std::string exact =
      failed ? "the kernel could not build it" +
                   (out.error.empty() ? std::string() : " (" + out.error + ")")
             : check(out.shape);
  const bool looseOnly = exact.empty();
  if (looseOnly) {
    if (!LeftLoose(target, tool, out.shape, /*strict=*/false))
      return out;
    exact = "it left a tolerance that reaches past what it bounds";
  }

  // Once more, fuzzy, without touching the operands.
  const double fuzzy = std::max(FuzzyTolerance(target, tool), fuzzyFirst);
  ElementMap map;
  std::string err;
  CADShape retry =
      topo::BooleanNamed(op, target, targetMap, tool, toolMap, featureTag, map,
                         &err, fuzzy, refine, {}, &ranOn);
  std::string again;
  if (!retry.IsValid())
    again = "the kernel could not build it" +
            (err.empty() ? std::string() : " (" + err + ")");
  else if (again = check(retry); again.empty())
    again = OutOfBounds(op, target, tool, retry);
  if (again.empty() && op == BooleanOp::Union)
    again = ClosedGap(target, tool, retry, fuzzy);
  // With no exact result to have passed anything, not a loose one either.
  if (again.empty() && failed && LeftLoose(target, tool, retry, true))
    again = "it left a tolerance that reaches past what it bounds";
  // A result that passed is only given up for one that passes, is not loose,
  // and has joined or dropped no solid: a fuzzy value wider than a gap the
  // model was given would close it.
  if (looseOnly &&
      (!again.empty() || retry.SolidCount() != out.shape.SolidCount() ||
       LeftLoose(target, tool, retry, /*strict=*/true))) {
    LOG_INFO("{} '{}': left a loose tolerance, and the fuzzy retry at {} mm no "
             "better; kept as built",
             OpNoun(op), feature, fuzzy);
    return out;
  }
  if (again.empty()) {
    LOG_INFO("{} '{}': kept through the fuzzy retry at {} mm", OpNoun(op),
             feature, fuzzy);
    out.shape = std::move(retry);
    out.map = std::move(map);
    out.fuzzy = fuzzy;
    out.error.clear();
    out.warning = std::string(OpNoun(op)) + " on body '" + body +
                  "' needed OpenCASCADE's fuzzy option at " + Mm(fuzzy) +
                  " (geometry that close counts as coincident): the exact " +
                  OpNoun(op) +
                  (failed      ? " failed. It"
                   : looseOnly ? " was not sound. It"
                               : " was refused. It") +
                  " usually means two surfaces " +
                  "coincide or nearly do; the result is kept, and passed " +
                  "the check. What the exact one got wrong: " + exact;
    return out;
  }
  if (failed)
    return out; // the kernel's own failure is the caller's to report
  out.shape = CADShape();
  out.map = {};
  // The retry's own refusal repeats the advice; its first sentence is what
  // differs (the volumes, the point).
  char rel[16];
  std::snprintf(rel, sizeof rel, "%g", kFuzzyRel);
  out.refusal = exact + ". Retried with OpenCASCADE's fuzzy option at " +
                Mm(fuzzy) + " (" + rel +
                " of the smaller operand's size), and that was refused too: " +
                again.substr(0, again.find(". "));
  return out;
}

bool ApplyBodyMode(std::vector<Body>& bodies, CADShape shape,
                   ElementMap shapeMap, ExtrudeMode mode,
                   const std::string& name, const std::string& material,
                   uint64_t ownerId, std::string* warning, std::string* error) {
  switch (mode) {
  case ExtrudeMode::NewBody:
    bodies.push_back({name, std::move(shape), material, ownerId});
    bodies.back().elementMap = std::move(shapeMap);
    return true;

  case ExtrudeMode::Add: {
    // Fuse into the last body whose bbox overlaps the shape, else the last.
    // A reference body (a Derived ghost) is never a target: the first solid
    // drawn on a derived face becomes this part's own body, which is the
    // whole point of drawing there.
    glm::dvec3 pmin, pmax;
    shape.GetBoundingBox(pmin, pmax);
    int target = -1;
    // A mesh body is never fused into (it has no faces to fuse); a tool that
    // overlaps only mesh bodies is refused naming one, rather than landing
    // as matter nobody asked to keep apart.
    const Body* meshOnly = nullptr;
    for (int i = static_cast<int>(bodies.size()) - 1; i >= 0; i--) {
      if (bodies[i].reference)
        continue;
      glm::dvec3 bmin, bmax;
      BodyBounds(bodies[i], bmin, bmax);
      if (bodies[i].IsMesh()) {
        if (meshOnly == nullptr && BoxesOverlap(pmin, pmax, bmin, bmax))
          meshOnly = &bodies[i];
        continue;
      }
      if (target < 0)
        target = i; // the last non-reference body, unless one overlaps
      if (BoxesOverlap(pmin, pmax, bmin, bmax)) {
        target = i;
        meshOnly = nullptr;
        break;
      }
    }
    if (meshOnly != nullptr && target >= 0) {
      glm::dvec3 bmin, bmax;
      BodyBounds(bodies[target], bmin, bmax);
      if (BoxesOverlap(pmin, pmax, bmin, bmax))
        meshOnly = nullptr;
    }
    if (meshOnly != nullptr) {
      Fail(error, MeshBodyRefusal(*meshOnly, "an Add") +
                      " (make the solid a new body: mode new_body)");
      return false;
    }
    if (target < 0) {
      if (!bodies.empty())
        LOG_INFO("ApplyBodyMode '{}': Add with only reference bodies, "
                 "creating one",
                 name);
      else
        LOG_WARN("ApplyBodyMode '{}': Add with no bodies, creating one", name);
      bodies.push_back({name, std::move(shape), material, ownerId});
      bodies.back().elementMap = std::move(shapeMap);
      return true;
    }
    // A union can only ADD. OCC will occasionally hand back a shape that is
    // valid and smaller — an empty one, even — for a fuse it could not do,
    // and accepting it silently deletes the body: a swept tube whose end cap
    // lands inside the block it is being added to did exactly that, and the
    // manifold it belonged to came back as one flange with no log. That and
    // the rest of what a boolean must keep are BooleanRefusal's, and
    // CheckedBooleanNamed gives a refused fuse its one fuzzy retry.
    CheckedBoolean fused = CheckedBooleanNamed(
        name, BooleanOp::Union, bodies[target].name, bodies[target].shape,
        bodies[target].elementMap, shape, shapeMap, ownerId);
    if (!fused.refusal.empty()) {
      Fail(error, std::move(fused.refusal));
      return false;
    }
    if (!fused.shape.IsValid()) {
      Fail(error, "add failed to fuse with body '" + bodies[target].name + "'" +
                      (fused.error.empty() ? "" : ": " + fused.error));
      return false;
    }
    const double before = bodies[target].shape.Volume();
    const double after = fused.shape.Volume();
    if (VolumeUnchanged(before, after) &&
        !LeftAFace(bodies[target].shape, fused.shape, TopAbs_OUT)) {
      if (warning)
        *warning = "add merged no new material — the tool lies entirely "
                   "inside the target body (check the sketch plane and "
                   "profile)";
      // Nothing was added, so nothing changes: the fused result is the same
      // solid with the tool's outline imprinted on it, which renamed faces
      // (cap1;M4.0 / cap1;M4.1) a no-op had no business touching.
      return true;
    }
    if (warning && fused.fuzzy > 0.0) {
      *warning = std::move(fused.warning);
    }
    const CADShape targetBefore = bodies[target].shape;
    bodies[target].shape = std::move(fused.shape);
    bodies[target].elementMap = std::move(fused.map); // propagated (T5)

    // Whether two solids touch: they fuse to fewer solids than they were.
    const auto touches = [](const CADShape& a, const CADShape& b) {
      const CADShape u = a.Union(b);
      return u.IsValid() && u.SolidCount() < a.SolidCount() + b.SolidCount();
    };
    glm::dvec3 tmin, tmax;
    targetBefore.GetBoundingBox(tmin, tmax);

    // The tool may bridge several bodies -- the necks strung between turned
    // pieces, a rib across two blocks. Every other body it actually TOUCHES
    // joins the result: fused into one only, the tool overlapped the rest as
    // separate solids, and the part weighed the overlap twice. A body that
    // merely shares a bounding box with the tool stays its own (the tool and
    // it fuse to as many solids as they were apart).
    //
    // So does a body that ALREADY touched the target before this add: two
    // bodies that overlap and are separate were made so on purpose (a
    // new_body drawn into another, the cavity to be subtracted from a shell),
    // and growing one of them is not a request to merge them. The cam
    // cover's cavity, extended by a loft that runs inside the outer shell,
    // swallowed the shell it was meant to hollow.
    for (int i = static_cast<int>(bodies.size()) - 1; i >= 0; i--) {
      if (i == target || bodies[i].reference || bodies[i].IsMesh())
        continue;
      glm::dvec3 bmin, bmax;
      bodies[i].shape.GetBoundingBox(bmin, bmax);
      if (!BoxesOverlap(pmin, pmax, bmin, bmax))
        continue;
      if (!touches(shape, bodies[i].shape))
        continue;
      if (BoxesOverlap(tmin, tmax, bmin, bmax) &&
          touches(targetBefore, bodies[i].shape))
        continue;
      CheckedBoolean joined =
          CheckedBooleanNamed(name, BooleanOp::Union, bodies[target].name,
                              bodies[target].shape, bodies[target].elementMap,
                              bodies[i].shape, bodies[i].elementMap, ownerId);
      if (!joined.refusal.empty() || !joined.shape.IsValid()) {
        if (warning)
          *warning = "the added solid also touches body '" + bodies[i].name +
                     "', which could not be joined to it: " +
                     (joined.refusal.empty() ? joined.error : joined.refusal);
        continue;
      }
      bodies[target].shape = std::move(joined.shape);
      bodies[target].elementMap = std::move(joined.map);
      bodies.erase(bodies.begin() + i);
      if (i < target)
        target--;
    }
    return true;
  }

  case ExtrudeMode::Cut: {
    // Reference bodies are not matter: a cut passes through a Derived ghost
    // as if it were not there, and a part that has only ghosts has nothing
    // to cut into.
    // A cut that reaches a mesh body is refused naming it: passing through
    // it as if it were not there would leave the scan whole, a cut that
    // quietly did nothing to what it crossed.
    {
      glm::dvec3 pmin, pmax;
      shape.GetBoundingBox(pmin, pmax);
      for (const Body& b : bodies) {
        if (b.reference || !b.IsMesh())
          continue;
        glm::dvec3 bmin, bmax;
        BodyBounds(b, bmin, bmax);
        if (BoxesOverlap(pmin, pmax, bmin, bmax)) {
          Fail(error, MeshBodyRefusal(b, "a Cut"));
          return false;
        }
      }
    }
    const bool anySolid =
        std::any_of(bodies.begin(), bodies.end(),
                    [](const Body& b) { return !b.reference && !b.IsMesh(); });
    if (!anySolid) {
      Fail(error, bodies.empty()
                      ? "cut with no bodies — nothing exists yet to cut into "
                        "(did an earlier feature fail?)"
                      : "cut with only reference bodies — a derived ghost is "
                        "not cut into (set reference: false to make it this "
                        "part's body)");
      return false;
    }
    double volBefore = 0.0;
    for (const auto& body : bodies) {
      if (!body.reference)
        volBefore += body.shape.Volume();
    }
    // Every body's cut is built and CHECKED before any is kept: a refusal
    // leaves the bodies exactly as they were, which is what a broken feature
    // contributing nothing means.
    std::vector<std::pair<CADShape, ElementMap>> cuts(bodies.size());
    std::string retried;  // the fuzzy retries this cut needed, if any
    bool removed = false; // a body kept the cut: it took material
    // A body the tool's box does not reach keeps what it was, as one the
    // boolean found untouched does below, without the boolean, its check and
    // the classification after it: a 5 mm hole drilled in one of thirty
    // liners cut all thirty, 0.8 s a hole. The conservative boxes hold each
    // shape and its tolerances, so a tool that reaches a body, even to touch
    // it, overlaps its box.
    glm::dvec3 toolMin, toolMax;
    shape.GetBoundingBox(toolMin, toolMax);
    for (size_t i = 0; i < bodies.size(); i++) {
      Body& body = bodies[i];
      if (body.reference || body.IsMesh())
        continue;
      {
        glm::dvec3 bmin, bmax;
        body.shape.GetBoundingBox(bmin, bmax);
        const glm::dvec3 pad(10.0 * Precision::Confusion());
        if (!BoxesOverlap(toolMin - pad, toolMax + pad, bmin, bmax))
          continue;
      }
      CheckedBoolean cut =
          CheckedBooleanNamed(name, BooleanOp::Subtract, body.name, body.shape,
                              body.elementMap, shape, shapeMap, ownerId);
      if (!cut.refusal.empty()) {
        Fail(error, std::move(cut.refusal));
        return false;
      }
      if (!cut.shape.IsValid())
        continue;
      // A body the tool only TOUCHED keeps what it was. The boolean still
      // imprints the tool's outline where they meet -- a face split in two
      // and renamed -- and a cut that removes nothing must leave the model
      // exactly as it found it.
      if (VolumeUnchanged(body.shape.Volume(), cut.shape.Volume()) &&
          cut.shape.SolidCount() == body.shape.SolidCount() &&
          !LeftAFace(body.shape, cut.shape, TopAbs_IN))
        continue;
      if (cut.fuzzy > 0.0)
        retried += (retried.empty() ? "" : "; ") + cut.warning;
      cuts[i] = {std::move(cut.shape), std::move(cut.map)};
      removed = true;
    }
    for (size_t i = 0; i < bodies.size(); i++) {
      if (!cuts[i].first.IsValid())
        continue;
      bodies[i].shape = std::move(cuts[i].first);
      bodies[i].elementMap = std::move(cuts[i].second); // propagated (T5)
    }
    // Drop bodies the cut fully consumed.
    bodies.erase(std::remove_if(bodies.begin(), bodies.end(),
                                [](const Body& b) {
                                  return !b.IsMesh() &&
                                         (!b.shape.IsValid() ||
                                          b.shape.Volume() < 1e-9);
                                }),
                 bodies.end());
    double volAfter = 0.0;
    for (const auto& body : bodies) {
      if (!body.reference)
        volAfter += body.shape.Volume();
    }
    if (warning && volBefore > 1e-9 && volAfter < 1e-9) {
      // EVERYTHING went. A cut may legitimately consume one body of several
      // -- that is what the erase above is for -- but a cut that leaves the
      // part with nothing is either a tool the wrong way round or a kernel
      // boolean that failed and returned an empty solid, and neither said a
      // word before this. Downstream you get "no bodies" from
      // mass_properties with no clue which feature did it, which cost two
      // rounds of bisecting a twelve-groove helix chain by hand
      // (docs/modeling/README.md#features).
      *warning = "this cut consumed EVERY body — nothing is left of the "
                 "part. A tool that swallows the whole model is usually one "
                 "the wrong way round, or a boolean the kernel could not do";
    } else if (warning && !removed) {
      *warning = "cut removed no material — the tool profile does not "
                 "intersect any body (check the sketch plane orientation and "
                 "position)";
    } else if (warning && !retried.empty()) {
      *warning = std::move(retried);
    }
    return true;
  }
  }
  return false;
}

bool ApplyBodyModeReporting(std::vector<Body>& bodies, CADShape shape,
                            ElementMap shapeMap, ExtrudeMode mode,
                            Feature& owner) {
  std::string warning, error;
  const bool ok = ApplyBodyMode(bodies, std::move(shape), std::move(shapeMap),
                                mode, owner.GetName(), owner.GetMaterial(),
                                owner.GetId(), &warning, &error);
  if (!warning.empty()) {
    owner.SetWarning(warning);
  }
  if (!ok) {
    owner.SetError(error.empty() ? "body operation failed" : error);
  }
  return ok;
}

namespace {
std::vector<std::pair<CADShape, ElementMap>>
AsFusedApart(std::vector<std::pair<CADShape, ElementMap>> instances);
std::vector<std::pair<CADShape, ElementMap>>
FuseAll(std::vector<std::pair<CADShape, ElementMap>> instances,
        const std::string& name, uint64_t ownerId, std::string* error,
        std::string* warning);
} // namespace

bool FuseInstancesReplacingSource(
    std::vector<Body>& bodies, uint64_t sourceId,
    std::vector<std::pair<CADShape, ElementMap>> instances,
    const std::string& name, const std::string& material, uint64_t ownerId,
    std::string* error, std::string* warning) {
  if (instances.empty()) {
    Fail(error, "pattern produced no instances");
    return false;
  }
  const bool hasSource =
      std::any_of(bodies.begin(), bodies.end(),
                  [&](const Body& b) { return b.createdBy == sourceId; });
  if (!hasSource) {
    Fail(error, "source body (feature " + std::to_string(sourceId) +
                    ") not found — did the source feature fail?");
    return false;
  }

  // Instances whose boxes reach no other's are each a body as they are: a
  // union of shapes apart changes none of them, so there is nothing to fuse
  // and no name to carry through a fuse. Fused one by one, each union copied,
  // integrated and checked the whole body grown so far: a grid of 128 pins
  // was quadratic in them
  // (docs/performance/README.md#booleans-on-a-growing-body).
  std::vector<std::pair<CADShape, ElementMap>> pieces;
  if (
      const std::vector<Bnd_Box> boxes =
          [&] {
            std::vector<Bnd_Box> out;
            for (const auto& [shape, map] : instances) {
              out.push_back(BoxOf(shape));
              out.back().Enlarge(10.0 * Precision::Confusion());
            }
            return out;
          }();
      std::none_of(boxes.begin(), boxes.end(),
                   [](const Bnd_Box& b) { return b.IsVoid(); }) &&
      [&] {
        // Sorted by their boxes' low x, each against those that start
        // before it ends: n log n for a row, n^2 only for a pile.
        std::vector<std::pair<double, size_t>> byX;
        for (size_t i = 0; i < boxes.size(); i++)
          byX.emplace_back(boxes[i].CornerMin().X(), i);
        std::sort(byX.begin(), byX.end());
        for (size_t a = 0; a < byX.size(); a++) {
          const double xHi = boxes[byX[a].second].CornerMax().X();
          for (size_t b = a + 1; b < byX.size() && byX[b].first <= xHi; b++)
            if (!boxes[byX[a].second].IsOut(boxes[byX[b].second]))
              return false;
        }
        return true;
      }())
    pieces = AsFusedApart(std::move(instances));
  else
    pieces = FuseAll(std::move(instances), name, ownerId, error, warning);
  if (pieces.empty())
    return false; // FuseAll said why
  // A pattern of a ghost is ghosts: an envelope repeated is still drawn on,
  // never weighed, exported or cut by (docs/modeling/derived.md).
  const bool ghost =
      std::all_of(bodies.begin(), bodies.end(), [&](const Body& b) {
        return b.createdBy != sourceId || b.reference;
      });

  // Replace the seed body(ies) with the pattern's solids.
  bodies.erase(
      std::remove_if(bodies.begin(), bodies.end(),
                     [&](const Body& b) { return b.createdBy == sourceId; }),
      bodies.end());
  for (size_t i = 0; i < pieces.size(); i++) {
    std::string bodyName =
        pieces.size() > 1 ? name + " " + std::to_string(i + 1) : name;
    bodies.push_back(
        {std::move(bodyName), std::move(pieces[i].first), material, ownerId});
    bodies.back().elementMap = std::move(pieces[i].second);
    bodies.back().reference = ghost;
  }
  return true;
}

namespace {
// Instances whose boxes meet no other's, as the fuse one by one leaves them,
// without a boolean: the bodies in its order, which is the numbering every
// saved reference cites (each union put the instance it added first, the
// first two in their own order), and each name as it made them. A union of
// shapes apart keeps every name, and its result's names are then made
// unique across the whole shape (topo::ApplyFinishNames): a pattern of a
// pattern repeats "#1", and the fuse made the later one "#1.1". The same
// passes run here, on a compound in the fuse's order at each step.
std::vector<std::pair<CADShape, ElementMap>>
AsFusedApart(std::vector<std::pair<CADShape, ElementMap>> instances) {
  const size_t n = instances.size();
  struct Counted {
    int faces = 0, edges = 0;
  };
  std::vector<Counted> counts(n);
  for (size_t i = 0; i < n; i++) {
    // Each its own topology, as each piece of a fuse was: a copy is the
    // seed's moved, and a kernel call that writes p-curves onto its argument
    // must not write them onto every sibling.
    instances[i].first = CADShape(
        BRepBuilderAPI_Copy(instances[i].first.GetShape(), false, false)
            .Shape());
    TopTools_IndexedMapOfShape f, e;
    TopExp::MapShapes(instances[i].first.GetShape(), TopAbs_FACE, f);
    TopExp::MapShapes(instances[i].first.GetShape(), TopAbs_EDGE, e);
    counts[i] = {f.Extent(), e.Extent()};
    // What a split hands back: faces and edges, never aliases.
    instances[i].second.edgeAliases.clear();
  }
  // Every name so far, faces and edges apart: a copy whose names meet none
  // of them, and whose own fallback names are all there, changes nothing in
  // the whole and needs no pass over it (a plain pattern; a pattern of a
  // pattern repeats names and takes the passes).
  std::unordered_set<std::string> faceNames, edgeNames;
  const auto note = [&](const ElementMap& m) {
    for (const auto& [k, name] : m.names)
      faceNames.insert(name);
    for (const auto& [k, name] : m.edgeNames)
      edgeNames.insert(name);
  };
  std::vector<size_t> order{0};
  for (size_t t = 1; t < n; t++) {
    if (t == 1)
      order.push_back(1);
    else
      order.insert(order.begin(), t);
    if (t >= 2) {
      ElementMap alone = instances[t].second;
      topo::ApplyFallbackPasses(instances[t].first, alone);
      bool clear =
          alone.names.size() == instances[t].second.names.size() &&
          alone.edgeNames.size() == instances[t].second.edgeNames.size();
      for (const auto& [k, name] : alone.names)
        clear = clear && !faceNames.contains(name);
      for (const auto& [k, name] : alone.edgeNames)
        clear = clear && !edgeNames.contains(name);
      if (clear) {
        note(alone);
        continue;
      }
    }
    TopoDS_Compound whole;
    BRep_Builder bb;
    bb.MakeCompound(whole);
    ElementMap map;
    int faceAt = 0, edgeAt = 0;
    for (size_t i : order) {
      bb.Add(whole, instances[i].first.GetShape());
      for (const auto& [k, name] : instances[i].second.names)
        map.names[faceAt + k] = name;
      for (const auto& [k, name] : instances[i].second.edgeNames)
        map.edgeNames[edgeAt + k] = name;
      faceAt += counts[i].faces;
      edgeAt += counts[i].edges;
    }
    topo::ApplyFinishNames(CADShape(whole), map);
    faceAt = edgeAt = 0;
    for (size_t i : order) {
      ElementMap& own = instances[i].second;
      own.names.clear();
      own.edgeNames.clear();
      for (auto it = map.names.lower_bound(faceAt);
           it != map.names.end() && it->first < faceAt + counts[i].faces; ++it)
        own.names[it->first - faceAt] = it->second;
      for (auto it = map.edgeNames.lower_bound(edgeAt);
           it != map.edgeNames.end() && it->first < edgeAt + counts[i].edges;
           ++it)
        own.edgeNames[it->first - edgeAt] = it->second;
      faceAt += counts[i].faces;
      edgeAt += counts[i].edges;
    }
    faceNames.clear();
    edgeNames.clear();
    for (size_t i : order)
      note(instances[i].second);
  }
  std::vector<std::pair<CADShape, ElementMap>> out;
  out.reserve(n);
  for (size_t i : order)
    out.push_back(std::move(instances[i]));
  return out;
}

// Every instance fused into one shape, then split back into its connected
// solids, each with its names; empty with `error` set when a fuse failed or
// was refused.
std::vector<std::pair<CADShape, ElementMap>>
FuseAll(std::vector<std::pair<CADShape, ElementMap>> instances,
        const std::string& name, uint64_t ownerId, std::string* error,
        std::string* warning) {
  // Fuse all instances, then split back into connected solids. The union runs
  // through the naming boolean so each instance's names survive it: a face of
  // the fourth bar of a grate is then as referenceable as one of the first,
  // which is what makes a patterned body pickable at all.
  CADShape fused = std::move(instances[0].first);
  ElementMap fusedMap = std::move(instances[0].second);
  for (size_t i = 1; i < instances.size(); i++) {
    CheckedBoolean next =
        CheckedBooleanNamed(name, BooleanOp::Union, name, fused, fusedMap,
                            instances[i].first, instances[i].second, ownerId);
    if (!next.refusal.empty()) {
      Fail(error,
           "pattern instance " + std::to_string(i + 1) + ": " + next.refusal);
      return {};
    }
    if (!next.shape.IsValid()) {
      Fail(error, "fusing pattern instance " + std::to_string(i + 1) +
                      " failed" +
                      (next.error.empty() ? std::string{} : ": " + next.error));
      return {};
    }
    if (warning != nullptr && next.fuzzy > 0.0)
      *warning = std::move(next.warning);
    fused = std::move(next.shape);
    fusedMap = std::move(next.map);
  }
  std::vector<std::pair<CADShape, ElementMap>> out;
  for (CADShape& solid : fused.SplitSolids()) {
    // The pieces of the split share their faces with the shape they came out
    // of, so each one's names are a lookup, not a second history pass.
    ElementMap pieceMap;
    topo::NamesOfSubShape(fused, fusedMap, solid, pieceMap);
    out.emplace_back(std::move(solid), std::move(pieceMap));
  }
  return out;
}
} // namespace
