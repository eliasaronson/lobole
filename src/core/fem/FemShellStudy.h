// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

// A study's body solved as a shell (docs/simulation/README.md#shell-studies):
// the simulation's geometry step names the faces of one side of a wall and
// its thickness (SimGeometry::shells), the plan carries them
// (StudyBodyPlan::shell), the mesh is those faces' triangles moved to the
// mid-surface, and the solve is fem::shell's. Its loads and supports are
// the study's own, on faces as everywhere: a face of the wall's picked or
// other side holds or loads the shell under it, a rim face the shell's
// edge along it.

#include "core/fem/FemShell.h"
#include "core/fem/FemSolver.h"
#include "core/fem/SimDocument.h"

#include <TopoDS_Shape.hxx>

#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

class Document;

namespace fem {

struct ShellPlan {
  std::vector<int> faces;        // the picked faces, in the body
  std::vector<double> thickness; // mm, one a face
  // Each face's laminate (an index into `layups`), -1 for an isotropic
  // wall of the body's material (docs/simulation/README.md#laminates).
  std::vector<int> faceLayup;
  std::vector<Layup> layups;
  // The solid bodies tied to this shell (docs/simulation/README.md
  // #a-shell-tied-to-a-solid), their indices in the part.
  std::vector<int> tied;
  double modelledVolumeMm3 = 0.0;
  double bodyVolumeMm3 = 0.0;
  std::vector<StudyBodyResult::Shell::LeftOut> leftOut;
  double meanWallMm = 0.0; // the picked faces' walls' mean by area
  // Under each picked face, the share of its area over solid more than
  // half again its wall (a filled trailing edge, a root), and the volume
  // of that fill past the walls (mm^3): material the model leaves out
  // that no left-out face names.
  std::vector<double> overFill;
  double filledVolumeMm3 = 0.0;
  // The body's fill meshed as tet10 and tied (ShellRegion::fill,
  // docs/simulation/README.md#a-fill-in-the-same-body): the body less a
  // slab under each picked face (its wall and a fifth more, so a wall a
  // little off its measure leaves no sliver), `slabs` what its nodes are
  // tied where they touch, and its volume (mm^3).
  bool fill = false;
  TopoDS_Shape fillShape, slabs;
  double fillVolumeMm3 = 0.0;
};

struct ShellJob {
  shell::Model model;
  std::vector<shell::Hold> holds;
  // Each support's held nodes, for its reaction.
  struct Support {
    uint64_t id = 0;
    LoadType type = LoadType::Fixed;
    std::vector<int> nodes;
  };
  std::vector<Support> supports;
  std::vector<shell::Case> cases; // one, or the study's cases in order
  // The drawn mesh (StudyJobBody::mesh): its node k is shell node
  // displayOf[k].first, or the middle of the two when they differ.
  std::vector<std::pair<int, int>> displayOf;
  // Each section's laminate (an index into report.laminates), -1 for an
  // isotropic wall.
  std::vector<int> sectionLaminate;
  // A node split where walls of different thickness meet: its copies (the
  // thinner walls', each tied to it).
  std::map<int, std::vector<int>> copies;
  // The solid bodies tied to the shell (their indices in the part), and the
  // shell body's shape, which a solid's surface nodes are tied where they
  // touch (docs/simulation/README.md#a-shell-tied-to-a-solid).
  std::vector<int> tiedBodies;
  TopoDS_Shape shape;
  StudyBodyResult::Shell report;
  // The body's fill as a solid of its own (ShellPlan::fill): its tet10
  // mesh, supports and loads, numbered in the model from the shell's last
  // node and drawn beside the shell's triangles, and the walls' slabs.
  std::shared_ptr<StudyJobBody> fill;
  TopoDS_Shape fillTouch;
  // Each of the fill's faces' face of the body, -1 for a face the cut made
  // against a wall's slab: what the fill is tied by.
  std::vector<int> fillFaceOf;
};

// Why `study` cannot be solved with a shell body, naming what is accepted;
// empty when it can: a static or modal study, solved in-house, linear, with
// fixed supports, forces and pressures on whole faces.
[[nodiscard]] std::string ShellStudyRefusal(const Study& study);

// The geometry step's shells resolved on `part` (the analysis part): each
// region's body, faces and wall. Refused when a face does not resolve, the
// faces lie on more than one body, a stated wall is not the body's (more
// than a tenth off what is measured across a face), or the faces model
// less than half the body.
struct ResolvedShell {
  int bodyIndex = -1;
  std::vector<size_t> regions; // the geometry step's shells it merges
  ShellPlan plan;
};

// Why `layup` is not a laminate: a ply naming a material it does not
// state, a modulus or thickness not positive, an unstable nu12, strengths
// not all five; empty when it is one (or has no plies).
[[nodiscard]] std::string LayupRefusal(const Layup& layup);
// The shell section of a laminate (LayupRefusal empty), in solver units.
shell::Section SectionOfLayup(const Layup& layup);
bool ResolveShells(const Document& part, const SimGeometry& geometry,
                   std::vector<ResolvedShell>& out, std::string* error);

// What a body the geometry step LAYS UP weighs as built
// (docs/simulation/README.md#laid-up-mass): each picked face's area times its
// laminate's mass per area (an isotropic face's, its wall times the body's
// density), plus the body's volume the faces do not model at its density.
// Only bodies with a laminate on a face; one whose mass is an override
// (mass_g) keeps it. `densityKgM3` is the body's effective density (0 =
// unknown: then only a body every face of which is laid up and whose
// faces model all of it is weighed). Refused as ResolveShells refuses.
struct LaidUpMass {
  int bodyIndex = -1;
  double massG = 0.0;
  double laminateAreaMm2 = 0.0; // the laid-up faces' area
};
bool LaidUpMasses(const Document& part, const SimGeometry& geometry,
                  const std::vector<double>& densityKgM3,
                  std::vector<LaidUpMass>& out, std::string* error);

// The plan's bodies the geometry step models as shells, marked
// (StudyBodyPlan::shell); refused as ShellStudyRefusal and ResolveShells
// refuse, and for a symmetry cut, a bonded group or a contact beside one.
bool PlanSimShells(const Document& part, const SimGeometry& geometry,
                   const Study& study, StudyPlan& plan, std::string* error);

// The shell body's mesh, model, supports and loads (MeshPlannedStudy's
// counterpart for a body with `bp.shell`).
bool MeshShellBody(const StudyPlan& plan, const StudyBodyPlan& bp,
                   StudyJobBody& jb, std::string* error);

// The shell body solved: static (every case) or modal, its fields on the
// drawn mesh (SolvePreparedStudy's counterpart).
bool SolveShellBody(const StudyJobInput& in, StudyJobBody& jb,
                    StudyBodyResult& sbr, StudyRuntime& rt,
                    const SolveOptions& options, std::string* error);

// The shell body and the solid bodies tied to it solved as one static
// system: each solid meshed as tet10 with its own supports and face loads,
// every node of its surface that touches the shell body tied to the
// nearest shell node as a rigid link (the shell's rotations reach the
// solid). Fills `sbr` as SolveShellBody does and one result a solid, in
// `solids`' order.
bool SolveTiedShell(const StudyJobInput& in, StudyJobBody& jb,
                    const std::vector<StudyJobBody*>& solids,
                    StudyBodyResult& sbr,
                    std::vector<StudyBodyResult>& solidResults,
                    StudyRuntime& rt, const SolveOptions& options,
                    std::string* error);

} // namespace fem
