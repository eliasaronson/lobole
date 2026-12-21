// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// A requirement's detail, read by its kind
// (docs/scripting/rpc.md#a-requirements-detail): what each measure kind
// writes, read back strictly into its struct, so a key a measure writes that
// its struct lacks throws rather than reaching a caller untyped. A file of
// its own because the detail nests most of the measuring methods' answers:
// their encoders and decoders are instantiated here once, and the files that
// answer a row (RemoteRequirements.cpp) take them from here
// (RequirementDetail.h's extern templates).
#include "core/Requirements.h"
#include "remote/AnswerReadBack.h"
#include "remote/RequirementDetail.h"

#include <stdexcept>
#include <string_view>

using json = nlohmann::json;

namespace remote {

using Detail = RequirementDetail;

namespace {

template <class T> Detail ReadDetail(const json& d) {
  return Detail{ReadBackStrict<T>(d, "requirement detail")};
}

// The kinds with more than one shape tell them apart by a key of their own.
Detail ReadStudyProbeDetail(const json& d) {
  return d.contains("readings") ? ReadDetail<ReqStudyProbeReadings>(d)
                                : ReadDetail<ReqStudyProbeFace>(d);
}
Detail ReadSealDetail(const json& d) {
  return d.contains("why") ? ReadDetail<ReqSealNone>(d)
                           : ReadDetail<ReqSeal>(d);
}
Detail ReadSightDetail(const json& d) {
  return d.contains("samples") && d.at("samples").is_object()
             ? ReadDetail<LineOfSightAnswer>(d)
             : ReadDetail<ReqLineOfSightOverStudy>(d);
}

// Every measure kind's detail: its reader, and the empty value of each
// struct it may answer (what the test drives each reader with). A kind with
// no reader writes no detail.
struct DetailKind {
  std::string_view kind;
  Detail (*read)(const json&);
  std::vector<Detail> (*shapes)();
};

template <class... T> std::vector<Detail> Shapes() { return {Detail{T{}}...}; }

constexpr DetailKind kDetailKinds[] = {
    {"study_probe", ReadStudyProbeDetail,
     Shapes<ReqStudyProbeFace, ReqStudyProbeReadings>},
    {"flexure", ReadDetail<ReqFlexure>, Shapes<ReqFlexure>},
    {"study_result", ReadDetail<ReqStudyResult>, Shapes<ReqStudyResult>},
    {"clearance", ReadDetail<ReqClearance>, Shapes<ReqClearance>},
    {"contact", ReadDetail<ReqContact>, Shapes<ReqContact>},
    {"seal", ReadSealDetail, Shapes<ReqSeal, ReqSealNone>},
    {"insertion", ReadDetail<InsertionAnswer>, Shapes<InsertionAnswer>},
    {"assembly_sequence", ReadDetail<SequenceAnswer>, Shapes<SequenceAnswer>},
    {"mass", nullptr, Shapes<>},
    {"centre_of_mass", nullptr, Shapes<>},
    {"moment_of_inertia", nullptr, Shapes<>},
    {"volume", nullptr, Shapes<>},
    {"body_count", nullptr, Shapes<>},
    {"bbox", nullptr, Shapes<>},
    {"fit_class", ReadDetail<ReqFitClass>, Shapes<ReqFitClass>},
    {"check_fits", ReadDetail<ReqCheckFits>, Shapes<ReqCheckFits>},
    {"check_seat", ReadDetail<ReqCheckSeat>, Shapes<ReqCheckSeat>},
    {"bearing_bore", ReadDetail<ReqBearingBore>, Shapes<ReqBearingBore>},
    {"section_area", ReadDetail<ReqSectionArea>, Shapes<ReqSectionArea>},
    {"check_fasteners", ReadDetail<ReqCheckFasteners>,
     Shapes<ReqCheckFasteners>},
    {"fasteners", ReadDetail<ReqFasteners>, Shapes<ReqFasteners>},
    {"sourced", ReadDetail<ReqSourced>, Shapes<ReqSourced>},
    {"attached", ReadDetail<ReqAttached>, Shapes<ReqAttached>},
    {"check_literals", ReadDetail<ReqCheckLiterals>, Shapes<ReqCheckLiterals>},
    {"motion_clean", ReadDetail<ReqMotionClean>, Shapes<ReqMotionClean>},
    {"follower", ReadDetail<FollowerRelationCore>,
     Shapes<FollowerRelationCore>},
    {"route", ReadDetail<ReqRoute>, Shapes<ReqRoute>},
    {"motion_value", ReadDetail<ReqMotionValue>, Shapes<ReqMotionValue>},
    {"min_radius", ReadDetail<MinRadiusRow>, Shapes<MinRadiusRow>},
    {"stack_up", ReadDetail<ReqStackUp>, Shapes<ReqStackUp>},
    {"contained_in", ReadDetail<ReqContainedIn>, Shapes<ReqContainedIn>},
    {"motion_clearance", ReadDetail<MotionClearanceAnswer>,
     Shapes<MotionClearanceAnswer>},
    {"line_of_sight", ReadSightDetail,
     Shapes<LineOfSightAnswer, ReqLineOfSightOverStudy>},
    {"cam_verify", ReadDetail<ReqCamVerify>, Shapes<ReqCamVerify>},
    {"mate_reaction", ReadDetail<ReqMateReaction>, Shapes<ReqMateReaction>},
    {"expression", ReadDetail<ReqExpression>, Shapes<ReqExpression>},
    {"reported", ReadDetail<ReqReported>, Shapes<ReqReported>},
};

const DetailKind& DetailKindOf(const std::string& kind) {
  for (const DetailKind& k : kDetailKinds)
    if (k.kind == kind)
      return k;
  throw std::logic_error("requirement detail: measure kind '" + kind +
                         "' has no row in kDetailKinds");
}

} // namespace

std::optional<Detail> RequirementDetailOf(const std::string& kind,
                                          const json& detail) {
  const DetailKind& k = DetailKindOf(kind);
  if (detail.is_null() || detail.empty())
    return std::nullopt;
  if (k.read == nullptr)
    throw std::logic_error("requirement detail: a " + kind +
                           " measure writes no detail, and this one has " +
                           detail.dump());
  return k.read(detail);
}

namespace {

// A detail saved in a file, checked as it loads (req::InstallDetailCheck):
// the record of a check made by some build, which this one reads as the
// kind's struct whenever the row is answered. A key no measure writes any
// more, or one it now always writes missing, is data from the file, not
// drift in our code, so it is said as a runtime_error naming the key (the
// reader drops that evidence) instead of the logic_error the answer would
// throw.
void CheckSavedDetail(const std::string& kind, const json& detail) {
  try {
    (void)RequirementDetailOf(kind, detail);
  } catch (const std::logic_error& e) {
    std::string why = e.what();
    constexpr std::string_view kAdvice = ": add the member";
    if (why.ends_with(kAdvice))
      why.resize(why.size() - kAdvice.size());
    throw std::runtime_error("is not what the " + kind + " measure writes (" +
                             why + ")");
  }
}

[[maybe_unused]] const bool kDetailCheckInstalled =
    (req::InstallDetailCheck(&CheckSavedDetail), true);

} // namespace

json readback::RequirementDetail(const std::string& kind, const json& detail) {
  const auto d = RequirementDetailOf(kind, detail);
  return d ? result::Encode(*d) : json(nullptr);
}

std::vector<json> readback::RequirementDetailShapes(const std::string& kind) {
  std::vector<json> out;
  for (const Detail& d : DetailKindOf(kind).shapes())
    out.push_back(result::Encode(d));
  return out;
}

} // namespace remote

template nlohmann::json remote::result::Encode<remote::RequirementDetail>(
    const remote::RequirementDetail&);
template std::string remote::result::TypeText<remote::RequirementDetail>();
