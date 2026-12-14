// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/DatumFrame.h"

#include "cad/CADKernel.h"
#include "core/Configuration.h"
#include "core/Document.h"
#include "core/FrameMath.h"
#include "core/features/DatumAxisFeature.h"
#include "core/features/DatumPlaneFeature.h"
#include "core/features/FrameFeature.h"
#include "core/features/TemplateFeature.h"

#include <cmath>
#include <stdexcept>
#include <string>

namespace datumframe {

bool IsAnchor(const Feature& f) {
  return dynamic_cast<const FrameFeature*>(&f) != nullptr ||
         dynamic_cast<const DatumPlaneFeature*>(&f) != nullptr ||
         dynamic_cast<const DatumAxisFeature*>(&f) != nullptr;
}

namespace {

glm::dmat4 Columns(const glm::dvec3& x, const glm::dvec3& z,
                   const glm::dvec3& origin) {
  const glm::dvec3 zz = glm::normalize(z);
  const glm::dvec3 xx = glm::normalize(x - glm::dot(x, zz) * zz);
  const glm::dvec3 yy = glm::cross(zz, xx);
  glm::dmat4 m(1.0);
  m[0] = glm::dvec4(xx, 0.0);
  m[1] = glm::dvec4(yy, 0.0);
  m[2] = glm::dvec4(zz, 0.0);
  m[3] = glm::dvec4(origin, 1.0);
  return m;
}

} // namespace

glm::dmat4 Matrix(const Feature& f) {
  if (const auto* fr = dynamic_cast<const FrameFeature*>(&f))
    return fr->Matrix();
  if (const auto* dp = dynamic_cast<const DatumPlaneFeature*>(&f)) {
    const SketchPlane& p = dp->OutputPlane();
    return Columns(p.GetUAxis(), p.GetNormal(), p.GetOrigin());
  }
  if (const auto* da = dynamic_cast<const DatumAxisFeature*>(&f)) {
    const glm::dvec3 z = da->Direction();
    const glm::dvec3 x =
        std::abs(z.x) < 0.9 ? glm::dvec3(1, 0, 0) : glm::dvec3(0, 1, 0);
    return Columns(x, z, da->Origin());
  }
  return glm::dmat4(1.0);
}

const char* KindLabel(const Feature& f) {
  if (dynamic_cast<const DatumPlaneFeature*>(&f) != nullptr)
    return "datum plane";
  if (dynamic_cast<const DatumAxisFeature*>(&f) != nullptr)
    return "datum axis";
  return "frame";
}

namespace {

std::string Quoted(const std::string& s) { return "'" + s + "'"; }

// The {instance, name} form.
const Feature* FindPublished(const Document& part, const nlohmann::json& v) {
  for (auto it = v.begin(); it != v.end(); ++it)
    if (it.key() != "instance" && it.key() != "name")
      throw std::runtime_error("a published frame is {instance, name}: the "
                               "Template instance (id or name) and the "
                               "template's name for its Frame; unknown key '" +
                               it.key() + "'");
  if (!v.contains("instance") || !v.contains("name") ||
      !v.at("name").is_string() ||
      !((v.at("instance").is_number_integer() &&
         v.at("instance").get<int64_t>() > 0) ||
        v.at("instance").is_string()))
    throw std::runtime_error("a published frame is {instance: <id or name of "
                             "a Template instance>, name: <its Frame's "
                             "name>}");
  const nlohmann::json& iv = v.at("instance");
  const TemplateFeature* inst = nullptr;
  std::string instances;
  int named = 0;
  for (const auto& f : part.GetFeatures()) {
    const auto* t = dynamic_cast<const TemplateFeature*>(f.get());
    if (t == nullptr)
      continue;
    instances += (instances.empty() ? "" : ", ") + std::to_string(t->GetId()) +
                 " " + Quoted(t->GetName());
    if ((iv.is_number_integer() && t->GetId() == iv.get<uint64_t>()) ||
        (iv.is_string() && t->GetName() == iv.get<std::string>())) {
      inst = inst == nullptr ? t : inst;
      named++;
    }
  }
  if (named > 1)
    throw std::runtime_error(std::to_string(named) +
                             " Template instances are named " + iv.dump() +
                             ": pass the instance's id");
  if (inst == nullptr)
    throw std::runtime_error("no Template instance " + iv.dump() +
                             " in this part (" +
                             (instances.empty() ? std::string("it has none")
                                                : "it has " + instances) +
                             ")");
  if (inst->IsSuppressed())
    throw std::runtime_error("Template instance " + Quoted(inst->GetName()) +
                             " is suppressed, and publishes nothing");
  if (!inst->GetError().empty())
    throw std::runtime_error("Template instance " + Quoted(inst->GetName()) +
                             " did not build (" + inst->GetError() +
                             "), and publishes nothing");
  const std::string want = v.at("name").get<std::string>();
  std::string names;
  for (const FrameFeature* fr : inst->PublishedFrames()) {
    if (fr->GetName() == want)
      return fr;
    names += (names.empty() ? "" : ", ") + Quoted(fr->GetName());
  }
  throw std::runtime_error(
      "Template instance " + Quoted(inst->GetName()) + " publishes no Frame " +
      Quoted(want) + " (" +
      (names.empty() ? std::string("it publishes none: a template publishes "
                                   "the Frames saved in it")
                     : "it publishes " + names) +
      ")");
}

} // namespace

const Feature* Find(const Document& part, const nlohmann::json& v,
                    std::string& listing, bool published) {
  if (published && v.is_object())
    return FindPublished(part, v);
  const Feature* hit = nullptr;
  std::string named; // the ids of every anchor called `v`
  int nNamed = 0;
  listing.clear();
  const auto consider = [&](const Feature& f, const TemplateFeature* owner) {
    if (v.is_number_integer() && f.GetId() == v.get<uint64_t>())
      hit = &f;
    if (v.is_string() && f.GetName() == v.get<std::string>()) {
      if (!hit)
        hit = &f;
      named += (nNamed++ ? ", " : "") + std::to_string(f.GetId());
    }
    if (!listing.empty())
      listing += ", ";
    listing += std::to_string(f.GetId()) + " (" + f.GetName() +
               (owner ? " in " + Quoted(owner->GetName()) : std::string()) +
               ", " + KindLabel(f) + ")";
  };
  for (const auto& f : part.GetFeatures()) {
    if (published)
      if (const auto* t = dynamic_cast<const TemplateFeature*>(f.get()))
        for (const FrameFeature* fr : t->PublishedFrames())
          consider(*fr, t);
    if (IsAnchor(*f))
      consider(*f, nullptr);
  }
  // A name names one anchor (docs/scripting/rpc.md#a-name-names-one-thing).
  if (nNamed > 1)
    throw std::runtime_error(
        std::to_string(nNamed) + " frames are named '" + v.get<std::string>() +
        "' (ids " + named + "), so the name does not say which: pass the id" +
        (published ? std::string(", or {instance, name} for one a Template "
                                 "instance publishes")
                   : std::string()));
  return hit;
}

const Feature* FindById(const Document& part, uint64_t id) {
  if (const Feature* f = part.FindFeatureById(id))
    return IsAnchor(*f) ? f : nullptr;
  for (const auto& f : part.GetFeatures())
    if (const auto* t = dynamic_cast<const TemplateFeature*>(f.get()))
      for (const FrameFeature* fr : t->PublishedFrames())
        if (fr->GetId() == id)
          return fr;
  return nullptr;
}

std::vector<const Feature*> Frames(const Document& part) {
  std::vector<const Feature*> out;
  for (const auto& f : part.GetFeatures()) {
    if (f->IsSuppressed())
      continue;
    if (const auto* t = dynamic_cast<const TemplateFeature*>(f.get()))
      for (const FrameFeature* fr : t->PublishedFrames())
        out.push_back(fr);
    if (dynamic_cast<const FrameFeature*>(f.get()) != nullptr)
      out.push_back(f.get());
  }
  return out;
}

std::string WhyNotPublished(const Document& part, uint64_t id) {
  for (const auto& f : part.GetFeatures()) {
    const auto* t = dynamic_cast<const TemplateFeature*>(f.get());
    if (t == nullptr)
      continue;
    bool owns = false;
    t->VisitOwnedIds([&](uint64_t o) { owns = owns || o == id; });
    if (!owns)
      continue;
    if (t->IsSuppressed())
      return "Template instance " + Quoted(t->GetName()) +
             ", which publishes it, is suppressed";
    if (!t->GetError().empty())
      return "Template instance " + Quoted(t->GetName()) +
             ", which publishes it, did not build: " + t->GetError();
    return "Template instance " + Quoted(t->GetName()) +
           " owns it, but it is no Frame the instance publishes";
  }
  return {};
}

std::string WhyNotPublished(const RegenContext& ctx, uint64_t id) {
  for (size_t i = 0; i < ctx.currentIndex && i < ctx.features.size(); i++) {
    const auto* t = dynamic_cast<const TemplateFeature*>(ctx.features[i].get());
    if (t == nullptr)
      continue;
    bool owns = false;
    t->VisitOwnedIds([&](uint64_t o) { owns = owns || o == id; });
    if (!owns)
      continue;
    const bool off =
        (t->IsSuppressed() || (ctx.configuration != nullptr &&
                               ctx.configuration->Suppresses(t->GetId()))) &&
        !(ctx.configuration != nullptr &&
          ctx.configuration->Unsuppresses(t->GetId()));
    if (off)
      return "Template instance " + Quoted(t->GetName()) +
             ", which publishes it, is suppressed";
    if (!t->GetError().empty())
      return "Template instance " + Quoted(t->GetName()) +
             ", which publishes it, did not build: " + t->GetError();
    return "Template instance " + Quoted(t->GetName()) +
           " owns it, but it is no Frame the instance publishes";
  }
  return {};
}

const Feature* Publisher(const Document& part, uint64_t id) {
  for (const auto& f : part.GetFeatures())
    if (const auto* t = dynamic_cast<const TemplateFeature*>(f.get()))
      for (const FrameFeature* fr : t->PublishedFrames())
        if (fr->GetId() == id)
          return t;
  return nullptr;
}

std::string DisplayName(const Document& part, uint64_t id) {
  if (const Feature* t = Publisher(part, id))
    if (const Feature* fr = FindById(part, id))
      return t->GetName() + " / " + fr->GetName();
  if (const Feature* f = FindById(part, id))
    return f->GetName();
  return {};
}

std::vector<Unpublished> UnpublishedFrames(const Document& part) {
  std::vector<Unpublished> out;
  for (size_t i = 0; i < part.FeatureCount(); i++) {
    const auto* t = dynamic_cast<const TemplateFeature*>(part.GetFeature(i));
    if (t == nullptr)
      continue;
    const bool off = part.EffectiveSuppressed(i);
    if (!off && t->GetError().empty())
      continue;
    Unpublished u;
    u.instance = t->GetId();
    u.instanceName = t->GetName();
    for (const nlohmann::json& row : t->ExpandedRows())
      if (row.value("type", std::string{}) == "Frame")
        u.frames.push_back(row.value("name", std::string{}));
    if (u.frames.empty())
      continue;
    // The same words the {instance, name} form refuses with.
    u.why = off ? "Template instance " + Quoted(t->GetName()) +
                      " is suppressed, and publishes nothing"
                : "Template instance " + Quoted(t->GetName()) +
                      " did not build (" + t->GetError() +
                      "), and publishes nothing";
    out.push_back(std::move(u));
  }
  return out;
}

std::optional<glm::dmat4> JointFaceFrame(const CADShape& shape, int faceIndex,
                                         bool* planar) {
  glm::dvec3 origin, primary, xHint;
  const bool plane = shape.FacePlane(faceIndex, origin, primary, xHint);
  if (planar)
    *planar = plane;
  if (!plane && !shape.FaceAxis(faceIndex, origin, primary, xHint))
    return std::nullopt;
  const glm::dvec3 z = glm::normalize(primary);
  if (plane)
    origin = glm::dot(origin, z) * z;
  else if (shape.FaceIsCylinder(faceIndex))
    origin = origin - glm::dot(origin, z) * z;
  return frame::Build(origin, xHint, primary);
}

} // namespace datumframe
