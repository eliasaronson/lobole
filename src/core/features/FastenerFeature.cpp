// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/features/FastenerFeature.h"

#include "core/parts/BoltJoint.h"

#include "cad/CADKernel.h"
#include "common/Logger.h"
#include "core/Document.h"
#include "core/ElementHistory.h"
#include "core/parts/FastenerProfile.h"
#include "core/parts/FastenerTable.h"

#include "core/ThreadStandards.h"

#include <BRepAdaptor_Surface.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>

#include <cmath>
#include <cstdio>
#include <numbers>
#include <sstream>

namespace {

using Dims = std::map<std::string, double>;

// The first of these columns the row actually has. Standards spell the same
// dimension differently — a head is `dk_max` in ISO 4762, `dk` in ISO 7380 and
// `csh_diam` in ISO 10642 — and the alternative to listing the spellings is
// normalising the vendored files, which would end the ability to diff them
// against upstream. Absent rather than zero, so a missing dimension refuses.
std::optional<double> First(const Dims& dims,
                            std::initializer_list<const char*> columns) {
  for (const char* column : columns) {
    const auto it = dims.find(column);
    if (it != dims.end())
      return it->second;
  }
  return std::nullopt;
}

std::string Join(std::initializer_list<const char*> columns) {
  std::string out;
  for (const char* column : columns)
    out += (out.empty() ? "" : "/") + std::string(column);
  return out;
}

// A regular hexagonal prism, `acrossFlats` wide, standing on z = base and
// `height` tall, centred on the z axis.
//
// Built as the intersection of three slabs at 0, 60 and 120 degrees rather
// than from a polygon wire, because the kernel's primitives are what exist and
// three booleans on boxes is less machinery than a wire builder used once. The
// slabs are made over-long in their free direction so the intersection is
// decided by the three widths and nothing else.
CADShape HexPrism(double acrossFlats, double base, double height) {
  const double half = acrossFlats * 0.5;
  const double reach = acrossFlats * 2.0; // comfortably past the corners
  CADShape hex;
  for (int i = 0; i < 3; i++) {
    CADShape slab =
        CADKernel::Instance().CreateBox(glm::dvec3(-half, -reach, base),
                                        glm::dvec3(half, reach, base + height));
    if (!slab.IsValid())
      return {};
    if (i > 0) {
      const double angle =
          static_cast<double>(i) * std::numbers::pi / 3.0; // 60 degrees
      glm::dmat4 rot(1.0);
      rot[0][0] = std::cos(angle);
      rot[0][1] = std::sin(angle);
      rot[1][0] = -std::sin(angle);
      rot[1][1] = std::cos(angle);
      slab = slab.Transformed(rot);
      if (!slab.IsValid())
        return {};
    }
    hex = i == 0 ? std::move(slab) : hex.Intersection(slab);
    if (!hex.IsValid())
      return {};
  }
  return hex;
}

// A hexalobular (torx) recess: ISO 10664's `A` across the lobe tips, `B`
// across the valleys, lobe tip radius `Re`.
//
// Built as the union of a central cylinder of diameter B with six lobe
// cylinders of radius Re, centred on a circle of radius A/2 - Re. That puts
// the tips exactly on diameter A with exactly the standard's tip radius, and
// the valleys exactly on diameter B — the two dimensions a driver is measured
// by. What it does NOT reproduce is the flank between them: the standard joins
// the lobes with a concave arc and this blends them convexly, so the recess is
// very slightly full at the flanks. A driver's contact is at the tips, the
// error is hundredths of a millimetre on every size in the table, and the
// alternative is a wire builder for one recess — but it is an approximation
// and not the standard's profile, which is worth knowing before measuring one.
CADShape TorxPrism(double A, double B, double Re, double base, double height) {
  CADKernel& kernel = CADKernel::Instance();
  const glm::dvec3 up(0.0, 0.0, 1.0);
  CADShape torx =
      kernel.CreateCylinder(glm::dvec3(0.0, 0.0, base), up, B * 0.5, height);
  if (!torx.IsValid())
    return {};
  const double ring = A * 0.5 - Re;
  for (int i = 0; i < 6; i++) {
    const double angle = static_cast<double>(i) * std::numbers::pi / 3.0;
    const CADShape lobe = kernel.CreateCylinder(
        glm::dvec3(ring * std::cos(angle), ring * std::sin(angle), base), up,
        Re, height);
    if (!lobe.IsValid())
      return {};
    torx = torx.Union(lobe);
    if (!torx.IsValid())
      return {};
  }
  return torx;
}

} // namespace

std::string InchLength(double inches) {
  const long sixteenths = std::lround(inches * 16.0);
  char buf[32];
  if (std::abs(inches * 16.0 - static_cast<double>(sixteenths)) > 1e-6) {
    std::snprintf(buf, sizeof buf, "%.3f", inches);
    return buf;
  }
  const long whole = sixteenths / 16;
  long num = sixteenths % 16, den = 16;
  while (num != 0 && num % 2 == 0) {
    num /= 2;
    den /= 2;
  }
  if (num == 0)
    return std::to_string(whole);
  const std::string frac = std::to_string(num) + "/" + std::to_string(den);
  return whole == 0 ? frac : std::to_string(whole) + "-" + frac;
}

std::optional<FastenerBearing> BearingOf(const FastenerFeature& fastener) {
  const parts::Profile* profile = parts::ProfileFor(fastener.standard);
  if (profile == nullptr)
    return std::nullopt;
  const auto dims = parts::Dimensions(profile->stem, fastener.size, nullptr);
  if (!dims)
    return std::nullopt;
  Dims head = *dims;
  if (!profile->headFrom.empty()) {
    const auto borrowed =
        parts::Dimensions(profile->headFrom, fastener.size, nullptr);
    if (!borrowed)
      return std::nullopt;
    head = *borrowed;
  }
  std::optional<double> across;
  FastenerBearing out;
  switch (profile->kind) {
  case parts::Kind::Nut:
    across = First(*dims, {"s_nom", "s", "s_max"});
    break;
  case parts::Kind::Washer:
    across = First(*dims, {"d2_max", "d2"});
    break;
  case parts::Kind::Screw:
    switch (profile->head) {
    case parts::Head::SocketCap:
      across = First(head, {"dk_max", "dk"});
      break;
    case parts::Head::HexHead:
      across = First(head, {"s", "s_nom"});
      break;
    case parts::Head::Button:
      across = First(head, {"dk", "dk_max"});
      break;
    case parts::Head::Countersunk:
      across = First(head, {"csh_diam", "dk_max"});
      if (const auto k = First(head, {"csh_height", "k"}))
        out.sunk = *k;
      break;
    case parts::Head::None:
      break;
    }
    break;
  }
  if (!across)
    return std::nullopt;
  out.radius = *across * 0.5;
  return out;
}

const FastenerFeature* SoleFastenerOf(const Document* doc) {
  if (doc == nullptr || doc->FeatureCount() != 1)
    return nullptr;
  return dynamic_cast<const FastenerFeature*>(doc->GetFeatures()[0].get());
}

FastenerFeature::FastenerFeature(const std::string& name, std::string standard,
                                 std::string size, double length)
    : standard(std::move(standard)), size(std::move(size)), length(length) {
  m_name = name;
}

std::string FastenerFeature::Designation() const {
  // What a supplier calls it, which is what goes in the BOM and on a purchase
  // order. The name comes from the profile table rather than from scraping
  // digits out of the file stem, because the stem is upstream's filename:
  // ISO 4017's is `iso4017head`, and "ISO 4017head" is not a thing to order.
  const parts::Profile* profile = parts::ProfileFor(standard);
  std::ostringstream out;
  out << (profile ? profile->designation : standard) << " " << size;
  if (profile && profile->inch && length > 0.0) {
    // An inch screw is ordered by its length in inches, as a fraction where
    // it is one: "1/4-20 x 3/4", "3/8-16 x 1-1/4".
    out << " x " << InchLength(length / 25.4);
    return out.str();
  }
  // A nut and a washer have no length, so their designation has no "x20".
  const bool hasLength =
      profile == nullptr || profile->kind == parts::Kind::Screw;
  if (hasLength && length > 0.0) {
    out << "x";
    // Whole millimetres read as whole millimetres: "M6x20", not "M6x20.000000".
    if (std::abs(length - std::round(length)) < 1e-9)
      out << static_cast<long long>(std::llround(length));
    else
      out << length;
  }
  // ISO's designation writes the class last: "ISO 4762 M8x30 - 8.8".
  if (!propertyClass.empty())
    out << " - " << propertyClass;
  return out.str();
}

namespace {
// The face at a MappedName's index, in the same order NamePrimitiveElements
// walked (Measure::FaceAt's order).
TopoDS_Shape FaceAtIndex(const TopoDS_Shape& shape, int index) {
  int i = 0;
  for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next(), i++)
    if (i == index)
      return ex.Current();
  return {};
}
} // namespace

bool FastenerFeature::Execute(RegenContext& ctx) {
  const parts::Profile* profile = parts::ProfileFor(standard);
  if (profile == nullptr) {
    SetError("\"" + standard +
             "\" is not a standard this build makes — it makes " +
             parts::KnownStandards());
    return false;
  }

  std::string error;
  const auto dims = parts::Dimensions(profile->stem, size, &error);
  if (!dims) {
    // The table's own refusal, verbatim: it already names what is stocked and
    // the nearest sizes, which is more than this feature knows.
    SetError(error);
    return false;
  }
  const std::optional<double> nominal = parts::NominalDiameter(size);
  if (!nominal) {
    SetError("\"" + size +
             "\" is not a size a fastener is made in — a metric size is a "
             "letter and a number (M6), a unified one a size and its "
             "threads per inch (1/4-20)");
    return false;
  }

  // The head dimensions, which for ISO 14579 are ISO 4762's: its vendored file
  // carries only the recess, because the standard IS ISO 4762 with a different
  // socket. Named in the profile table rather than inferred here.
  Dims headDims = *dims;
  if (!profile->headFrom.empty()) {
    const auto borrowed = parts::Dimensions(profile->headFrom, size, &error);
    if (!borrowed) {
      SetError(profile->designation + " takes its head from " +
               profile->headFrom + ", and " + error);
      return false;
    }
    headDims = *borrowed;
  }

  // The recess. Empty means "whatever this standard is made with", which is
  // the answer almost always wanted; anything else has to agree with it.
  parts::Drive wantDrive = profile->drive;
  if (!drive.empty()) {
    const std::optional<parts::Drive> named = parts::DriveFromName(drive);
    if (!named) {
      SetError("drive \"" + drive +
               "\" is not one this build cuts — it cuts hex and torx "
               "(cross and hexalobular-by-name are not the same thing); "
               "leave it empty for the one " +
               profile->designation + " is made with");
      return false;
    }
    if (*named != profile->drive) {
      SetError(profile->designation + " is made with a " +
               parts::DriveName(profile->drive) + " drive, not " +
               parts::DriveName(*named) +
               " — a different recess is a different standard, so ask for "
               "that one instead of reconfiguring this one (" +
               parts::KnownStandards() + ")");
      return false;
    }
    wantDrive = *named;
  }

  if (profile->kind != parts::Kind::Screw && length > 0.0) {
    SetError(profile->designation + " is a " + profile->what +
             ", which has no length — " + Designation() + " was asked for " +
             std::to_string(length) +
             " mm. Leave the length out, or ask for a screw.");
    return false;
  }
  if (profile->kind == parts::Kind::Screw && length <= 0.0) {
    SetError("a fastener needs a length under the head; " + Designation() +
             " was asked for " + std::to_string(length) + " mm");
    return false;
  }
  // The property class (docs/parts/README.md#what-a-bolt-carries): a
  // screw's, metric, and within its standard's sizes. A nut's class is ISO
  // 898-2's and not stocked; an inch grade is not either.
  if (!propertyClass.empty()) {
    if (profile->kind != parts::Kind::Screw) {
      SetError(profile->designation + " is a " + profile->what +
               ": a property class (" + propertyClass +
               ") is a screw's here -- a nut's class is ISO 898-2's, which "
               "this build does not stock. Leave `class` off it.");
      return false;
    }
    std::string why;
    if (!parts::ClassFor(propertyClass, size, &why)) {
      SetError(Designation() + ": " + why);
      return false;
    }
  }
  // A partly threaded bolt's thread runs over its last b; one no longer than
  // b is threaded to the head, which is the fully threaded standard
  // (docs/parts/README.md#partly-threaded-bolts).
  const double threadB =
      profile->partlyThreaded ? parts::ThreadLengthB(*nominal, length) : 0.0;
  if (profile->partlyThreaded && length <= threadB + 1e-9) {
    std::ostringstream b;
    b << threadB;
    SetError(Designation() + " would be threaded to the head: " +
             profile->designation + "'s thread is b = " + b.str() +
             " mm long at this size and length, so a bolt is longer than "
             "that -- one threaded all the way is ISO 4017 (iso4017)");
    return false;
  }

  CADKernel& kernel = CADKernel::Instance();
  const glm::dvec3 up(0.0, 0.0, 1.0);
  const auto missing = [&](std::initializer_list<const char*> columns) {
    SetError(profile->stem + " " + size + " has no " + Join(columns) +
             ", which a " + profile->what + " is built from");
  };

  // Every fastener is built with its BEARING FACE on z = 0, its body below and
  // its reach above: a screw's head sits at -z and its shank runs +z, a nut
  // and a washer sit entirely at -z. That single convention is what lets the
  // placement layer point one along a hole's axis without knowing which of the
  // three it is holding
  // (docs/parts/README.md#the-model-a-fastener-is-a-part-placed-as-an-occurrence).
  CADShape solid;
  double headHeight = 0.0;
  ElementRef threadOn; // the shank face, once it exists and is named

  if (profile->kind == parts::Kind::Washer) {
    const std::optional<double> outer = First(*dims, {"d2_max", "d2"});
    const std::optional<double> bore = First(*dims, {"d1_min", "d1"});
    const std::optional<double> thickness = First(*dims, {"h", "h_max"});
    if (!outer || !bore || !thickness) {
      missing({"d2_max", "d1_min", "h"});
      return false;
    }
    CADShape disc = kernel.CreateCylinder(glm::dvec3(0.0, 0.0, -*thickness), up,
                                          *outer * 0.5, *thickness);
    const CADShape hole =
        kernel.CreateCylinder(glm::dvec3(0.0, 0.0, -*thickness - 0.001), up,
                              *bore * 0.5, *thickness + 0.002);
    if (!disc.IsValid() || !hole.IsValid()) {
      SetError("could not build " + Designation() + " from its dimensions");
      return false;
    }
    solid = disc.Difference(hole);
  } else if (profile->kind == parts::Kind::Nut) {
    // (a prevailing-torque nut's table names its overall height, insert
    // included, h_max, and its flats s_max: ISO 7040)
    const std::optional<double> acrossFlats =
        First(*dims, {"s_nom", "s", "s_max"});
    const std::optional<double> height = First(*dims, {"m", "h_max"});
    if (!acrossFlats || !height) {
      missing({"s_nom", "m"});
      return false;
    }
    // The corner chamfers ISO 4032 specifies are omitted, like the thread:
    // both make the model heavier than the part, which is the safe direction
    // and is stated in the header rather than discovered from a mass report.
    CADShape body = HexPrism(*acrossFlats, -*height, *height);
    const CADShape thread =
        kernel.CreateCylinder(glm::dvec3(0.0, 0.0, -*height - 0.001), up,
                              *nominal * 0.5, *height + 0.002);
    if (!body.IsValid() || !thread.IsValid()) {
      SetError("could not build " + Designation() + " from its dimensions");
      return false;
    }
    solid = body.Difference(thread);
  } else {
    // A screw: a head, a shank, and a recess in whichever of the two the
    // standard puts one in.
    CADShape head;
    switch (profile->head) {
    case parts::Head::SocketCap: {
      const std::optional<double> dia = First(headDims, {"dk_max", "dk"});
      const std::optional<double> k = First(headDims, {"k"});
      if (!dia || !k) {
        missing({"dk_max", "k"});
        return false;
      }
      headHeight = *k;
      head =
          kernel.CreateCylinder(glm::dvec3(0.0, 0.0, -*k), up, *dia * 0.5, *k);
      break;
    }
    case parts::Head::HexHead: {
      const std::optional<double> acrossFlats = First(headDims, {"s", "s_nom"});
      const std::optional<double> k = First(headDims, {"k"});
      if (!acrossFlats || !k) {
        missing({"s", "k"});
        return false;
      }
      headHeight = *k;
      head = HexPrism(*acrossFlats, -*k, *k);
      break;
    }
    case parts::Head::Button: {
      const std::optional<double> dia = First(headDims, {"dk", "dk_max"});
      const std::optional<double> k = First(headDims, {"k"});
      if (!dia || !k) {
        missing({"dk", "k"});
        return false;
      }
      headHeight = *k;
      // A spherical cap `k` tall whose flat face is `dk` across: the sphere
      // that does that has radius (r^2 + k^2) / 2k, with its apex at -k.
      const double r = *dia * 0.5;
      const double sphere = (r * r + *k * *k) / (2.0 * *k);
      const CADShape ball =
          kernel.CreateSphere(glm::dvec3(0.0, 0.0, -*k + sphere), sphere);
      // Clipped BELOW the apex rather than at it. The sphere reaches exactly
      // z = -k, so a box whose floor is -k is tangent to it, and a tangent
      // boolean is the one case OCC resolves badly here: it came back 0.36 mm
      // short, a dome measurably flatter than the standard's and perfectly
      // plausible in a viewport. The extra room costs nothing — there is no
      // sphere down there to keep.
      const CADShape below =
          kernel.CreateBox(glm::dvec3(-sphere - 1.0, -sphere - 1.0, -*k - 1.0),
                           glm::dvec3(sphere + 1.0, sphere + 1.0, 0.0));
      if (!ball.IsValid() || !below.IsValid()) {
        SetError("could not build the domed head of " + Designation());
        return false;
      }
      head = ball.Intersection(below);
      break;
    }
    case parts::Head::Countersunk: {
      const std::optional<double> dia = First(headDims, {"csh_diam", "dk_max"});
      const std::optional<double> k = First(headDims, {"csh_height", "k"});
      if (!dia || !k) {
        missing({"csh_diam", "csh_height"});
        return false;
      }
      headHeight = *k;
      // A countersunk head is sunk INTO the part, so it lives at +z with its
      // wide face flush on z = 0 — the one head of the four that does. The
      // nominal length is measured over it (profile->lengthOverHead), which is
      // why the shank below runs the whole length rather than starting under
      // the head.
      head = kernel.CreateCone(glm::dvec3(0.0), up, *dia * 0.5, *nominal * 0.5,
                               *k);
      break;
    }
    case parts::Head::None:
      SetError(profile->designation + " has no head to build");
      return false;
    }
    if (!head.IsValid()) {
      SetError("could not build the head of " + Designation() +
               " from its dimensions");
      return false;
    }

    // A partly threaded bolt's shank is two faces, the plain one under the
    // head and the threaded last b, so the thread names only its own.
    const CADShape shank =
        profile->partlyThreaded
            ? kernel
                  .CreateCylinder(glm::dvec3(0.0), up, *nominal * 0.5,
                                  length - threadB)
                  .Union(kernel.CreateCylinder(
                      glm::dvec3(0.0, 0.0, length - threadB), up,
                      *nominal * 0.5, threadB))
            : kernel.CreateCylinder(glm::dvec3(0.0), up, *nominal * 0.5,
                                    length);
    if (!shank.IsValid()) {
      SetError("could not build the shank of " + Designation());
      return false;
    }
    solid = head.Union(shank);
    if (!solid.IsValid()) {
      SetError("could not join the head and shank of " + Designation());
      return false;
    }

    if (wantDrive != parts::Drive::None) {
      // The recess is cut from the head's OUTER face inward: that face is
      // z = -k for a head that stands proud and z = 0 for a countersunk one.
      const double face = profile->lengthOverHead ? 0.0 : -headHeight;
      CADShape recess;
      if (wantDrive == parts::Drive::Hex) {
        const std::optional<double> acrossFlats =
            First(*dims, {"s_mean", "s_nom"});
        const std::optional<double> depth =
            First(*dims, {"t", "t_min", "t_mean"});
        if (!acrossFlats || !depth) {
          missing({"s_mean", "t"});
          return false;
        }
        recess = HexPrism(*acrossFlats, face - 0.001, *depth + 0.001);
      } else {
        const std::optional<double> across = First(*dims, {"A"});
        const std::optional<double> depth = First(*dims, {"t_mean", "t"});
        const std::optional<std::string> driver =
            parts::TextField(profile->stem, size, "DriveSize", &error);
        if (!across || !depth || !driver) {
          SetError(profile->stem + " " + size +
                   " does not say which driver it takes (A/t_mean/DriveSize), "
                   "so its hexalobular recess cannot be cut");
          return false;
        }
        // The lobe geometry itself is ISO 10664's, keyed by the driver the
        // screw's own table names — two tables because that is how the
        // standards are written, and the join is the driver size.
        const auto lobe = parts::Dimensions("iso10664def", *driver, &error);
        if (!lobe) {
          SetError("ISO 10664 has no " + *driver + " — " + error);
          return false;
        }
        const std::optional<double> B = First(*lobe, {"B"});
        const std::optional<double> Re = First(*lobe, {"Re"});
        if (!B || !Re) {
          SetError("ISO 10664 " + *driver + " has no B/Re to shape a lobe");
          return false;
        }
        recess = TorxPrism(*across, *B, *Re, face - 0.001, *depth + 0.001);
      }
      if (!recess.IsValid()) {
        SetError("could not build the " + parts::DriveName(wantDrive) +
                 " recess of " + Designation());
        return false;
      }
      solid = solid.Difference(recess);
    }
  }

  if (!solid.IsValid()) {
    SetError("could not build " + Designation() + " from its dimensions");
    return false;
  }

  ElementMap map;
  topo::NamePrimitiveElements(solid, std::to_string(GetId()), map);

  // A screw declares the thread it IS, the way a tapped hole declares the
  // thread it takes. Without this, every screw in a tapped hole read as a
  // clash of exactly the engagement volume — a quad frame's twenty-four
  // motor and standoff screws, each 13 mm3 "interfering" by doing their
  // job — and the only way past it was an allowance list that would hide a
  // real collision just as well.
  //
  // The span is the whole shank (a partly threaded bolt's last b): relief is
  // the INTERSECTION with a matching internal thread, so naming more of the
  // screw than is cut threads nothing else loose.
  // An inch size is keyed as a supplier writes it ("1/4-20"); its thread
  // is the coarse series B18.3's table is (UNC).
  const std::string thread = profile->inch ? size + " UNC" : size;
  if (profile->kind == parts::Kind::Screw && threads::Lookup(thread)) {
    const double shankRadius = *nominal / 2.0;
    for (const auto& [index, name] : map.names) {
      const TopoDS_Shape face = FaceAtIndex(solid.GetShape(), index);
      if (face.IsNull())
        continue;
      BRepAdaptor_Surface surface(TopoDS::Face(face));
      if (surface.GetType() != GeomAbs_Cylinder)
        continue;
      if (std::abs(surface.Cylinder().Radius() - shankRadius) > 1e-4)
        continue;
      // A partly threaded bolt's plain shank is not its thread: the
      // thread's face is the one that reaches the tip.
      if (profile->partlyThreaded) {
        const double v0 = surface.FirstVParameter(),
                     v1 = surface.LastVParameter();
        const double z0 = surface.Cylinder().Location().Z() +
                          surface.Cylinder().Axis().Direction().Z() * v0;
        const double z1 = surface.Cylinder().Location().Z() +
                          surface.Cylinder().Axis().Direction().Z() * v1;
        if (std::max(z0, z1) < length - 1e-6)
          continue;
      }
      threadOn = {GetId(), name};
      break;
    }
  }
  // Steel unless told otherwise. An unmarked fastener IS steel, and half the
  // reason to generate these at all is that `bom` and `mass_properties` are
  // currently blind to the hardware — a screw with no material would leave
  // them exactly as wrong as they are today, in a more convincing way. The
  // BOM says so out loud ("has no material — mass unknown"), which is how
  // this was caught.
  // The SLUG, not the display name: a body's material is resolved through
  // the slug table, so "Steel" is not a material at all — it is refused at
  // every ingress, and a body that somehow carried it would report "has no
  // density — mass unknown". Caught by looking at the BOM rather than at the
  // field.
  // A stainless class (A2-70, A4-80) is a stainless screw.
  std::string material = m_material.empty() ? "steel" : m_material;
  if (m_material.empty() && !propertyClass.empty())
    if (const auto c = parts::ClassFor(propertyClass, size, nullptr))
      material = c->material;
  ctx.bodies.push_back({m_name.empty() ? Designation() : m_name,
                        std::move(solid), material, GetId()});
  ctx.bodies.back().elementMap = std::move(map);
  if (threadOn.IsSet())
    ctx.bodies.back().threadRegions.push_back(
        {threadOn, thread, 0.0, 0.0, /*external=*/true});
  return true;
}
