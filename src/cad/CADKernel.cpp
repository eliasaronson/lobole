// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "cad/CADKernel.h"
#include "cad/BoundedRead.h"
#include "cad/Integrate.h"
#include "cad/LineFaces.h"
#include "cad/StepRead.h"
#include "common/DesignerVersion.h"
#include "core/Parallel.h"
#include "core/mesh/Segment.h"
#include "core/mesh/TriMesh.h"

#include <array>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <filesystem>
#include <functional>
#include <glm/gtc/quaternion.hpp>
#include <map>
#include <mutex>
#include <numeric>
#include <optional>
#include <unordered_map>
#include <unordered_set>

#ifdef HAVE_OPENCASCADE
#pragma message("Compiling with OpenCASCADE support")

#include "cad/XcafDocument.h"
#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepCheck_Shell.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepGProp.hxx>
#include <BRepLib.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepTools.hxx>
#include <BRepTopAdaptor_FClass2d.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <ElCLib.hxx>
#include <ElSLib.hxx>
#include <GCPnts_TangentialDeflection.hxx>
#include <GProp_GProps.hxx>
#include <Geom2d_Curve.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <GeomAbs_CurveType.hxx>
#include <GeomAbs_SurfaceType.hxx>
#include <GeomLProp_SLProps.hxx>
#include <GeomLib_IsPlanarSurface.hxx>
#include <Geom_Curve.hxx>
#include <Geom_Surface.hxx>
#include <Interface_Static.hxx>
#include <Message_ProgressIndicator.hxx>
#include <Message_ProgressScope.hxx>
#include <Poly_Triangle.hxx>
#include <Poly_Triangulation.hxx>
#include <Precision.hxx>
#include <Quantity_Color.hxx>
#include <STEPCAFControl_Reader.hxx>
#include <STEPCAFControl_Writer.hxx>
#include <STEPControl_Reader.hxx>
#include <STEPControl_Writer.hxx>
#include <ShapeBuild_ReShape.hxx>
#include <ShapeCustom.hxx>
#include <ShapeUpgrade_ClosedFaceDivide.hxx>
#include <gp_Vec2d.hxx>
#if OCC_VERSION_HEX >= 0x070900
#include <ShapeProcess.hxx>
#endif
#include <Standard_Failure.hxx>
#include <Standard_Handle.hxx>
#include <Standard_Version.hxx>
#include <StlAPI_Reader.hxx>
#include <gp_Sphere.hxx>
#if OCC_VERSION_HEX >= 0x070700
// STL with a progress range: what StlAPI_Reader does from 7.7 on, spelled
// out so a long read reports and stops (7.6's reader takes no range).
#define LOBOLE_STL_PROGRESS 1
#include <BRepBuilderAPI_MakeShapeOnMesh.hxx>
#include <RWStl.hxx>
#endif
#include <StlAPI_Writer.hxx>
#include <TColgp_Array1OfPnt.hxx>
#include <TCollection_AsciiString.hxx>
#include <TDF_Label.hxx>
#include <TDF_LabelSequence.hxx>
#include <TDF_Tool.hxx>
#include <TDataStd_Name.hxx>
#include <TDocStd_Document.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListIteratorOfListOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopTools_MapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_TShape.hxx>
#include <algorithm>
#include <fstream>
#include <gp_Lin.hxx>
#include <iterator>
#include <limits>

#include <APIHeaderSection_MakeHeader.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <IGESCAFControl_Reader.hxx>
#include <IGESData_GlobalSection.hxx>
#include <IGESData_IGESModel.hxx>
#include <RWObj_CafReader.hxx>
#include <StepData_StepModel.hxx>
#include <TCollection_HAsciiString.hxx>
#include <TopoDS_Shell.hxx>
#include <XCAFApp_Application.hxx>
#include <XCAFDimTolObjects_DatumObject.hxx>
#include <XCAFDimTolObjects_DimensionObject.hxx>
#include <XCAFDimTolObjects_GeomToleranceObject.hxx>
#include <XCAFDoc_ColorTool.hxx>
#include <XCAFDoc_Datum.hxx>
#include <XCAFDoc_DimTolTool.hxx>
#include <XCAFDoc_Dimension.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_GeomTolerance.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <XCAFDoc_VisMaterial.hxx>
#include <XCAFDoc_VisMaterialTool.hxx>
#include <gp_Ax1.hxx>
#include <gp_Ax2.hxx>
#include <gp_Circ.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Mat.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Quaternion.hxx>
#include <gp_Trsf.hxx>

// CADShape implementation
CADShape::CADShape() {}

CADShape::CADShape(const TopoDS_Shape& shape) : m_shape(shape) {}

CADShape::~CADShape() {}

// Replacing the shape forgets what we remembered about the old one.
// Every in-place transform below goes through here for that reason;
// test_conventions.cpp fails on an assignment that does not.
void CADShape::SetShape(const TopoDS_Shape& shape) {
  m_shape = shape;
  m_boxValid[0] = m_boxValid[1] = false;
  m_builtDigest = 0;
  m_readBack = false;
}

bool CADShape::IsValid() const { return !m_shape.IsNull(); }

namespace {

// Mass properties by shape IDENTITY. Every mutating RPC digests every body
// of the part twice (before and after), and the digest is the volume; a part
// that holds a Derived snapshot of a 197-body PCB spent 14 s per sketch add
// integrating bodies that had not changed (the SO-101 gripper,
// docs/modeling/README.md#the-model). A shape moved by a rigid placement
// shares its TShape, so the entry is keyed on the TShape and holds the
// integral of the TShape in its OWN frame (unlocated, FORWARD); a lookup
// carries the centre and the inertia through the shape's placement. So the
// figures do not depend on which placement asked first, and mass properties
// of an unchanged body are a lookup too. A location that scales is not
// rigid: such a shape is integrated where it is, uncached. The handle in the
// entry keeps the TShape alive, so its address cannot be recycled for a
// different shape while the entry lives; the ring bounds the memory.
struct VolumeCache {
  struct Entry {
    Handle(TopoDS_TShape) keepAlive;
    cad::Integral own; // the TShape unlocated and FORWARD; no faces
    bool hasArea = false;
  };
  // Past the bodies of a part imported from a whole car (4096), every one
  // of which the open's digest reads; entries no one else holds are let go
  // as the session goes (ui::TrimShapeMemos).
  static constexpr size_t kCapacity = 16384;
  std::mutex mutex;
  std::unordered_map<const TopoDS_TShape*, Entry> entries;
  std::deque<const TopoDS_TShape*> order; // insertion order, for eviction

  static bool Rigid(const TopoDS_Shape& shape) {
    return shape.Location().Transformation().ScaleFactor() == 1.0;
  }
  static TopoDS_Shape Own(const TopoDS_Shape& shape) {
    return shape.Located(TopLoc_Location()).Oriented(TopAbs_FORWARD);
  }
  // The entry, if there is one; `hasArea` says whether it carries the area.
  std::optional<Entry> Find(const TopoDS_Shape& shape) {
    std::lock_guard<std::mutex> lock(mutex);
    auto it = entries.find(shape.TShape().get());
    if (it == entries.end())
      return std::nullopt;
    return it->second;
  }
  void Store(const TopoDS_Shape& shape, const cad::Integral& own,
             bool hasArea) {
    std::lock_guard<std::mutex> lock(mutex);
    const TopoDS_TShape* key = shape.TShape().get();
    auto it = entries.find(key);
    if (it != entries.end()) {
      // Never trade an entry with the area for one without: the volume's
      // figures are the same bits either way.
      if (it->second.hasArea && !hasArea)
        return;
      it->second = {shape.TShape(), own, hasArea};
      return;
    }
    order.push_back(key);
    while (order.size() > kCapacity) {
      entries.erase(order.front());
      order.pop_front();
    }
    entries[key] = {shape.TShape(), own, hasArea};
  }
};

// The integral of a shape whose TShape gave `own`, at the shape's placement
// and orientation. The same TShape the other way out encloses the negative
// of its volume (and inertia); without that, a solid reversed in place -- an
// inside-out result, the thing BooleanRefusal exists to catch -- read as the
// positive volume of its forward twin. A rotation turns the inertia; the
// bounds on a centre's or an inertia component's uncertainty, stated per
// axis, then widen by the most a rotation can mix the axes (sqrt 3, and 3).
cad::Integral Placed(const cad::Integral& own, const TopoDS_Shape& shape) {
  cad::Integral out = own;
  const gp_Trsf t = shape.Location().Transformation();
  if (t.Form() != gp_Identity) {
    const gp_Mat m = t.VectorialPart();
    double r[3][3];
    bool turned = false;
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++) {
        r[i][j] = m.Value(i + 1, j + 1);
        if (r[i][j] != (i == j ? 1.0 : 0.0))
          turned = true;
      }
    gp_Pnt c(own.centerOfMass.x, own.centerOfMass.y, own.centerOfMass.z);
    c.Transform(t);
    out.centerOfMass = glm::dvec3(c.X(), c.Y(), c.Z());
    gp_Pnt about = own.about;
    about.Transform(t);
    out.about = about;
    if (turned) {
      for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) {
          double v = 0.0;
          for (int k = 0; k < 3; k++)
            for (int l = 0; l < 3; l++)
              v += r[i][k] * own.inertia[k][l] * r[j][l];
          out.inertia[i][j] = v;
        }
      out.centerUncertainty *= std::sqrt(3.0);
      out.inertiaUncertainty *= 3.0;
    }
  }
  if (shape.Orientation() == TopAbs_REVERSED) {
    out.volume = -out.volume;
    for (auto& row : out.inertia)
      for (double& v : row)
        v = -v;
  }
  return out;
}

// What the cache holds for `shape`, integrating what it lacks: the volume's
// figures always, the area when `area`.
cad::Integral Measured(const TopoDS_Shape& shape, bool area);

VolumeCache& TheVolumeCache() {
  static VolumeCache cache;
  return cache;
}

cad::Integral Measured(const TopoDS_Shape& shape, bool area) {
  if (!VolumeCache::Rigid(shape)) {
    cad::IntegrateOptions o;
    o.area = area;
    return cad::Integrate(shape, o);
  }
  VolumeCache& cache = TheVolumeCache();
  const std::optional<VolumeCache::Entry> hit = cache.Find(shape);
  if (hit && (hit->hasArea || !area))
    return Placed(hit->own, shape);
  const TopoDS_Shape own = VolumeCache::Own(shape);
  cad::Integral result;
  if (hit) {
    // The volume is known: integrate the area alone and add it.
    cad::IntegrateOptions o;
    o.volume = false;
    const cad::Integral a = cad::Integrate(own, o);
    result = hit->own;
    result.area = a.area;
    result.areaUncertainty = a.areaUncertainty;
    result.unconverged.insert(result.unconverged.end(), a.unconverged.begin(),
                              a.unconverged.end());
    std::sort(result.unconverged.begin(), result.unconverged.end());
    result.unconverged.erase(
        std::unique(result.unconverged.begin(), result.unconverged.end()),
        result.unconverged.end());
  } else {
    cad::IntegrateOptions o;
    o.area = area;
    result = cad::Integrate(own, o);
  }
  cache.Store(shape, result, area);
  return Placed(result, shape);
}

// The TIGHT box by shape IDENTITY and LOCATION: the same TShape at the same
// placement is the same point set, whichever CADShape object holds it. The
// memo on the object is lost with it, and a job tab frames its parts afresh
// every time it is visited -- a new CADShape, the same TShape, the same
// location -- so a job indexed at an angle no quarter turn reaches paid its
// exact boxes again on every return: 210 ms on the frame-time test's shaft,
// most of a second on the chess blanks (docs/cam/gui.md#job-tab-frame-cost).
// Unlocated shapes too: a regeneration that hits its cache hands back the
// cache's copy of each body, a CADShape that never saw the box the live copy
// paid for, so every edit of a batch measured every body's box again (a
// systems part's seven brake-line pipes, 4.3 s a batch of set_material and
// set_appearance;
// docs/modeling/README.md#bounding-boxes-are-memoized-on-the-shape). The handle
// keeps the TShape alive, as the volume cache's does, so an address is never
// recycled under an entry; the ring bounds what it holds, and
// ForgetUnheldShapes lets go of what nobody else holds.
struct LocatedBoxCache {
  struct Key {
    const TopoDS_TShape* tshape = nullptr;
    std::array<double, 12> trsf{};
    bool operator==(const Key& o) const {
      return tshape == o.tshape && trsf == o.trsf;
    }
  };
  struct KeyHash {
    size_t operator()(const Key& k) const {
      size_t h = std::hash<const void*>{}(k.tshape);
      for (const double v : k.trsf)
        h = (h ^ std::hash<double>{}(v)) * 1099511628211ull;
      return h;
    }
  };
  struct Entry {
    Handle(TopoDS_TShape) keepAlive;
    glm::dvec3 min{0.0}, max{0.0};
  };
  static constexpr size_t kCapacity = 1024;
  size_t capacity = kCapacity; // SetSharedTightBoxCapacityForTest
  std::mutex mutex;
  std::unordered_map<Key, Entry, KeyHash> entries;
  std::deque<Key> order; // insertion order, for eviction

  static Key KeyOf(const TopoDS_Shape& shape) {
    Key k;
    k.tshape = shape.TShape().get();
    const gp_Trsf t = shape.Location().Transformation();
    for (int r = 1; r <= 3; r++)
      for (int c = 1; c <= 4; c++)
        k.trsf[(r - 1) * 4 + (c - 1)] = t.Value(r, c);
    return k;
  }
  bool Find(const TopoDS_Shape& shape, glm::dvec3& min, glm::dvec3& max) {
    const Key k = KeyOf(shape);
    std::lock_guard<std::mutex> lock(mutex);
    const auto it = entries.find(k);
    if (it == entries.end())
      return false;
    min = it->second.min;
    max = it->second.max;
    return true;
  }
  void Store(const TopoDS_Shape& shape, const glm::dvec3& min,
             const glm::dvec3& max) {
    const Key k = KeyOf(shape);
    std::lock_guard<std::mutex> lock(mutex);
    if (entries.find(k) == entries.end()) {
      order.push_back(k);
      while (order.size() > capacity) {
        entries.erase(order.front());
        order.pop_front();
      }
    }
    entries[k] = {shape.TShape(), min, max};
  }
  size_t Size() {
    std::lock_guard<std::mutex> lock(mutex);
    return entries.size();
  }
  void Clear() {
    std::lock_guard<std::mutex> lock(mutex);
    entries.clear();
    order.clear();
  }
};

LocatedBoxCache& TheLocatedBoxCache() {
  static LocatedBoxCache cache;
  return cache;
}

// One curved face's tight box (AddTightFace's AddOptimal branch), by what
// the box is computed from: the face's surface and placement and the curves
// that bound it (each edge's p-curve on the face, its 3D curve, their
// ranges and placements). A boolean keeps every face it does not cut -- on
// a topological copy of its arguments (ElementHistory's), which shares the
// surfaces and curves -- so the body after a hole holds faces of new
// TShapes over the same geometry, and a mounting hole drilled in a lofted
// wing of a few hundred B-spline and torus faces re-bounded every one of
// them (AddOptimal samples each surface with a particle swarm) for the few
// faces the hole touched: three quarters of the cut's time
// (docs/modeling/README.md#bounding-boxes-are-memoized-on-the-shape). A
// face the hole trims has new edges, so another key. The box kept is the
// Bnd_Box AddOptimal made, added as it was, so a body's box is the same
// bits from the memo as from a cold ask. Each entry holds its face, so no
// handle it keys on is freed and its address recycled while it lives; the
// ring bounds the memo, and ForgetUnheldShapes lets go of faces nobody else
// holds.
struct FaceBoxCache {
  struct Key {
    const void* surface = nullptr;
    std::array<double, 12> trsf{};
    bool natural = false;
    // Per edge, in the face's order: its orientation, p-curve, 3D curve,
    // their ranges, and the edge's placement.
    struct Edge {
      int orientation = 0;
      const void* pcurve = nullptr;
      const void* curve = nullptr;
      double p0 = 0.0, p1 = 0.0, c0 = 0.0, c1 = 0.0;
      std::array<double, 12> trsf{};
      bool operator==(const Edge&) const = default;
    };
    std::vector<Edge> edges;
    bool operator==(const Key&) const = default;
  };
  struct KeyHash {
    size_t operator()(const Key& k) const {
      size_t h = std::hash<const void*>{}(k.surface);
      const auto mix = [&h](size_t v) { h = (h ^ v) * 1099511628211ull; };
      for (const double v : k.trsf)
        mix(std::hash<double>{}(v));
      for (const Key::Edge& e : k.edges) {
        mix(std::hash<const void*>{}(e.pcurve));
        mix(std::hash<double>{}(e.p0));
        mix(std::hash<double>{}(e.p1));
      }
      return h;
    }
  };
  struct Entry {
    TopoDS_Face keepAlive; // holds every handle the key names
    Bnd_Box box;
  };
  static constexpr size_t kCapacity = 16384;
  std::mutex mutex;
  std::unordered_map<Key, Entry, KeyHash> entries;
  std::deque<Key> order;

  static std::array<double, 12> TrsfOf(const TopLoc_Location& loc) {
    std::array<double, 12> out{};
    const gp_Trsf t = loc.Transformation();
    for (int r = 1; r <= 3; r++)
      for (int c = 1; c <= 4; c++)
        out[(r - 1) * 4 + (c - 1)] = t.Value(r, c);
    return out;
  }
  // nullopt when the face has no surface: not memoized.
  static std::optional<Key> KeyOf(const TopoDS_Face& face) {
    TopLoc_Location loc;
    const Handle(Geom_Surface) surface = BRep_Tool::Surface(face, loc);
    if (surface.IsNull())
      return std::nullopt;
    Key k;
    k.surface = surface.get();
    k.trsf = TrsfOf(loc);
    k.natural = BRep_Tool::NaturalRestriction(face);
    for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next()) {
      const TopoDS_Edge& edge = TopoDS::Edge(ex.Current());
      Key::Edge e;
      e.orientation = static_cast<int>(edge.Orientation());
      const Handle(Geom2d_Curve) pc =
          BRep_Tool::CurveOnSurface(edge, face, e.p0, e.p1);
      e.pcurve = pc.get();
      TopLoc_Location eloc;
      const Handle(Geom_Curve) c = BRep_Tool::Curve(edge, eloc, e.c0, e.c1);
      e.curve = c.get();
      e.trsf = TrsfOf(eloc);
      k.edges.push_back(e);
    }
    return k;
  }

  bool Find(const Key& k, Bnd_Box& box) {
    std::lock_guard<std::mutex> lock(mutex);
    const auto it = entries.find(k);
    if (it == entries.end())
      return false;
    box = it->second.box;
    return true;
  }
  void Store(const Key& k, const TopoDS_Face& face, const Bnd_Box& box) {
    std::lock_guard<std::mutex> lock(mutex);
    if (entries.find(k) == entries.end()) {
      order.push_back(k);
      while (order.size() > kCapacity) {
        entries.erase(order.front());
        order.pop_front();
      }
    }
    entries[k] = {face, box};
  }
  size_t Size() {
    std::lock_guard<std::mutex> lock(mutex);
    return entries.size();
  }
  void Clear() {
    std::lock_guard<std::mutex> lock(mutex);
    entries.clear();
    order.clear();
  }
};

FaceBoxCache& TheFaceBoxCache() {
  static FaceBoxCache cache;
  return cache;
}

// FacePlane / FaceAxis by the body's TShape, its location and the face's
// index (CADKernel.h, FaceFramesComputedOnThisThread). The frame is a function
// of the geometry alone, so the key is the geometry's identity and nothing has
// to invalidate it: a regen that changes the body hands back a new TShape. The
// handle keeps the TShape alive, so an address is never recycled under an
// entry; the ring bounds it, ForgetUnheldShapes empties it with the rest.
struct FaceFrameCache {
  struct Key {
    const TopoDS_TShape* tshape = nullptr;
    std::array<double, 12> trsf{};
    int face = -1;
    int kind = 0; // 0 FacePlane, 1 FaceAxis
    bool operator==(const Key&) const = default;
  };
  struct KeyHash {
    size_t operator()(const Key& k) const {
      size_t h = std::hash<const void*>{}(k.tshape);
      const auto mix = [&h](size_t v) { h = (h ^ v) * 1099511628211ull; };
      for (const double v : k.trsf)
        mix(std::hash<double>{}(v));
      mix(static_cast<size_t>(k.face));
      mix(static_cast<size_t>(k.kind));
      return h;
    }
  };
  struct Entry {
    Handle(TopoDS_TShape) keepAlive;
    bool ok = false;
    glm::dvec3 a{0.0}, b{0.0}, c{0.0};
  };
  static constexpr size_t kCapacity = 16384;
  std::mutex mutex;
  std::unordered_map<Key, Entry, KeyHash> entries;
  std::deque<Key> order;

  static Key KeyOf(const TopoDS_Shape& shape, int face, int kind) {
    Key k;
    k.tshape = shape.TShape().get();
    const gp_Trsf t = shape.Location().Transformation();
    for (int r = 1; r <= 3; r++)
      for (int c = 1; c <= 4; c++)
        k.trsf[(r - 1) * 4 + (c - 1)] = t.Value(r, c);
    k.face = face;
    k.kind = kind;
    return k;
  }
  bool Find(const Key& k, Entry& out) {
    std::lock_guard<std::mutex> lock(mutex);
    const auto it = entries.find(k);
    if (it == entries.end())
      return false;
    out = it->second;
    return true;
  }
  void Store(const Key& k, Entry e) {
    std::lock_guard<std::mutex> lock(mutex);
    if (entries.find(k) == entries.end()) {
      order.push_back(k);
      while (order.size() > kCapacity) {
        entries.erase(order.front());
        order.pop_front();
      }
    }
    entries[k] = std::move(e);
  }
  size_t Size() {
    std::lock_guard<std::mutex> lock(mutex);
    return entries.size();
  }
};

FaceFrameCache& TheFaceFrameCache() {
  static FaceFrameCache cache;
  return cache;
}

// A shape's faces in TopExp_Explorer order, its edges in TopExp::MapShapes
// order, and each face's box: what every "face at index i" question used to
// rebuild by walking the shape. One walk per question is nothing on a
// machined part and everything on an imported one: a hole-seat search
// beside a 71,000-face vendor assembly asked FacePlane of each face in turn,
// each walking to its face, and spent minutes in the walks
// (docs/modeling/README.md#face-lookups-are-indexed). Keyed like the frame
// memo, by the TShape, its location and orientation (all three steer the
// explorer); the edges and boxes are filled the first time they are asked
// for. The ring is short: a table is the size of its shape's topology.
struct FaceTable {
  Handle(TopoDS_TShape) keepAlive;
  std::vector<TopoDS_Face> faces;
  std::once_flag edgesOnce;
  TopTools_IndexedMapOfShape edges;
  std::once_flag boxesOnce;
  std::vector<Bnd_Box> boxes; // void where a face has none
};

struct FaceTableCache {
  struct Key {
    const TopoDS_TShape* tshape = nullptr;
    std::array<double, 12> trsf{};
    int orientation = 0;
    bool operator==(const Key&) const = default;
  };
  struct KeyHash {
    size_t operator()(const Key& k) const {
      size_t h = std::hash<const void*>{}(k.tshape);
      const auto mix = [&h](size_t v) { h = (h ^ v) * 1099511628211ull; };
      for (const double v : k.trsf)
        mix(std::hash<double>{}(v));
      mix(static_cast<size_t>(k.orientation));
      return h;
    }
  };
  static constexpr size_t kCapacity = 16;
  std::mutex mutex;
  std::unordered_map<Key, std::shared_ptr<FaceTable>, KeyHash> entries;
  std::deque<Key> order;

  static Key KeyOf(const TopoDS_Shape& shape) {
    Key k;
    k.tshape = shape.TShape().get();
    const gp_Trsf t = shape.Location().Transformation();
    for (int r = 1; r <= 3; r++)
      for (int c = 1; c <= 4; c++)
        k.trsf[(r - 1) * 4 + (c - 1)] = t.Value(r, c);
    k.orientation = static_cast<int>(shape.Orientation());
    return k;
  }
};

FaceTableCache& TheFaceTableCache() {
  static FaceTableCache cache;
  return cache;
}

// The table of `shape` (not null), built on the calling thread when the
// ring does not hold it.
std::shared_ptr<FaceTable> FaceTableOf(const TopoDS_Shape& shape) {
  FaceTableCache& cache = TheFaceTableCache();
  const FaceTableCache::Key key = FaceTableCache::KeyOf(shape);
  {
    std::lock_guard<std::mutex> lock(cache.mutex);
    if (const auto it = cache.entries.find(key); it != cache.entries.end())
      return it->second;
  }
  auto table = std::make_shared<FaceTable>();
  table->keepAlive = shape.TShape();
  for (TopExp_Explorer exp(shape, TopAbs_FACE); exp.More(); exp.Next())
    table->faces.push_back(TopoDS::Face(exp.Current()));
  std::lock_guard<std::mutex> lock(cache.mutex);
  if (const auto it = cache.entries.find(key); it != cache.entries.end())
    return it->second; // another thread built it meanwhile
  cache.entries.emplace(key, table);
  cache.order.push_back(key);
  while (cache.order.size() > FaceTableCache::kCapacity) {
    cache.entries.erase(cache.order.front());
    cache.order.pop_front();
  }
  return table;
}

// The face at `index` of `shape`, null when out of range.
TopoDS_Face FaceAtIndex(const TopoDS_Shape& shape, int index) {
  const std::shared_ptr<FaceTable> table = FaceTableOf(shape);
  if (index < 0 || index >= static_cast<int>(table->faces.size()))
    return TopoDS_Face();
  return table->faces[static_cast<size_t>(index)];
}

const TopTools_IndexedMapOfShape& EdgesOf(const TopoDS_Shape& shape,
                                          FaceTable& table) {
  std::call_once(table.edgesOnce,
                 [&] { TopExp::MapShapes(shape, TopAbs_EDGE, table.edges); });
  return table.edges;
}

const std::vector<Bnd_Box>& FaceBoxesOf(FaceTable& table) {
  std::call_once(table.boxesOnce, [&] {
    table.boxes.resize(table.faces.size());
    for (size_t i = 0; i < table.faces.size(); i++) {
      try {
        // The triangulation's nodes when the face has one (a displayed
        // part), else its curves and surface: a box that holds the face,
        // which is all a filter needs.
        BRepBndLib::Add(table.faces[i], table.boxes[i],
                        /*useTriangulation=*/Standard_True);
      } catch (const Standard_Failure&) {
        table.boxes[i].SetWhole(); // unknown: never filtered out
      }
    }
  });
  return table.boxes;
}

thread_local size_t t_faceFramesComputed = 0;

// The frame `compute` makes, from the memo when it has it.
template <class Compute>
bool MemoFaceFrame(const TopoDS_Shape& shape, int face, int kind, glm::dvec3& a,
                   glm::dvec3& b, glm::dvec3& c, Compute&& compute) {
  const FaceFrameCache::Key key = FaceFrameCache::KeyOf(shape, face, kind);
  if (FaceFrameCache::Entry e; TheFaceFrameCache().Find(key, e)) {
    if (e.ok) {
      a = e.a;
      b = e.b;
      c = e.c;
    }
    return e.ok;
  }
  ++t_faceFramesComputed;
  const bool ok = compute();
  TheFaceFrameCache().Store(key, {shape.TShape(), ok, a, b, c});
  return ok;
}

} // namespace

void CADShape::RememberTightBox(const CADShape& shape, const glm::dvec3& min,
                                const glm::dvec3& max) {
  if (!shape.IsValid())
    return;
  shape.m_boxMin[1] = min;
  shape.m_boxMax[1] = max;
  shape.m_boxValid[1] = true;
  TheLocatedBoxCache().Store(shape.m_shape, min, max);
}

bool CADShape::HasTightBox() const { return m_boxValid[1]; }

bool CADShape::HasVolume() const {
  if (!IsValid() || !VolumeCache::Rigid(m_shape))
    return true; // nothing a memo would keep
  return TheVolumeCache().Find(m_shape).has_value();
}

void CADShape::OwnIntegralUnmemoized(cad::Integral& out) const {
  out = cad::Integral{};
  if (!IsValid())
    return;
  cad::IntegrateOptions o; // the volume alone, as Volume() takes it
  o.area = false;
  out = cad::Integrate(VolumeCache::Own(m_shape), o);
}

void CADShape::RememberOwnIntegral(const CADShape& shape,
                                   const cad::Integral& own) {
  if (!shape.IsValid() || !VolumeCache::Rigid(shape.m_shape))
    return;
  TheVolumeCache().Store(shape.m_shape, own, /*hasArea=*/false);
}

namespace {
thread_local size_t t_tightBoxesComputed = 0;
} // namespace

size_t CADShape::TightBoxesComputedOnThisThread() {
  return t_tightBoxesComputed;
}

void CADShape::SetSharedTightBoxCapacityForTest(size_t capacity) {
  LocatedBoxCache& b = TheLocatedBoxCache();
  std::lock_guard<std::mutex> lock(b.mutex);
  b.capacity = capacity == 0 ? LocatedBoxCache::kCapacity : capacity;
  while (b.order.size() > b.capacity) {
    b.entries.erase(b.order.front());
    b.order.pop_front();
  }
}

size_t CADShape::SharedTightBoxCount() { return TheLocatedBoxCache().Size(); }

void CADShape::ForgetSharedTightBoxes() {
  TheLocatedBoxCache().Clear();
  TheFaceBoxCache().Clear();
}

size_t CADShape::SharedFaceBoxCount() { return TheFaceBoxCache().Size(); }

size_t CADShape::FaceFramesComputedOnThisThread() {
  return t_faceFramesComputed;
}

size_t CADShape::SharedFaceFrameCount() { return TheFaceFrameCache().Size(); }

CADShape::HeldCounts CADShape::MemoHeldShapes() {
  HeldCounts n;
  {
    VolumeCache& v = TheVolumeCache();
    std::lock_guard<std::mutex> lock(v.mutex);
    for (const auto& [key, entry] : v.entries)
      n[key]++;
  }
  {
    LocatedBoxCache& b = TheLocatedBoxCache();
    std::lock_guard<std::mutex> lock(b.mutex);
    for (const auto& [key, entry] : b.entries)
      n[key.tshape]++;
  }
  {
    FaceFrameCache& r = TheFaceFrameCache();
    std::lock_guard<std::mutex> lock(r.mutex);
    for (const auto& [key, entry] : r.entries)
      n[key.tshape]++;
  }
  {
    FaceTableCache& t = TheFaceTableCache();
    std::lock_guard<std::mutex> lock(t.mutex);
    for (const auto& [key, entry] : t.entries)
      n[key.tshape]++;
  }
  FaceBoxCache& f = TheFaceBoxCache();
  std::lock_guard<std::mutex> lock(f.mutex);
  for (const auto& [key, entry] : f.entries)
    n[entry.keepAlive.TShape().get()]++;
  return n;
}

size_t CADShape::ForgetUnheldShapes(const HeldCounts& alsoHeld) {
  VolumeCache& v = TheVolumeCache();
  LocatedBoxCache& b = TheLocatedBoxCache();
  FaceBoxCache& f = TheFaceBoxCache();
  FaceFrameCache& r = TheFaceFrameCache();
  FaceTableCache& t = TheFaceTableCache();
  std::scoped_lock lock(v.mutex, b.mutex, f.mutex, r.mutex, t.mutex);
  // How many handles the memos hold on each TShape: an entry goes
  // when those, and what `alsoHeld` counts, are all the handles there are.
  std::unordered_map<const TopoDS_TShape*, size_t> ours;
  for (const auto& [key, entry] : v.entries)
    ours[key]++;
  for (const auto& [key, entry] : b.entries)
    ours[key.tshape]++;
  for (const auto& [key, entry] : f.entries)
    ours[entry.keepAlive.TShape().get()]++;
  for (const auto& [key, entry] : r.entries)
    ours[key.tshape]++;
  for (const auto& [key, entry] : t.entries)
    ours[key.tshape]++;
  std::unordered_set<const TopoDS_TShape*> gone;
  for (const auto& [t, n] : ours) {
    const Standard_Transient* h = t;
    const auto other = alsoHeld.find(t);
    const size_t theirs = other == alsoHeld.end() ? 0 : other->second;
    if (h->GetRefCount() <= static_cast<int>(n + theirs))
      gone.insert(t);
  }
  if (gone.empty())
    return 0;
  std::erase_if(v.entries,
                [&](const auto& e) { return gone.contains(e.first); });
  std::erase_if(v.order, [&](const auto* k) { return gone.contains(k); });
  std::erase_if(b.entries,
                [&](const auto& e) { return gone.contains(e.first.tshape); });
  std::erase_if(b.order,
                [&](const auto& k) { return gone.contains(k.tshape); });
  std::erase_if(f.order, [&](const auto& k) {
    const auto it = f.entries.find(k);
    return it != f.entries.end() &&
           gone.contains(it->second.keepAlive.TShape().get());
  });
  std::erase_if(f.entries, [&](const auto& e) {
    return gone.contains(e.second.keepAlive.TShape().get());
  });
  std::erase_if(r.entries,
                [&](const auto& e) { return gone.contains(e.first.tshape); });
  std::erase_if(r.order,
                [&](const auto& k) { return gone.contains(k.tshape); });
  std::erase_if(t.entries,
                [&](const auto& e) { return gone.contains(e.first.tshape); });
  std::erase_if(t.order,
                [&](const auto& k) { return gone.contains(k.tshape); });
  return gone.size();
}

CADShape CADShape::DetachedUnlocated(bool withMesh) const {
  if (m_shape.IsNull())
    return CADShape();
  try {
    BRepBuilderAPI_Copy copier(m_shape.Located(TopLoc_Location()),
                               /*copyGeom=*/Standard_True, withMesh);
    if (copier.IsDone())
      return CADShape(copier.Shape());
  } catch (const Standard_Failure&) {
  }
  return CADShape();
}

CADShape CADShape::LocatedLike(const CADShape& like) const {
  if (m_shape.IsNull() || like.m_shape.IsNull())
    return CADShape();
  return CADShape(m_shape.Located(like.m_shape.Location()));
}

const void* CADShape::GeometryId() const {
  return m_shape.IsNull() ? nullptr
                          : static_cast<const void*>(m_shape.TShape().get());
}

bool CADShape::SameGeometryAs(const CADShape& other) const {
  if (m_shape.IsNull() || other.m_shape.IsNull())
    return false;
  return m_shape.IsEqual(other.m_shape);
}

double CADShape::Volume() const {
  if (!IsValid())
    return 0.0;
  return Measured(m_shape, false).volume;
}

int CADShape::SolidCount() const {
  if (m_shape.IsNull())
    return 0;
  int count = 0;
  for (TopExp_Explorer ex(m_shape, TopAbs_SOLID); ex.More(); ex.Next())
    count++;
  return count;
}

int CADShape::OpenPieces() const {
  if (m_shape.IsNull())
    return 0;
  int count = 0;
  for (TopExp_Explorer ex(m_shape, TopAbs_SHELL, TopAbs_SOLID); ex.More();
       ex.Next())
    count++;
  for (TopExp_Explorer ex(m_shape, TopAbs_FACE, TopAbs_SHELL); ex.More();
       ex.Next())
    count++;
  return count;
}

std::vector<CADShape> CADShape::SplitOpenPieces() const {
  std::vector<CADShape> out;
  if (m_shape.IsNull())
    return out;
  for (TopExp_Explorer ex(m_shape, TopAbs_SHELL, TopAbs_SOLID); ex.More();
       ex.Next())
    out.emplace_back(ex.Current());
  for (TopExp_Explorer ex(m_shape, TopAbs_FACE, TopAbs_SHELL); ex.More();
       ex.Next())
    out.emplace_back(ex.Current());
  for (TopExp_Explorer ex(m_shape, TopAbs_SOLID); ex.More(); ex.Next())
    out.emplace_back(ex.Current());
  return out;
}

int CADShape::FaceCount() const {
  if (m_shape.IsNull())
    return 0;
  int count = 0;
  for (TopExp_Explorer ex(m_shape, TopAbs_FACE); ex.More(); ex.Next())
    count++;
  return count;
}

bool CADShape::ComputeMassProps(MassProps& out) const {
  if (!IsValid())
    return false;

  const cad::Integral m = Measured(m_shape, true);
  out.volume = m.volume;
  out.centerOfMass = m.centerOfMass;
  for (int r = 0; r < 3; r++)
    for (int c = 0; c < 3; c++)
      out.inertia[r][c] = m.inertia[r][c];
  out.surfaceArea = m.area;
  out.volumeUncertainty = m.volumeUncertainty;
  out.areaUncertainty = m.areaUncertainty;
  out.centerUncertainty = m.centerUncertainty;
  out.inertiaUncertainty = m.inertiaUncertainty;
  out.unconvergedFaces = m.unconverged;
  return true;
}

namespace {

// The tight box, face by face. `AddOptimal` bounds a face's surface over the
// face's UV RECTANGLE, which on a trimmed elementary surface holds more of
// the surface than the face keeps: a sphere's cap left by a cut, turned 72
// degrees by a pattern, read 4.5 mm past every point of the body. On a
// plane, cylinder or cone a linear function (a coordinate) has no critical
// point inside a face that is not also reached on its boundary (it is linear
// along every ruling), so the face's edges and vertices bound it exactly; on
// a sphere the only interior extremes are the six points centre +- r along
// an axis, kept when they are on the face. Every other surface (torus,
// B-spline, revolution, offset) is bounded by AddOptimal as before.
//
// A curved face the memo does not hold is not bounded here: it goes to
// `pending`, and AddTight bounds those side by side (BoundCurvedFace).
void AddTightFace(const TopoDS_Face& face, Bnd_Box& box,
                  TopTools_IndexedMapOfShape& edges, bool memo,
                  std::vector<TopoDS_Face>& pending) {
  BRepAdaptor_Surface surf(face, /*restriction=*/Standard_False);
  const GeomAbs_SurfaceType type = surf.GetType();
  bool bounded = false;
  if (type == GeomAbs_Plane || type == GeomAbs_Cylinder ||
      type == GeomAbs_Cone || type == GeomAbs_Sphere) {
    // The edges go to `edges`, each bounded once though two faces hold it.
    for (TopExp_Explorer e(face, TopAbs_EDGE); e.More(); e.Next()) {
      const TopoDS_Edge& edge = TopoDS::Edge(e.Current());
      if (BRep_Tool::Degenerated(edge))
        continue;
      edges.Add(edge);
      bounded = true;
    }
    for (TopExp_Explorer v(face, TopAbs_VERTEX); v.More(); v.Next()) {
      box.Add(BRep_Tool::Pnt(TopoDS::Vertex(v.Current())));
      bounded = true;
    }
  }
  if (!bounded) { // another surface, or no boundary to bound it by
    // AddOptimal samples the surface's second derivatives, and an offset
    // surface has none where its normal is undefined: a shell's wall on a
    // fuzz design threw "GeomEvaluator_OffsetSurface::CalculateD2(): Unable
    // to calculate normal" at one orientation of the body and not at
    // another, which refused mass_properties' own-axes box. Such a face is
    // bounded as plain `Add` bounds it (the basis surface's box grown by
    // the offset): looser, never smaller than the face.
    Bnd_Box own;
    const std::optional<FaceBoxCache::Key> key =
        memo ? FaceBoxCache::KeyOf(face) : std::nullopt;
    if (key && TheFaceBoxCache().Find(*key, own)) {
      box.Add(own);
      return;
    }
    pending.push_back(face);
    return;
  }
  if (type != GeomAbs_Sphere)
    return;
  const gp_Sphere sphere = surf.Sphere();
  BRepTopAdaptor_FClass2d inside(face, Precision::PConfusion());
  // The face's u may run past 2 pi (a periodic face is not wrapped).
  double u0, u1, v0, v1;
  BRepTools::UVBounds(face, u0, u1, v0, v1);
  for (int axis = 0; axis < 3; ++axis)
    for (const double sign : {-1.0, 1.0}) {
      gp_XYZ d(0.0, 0.0, 0.0);
      d.SetCoord(axis + 1, sign * sphere.Radius());
      const gp_Pnt p(sphere.Location().XYZ() + d);
      double u = 0.0, v = 0.0;
      ElSLib::Parameters(sphere, p, u, v);
      bool on = false;
      for (const double shift : {-2.0 * M_PI, 0.0, 2.0 * M_PI}) {
        const double uu = u + shift;
        if (uu < u0 - Precision::PConfusion() ||
            uu > u1 + Precision::PConfusion())
          continue;
        const TopAbs_State st = inside.Perform(gp_Pnt2d(uu, v));
        if (st == TopAbs_IN || st == TopAbs_ON) {
          on = true;
          break;
        }
      }
      if (on)
        box.Add(p);
    }
}

// One curved face's own box (AddTightFace's "another surface").
Bnd_Box BoundCurvedFace(const TopoDS_Face& face) {
  Bnd_Box own;
  try {
    BRepBndLib::AddOptimal(face, own, /*useTriangulation=*/Standard_False,
                           /*useShapeTolerance=*/Standard_False);
  } catch (const Standard_Failure&) {
    own.SetVoid();
    BRepBndLib::Add(face, own, /*useTriangulation=*/Standard_False);
  }
  return own;
}

// `memo`: read and write the curved faces' memo (FaceBoxCache).
//
// The curved faces the memo does not hold are bounded on parallel::For
// workers, each its own box, and the boxes joined afterwards: a box's union
// is a minimum and a maximum per coordinate, so the order they are joined in
// changes no bit of it. AddOptimal searches each face's surface for its
// extremes (a swarm over a torus or a B-spline), and a body turned into a
// frame nothing has asked about -- mass_properties' own-axes box of every
// part -- pays for all its faces: 20 s of the Formula Student car's 30 s of
// mass_properties, one face after another on the calling thread
// (docs/modeling/README.md#bounding-boxes-are-memoized-on-the-shape). The
// workers read the faces' geometry and write nothing to the shape, as
// WarmTightBoxes' and the integrator's do; the memo is written here.
void AddTight(const TopoDS_Shape& shape, Bnd_Box& box, bool memo) {
  TopTools_IndexedMapOfShape edges;
  std::vector<TopoDS_Face> pending;
  for (TopExp_Explorer f(shape, TopAbs_FACE); f.More(); f.Next())
    AddTightFace(TopoDS::Face(f.Current()), box, edges, memo, pending);
  if (!pending.empty()) {
    std::vector<Bnd_Box> own(pending.size());
    if (pending.size() == 1)
      own[0] = BoundCurvedFace(pending[0]);
    else
      parallel::For(pending.size(),
                    [&](size_t i) { own[i] = BoundCurvedFace(pending[i]); });
    for (size_t i = 0; i < pending.size(); i++) {
      if (memo)
        if (const auto key = FaceBoxCache::KeyOf(pending[i]))
          TheFaceBoxCache().Store(*key, pending[i], own[i]);
      box.Add(own[i]);
    }
  }
  for (int i = 1; i <= edges.Extent(); ++i)
    BRepBndLib::AddOptimal(edges(i), box, /*useTriangulation=*/Standard_False,
                           /*useShapeTolerance=*/Standard_False);
  // What no face holds, as AddOptimal takes it: free edges, then vertices.
  for (TopExp_Explorer e(shape, TopAbs_EDGE, TopAbs_FACE); e.More(); e.Next())
    BRepBndLib::AddOptimal(e.Current(), box, Standard_False, Standard_False);
  for (TopExp_Explorer v(shape, TopAbs_VERTEX, TopAbs_EDGE); v.More(); v.Next())
    box.Add(BRep_Tool::Pnt(TopoDS::Vertex(v.Current())));
}

} // namespace

// The same AddTight GetBoundingBox(tight) runs, so a box a worker computes
// on a copy is the box the shape itself would have memoized. It was
// AddOptimal, which bounds a trimmed elementary face by its UV rectangle:
// a remembered box could be bigger than the one a cold ask computes.
void CADShape::ExactBoxUnmemoized(glm::dvec3& min, glm::dvec3& max) const {
  min = max = glm::dvec3(0.0);
  if (m_shape.IsNull())
    return;
  Bnd_Box box;
  AddTight(m_shape, box, /*memo=*/false);
  if (box.IsVoid())
    return;
  double xmin, ymin, zmin, xmax, ymax, zmax;
  box.Get(xmin, ymin, zmin, xmax, ymax, zmax);
  min = glm::dvec3(xmin, ymin, zmin);
  max = glm::dvec3(xmax, ymax, zmax);
}

// Memoized ON THE SHAPE, one slot per flavour (see the header for why a
// remembered box cannot go stale, and for the warm-single-threaded rule).
//
// An OUTSIDE cache keyed on PlacementId was tried before this and removed,
// and the difference is the whole point: PlacementId is derived from the
// TShape's ADDRESS, which the allocator recycles, so a freed shape's box
// could be handed to whatever landed on that address next — it showed up as
// the determinism test failing under a parallel run and passing alone. A slot
// that lives in the shape has no key to collide: it is reachable only from
// the object whose TShape it describes, and that object is what keeps the
// TShape alive.
void CADShape::GetBoundingBox(glm::dvec3& min, glm::dvec3& max,
                              bool tight) const {
  if (!IsValid()) {
    min = max = glm::dvec3(0.0);
    return;
  }

  const int slot = tight ? 1 : 0;
  if (m_boxValid[slot]) {
    min = m_boxMin[slot];
    max = m_boxMax[slot];
    return;
  }

  // Another object holding this TShape at this location may have paid for
  // it already (TheLocatedBoxCache).
  if (tight && TheLocatedBoxCache().Find(m_shape, min, max)) {
    m_boxMin[slot] = min;
    m_boxMax[slot] = max;
    m_boxValid[slot] = true;
    return;
  }

  Bnd_Box box;
  // NOT from the triangulation. `Add` uses one when the shape has been meshed
  // and inflates the box by its deflection, so a part with a single curved
  // face grew ~4 um the first time anything drew or sectioned it. Nothing
  // that reads a bounding box wants an answer that depends on whether the
  // shape has been rendered yet: CAM derives the stock, the rapid height and
  // every depth from this box, and a job generated before the first mesh was
  // then verified against a stock 4 um taller than the one it was cut for —
  // reporting a legitimate rapid to the top of the stock as a rapid THROUGH
  // material, twelve times.
  if (tight) {
    // AddOptimal evaluates the surfaces. Plain `Add` bounds a B-spline by its
    // CONTROL POINTS, which for a swept surface lie well outside it: a
    // four-turn helical spring of radius 11 with 3.2 mm wire — true extent
    // +-12.6 — came back as -24.76..15.34, sixty per cent too big, while an
    // analytic cylinder was exact.
    //
    // It costs: uncached it took the air-cooled engine's build from 1.6 s to
    // 4.2 s. The memo above pays the first ask back on every later one, but a
    // build asks about each new shape ONCE, so the flag still earns its place
    // — see the header.
    //
    // Face by face (AddTight): AddOptimal bounds a trimmed elementary face
    // by its UV rectangle, more of the sphere than a cut left.
    AddTight(m_shape, box, /*memo=*/true);
    t_tightBoxesComputed++;
  } else {
    BRepBndLib::Add(m_shape, box, /*useTriangulation=*/Standard_False);
  }

  if (!box.IsVoid()) {
    double xmin, ymin, zmin, xmax, ymax, zmax;
    box.Get(xmin, ymin, zmin, xmax, ymax, zmax);
    min = glm::dvec3(xmin, ymin, zmin);
    max = glm::dvec3(xmax, ymax, zmax);
  } else {
    min = max = glm::dvec3(0.0);
  }
  // A void box is remembered too: it is an answer, and re-deriving it costs
  // the same full traversal as any other.
  m_boxMin[slot] = min;
  m_boxMax[slot] = max;
  m_boxValid[slot] = true;
  if (tight)
    TheLocatedBoxCache().Store(m_shape, min, max);
}

void CADShape::WarmTightBoxes(const std::vector<const CADShape*>& shapes) {
  struct Item {
    const CADShape* shape = nullptr;
    glm::dvec3 lo{0.0}, hi{0.0};
    bool ok = false;
  };
  std::vector<Item> items;
  std::unordered_set<const CADShape*> seen;
  for (const CADShape* s : shapes) {
    if (s == nullptr || !s->IsValid() || s->m_boxValid[1] ||
        !seen.insert(s).second)
      continue;
    glm::dvec3 lo, hi;
    if (TheLocatedBoxCache().Find(s->m_shape, lo, hi)) {
      s->m_boxMin[1] = lo;
      s->m_boxMax[1] = hi;
      s->m_boxValid[1] = true;
      continue;
    }
    items.push_back({s});
  }
  if (items.size() < 2) { // nothing to share out
    for (const Item& it : items) {
      glm::dvec3 lo, hi;
      it.shape->GetBoundingBox(lo, hi, /*tight=*/true);
    }
    return;
  }
  t_tightBoxesComputed += items.size(); // a failed one is counted again
  // One group per TShape, as PrewarmTessellations groups its meshing: two
  // located copies of one TShape are bounded by the same worker.
  std::unordered_map<const void*, std::vector<size_t>> byTShape;
  for (size_t i = 0; i < items.size(); i++)
    byTShape[items[i].shape->m_shape.TShape().get()].push_back(i);
  std::vector<const std::vector<size_t>*> groups;
  groups.reserve(byTShape.size());
  for (const auto& [tshape, members] : byTShape)
    groups.push_back(&members);
  parallel::For(groups.size(), [&](size_t g) {
    for (const size_t i : *groups[g]) {
      Item& it = items[i];
      Bnd_Box box;
      try {
        AddTight(it.shape->m_shape, box, /*memo=*/true);
      } catch (const Standard_Failure&) {
        continue; // left to GetBoundingBox below, on this thread
      }
      if (!box.IsVoid()) {
        double xmin, ymin, zmin, xmax, ymax, zmax;
        box.Get(xmin, ymin, zmin, xmax, ymax, zmax);
        it.lo = glm::dvec3(xmin, ymin, zmin);
        it.hi = glm::dvec3(xmax, ymax, zmax);
      }
      it.ok = true;
    }
  });
  // The memos, on this thread: what GetBoundingBox would have stored.
  for (const Item& it : items) {
    if (!it.ok) {
      glm::dvec3 lo, hi;
      it.shape->GetBoundingBox(lo, hi, /*tight=*/true);
      continue;
    }
    it.shape->m_boxMin[1] = it.lo;
    it.shape->m_boxMax[1] = it.hi;
    it.shape->m_boxValid[1] = true;
    TheLocatedBoxCache().Store(it.shape->m_shape, it.lo, it.hi);
  }
}

CADShape CADShape::Union(const CADShape& other) const {
  if (!IsValid() || !other.IsValid())
    return CADShape();

  BRepAlgoAPI_Fuse fuse(m_shape, other.m_shape);
  if (fuse.IsDone()) {
    return CADShape(fuse.Shape());
  }
  return CADShape();
}

CADShape CADShape::Intersection(const CADShape& other) const {
  if (!IsValid() || !other.IsValid())
    return CADShape();

  BRepAlgoAPI_Common common(m_shape, other.m_shape);
  if (common.IsDone()) {
    return CADShape(common.Shape());
  }
  return CADShape();
}

CADShape CADShape::Difference(const CADShape& other) const {
  if (!IsValid() || !other.IsValid())
    return CADShape();

  BRepAlgoAPI_Cut cut(m_shape, other.m_shape);
  if (cut.IsDone()) {
    return CADShape(cut.Shape());
  }
  return CADShape();
}

// The memoized boxes, carried onto a copy moved by quarter turns: a basis
// whose every entry is 0 or +-1 only permutes and flips the axes, so the
// copy's tight box is this one's, permuted -- exactly, nothing evaluated. A
// CAM setup frames every body through such a move (laid on a face, flipped,
// a placement turned 90 degrees) and each framed copy used to recompute its
// tight box from the surfaces: seconds on a turned blank's tori, every time a
// job tab was opened. Any other angle leaves the copy cold, as before.
void CADShape::CarryBoxes(const glm::dmat3& basis, const glm::dvec3& shift,
                          CADShape& to) const {
  for (int c = 0; c < 3; c++)
    for (int r = 0; r < 3; r++) {
      const double v = std::abs(basis[c][r]);
      if (v > 1e-5 && std::abs(v - 1.0) > 1e-5)
        return;
    }
  // The TIGHT box only: it is the surfaces' true extent, which a quarter
  // turn permutes exactly. The conservative one is bounded in the frame it
  // was taken in, and carried it would depend on which way the shape had
  // been turned first.
  for (const int slot : {1}) {
    if (!m_boxValid[slot])
      continue;
    glm::dvec3 lo(0.0), hi(0.0);
    for (int r = 0; r < 3; r++) {
      // Row r of the rotated box: the one source axis c that lands on r.
      for (int c = 0; c < 3; c++) {
        const double e = std::round(basis[c][r]);
        if (e == 0.0)
          continue;
        const double a = e * m_boxMin[slot][c], b = e * m_boxMax[slot][c];
        lo[r] = std::min(a, b) + shift[r];
        hi[r] = std::max(a, b) + shift[r];
      }
    }
    to.m_boxValid[slot] = true;
    to.m_boxMin[slot] = lo;
    to.m_boxMax[slot] = hi;
  }
}

CADShape CADShape::Transformed(const glm::dmat4& m) const {
  if (m_shape.IsNull())
    return CADShape();
  gp_Trsf t;
  const glm::dmat3 basis(m);
  // Is this a plain rotation+translation? Columns unit-length and a positive
  // determinant. Occurrence placements always are; mirrors and anything
  // exotic take the general path below.
  const double det = glm::determinant(basis);
  const bool rigid = det > 0.0 && std::abs(det - 1.0) < 1e-3 &&
                     std::abs(glm::length(basis[0]) - 1.0) < 1e-3 &&
                     std::abs(glm::length(basis[1]) - 1.0) < 1e-3 &&
                     std::abs(glm::length(basis[2]) - 1.0) < 1e-3;
  try {
    if (rigid) {
      // Hand OCC an EXACTLY orthonormal rotation. Routed through SetValues,
      // the rounding in a rotation matrix makes OCC infer a scale factor a
      // hair off 1 — measured: 0.99999998859 for a 45-degree rotation held
      // in float — and
      // TopoDS_Shape::Moved() refuses to move a shape by a scaled location
      // ("Moving with scaling transformation is forbidden").
      //
      // Which version you have decides whether that matters: constructing the
      // TopLoc_Location succeeds on both 7.6.3 and 7.9.3, and 7.9.3 then
      // MOVES by it happily, while 7.6.3 throws on the same input. Both were
      // measured with the same matrix. So this is not the kernel being picky;
      // it is us having always produced a technically-scaled placement that
      // one version forgave.
      const glm::dquat q = glm::normalize(glm::quat_cast(basis));
      t.SetRotation(gp_Quaternion(q.x, q.y, q.z, q.w));
      t.SetTranslationPart(gp_Vec(m[3][0], m[3][1], m[3][2]));
    } else {
      // glm is column-major (m[col][row]); SetValues wants row-major 3x4.
      t.SetValues(m[0][0], m[1][0], m[2][0], m[3][0], m[0][1], m[1][1], m[2][1],
                  m[3][1], m[0][2], m[1][2], m[2][2], m[3][2]);
    }
  } catch (const Standard_Failure&) {
    return CADShape(m_shape); // sheared matrix: OCC can't represent it
  }
  if (rigid) {
    // A pure placement: attach it as a LOCATION, which copies no geometry.
    try {
      CADShape moved(m_shape.Moved(TopLoc_Location(t)));
      CarryBoxes(basis, glm::dvec3(m[3]), moved);
      return moved;
    } catch (const Standard_Failure&) {
      // Moved() enforces "no scaling" and throws Standard_Failure, which is
      // NOT a std::exception — uncaught, it took the whole application down
      // rather than one operation.
      return CADShape(m_shape);
    }
  }
  // Mirrors and anything else non-rigid: APPLY the transform to the geometry.
  // A location cannot carry them — Moved() refuses any scale factor that is
  // not 1, and a mirror's is -1, so OCC 7.6 threw and this returned the shape
  // UNMIRRORED. Silently: a mirrored part came back the wrong handedness and
  // nothing noticed until a drawing looked wrong. (7.9.3 accepts -1 there,
  // which is why it only broke on Ubuntu.)
  try {
    BRepBuilderAPI_Transform xform(m_shape, t, /*copy=*/Standard_True);
    if (xform.IsDone())
      return CADShape(xform.Shape());
  } catch (const Standard_Failure&) {
    // fall through
  }
  return CADShape(m_shape);
}

void CADShape::Translate(const glm::dvec3& offset) {
  if (!IsValid())
    return;

  gp_Trsf transform;
  transform.SetTranslation(gp_Vec(offset.x, offset.y, offset.z));

  BRepBuilderAPI_Transform transformer(m_shape, transform);
  if (transformer.IsDone()) {
    SetShape(transformer.Shape());
  }
}

void CADShape::Rotate(const glm::dvec3& axis, double angle) {
  if (!IsValid())
    return;

  gp_Ax1 rotationAxis(gp_Pnt(0, 0, 0), gp_Dir(axis.x, axis.y, axis.z));
  gp_Trsf transform;
  transform.SetRotation(rotationAxis, angle);

  BRepBuilderAPI_Transform transformer(m_shape, transform);
  if (transformer.IsDone()) {
    SetShape(transformer.Shape());
  }
}

void CADShape::Scale(double factor) {
  if (!IsValid())
    return;

  gp_Trsf transform;
  transform.SetScale(gp_Pnt(0, 0, 0), factor);

  BRepBuilderAPI_Transform transformer(m_shape, transform);
  if (transformer.IsDone()) {
    SetShape(transformer.Shape());
  }
}

void CADShape::RotateAbout(const glm::dvec3& point, const glm::dvec3& dir,
                           double angle) {
  if (!IsValid())
    return;

  gp_Ax1 axis(gp_Pnt(point.x, point.y, point.z), gp_Dir(dir.x, dir.y, dir.z));
  gp_Trsf transform;
  transform.SetRotation(axis, angle);

  BRepBuilderAPI_Transform transformer(m_shape, transform);
  if (transformer.IsDone()) {
    SetShape(transformer.Shape());
  }
}

void CADShape::Mirror(const glm::dvec3& point, const glm::dvec3& normal) {
  if (!IsValid())
    return;

  // The gp_Ax2's XY plane is the mirror plane; its main direction = normal.
  gp_Ax2 plane(gp_Pnt(point.x, point.y, point.z),
               gp_Dir(normal.x, normal.y, normal.z));
  gp_Trsf transform;
  transform.SetMirror(plane);

  BRepBuilderAPI_Transform transformer(m_shape, transform);
  if (transformer.IsDone()) {
    SetShape(transformer.Shape());
  }
}

CADShape CADShape::CompoundOf(const std::vector<CADShape>& parts) {
  TopoDS_Compound compound;
  BRep_Builder builder;
  builder.MakeCompound(compound);
  int added = 0;
  for (const CADShape& p : parts) {
    if (!p.IsValid())
      continue;
    builder.Add(compound, p.GetShape());
    added++;
  }
  if (added == 0)
    return CADShape();
  return CADShape(compound);
}

CADShape CADShape::UnionOf(const std::vector<CADShape>& parts,
                           std::vector<std::vector<size_t>>* fused) {
  if (fused)
    fused->clear();
  std::vector<const CADShape*> valid;
  for (const CADShape& p : parts)
    if (p.IsValid())
      valid.push_back(&p);
  if (valid.size() != parts.size() || valid.empty())
    return CADShape(); // as Union: an invalid operand, no union
  if (valid.size() == 1)
    return *valid[0];
  // Which parts may touch: their (conservative, tolerance-wide) boxes meet.
  const size_t n = valid.size();
  std::vector<glm::dvec3> lo(n), hi(n);
  for (size_t i = 0; i < n; ++i) {
    valid[i]->GetBoundingBox(lo[i], hi[i]);
    lo[i] -= glm::dvec3(Precision::Confusion());
    hi[i] += glm::dvec3(Precision::Confusion());
  }
  std::vector<size_t> parent(n);
  std::iota(parent.begin(), parent.end(), size_t{0});
  const auto find = [&](size_t x) {
    while (parent[x] != x)
      x = parent[x] = parent[parent[x]];
    return x;
  };
  for (size_t i = 0; i < n; ++i)
    for (size_t j = i + 1; j < n; ++j)
      if (glm::all(glm::lessThanEqual(lo[i], hi[j])) &&
          glm::all(glm::lessThanEqual(lo[j], hi[i]))) {
        // The smaller root wins, so a group is named by its first part.
        const size_t a = find(i), b = find(j);
        parent[std::max(a, b)] = std::min(a, b);
      }
  std::vector<std::vector<size_t>> groups(n);
  for (size_t i = 0; i < n; ++i)
    groups[find(i)].push_back(i);
  std::vector<CADShape> pieces;
  for (const std::vector<size_t>& g : groups) {
    if (g.empty())
      continue;
    if (g.size() == 1) {
      pieces.push_back(*valid[g[0]]);
      continue;
    }
    if (fused)
      fused->push_back(g);
    try {
      TopTools_ListOfShape args, tools;
      args.Append(valid[g[0]]->GetShape());
      for (size_t k = 1; k < g.size(); ++k)
        tools.Append(valid[g[k]]->GetShape());
      BRepAlgoAPI_Fuse fuse;
      fuse.SetArguments(args);
      fuse.SetTools(tools);
      fuse.SetNonDestructive(Standard_True);
      fuse.Build();
      if (!fuse.IsDone() || fuse.Shape().IsNull())
        return CADShape();
      pieces.emplace_back(fuse.Shape());
    } catch (const Standard_Failure&) {
      return CADShape();
    }
  }
  return pieces.size() == 1 ? pieces[0] : CompoundOf(pieces);
}

std::vector<CADShape> CADShape::SplitSolids() const {
  std::vector<CADShape> solids;
  if (!IsValid())
    return solids;
  for (TopExp_Explorer exp(m_shape, TopAbs_SOLID); exp.More(); exp.Next()) {
    solids.emplace_back(exp.Current());
  }
  // A lone solid isn't wrapped in a compound, but TopExp still yields it;
  // if somehow nothing was found, fall back to the shape itself.
  if (solids.empty()) {
    solids.push_back(*this);
  }
  return solids;
}

bool CADShape::FacePlane(int faceIndex, glm::dvec3& center, glm::dvec3& normal,
                         glm::dvec3& uAxis) const {
  if (!IsValid() || faceIndex < 0)
    return false;
  return MemoFaceFrame(m_shape, faceIndex, 0, center, normal, uAxis, [&] {
    return FacePlaneComputed(faceIndex, center, normal, uAxis);
  });
}

bool CADShape::FacePlaneComputed(int faceIndex, glm::dvec3& center,
                                 glm::dvec3& normal, glm::dvec3& uAxis) const {
  if (!IsValid() || faceIndex < 0)
    return false;

  // The same order GenerateMesh / the ElementMap / picking use.
  const TopoDS_Face face = FaceAtIndex(m_shape, faceIndex);
  if (face.IsNull())
    return false;

  BRepAdaptor_Surface surf(face);
  const bool analyticPlane = surf.GetType() == GeomAbs_Plane;
  const Handle(Geom_Surface) gs = BRep_Tool::Surface(face);
  if (!analyticPlane) {
    if (gs.IsNull())
      return false;
    GeomLib_IsPlanarSurface planar(gs, 1.0e-4);
    if (!planar.IsPlanar())
      return false;
  }

  // Centroid.
  GProp_GProps props;
  BRepGProp::SurfaceProperties(face, props);
  const gp_Pnt c = props.CentreOfMass();
  center = glm::dvec3(c.X(), c.Y(), c.Z());

  // The plane's surface normal, then the face orientation for the outward
  // sense. The AXIS is the surface normal only when the plane's frame is
  // right-handed; a revolve's end faces often carry a left-handed one, and
  // taking the axis there pointed the normal into the solid -- a turned
  // piece laid "underside up" was clamped underside down.
  gp_Dir nd(0, 0, 1);
  if (analyticPlane) {
    nd = surf.Plane().Axis().Direction();
    if (!surf.Plane().Position().Direct())
      nd.Reverse();
  } else {
    Standard_Real u0 = 0.0, u1 = 0.0, v0 = 0.0, v1 = 0.0;
    BRepTools::UVBounds(face, u0, u1, v0, v1);
    Standard_Real u = 0.5 * (u0 + u1), v = 0.5 * (v0 + v1);
    GeomAPI_ProjectPointOnSurf proj(c, gs, u0, u1, v0, v1);
    if (proj.IsDone() && proj.NbPoints() > 0)
      proj.LowerDistanceParameters(u, v);
    GeomLProp_SLProps sl(gs, u, v, 1, 1e-7);
    if (!sl.IsNormalDefined())
      return false;
    nd = sl.Normal();
  }
  glm::dvec3 n(nd.X(), nd.Y(), nd.Z());
  if (face.Orientation() == TopAbs_REVERSED)
    n = -n;
  normal = glm::normalize(n);

  // Deterministic in-plane u-axis (matches the sketch-on-face baking
  // heuristic), so the sketch frame is stable across upstream edits.
  glm::dvec3 u =
      std::abs(normal.y) < 0.9 ? glm::dvec3(0, 1, 0) : glm::dvec3(1, 0, 0);
  uAxis = glm::normalize(u - glm::dot(u, normal) * normal);
  return true;
}

bool CADShape::FaceExtent(int faceIndex, const glm::dvec3& origin,
                          const glm::dvec3& u, const glm::dvec3& v,
                          glm::dvec2& lo, glm::dvec2& hi) const {
  if (!IsValid() || faceIndex < 0)
    return false;
  // The same order GenerateMesh / the ElementMap / picking use.
  const TopoDS_Face face = FaceAtIndex(m_shape, faceIndex);
  if (face.IsNull())
    return false;
  lo = glm::dvec2(std::numeric_limits<double>::max());
  hi = glm::dvec2(std::numeric_limits<double>::lowest());
  // Sampled, not a bounding box of the edge curves: an arc's box is its
  // circle's, and a face's extent is what its outline actually reaches.
  constexpr int kSamples = 32;
  for (TopExp_Explorer e(face, TopAbs_EDGE); e.More(); e.Next()) {
    const TopoDS_Edge& edge = TopoDS::Edge(e.Current());
    if (BRep_Tool::Degenerated(edge))
      continue;
    BRepAdaptor_Curve c(edge);
    const double t0 = c.FirstParameter(), t1 = c.LastParameter();
    for (int k = 0; k <= kSamples; k++) {
      const gp_Pnt p = c.Value(t0 + (t1 - t0) * k / kSamples);
      const glm::dvec3 d = glm::dvec3(p.X(), p.Y(), p.Z()) - origin;
      const glm::dvec2 uv(glm::dot(d, u), glm::dot(d, v));
      lo = glm::min(lo, uv);
      hi = glm::max(hi, uv);
    }
  }
  return lo.x <= hi.x && lo.y <= hi.y;
}

bool CADShape::FaceAxis(int faceIndex, glm::dvec3& origin, glm::dvec3& axis,
                        glm::dvec3& xAxis) const {
  if (!IsValid() || faceIndex < 0)
    return false;
  return MemoFaceFrame(m_shape, faceIndex, 1, origin, axis, xAxis, [&] {
    return FaceAxisComputed(faceIndex, origin, axis, xAxis);
  });
}

bool CADShape::FaceIsCylinder(int faceIndex) const {
  if (!IsValid() || faceIndex < 0)
    return false;
  const TopoDS_Face face = FaceAtIndex(m_shape, faceIndex);
  return !face.IsNull() &&
         BRepAdaptor_Surface(face).GetType() == GeomAbs_Cylinder;
}

bool CADShape::FaceAxisComputed(int faceIndex, glm::dvec3& origin,
                                glm::dvec3& axis, glm::dvec3& xAxis) const {
  if (!IsValid() || faceIndex < 0)
    return false;

  // The same order GenerateMesh / the ElementMap / picking use.
  const TopoDS_Face face = FaceAtIndex(m_shape, faceIndex);
  if (face.IsNull())
    return false;

  BRepAdaptor_Surface surf(face);
  const GeomAbs_SurfaceType type = surf.GetType();
  if (type == GeomAbs_Sphere) {
    // A sphere has no natural axis — anchor at the CENTER with a
    // deterministic vertical axis. Enough for a ball-mate connector (which
    // only consumes the origin) and predictable everywhere else.
    const gp_Pnt c = surf.Sphere().Location();
    origin = glm::dvec3(c.X(), c.Y(), c.Z());
    axis = glm::dvec3(0.0, 0.0, 1.0);
    xAxis = glm::dvec3(1.0, 0.0, 0.0);
    return true;
  }
  if (type != GeomAbs_Cylinder && type != GeomAbs_Cone)
    return false;

  const gp_Ax1 ax =
      type == GeomAbs_Cone ? surf.Cone().Axis() : surf.Cylinder().Axis();
  const gp_Pnt ap = ax.Location();
  const gp_Dir ad = ax.Direction();
  const glm::dvec3 axisPoint(ap.X(), ap.Y(), ap.Z());
  axis = glm::normalize(glm::dvec3(ad.X(), ad.Y(), ad.Z()));

  if (type == GeomAbs_Cone) {
    // A cone anchors at its APEX — for a seat face that is exactly where a
    // mating ball's contact ray converges, the point a ball mate wants.
    const gp_Pnt apex = surf.Cone().Apex();
    origin = glm::dvec3(apex.X(), apex.Y(), apex.Z());
  } else {
    // Origin = the face centroid projected onto the axis, so the frame sits
    // at the middle of the actual (possibly partial) cylindrical patch
    // rather than at OCC's arbitrary axis location.
    GProp_GProps props;
    BRepGProp::SurfaceProperties(face, props);
    const gp_Pnt c = props.CentreOfMass();
    const glm::dvec3 centroid(c.X(), c.Y(), c.Z());
    origin = axisPoint + glm::dot(centroid - axisPoint, axis) * axis;
  }

  // X is the surface's own reference direction, where u = 0: the SEAM of a
  // whole cylinder or cone (docs/assemblies/solver.md#connector-frames).
  // It comes from the feature that made the surface — a sketched circle's
  // is its sketch plane's U axis, a primitive's its placement — so it is the
  // same after every regeneration, and a boolean that splits or trims the
  // face keeps the surface and with it this X. A world-axis heuristic
  // (what this was) gave every Z-axis cylinder X = +Y whatever the part, so
  // a worm's tooth phase or a cam's lobe had to be written out by hand.
  const gp_Dir sx = type == GeomAbs_Cone
                        ? surf.Cone().Position().XDirection()
                        : surf.Cylinder().Position().XDirection();
  const glm::dvec3 seam(sx.X(), sx.Y(), sx.Z());
  const glm::dvec3 flat = seam - glm::dot(seam, axis) * axis;
  if (glm::length(flat) > 1e-9) {
    xAxis = glm::normalize(flat);
  } else { // cannot happen for a valid gp_Ax3; kept deterministic anyway
    glm::dvec3 u =
        std::abs(axis.y) < 0.9 ? glm::dvec3(0, 1, 0) : glm::dvec3(1, 0, 0);
    xAxis = glm::normalize(u - glm::dot(u, axis) * axis);
  }
  return true;
}

void CADShape::FaceSnapPoints(int faceIndex, std::vector<FaceSnap>& out) const {
  out.clear();
  if (!IsValid() || faceIndex < 0)
    return;
  // The same order GenerateMesh / the ElementMap / picking use.
  const TopoDS_Face face = FaceAtIndex(m_shape, faceIndex);
  if (face.IsNull())
    return;

  // The shape's edge map, built once per shape (FaceTable): it used to be
  // rebuilt for every edge of the face, from the caller's loop, then once
  // per call. Global edge order (0-based) matches ElementMap::edgeNames /
  // edge picking.
  const std::shared_ptr<FaceTable> table = FaceTableOf(m_shape);
  const TopTools_IndexedMapOfShape& edges = EdgesOf(m_shape, *table);
  for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next()) {
    const TopoDS_Edge& edge = TopoDS::Edge(ex.Current());
    if (BRep_Tool::Degenerated(edge))
      continue;
    const int idx = edges.FindIndex(edge) - 1; // -> 0-based edgeNames index
    if (idx < 0)
      continue;
    FaceSnap snap;
    snap.edgeIndex = idx;
    gp_Circ circ;
    if (TryCircleEdge(edge, circ)) {
      const gp_Pnt c = circ.Location();
      snap.point = glm::dvec3(c.X(), c.Y(), c.Z());
      snap.circleCenter = true;
    } else {
      BRepAdaptor_Curve curve(edge);
      const gp_Pnt m =
          curve.Value(0.5 * (curve.FirstParameter() + curve.LastParameter()));
      snap.point = glm::dvec3(m.X(), m.Y(), m.Z());
    }
    out.push_back(snap);
  }
}

std::vector<int> CADShape::FacesNearLine(const glm::dvec3& point,
                                         const glm::dvec3& direction,
                                         double tolerance) const {
  std::vector<int> out;
  if (!IsValid() || glm::length(direction) < 1e-12)
    return out;
  const glm::dvec3 d = glm::normalize(direction);
  const gp_Lin line(gp_Pnt(point.x, point.y, point.z), gp_Dir(d.x, d.y, d.z));
  const std::shared_ptr<FaceTable> table = FaceTableOf(m_shape);
  const std::vector<Bnd_Box>& boxes = FaceBoxesOf(*table);
  for (size_t i = 0; i < boxes.size(); i++) {
    if (boxes[i].IsVoid())
      continue;
    Bnd_Box box = boxes[i];
    box.Enlarge(tolerance);
    if (!box.IsOut(line))
      out.push_back(static_cast<int>(i));
  }
  return out;
}

namespace cad {

std::vector<TopoDS_Face> FacesAt(const CADShape& shape,
                                 const std::vector<int>& indices) {
  std::vector<TopoDS_Face> out;
  if (!shape.IsValid())
    return out;
  const std::shared_ptr<FaceTable> table = FaceTableOf(shape.GetShape());
  out.reserve(indices.size());
  for (const int i : indices)
    if (i >= 0 && i < static_cast<int>(table->faces.size()))
      out.push_back(table->faces[static_cast<size_t>(i)]);
  return out;
}

int SolidFaces::SolidOf(int index) const {
  if (index < 0 || firstFace.empty() || index < firstFace.front())
    return -1;
  const auto it = std::upper_bound(firstFace.begin(), firstFace.end(), index);
  return static_cast<int>(it - firstFace.begin()) - 1;
}

SolidFaces SolidsByFace(const CADShape& shape) {
  SolidFaces out;
  if (!shape.IsValid())
    return out;
  const TopoDS_Shape& whole = shape.GetShape();
  // The explorer walks the shape depth first, so the faces of each solid
  // are a run of the face table, in solid order -- provided every face is
  // in a solid, which the count checks.
  int at = 0;
  for (TopExp_Explorer s(whole, TopAbs_SOLID); s.More(); s.Next()) {
    out.solids.push_back(s.Current());
    out.firstFace.push_back(at);
    for (TopExp_Explorer f(s.Current(), TopAbs_FACE); f.More(); f.Next())
      at++;
  }
  const std::shared_ptr<FaceTable> table = FaceTableOf(whole);
  if (out.solids.size() < 2 || at != static_cast<int>(table->faces.size()))
    return {};
  return out;
}

} // namespace cad

bool TryCircleEdge(const TopoDS_Edge& edge, gp_Circ& out, double* spanRad) {
  if (edge.IsNull() || BRep_Tool::Degenerated(edge))
    return false;
  BRepAdaptor_Curve curve(edge);
  const GeomAbs_CurveType kind = curve.GetType();
  const double t0 = curve.FirstParameter(), t1 = curve.LastParameter();
  if (kind == GeomAbs_Circle) {
    out = curve.Circle();
    if (spanRad != nullptr)
      *spanRad = std::min(2.0 * M_PI, std::abs(t1 - t0));
    return true;
  }
  if ((kind != GeomAbs_BSplineCurve && kind != GeomAbs_BezierCurve) ||
      t1 - t0 <= 1.0e-9)
    return false;
  constexpr int kSamples = 16;
  std::array<gp_Pnt, kSamples + 1> pts;
  for (int k = 0; k <= kSamples; k++)
    pts[k] = curve.Value(t0 + (t1 - t0) * k / kSamples);
  const bool closed = pts[0].Distance(pts[kSamples]) < 1.0e-4;
  const gp_Pnt& a = pts[0];
  const gp_Pnt& b = pts[closed ? 5 : 8];
  const gp_Pnt& c = pts[closed ? 11 : kSamples];
  const gp_Vec v1(a, b), v2(a, c);
  const gp_Vec n = v1.Crossed(v2);
  const double n2 = n.SquareMagnitude();
  if (n2 < 1.0e-12)
    return false;
  const gp_Vec offset = (v1.SquareMagnitude() * v2.Crossed(n) +
                         v2.SquareMagnitude() * n.Crossed(v1)) /
                        (2.0 * n2);
  const double r = offset.Magnitude();
  if (r < 1.0e-4 || r > 1.0e6)
    return false;
  const gp_Pnt center = a.Translated(offset);
  gp_Dir nDir(n);
  const double tol = std::max(1.0e-5, 1.0e-4 * r);
  const gp_Vec nUnit(nDir);
  for (const gp_Pnt& p : pts) {
    if (std::abs(gp_Vec(center, p).Dot(nUnit)) > tol ||
        std::abs(center.Distance(p) - r) > tol)
      return false;
  }
  const gp_Dir uDir(gp_Vec(center, a));
  gp_Circ trial(gp_Ax2(center, nDir, uDir), r);
  double sum = 0.0;
  double prev = ElCLib::Parameter(trial, pts[0]);
  int sign = 0;
  for (int k = 1; k <= kSamples; k++) {
    const double cur = ElCLib::Parameter(trial, pts[k]);
    double step = std::fmod(cur - prev + 3.0 * M_PI, 2.0 * M_PI) - M_PI;
    if (std::abs(step) < 1.0e-6)
      return false;
    const int s = step > 0.0 ? 1 : -1;
    if (sign == 0)
      sign = s;
    else if (sign != s)
      return false;
    sum += step;
    prev = cur;
  }
  if (std::abs(sum) < 1.0e-3)
    return false;
  if (sum < 0.0) {
    nDir.Reverse();
    trial = gp_Circ(gp_Ax2(center, nDir, uDir), r);
    sum = -sum;
  }
  out = trial;
  if (spanRad != nullptr)
    *spanRad = std::min(2.0 * M_PI, sum);
  return true;
}

void CADShape::FaceCorners(int faceIndex, std::vector<FaceCorner>& out) const {
  out.clear();
  if (!IsValid() || faceIndex < 0)
    return;
  // The same order GenerateMesh / the ElementMap / picking use.
  const TopoDS_Face face = FaceAtIndex(m_shape, faceIndex);
  if (face.IsNull())
    return;

  // One map for the global edge order, one ancestor pass for the face's
  // vertex -> incident-edge relation. O(edges of the face), not O(pairs).
  const std::shared_ptr<FaceTable> table = FaceTableOf(m_shape);
  const TopTools_IndexedMapOfShape& edges = EdgesOf(m_shape, *table);
  TopTools_IndexedDataMapOfShapeListOfShape vertexToEdges;
  TopExp::MapShapesAndAncestors(face, TopAbs_VERTEX, TopAbs_EDGE,
                                vertexToEdges);

  std::vector<FaceCorner> candidates;
  for (int v = 1; v <= vertexToEdges.Extent(); v++) {
    std::vector<int> incident;
    for (TopTools_ListIteratorOfListOfShape it(vertexToEdges(v)); it.More();
         it.Next()) {
      const TopoDS_Edge& edge = TopoDS::Edge(it.Value());
      if (BRep_Tool::Degenerated(edge))
        continue;
      const int idx = edges.FindIndex(edge) - 1;
      if (idx >= 0 &&
          std::find(incident.begin(), incident.end(), idx) == incident.end())
        incident.push_back(idx);
    }
    // Exactly two edges meeting is what a corner IS. One is an endpoint of a
    // seam or a loop closing on itself; three or more is not a face corner.
    if (incident.size() != 2)
      continue;
    FaceCorner c;
    c.edgeA = std::min(incident[0], incident[1]);
    c.edgeB = std::max(incident[0], incident[1]);
    const gp_Pnt p = BRep_Tool::Pnt(TopoDS::Vertex(vertexToEdges.FindKey(v)));
    c.point = glm::dvec3(p.X(), p.Y(), p.Z());
    candidates.push_back(c);
  }

  // Drop any pair that meets at more than one vertex: two named edges then
  // name two points, so they name neither. Refusing beats picking one.
  for (const FaceCorner& c : candidates) {
    int seen = 0;
    for (const FaceCorner& o : candidates)
      if (o.edgeA == c.edgeA && o.edgeB == c.edgeB)
        seen++;
    if (seen == 1)
      out.push_back(c);
  }
}

bool CADShape::CornerPoint(int edgeA, int edgeB, glm::dvec3& point) const {
  if (!IsValid() || edgeA < 0 || edgeB < 0 || edgeA == edgeB)
    return false;
  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(m_shape, TopAbs_EDGE, edges);
  if (edgeA >= edges.Extent() || edgeB >= edges.Extent())
    return false;
  const auto verticesOf = [](const TopoDS_Shape& e) {
    std::vector<TopoDS_Shape> v;
    for (TopExp_Explorer ex(e, TopAbs_VERTEX); ex.More(); ex.Next())
      v.push_back(ex.Current());
    return v;
  };
  const std::vector<TopoDS_Shape> va = verticesOf(edges(edgeA + 1));
  const std::vector<TopoDS_Shape> vb = verticesOf(edges(edgeB + 1));
  const TopoDS_Shape* shared = nullptr;
  int count = 0;
  for (const TopoDS_Shape& a : va)
    for (const TopoDS_Shape& b : vb)
      if (a.IsSame(b)) {
        // Same vertex reached twice (a closed edge lists it twice) is still
        // one vertex.
        if (shared && shared->IsSame(a))
          continue;
        shared = &a;
        count++;
      }
  if (count != 1 || !shared)
    return false; // no corner, or an ambiguous pair — refuse either way
  const gp_Pnt p = BRep_Tool::Pnt(TopoDS::Vertex(*shared));
  point = glm::dvec3(p.X(), p.Y(), p.Z());
  return true;
}

uint64_t CADShape::PlacementId() const {
  if (m_shape.IsNull())
    return 0;
  uint64_t h = reinterpret_cast<uint64_t>(m_shape.TShape().get());
  const auto mix = [&h](double v) {
    // Quantized before hashing: a placement that differs in its last bits is
    // the same placement, and two of them must not read as
    // different meshes.
    const int64_t q = static_cast<int64_t>(std::llround(v * 1.0e6));
    h ^= static_cast<uint64_t>(q) + 0x9e3779b97f4a7c15ull + (h << 6) + (h >> 2);
  };
  const gp_Trsf& t = m_shape.Location().Transformation();
  for (int row = 1; row <= 3; row++)
    for (int col = 1; col <= 4; col++)
      mix(t.Value(row, col));
  mix(static_cast<double>(m_shape.Orientation()));
  return h;
}

bool CADShape::ContainsPoint(const glm::dvec3& p, double tol) const {
  if (m_shape.IsNull())
    return false;
  BRepClass3d_SolidClassifier classifier(m_shape);
  classifier.Perform(gp_Pnt(p.x, p.y, p.z), tol);
  const TopAbs_State state = classifier.State();
  return state == TopAbs_IN || state == TopAbs_ON;
}

std::vector<bool>
CADShape::ContainsPoints(const std::vector<glm::dvec3>& points,
                         double tol) const {
  std::vector<bool> out(points.size(), false);
  if (m_shape.IsNull() || points.empty())
    return out;
  glm::dvec3 lo(0.0), hi(0.0);
  GetBoundingBox(lo, hi, /*tight=*/false);
  const double pad = tol + 1e-4;
  BRepClass3d_SolidClassifier classifier;
  bool loaded = false;
  for (size_t i = 0; i < points.size(); i++) {
    const glm::dvec3& p = points[i];
    if (glm::any(glm::lessThan(p, lo - pad)) ||
        glm::any(glm::greaterThan(p, hi + pad)))
      continue; // outside the box: outside the solid
    if (!loaded) {
      classifier.Load(m_shape);
      loaded = true;
    }
    classifier.Perform(gp_Pnt(p.x, p.y, p.z), tol);
    const TopAbs_State state = classifier.State();
    out[i] = state == TopAbs_IN || state == TopAbs_ON;
  }
  return out;
}

bool CADShape::EdgeSnapPoint(int edgeIndex, glm::dvec3& point) const {
  if (!IsValid() || edgeIndex < 0)
    return false;
  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(m_shape, TopAbs_EDGE, edges);
  if (edgeIndex >= edges.Extent())
    return false;
  const TopoDS_Edge& edge = TopoDS::Edge(edges(edgeIndex + 1)); // 1-based map
  if (edge.IsNull())
    return false;
  BRepAdaptor_Curve curve(edge);
  if (curve.GetType() == GeomAbs_Circle) {
    const gp_Pnt c = curve.Circle().Location();
    point = glm::dvec3(c.X(), c.Y(), c.Z());
  } else {
    // Midpoint of the parameter range for a non-circular edge.
    const gp_Pnt m =
        curve.Value(0.5 * (curve.FirstParameter() + curve.LastParameter()));
    point = glm::dvec3(m.X(), m.Y(), m.Z());
  }
  return true;
}

CADShape::Mesh CADShape::GenerateMesh(double deflection) const {
  Mesh mesh;
  if (!IsValid())
    return mesh;

  // Generate mesh. A fixed absolute deflection facets curved surfaces badly
  // (a small cylinder becomes a visible ~16-gon whose flat facets flicker as
  // the camera orbits). Scale the linear deflection to the model's size and
  // add an angular deflection so circles stay smooth at any scale.
  //
  // Only when the caller did not say. A stated deflection is a caller that
  // knows what it is meshing FOR, and this rule -- which is about triangle
  // budget, not accuracy -- has no business overruling it.
  double linDeflection = deflection;
  if (linDeflection <= 0.0) {
    Bnd_Box bbox;
    BRepBndLib::Add(m_shape, bbox);
    if (!bbox.IsVoid()) {
      double xmin, ymin, zmin, xmax, ymax, zmax;
      bbox.Get(xmin, ymin, zmin, xmax, ymax, zmax);
      const double diag = std::sqrt((xmax - xmin) * (xmax - xmin) +
                                    (ymax - ymin) * (ymax - ymin) +
                                    (zmax - zmin) * (zmax - zmin));
      if (diag > Precision::Confusion())
        linDeflection = diag * 0.002; // 0.2% of the bounding diagonal
    }
    // A degenerate shape has no size to derive from. Anything positive will
    // do; OCC refuses a deflection of zero.
    if (linDeflection <= 0.0)
      linDeflection = 0.1;
  }
  const double angDeflection = 0.2; // radians (~11.5°) → ~32 segments / circle
  BRepMesh_IncrementalMesh meshGen(m_shape, linDeflection, Standard_False,
                                   angDeflection, Standard_True);
  if (!meshGen.IsDone())
    return mesh;

  // Extract triangular mesh, one contiguous vertex/triangle block per
  // B-Rep face, with exact surface normals where the surface provides them
  uint32_t faceId = 0;
  for (TopExp_Explorer faceExp(m_shape, TopAbs_FACE); faceExp.More();
       faceExp.Next(), faceId++) {
    const TopoDS_Face& face = TopoDS::Face(faceExp.Current());
    TopLoc_Location loc;
    Handle(Poly_Triangulation) triangulation =
        BRep_Tool::Triangulation(face, loc);
    if (triangulation.IsNull())
      continue;

    const bool reversed = (face.Orientation() == TopAbs_REVERSED);
    int baseIndex = mesh.vertices.size();

    Handle(Geom_Surface) surface = BRep_Tool::Surface(face);
    const bool hasUV = triangulation->HasUVNodes() && !surface.IsNull();

    for (int i = 1; i <= triangulation->NbNodes(); i++) {
      gp_Pnt p = triangulation->Node(i).Transformed(loc);
      Vertex vertex;
      vertex.position = glm::vec3(p.X(), p.Y(), p.Z());
      vertex.normal = glm::vec3(0.0f); // triangle fallback fills these
      if (hasUV) {
        const gp_Pnt2d uv = triangulation->UVNode(i);
        GeomLProp_SLProps props(surface, uv.X(), uv.Y(), 1,
                                Precision::Confusion());
        if (props.IsNormalDefined()) {
          gp_Dir n = props.Normal().Transformed(loc.Transformation());
          vertex.normal = glm::vec3(n.X(), n.Y(), n.Z());
          if (reversed)
            vertex.normal = -vertex.normal;
        }
      }
      mesh.vertices.push_back(vertex);
    }

    for (int i = 1; i <= triangulation->NbTriangles(); i++) {
      const Poly_Triangle& tri = triangulation->Triangle(i);
      int n1, n2, n3;
      tri.Get(n1, n2, n3);

      if (reversed) {
        mesh.indices.push_back(baseIndex + n1 - 1);
        mesh.indices.push_back(baseIndex + n3 - 1);
        mesh.indices.push_back(baseIndex + n2 - 1);
      } else {
        mesh.indices.push_back(baseIndex + n1 - 1);
        mesh.indices.push_back(baseIndex + n2 - 1);
        mesh.indices.push_back(baseIndex + n3 - 1);
      }
      mesh.triangleFaces.push_back(faceId);
    }
  }

  // Fallback for vertices whose surface normal was undefined: average the
  // adjacent triangle normals (winding above makes them outward-facing)
  std::vector<glm::vec3> accumulated(mesh.vertices.size(), glm::vec3(0.0f));
  for (size_t t = 0; t + 2 < mesh.indices.size(); t += 3) {
    const glm::vec3& v0 = mesh.vertices[mesh.indices[t]].position;
    const glm::vec3& v1 = mesh.vertices[mesh.indices[t + 1]].position;
    const glm::vec3& v2 = mesh.vertices[mesh.indices[t + 2]].position;
    glm::vec3 n = glm::cross(v1 - v0, v2 - v0);
    accumulated[mesh.indices[t]] += n;
    accumulated[mesh.indices[t + 1]] += n;
    accumulated[mesh.indices[t + 2]] += n;
  }
  for (size_t i = 0; i < mesh.vertices.size(); i++) {
    glm::vec3& n = mesh.vertices[i].normal;
    if (glm::dot(n, n) < 0.25f)
      n = accumulated[i];
    float len = glm::length(n);
    n = (len > 1e-8f) ? n / len : glm::vec3(0, 0, 1);
  }

  return mesh;
}

CADShape::Mesh CADShape::GenerateMeshDetached(double deflection) const {
  if (!IsValid())
    return Mesh();
  // A deep copy, so BRepMesh writes the triangulation onto a TShape nobody
  // else holds. Without it a verifier asking for its own tolerance silently
  // re-meshes the document (see the header).
  BRepBuilderAPI_Copy copier(m_shape);
  if (!copier.IsDone())
    return GenerateMesh(deflection);
  return CADShape(copier.Shape()).GenerateMesh(deflection);
}

std::vector<std::vector<glm::vec3>>
CADShape::GenerateEdgePolylines(double deflection) const {
  std::vector<std::vector<glm::vec3>> polylines;
  if (!IsValid())
    return polylines;

  // Same model-relative deflection scaling as GenerateMesh, so edge
  // polylines match the mesh's fidelity.
  Bnd_Box bbox;
  BRepBndLib::Add(m_shape, bbox);
  double linDeflection = deflection;
  if (!bbox.IsVoid()) {
    double xmin, ymin, zmin, xmax, ymax, zmax;
    bbox.Get(xmin, ymin, zmin, xmax, ymax, zmax);
    const double diag = std::sqrt((xmax - xmin) * (xmax - xmin) +
                                  (ymax - ymin) * (ymax - ymin) +
                                  (zmax - zmin) * (zmax - zmin));
    if (diag > Precision::Confusion())
      linDeflection = diag * 0.002;
  }
  const double angDeflection = 0.2; // radians, matches GenerateMesh

  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(m_shape, TopAbs_EDGE, edges);
  polylines.resize(edges.Extent());
  for (int i = 1; i <= edges.Extent(); i++) {
    const TopoDS_Edge& edge = TopoDS::Edge(edges(i));
    if (BRep_Tool::Degenerated(edge))
      continue; // empty keeps indices aligned
    try {
      BRepAdaptor_Curve curve(edge);
      GCPnts_TangentialDeflection discretizer(curve, angDeflection,
                                              linDeflection, /*minPoints=*/2);
      auto& poly = polylines[i - 1];
      poly.reserve(discretizer.NbPoints());
      for (int p = 1; p <= discretizer.NbPoints(); p++) {
        const gp_Pnt pt = discretizer.Value(p);
        poly.emplace_back(pt.X(), pt.Y(), pt.Z());
      }
    } catch (const Standard_Failure&) {
      polylines[i - 1].clear(); // unparameterizable edge: skip, keep index
    }
  }
  return polylines;
}

// CADKernel implementation
CADKernel& CADKernel::Instance() {
  static CADKernel instance;
  static bool initialized = false;

  if (!initialized) {
    // Initialize OpenCASCADE - basic validation
    try {
      gp_Pnt testPoint(0.0, 0.0,
                       0.0); // Basic test to ensure libraries are loaded
    } catch (...) {
      // OpenCASCADE initialization failed
    }
    initialized = true;
  }

  return instance;
}

CADShape CADKernel::CreateBox(const glm::dvec3& corner1,
                              const glm::dvec3& corner2) {
  gp_Pnt p1 = ToOCCPoint(corner1);
  gp_Pnt p2 = ToOCCPoint(corner2);

  BRepPrimAPI_MakeBox boxMaker(p1, p2);
  if (!boxMaker.IsDone()) {
    boxMaker.Build();
  }

  if (boxMaker.IsDone()) {
    return CADShape(boxMaker.Shape());
  }
  return CADShape();
}

CADShape CADKernel::CreateBox(double width, double height, double depth) {
  // Validate input parameters against Precision::Confusion
  if (width <= Precision::Confusion() || height <= Precision::Confusion() ||
      depth <= Precision::Confusion()) {
    return CADShape();
  }

  try {
    BRepPrimAPI_MakeBox boxMaker(width, height, depth);

    // Call Build() to ensure construction is complete
    if (!boxMaker.IsDone()) {
      boxMaker.Build();
    }

    if (boxMaker.IsDone()) {
      return CADShape(boxMaker.Shape());
    }
  } catch (const Standard_Failure& e) {
    // Log error if needed, but return empty shape
  }

  return CADShape();
}

CADShape CADKernel::CreateSphere(const glm::dvec3& center, double radius) {
  if (radius <= Precision::Confusion()) {
    return CADShape();
  }

  try {
    gp_Pnt centerPnt = ToOCCPoint(center);
    BRepPrimAPI_MakeSphere sphereMaker(centerPnt, radius);

    // Call Build() to ensure construction is complete
    if (!sphereMaker.IsDone()) {
      sphereMaker.Build();
    }

    if (sphereMaker.IsDone()) {
      return CADShape(sphereMaker.Shape());
    }
  } catch (const Standard_Failure& e) {
    // Log error if needed, but return empty shape
  }

  return CADShape();
}

CADShape CADKernel::CreateCylinder(const glm::dvec3& center,
                                   const glm::dvec3& direction, double radius,
                                   double height) {
  if (radius <= Precision::Confusion() || height <= Precision::Confusion()) {
    return CADShape();
  }

  try {
    gp_Pnt centerPnt = ToOCCPoint(center);
    gp_Dir dir = ToOCCDirection(direction);
    gp_Ax2 axis(centerPnt, dir);

    BRepPrimAPI_MakeCylinder cylinderMaker(axis, radius, height);

    // Call Build() to ensure construction is complete
    if (!cylinderMaker.IsDone()) {
      cylinderMaker.Build();
    }

    if (cylinderMaker.IsDone()) {
      return CADShape(cylinderMaker.Shape());
    }
  } catch (const Standard_Failure& e) {
    // Log error if needed, but return empty shape
  }

  return CADShape();
}

CADShape CADKernel::CreateCone(const glm::dvec3& center,
                               const glm::dvec3& direction, double radius1,
                               double radius2, double height) {
  if (radius1 <= Precision::Confusion() || radius2 <= Precision::Confusion() ||
      height <= Precision::Confusion()) {
    return CADShape();
  }

  try {
    gp_Pnt centerPnt = ToOCCPoint(center);
    gp_Dir dir = ToOCCDirection(direction);
    gp_Ax2 axis(centerPnt, dir);

    BRepPrimAPI_MakeCone coneMaker(axis, radius1, radius2, height);

    // Call Build() to ensure construction is complete
    if (!coneMaker.IsDone()) {
      coneMaker.Build();
    }

    if (coneMaker.IsDone()) {
      return CADShape(coneMaker.Shape());
    }
  } catch (const Standard_Failure& e) {
    // Log error if needed, but return empty shape
  }

  return CADShape();
}

namespace {
// One body of a product of several (ProductBodies, below).
struct ProductBody {
  std::string name;
  std::vector<TopoDS_Shape> solids;
};
std::vector<ProductBody> ProductBodies(const Handle(XCAFDoc_ShapeTool) & tool,
                                       const TDF_Label& def,
                                       const TopoDS_Shape& whole,
                                       const std::string& productName);
TopoDS_Shape ShapeOf(const ProductBody& body);
} // namespace

bool CADKernel::LoadSTEP(const std::string& filename,
                         std::vector<CADShape>& shapes) {
  shapes.clear();
  if (!std::filesystem::exists(filename))
    return false;

  // Through XCAF, not STEPControl_Reader: a structured file (ours, since X4)
  // has ONE root — the top assembly — and a flat reader hands that back as a
  // single compound, so a three-body part would read as one body. Walking the
  // product tree gives one shape per placed leaf, placed exactly (gp_Trsf,
  // not a float matrix), and a flat file's free shapes are its leaves.
  std::scoped_lock exchange(DataExchangeMutex()); // XcafDocument.h
  XcafDocument doc;
  STEPCAFControl_Reader reader;
  // A body of a several-body part is named on its solid (SaveSTEPModel).
  Interface_Static::SetIVal("read.stepcaf.subshapes.name", 1);
  if (reader.ReadFile(filename.c_str()) != IFSelect_RetDone)
    return false;
  try {
    if (!reader.Transfer(doc))
      return false;
  } catch (const Standard_Failure&) {
    return false;
  }
  Handle(XCAFDoc_ShapeTool) tool = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
  std::function<void(const TDF_Label&, const TopLoc_Location&)> visit =
      [&](const TDF_Label& label, const TopLoc_Location& parent) {
        TDF_Label def = label;
        XCAFDoc_ShapeTool::GetReferredShape(label, def); // no-op if plain
        const TopLoc_Location here =
            parent * XCAFDoc_ShapeTool::GetLocation(label);
        if (XCAFDoc_ShapeTool::IsAssembly(def)) {
          TDF_LabelSequence comps;
          XCAFDoc_ShapeTool::GetComponents(def, comps);
          for (Standard_Integer i = 1; i <= comps.Length(); i++)
            visit(comps.Value(i), here);
          return;
        }
        const TopoDS_Shape shape = XCAFDoc_ShapeTool::GetShape(def);
        if (shape.IsNull())
          return;
        // A part of several bodies is one product of several named solids:
        // one shape a body, as ModelFromXcaf reads it.
        cad::NearLineOrigins(shape);
        const std::vector<ProductBody> bodies =
            ProductBodies(tool, def, shape, "");
        if (bodies.empty())
          shapes.push_back(CADShape(shape.Moved(here)));
        for (const ProductBody& b : bodies)
          shapes.push_back(CADShape(ShapeOf(b).Moved(here)));
      };
  TDF_LabelSequence roots;
  tool->GetFreeShapes(roots);
  for (Standard_Integer i = 1; i <= roots.Length(); i++)
    visit(roots.Value(i), TopLoc_Location());
  return !shapes.empty();
}

namespace {

// The shape's type, which a translator puts for the name of a shape the file
// did not name: not a name anyone gave it.
bool IsShapeTypeName(const std::string& name) {
  static const char* kTypeNames[] = {"COMPOUND", "COMPSOLID", "SOLID",
                                     "SHELL",    "FACE",      "WIRE",
                                     "EDGE",     "VERTEX"};
  return std::any_of(std::begin(kTypeNames), std::end(kTypeNames),
                     [&](const char* t) { return name == t; });
}

std::string XcafLabelName(const TDF_Label& label) {
  Handle(TDataStd_Name) name;
  if (!label.IsNull() && label.FindAttribute(TDataStd_Name::GetID(), name)) {
    const TCollection_ExtendedString& ext = name->Get();
    TCollection_AsciiString ascii(ext);
    std::string out(ascii.ToCString());
    // XCAF writes "=>[0:1:1:5]" on an assembly component whose instance the
    // file did not name: it is a POINTER to the definition label, not a
    // name, and importing the SO-101 arm put a dozen of them in the
    // occurrence list. Empty means "ask the definition", which is what the
    // callers already do.
    if (out.rfind("=>[", 0) == 0)
      return {};
    return out;
  }
  return {};
}

// The bodies of a product whose shape holds several, as SaveSTEPModel
// writes a part of several bodies: ONE product whose shape is a compound of
// the bodies' solids, each named (and coloured) on its sub-shape. A body is
// the solids that carry its name, so a body of two solids stays one body;
// a solid without a name is a body of its own, named `<product> <n>`. Empty
// when no solid is named: a product of unnamed solids stays the one body it
// always was (a single body of two solids round-trips as one).
std::vector<ProductBody> ProductBodies(const Handle(XCAFDoc_ShapeTool) & tool,
                                       const TDF_Label& def,
                                       const TopoDS_Shape& whole,
                                       const std::string& productName) {
  if (whole.IsNull() || whole.ShapeType() != TopAbs_COMPOUND)
    return {};
  std::vector<TopoDS_Shape> leaves;
  std::function<void(const TopoDS_Shape&)> flatten =
      [&](const TopoDS_Shape& c) {
        for (TopoDS_Iterator it(c); it.More(); it.Next())
          if (it.Value().ShapeType() == TopAbs_COMPOUND)
            flatten(it.Value());
          else
            leaves.push_back(it.Value());
      };
  flatten(whole);
  // Bodies are solids (or a surface body's shells): a product of faces --
  // an IGES quilt, its trimmed surfaces named one by one -- is one surface
  // to sew, never a body a face.
  const bool bodiesOnly =
      std::all_of(leaves.begin(), leaves.end(), [](const TopoDS_Shape& l) {
        return l.ShapeType() == TopAbs_SOLID ||
               l.ShapeType() == TopAbs_COMPSOLID ||
               l.ShapeType() == TopAbs_SHELL;
      });
  if (leaves.size() < 2 || !bodiesOnly)
    return {};
  std::vector<ProductBody> bodies;
  bool named = false;
  for (const TopoDS_Shape& leaf : leaves) {
    TDF_Label sub;
    std::string name;
    if (tool->FindSubShape(def, leaf, sub))
      name = XcafLabelName(sub);
    named = named || !name.empty();
    auto it = name.empty() ? bodies.end()
                           : std::find_if(bodies.begin(), bodies.end(),
                                          [&](const ProductBody& b) {
                                            return b.name == name;
                                          });
    if (it == bodies.end())
      bodies.push_back({name, {leaf}});
    else
      it->solids.push_back(leaf);
  }
  if (!named)
    return {};
  for (size_t k = 0; k < bodies.size(); k++)
    if (bodies[k].name.empty())
      bodies[k].name =
          (productName.empty() ? std::string("Body") : productName) + " " +
          std::to_string(k + 1);
  return bodies;
}

TopoDS_Shape ShapeOf(const ProductBody& body) {
  if (body.solids.size() == 1)
    return body.solids.front();
  BRep_Builder builder;
  TopoDS_Compound compound;
  builder.MakeCompound(compound);
  for (const TopoDS_Shape& s : body.solids)
    builder.Add(compound, s);
  return compound;
}

// A rigid gp_Trsf as a glm placement. glm is column-major: m[col][row];
// gp_Trsf::Value is 1-based (row, col) with col 4 = translation.
glm::dmat4 TrsfToMat4(const gp_Trsf& t) {
  glm::dmat4 m(1.0);
  for (int row = 0; row < 3; row++)
    for (int col = 0; col < 4; col++)
      m[col][row] = t.Value(row + 1, col + 1);
  return m;
}

// Bridges OCC's progress protocol to CADKernel::ImportProgress.
//
// Show() fires ~200k times on a 48 MB file, so what it does per call matters
// more than it looks: calling GetPosition() every time (it walks the scope
// tree) took the transfer of that file from 8.3 s to 20.1 s — a 2.4x tax to
// draw a progress bar. Sampling it every kSampleEvery-th tick makes the cost
// vanish while still giving ~100 updates.
class ProgressBridge : public Message_ProgressIndicator {
public:
  using Phase = CADKernel::ImportProgress::Phase;
  explicit ProgressBridge(CADKernel::ImportProgress* sink,
                          Phase phase = Phase::Transferring)
      : m_sink(sink), m_phase(phase) {}

  void Show(const Message_ProgressScope&, const Standard_Boolean) override {
    if (m_sink == nullptr)
      return;
    // The STEP transfer ticks per entity; a mesh's read and sewing tick a
    // few hundred times in all, and every one is worth showing.
    if (++m_ticks % (m_phase == Phase::Transferring ? kSampleEvery : 1) != 0)
      return;
    m_sink->OnPhase(m_phase, GetPosition());
  }

  Standard_Boolean UserBreak() override {
    // Also polled per tick; the atomic read behind this is cheap, but keep it
    // on the same sampling budget as the position.
    return m_sink != nullptr && m_sink->Cancelled() ? Standard_True
                                                    : Standard_False;
  }

private:
  static constexpr uint64_t kSampleEvery = 2000;
  CADKernel::ImportProgress* m_sink = nullptr;
  Phase m_phase = Phase::Transferring;
  uint64_t m_ticks = 0;
};

// A mesh reader (OBJ, RWMesh) colours through a visual material, not the
// colour tool.
bool VisColor(const Handle(XCAFDoc_VisMaterialTool) & materials,
              const TDF_Label& def, Quantity_Color& out) {
  if (materials.IsNull())
    return false;
  Handle(XCAFDoc_VisMaterial) mat = materials->GetShapeMaterial(def);
  if (mat.IsNull())
    mat = materials->GetShapeMaterial(XCAFDoc_ShapeTool::GetShape(def));
  if (!mat.IsNull()) {
    out = mat->BaseColor().GetRGB();
    return true;
  }
  // RWObj puts the `usemtl` material on each face's sub-shape label: the
  // part's colour when they agree.
  bool found = false;
  for (TopExp_Explorer ex(XCAFDoc_ShapeTool::GetShape(def), TopAbs_FACE);
       ex.More(); ex.Next()) {
    const Handle(XCAFDoc_VisMaterial) m =
        materials->GetShapeMaterial(ex.Current());
    if (m.IsNull())
      continue;
    const Quantity_Color c = m->BaseColor().GetRGB();
    if (found && !c.IsEqual(out))
      return false;
    out = c;
    found = true;
  }
  return found;
}

// IGES colours each surface rather than the part: the product's colour when
// every face that carries one agrees (a face painted apart is not the part's
// colour).
bool FaceColor(const Handle(XCAFDoc_ShapeTool) & shapes,
               const Handle(XCAFDoc_ColorTool) & colors, const TDF_Label& def,
               Quantity_Color& out) {
  bool found = false;
  for (TopExp_Explorer ex(shapes->GetShape(def), TopAbs_FACE); ex.More();
       ex.Next()) {
    Quantity_Color c;
    if (!colors->GetColor(ex.Current(), XCAFDoc_ColorSurf, c) &&
        !colors->GetColor(ex.Current(), XCAFDoc_ColorGen, c))
      continue;
    if (found && !c.IsEqual(out))
      return false;
    out = c;
    found = true;
  }
  return found;
}

// The product tree of an XCAF document, flattened to leaf products with
// composed placements: what STEP, IGES and OBJ all read through.
void ModelFromXcaf(XcafDocument& docGuard, CADKernel::ImportedModel& out) {
  Handle(TDocStd_Document) & doc = docGuard.Get();
  Handle(XCAFDoc_VisMaterialTool) materials =
      XCAFDoc_DocumentTool::VisMaterialTool(doc->Main());
  Handle(XCAFDoc_ShapeTool) shapes =
      XCAFDoc_DocumentTool::ShapeTool(doc->Main());
  Handle(XCAFDoc_ColorTool) colors =
      XCAFDoc_DocumentTool::ColorTool(doc->Main());

  const auto colorOf = [&](const TDF_Label& def, const TopoDS_Shape& shape,
                           CADKernel::ImportedShape& p) {
    Quantity_Color qc;
    if (colors->GetColor(def, XCAFDoc_ColorSurf, qc) ||
        colors->GetColor(def, XCAFDoc_ColorGen, qc) ||
        colors->GetColor(shape, XCAFDoc_ColorSurf, qc) ||
        colors->GetColor(shape, XCAFDoc_ColorGen, qc) ||
        VisColor(materials, def, qc) || FaceColor(shapes, colors, def, qc)) {
      p.hasColor = true;
      p.color = glm::vec3(static_cast<float>(qc.Red()),
                          static_cast<float>(qc.Green()),
                          static_cast<float>(qc.Blue()));
    }
  };

  // One product per unique definition label, keyed by its entry string --
  // 100 identical screws stay 1 product + 100 instances. A product whose
  // shape holds several named solids is one part of several bodies
  // (ProductBodies): an entry a body, named and coloured by its sub-shape,
  // grouped by `part` (docs/interchange/README.md#importing-an-assembly).
  std::map<std::string, std::pair<size_t, size_t>> productIndex; // first, n
  auto productOf = [&](const TDF_Label& def) -> std::pair<size_t, size_t> {
    TCollection_AsciiString entry;
    TDF_Tool::Entry(def, entry);
    const std::string key(entry.ToCString());
    auto it = productIndex.find(key);
    if (it != productIndex.end())
      return it->second;

    const TopoDS_Shape whole = shapes->GetShape(def);
    CADKernel::ImportedShape p;
    p.shape = CADShape(whole);
    p.name = XcafLabelName(def);
    colorOf(def, whole, p);
    const std::vector<ProductBody> bodies =
        ProductBodies(shapes, def, whole, p.name);
    const size_t first = out.products.size();
    if (bodies.empty()) {
      out.products.push_back(std::move(p));
      return productIndex.emplace(key, std::make_pair(first, size_t{1}))
          .first->second;
    }
    for (const ProductBody& b : bodies) {
      CADKernel::ImportedShape body;
      body.shape = CADShape(ShapeOf(b));
      body.part = first;
      body.partName = p.name;
      body.name = b.name;
      Quantity_Color qc;
      if (colors->GetColor(b.solids.front(), XCAFDoc_ColorSurf, qc) ||
          colors->GetColor(b.solids.front(), XCAFDoc_ColorGen, qc)) {
        body.hasColor = true;
        body.color = glm::vec3(static_cast<float>(qc.Red()),
                               static_cast<float>(qc.Green()),
                               static_cast<float>(qc.Blue()));
      } else {
        body.hasColor = p.hasColor;
        body.color = p.color;
      }
      out.products.push_back(std::move(body));
    }
    return productIndex.emplace(key, std::make_pair(first, bodies.size()))
        .first->second;
  };

  // Walk the instance tree, composing locations down to leaf products.
  std::function<void(const TDF_Label&, const gp_Trsf&, const std::string&,
                     bool)>
      visit = [&](const TDF_Label& label, const gp_Trsf& parent,
                  const std::string& instName, bool inAssembly) {
        TDF_Label def = label;
        XCAFDoc_ShapeTool::GetReferredShape(label, def); // no-op if plain
        const gp_Trsf here =
            parent * XCAFDoc_ShapeTool::GetLocation(label).Transformation();
        if (XCAFDoc_ShapeTool::IsAssembly(def)) {
          TDF_LabelSequence comps;
          XCAFDoc_ShapeTool::GetComponents(def, comps);
          for (Standard_Integer i = 1; i <= comps.Length(); i++) {
            std::string childName = XcafLabelName(comps.Value(i));
            if (childName.empty()) {
              TDF_Label childDef = comps.Value(i);
              XCAFDoc_ShapeTool::GetReferredShape(comps.Value(i), childDef);
              childName = XcafLabelName(childDef);
            }
            visit(comps.Value(i), here, childName, true);
          }
        } else {
          const auto [first, count] = productOf(def);
          const size_t placement = count > 1 ? out.instances.size() : SIZE_MAX;
          for (size_t k = 0; k < count; k++) {
            CADKernel::ImportedInstance inst;
            inst.product = first + k;
            inst.transform = TrsfToMat4(here);
            const auto& product = out.products[inst.product];
            inst.name = !instName.empty() ? instName
                        : count > 1       ? product.partName
                                          : product.name;
            inst.placement = placement;
            const std::string& own =
                count > 1 ? product.partName : product.name;
            inst.component =
                inAssembly && !own.empty() && !IsShapeTypeName(own);
            out.instances.push_back(std::move(inst));
          }
        }
      };

  TDF_LabelSequence roots;
  shapes->GetFreeShapes(roots);
  for (Standard_Integer i = 1; i <= roots.Length(); i++)
    visit(roots.Value(i), gp_Trsf(), XcafLabelName(roots.Value(i)), false);
}

std::string HString(const Handle(TCollection_HAsciiString) & h) {
  if (h.IsNull())
    return {};
  std::string s(h->ToCString());
  // Trim: IGES pads Hollerith strings, STEP leaves '' as the empty string.
  while (!s.empty() && (s.back() == ' ' || s.back() == '\0'))
    s.pop_back();
  while (!s.empty() && s.front() == ' ')
    s.erase(s.begin());
  return s;
}

CADKernel::FileHeader StepHeader(const Handle(StepData_StepModel) & model) {
  CADKernel::FileHeader h;
  h.format = "STEP";
  if (model.IsNull())
    return h;
  APIHeaderSection_MakeHeader header(model);
  if (!header.IsDone())
    return h;
  h.fields.push_back(
      {"FILE_NAME originating_system", HString(header.OriginatingSystem())});
  h.fields.push_back({"FILE_NAME preprocessor_version",
                      HString(header.PreprocessorVersion())});
  std::string description;
  for (Standard_Integer i = 1; i <= header.NbDescription(); i++) {
    const std::string d = HString(header.DescriptionValue(i));
    if (!d.empty())
      description += (description.empty() ? "" : "; ") + d;
  }
  h.fields.push_back({"FILE_DESCRIPTION", description});
  return h;
}

} // namespace

bool CADKernel::LoadSTEPStructured(const std::string& filename,
                                   ImportedModel& out,
                                   ImportProgress* progress) {
  out = {};
  if (!std::filesystem::exists(filename))
    return false;

  std::scoped_lock exchange(DataExchangeMutex()); // XcafDocument.h
  XcafDocument doc;
  STEPCAFControl_Reader reader;
  reader.SetNameMode(Standard_True);
  reader.SetColorMode(Standard_True);
  // A body of a several-body part is named on its solid (SaveSTEPModel).
  Interface_Static::SetIVal("read.stepcaf.subshapes.name", 1);
  // No progress hook exists for the parse itself — report it as a phase with
  // an indeterminate fraction rather than pretending to a percentage.
  if (progress != nullptr)
    progress->OnPhase(ImportProgress::Phase::ReadingFile, -1.0);
  if (reader.ReadFile(filename.c_str()) != IFSelect_RetDone)
    return false;
  if (progress != nullptr && progress->Cancelled())
    return false;
  try {
    Handle(ProgressBridge) bridge = new ProgressBridge(progress);
    Message_ProgressScope scope(bridge->Start(), nullptr, 1);
    if (!reader.Transfer(doc, scope.Next()))
      return false;
    // A cancelled transfer returns "not done" the same way a failed one does;
    // both leave `out` empty, which is what the callers check.
    if (progress != nullptr && progress->Cancelled())
      return false;
  } catch (const Standard_Failure&) {
    return false;
  }

  // The header names the writer, which is how `auto` knows which axis is up
  // (interchange::DecideUpAxis).
  out.origin = StepHeader(reader.Reader().StepModel());
  ModelFromXcaf(doc, out);
  for (const ImportedShape& product : out.products)
    cad::NearLineOrigins(product.shape.GetShape());
  cad::SetAsideLooseGeometry(out);
  return !out.instances.empty();
}

namespace {

std::string FormatMm(double v) {
  char buf[32];
  std::snprintf(buf, sizeof buf, "%.3g", v);
  return buf;
}

bool ShellClosed(const TopoDS_Shell& shell) {
  BRepCheck_Shell check(shell);
  return check.Closed() == BRepCheck_NoError;
}

// A closed shell as a solid with its material inside, or nullopt.
std::optional<TopoDS_Solid> SolidOf(const TopoDS_Shell& shell) {
  if (!ShellClosed(shell))
    return std::nullopt;
  BRepBuilderAPI_MakeSolid make(shell);
  if (!make.IsDone())
    return std::nullopt;
  TopoDS_Solid solid = make.Solid();
  if (!BRepLib::OrientClosedSolid(solid))
    return std::nullopt;
  return solid;
}

struct Sewn {
  TopoDS_Shape shape;
  int solids = 0;
  int openShells = 0;
  int freeEdges = 0;
  bool cancelled = false; // `progress` stopped it: `shape` is null
};

// Sewing is most of a mesh import (every triangle is a face) and grows
// faster than the count, so it reports as `Sewing` and stops on a cancel.
Sewn SewAt(const TopoDS_Shape& faces, double tolerance,
           CADKernel::ImportProgress* progress = nullptr) {
  Sewn out;
  BRepBuilderAPI_Sewing sew(tolerance);
  sew.Add(faces);
  if (progress != nullptr) {
    progress->OnPhase(CADKernel::ImportProgress::Phase::Sewing, 0.0);
    Handle(ProgressBridge) bridge =
        new ProgressBridge(progress, CADKernel::ImportProgress::Phase::Sewing);
    Message_ProgressScope scope(bridge->Start(), nullptr, 1);
    sew.Perform(scope.Next());
    if (progress->Cancelled()) {
      out.cancelled = true;
      return out;
    }
  } else {
    sew.Perform();
  }
  out.freeEdges = sew.NbFreeEdges();
  const TopoDS_Shape sewn = sew.SewedShape();
  BRep_Builder builder;
  TopoDS_Compound compound;
  builder.MakeCompound(compound);
  int parts = 0;
  TopoDS_Shape last;
  for (TopExp_Explorer ex(sewn, TopAbs_SHELL); ex.More(); ex.Next()) {
    const TopoDS_Shell shell = TopoDS::Shell(ex.Current());
    if (const auto solid = SolidOf(shell)) {
      last = *solid;
      out.solids++;
    } else {
      last = shell;
      out.openShells++;
    }
    builder.Add(compound, last);
    parts++;
  }
  // Faces sewing left on their own are an open surface too.
  for (TopExp_Explorer ex(sewn, TopAbs_FACE, TopAbs_SHELL); ex.More();
       ex.Next()) {
    last = ex.Current();
    builder.Add(compound, last);
    out.openShells++;
    parts++;
  }
  out.shape = parts == 1 ? last : TopoDS_Shape(compound);
  return out;
}

// An IGES of trimmed surfaces often writes each face as an entity of its
// own, with no name and no structure: XCAF makes each a product, and sewn
// one by one each stays an open face where the file meant a box. The unnamed
// products that hold faces and no solid are one quilt, placed as their
// instances place them, sewn together after this
// (docs/interchange/README.md#iges). A named one stays a product of its own.
void MergeLooseSurfaces(CADKernel::ImportedModel& out) {
  std::vector<bool> loose(out.products.size(), false);
  int count = 0;
  for (size_t i = 0; i < out.products.size(); i++) {
    const TopoDS_Shape& s = out.products[i].shape.GetShape();
    if (out.products[i].name.empty() && !s.IsNull() &&
        !TopExp_Explorer(s, TopAbs_SOLID).More() &&
        TopExp_Explorer(s, TopAbs_FACE).More()) {
      loose[i] = true;
      count++;
    }
  }
  if (count < 2)
    return;
  BRep_Builder bb;
  TopoDS_Compound quilt;
  bb.MakeCompound(quilt);
  std::vector<CADKernel::ImportedInstance> kept;
  for (const CADKernel::ImportedInstance& inst : out.instances) {
    if (!loose[inst.product]) {
      kept.push_back(inst);
      continue;
    }
    const CADShape placed =
        out.products[inst.product].shape.Transformed(inst.transform);
    for (TopExp_Explorer ex(placed.GetShape(), TopAbs_FACE); ex.More();
         ex.Next())
      bb.Add(quilt, ex.Current());
  }
  // The others keep their indices: the quilt goes at the end, and the
  // products it took are left empty (an instance names none of them).
  for (size_t i = 0; i < out.products.size(); i++)
    if (loose[i])
      out.products[i].shape = CADShape();
  CADKernel::ImportedShape merged;
  merged.shape = CADShape(quilt);
  out.products.push_back(std::move(merged));
  kept.push_back({out.products.size() - 1, glm::dmat4(1.0), ""});
  out.instances = std::move(kept);
}

// Surfaces become bodies, or are counted (docs/interchange/README.md#iges):
// a product with faces but no solid is sewn at `resolution`, the tolerance
// the file itself declares. When that leaves it open, it is sewn again at
// tolerances taken from the part's size -- 1/10000 of its box's diagonal,
// then wider in steps up to 1/1000 -- since real files' gaps are wider than
// the resolution they claim; the first that closes it is kept, and the note
// says which. A tolerance is taken only while it keeps every face and gives
// a valid shell, so a gap is never closed by losing a face. A shell that
// stays open at 1/1000 of its size stays a shell, and the note names the
// widest tolerance tried.
void SewProduct(CADKernel::ImportedShape& product, double resolution,
                std::vector<std::string>& notes) {
  const TopoDS_Shape& shape = product.shape.GetShape();
  if (shape.IsNull())
    return;
  if (TopExp_Explorer(shape, TopAbs_SOLID).More())
    return; // a solid already: nothing to sew
  int faces = 0;
  for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next())
    faces++;
  if (faces == 0)
    return;
  const std::string who = product.name.empty() ? std::string("the surfaces")
                                               : "\"" + product.name + "\"";
  Sewn sewn = SewAt(shape, resolution);
  std::string at = FormatMm(resolution) + " mm (the file's resolution)";
  bool widened = false;
  if (sewn.openShells > 0) {
    Bnd_Box box;
    BRepBndLib::Add(shape, box);
    const double diagonal = box.IsVoid() ? 0.0 : std::sqrt(box.SquareExtent());
    const auto keepsEveryFace = [&](const Sewn& s) {
      int n = 0;
      for (TopExp_Explorer ex(s.shape, TopAbs_FACE); ex.More(); ex.Next())
        n++;
      return n == faces && BRepCheck_Analyzer(s.shape).IsValid();
    };
    for (const int fraction : {10000, 5000, 2000, 1000}) {
      const double sized = diagonal / fraction;
      if (sized <= resolution)
        continue;
      Sewn wider = SewAt(shape, sized);
      const std::string here =
          FormatMm(sized) + " mm (1/" + std::to_string(fraction) +
          " of its size; the file's " + FormatMm(resolution) +
          " mm resolution left it open)";
      if (wider.openShells < sewn.openShells && keepsEveryFace(wider)) {
        sewn = std::move(wider);
        widened = true;
        at = here;
      } else if (!widened && sewn.openShells > 0) {
        at = FormatMm(resolution) + " mm to " + FormatMm(sized) + " mm (1/" +
             std::to_string(fraction) + " of its size)";
      }
      if (sewn.openShells == 0)
        break;
    }
  }
  product.shape = CADShape(sewn.shape);
  // Sewn shut at the file's own resolution is what the file meant: nothing
  // to say. A wider tolerance, or a shell left open, is.
  if (sewn.openShells == 0 && !widened)
    return;
  if (sewn.openShells == 0)
    notes.push_back(who + ": " + std::to_string(faces) + " faces sewn into " +
                    std::to_string(sewn.solids) +
                    (sewn.solids == 1 ? " solid" : " solids") + " at " + at);
  else
    notes.push_back(who + ": " + std::to_string(faces) + " faces sewn at " +
                    at + " leave " + std::to_string(sewn.openShells) +
                    " open " + (sewn.openShells == 1 ? "shell" : "shells") +
                    " (" + std::to_string(sewn.freeEdges) +
                    " free edges), kept as a surface, not a solid");
}

} // namespace

bool CADKernel::LoadIGESStructured(const std::string& filename,
                                   ImportedModel& out,
                                   ImportProgress* progress) {
  out = {};
  if (!std::filesystem::exists(filename))
    return false;

  std::scoped_lock exchange(DataExchangeMutex()); // XcafDocument.h
  XcafDocument doc;
  IGESCAFControl_Reader reader;
  reader.SetNameMode(Standard_True);
  reader.SetColorMode(Standard_True);
  reader.SetLayerMode(Standard_True);
  if (progress != nullptr)
    progress->OnPhase(ImportProgress::Phase::ReadingFile, -1.0);
  if (reader.ReadFile(filename.c_str()) != IFSelect_RetDone)
    return false;
  if (progress != nullptr && progress->Cancelled())
    return false;

  // The global section: who wrote it, and the resolution it promises (field
  // 19, in file units; UnitValue is millimetres per file unit).
  double resolution = 1e-3;
  out.origin.format = "IGES";
  if (const Handle(IGESData_IGESModel) model = reader.IGESModel();
      !model.IsNull()) {
    const IGESData_GlobalSection& g = model->GlobalSection();
    out.origin.fields.push_back(
        {"global section native system ID", HString(g.SystemId())});
    out.origin.fields.push_back(
        {"global section preprocessor version", HString(g.InterfaceVersion())});
    const double r = g.Resolution() * g.UnitValue();
    if (std::isfinite(r) && r > 0.0)
      resolution = r;
  }
  try {
    Handle(ProgressBridge) bridge = new ProgressBridge(progress);
    Message_ProgressScope scope(bridge->Start(), nullptr, 1);
    if (!reader.Transfer(doc, scope.Next()))
      return false;
    if (progress != nullptr && progress->Cancelled())
      return false;
  } catch (const Standard_Failure&) {
    return false;
  }
  ModelFromXcaf(doc, out);
  for (ImportedShape& product : out.products) {
    // The IGES translator names an unnamed entity by its shape type.
    if (IsShapeTypeName(product.name))
      product.name.clear();
  }
  MergeLooseSurfaces(out);
  for (ImportedShape& product : out.products)
    SewProduct(product, resolution, out.notes);
  cad::SetAsideLooseGeometry(out, /*surfaces=*/false);
  return !out.instances.empty();
}

namespace {
// One planar face per triangle of `tri`, added to `faces`; returns how many.
// The triangles share their vertices (one per node) and the sewing after
// shares their edges. Built by hand rather than with
// BRepBuilderAPI_MakeShapeOnMesh, which arrived in OCC 7.7: Ubuntu 24.04
// ships 7.6, and its build did not compile (docs/interchange/README.md#obj).
// A triangle too thin to span a plane is skipped, as the STL reader does.
// `progress` hears how far through `total` triangles (`done` before these)
// the faces are, and a cancel stops the loop: -1.
int AddTriangleFaces(const Handle(Poly_Triangulation) & tri,
                     const TopLoc_Location& loc, BRep_Builder& builder,
                     TopoDS_Compound& faces,
                     CADKernel::ImportProgress* progress = nullptr,
                     int done = 0, int total = 0) {
  const gp_Trsf trsf = loc.Transformation();
  std::vector<TopoDS_Vertex> vertices(tri->NbNodes() + 1);
  for (int i = 1; i <= tri->NbNodes(); i++)
    vertices[i] = BRepBuilderAPI_MakeVertex(tri->Node(i).Transformed(trsf));
  int made = 0;
  for (int t = 1; t <= tri->NbTriangles(); t++) {
    if (progress != nullptr && t % 4096 == 0) {
      if (progress->Cancelled())
        return -1;
      progress->OnPhase(CADKernel::ImportProgress::Phase::Building,
                        total > 0 ? static_cast<double>(done + t) / total
                                  : -1.0);
    }
    int a = 0, b = 0, c = 0;
    tri->Triangle(t).Get(a, b, c);
    if (a == b || b == c || a == c)
      continue;
    try {
      BRepBuilderAPI_MakePolygon wire(vertices[a], vertices[b], vertices[c],
                                      Standard_True);
      if (!wire.IsDone())
        continue;
      BRepBuilderAPI_MakeFace face(wire.Wire(), Standard_True);
      if (!face.IsDone())
        continue;
      builder.Add(faces, face.Face());
      made++;
    } catch (const Standard_Failure&) {
      // collinear corners: no plane to put the face in
    }
  }
  return made;
}
} // namespace

bool CADKernel::LoadOBJStructured(const std::string& filename,
                                  ImportedModel& out,
                                  ImportProgress* progress) {
  out = {};
  if (!std::filesystem::exists(filename))
    return false;
  std::scoped_lock exchange(DataExchangeMutex()); // XcafDocument.h
  XcafDocument doc;
  RWObj_CafReader reader;
  reader.SetDocument(doc.Get());
  // No unit and no axis conversion: an OBJ has neither, the import scales
  // by the unit it is told and turns by its up axis.
  reader.SetSystemLengthUnit(0.001);
  reader.SetFileLengthUnit(0.001);
  if (progress != nullptr)
    progress->OnPhase(ImportProgress::Phase::ReadingFile, -1.0);
  try {
    Handle(ProgressBridge) bridge =
        new ProgressBridge(progress, ImportProgress::Phase::ReadingFile);
    Message_ProgressScope scope(bridge->Start(), nullptr, 1);
    if (!reader.Perform(TCollection_AsciiString(filename.c_str()),
                        scope.Next()))
      return false;
  } catch (const Standard_Failure&) {
    return false;
  }
  if (progress != nullptr && progress->Cancelled())
    return false;
  out.origin.format = "OBJ";
  // Every product's triangles, for one fraction over all of them.
  int total = 0;
  for (ImportedShape& product : out.products)
    if (!product.shape.GetShape().IsNull())
      for (TopExp_Explorer ex(product.shape.GetShape(), TopAbs_FACE); ex.More();
           ex.Next()) {
        TopLoc_Location loc;
        const Handle(Poly_Triangulation) tri =
            BRep_Tool::Triangulation(TopoDS::Face(ex.Current()), loc);
        if (!tri.IsNull())
          total += tri->NbTriangles();
      }
  int done = 0;
  ModelFromXcaf(doc, out);
  // Each object's triangles become planar faces (one per triangle, as
  // LoadSTL makes), sewn and promoted to a solid when they close.
  for (ImportedShape& product : out.products) {
    const TopoDS_Shape& mesh = product.shape.GetShape();
    if (mesh.IsNull())
      continue;
    BRep_Builder builder;
    TopoDS_Compound faces;
    builder.MakeCompound(faces);
    int pieces = 0;
    for (TopExp_Explorer ex(mesh, TopAbs_FACE); ex.More(); ex.Next()) {
      TopLoc_Location loc;
      const Handle(Poly_Triangulation) tri =
          BRep_Tool::Triangulation(TopoDS::Face(ex.Current()), loc);
      if (tri.IsNull())
        continue;
      const int made =
          AddTriangleFaces(tri, loc, builder, faces, progress, done, total);
      if (made < 0) {
        out = {};
        return false; // cancelled
      }
      pieces += made;
      done += tri->NbTriangles();
    }
    if (pieces == 0) {
      product.shape = CADShape();
      continue;
    }
    // Sewn tight: the vertices of one OBJ are shared by index, so the
    // triangles meet exactly; the tolerance only has to absorb rounding.
    Bnd_Box box;
    BRepBndLib::Add(faces, box);
    const double diagonal = box.IsVoid() ? 1.0 : std::sqrt(box.SquareExtent());
    Sewn sewn = SewAt(faces, diagonal * 1e-7, progress);
    if (sewn.cancelled) {
      out = {};
      return false;
    }
    product.shape = CADShape(sewn.shape);
    if (sewn.openShells > 0)
      out.notes.push_back((product.name.empty() ? std::string("a mesh")
                                                : "\"" + product.name + "\"") +
                          " is not closed (" + std::to_string(sewn.freeEdges) +
                          " free edges): kept as a surface, not a solid");
  }
  return !out.instances.empty();
}

bool CADKernel::FacetsFromMesh(const mesh::TriMesh& m, CADShape& shape,
                               std::string& note, ImportProgress* progress) {
  shape = CADShape();
  note.clear();
  if (m.triangles.empty())
    return false;
  Handle(Poly_Triangulation) tri = new Poly_Triangulation(
      static_cast<int>(m.positions.size()),
      static_cast<int>(m.triangles.size()), Standard_False);
  for (size_t i = 0; i < m.positions.size(); i++)
    tri->SetNode(static_cast<int>(i + 1),
                 gp_Pnt(m.positions[i].x, m.positions[i].y, m.positions[i].z));
  for (size_t t = 0; t < m.triangles.size(); t++)
    tri->SetTriangle(static_cast<int>(t + 1),
                     Poly_Triangle(static_cast<int>(m.triangles[t][0] + 1),
                                   static_cast<int>(m.triangles[t][1] + 1),
                                   static_cast<int>(m.triangles[t][2] + 1)));
  BRep_Builder builder;
  TopoDS_Compound faces;
  builder.MakeCompound(faces);
  const int total = static_cast<int>(m.triangles.size());
  const int made = AddTriangleFaces(tri, TopLoc_Location(), builder, faces,
                                    progress, 0, total);
  if (made <= 0)
    return false; // cancelled, or nothing spans a plane
  // The mesh is welded, so the triangles meet exactly; the tolerance only
  // has to absorb rounding, as an OBJ's.
  Bnd_Box box;
  BRepBndLib::Add(faces, box);
  const double diagonal = box.IsVoid() ? 1.0 : std::sqrt(box.SquareExtent());
  Sewn sewn = SewAt(faces, diagonal * 1e-7, progress);
  if (sewn.cancelled)
    return false;
  shape = CADShape(sewn.shape);
  if (sewn.openShells > 0)
    note = "the mesh is not closed (" + std::to_string(sewn.freeEdges) +
           " free edges): kept as a surface, not a solid";
  return true;
}

namespace {

// Whether `f` spans its surface's whole u period and has an edge it uses
// ONCE lying along the period's bound -- the seam line, where u = u0 and
// u = u0 + period are one place. A STEP reader cannot tell which side of
// the face such an edge is on: a mirrored sphere's face whose seam ran from
// its south pole up to a ring's top plane, and on along the plane's edge,
// read back as 39 mm2 of its 275 (`--metamorphic` seed 163).
bool HasEdgeOnSeamLine(const TopoDS_Face& f) {
  const Handle(Geom_Surface) surf = BRep_Tool::Surface(f);
  if (surf.IsNull() || !surf->IsUPeriodic())
    return false;
  Standard_Real u0 = 0.0, u1 = 0.0, v0 = 0.0, v1 = 0.0;
  BRepTools::UVBounds(f, u0, u1, v0, v1);
  constexpr double kTol = 1e-7;
  if (u1 - u0 < surf->UPeriod() - kTol)
    return false;
  for (TopExp_Explorer ex(f, TopAbs_EDGE); ex.More(); ex.Next()) {
    const TopoDS_Edge& e = TopoDS::Edge(ex.Current());
    if (BRep_Tool::Degenerated(e) || BRep_Tool::IsClosed(e, f))
      continue;
    Standard_Real a = 0.0, b = 0.0;
    const Handle(Geom2d_Curve) pc = BRep_Tool::CurveOnSurface(e, f, a, b);
    if (pc.IsNull())
      continue;
    for (const double bound : {u0, u1}) {
      bool on = true;
      for (const double t : {a, 0.5 * (a + b), b})
        on = on && std::abs(pc->Value(t).X() - bound) < kTol;
      if (on)
        return true;
    }
  }
  return false;
}

// Such a face is written as two halves, split across its period
// (ShapeUpgrade_ClosedFaceDivide): neither half spans the period, so no
// edge sits where u0 and u0 + period meet, and the reader has no side to
// guess. Exact -- the halves are the face -- and only such faces are split,
// so every other face keeps its count through a round trip. `copied`: the
// shape is the writer's own already; otherwise it shares faces with the
// document's body and is copied before anything is split.
//
// `pieces`, when given, is set to how many faces each face of `in` became,
// in TopExp_Explorer order: 1, or the halves of a split one. The faces
// come out in the same order, so face i of `in` is faces
// [sum(pieces[0..i)), + pieces[i]) of the result (StepPart's PMI and
// colours name faces by that index).
TopoDS_Shape SplitAtSeamLine(const TopoDS_Shape& in, bool copied, size_t* split,
                             std::vector<int>* pieces = nullptr) {
  if (pieces != nullptr) {
    pieces->clear();
    for (TopExp_Explorer fx(in, TopAbs_FACE); fx.More(); fx.Next())
      pieces->push_back(1);
  }
  std::vector<TopoDS_Face> faces;
  for (TopExp_Explorer fx(in, TopAbs_FACE); fx.More(); fx.Next())
    if (HasEdgeOnSeamLine(TopoDS::Face(fx.Current())))
      faces.push_back(TopoDS::Face(fx.Current()));
  if (faces.empty())
    return in;
  TopoDS_Shape s =
      copied ? in : BRepBuilderAPI_Copy(in, /*copyGeom=*/Standard_True).Shape();
  if (!copied) {
    faces.clear();
    for (TopExp_Explorer fx(s, TopAbs_FACE); fx.More(); fx.Next())
      if (HasEdgeOnSeamLine(TopoDS::Face(fx.Current())))
        faces.push_back(TopoDS::Face(fx.Current()));
  }
  Handle(ShapeBuild_ReShape) context = new ShapeBuild_ReShape;
  size_t n = 0;
  for (const TopoDS_Face& f : faces) {
    ShapeUpgrade_ClosedFaceDivide divide(f);
    divide.SetNbSplitPoints(1);
    divide.SetContext(context);
    if (divide.Perform()) {
      context->Replace(f, divide.Result());
      n++;
    }
  }
  if (split != nullptr)
    *split += n;
  if (pieces != nullptr && n > 0) {
    size_t i = 0;
    for (TopExp_Explorer fx(s, TopAbs_FACE); fx.More(); fx.Next(), i++)
      if (i < pieces->size() && context->IsRecorded(fx.Current())) {
        int k = 0;
        for (TopExp_Explorer px(context->Value(fx.Current()), TopAbs_FACE);
             px.More(); px.Next())
          k++;
        (*pieces)[i] = std::max(k, 1);
      }
  }
  return n > 0 ? context->Apply(s) : s;
}

// A shape as STEP should receive it, and the writer told to leave it alone
// (docs/interchange/README.md#step-round-trip). Two of the writer's own
// default preparations broke a round trip through OpenCASCADE's reader:
//
//   - DirectFaces turns a left-handed surface right-handed by mirroring its
//     u, and keeps the face's pcurves where that leaves them: a hemisphere
//     cut at u in [pi, 2pi] went out at [-2pi, -pi], outside the [0, 2pi)
//     a STEP spherical_surface is parametrized over. The reader closed that
//     wire across three half-turns, a face larger than its whole sphere,
//     and the cut came back as solid: 8181 mm3 of a Ø25 sphere gone.
//   - SplitCommonVertex gives an inner loop that touches the outer loop its
//     own vertex, and compares the vertices with their orientation: a
//     closed edge (a hole's circle touching the face's edge) got the new
//     vertex at one end only and went out as a circle between two vertices
//     at one point, which the reader joined into an unorientable shell.
//
// So the right-handed surfaces are made here, every face on a periodic
// surface has its pcurves moved into the first period, a face with an edge
// on its seam line is split in two (SplitAtSeamLine), and the writer runs
// no shape processing of its own. Sharing a vertex between loops is valid
// STEP, and the reader takes it as it is.
TopoDS_Shape StepReady(const TopoDS_Shape& in, size_t* split = nullptr,
                       std::vector<int>* pieces = nullptr) {
  if (pieces != nullptr)
    pieces->clear();
  if (in.IsNull())
    return in;
  // A mesh body's faces carry triangles and no surface: nothing to do.
  for (TopExp_Explorer fx(in, TopAbs_FACE); fx.More(); fx.Next())
    if (BRep_Tool::Surface(TopoDS::Face(fx.Current())).IsNull())
      return in;
  try {
    TopoDS_Shape s = ShapeCustom::DirectFaces(in);
    // How far a surface's faces sit from its first period: by the lowest
    // parameter of any face on it, since an edge between two faces on one
    // surface holds ONE pair of pcurves for both, and moving them for one
    // face moves them for the other.
    struct OnSurface {
      const Geom_Surface* surface = nullptr;
      TopLoc_Location location;
      std::vector<TopoDS_Face> faces;
      double u0 = std::numeric_limits<double>::infinity();
      double v0 = std::numeric_limits<double>::infinity();
    };
    const auto group = [](const TopoDS_Shape& shape) {
      std::vector<OnSurface> out;
      for (TopExp_Explorer fx(shape, TopAbs_FACE); fx.More(); fx.Next()) {
        const TopoDS_Face& f = TopoDS::Face(fx.Current());
        TopLoc_Location loc;
        const Handle(Geom_Surface) surf = BRep_Tool::Surface(f, loc);
        if (!surf->IsUPeriodic() && !surf->IsVPeriodic())
          continue;
        auto it = std::find_if(out.begin(), out.end(), [&](const OnSurface& o) {
          return o.surface == surf.get() && o.location.IsEqual(loc);
        });
        if (it == out.end()) {
          out.push_back({surf.get(), loc, {}});
          it = std::prev(out.end());
        }
        OnSurface& g = *it;
        Standard_Real u0 = 0.0, u1 = 0.0, v0 = 0.0, v1 = 0.0;
        BRepTools::UVBounds(f, u0, u1, v0, v1);
        g.faces.push_back(f);
        g.u0 = std::min(g.u0, u0);
        g.v0 = std::min(g.v0, v0);
      }
      return out;
    };
    const auto shiftOf = [](const OnSurface& g) {
      const Handle(Geom_Surface) surf = BRep_Tool::Surface(g.faces.front());
      const auto shift = [](bool periodic, double period, double lo) {
        return periodic ? -std::floor((lo + Precision::PConfusion()) / period) *
                              period
                        : 0.0;
      };
      return gp_Vec2d(shift(surf->IsUPeriodic(),
                            surf->IsUPeriodic() ? surf->UPeriod() : 1.0, g.u0),
                      shift(surf->IsVPeriodic(),
                            surf->IsVPeriodic() ? surf->VPeriod() : 1.0, g.v0));
    };
    bool any = false;
    for (const OnSurface& g : group(s))
      any = any || shiftOf(g).SquareMagnitude() > 0.0;
    if (!any)
      return SplitAtSeamLine(s, /*copied=*/false, split, pieces);
    // The pcurves are written in place, so on a copy: DirectFaces shares
    // every face it did not turn with the document's own body.
    s = BRepBuilderAPI_Copy(s, /*copyGeom=*/Standard_True).Shape();
    BRep_Builder builder;
    for (const OnSurface& g : group(s)) {
      const gp_Vec2d d = shiftOf(g);
      if (d.SquareMagnitude() == 0.0)
        continue;
      TopTools_MapOfShape done;
      for (const TopoDS_Face& face : g.faces)
        for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next()) {
          const TopoDS_Edge edge =
              TopoDS::Edge(ex.Current().Oriented(TopAbs_FORWARD));
          if (!done.Add(edge))
            continue;
          Standard_Real first = 0.0, last = 0.0;
          const Handle(Geom2d_Curve) c1 =
              BRep_Tool::CurveOnSurface(edge, face, first, last);
          if (c1.IsNull())
            continue;
          const Handle(Geom2d_Curve) m1 =
              Handle(Geom2d_Curve)::DownCast(c1->Translated(d));
          const Standard_Real tol = BRep_Tool::Tolerance(edge);
          if (BRep_Tool::IsClosed(edge, face)) {
            Standard_Real f2 = 0.0, l2 = 0.0;
            const Handle(Geom2d_Curve) c2 = BRep_Tool::CurveOnSurface(
                TopoDS::Edge(edge.Reversed()), face, f2, l2);
            builder.UpdateEdge(
                edge, m1, Handle(Geom2d_Curve)::DownCast(c2->Translated(d)),
                face, tol);
          } else {
            builder.UpdateEdge(edge, m1, face, tol);
          }
          builder.Range(edge, face, first, last);
        }
    }
    return SplitAtSeamLine(s, /*copied=*/true, split, pieces);
  } catch (const Standard_Failure&) {
    if (pieces != nullptr)
      pieces->clear(); // unknown: the caller maps one face to one
    return in;         // as before: the writer gets the body as it is
  }
}

// The writer's own shape processing off (see StepReady). 7.9 takes it as
// flags; before, it is the resource sequence named by write.step.sequence,
// and a sequence the resource does not define runs no operation.
template <class Writer> void NoShapeProcessing(Writer& writer) {
#if OCC_VERSION_HEX >= 0x070900
  writer.SetShapeProcessFlags(ShapeProcess::OperationsFlags());
#else
  (void)writer;
  Interface_Static::SetCVal("write.step.sequence", "LoboleNoProcessing");
#endif
}

} // namespace

bool CADKernel::SaveSTEP(const std::string& filename,
                         const std::vector<CADShape>& shapes) {
  if (shapes.empty())
    return false;

  std::scoped_lock exchange(DataExchangeMutex()); // XcafDocument.h
  STEPControl_Writer writer;
  NoShapeProcessing(writer);

  for (const auto& shape : shapes) {
    if (shape.IsValid()) {
      writer.Transfer(StepReady(shape.GetShape()), STEPControl_AsIs);
    }
  }

  return writer.Write(filename.c_str()) == IFSelect_RetDone;
}

bool CADKernel::LoadSTL(const std::string& filename, CADShape& shape,
                        ImportProgress* progress) {
  TopoDS_Shape occShape;
#ifdef LOBOLE_STL_PROGRESS
  if (progress != nullptr) {
    // StlAPI_Reader::Read, with the ranges it does not pass on.
    progress->OnPhase(ImportProgress::Phase::ReadingFile, -1.0);
    Handle(Poly_Triangulation) mesh;
    {
      Handle(ProgressBridge) bridge =
          new ProgressBridge(progress, ImportProgress::Phase::ReadingFile);
      Message_ProgressScope scope(bridge->Start(), nullptr, 1);
      mesh = RWStl::ReadFile(filename.c_str(), scope.Next());
    }
    if (mesh.IsNull() || progress->Cancelled())
      return false;
    progress->OnPhase(ImportProgress::Phase::Building, 0.0);
    BRepBuilderAPI_MakeShapeOnMesh converter(mesh);
    {
      Handle(ProgressBridge) bridge =
          new ProgressBridge(progress, ImportProgress::Phase::Building);
      Message_ProgressScope scope(bridge->Start(), nullptr, 1);
      converter.Build(scope.Next());
    }
    if (progress->Cancelled() || !converter.IsDone())
      return false;
    occShape = converter.Shape();
    if (occShape.IsNull())
      return false;
  } else
#endif
  {
    // Without a range (7.6's reader takes none, and no progress was asked
    // for) the read is one indeterminate phase that cannot stop part-way; a
    // cancel during it is honoured as it ends.
    if (progress != nullptr)
      progress->OnPhase(ImportProgress::Phase::ReadingFile, -1.0);
    StlAPI_Reader reader;
    if (!reader.Read(occShape, filename.c_str()) || occShape.IsNull())
      return false;
    if (progress != nullptr && progress->Cancelled())
      return false;
  }
  // The reader returns the triangles as a COMPOUND of planar faces, not a
  // shell: nothing joins them, so a boolean or a Delete Face saw loose
  // faces while the volume (a surface integral) still read right. Sew them
  // as an OBJ's are -- the reader merges coincident nodes, so the tolerance
  // only has to absorb rounding -- and a closed shell becomes a solid with
  // its material inside; an open mesh stays a surface.
  if (!TopExp_Explorer(occShape, TopAbs_SOLID).More()) {
    Bnd_Box box;
    BRepBndLib::Add(occShape, box);
    const double diagonal = box.IsVoid() ? 1.0 : std::sqrt(box.SquareExtent());
    Sewn sewn = SewAt(occShape, diagonal * 1e-7, progress);
    if (sewn.cancelled)
      return false;
    occShape = sewn.shape;
  }
  shape = CADShape(occShape);
  return true;
}

bool CADKernel::SaveSTL(const std::string& filename, const CADShape& shape,
                        double deflection, double angularDeflectionRad) {
  if (!shape.IsValid())
    return false;

  // Re-mesh explicitly at the requested deflection instead of reusing
  // whatever triangulation the viewport happened to leave on the shape —
  // export quality is then a user choice, not an accident.
  BRepMesh_IncrementalMesh mesh(shape.GetShape(), deflection,
                                /*isRelative=*/false, angularDeflectionRad);
  mesh.Perform();

  StlAPI_Writer writer;
  writer.ASCIIMode() = false; // binary: smaller, faster, slicer-friendly
  return writer.Write(shape.GetShape(), filename.c_str());
}

bool CADKernel::SaveBREP(const std::string& filename, const CADShape& shape) {
  if (!shape.IsValid())
    return false;
  return BRepTools::Write(shape.GetShape(), filename.c_str());
}

bool CADKernel::LoadBREP(const std::string& filename, CADShape& shape) {
  if (!std::filesystem::exists(filename))
    return false;
  // Read as bytes and bounded: a damaged .brep overran OCC 7.6's stack
  // (cad/BoundedRead.h).
  std::ifstream in(filename, std::ios::binary);
  if (!in)
    return false;
  const std::string bytes((std::istreambuf_iterator<char>(in)),
                          std::istreambuf_iterator<char>());
  const TopoDS_Shape s = cad::ReadTextBrep(bytes);
  if (s.IsNull())
    return false;
  shape = CADShape(s);
  return true;
}

bool CADKernel::SaveSTEPStructured(const std::string& filename,
                                   const ImportedModel& model,
                                   const std::string& assemblyName) {
  if (model.products.empty() || model.instances.empty())
    return false;
  StepExportModel m;
  for (const auto& p : model.products) {
    StepBody body{p.shape, "", std::nullopt};
    if (p.hasColor)
      body.color = p.color;
    m.parts.push_back({p.name, {std::move(body)}});
  }
  StepAssembly top{assemblyName, {}};
  for (const auto& inst : model.instances)
    top.components.push_back({false, inst.product, inst.transform, inst.name});
  m.assemblies.push_back(std::move(top));
  m.rootIsAssembly = true;
  m.root = 0;
  return SaveSTEPModel(filename, m);
}

namespace {
// A rigid glm placement as OCC's, or nullopt for one that is not rigid
// (sheared, scaled, degenerate or mirrored).
std::optional<gp_Trsf> RigidTrsf(const glm::dmat4& m) {
  // A placement's rotation matrix is orthonormal only to its rounding (it
  // was 1e-7 when placements were float). Handing that to gp_Trsf::SetValues
  // reads the determinant's rounding as a SCALE a hair off 1, and
  // OpenCASCADE 7.6 refuses to move a shape by a scaling location ("Moving with
  // scaling transformation is forbidden") where 7.9 lets it pass. So check the
  // axes are unit and orthogonal to that rounding, refuse a mirror, and rebuild
  // the rotation from a normalized quaternion: its scale is then exactly 1.
  const gp_XYZ x(m[0][0], m[0][1], m[0][2]);
  const gp_XYZ y(m[1][0], m[1][1], m[1][2]);
  const gp_XYZ z(m[2][0], m[2][1], m[2][2]);
  constexpr double kTol = 1e-4;
  for (const gp_XYZ* a : {&x, &y, &z})
    if (std::abs(a->Modulus() - 1.0) > kTol)
      return std::nullopt;
  if (std::abs(x.Dot(y)) > kTol || std::abs(y.Dot(z)) > kTol ||
      std::abs(z.Dot(x)) > kTol || x.Crossed(y).Dot(z) < 0.0)
    return std::nullopt;
  gp_Quaternion q;
  q.SetMatrix(gp_Mat(x, y, z)); // columns
  q.Normalize();
  gp_Trsf t;
  t.SetTransformation(q, gp_Vec(m[3][0], m[3][1], m[3][2]));
  return t;
}
} // namespace

namespace {

// ISO 1101's symbols as XCAF's geometric tolerance types: the fourteen map
// one to one (circularity is XCAF's CircularityOrRoundness).
std::optional<XCAFDimTolObjects_GeomToleranceType>
XcafToleranceType(const std::string& symbol) {
  static const std::pair<const char*, XCAFDimTolObjects_GeomToleranceType>
      kTypes[] = {
          {"straightness", XCAFDimTolObjects_GeomToleranceType_Straightness},
          {"flatness", XCAFDimTolObjects_GeomToleranceType_Flatness},
          {"circularity",
           XCAFDimTolObjects_GeomToleranceType_CircularityOrRoundness},
          {"cylindricity", XCAFDimTolObjects_GeomToleranceType_Cylindricity},
          {"profile_line", XCAFDimTolObjects_GeomToleranceType_ProfileOfLine},
          {"profile_surface",
           XCAFDimTolObjects_GeomToleranceType_ProfileOfSurface},
          {"parallelism", XCAFDimTolObjects_GeomToleranceType_Parallelism},
          {"perpendicularity",
           XCAFDimTolObjects_GeomToleranceType_Perpendicularity},
          {"angularity", XCAFDimTolObjects_GeomToleranceType_Angularity},
          {"position", XCAFDimTolObjects_GeomToleranceType_Position},
          {"coaxiality", XCAFDimTolObjects_GeomToleranceType_Coaxiality},
          {"symmetry", XCAFDimTolObjects_GeomToleranceType_Symmetry},
          {"circular_runout",
           XCAFDimTolObjects_GeomToleranceType_CircularRunout},
          {"total_runout", XCAFDimTolObjects_GeomToleranceType_TotalRunout},
      };
  for (const auto& [name, type] : kTypes)
    if (symbol == name)
      return type;
  return std::nullopt;
}

// An ISO 286 fundamental deviation's letters as XCAF's form variance; the
// case says hole or shaft, which XCAF holds apart.
std::optional<XCAFDimTolObjects_DimensionFormVariance>
XcafFormVariance(std::string letters) {
  for (char& c : letters)
    c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
  static const std::pair<const char*, XCAFDimTolObjects_DimensionFormVariance>
      kLetters[] = {
          {"A", XCAFDimTolObjects_DimensionFormVariance_A},
          {"B", XCAFDimTolObjects_DimensionFormVariance_B},
          {"C", XCAFDimTolObjects_DimensionFormVariance_C},
          {"CD", XCAFDimTolObjects_DimensionFormVariance_CD},
          {"D", XCAFDimTolObjects_DimensionFormVariance_D},
          {"E", XCAFDimTolObjects_DimensionFormVariance_E},
          {"EF", XCAFDimTolObjects_DimensionFormVariance_EF},
          {"F", XCAFDimTolObjects_DimensionFormVariance_F},
          {"FG", XCAFDimTolObjects_DimensionFormVariance_FG},
          {"G", XCAFDimTolObjects_DimensionFormVariance_G},
          {"H", XCAFDimTolObjects_DimensionFormVariance_H},
          {"JS", XCAFDimTolObjects_DimensionFormVariance_JS},
          {"J", XCAFDimTolObjects_DimensionFormVariance_J},
          {"K", XCAFDimTolObjects_DimensionFormVariance_K},
          {"M", XCAFDimTolObjects_DimensionFormVariance_M},
          {"N", XCAFDimTolObjects_DimensionFormVariance_N},
          {"P", XCAFDimTolObjects_DimensionFormVariance_P},
          {"R", XCAFDimTolObjects_DimensionFormVariance_R},
          {"S", XCAFDimTolObjects_DimensionFormVariance_S},
          {"T", XCAFDimTolObjects_DimensionFormVariance_T},
          {"U", XCAFDimTolObjects_DimensionFormVariance_U},
          {"V", XCAFDimTolObjects_DimensionFormVariance_V},
          {"X", XCAFDimTolObjects_DimensionFormVariance_X},
          {"Y", XCAFDimTolObjects_DimensionFormVariance_Y},
          {"Z", XCAFDimTolObjects_DimensionFormVariance_Z},
          {"ZA", XCAFDimTolObjects_DimensionFormVariance_ZA},
          {"ZB", XCAFDimTolObjects_DimensionFormVariance_ZB},
          {"ZC", XCAFDimTolObjects_DimensionFormVariance_ZC},
      };
  for (const auto& [name, v] : kLetters)
    if (letters == name)
      return v;
  return std::nullopt;
}

// The XCAF grade that makes OpenCASCADE's writer put IT`grade` in the
// file. Its writer (STEPCAFControl_GDTProperty::GetLimitsAndFits, 7.9)
// writes the enum's value PLUS one, where IT<n> is the value n + 1: IT7
// went out as "9", a hole twice as loose, while its reader reads "7" back
// as IT7. So the grade is passed one lower than it is, which the writer
// writes as it is; the PMI test reads the file back and fails if a fixed
// writer ever writes it two lower. IT01, IT0 and IT1 have no value that
// writes them, so ui::AddPartPmi writes those classes as their limits.
std::optional<XCAFDimTolObjects_DimensionGrade> XcafGrade(int grade) {
  if (grade < 2 || grade > 18)
    return std::nullopt;
  return static_cast<XCAFDimTolObjects_DimensionGrade>(grade - 1);
}

} // namespace

bool CADKernel::SaveSTEPModel(const std::string& filename,
                              const StepExportModel& model, std::string* error,
                              size_t* facesSplit,
                              std::vector<StepPmiSkipped>* pmiSkipped) {
  const auto fail = [&](std::string why) {
    if (error != nullptr)
      *error = std::move(why);
    return false;
  };
  const size_t rootCount =
      model.rootIsAssembly ? model.assemblies.size() : model.parts.size();
  if (model.root >= rootCount)
    return fail("nothing to write: the export has no root");

  std::scoped_lock exchange(DataExchangeMutex()); // XcafDocument.h
  XcafDocument doc;
  Handle(XCAFDoc_ShapeTool) shapes =
      XCAFDoc_DocumentTool::ShapeTool(doc->Main());
  Handle(XCAFDoc_ColorTool) colors =
      XCAFDoc_DocumentTool::ColorTool(doc->Main());
  // Our geometry is in millimetres. Say so on the document and to the
  // writer, rather than relying on both defaulting to it.
  XCAFDoc_DocumentTool::SetLengthUnit(doc, 0.001);
  Interface_Static::SetCVal("write.step.unit", "MM");

  const auto name = [](const TDF_Label& label, const std::string& n) {
    if (!n.empty())
      TDataStd_Name::Set(label, n.c_str());
  };
  // Colours are linear, as the shaders light them; OCC's RGB is linear too
  // and the writer converts to the file's sRGB itself.
  const auto paint = [&](const TDF_Label& label,
                         const std::optional<glm::vec3>& c) {
    if (c)
      colors->SetColor(label,
                       Quantity_Color(c->r, c->g, c->b, Quantity_TOC_RGB),
                       XCAFDoc_ColorSurf);
  };
  // A body as the solid it is written as. XCAF makes a LOCATED shape an
  // assembly of one placed component, again anonymous ("SOLID"). A body's
  // location is where it sits in its part, which is exactly what the product
  // must hold: bake it into the geometry.
  size_t split = 0;
  // What each face of the body became in the file, by index: one face, or
  // the halves StepReady split it into.
  std::vector<int> pieces;
  const auto ready = [&split, &pieces](const StepBody& b) {
    TopoDS_Shape shape = b.shape.GetShape();
    if (!shape.Location().IsIdentity()) {
      BRepBuilderAPI_Transform bake(shape.Located(TopLoc_Location()),
                                    shape.Location().Transformation(),
                                    /*copy=*/Standard_True);
      if (bake.IsDone())
        shape = bake.Shape();
    }
    return StepReady(shape, &split, &pieces);
  };
  // A body's faces as written: for face i of the body, the faces of the
  // written shape it became (StepReady's `pieces`, read right after it).
  const auto facesOf = [&pieces](const TopoDS_Shape& written) {
    std::vector<TopoDS_Shape> all;
    for (TopExp_Explorer ex(written, TopAbs_FACE); ex.More(); ex.Next())
      all.push_back(ex.Current());
    std::vector<std::vector<TopoDS_Shape>> out;
    if (pieces.empty()) {
      for (const TopoDS_Shape& f : all)
        out.push_back({f});
      return out;
    }
    size_t at = 0;
    for (const int n : pieces) {
      std::vector<TopoDS_Shape> one;
      for (int k = 0; k < n && at < all.size(); k++)
        one.push_back(all[at++]);
      out.push_back(std::move(one));
    }
    if (at != all.size())
      out.clear(); // the count does not add up: name no face rather than
                   // the wrong one
    return out;
  };
  // Faces painted apart (v164): a colour on the face's sub-shape label,
  // which a reader lays over the body's. The bake above copies the shape but
  // keeps its face order, so the explorer index still names the face.
  // A face StepReady split is painted on both halves.
  const auto paintFaces = [&](const TDF_Label& label,
                              const std::vector<std::vector<TopoDS_Shape>>& at,
                              const StepBody& b) {
    for (const auto& [index, colour] : b.faceColors) {
      if (index < 0 || static_cast<size_t>(index) >= at.size())
        continue;
      for (const TopoDS_Shape& f : at[static_cast<size_t>(index)]) {
        const TDF_Label sub = shapes->AddSubShape(label, f);
        if (!sub.IsNull())
          paint(sub, colour);
      }
    }
  };

  // Semantic PMI (docs/interchange/README.md#pmi), on the part's product:
  // each object on the sub-shape labels of its faces. What cannot be placed
  // is handed back by id with the reason, never dropped unsaid.
  Handle(XCAFDoc_DimTolTool) dimTol =
      XCAFDoc_DocumentTool::DimTolTool(doc->Main());
  const auto skip = [&](uint64_t id, std::string why) {
    if (pmiSkipped != nullptr)
      pmiSkipped->push_back({id, std::move(why)});
  };
  const auto writePmi =
      [&](const TDF_Label& label, const StepPart& part,
          const std::vector<std::vector<std::vector<TopoDS_Shape>>>& faces) {
        // The labels of the faces `refs` names; empty with `why` when one
        // is not in the written shape.
        const auto labelsOf = [&](const std::vector<StepFace>& refs,
                                  std::string& why) {
          TDF_LabelSequence out;
          for (const StepFace& r : refs) {
            if (r.body >= faces.size() || r.face < 0 ||
                static_cast<size_t>(r.face) >= faces[r.body].size() ||
                faces[r.body][static_cast<size_t>(r.face)].empty()) {
              why = "its face is not in the written shape";
              return TDF_LabelSequence();
            }
            for (const TopoDS_Shape& f :
                 faces[r.body][static_cast<size_t>(r.face)]) {
              const TDF_Label sub = shapes->AddSubShape(label, f);
              if (sub.IsNull()) {
                why = "its face could not be labelled";
                return TDF_LabelSequence();
              }
              out.Append(sub);
            }
          }
          return out;
        };
        // A datum feature's labels by its letter, for the frames.
        std::map<std::string, TDF_LabelSequence> datumFaces;
        for (const StepDatum& d : part.datums) {
          std::string why;
          const TDF_LabelSequence on = labelsOf({d.face}, why);
          if (on.IsEmpty()) {
            skip(d.id, why);
            continue;
          }
          const TDF_Label dl = dimTol->AddDatum();
          Handle(XCAFDimTolObjects_DatumObject) obj =
              new XCAFDimTolObjects_DatumObject();
          obj->SetName(new TCollection_HAsciiString(d.letter.c_str()));
          XCAFDoc_Datum::Set(dl)->SetObject(obj);
          dimTol->SetDatum(on, dl);
          datumFaces[d.letter] = on;
        }
        for (const StepDimension& dim : part.dimensions) {
          std::string why;
          const TDF_LabelSequence first = labelsOf(dim.faces, why);
          const TDF_LabelSequence second =
              dim.distance ? labelsOf(dim.faces2, why) : TDF_LabelSequence();
          if (first.IsEmpty() || (dim.distance && second.IsEmpty())) {
            skip(dim.id, why);
            continue;
          }
          Handle(XCAFDimTolObjects_DimensionObject) obj =
              new XCAFDimTolObjects_DimensionObject();
          obj->SetType(
              dim.distance
                  ? XCAFDimTolObjects_DimensionType_Location_LinearDistance
                  : XCAFDimTolObjects_DimensionType_Size_Diameter);
          obj->SetValue(dim.nominal);
          if (dim.grade != -1) {
            const auto variance = XcafFormVariance(dim.classLetters);
            const auto grade = XcafGrade(dim.grade);
            if (!variance || !grade) {
              skip(dim.id, "class " + dim.classLetters +
                               std::to_string(dim.grade) +
                               " has no STEP form variance and grade");
              continue;
            }
            obj->SetClassOfTolerance(dim.hole, *variance, *grade);
          } else {
            // XCAF holds the lower deviation as its size below nominal; the
            // writer writes it back as the signed lower bound.
            obj->SetLowerTolValue(-dim.lower);
            obj->SetUpperTolValue(dim.upper);
          }
          const TDF_Label dl = dimTol->AddDimension();
          XCAFDoc_Dimension::Set(dl)->SetObject(obj);
          dimTol->SetDimension(first, second, dl);
        }
        for (const StepGeomTolerance& t : part.tolerances) {
          std::string why;
          const auto type = XcafToleranceType(t.symbol);
          if (!type) {
            skip(t.id, "no STEP tolerance type for '" + t.symbol + "'");
            continue;
          }
          std::string missing;
          for (const std::string& l : t.datums)
            if (!datumFaces.contains(l))
              missing += (missing.empty() ? "" : ", ") + l;
          if (!missing.empty()) {
            skip(t.id, "it names datum " + missing + ", which was not written");
            continue;
          }
          const TDF_LabelSequence on = labelsOf(t.faces, why);
          if (on.IsEmpty()) {
            skip(t.id, why);
            continue;
          }
          Handle(XCAFDimTolObjects_GeomToleranceObject) obj =
              new XCAFDimTolObjects_GeomToleranceObject();
          obj->SetType(*type);
          obj->SetValue(t.zone);
          if (t.diameter)
            obj->SetTypeOfValue(
                XCAFDimTolObjects_GeomToleranceTypeValue_Diameter);
          if (t.modifier == 'M')
            obj->SetMaterialRequirementModifier(
                XCAFDimTolObjects_GeomToleranceMatReqModif_M);
          else if (t.modifier == 'L')
            obj->SetMaterialRequirementModifier(
                XCAFDimTolObjects_GeomToleranceMatReqModif_L);
          const TDF_Label tl = dimTol->AddGeomTolerance();
          XCAFDoc_GeomTolerance::Set(tl)->SetObject(obj);
          dimTol->SetGeomTolerance(on, tl);
          // Each datum the frame names, primary first: a datum label of its
          // own carrying the position, on the datum feature's faces. The
          // writer keys datums by letter, so this is the same datum.
          for (size_t k = 0; k < t.datums.size(); k++) {
            const TDF_Label dl = dimTol->AddDatum();
            Handle(XCAFDimTolObjects_DatumObject) d =
                new XCAFDimTolObjects_DatumObject();
            d->SetName(new TCollection_HAsciiString(t.datums[k].c_str()));
            d->SetPosition(static_cast<Standard_Integer>(k + 1));
            XCAFDoc_Datum::Set(dl)->SetObject(d);
            dimTol->SetDatum(datumFaces.at(t.datums[k]), dl);
            dimTol->SetDatumToGeomTol(dl, tl);
          }
        }
      };

  // Parts first: every placement below refers to one of these labels. A
  // part is ONE product: several bodies are one shape of several solids, each
  // named and coloured on its sub-shape (a body is not a part: written as
  // products of their own, every body was a part to a receiving system and
  // to our own import, docs/interchange/README.md#exporting-step).
  std::vector<TDF_Label> partLabels;
  for (const StepPart& part : model.parts) {
    if (part.bodies.empty())
      return fail("part \"" + part.name + "\" has no bodies to write");
    for (const StepBody& b : part.bodies)
      if (!b.shape.IsValid())
        return fail("part \"" + part.name + "\" has an invalid body");
    std::vector<TopoDS_Shape> bodies;
    std::vector<std::vector<std::vector<TopoDS_Shape>>> faces;
    for (const StepBody& b : part.bodies) {
      bodies.push_back(ready(b));
      faces.push_back(facesOf(bodies.back()));
    }
    TDF_Label label;
    if (bodies.size() == 1) {
      label = shapes->AddShape(bodies.front(), /*makeAssembly=*/Standard_False);
      paint(label, part.bodies.front().color);
      paintFaces(label, faces.front(), part.bodies.front());
    } else {
      // Each body as its solids, flat: a STEP name or colour attaches to a
      // solid, not to a compound inside the product's shape (a body a
      // boolean left as a compound of one solid lost its name). A body of
      // several solids names each of them, and a reader takes the solids
      // that share a name as one body (ProductBodies).
      std::vector<std::vector<TopoDS_Shape>> leaves(bodies.size());
      std::function<void(const TopoDS_Shape&, std::vector<TopoDS_Shape>&)>
          flatten = [&](const TopoDS_Shape& c, std::vector<TopoDS_Shape>& to) {
            if (c.ShapeType() != TopAbs_COMPOUND) {
              to.push_back(c);
              return;
            }
            for (TopoDS_Iterator it(c); it.More(); it.Next())
              flatten(it.Value(), to);
          };
      BRep_Builder builder;
      TopoDS_Compound compound;
      builder.MakeCompound(compound);
      for (size_t i = 0; i < bodies.size(); i++) {
        flatten(bodies[i], leaves[i]);
        for (const TopoDS_Shape& leaf : leaves[i])
          builder.Add(compound, leaf);
      }
      label = shapes->AddShape(compound, /*makeAssembly=*/Standard_False);
      for (size_t i = 0; i < bodies.size(); i++) {
        for (const TopoDS_Shape& leaf : leaves[i]) {
          const TDF_Label sub = shapes->AddSubShape(label, leaf);
          if (sub.IsNull())
            return fail("part \"" + part.name + "\": body \"" +
                        part.bodies[i].name + "\" could not be labelled");
          name(sub, part.bodies[i].name);
          paint(sub, part.bodies[i].color);
        }
        paintFaces(label, faces[i], part.bodies[i]);
      }
    }
    name(label, part.name);
    partLabels.push_back(label);
    writePmi(label, part, faces);
  }

  // Assemblies on demand, children before parents; a model built from a tree
  // has no cycle, and `building` refuses one that does rather than recursing
  // forever.
  std::vector<TDF_Label> asmLabels(model.assemblies.size());
  std::vector<char> built(model.assemblies.size(), 0);
  std::string why;
  std::function<bool(size_t)> build = [&](size_t ai) -> bool {
    if (built[ai] == 2)
      return true;
    if (built[ai] == 1) {
      why = "assembly \"" + model.assemblies[ai].name + "\" contains itself";
      return false;
    }
    built[ai] = 1;
    const StepAssembly& a = model.assemblies[ai];
    for (const StepComponent& c : a.components) {
      if (c.isAssembly ? c.index >= model.assemblies.size()
                       : c.index >= model.parts.size()) {
        why = "assembly \"" + a.name + "\" refers past the end of the model";
        return false;
      }
      if (c.isAssembly && !build(c.index))
        return false;
    }
    TDF_Label label = shapes->NewShape();
    name(label, a.name);
    for (const StepComponent& c : a.components) {
      const std::optional<gp_Trsf> t = RigidTrsf(c.local);
      if (!t) {
        why =
            "\"" + c.name + "\" in \"" + a.name + "\" is not a rigid placement";
        return false;
      }
      const TDF_Label comp = shapes->AddComponent(
          label, c.isAssembly ? asmLabels[c.index] : partLabels[c.index],
          TopLoc_Location(*t));
      name(comp, c.name);
    }
    asmLabels[ai] = label;
    built[ai] = 2;
    return true;
  };
  if (model.rootIsAssembly && !build(model.root))
    return fail(why);
  shapes->UpdateAssemblies();

  STEPCAFControl_Writer writer;
  NoShapeProcessing(writer);
  // The GD&T above, which the writer writes semantically under AP242
  // (write.step.schema 5, the caller's choice) and as AP214's older
  // entities otherwise; a model with none writes none.
  writer.SetDimTolMode(Standard_True);
  // A body's name is its sub-shape's: written on the solid.
  Interface_Static::SetIVal("write.stepcaf.subshapes.name", 1);
  try {
    if (!writer.Transfer(doc, STEPControl_AsIs))
      return fail("the STEP translator refused the model");
    // Our own files name us, so a round trip says why `auto` left it alone
    // (interchange::DecideUpAxis reads this back).
    APIHeaderSection_MakeHeader header(writer.ChangeWriter().Model());
    header.SetOriginatingSystem(
        new TCollection_HAsciiString("Lob\xc3\xb6le " LOBOLE_VERSION));
    if (writer.Write(filename.c_str()) != IFSelect_RetDone)
      return fail("could not write " + filename);
  } catch (const Standard_Failure& e) {
    return fail(std::string("the STEP translator failed: ") +
                e.GetMessageString());
  }
  if (facesSplit != nullptr)
    *facesSplit = split;
  return true;
}

// Helper functions
gp_Pnt CADKernel::ToOCCPoint(const glm::dvec3& point) const {
  return gp_Pnt(point.x, point.y, point.z);
}

gp_Vec CADKernel::ToOCCVector(const glm::dvec3& vector) const {
  return gp_Vec(vector.x, vector.y, vector.z);
}

gp_Dir CADKernel::ToOCCDirection(const glm::dvec3& direction) const {
  return gp_Dir(direction.x, direction.y, direction.z);
}

glm::dvec3 CADKernel::FromOCCPoint(const gp_Pnt& point) const {
  return glm::dvec3(point.X(), point.Y(), point.Z());
}

glm::dvec3 CADKernel::FromOCCVector(const gp_Vec& vector) const {
  return glm::dvec3(vector.X(), vector.Y(), vector.Z());
}

#endif