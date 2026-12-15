// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

// The 3MF core writer (docs/interchange/README.md#exporting-3mf) and the
// print job built on it.

#include "core/io/PrintJob3mf.h"
#include "core/io/ThreeMf.h"

#include <catch2/catch_test_macros.hpp>

#include <cstdint>
#include <string>

// The zip's inflate, to read an archive back; static, so it does not meet
// the renderer's copy at link time.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#define STB_IMAGE_STATIC
#define STB_IMAGE_IMPLEMENTATION
#include "thirdparty/stb_image.h"
#pragma GCC diagnostic pop

namespace {

// FNV-1a: a fixed digest of an archive's bytes.
uint64_t Fnv1a(const std::string& s) {
  uint64_t h = 1469598103934665603ull;
  for (unsigned char c : s) {
    h ^= c;
    h *= 1099511628211ull;
  }
  return h;
}

printjob::Job FixtureJob() {
  printjob::Job job;
  job.bedMm = {256.0, 256.0};
  for (int k = 0; k < 3; k++) {
    printjob::Plate plate;
    plate.name = "plate <" + std::to_string(k + 1) + ">";
    for (int i = 0; i < 2; i++) {
      printjob::Object o;
      o.name = "piece & \"" + std::to_string(k) + "'" + std::to_string(i);
      const double s = 1.0 / 3.0 + k + 0.1 * i;
      o.vertices = {{0, 0, 0}, {10 * s, 0, 0}, {0, 10.25, 0}, {-0.5, 0, s}};
      o.triangles = {{0, 2, 1}, {0, 1, 3}, {1, 2, 3}, {0, 3, 2}};
      o.settings = {{"wall_loops", std::to_string(2 + i)},
                    {"sparse_infill_density", "15%"}};
      plate.objects.push_back(o);
    }
    job.plates.push_back(plate);
  }
  job.record = {{"name", "fixture <job>"}, {"plates", 3}};
  return job;
}

} // namespace

// The digests were taken from the print job's own writer before the 3MF core
// moved out of it (ThreeMf.cpp): the move changed no byte.
TEST_CASE("The print job's archive is the bytes it was before the split",
          "[print][threemf]") {
  printjob::Job job = FixtureJob();
  const std::string model = printjob::Archive(job);
  job.projectConfig =
      nlohmann::json{{"printer_settings_id", "Bambu Lab P1S 0.4 nozzle"},
                     {"layer_height", 0.2}};
  const std::string project = printjob::Archive(job);
  CHECK(model.size() == 2238u);
  CHECK(Fnv1a(model) == 0x16725f1725bb90a6ull);
  CHECK(project.size() == 2498u);
  CHECK(Fnv1a(project) == 0x5e9334d093968dbcull);
}

namespace {

uint32_t Read32(const std::string& s, size_t at) {
  uint32_t v = 0;
  for (int k = 3; k >= 0; k--)
    v = (v << 8) | static_cast<unsigned char>(s[at + k]);
  return v;
}
uint32_t Read16(const std::string& s, size_t at) {
  return static_cast<unsigned char>(s[at]) |
         (static_cast<unsigned char>(s[at + 1]) << 8);
}

uint32_t Crc(const std::string& s) {
  uint32_t c = 0xFFFFFFFFu;
  for (unsigned char b : s) {
    c ^= b;
    for (int k = 0; k < 8; k++)
      c = (c & 1u) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
  }
  return c ^ 0xFFFFFFFFu;
}

// A tetrahedron, wound outward.
threemf::Object Tet(const std::string& name, double s) {
  threemf::Object o;
  o.name = name;
  o.vertices = {{0, 0, 0}, {s, 0, 0}, {0, s, 0}, {0, 0, s}};
  o.triangles = {{0, 2, 1}, {0, 1, 3}, {1, 2, 3}, {0, 3, 2}};
  return o;
}

threemf::Model TwoTetsPlaced() {
  threemf::Model m;
  m.metadata = {{"Title", "two <tets>"}, {"Application", "test"}};
  m.materials = {{"Steel", {1.0f, 0.0f, 0.0f}}, {"Steel (face 2)", {0, 0, 1}}};
  threemf::Object a = Tet("a", 10.0);
  a.material = 0;
  a.triangleMaterials = {-1, -1, 1, -1};
  threemf::Object b = Tet("b & c", 5.0);
  b.material = 0;
  threemf::Object part;
  part.name = "part";
  glm::dmat4 shifted(1.0);
  shifted[3] = glm::dvec4(5.0, 0.0, 0.0, 1.0);
  part.components = {{0, glm::dmat4(1.0)}, {1, shifted}};
  m.objects = {a, b, part};
  // A quarter turn about Z, then moved: (1,0,0) goes to (0,1,0).
  glm::dmat4 placed(0.0);
  placed[0] = {0, 1, 0, 0};
  placed[1] = {-1, 0, 0, 0};
  placed[2] = {0, 0, 1, 0};
  placed[3] = {10, 20, 30, 1};
  m.items = {{2, placed, "bracket <1>", false},
             {2, glm::dmat4(1.0), {}, false}};
  return m;
}

} // namespace

TEST_CASE("A 3MF model is the core specification's structure", "[threemf]") {
  const std::string x = threemf::ModelXml(TwoTetsPlaced());
  const auto has = [&](const std::string& s) {
    INFO(s);
    CHECK(x.find(s) != std::string::npos);
  };
  has("<model unit=\"millimeter\" xml:lang=\"en-US\" "
      "xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">");
  has(" <metadata name=\"Title\">two &lt;tets&gt;</metadata>");
  // Resources before use: the materials, then the meshes, then the object
  // of their components.
  has("  <basematerials id=\"4\">\n   <base name=\"Steel\" "
      "displaycolor=\"#FF0000\"/>\n   <base name=\"Steel (face 2)\" "
      "displaycolor=\"#0000FF\"/>\n  </basematerials>");
  CHECK(x.find("<basematerials") < x.find("<object id=\"1\""));
  has("<object id=\"1\" type=\"model\" name=\"a\" pid=\"4\" pindex=\"0\">");
  has("<object id=\"2\" type=\"model\" name=\"b &amp; c\" pid=\"4\" "
      "pindex=\"0\">");
  // One face's own material on its triangle only.
  has("<triangle v1=\"1\" v2=\"2\" v3=\"3\" pid=\"4\" p1=\"1\"/>");
  has("<triangle v1=\"0\" v2=\"2\" v3=\"1\"/>");
  has("<object id=\"3\" type=\"model\" name=\"part\">\n   <components>\n"
      "    <component objectid=\"1\" transform=\"1 0 0 0 1 0 0 0 1 0 0 0\"/>\n"
      "    <component objectid=\"2\" transform=\"1 0 0 0 1 0 0 0 1 5 0 0\"/>");
  // The build: a row-vector matrix, the turn's rows then the move; -0 is 0.
  has("<item objectid=\"3\" transform=\"0 1 0 -1 0 0 0 0 1 10 20 30\" "
      "partnumber=\"bracket &lt;1&gt;\"/>");
  has("<item objectid=\"3\" transform=\"1 0 0 0 1 0 0 0 1 0 0 0\"/>");
  CHECK(x.find("-0 ") == std::string::npos);
}

TEST_CASE("The 3MF writer refuses a model it cannot write as stated",
          "[threemf]") {
  threemf::Model m = TwoTetsPlaced();
  // A component naming an object written after it.
  threemf::Model forward = m;
  forward.objects[0].components = {{2, glm::dmat4(1.0)}};
  forward.objects[0].triangles.clear();
  CHECK_THROWS(threemf::ModelXml(forward));
  // A triangle's own material on an object that has none.
  threemf::Model bare = m;
  bare.objects[0].material = -1;
  CHECK_THROWS(threemf::ModelXml(bare));
  // A material past the list, a triangle past the vertices, an item past
  // the objects.
  threemf::Model past = m;
  past.objects[1].material = 7;
  CHECK_THROWS(threemf::ModelXml(past));
  threemf::Model torn = m;
  torn.objects[1].triangles.push_back({0, 1, 9});
  CHECK_THROWS(threemf::ModelXml(torn));
  threemf::Model lost = m;
  lost.items.push_back({3, glm::dmat4(1.0), {}, false});
  CHECK_THROWS(threemf::ModelXml(lost));
  CHECK_NOTHROW(threemf::ModelXml(m));
}

TEST_CASE("A 3MF archive reads back entry by entry", "[threemf]") {
  const threemf::Model m = TwoTetsPlaced();
  const auto entries = threemf::CoreEntries(m);
  REQUIRE(entries.size() == 3);
  CHECK(entries[0].first == "[Content_Types].xml");
  CHECK(entries[1].first == "_rels/.rels");
  CHECK(entries[1].second.find("Target=\"/3D/3dmodel.model\"") !=
        std::string::npos);
  CHECK(entries[2].first == "3D/3dmodel.model");
  const std::string zip = threemf::Archive(m);
  CHECK(zip == threemf::Archive(m)); // the same model, the same bytes

  // The central directory: every entry, its CRC, and the local entry it
  // points at, inflated back to what was written.
  const size_t end = zip.size() - 22;
  REQUIRE(Read32(zip, end) == 0x06054b50u);
  const uint32_t count = Read16(zip, end + 10);
  REQUIRE(count == entries.size());
  size_t at = Read32(zip, end + 16);
  for (uint32_t i = 0; i < count; i++) {
    REQUIRE(Read32(zip, at) == 0x02014b50u);
    CHECK(Read16(zip, at + 10) == 8); // deflated
    const uint32_t crc = Read32(zip, at + 16);
    const uint32_t comp = Read32(zip, at + 20);
    const uint32_t size = Read32(zip, at + 24);
    const uint32_t nameLen = Read16(zip, at + 28);
    const uint32_t local = Read32(zip, at + 42);
    const std::string name = zip.substr(at + 46, nameLen);
    CHECK(name == entries[i].first);
    REQUIRE(Read32(zip, local) == 0x04034b50u);
    CHECK(Read32(zip, local + 14) == crc);
    const size_t data = local + 30 + Read16(zip, local + 26);
    std::string out(size + 1, '\0');
    const int got = stbi_zlib_decode_noheader_buffer(
        out.data(), static_cast<int>(out.size()), zip.data() + data,
        static_cast<int>(comp));
    REQUIRE(got == static_cast<int>(size));
    out.resize(size);
    CHECK(out == entries[i].second);
    CHECK(Crc(out) == crc);
    at += 46 + nameLen;
  }
}

TEST_CASE("A display colour is sRGB hex", "[threemf]") {
  CHECK(threemf::DisplayColor({1.0f, 0.5f, 0.0f}) == "#FF8000");
  CHECK(threemf::DisplayColor({-1.0f, 2.0f, 0.2f}) == "#00FF33");
}
