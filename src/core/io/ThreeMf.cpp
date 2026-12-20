// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "core/io/ThreeMf.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <limits>
#include <stdexcept>

// stb's deflate (render/Screenshot.cpp compiles the other copy, for the
// ImGui test engine's captures), here with its functions static so the two
// copies do not meet at link time.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#define STB_IMAGE_WRITE_STATIC
#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "thirdparty/stb_image_write.h"
#pragma GCC diagnostic pop

namespace threemf {

namespace {

constexpr const char* kCoreNs =
    "http://schemas.microsoft.com/3dmanufacturing/core/2015/02";

void Num(std::string& out, double v) {
  // Shortest float round trip: a mesh is float data (docs/conventions.md#
  // the-model-is-double), and nine digits is a tenth of a micron on a bed.
  char buf[32];
  const float f = static_cast<float>(v);
  const auto r = std::to_chars(buf, buf + sizeof(buf), f);
  out.append(buf, r.ptr);
}

std::string Fixed(double v) {
  char buf[32];
  // (+ 0.0: a -0 is written 0.)
  const auto r = std::to_chars(buf, buf + sizeof(buf), v + 0.0);
  return std::string(buf, r.ptr);
}

// 3MF's 4x3 matrix multiplies a ROW vector, so it is the column-vector
// matrix's transpose: glm's own memory order, the fourth row left out.
std::string Transform(const glm::dmat4& m) {
  std::string s;
  for (int c = 0; c < 4; c++)
    for (int r = 0; r < 3; r++) {
      if (!std::isfinite(m[c][r]))
        throw std::runtime_error("3MF: a transform is not finite");
      s += (s.empty() ? "" : " ") + Fixed(m[c][r]);
    }
  return s;
}

uint32_t Crc32(const std::string& s) {
  static const std::array<uint32_t, 256> table = [] {
    std::array<uint32_t, 256> t{};
    for (uint32_t i = 0; i < 256; i++) {
      uint32_t c = i;
      for (int k = 0; k < 8; k++)
        c = (c & 1u) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
      t[i] = c;
    }
    return t;
  }();
  uint32_t c = 0xFFFFFFFFu;
  for (unsigned char b : s)
    c = table[(c ^ b) & 0xFFu] ^ (c >> 8);
  return c ^ 0xFFFFFFFFu;
}

void Put16(std::string& o, uint32_t v) {
  o += static_cast<char>(v & 0xFF);
  o += static_cast<char>((v >> 8) & 0xFF);
}
void Put32(std::string& o, uint32_t v) {
  Put16(o, v & 0xFFFF);
  Put16(o, v >> 16);
}

// Raw deflate of `s` (stb writes a zlib stream: two bytes of header and an
// Adler-32 trailer around it).
std::string Deflate(const std::string& s) {
  if (s.size() > static_cast<size_t>(std::numeric_limits<int>::max() / 2))
    throw std::runtime_error("3MF: an entry over 1 GB will not zip");
  int len = 0;
  unsigned char* z = stbi_zlib_compress(
      reinterpret_cast<unsigned char*>(const_cast<char*>(s.data())),
      static_cast<int>(s.size()), &len, 5);
  if (z == nullptr || len < 6) {
    STBIW_FREE(z);
    throw std::runtime_error("3MF: deflate failed");
  }
  std::string out(reinterpret_cast<const char*>(z) + 2,
                  static_cast<size_t>(len) - 6);
  STBIW_FREE(z);
  return out;
}

} // namespace

std::string Escape(const std::string& s) {
  std::string o;
  o.reserve(s.size());
  for (char c : s) {
    switch (c) {
    case '&':
      o += "&amp;";
      break;
    case '<':
      o += "&lt;";
      break;
    case '>':
      o += "&gt;";
      break;
    case '"':
      o += "&quot;";
      break;
    case '\'':
      o += "&apos;";
      break;
    default:
      o += c;
    }
  }
  return o;
}

std::string DisplayColor(const glm::vec3& srgb) {
  static const char* const kHex = "0123456789ABCDEF";
  std::string s = "#";
  for (int k = 0; k < 3; k++) {
    const float v = std::clamp(srgb[k], 0.0f, 1.0f);
    const int b = static_cast<int>(std::lround(v * 255.0f));
    s += kHex[b >> 4];
    s += kHex[b & 15];
  }
  return s;
}

std::string ModelXml(const Model& model) {
  const size_t n = model.objects.size();
  const std::string materialsId = std::to_string(n + 1);
  const auto materialOk = [&](int m) {
    return m >= -1 && m < static_cast<int>(model.materials.size());
  };
  std::string x;
  x += "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
  x += std::string("<model unit=\"millimeter\" xml:lang=\"en-US\" xmlns=\"") +
       kCoreNs + "\"";
  for (const auto& [prefix, uri] : model.namespaces)
    x += " xmlns:" + prefix + "=\"" + Escape(uri) + "\"";
  x += ">\n";
  for (const auto& [name, value] : model.metadata)
    x += " <metadata name=\"" + Escape(name) + "\">" + Escape(value) +
         "</metadata>\n";
  x += " <resources>\n";
  if (!model.materials.empty()) {
    x += "  <basematerials id=\"" + materialsId + "\">\n";
    for (const BaseMaterial& m : model.materials)
      x += "   <base name=\"" + Escape(m.name) + "\" displaycolor=\"" +
           DisplayColor(m.srgb) + "\"/>\n";
    x += "  </basematerials>\n";
  }
  for (size_t i = 0; i < n; i++) {
    const Object& o = model.objects[i];
    if (!materialOk(o.material))
      throw std::runtime_error("3MF: object '" + o.name +
                               "' names a material that is not there");
    x += "  <object id=\"" + std::to_string(i + 1) +
         "\" type=\"model\" name=\"" + Escape(o.name) + "\"";
    if (o.material >= 0)
      x += " pid=\"" + materialsId + "\" pindex=\"" +
           std::to_string(o.material) + "\"";
    x += ">\n";
    if (!o.components.empty()) {
      if (!o.triangles.empty())
        throw std::runtime_error("3MF: object '" + o.name +
                                 "' is both a mesh and components");
      x += "   <components>\n";
      for (const Component& c : o.components) {
        if (c.object >= i)
          throw std::runtime_error("3MF: object '" + o.name +
                                   "' holds an object not written before it");
        x += "    <component objectid=\"" + std::to_string(c.object + 1) +
             "\" transform=\"" + Transform(c.transform) + "\"/>\n";
      }
      x += "   </components>\n  </object>\n";
      continue;
    }
    if (!o.triangleMaterials.empty() &&
        o.triangleMaterials.size() != o.triangles.size())
      throw std::runtime_error("3MF: object '" + o.name +
                               "' has a material for some triangles only");
    x += "   <mesh>\n    <vertices>\n";
    for (const glm::dvec3& v : o.vertices) {
      x += "     <vertex x=\"";
      Num(x, v.x);
      x += "\" y=\"";
      Num(x, v.y);
      x += "\" z=\"";
      Num(x, v.z);
      x += "\"/>\n";
    }
    x += "    </vertices>\n    <triangles>\n";
    for (size_t t = 0; t < o.triangles.size(); t++) {
      const auto& tri = o.triangles[t];
      for (uint32_t v : tri)
        if (v >= o.vertices.size())
          throw std::runtime_error("3MF: object '" + o.name +
                                   "' has a triangle past its vertices");
      x += "     <triangle v1=\"" + std::to_string(tri[0]) + "\" v2=\"" +
           std::to_string(tri[1]) + "\" v3=\"" + std::to_string(tri[2]) + "\"";
      if (!o.triangleMaterials.empty() && o.triangleMaterials[t] >= 0) {
        // The core asks an object with property triangles for its own.
        if (o.material < 0 || !materialOk(o.triangleMaterials[t]))
          throw std::runtime_error("3MF: object '" + o.name +
                                   "' has a triangle material it cannot hold");
        x += " pid=\"" + materialsId + "\" p1=\"" +
             std::to_string(o.triangleMaterials[t]) + "\"";
      }
      x += "/>\n";
    }
    x += "    </triangles>\n   </mesh>\n  </object>\n";
  }
  x += " </resources>\n <build>\n";
  for (const Item& it : model.items) {
    if (it.object >= n)
      throw std::runtime_error("3MF: a build item names no object");
    x += "  <item objectid=\"" + std::to_string(it.object + 1) +
         "\" transform=\"" + Transform(it.transform) + "\"";
    if (!it.partNumber.empty())
      x += " partnumber=\"" + Escape(it.partNumber) + "\"";
    if (it.printableAttribute)
      x += " printable=\"1\"";
    x += "/>\n";
  }
  x += " </build>\n</model>\n";
  return x;
}

std::vector<std::pair<std::string, std::string>>
CoreEntries(const Model& model) {
  std::vector<std::pair<std::string, std::string>> e;
  e.emplace_back(
      "[Content_Types].xml",
      "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<Types "
      "xmlns=\"http://schemas.openxmlformats.org/package/2006/"
      "content-types\">\n <Default Extension=\"rels\" "
      "ContentType=\"application/"
      "vnd.openxmlformats-package.relationships+xml\"/>\n <Default "
      "Extension=\"model\" "
      "ContentType=\"application/vnd.ms-package.3dmanufacturing-3dmodel+xml\"/"
      ">\n</Types>\n");
  e.emplace_back(
      "_rels/.rels",
      "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<Relationships "
      "xmlns=\"http://schemas.openxmlformats.org/package/2006/"
      "relationships\">\n <Relationship Target=\"/3D/3dmodel.model\" "
      "Id=\"rel-1\" "
      "Type=\"http://schemas.microsoft.com/3dmanufacturing/2013/01/"
      "3dmodel\"/>\n</Relationships>\n");
  e.emplace_back("3D/3dmodel.model", ModelXml(model));
  return e;
}

std::string
Zip(const std::vector<std::pair<std::string, std::string>>& entries) {
  std::string zip, central;
  uint16_t count = 0;
  if (entries.size() > 0xFFFF)
    throw std::runtime_error("3MF: more entries than a zip without zip64 "
                             "holds");
  // 1980-01-01 00:00, the zip epoch: the same content zips to the same bytes.
  constexpr uint32_t kTime = 0, kDate = (0 << 9) | (1 << 5) | 1;
  for (const auto& [name, data] : entries) {
    const uint32_t crc = Crc32(data);
    const std::string z = Deflate(data);
    const uint32_t offset = static_cast<uint32_t>(zip.size());
    if (zip.size() + z.size() > 0xFFFFFFF0ull || data.size() > 0xFFFFFFF0ull)
      throw std::runtime_error("3MF: over 4 GB, past what a zip without "
                               "zip64 holds");
    Put32(zip, 0x04034b50u);
    Put16(zip, 20);
    Put16(zip, 0);
    Put16(zip, 8);
    Put16(zip, kTime);
    Put16(zip, kDate);
    Put32(zip, crc);
    Put32(zip, static_cast<uint32_t>(z.size()));
    Put32(zip, static_cast<uint32_t>(data.size()));
    Put16(zip, static_cast<uint32_t>(name.size()));
    Put16(zip, 0);
    zip += name;
    zip += z;

    Put32(central, 0x02014b50u);
    Put16(central, 20);
    Put16(central, 20);
    Put16(central, 0);
    Put16(central, 8);
    Put16(central, kTime);
    Put16(central, kDate);
    Put32(central, crc);
    Put32(central, static_cast<uint32_t>(z.size()));
    Put32(central, static_cast<uint32_t>(data.size()));
    Put16(central, static_cast<uint32_t>(name.size()));
    Put16(central, 0);
    Put16(central, 0);
    Put16(central, 0);
    Put16(central, 0);
    Put32(central, 0);
    Put32(central, offset);
    central += name;
    count++;
  }
  const uint32_t cdOffset = static_cast<uint32_t>(zip.size());
  zip += central;
  Put32(zip, 0x06054b50u);
  Put16(zip, 0);
  Put16(zip, 0);
  Put16(zip, count);
  Put16(zip, count);
  Put32(zip, static_cast<uint32_t>(central.size()));
  Put32(zip, cdOffset);
  Put16(zip, 0);
  return zip;
}

std::string Archive(const Model& model) { return Zip(CoreEntries(model)); }

} // namespace threemf
