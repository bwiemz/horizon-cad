#include "horizon/fileio/ThreeMfExport.h"

#include <array>
#include <bit>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "horizon/fileio/AtomicFile.h"
#include "horizon/fileio/ZipArchive.h"
#include "horizon/modeling/SolidTessellator.h"

namespace hz::io {

namespace {

constexpr std::uint32_t kNone = std::numeric_limits<std::uint32_t>::max();

/// A corner's position, by its floats' bits: corners at the same point are
/// one vertex.
struct Corner {
    std::uint32_t x = 0;
    std::uint32_t y = 0;
    std::uint32_t z = 0;
    bool operator==(const Corner&) const = default;
};

struct CornerHash {
    std::size_t operator()(const Corner& c) const {
        std::size_t h = c.x;
        h = h * 0x9E3779B97F4A7C15ULL + c.y;
        h = h * 0x9E3779B97F4A7C15ULL + c.z;
        return h;
    }
};

/// The bits of @p v, with -0 read as 0 (one point).
std::uint32_t bitsOf(float v) {
    return std::bit_cast<std::uint32_t>(v == 0.0f ? 0.0f : v);
}

/// The mesh as 3MF holds it: each point once, and the triangles that are
/// triangles still, by their corners' indices.
struct Welded {
    std::vector<std::array<float, 3>> vertices;
    std::vector<std::array<std::uint32_t, 3>> triangles;
};

Welded weld(const geo::MeshData& mesh) {
    const std::size_t corners = mesh.positions.size() / 3;
    std::unordered_map<Corner, std::uint32_t, CornerHash> seen;
    std::vector<std::uint32_t> to(corners, kNone);  // corner -> point
    std::vector<std::array<float, 3>> points;
    for (std::size_t i = 0; i < corners; ++i) {
        const std::array<float, 3> p{mesh.positions[i * 3], mesh.positions[i * 3 + 1],
                                     mesh.positions[i * 3 + 2]};
        if (!std::isfinite(p[0]) || !std::isfinite(p[1]) || !std::isfinite(p[2])) continue;
        const Corner key{bitsOf(p[0]), bitsOf(p[1]), bitsOf(p[2])};
        const auto [at, added] = seen.try_emplace(key, static_cast<std::uint32_t>(points.size()));
        if (added) points.push_back(p);
        to[i] = at->second;
    }

    Welded out;
    std::vector<std::uint32_t> kept(points.size(), kNone);  // point -> vertex written
    for (std::size_t t = 0; t + 2 < mesh.indices.size(); t += 3) {
        std::array<std::uint32_t, 3> v{};
        bool whole = true;
        for (std::size_t k = 0; k < 3; ++k) {
            const std::uint32_t corner = mesh.indices[t + k];
            v[k] = corner < corners ? to[corner] : kNone;
            whole = whole && v[k] != kNone;
        }
        // A triangle with two corners at one point is a line or a point.
        if (!whole || v[0] == v[1] || v[1] == v[2] || v[0] == v[2]) continue;
        for (std::uint32_t& p : v) {
            if (kept[p] == kNone) {
                kept[p] = static_cast<std::uint32_t>(out.vertices.size());
                out.vertices.push_back(points[p]);
            }
            p = kept[p];
        }
        out.triangles.push_back(v);
    }
    return out;
}

void putNumber(std::string& out, float value) {
    std::array<char, 32> text{};
    const auto [end, error] = std::to_chars(text.data(), text.data() + text.size(), value);
    out.append(text.data(), error == std::errc() ? end : text.data());
}

void putIndex(std::string& out, std::uint32_t value) {
    std::array<char, 16> text{};
    const auto [end, error] = std::to_chars(text.data(), text.data() + text.size(), value);
    out.append(text.data(), error == std::errc() ? end : text.data());
}

/// @p text for an XML attribute or element: escaped, and with the control
/// characters XML 1.0 cannot hold made spaces.
std::string escaped(const std::string& text) {
    std::string out;
    for (const char c : text) {
        switch (c) {
            case '&':
                out += "&amp;";
                break;
            case '<':
                out += "&lt;";
                break;
            case '>':
                out += "&gt;";
                break;
            case '"':
                out += "&quot;";
                break;
            case '\'':
                out += "&apos;";
                break;
            default:
                out += static_cast<unsigned char>(c) < 0x20 && c != '\t' && c != '\n' ? ' ' : c;
        }
    }
    return out;
}

const char* const kContentTypes =
    "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
    "<Types xmlns=\"http://schemas.openxmlformats.org/package/2006/content-types\">\n"
    " <Default Extension=\"rels\" "
    "ContentType=\"application/vnd.openxmlformats-package.relationships+xml\"/>\n"
    " <Default Extension=\"model\" "
    "ContentType=\"application/vnd.ms-package.3dmanufacturing-3dmodel+xml\"/>\n"
    "</Types>\n";

const char* const kRelationships =
    "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
    "<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">\n"
    " <Relationship Target=\"/3D/3dmodel.model\" Id=\"rel0\" "
    "Type=\"http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel\"/>\n"
    "</Relationships>\n";

/// The model part's XML for @p welded.
std::string xmlOf(const Welded& welded, const std::string& title) {
    std::string out;
    out.reserve(128 + welded.vertices.size() * 48 + welded.triangles.size() * 40);
    out += "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    out +=
        "<model unit=\"millimeter\" xml:lang=\"en-US\" "
        "xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">\n";
    out += " <metadata name=\"Application\">Horizon CAD</metadata>\n";
    if (!title.empty()) out += " <metadata name=\"Title\">" + escaped(title) + "</metadata>\n";
    out += " <resources>\n  <object id=\"1\" type=\"model\">\n   <mesh>\n    <vertices>\n";
    for (const auto& v : welded.vertices) {
        out += "     <vertex x=\"";
        putNumber(out, v[0]);
        out += "\" y=\"";
        putNumber(out, v[1]);
        out += "\" z=\"";
        putNumber(out, v[2]);
        out += "\"/>\n";
    }
    out += "    </vertices>\n    <triangles>\n";
    for (const auto& t : welded.triangles) {
        out += "     <triangle v1=\"";
        putIndex(out, t[0]);
        out += "\" v2=\"";
        putIndex(out, t[1]);
        out += "\" v3=\"";
        putIndex(out, t[2]);
        out += "\"/>\n";
    }
    out += "    </triangles>\n   </mesh>\n  </object>\n </resources>\n";
    out += " <build>\n  <item objectid=\"1\"/>\n </build>\n</model>\n";
    return out;
}

}  // namespace

std::string ThreeMfExport::modelXml(const geo::MeshData& mesh, const std::string& title) {
    return xmlOf(weld(mesh), title);
}

std::string ThreeMfExport::toBytes(const geo::MeshData& mesh, const std::string& title,
                                   std::string* error) {
    const Welded welded = weld(mesh);
    if (welded.triangles.empty()) {
        if (error) *error = "the part has no surface to write";
        return {};
    }
    return zipArchive({{"[Content_Types].xml", kContentTypes},
                       {"_rels/.rels", kRelationships},
                       {"3D/3dmodel.model", xmlOf(welded, title)}},
                      error);
}

bool ThreeMfExport::save(const std::string& path, const topo::Solid& solid,
                         const std::string& title, std::string* error) {
    std::string problem;
    const geo::MeshData mesh = model::SolidTessellator::tessellate(solid, kTolerance, &problem);
    if (!problem.empty()) {
        if (error) *error = "a face of the part could not be meshed: " + problem;
        return false;
    }
    return save(path, mesh, title, error);
}

bool ThreeMfExport::save(const std::string& path, const geo::MeshData& mesh,
                         const std::string& title, std::string* error) {
    const std::string bytes = toBytes(mesh, title, error);
    if (bytes.empty()) return false;
    return writeFileAtomically(pathFromUtf8(path), bytes, error);
}

}  // namespace hz::io
