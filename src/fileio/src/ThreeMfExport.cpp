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

/// Mixed to the last bit (splitmix64's finish): a library that takes a
/// bucket from the hash's low bits (MSVC's) would otherwise put every corner
/// on a coarse grid, whose floats end in zeros, in a few buckets.
struct CornerHash {
    std::size_t operator()(const Corner& c) const {
        std::uint64_t h = (std::uint64_t{c.x} << 32U) ^ c.y;
        h ^= std::uint64_t{c.z} * 0x9E3779B97F4A7C15ULL;
        h ^= h >> 30U;
        h *= 0xBF58476D1CE4E5B9ULL;
        h ^= h >> 27U;
        h *= 0x94D049BB133111EBULL;
        h ^= h >> 31U;
        return static_cast<std::size_t>(h);
    }
};

/// @p v as written: -0 and what is too small to be a normal float are 0,
/// one point, and nothing a reader's strtod reports as out of range.
float flushed(float v) {
    return std::abs(v) < std::numeric_limits<float>::min() ? 0.0f : v;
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
    seen.reserve(corners);
    std::vector<std::uint32_t> to(corners, kNone);  // corner -> point
    std::vector<std::array<float, 3>> points;
    for (std::size_t i = 0; i < corners; ++i) {
        const std::array<float, 3> p{flushed(mesh.positions[i * 3]),
                                     flushed(mesh.positions[i * 3 + 1]),
                                     flushed(mesh.positions[i * 3 + 2])};
        if (!std::isfinite(p[0]) || !std::isfinite(p[1]) || !std::isfinite(p[2])) continue;
        const Corner key{std::bit_cast<std::uint32_t>(p[0]), std::bit_cast<std::uint32_t>(p[1]),
                         std::bit_cast<std::uint32_t>(p[2])};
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

/// The model part's XML for @p objects, each with a triangle.
std::string xmlOf(const std::vector<Welded>& objects, const std::string& title) {
    std::size_t size = 512;
    for (const Welded& w : objects) size += 128 + w.vertices.size() * 64 + w.triangles.size() * 56;
    std::string out;
    out.reserve(size);
    out += "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    out +=
        "<model unit=\"millimeter\" xml:lang=\"en-US\" "
        "xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">\n";
    out += " <metadata name=\"Application\">Horizon CAD</metadata>\n";
    if (!title.empty()) out += " <metadata name=\"Title\">" + escaped(title) + "</metadata>\n";
    out += " <resources>\n";
    for (std::size_t o = 0; o < objects.size(); ++o) {
        out += "  <object id=\"";
        putIndex(out, static_cast<std::uint32_t>(o + 1));
        out += "\" type=\"model\">\n   <mesh>\n    <vertices>\n";
        for (const auto& v : objects[o].vertices) {
            out += "     <vertex x=\"";
            putNumber(out, v[0]);
            out += "\" y=\"";
            putNumber(out, v[1]);
            out += "\" z=\"";
            putNumber(out, v[2]);
            out += "\"/>\n";
        }
        out += "    </vertices>\n    <triangles>\n";
        for (const auto& t : objects[o].triangles) {
            out += "     <triangle v1=\"";
            putIndex(out, t[0]);
            out += "\" v2=\"";
            putIndex(out, t[1]);
            out += "\" v3=\"";
            putIndex(out, t[2]);
            out += "\"/>\n";
        }
        out += "    </triangles>\n   </mesh>\n  </object>\n";
    }
    out += " </resources>\n <build>\n";
    for (std::size_t o = 0; o < objects.size(); ++o) {
        out += "  <item objectid=\"";
        putIndex(out, static_cast<std::uint32_t>(o + 1));
        out += "\"/>\n";
    }
    out += " </build>\n</model>\n";
    return out;
}

/// The objects of @p meshes with a triangle left, each welded on its own.
std::vector<Welded> weldEach(const std::vector<const geo::MeshData*>& meshes) {
    std::vector<Welded> objects;
    for (const geo::MeshData* mesh : meshes) {
        Welded welded = weld(*mesh);
        if (!welded.triangles.empty()) objects.push_back(std::move(welded));
    }
    return objects;
}

std::string packageOf(const std::vector<Welded>& objects, const std::string& title,
                      std::string* error) {
    if (objects.empty()) {
        if (error) *error = "the part has no surface to write";
        return {};
    }
    std::vector<std::pair<std::string, std::string>> files;
    files.reserve(3);
    files.emplace_back("[Content_Types].xml", kContentTypes);
    files.emplace_back("_rels/.rels", kRelationships);
    files.emplace_back("3D/3dmodel.model", xmlOf(objects, title));
    return zipArchive(files, error);
}

std::vector<const geo::MeshData*> pointersTo(const std::vector<geo::MeshData>& meshes) {
    std::vector<const geo::MeshData*> out;
    out.reserve(meshes.size());
    for (const geo::MeshData& m : meshes) out.push_back(&m);
    return out;
}

}  // namespace

std::string ThreeMfExport::modelXml(const std::vector<geo::MeshData>& objects,
                                    const std::string& title) {
    return xmlOf(weldEach(pointersTo(objects)), title);
}

std::string ThreeMfExport::modelXml(const geo::MeshData& mesh, const std::string& title) {
    return xmlOf(weldEach({&mesh}), title);
}

std::string ThreeMfExport::toBytes(const geo::MeshData& mesh, const std::string& title,
                                   std::string* error) {
    return packageOf(weldEach({&mesh}), title, error);
}

std::string ThreeMfExport::toBytes(const std::vector<geo::MeshData>& objects,
                                   const std::string& title, std::string* error) {
    return packageOf(weldEach(pointersTo(objects)), title, error);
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

bool ThreeMfExport::save(const std::string& path, const std::vector<const topo::Solid*>& solids,
                         const std::string& title, std::string* error) {
    std::vector<geo::MeshData> meshes;
    meshes.reserve(solids.size());
    for (const topo::Solid* solid : solids) {
        if (solid == nullptr) continue;
        std::string problem;
        meshes.push_back(model::SolidTessellator::tessellate(*solid, kTolerance, &problem));
        if (!problem.empty()) {
            if (error) *error = "a face could not be meshed: " + problem;
            return false;
        }
    }
    const std::string bytes = toBytes(meshes, title, error);
    if (bytes.empty()) return false;
    return writeFileAtomically(pathFromUtf8(path), bytes, error);
}

bool ThreeMfExport::save(const std::string& path, const geo::MeshData& mesh,
                         const std::string& title, std::string* error) {
    const std::string bytes = toBytes(mesh, title, error);
    if (bytes.empty()) return false;
    return writeFileAtomically(pathFromUtf8(path), bytes, error);
}

}  // namespace hz::io
