// 3MF export: the ZIP package read back by a reader of the tests' own (zlib's
// inflate, each entry's CRC checked), and its model checked as a slicer
// would: one object in millimetres, every corner shared, every edge met by
// exactly one other triangle running the other way (watertight, consistently
// oriented), enclosing the part's volume.

#include <gtest/gtest.h>
#include <zlib.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "horizon/fileio/ThreeMfExport.h"
#include "horizon/fileio/ZipArchive.h"
#include "horizon/geometry/Frame.h"
#include "horizon/math/CharConv.h"
#include "horizon/math/Constants.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/PrimitiveFactory.h"
#include "horizon/modeling/SolidTessellator.h"

namespace {

struct Entry {
    std::string name;
    std::string data;
    std::uint16_t method = 0;
};

std::uint32_t u16(const std::string& z, std::size_t at) {
    return static_cast<std::uint8_t>(z[at]) | (static_cast<std::uint8_t>(z[at + 1]) << 8);
}

std::uint32_t u32(const std::string& z, std::size_t at) {
    return u16(z, at) | (u16(z, at + 2) << 16);
}

/// The archive's files, as a ZIP reader finds them: through the central
/// directory to each local header, inflated and their CRCs checked.
std::vector<Entry> readZip(const std::string& z) {
    std::vector<Entry> out;
    EXPECT_GE(z.size(), 22u);
    if (z.size() < 22) return out;
    const std::size_t end = z.size() - 22;  // no archive comment
    EXPECT_EQ(u32(z, end), 0x06054b50u) << "the end of the central directory";
    const std::uint32_t count = u16(z, end + 10);
    EXPECT_EQ(u16(z, end + 8), count) << "entries on this disk, and in all";
    std::size_t at = u32(z, end + 16);
    for (std::uint32_t i = 0; i < count; ++i) {
        EXPECT_EQ(u32(z, at), 0x02014b50u) << "central header " << i;
        Entry entry;
        entry.method = static_cast<std::uint16_t>(u16(z, at + 10));
        const std::uint32_t crc = u32(z, at + 16);
        const std::uint32_t packed = u32(z, at + 20);
        const std::uint32_t size = u32(z, at + 24);
        const std::uint32_t nameSize = u16(z, at + 28);
        const std::uint32_t local = u32(z, at + 42);
        entry.name = z.substr(at + 46, nameSize);

        // A streaming reader reads the local header alone: it must say what
        // the central directory says.
        EXPECT_EQ(u32(z, local), 0x04034b50u) << entry.name;
        EXPECT_EQ(u16(z, local + 4), u16(z, at + 6)) << "version needed: " << entry.name;
        EXPECT_EQ(u16(z, local + 6), u16(z, at + 8)) << "flags: " << entry.name;
        EXPECT_EQ(u16(z, local + 8), entry.method) << "method: " << entry.name;
        EXPECT_EQ(u32(z, local + 10), u32(z, at + 12)) << "time and date: " << entry.name;
        EXPECT_EQ(u32(z, local + 14), crc) << "CRC: " << entry.name;
        EXPECT_EQ(u32(z, local + 18), packed) << "deflated size: " << entry.name;
        EXPECT_EQ(u32(z, local + 22), size) << "size: " << entry.name;
        EXPECT_EQ(u16(z, local + 26), nameSize) << "name's length: " << entry.name;
        EXPECT_EQ(z.substr(local + 30, nameSize), entry.name);
        at += 46 + nameSize + u16(z, at + 30) + u16(z, at + 32);
        const std::size_t data = local + 30 + u16(z, local + 26) + u16(z, local + 28);
        entry.data.assign(size, '\0');
        if (entry.method == 8) {
            z_stream stream{};
            EXPECT_EQ(inflateInit2(&stream, -MAX_WBITS), Z_OK);
            std::string in = z.substr(data, packed);
            stream.next_in = reinterpret_cast<Bytef*>(in.data());
            stream.avail_in = static_cast<uInt>(in.size());
            stream.next_out = reinterpret_cast<Bytef*>(entry.data.data());
            stream.avail_out = static_cast<uInt>(entry.data.size());
            EXPECT_EQ(inflate(&stream, Z_FINISH), Z_STREAM_END) << entry.name;
            EXPECT_EQ(stream.total_out, size) << entry.name;
            inflateEnd(&stream);
        } else {
            entry.data = z.substr(data, packed);
        }
        EXPECT_EQ(crc32(0L, reinterpret_cast<const Bytef*>(entry.data.data()),
                        static_cast<uInt>(entry.data.size())),
                  crc)
            << entry.name;
        out.push_back(std::move(entry));
    }
    EXPECT_EQ(at, u32(z, end + 16) + u32(z, end + 12)) << "the directory's size, as said";
    return out;
}

/// A model's vertices and triangles, read back from its XML.
struct Model {
    std::vector<std::array<double, 3>> vertices;
    std::vector<std::array<std::uint32_t, 3>> triangles;
};

double attribute(const std::string& xml, std::size_t from, const char* name) {
    const std::string key = std::string(" ") + name + "=\"";
    const std::size_t at = xml.find(key, from) + key.size();
    const std::size_t end = xml.find('"', at);
    double value = std::numeric_limits<double>::quiet_NaN();
    hz::math::fromChars(xml.data() + at, xml.data() + end, value);
    return value;
}

Model parseOne(const std::string& xml) {
    Model m;
    for (std::size_t at = xml.find("<vertex "); at != std::string::npos;
         at = xml.find("<vertex ", at + 1)) {
        m.vertices.push_back(
            {attribute(xml, at, "x"), attribute(xml, at, "y"), attribute(xml, at, "z")});
    }
    for (std::size_t at = xml.find("<triangle "); at != std::string::npos;
         at = xml.find("<triangle ", at + 1)) {
        m.triangles.push_back({static_cast<std::uint32_t>(attribute(xml, at, "v1")),
                               static_cast<std::uint32_t>(attribute(xml, at, "v2")),
                               static_cast<std::uint32_t>(attribute(xml, at, "v3"))});
    }
    return m;
}

/// Each object of the model, its vertices numbered from 0 as 3MF's are.
std::vector<Model> parseObjects(const std::string& xml) {
    std::vector<Model> objects;
    for (std::size_t at = xml.find("<object "); at != std::string::npos;) {
        const std::size_t end = xml.find("</object>", at);
        objects.push_back(parseOne(xml.substr(at, end - at)));
        at = xml.find("<object ", end);
    }
    return objects;
}

/// The model's one object.
Model parse(const std::string& xml) {
    const std::vector<Model> objects = parseObjects(xml);
    EXPECT_EQ(objects.size(), 1u);
    return objects.empty() ? Model{} : objects.front();
}

/// Each edge of each triangle met once by another running the other way.
void expectWatertight(const Model& m) {
    std::map<std::pair<std::uint32_t, std::uint32_t>, int> edges;
    for (const auto& t : m.triangles) {
        for (int k = 0; k < 3; ++k) {
            ASSERT_LT(t[k], m.vertices.size());
            ++edges[{t[k], t[(k + 1) % 3]}];
        }
    }
    std::size_t open = 0;
    for (const auto& [edge, n] : edges) {
        const auto back = edges.find({edge.second, edge.first});
        if (n != 1 || back == edges.end() || back->second != 1) ++open;
    }
    EXPECT_EQ(open, 0u) << "of " << edges.size() << " edges";
}

/// The volume the triangles enclose, positive when they face out.
double volume(const Model& m) {
    double six = 0.0;
    for (const auto& t : m.triangles) {
        const auto& a = m.vertices[t[0]];
        const auto& b = m.vertices[t[1]];
        const auto& c = m.vertices[t[2]];
        six += a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) +
               a[2] * (b[0] * c[1] - b[1] * c[0]);
    }
    return six / 6.0;
}

/// The model part of the package @p bytes, checked as a package first.
std::string modelOf(const std::string& bytes) {
    const std::vector<Entry> files = readZip(bytes);
    std::map<std::string, std::string> byName;
    for (const Entry& e : files) {
        EXPECT_EQ(e.method, 8) << e.name << " deflated";
        byName[e.name] = e.data;
    }
    EXPECT_EQ(byName.size(), 3u);
    EXPECT_NE(byName["[Content_Types].xml"].find(
                  "application/vnd.ms-package.3dmanufacturing-3dmodel+xml"),
              std::string::npos);
    EXPECT_NE(byName["_rels/.rels"].find("Target=\"/3D/3dmodel.model\""), std::string::npos);
    EXPECT_NE(
        byName["_rels/.rels"].find("http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"),
        std::string::npos);
    return byName["3D/3dmodel.model"];
}

}  // namespace

TEST(ZipArchiveTest, WhatIsWrittenIsReadBack) {
    std::string pattern;
    for (int i = 0; i < 100000; ++i) pattern.push_back(static_cast<char>((i * 7) % 251));
    const std::vector<std::pair<std::string, std::string>> files = {
        {"a.txt", "hello"}, {"dir/b.bin", pattern}, {"empty", ""}};
    std::string error;
    const std::string zip = hz::io::zipArchive(files, &error);
    ASSERT_FALSE(zip.empty()) << error;
    const std::vector<Entry> read = readZip(zip);
    ASSERT_EQ(read.size(), files.size());
    for (std::size_t i = 0; i < files.size(); ++i) {
        EXPECT_EQ(read[i].name, files[i].first);
        EXPECT_EQ(read[i].data, files[i].second) << files[i].first;
    }
    EXPECT_LT(zip.size(), pattern.size()) << "deflated";
    EXPECT_EQ(hz::io::zipArchive(files), zip) << "the same files make the same bytes";
}

TEST(ThreeMfExportTest, ABoxIsOneWatertightObjectInMillimetres) {
    const auto box = hz::model::PrimitiveFactory::makeBox(10.0, 6.0, 4.0);
    ASSERT_NE(box, nullptr);
    const auto mesh = hz::model::SolidTessellator::tessellate(*box, 0.1);
    std::string error;
    const std::string bytes = hz::io::ThreeMfExport::toBytes(mesh, "Bracket & base", &error);
    ASSERT_FALSE(bytes.empty()) << error;
    const std::string xml = modelOf(bytes);
    EXPECT_NE(xml.find("unit=\"millimeter\""), std::string::npos);
    EXPECT_NE(xml.find("xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\""),
              std::string::npos);
    EXPECT_NE(xml.find("<metadata name=\"Title\">Bracket &amp; base</metadata>"),
              std::string::npos);
    EXPECT_NE(xml.find("<item objectid=\"1\"/>"), std::string::npos);

    const Model m = parse(xml);
    EXPECT_EQ(m.vertices.size(), 8u) << "each corner once, shared by its faces";
    EXPECT_EQ(m.triangles.size(), 12u);
    expectWatertight(m);
    EXPECT_NEAR(volume(m), 240.0, 1e-4) << "facing out";
    EXPECT_EQ(hz::io::ThreeMfExport::toBytes(mesh, "Bracket & base"), bytes) << "reproducible";
}

// An exact cylinder is meshed a face at a time; its side's seam and the rims
// its caps share must come out as one row of vertices each, or a slicer sees
// holes.
TEST(ThreeMfExportTest, AnExactCylinderIsWatertightAcrossItsFaces) {
    const auto cylinder =
        hz::model::exact::makeCylinder(hz::geo::Frame::fromAxis({0, 0, 0}, {0, 0, 1}), 5.0, 10.0);
    ASSERT_NE(cylinder, nullptr);
    std::string problem;
    const auto mesh = hz::model::SolidTessellator::tessellate(
        *cylinder, hz::io::ThreeMfExport::kTolerance, &problem);
    ASSERT_TRUE(problem.empty()) << problem;
    const Model m = parse(hz::io::ThreeMfExport::modelXml(mesh));
    ASSERT_GT(m.triangles.size(), 20u);
    expectWatertight(m);
    const double exact = hz::math::kPi * 25.0 * 10.0;
    EXPECT_NEAR(volume(m), exact, exact * 0.01) << "inscribed, within the chord tolerance";
}

// Corners at one point are one vertex; a triangle that is not one (two
// corners at a point, a corner the mesh lacks, a corner not a number) is
// left out, and so is a point no triangle uses.
TEST(ThreeMfExportTest, WhatIsNotATriangleIsLeftOut) {
    hz::geo::MeshData mesh;
    const float nan = std::numeric_limits<float>::quiet_NaN();
    mesh.positions = {0,     0, 0, 1, 0, 0, 0, 1, 0,  // 0-2: a triangle
                      1,     0, 0, 0, 1, 0, 0, 0, 1,  // 3-5: 3 and 4 repeat 1 and 2
                      -0.0f, 0, 0,                    // 6: the origin again, as -0
                      nan,   0, 0,                    // 7: not a number
                      5,     5, 5};                   // 8: used by nothing kept
    mesh.indices = {0, 1, 2,                          // kept
                    3, 5, 4,                          // kept: shares 1 and 2 through 3 and 4
                    6, 5, 2,                          // kept: 6, at -0, is the origin, corner 0
                    6, 1, 3,                          // 3 is 1: a line
                    0, 1, 99,                         // a corner the mesh lacks
                    0, 7, 1,                          // a corner not a number
                    8, 8, 2};                         // two corners the same
    const Model m = parse(hz::io::ThreeMfExport::modelXml(mesh));
    ASSERT_EQ(m.triangles.size(), 3u);
    EXPECT_EQ(m.vertices.size(), 4u) << "the four points the three triangles use";
    EXPECT_EQ(m.triangles[1][0], m.triangles[0][1]) << "corner 3 is corner 1's vertex";
    EXPECT_EQ(m.triangles[2][0], m.triangles[0][0]) << "-0 is 0: corner 6 is corner 0's vertex";
}

TEST(ThreeMfExportTest, APartWithNoSurfaceIsRefused) {
    std::string error;
    EXPECT_TRUE(hz::io::ThreeMfExport::toBytes(hz::geo::MeshData{}, {}, &error).empty());
    EXPECT_NE(error.find("no surface"), std::string::npos) << error;
    const auto path = std::filesystem::temp_directory_path() / "hz_3mf_nothing.3mf";
    error.clear();
    EXPECT_FALSE(hz::io::ThreeMfExport::save(path.string(), hz::geo::MeshData{}, {}, &error));
    EXPECT_FALSE(std::filesystem::exists(path));
}

TEST(ThreeMfExportTest, SaveWritesThePackage) {
    const auto box = hz::model::PrimitiveFactory::makeBox(2.0, 3.0, 4.0);
    ASSERT_NE(box, nullptr);
    const auto path = std::filesystem::temp_directory_path() / "hz_3mf_box.3mf";
    std::string error;
    ASSERT_TRUE(hz::io::ThreeMfExport::save(path.string(), *box, "Box", &error)) << error;
    std::ifstream in(path, std::ios::binary);
    const std::string bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    in.close();
    std::filesystem::remove(path);
    const Model m = parse(modelOf(bytes));
    expectWatertight(m);
    EXPECT_NEAR(volume(m), 24.0, 1e-4);
}

// Two boxes side by side share four corners. Welded as one mesh, each edge of
// the face between them would have four triangles: not a closed surface. As
// two objects, each is welded on its own and stays one.
TEST(ThreeMfExportTest, TwoBodiesThatTouchAreTwoClosedObjects) {
    hz::geo::Frame beside;
    beside.origin = {10.0, 0.0, 0.0};
    const auto a = hz::model::exact::makeBox(hz::geo::Frame{}, 10.0, 6.0, 4.0);
    const auto b = hz::model::exact::makeBox(beside, 10.0, 6.0, 4.0);
    ASSERT_NE(a, nullptr);
    ASSERT_NE(b, nullptr);
    const std::vector<hz::geo::MeshData> meshes = {
        hz::model::SolidTessellator::tessellate(*a, 0.1),
        hz::model::SolidTessellator::tessellate(*b, 0.1)};
    std::string error;
    const std::string bytes = hz::io::ThreeMfExport::toBytes(meshes, "Pair", &error);
    ASSERT_FALSE(bytes.empty()) << error;
    const std::string xml = modelOf(bytes);
    const std::vector<Model> objects = parseObjects(xml);
    ASSERT_EQ(objects.size(), 2u);
    for (const Model& m : objects) {
        EXPECT_EQ(m.vertices.size(), 8u);
        expectWatertight(m);
        EXPECT_NEAR(volume(m), 240.0, 1e-4);
    }
    EXPECT_NE(xml.find("<item objectid=\"1\"/>"), std::string::npos);
    EXPECT_NE(xml.find("<item objectid=\"2\"/>"), std::string::npos);

    // Merged first, as one mesh, they would not be.
    hz::geo::MeshData merged = meshes[0];
    const auto offset = static_cast<std::uint32_t>(merged.positions.size() / 3);
    merged.positions.insert(merged.positions.end(), meshes[1].positions.begin(),
                            meshes[1].positions.end());
    for (const std::uint32_t i : meshes[1].indices) merged.indices.push_back(i + offset);
    const Model one = parse(hz::io::ThreeMfExport::modelXml(merged));
    EXPECT_EQ(one.vertices.size(), 12u) << "the shared corners welded across the two";
}

// Where a surface comes to a point (a sphere's poles, a cone's apex) or
// closes on itself (a torus), its rows of corners must meet as one.
TEST(ThreeMfExportTest, PolesApexesAndATorusAreWatertight) {
    const hz::geo::Frame frame = hz::geo::Frame::fromAxis({0, 0, 0}, {0, 0, 1});
    struct Shape {
        const char* name;
        std::unique_ptr<hz::topo::Solid> solid;
        double volume;
    };
    std::vector<Shape> shapes;
    shapes.push_back(
        {"sphere", hz::model::exact::makeSphere(frame, 10.0), 4.0 / 3.0 * hz::math::kPi * 1000.0});
    shapes.push_back({"cone", hz::model::exact::makeCone(frame, 10.0, 0.0, 15.0),
                      hz::math::kPi * 100.0 * 15.0 / 3.0});
    shapes.push_back({"torus", hz::model::exact::makeTorus(frame, 20.0, 5.0),
                      2.0 * hz::math::kPi * hz::math::kPi * 20.0 * 25.0});
    for (const Shape& shape : shapes) {
        SCOPED_TRACE(shape.name);
        ASSERT_NE(shape.solid, nullptr);
        std::string problem;
        const auto mesh = hz::model::SolidTessellator::tessellate(
            *shape.solid, hz::io::ThreeMfExport::kTolerance, &problem);
        ASSERT_TRUE(problem.empty()) << problem;
        const Model m = parse(hz::io::ThreeMfExport::modelXml(mesh));
        expectWatertight(m);
        EXPECT_NEAR(volume(m), shape.volume, shape.volume * 0.02);
    }
}
