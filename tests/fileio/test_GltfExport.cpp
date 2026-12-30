#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX  // windows.h's min and max macros would take BoundingBox's
#endif
#include <windows.h>
#else
#include <unistd.h>
#endif

#include "../Solids.h"
#include "horizon/fileio/GltfExport.h"
#include "horizon/geometry/Frame.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/SolidTessellator.h"
#include "horizon/render/MaterialLibrary.h"

using hz::io::GltfExport;
using hz::model::SolidTessellator;
using nlohmann::json;

namespace {

uint32_t readU32(const std::vector<uint8_t>& bytes, size_t at) {
    uint32_t v = 0;
    std::memcpy(&v, bytes.data() + at, 4);
    return v;
}

/// Split a GLB into its parsed JSON root and BIN chunk length.
void parseGlb(const std::vector<uint8_t>& glb, json& outRoot, size_t& outBinLength) {
    ASSERT_GE(glb.size(), 20u);
    EXPECT_EQ(readU32(glb, 0), 0x46546C67u);  // "glTF"
    EXPECT_EQ(readU32(glb, 4), 2u);
    EXPECT_EQ(readU32(glb, 8), glb.size()) << "declared GLB length mismatch";

    const uint32_t jsonLen = readU32(glb, 12);
    EXPECT_EQ(readU32(glb, 16), 0x4E4F534Au);  // "JSON"
    EXPECT_EQ(jsonLen % 4, 0u);
    outRoot = json::parse(glb.begin() + 20, glb.begin() + 20 + jsonLen);

    const size_t binHeader = 20 + jsonLen;
    ASSERT_GE(glb.size(), binHeader + 8);
    outBinLength = readU32(glb, binHeader);
    EXPECT_EQ(readU32(glb, binHeader + 4), 0x004E4942u);  // "BIN\0"
    EXPECT_EQ(binHeader + 8 + outBinLength, glb.size());
}

GltfExport::Item boxItem(const std::string& material = "Polished Steel") {
    auto box = hz::test::makeBox(10.0, 6.0, 4.0);
    GltfExport::Item item;
    item.mesh = SolidTessellator::tessellate(*box);
    item.material = hz::render::MaterialLibrary::find(material);
    item.name = "box";
    return item;
}

}  // namespace

TEST(GltfExportTest, GlbStructureIsValid) {
    const GltfExport::Item item = boxItem();
    const auto glb = GltfExport::toGlb({item});
    ASSERT_FALSE(glb.empty());

    json root;
    size_t binLength = 0;
    parseGlb(glb, root, binLength);

    EXPECT_EQ(root["asset"]["version"], "2.0");
    ASSERT_EQ(root["buffers"].size(), 1u);
    EXPECT_EQ(root["buffers"][0]["byteLength"].get<size_t>(), binLength);
    EXPECT_EQ(root["scene"], 0);
    ASSERT_EQ(root["meshes"].size(), 1u);
    EXPECT_EQ(root["meshes"][0]["name"], "box");

    // Every buffer view is 4-byte aligned and inside the BIN chunk.
    for (const auto& view : root["bufferViews"]) {
        EXPECT_EQ(view["byteOffset"].get<size_t>() % 4, 0u);
        EXPECT_LE(view["byteOffset"].get<size_t>() + view["byteLength"].get<size_t>(), binLength);
    }
}

TEST(GltfExportTest, AccessorsMatchTessellation) {
    const GltfExport::Item item = boxItem();
    const size_t vertexCount = item.mesh.positions.size() / 3;
    const size_t indexCount = item.mesh.indices.size();

    const auto glb = GltfExport::toGlb({item});
    json root;
    size_t binLength = 0;
    parseGlb(glb, root, binLength);

    const auto& prim = root["meshes"][0]["primitives"][0];
    const auto& pos = root["accessors"][prim["attributes"]["POSITION"].get<int>()];
    const auto& idx = root["accessors"][prim["indices"].get<int>()];

    EXPECT_EQ(pos["count"].get<size_t>(), vertexCount);
    EXPECT_EQ(pos["type"], "VEC3");
    EXPECT_EQ(idx["count"].get<size_t>(), indexCount);
    EXPECT_EQ(idx["componentType"], 5125);  // UNSIGNED_INT

    // Position bounds match the 10×6×4 mm box, in metres.
    EXPECT_NEAR(pos["min"][0].get<double>(), 0.0, 1e-8);
    EXPECT_NEAR(pos["max"][0].get<double>(), 0.010, 1e-8);
    EXPECT_NEAR(pos["max"][1].get<double>(), 0.006, 1e-8);
    EXPECT_NEAR(pos["max"][2].get<double>(), 0.004, 1e-8);

    // Normals present with matching count.
    ASSERT_TRUE(prim["attributes"].contains("NORMAL"));
    EXPECT_EQ(root["accessors"][prim["attributes"]["NORMAL"].get<int>()]["count"].get<size_t>(),
              vertexCount);
}

// glTF is in metres, and a model in millimetres: a 10 mm box opened 10 m
// across in every viewer. The positions themselves are in metres, and nothing
// scales them again.
TEST(GltfExportTest, PositionsAreInMetres) {
    const GltfExport::Item item = boxItem();
    const auto glb = GltfExport::toGlb({item});
    json root;
    size_t binLength = 0;
    parseGlb(glb, root, binLength);

    const auto& prim = root["meshes"][0]["primitives"][0];
    const auto& pos = root["accessors"][prim["attributes"]["POSITION"].get<size_t>()];
    const auto& view = root["bufferViews"][pos["bufferView"].get<size_t>()];
    const size_t bin = 20 + readU32(glb, 12) + 8;
    const size_t at = bin + view["byteOffset"].get<size_t>();
    ASSERT_EQ(view["byteLength"].get<size_t>(), item.mesh.positions.size() * sizeof(float));
    for (size_t i = 0; i < item.mesh.positions.size(); ++i) {
        float written = 0.0f;
        std::memcpy(&written, glb.data() + at + i * sizeof(float), sizeof written);
        EXPECT_NEAR(written, item.mesh.positions[i] * 0.001, 1e-8) << "coordinate " << i;
    }

    // Each node only places: the root turns Z up into Y up, and no more.
    for (const auto& node : root["nodes"]) {
        EXPECT_FALSE(node.contains("scale"));
        if (!node.contains("matrix")) continue;
        double columnLength = 0.0;
        for (size_t row = 0; row < 3; ++row) {
            columnLength += std::pow(node["matrix"][row].get<double>(), 2);
        }
        EXPECT_NEAR(columnLength, 1.0, 1e-12);
    }
}

TEST(GltfExportTest, MaterialPassthrough) {
    const auto glb = GltfExport::toGlb({boxItem("Polished Steel")});
    json root;
    size_t binLength = 0;
    parseGlb(glb, root, binLength);

    const auto& pbr = root["materials"][0]["pbrMetallicRoughness"];
    EXPECT_FLOAT_EQ(pbr["metallicFactor"].get<float>(), 1.0f);
    EXPECT_NEAR(pbr["roughnessFactor"].get<double>(), 0.12, 1e-6);
    EXPECT_FALSE(root["materials"][0].contains("alphaMode"));

    // Transparent materials switch to BLEND.
    const auto glassGlb = GltfExport::toGlb({boxItem("Glass")});
    json glassRoot;
    parseGlb(glassGlb, glassRoot, binLength);
    EXPECT_EQ(glassRoot["materials"][0]["alphaMode"], "BLEND");
    EXPECT_LT(glassRoot["materials"][0]["pbrMetallicRoughness"]["baseColorFactor"][3].get<double>(),
              1.0);
}

TEST(GltfExportTest, ZUpToYUpRootNode) {
    const auto glb = GltfExport::toGlb({boxItem()});
    json root;
    size_t binLength = 0;
    parseGlb(glb, root, binLength);

    const int rootNode = root["scenes"][0]["nodes"][0].get<int>();
    const auto& node = root["nodes"][rootNode];
    ASSERT_TRUE(node.contains("matrix"));
    // Column-major -90° about X: Y column = (0,0,-1), Z column = (0,1,0).
    EXPECT_EQ(node["matrix"][6].get<int>(), -1);
    EXPECT_EQ(node["matrix"][9].get<int>(), 1);
    ASSERT_EQ(node["children"].size(), 1u);
}

TEST(GltfExportTest, MultipleItemsShareOneBuffer) {
    auto cyl = hz::test::makeCylinder(3.0, 8.0);
    GltfExport::Item second;
    second.mesh = SolidTessellator::tessellate(*cyl);
    second.material = hz::render::MaterialLibrary::find("Rubber");
    second.name = "cyl";

    const auto glb = GltfExport::toGlb({boxItem(), second});
    json root;
    size_t binLength = 0;
    parseGlb(glb, root, binLength);

    EXPECT_EQ(root["meshes"].size(), 2u);
    EXPECT_EQ(root["materials"].size(), 2u);
    EXPECT_EQ(root["buffers"].size(), 1u);
    EXPECT_EQ(root["nodes"].size(), 3u);  // two mesh nodes + the Z-up root
}

TEST(GltfExportTest, SaveSolidWritesFile) {
    auto box = hz::test::makeBox(2.0, 2.0, 2.0);
    // Unique per process so parallel `ctest -j` runs never clobber each other.
    const auto path = std::filesystem::temp_directory_path() / ("hz_gltf_test_" +
                                                                std::to_string(
#ifdef _WIN32
                                                                    ::GetCurrentProcessId()
#else
                                                                    ::getpid()
#endif
                                                                        ) +
                                                                ".glb");
    ASSERT_TRUE(
        GltfExport::saveSolid(path.string(), *box, hz::render::MaterialLibrary::find("Wood")));
    EXPECT_GT(std::filesystem::file_size(path), 500u);
    std::filesystem::remove(path);
}

// A part goes out as the display draws it (SolidTessellator::displayTolerance): one above about
// 793 across to about 1.5e-4 of its diagonal (a quarter-octave step at or below it), not to 0.1. A
// cylinder of radius 1000 and height 2000, 2000 sqrt 3 across, goes out with the display's
// triangles, fewer than 0.1 would give it.
TEST(GltfExportTest, ALargePartGoesOutAsItIsDrawn) {
    const auto cylinder = hz::model::exact::makeCylinder(
        hz::geo::Frame::fromAxis({0, 0, 0}, {0, 0, 1}), 1000.0, 2000.0);
    ASSERT_NE(cylinder, nullptr);
    const auto path = std::filesystem::temp_directory_path() / ("hz_gltf_large_" +
                                                                std::to_string(
#ifdef _WIN32
                                                                    ::GetCurrentProcessId()
#else
                                                                    ::getpid()
#endif
                                                                        ) +
                                                                ".glb");
    ASSERT_TRUE(
        GltfExport::saveSolid(path.string(), *cylinder, hz::render::MaterialLibrary::find("Wood")));
    std::vector<uint8_t> glb(static_cast<size_t>(std::filesystem::file_size(path)));
    {
        std::ifstream in(path, std::ios::binary);
        in.read(reinterpret_cast<char*>(glb.data()), static_cast<std::streamsize>(glb.size()));
    }
    std::filesystem::remove(path);

    json root;
    size_t binLength = 0;
    parseGlb(glb, root, binLength);
    const auto& prim = root["meshes"][0]["primitives"][0];
    const auto indices = root["accessors"][prim["indices"].get<int>()]["count"].get<size_t>();
    EXPECT_EQ(indices, SolidTessellator::tessellate(*cylinder).indices.size());
    EXPECT_LT(indices, SolidTessellator::tessellate(*cylinder, 0.1).indices.size());
}

// Task 10: a mesh already made (an exact part's kept mesh) goes out as it is, the same file its
// solid meshed as the display draws it would make; one with no triangles is refused, with why.
TEST(GltfExportTest, SaveMeshWritesTheMeshAsItIs) {
    const auto cylinder =
        hz::model::exact::makeCylinder(hz::geo::Frame::fromAxis({0, 0, 0}, {0, 0, 1}), 5.0, 10.0);
    ASSERT_NE(cylinder, nullptr);
    const auto stem =
        std::filesystem::temp_directory_path() / ("hz_gltf_mesh_" + std::to_string(
#ifdef _WIN32
                                                                        ::GetCurrentProcessId()
#else
                                                                        ::getpid()
#endif
                                                                            ));
    const auto read = [](const std::filesystem::path& path) {
        std::vector<uint8_t> bytes(static_cast<size_t>(std::filesystem::file_size(path)));
        std::ifstream in(path, std::ios::binary);
        in.read(reinterpret_cast<char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
        return bytes;
    };
    const auto material = hz::render::MaterialLibrary::find("Wood");
    const auto fromMesh = stem.string() + "_mesh.glb";
    const auto fromSolid = stem.string() + "_solid.glb";
    std::string error;
    ASSERT_TRUE(GltfExport::saveMesh(fromMesh, SolidTessellator::tessellate(*cylinder), material,
                                     "part", &error))
        << error;
    ASSERT_TRUE(GltfExport::saveSolid(fromSolid, *cylinder, material, "part", &error)) << error;
    EXPECT_EQ(read(fromMesh), read(fromSolid));
    std::filesystem::remove(fromMesh);
    std::filesystem::remove(fromSolid);

    EXPECT_FALSE(GltfExport::saveMesh(stem.string() + "_empty.glb", {}, material, "part", &error));
    EXPECT_FALSE(error.empty());
    EXPECT_FALSE(std::filesystem::exists(stem.string() + "_empty.glb"));
}

TEST(GltfExportTest, EmptyInputFails) {
    EXPECT_TRUE(GltfExport::toGlb({}).empty());
    GltfExport::Item empty;
    empty.name = "nothing";
    EXPECT_TRUE(GltfExport::toGlb({empty}).empty());
}

TEST(GltfExportTest, DegenerateMeshesAreSkippedNotEmittedInvalid) {
    // Partial vertex (2 floats): would otherwise emit a count-0 accessor with
    // sentinel FLT_MAX min/max.
    GltfExport::Item partial;
    partial.name = "partial";
    partial.mesh.positions = {0.0f, 1.0f};
    partial.mesh.indices = {0, 0, 0};
    EXPECT_TRUE(GltfExport::toGlb({partial}).empty());

    // Index out of range: 3 vertices but an index of 5.
    GltfExport::Item oob;
    oob.name = "oob";
    oob.mesh.positions = {0, 0, 0, 1, 0, 0, 0, 1, 0};
    oob.mesh.indices = {0, 1, 5};
    EXPECT_TRUE(GltfExport::toGlb({oob}).empty());
}

TEST(GltfExportTest, NonUtf8NameDoesNotThrow) {
    // An item name with invalid UTF-8 must not make json::dump() throw past
    // the export boundary; it should still produce a valid GLB.
    GltfExport::Item item;
    item.name = std::string("bad\xff\xfename");
    item.mesh.positions = {0, 0, 0, 1, 0, 0, 0, 1, 0};
    item.mesh.normals = {0, 0, 1, 0, 0, 1, 0, 0, 1};
    item.mesh.indices = {0, 1, 2};
    std::vector<uint8_t> glb;
    EXPECT_NO_THROW(glb = GltfExport::toGlb({item}));
    EXPECT_FALSE(glb.empty());
}
