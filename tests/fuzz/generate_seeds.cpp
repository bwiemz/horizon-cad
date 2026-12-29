// Writes the fuzz seed corpus: small but real documents produced by the real
// writers, so fuzzing starts from inputs that reach deep into each reader.
//
// Usage: hz_fuzz_seedgen <tests/fuzz/corpus>
// The output is committed; rerun after a format change and commit the diff.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <memory>
#include <string>
#include <vector>

#include "horizon/document/AssemblyDocument.h"
#include "horizon/document/Document.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/document/Sketch.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftEllipse.h"
#include "horizon/drafting/DraftLeader.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/DraftPolyline.h"
#include "horizon/drafting/DraftRectangle.h"
#include "horizon/drafting/DraftSpline.h"
#include "horizon/drafting/DraftText.h"
#include "horizon/drafting/Layer.h"
#include "horizon/fileio/BinaryFormat.h"
#include "horizon/fileio/DxfFormat.h"
#include "horizon/fileio/NativeFormat.h"
#include "horizon/fileio/StepFormat.h"
#include "horizon/modeling/PrimitiveFactory.h"
#include "horizon/pdm/RevisionArchive.h"
#include "horizon/pdm/VaultManifest.h"
#include "horizon/topology/Solid.h"

namespace fs = std::filesystem;
using hz::math::Vec2;
using hz::math::Vec3;

namespace {

bool write(const fs::path& path, const std::string& text) {
    std::ofstream out(path, std::ios::binary);
    out << text;
    if (!out) {
        std::fprintf(stderr, "cannot write %s\n", path.string().c_str());
        return false;
    }
    std::printf("wrote %s (%zu bytes)\n", path.string().c_str(), text.size());
    return true;
}

std::shared_ptr<hz::doc::Sketch> rectangleSketch(double w, double h) {
    auto sketch = std::make_shared<hz::doc::Sketch>();
    sketch->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(0, 0), Vec2(w, 0)));
    sketch->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(w, 0), Vec2(w, h)));
    sketch->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(w, h), Vec2(0, h)));
    sketch->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(0, h), Vec2(0, 0)));
    return sketch;
}

std::string drawing() {
    hz::doc::Document doc;
    hz::draft::LayerProperties dims;
    dims.name = "Dimensions";
    dims.color = 0xFF00FF00;
    doc.layerManager().addLayer(dims);

    auto& d = doc.draftDocument();
    d.addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(0, 0), Vec2(10, 5)));
    d.addEntity(std::make_shared<hz::draft::DraftCircle>(Vec2(3, 3), 2.0));
    d.addEntity(std::make_shared<hz::draft::DraftArc>(Vec2(0, 0), 4.0, 0.0, 1.5));
    d.addEntity(std::make_shared<hz::draft::DraftRectangle>(Vec2(-5, -5), Vec2(-1, -2)));
    d.addEntity(std::make_shared<hz::draft::DraftPolyline>(
        std::vector<Vec2>{{0, 0}, {1, 2}, {3, 1}, {4, 4}}, true));
    d.addEntity(std::make_shared<hz::draft::DraftSpline>(
        std::vector<Vec2>{{0, 0}, {1, 3}, {4, 3}, {5, 0}}, false));
    d.addEntity(std::make_shared<hz::draft::DraftEllipse>(Vec2(8, 8), 3.0, 1.5, 0.4));
    d.addEntity(std::make_shared<hz::draft::DraftText>(Vec2(1, 9), "R 2.5 \xC2\xB0", 2.5));
    d.addEntity(std::make_shared<hz::draft::DraftLeader>(std::vector<Vec2>{{6, 6}, {8, 9}, {11, 9}},
                                                         "note"));
    return hz::io::NativeFormat::documentToJson(doc, false);
}

std::string part() {
    hz::doc::Document doc;
    doc.setType(hz::doc::DocumentType::Part);
    auto sketch = rectangleSketch(10.0, 5.0);
    sketch->setName("Profile");
    doc.addSketch(sketch);
    auto& tree = doc.featureTree();
    tree.addFeature(std::make_unique<hz::doc::ExtrudeFeature>(sketch, Vec3(0, 0, 1), 4.0));
    auto cylinder = hz::doc::PrimitiveFeature::makeCylinder(2.0, 6.0);
    cylinder->setParameter("chordTolerance", 0.05);
    tree.addFeature(std::move(cylinder));
    tree.addFeature(hz::doc::PrimitiveFeature::makeBox(3.0, 3.0, 3.0));
    tree.addFeature(std::make_unique<hz::doc::BooleanFeature>(hz::model::BooleanType::Union));
    doc.rebuildModel();
    return hz::io::NativeFormat::documentToJson(doc, false);
}

std::string filletedPart() {
    hz::doc::Document doc;
    doc.setType(hz::doc::DocumentType::Part);
    doc.featureTree().addFeature(hz::doc::PrimitiveFeature::makeBox(10.0, 10.0, 10.0));
    doc.rebuildModel();
    if (doc.solid() && !doc.solid()->edges().empty()) {
        const auto edge = doc.solid()->edges().front().topoId;
        doc.featureTree().addFeature(
            std::make_unique<hz::doc::FilletFeature>(std::vector<hz::topo::TopologyID>{edge}, 1.5));
        doc.rebuildModel();
    }
    return hz::io::NativeFormat::documentToJson(doc, false);
}

std::string assembly() {
    hz::doc::AssemblyDocument asmDoc;
    hz::doc::ComponentInstance a;
    a.name = "base";
    a.partPath = "base.hzpart";
    hz::doc::ComponentInstance b;
    b.name = "pin";
    b.partPath = "pin.hzpart";
    b.transform = hz::math::Mat4::translation(Vec3(5, 0, 0));
    asmDoc.addComponent(a);
    asmDoc.addComponent(b);
    return hz::io::NativeFormat::assemblyToJson(asmDoc, "");
}

/// The bytes fuzz_intersect.cpp reads two surfaces from.
class Surfaces {
public:
    enum Kind { kPlane, kCylinder, kCone, kSphere, kTorus, kNurbs };

    /// @p general: not by the closed forms. The tolerance is 1e-7 times 10 to the @p coarser.
    explicit Surfaces(bool general, int coarser = 0) { byte(2 * coarser + (general ? 1 : 0)); }

    /// A typed surface about @p axis over the whole of a turn and @p high of the way along, from
    /// @p low. @p r2 is a cone's half-angle or a torus's minor radius, as a part.
    Surfaces& typed(Kind kind, const Vec3& origin, const Vec3& axis, double r1, double r2,
                    double low, double high) {
        byte(kind);
        point(origin);
        for (const double x : {axis.x, axis.y, axis.z, 1.0, 0.25, 0.0}) {
            byte(static_cast<int>(std::lround(127.0 * x)));
        }
        part(r1 / 4.0);
        part(r2);
        coordinate(kind == kPlane ? -2.0 * r1 : 0.0);
        part(1.0);
        coordinate(low);
        part(high);
        return *this;
    }

    /// A bicubic patch of 5 x 5 control points a unit apart, @p height(i, j) high.
    template <typename Height>
    Surfaces& bicubic(const Height& height) {
        byte(kNurbs);
        for (const int b : {2, 2, 1, 1, 0, 127, 127}) byte(b);
        for (int i = 0; i < 5; ++i) {
            for (int j = 0; j < 5; ++j) {
                point({static_cast<double>(i) - 2.0, static_cast<double>(j) - 2.0, height(i, j)});
            }
        }
        for (const double x : {0.0, 1.0, 0.0, 1.0}) part(x);
        return *this;
    }

    const std::string& bytes() const { return bytes_; }

private:
    void byte(int b) { bytes_.push_back(static_cast<char>(static_cast<unsigned char>(b & 0xff))); }
    void word(long w) {
        byte(static_cast<int>(w & 0xff));
        byte(static_cast<int>((w >> 8) & 0xff));
    }
    void coordinate(double x) { word(std::lround(4096.0 * x)); }
    void part(double x) { word(std::max(0L, std::lround(65536.0 * x) - 1)); }
    void point(const Vec3& p) {
        coordinate(p.x);
        coordinate(p.y);
        coordinate(p.z);
    }

    std::string bytes_;
};

bool surfaces(const fs::path& dir) {
    const Vec3 o(0, 0, 0);
    const Vec3 x(1, 0, 0);
    const Vec3 z(0, 0, 1);
    const auto bump = [](int i, int j) { return i == 2 && j == 2 ? 1.5 : 0.1 * (i - j); };
    const auto dish = [](int i, int j) { return 0.6 - 0.15 * ((i - 2) * (i - 2) + (j - 2)); };
    const auto flat = [](int, int) { return 0.0; };
    using S = Surfaces;
    bool ok = true;
    const auto seed = [&](const char* name, const S& s) { ok &= write(dir / name, s.bytes()); };
    seed("plane-cylinder", S(false)
                               .typed(S::kPlane, o, Vec3(0.3, 0.2, 0.9), 2.0, 0.5, -4.0, 1.0)
                               .typed(S::kCylinder, o, z, 1.0, 0.5, -4.0, 1.0));
    seed("plane-torus", S(false)
                            .typed(S::kPlane, Vec3(0.5, 0, 0), x, 2.0, 0.5, -4.0, 1.0)
                            .typed(S::kTorus, o, z, 2.0, 0.25, 0.0, 1.0));
    seed("pipes", S(true)
                      .typed(S::kCylinder, o, z, 1.5, 0.5, -4.0, 1.0)
                      .typed(S::kCylinder, Vec3(0, 0.25, 0), x, 1.0, 0.5, -4.0, 1.0));
    seed("steinmetz", S(true)
                          .typed(S::kCylinder, o, z, 1.0, 0.5, -4.0, 1.0)
                          .typed(S::kCylinder, o, x, 1.0, 0.5, -4.0, 1.0));
    seed("cone-torus", S(true)
                           .typed(S::kCone, Vec3(0.5, 0, 0), z, 1.0, 0.25, -4.0, 1.0)
                           .typed(S::kTorus, o, x, 2.0, 0.25, 0.0, 1.0));
    seed("sphere-in-cylinder", S(true)
                                   .typed(S::kSphere, o, x, 1.0, 0.5, -8.0, 1.0)
                                   .typed(S::kCylinder, o, z, 1.0, 0.5, -4.0, 1.0));
    seed("touching-cylinder", S(true, 1)
                                  .typed(S::kPlane, Vec3(1, 0, 0), x, 2.0, 0.5, -4.0, 1.0)
                                  .typed(S::kCylinder, o, z, 1.0, 0.5, -4.0, 1.0));
    seed("same-cylinder", S(true)
                              .typed(S::kCylinder, o, z, 1.0, 0.5, -4.0, 1.0)
                              .typed(S::kCylinder, o, z, 1.0, 0.5, -2.0, 1.0));
    seed("bump-dish", S(false).bicubic(bump).bicubic(dish));
    seed("bump-cylinder", S(false).bicubic(bump).typed(S::kCylinder, o, x, 0.5, 0.5, -4.0, 1.0));
    seed("flat-plane", S(false, 2).bicubic(flat).typed(S::kPlane, o, z, 0.5, 0.5, -1.0, 0.25));
    return ok;
}

/// The bytes fuzz_boolean.cpp and fuzz_exact_blend.cpp read their solids from.
class Solids {
public:
    enum Kind { kBox, kCylinder, kCone, kSphere, kTorus, kSector, kPrism, kTurned };
    enum Type { kUnion, kSubtract, kIntersect };

    explicit Solids(int count) { byte(count - 2); }  // see blends() for 4 and 5

    /// A solid at whole halves of a unit, along the axes in the order @p axes says (0: as they
    /// are).
    Solids& onGrid(Kind kind, int x, int y, int z, int axes = 0) {
        for (const int b : {static_cast<int>(kind), 0, x, y, z, axes}) byte(b);
        return *this;
    }
    /// One put on the solid before it: at its middle, its side, half way there, or its top.
    Solids& onLast(Kind kind, int at, int axes = 0) {
        for (const int b : {static_cast<int>(kind), 2, at, axes}) byte(b);
        return *this;
    }
    /// One turned any way, 128ths of 4 units from the origin.
    Solids& anywhere(Kind kind, int x, int y, int z, int turn) {
        for (const int b : {static_cast<int>(kind), 3, x, y, z, turn, 60, 90, 80, -turn, 20}) {
            byte(b);
        }
        return *this;
    }
    /// Sizes, in halves of a unit.
    Solids& sized(std::initializer_list<int> halves) {
        for (const int h : halves) byte(h - 1);
        return *this;
    }
    Solids& bytesOf(std::initializer_list<int> bytes) {
        for (const int b : bytes) byte(b);
        return *this;
    }

    const std::string& bytes() const { return bytes_; }

private:
    void byte(int b) { bytes_.push_back(static_cast<char>(static_cast<unsigned char>(b & 0xff))); }

    std::string bytes_;
};

bool solids(const fs::path& dir) {
    using S = Solids;
    bool ok = true;
    const auto seed = [&](const char* name, const S& s) { ok &= write(dir / name, s.bytes()); };
    seed("plate-pin", S(2).onGrid(S::kBox, 0, 0, 0)
                          .sized({8, 6, 2})
                          .onGrid(S::kCylinder, 4, 3, 0)
                          .sized({2, 1, 4})
                          .bytesOf({S::kSubtract}));
    seed("flush-boxes", S(3).onGrid(S::kBox, 0, 0, 0)
                            .sized({8, 6, 2})
                            .onGrid(S::kBox, 4, 0, 2)
                            .sized({4, 6, 3})
                            .bytesOf({S::kUnion})
                            .onGrid(S::kBox, 2, 2, 1)
                            .sized({4, 2, 1})
                            .bytesOf({S::kSubtract}));
    seed("crossing-pipes", S(2).onGrid(S::kCylinder, 4, 4, 0)
                               .sized({3, 1, 8})
                               .onGrid(S::kCylinder, 4, 0, 4, 2)
                               .sized({3, 1, 8})
                               .bytesOf({S::kUnion}));
    seed("ball-on-a-cone", S(3).onGrid(S::kCone, 2, 2, 0)
                               .sized({4})
                               .bytesOf({1})
                               .sized({2, 6})
                               .onLast(S::kSphere, 3)
                               .sized({3, 1, 1})
                               .bytesOf({S::kUnion})
                               .onLast(S::kCylinder, 0)
                               .sized({1, 1, 8})
                               .bytesOf({S::kSubtract}));
    seed("ring-cut-by-a-box", S(2).onGrid(S::kTorus, 4, 4, 4)
                                  .sized({6, 2})
                                  .anywhere(S::kBox, 20, -30, 10, 40)
                                  .sized({8, 8, 8})
                                  .bytesOf({S::kIntersect}));
    // Through where its hole is a point.
    seed("horn-cut-at-its-cusp", S(2).onGrid(S::kTorus, 4, 4, 4)
                                     .sized({4, 4})
                                     .onGrid(S::kBox, 4, 0, 0)
                                     .sized({6, 8, 8})
                                     .bytesOf({S::kSubtract}));
    seed("shaft-with-a-groove", S(2).onGrid(S::kTurned, 2, 2, 0)
                                    .bytesOf({0})
                                    .sized({6, 8, 3, 4, 1})
                                    .onLast(S::kTorus, 0)
                                    .sized({6, 1})
                                    .bytesOf({S::kSubtract}));
    seed("star-and-a-sector", S(2).onGrid(S::kPrism, 0, 0, 0)
                                  .bytesOf({5})
                                  .sized({4, 6, 5, 3, 4, 6})
                                  .anywhere(S::kSector, 40, 10, 20, 25)
                                  .sized({6})
                                  .bytesOf({7, S::kUnion}));
    // A block moved some tolerances off the one that it stands on.
    seed("nearly-flush", S(2).onGrid(S::kBox, 0, 0, 0)
                             .sized({8, 6, 2})
                             .bytesOf({S::kCylinder, 4, 4, 3, 2, 0, 3, 90, 20, 60})
                             .sized({3, 1, 4})
                             .bytesOf({S::kUnion}));
    return ok;
}

/// Solids of fuzz_exact_blend.cpp, each with its blends: how many, and for each what it is, how
/// many edges it is of, its size (or two), and the edges.
bool blends(const fs::path& dir) {
    using S = Solids;
    enum How { kChamfer = 0, kFillet = 1, kUneven = 3 };  // chamfers 0 + 3, fillets that change 4
    bool ok = true;
    const auto seed = [&](const char* name, const S& s) { ok &= write(dir / name, s.bytes()); };
    // One solid is counted as none more.
    const auto box = [] { return S(2).onGrid(S::kBox, 0, 0, 0).sized({8, 6, 4}); };
    seed("box-corner", box().bytesOf({0, kFillet, 3, 2, 0, 1, 2, 3}));
    seed("box-uneven-chamfer", box().bytesOf({0, kChamfer + kUneven, 0, 1, 3, 5}));
    seed("box-changing", box().bytesOf({0, kFillet + kUneven, 0, 1, 3, 5}));
    seed("fillet-on-a-fillet",
         box().bytesOf({2, kFillet, 0, 3, 4, kFillet, 0, 1, 2, kChamfer, 0, 0, 1}));
    seed("rod-rims", S(2).onGrid(S::kCylinder, 0, 0, 0)
                         .sized({4, 1, 8})
                         .bytesOf({1, kFillet, 0, 1, 0, kChamfer, 0, 1, 1}));
    seed("crossing-rods", S(3).onGrid(S::kCylinder, 4, 4, 0)
                              .sized({4, 1, 8})
                              .onGrid(S::kCylinder, 4, 0, 4, 2)
                              .sized({2, 1, 8})
                              .bytesOf({S::kUnion, 0, kFillet, 0, 0, 1}));
    seed("groove-in-a-block",
         S(3).onGrid(S::kBox, 0, 0, 0)
             .sized({8, 6, 2})
             .onGrid(S::kBox, 2, 2, 1)
             .sized({4, 2, 4})
             .bytesOf({S::kSubtract, 1, kFillet, 1, 0, 3, 7, kFillet, 0, 0, 2}));
    seed("cone-cut-aslant", S(3).onGrid(S::kCone, 2, 2, 0)
                                .sized({6})
                                .bytesOf({1})
                                .sized({3, 6})
                                .anywhere(S::kBox, 20, -30, 10, 40)
                                .sized({8, 8, 8})
                                .bytesOf({S::kIntersect, 0, kFillet, 0, 200, 0, 1}));
    // A loft or a sweep is counted as four or five: which it is, two bytes, and how wild or whether
    // along splines, another.
    seed("loft", S(4).bytesOf({0, 18, 0, 0, kFillet, 0, 140, 0, 3}));
    seed("wild-loft", S(4).bytesOf({0, 34, 220, 0, kChamfer, 0, 140, 0, 1}));
    seed("sweep-of-lines-and-arcs", S(5).bytesOf({0, 0, 0, 0, kFillet, 1, 150, 0, 1, 6}));
    seed("sweep-along-splines",
         S(5).bytesOf({0, 8, 220, 1, kFillet, 0, 140, 0, 2, kChamfer, 0, 0, 5}));
    return ok;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        std::fprintf(stderr, "usage: %s <corpus directory>\n", argv[0]);
        return 2;
    }
    const fs::path root(argv[1]);
    for (const char* dir : {"native", "dxf", "step", "expression", "binary", "plugin", "pdm",
                            "intersect", "boolean", "exact_blend"})
        fs::create_directories(root / dir);

    bool ok = true;
    ok &= write(root / "native" / "drawing.hcad", drawing());
    ok &= write(root / "native" / "part.hzpart", part());
    ok &= write(root / "native" / "fillet.hzpart", filletedPart());
    ok &= write(root / "native" / "assembly.hzasm", assembly());

    // DXF: the same drawing through the DXF writer.
    {
        hz::doc::Document doc;
        std::string error;
        if (!hz::io::NativeFormat::documentFromJson(drawing(), doc, &error) ||
            !hz::io::DxfFormat::save((root / "dxf" / "drawing.dxf").string(), doc, &error)) {
            std::fprintf(stderr, "dxf seed: %s\n", error.c_str());
            ok = false;
        } else {
            std::printf("wrote %s\n", (root / "dxf" / "drawing.dxf").string().c_str());
        }
    }

    using hz::model::PrimitiveFactory;
    const auto box = PrimitiveFactory::makeBox(10.0, 20.0, 30.0);
    const auto cylinder = PrimitiveFactory::makeCylinder(5.0, 10.0, 8);
    ok &= write(root / "step" / "box.step", hz::io::StepFormat::toString({box.get()}));
    ok &= write(root / "step" / "cylinder.step", hz::io::StepFormat::toString({cylinder.get()}));

    const std::vector<std::pair<std::string, std::string>> expressions = {
        {"arith", "2*(x+3)^2 - y/4"},
        {"functions", "sqrt(abs(sin(a)*cos(b))) + atan2(width, 10)"},
        {"nested", "((((1+2)*3)-4)/5)"},
        {"unary", "--x - -(-y)"},
        {"pi", "pi*d^2/4"},
    };
    for (const auto& [name, text] : expressions) {
        ok &= write(root / "expression" / (name + ".txt"), text);
    }

    // Binary: the part, built so it carries its tessellation cache, and the
    // assembly, through the binary writer.
    {
        hz::doc::Document doc;
        hz::doc::AssemblyDocument assemblyDoc;
        std::string error;
        bool read = hz::io::NativeFormat::documentFromJson(part(), doc, &error);
        read = read && hz::io::NativeFormat::assemblyFromJson(assembly(), assemblyDoc, "", &error);
        if (read) doc.rebuildModel();
        const std::string partPath = (root / "binary" / "part.hzpart").string();
        const std::string assemblyPath = (root / "binary" / "assembly.hzasm").string();
        if (!read || !hz::io::BinaryFormat::save(partPath, doc) ||
            !hz::io::BinaryFormat::saveAssembly(assemblyPath, assemblyDoc)) {
            std::fprintf(stderr, "binary seed: %s\n", error.c_str());
            ok = false;
        } else {
            std::printf("wrote %s\n", (root / "binary").string().c_str());
        }
    }

    // Plugin manifests: every field, and the least a valid one has.
    ok &= write(root / "plugin" / "full.json", R"({
    "name": "hole-wizard",
    "version": "1.2.3",
    "entry": "main.py",
    "description": "Parametric hole patterns",
    "author": "Jane Doe",
    "minAppVersion": "0.1.0",
    "permissions": ["document", "ui", "filesystem", "network", "simulation"]
})");
    ok &= write(root / "plugin" / "minimal.json",
                R"({"name": "tiny", "version": "0.0.1", "entry": "main.py"})");

    // PDM: a two-revision archive's manifest, and a check-out lock, as the
    // real writers make them.
    {
        const fs::path scratch = fs::temp_directory_path() / "hz_fuzz_seedgen_pdm";
        fs::remove_all(scratch);
        hz::pdm::RevisionArchive archive((scratch / "archive").string());
        hz::pdm::VaultManifest vault((scratch / "locks").string());
        const bool made = archive.commit("first", "alice", "Initial") >= 0 &&
                          archive.commit("second", "bob", "Holes") >= 0 &&
                          vault.checkOut("part", "alice");
        std::error_code copied;
        if (made) {
            fs::copy_file(scratch / "archive" / "manifest.json", root / "pdm" / "manifest.json",
                          fs::copy_options::overwrite_existing, copied);
        }
        if (made && !copied) {
            fs::copy_file(scratch / "locks" / "part.lock", root / "pdm" / "part.lock",
                          fs::copy_options::overwrite_existing, copied);
        }
        fs::remove_all(scratch);
        if (!made || copied) {
            std::fprintf(stderr, "pdm seed: %s\n", made ? copied.message().c_str() : "commit");
            ok = false;
        } else {
            std::printf("wrote %s\n", (root / "pdm").string().c_str());
        }
    }
    // Pairs of surfaces that cross, touch, share a singular point and coincide.
    ok &= surfaces(root / "intersect");
    // Solids that cross, touch, stand flush and nearly so.
    ok &= solids(root / "boolean");
    // Blends of solids and of what is left of them.
    ok &= blends(root / "exact_blend");

    return ok ? 0 : 1;
}
