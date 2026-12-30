#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <numbers>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "../InFacets.h"
#include "../Solids.h"
#include "StepTestText.h"
#include "horizon/fileio/StepFormat.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Mat4.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/modeling/MateGeometry.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/ExactValidator.h"
#include "horizon/topology/GeometryValidator.h"
#include "horizon/topology/Queries.h"
#include "horizon/topology/Solid.h"
#include "horizon/topology/TopologyID.h"

using namespace hz::model;
using hz::math::Vec3;

// ---------------------------------------------------------------------------
// separate — each body of a multi-body solid on its own (Phase 104b)
// ---------------------------------------------------------------------------

TEST(PatternTest, SeparateUndoesCollect) {
    auto small = hz::test::makeBox(1, 1, 1);
    auto large = Pattern::transformed(*hz::test::makeBox(2, 2, 2),
                                      hz::math::Mat4::translation(Vec3(10, 0, 0)));
    auto both = Pattern::collect(*small, *large);
    ASSERT_EQ(both->shellCount(), 2u);

    const auto bodies = Pattern::separate(*both);
    ASSERT_EQ(bodies.size(), 2u);
    for (const auto& body : bodies) {
        EXPECT_EQ(body->shellCount(), 1u);
        EXPECT_TRUE(body->isValid()) << body->validationReport();
        EXPECT_TRUE(hz::topo::GeometryValidator::isGeometricallyValid(*body))
            << hz::topo::GeometryValidator::report(*body);
    }
    EXPECT_NEAR(MassPropertiesCalculator::compute(*bodies[0]).volume, 1.0, 1e-9);
    EXPECT_NEAR(MassPropertiesCalculator::compute(*bodies[1]).volume, 8.0, 1e-9);
    EXPECT_EQ(bodies[0]->faceCount(), 6u);
    EXPECT_EQ(bodies[0]->edgeCount(), 12u) << "only the body's own edges";
    EXPECT_EQ(bodies[0]->vertexCount(), 8u);
    EXPECT_EQ(bodies[1]->faces().front().topoId, large->faces().front().topoId) << "names are kept";
}

// An exact solid faces out as its faces say (Face::reversed), whichever way its corners wind:
// joined by straight lines, a C-shaped clip's enclose a negative volume, as two of the ProE
// vacuum case's bodies' do. Appended, it is copied as it faces, not turned inside out for its
// corners, so a part of it and a cylinder measures both, not the clip less the cylinder.
TEST(PatternTest, AnExactSolidIsAppendedAsItsFacesFaceWhateverItsCornersWind) {
    hz::io::StepReadOptions inMillimetres;
    inMillimetres.unknownLengthUnit = hz::math::LengthUnit::Millimetre;
    auto clip =
        hz::io::StepFormat::fromString(hz::step_text::cClip(), nullptr, nullptr, inMillimetres);
    ASSERT_EQ(clip.size(), 1u) << hz::io::StepFormat::lastError();
    auto cylinder = hz::io::StepFormat::fromString(hz::step_text::externalStyleCylinder(), nullptr,
                                                   nullptr, inMillimetres);
    ASSERT_EQ(cylinder.size(), 1u) << hz::io::StepFormat::lastError();
    const double pi = std::numbers::pi;
    ASSERT_NEAR(MassPropertiesCalculator::compute(*clip[0]).volume, 2.5 * pi, 2.5 * pi * 1e-9);

    hz::topo::Solid both;
    Pattern::append(both, *cylinder[0], hz::math::Mat4::translation(Vec3(10, 0, 0)));
    Pattern::append(both, *clip[0], hz::math::Mat4::identity());
    ASSERT_EQ(both.faceCount(), 9u);
    for (std::size_t i = 0; i < clip[0]->faces().size(); ++i) {
        EXPECT_EQ(both.faces()[3 + i].reversed, clip[0]->faces()[i].reversed) << "face " << i;
    }
    EXPECT_NEAR(MassPropertiesCalculator::compute(both).volume, 4.5 * pi, 4.5 * pi * 1e-9);
    EXPECT_TRUE(hz::topo::validateExact(both, hz::topo::exactTolerance(both)).empty());
}

TEST(PatternTest, SeparatingOneBodyGivesItBack) {
    auto box = hz::test::makeCylinder(2.0, 3.0);
    const auto bodies = Pattern::separate(*box);
    ASSERT_EQ(bodies.size(), 1u);
    EXPECT_NEAR(MassPropertiesCalculator::compute(*bodies[0]).volume,
                MassPropertiesCalculator::compute(*box).volume, 1e-9);
    EXPECT_EQ(bodies[0]->faceCount(), box->faceCount());
}

TEST(PatternTest, ACavityStaysWithTheBodyAroundIt) {
    // A box with a closed void inside: the void is a second shell of the same
    // body, facing into it. Separating must not make it a body of its own.
    auto outer = hz::test::makeBox(10, 10, 10);
    auto core = Pattern::transformed(*hz::test::makeBox(4, 4, 4),
                                     hz::math::Mat4::translation(Vec3(3, 3, 3)));
    auto hollow = hz::test::combined(*outer, *core, BooleanType::Subtract);
    ASSERT_NE(hollow, nullptr);
    ASSERT_EQ(hollow->shellCount(), 2u) << "outside and cavity";
    const double volume = MassPropertiesCalculator::compute(*hollow).volume;
    ASSERT_NEAR(volume, 1000.0 - 64.0, 1e-6);

    auto bodies = Pattern::separate(*hollow);
    ASSERT_EQ(bodies.size(), 1u);
    EXPECT_EQ(bodies[0]->shellCount(), 2u);
    EXPECT_NEAR(MassPropertiesCalculator::compute(*bodies[0]).volume, volume, 1e-6);

    // Beside a second, separate body, each keeps what is its own.
    auto apart = Pattern::transformed(*hz::test::makeBox(2, 2, 2),
                                      hz::math::Mat4::translation(Vec3(20, 0, 0)));
    auto both = Pattern::collect(*hollow, *apart);
    bodies = Pattern::separate(*both);
    ASSERT_EQ(bodies.size(), 2u);
    EXPECT_NEAR(MassPropertiesCalculator::compute(*bodies[0]).volume, volume, 1e-6);
    EXPECT_NEAR(MassPropertiesCalculator::compute(*bodies[1]).volume, 8.0, 1e-9);
}

namespace {

std::unique_ptr<hz::topo::Solid> exactly(const hz::topo::Solid& a, const hz::topo::Solid& b,
                                         BooleanType type) {
    auto made = hz::model::exact::combine(a, b, type);
    EXPECT_EQ(made.bodies.size(), 1u) << made.reason;
    return made.bodies.size() == 1 ? std::move(made.bodies.front()) : nullptr;
}

std::unique_ptr<hz::topo::Solid> exactRod(double radius, double from, double to) {
    return hz::model::exact::makeCylinder(hz::geo::Frame::fromAxis({0, 0, from}, {0, 0, 1}), radius,
                                          to - from);
}

/// Each of @p bodies' shells and volume, the first shell's faces' names first.
std::vector<std::pair<std::size_t, double>> shellsAndVolumes(const hz::topo::Solid& solid) {
    std::vector<std::pair<std::size_t, double>> out;
    for (const auto& body : Pattern::separate(solid)) {
        out.emplace_back(body->shellCount(), MassPropertiesCalculator::compute(*body).volume);
    }
    return out;
}

}  // namespace

// Stage 5 Task 16 (stage 3's K M10): which shell is a cavity, and whose, is told by exact volume
// and by where it is. A shaft with a round void at its middle turns in a sleeve shorter than it,
// whose box is round the void too, and is the smaller: the void is the shaft's, as it lies in it,
// not the sleeve's, which it was given to. The void's sphere has two corners and measured nothing
// by them. In whichever order the two are gathered, and with the shaft's void a ball standing free
// in the sleeve's bore instead, which is a body.
TEST(PatternTest, ACavityIsToldByItsVolume) {
    const double pi = std::numbers::pi;
    const auto ball =
        hz::model::exact::makeSphere(hz::geo::Frame::fromAxis({0, 0, 0}, {0, 0, 1}), 1.0);
    const auto shaft = exactly(*exactRod(2.0, -30.0, 30.0), *ball, BooleanType::Subtract);
    const auto sleeve =
        exactly(*exactRod(5.0, -3.0, 3.0), *exactRod(3.0, -4.0, 4.0), BooleanType::Subtract);
    ASSERT_NE(shaft, nullptr);
    ASSERT_NE(sleeve, nullptr);
    ASSERT_EQ(shaft->shellCount(), 2u);
    const double ofShaft = 240.0 * pi - 4.0 / 3.0 * pi;
    const double ofSleeve = 96.0 * pi;
    for (const bool shaftFirst : {true, false}) {
        SCOPED_TRACE(shaftFirst);
        const auto both =
            shaftFirst ? Pattern::collect(*shaft, *sleeve) : Pattern::collect(*sleeve, *shaft);
        std::vector<std::string> notes;
        const auto shells = Pattern::bodyShells(*both, &notes);
        EXPECT_TRUE(notes.empty()) << notes.front();
        ASSERT_EQ(shells.size(), 2u);
        const auto bodies = shellsAndVolumes(*both);
        ASSERT_EQ(bodies.size(), 2u);
        const auto& [shaftShells, shaftVolume] = bodies[shaftFirst ? 0 : 1];
        const auto& [sleeveShells, sleeveVolume] = bodies[shaftFirst ? 1 : 0];
        EXPECT_EQ(shaftShells, 2u);
        EXPECT_NEAR(shaftVolume, ofShaft, 1e-8 * ofShaft);
        EXPECT_EQ(sleeveShells, 1u);
        EXPECT_NEAR(sleeveVolume, ofSleeve, 1e-8 * ofSleeve);
    }
    const auto free = Pattern::collect(*sleeve, *ball);
    EXPECT_EQ(shellsAndVolumes(*free).size(), 2u);

    // The same of solids that have no exact faces: in facets, and as a file has them.
    for (const auto& made :
         {std::pair{hz::test::inFacets(*shaft), hz::test::inFacets(*sleeve)},
          std::pair{hz::test::onCarriersAlone(*shaft), hz::test::onCarriersAlone(*sleeve)}}) {
        ASSERT_NE(made.first, nullptr);
        ASSERT_NE(made.second, nullptr);
        const auto shells = Pattern::bodyShells(*Pattern::collect(*made.second, *made.first));
        ASSERT_EQ(shells.size(), 2u);
        EXPECT_EQ(shells[0].size(), 1u);
        EXPECT_EQ(shells[1].size(), 2u);
    }
}

// A cavity in a body that is itself in another's cavity is the inner body's, as is told by the
// smallest it lies in; and a shell whose exact faces cannot be integrated (a cylinder's half-edge
// with no course on it) is measured by its corners instead, said with why.
TEST(PatternTest, ACavityWithinABodyWithinACavity) {
    const auto block = [](double half) {
        return hz::model::exact::makeBlock({-half, -half, -half}, {half, half, half});
    };
    const auto outer = exactly(*block(10.0), *block(8.0), BooleanType::Subtract);
    const auto inner = exactly(*block(5.0), *block(3.0), BooleanType::Subtract);
    ASSERT_NE(outer, nullptr);
    ASSERT_NE(inner, nullptr);
    const auto both = Pattern::collect(*outer, *inner);
    ASSERT_EQ(both->shellCount(), 4u);
    const auto expectBoth = [](const hz::topo::Solid& solid) {
        const auto bodies = shellsAndVolumes(solid);
        ASSERT_EQ(bodies.size(), 2u);
        EXPECT_EQ(bodies[0].first, 2u);
        EXPECT_EQ(bodies[1].first, 2u);
    };
    expectBoth(*both);
    const auto volumes = shellsAndVolumes(*both);
    EXPECT_NEAR(volumes[0].second, 8000.0 - 4096.0, 1e-8);
    EXPECT_NEAR(volumes[1].second, 1000.0 - 216.0, 1e-8);

    auto withARod = Pattern::collect(
        *both,
        *hz::model::exact::makeCylinder(hz::geo::Frame::fromAxis({30, 0, 0}, {0, 0, 1}), 2.0, 5.0));
    for (auto& face : withARod->faces()) {
        if (face.exactSurface->kind() != hz::geo::SurfaceKind::Cylinder) continue;
        face.outerLoop->halfEdge->pcurve = nullptr;
    }
    std::vector<std::string> notes;
    EXPECT_EQ(Pattern::bodyShells(*withARod, &notes).size(), 3u);
    ASSERT_EQ(notes.size(), 1u);
    EXPECT_EQ(notes[0].rfind("the shell of face cylinder/", 0), 0u) << notes[0];
    EXPECT_NE(notes[0].find("could not be measured on its exact faces ("), std::string::npos)
        << notes[0];
}

// A part moved keeps its curved faces whole: the facets of one cylinder
// still share one cylinder, moved once, and a rim's chords one circle.
// Moved facet by facet, each had a cylinder of its own, and a moved part's
// side was many faces to everything that asks which facets are one.
TEST(PatternTest, AMovedPartsFacetsStillShareTheirSurface) {
    const auto cyl = hz::test::inFacets(*hz::test::makeCylinder(4.0, 10.0), 16);
    ASSERT_NE(cyl, nullptr);
    std::set<const hz::geo::NurbsSurface*> before;
    for (const auto& f : cyl->faces()) {
        if (f.analyticSurface) before.insert(f.analyticSurface.get());
    }
    ASSERT_EQ(before.size(), 1u) << "a cylinder's side facets share one surface";

    const auto moved = Pattern::transformed(*cyl, hz::math::Mat4::translation({7, 0, 3}));
    std::set<const hz::geo::NurbsSurface*> after;
    std::size_t facets = 0;
    for (const auto& f : moved->faces()) {
        if (!f.analyticSurface) continue;
        after.insert(f.analyticSurface.get());
        ++facets;
    }
    EXPECT_EQ(facets, 16u);
    EXPECT_EQ(after.size(), 1u) << "still one, moved";
    EXPECT_NE(*after.begin(), *before.begin()) << "a copy, not the original's";
}

// ---------------------------------------------------------------------------
// Mirrored copies (Phase 162)
// ---------------------------------------------------------------------------

namespace {

double enclosed(const hz::topo::Solid& solid) {
    double v = 0.0;
    for (const auto& shell : solid.shells()) v += hz::topo::signedVolume(shell);
    return v;
}

/// For each face, whether its carrier faces the way its loop does.
std::vector<bool> carriersAgree(const hz::topo::Solid& solid) {
    std::vector<bool> out;
    for (const auto& face : solid.faces()) {
        if (!face.surface) continue;
        const auto& s = *face.surface;
        const Vec3 n = s.normal(0.5 * (s.uMin() + s.uMax()), 0.5 * (s.vMin() + s.vMax()));
        out.push_back(n.dot(hz::topo::loopNormal(&face)) > 0.0);
    }
    return out;
}

}  // namespace

// Through a mirror, a copy is reversed as it is made: it encloses what the
// original does, with the same sign (not inside out), each carrier facing
// as its loop does, and each edge's curve still running from its
// half-edge's origin.
TEST(PatternTest, AMirrorImageFacesOutAsTheOriginalDoes) {
    const auto box = hz::test::withCarriers(*hz::test::makeBox(2.0, 3.0, 4.0));
    ASSERT_NE(box, nullptr);
    const hz::math::Mat4 mirror = hz::math::Mat4::reflection(Vec3(5, 0, 0), Vec3(1, 0, 0));
    auto image = Pattern::transformed(*box, mirror);
    ASSERT_NE(image, nullptr);
    EXPECT_TRUE(image->checkManifold());
    EXPECT_TRUE(image->checkEulerFormula());
    ASSERT_GT(std::abs(enclosed(*box)), 1.0);
    EXPECT_NEAR(enclosed(*image), enclosed(*box), 1e-9) << "the same sign: not inside out";
    EXPECT_EQ(carriersAgree(*image), carriersAgree(*box));
    for (const auto& v : image->vertices()) {
        EXPECT_GE(v.point.x, 8.0 - 1e-9);
        EXPECT_LE(v.point.x, 10.0 + 1e-9);
    }
    for (const auto& edge : image->edges()) {
        if (!edge.curve || edge.halfEdge == nullptr) continue;
        const Vec3 start = edge.curve->evaluate(edge.curve->tMin());
        EXPECT_NEAR((start - edge.halfEdge->origin->point).length(), 0.0, 1e-9);
    }
}

// The cylinder that flat faces stand for is mirrored facing out too: a mate still takes the side
// for a cylinder, and its normal points away from the axis.
TEST(PatternTest, AMirroredCylinderKeepsItsTrueSurfaceFacingOut) {
    const auto cylinder = hz::test::inFacets(*hz::test::makeCylinder(2.0, 5.0));
    ASSERT_NE(cylinder, nullptr);
    // A plane through the axis: the image is where the original is.
    auto image =
        Pattern::transformed(*cylinder, hz::math::Mat4::reflection(Vec3(0, 0, 0), Vec3(1, 1, 0)));
    ASSERT_NE(image, nullptr);
    EXPECT_NEAR(enclosed(*image), enclosed(*cylinder), 1e-9);
    const auto outward = [](const hz::topo::Solid& solid) {
        int out = 0;
        int in = 0;
        for (const auto& face : solid.faces()) {
            if (!face.analyticSurface) continue;
            const auto& s = *face.analyticSurface;
            const double u = 0.5 * (s.uMin() + s.uMax());
            const double v = 0.5 * (s.vMin() + s.vMax());
            const Vec3 at = s.evaluate(u, v);
            const Vec3 radial(at.x, at.y, 0.0);
            if (radial.length() < 1e-9) continue;  // a cap's centre
            (s.normal(u, v).dot(radial) > 0.0 ? out : in) += 1;
        }
        return std::pair<int, int>{out, in};
    };
    EXPECT_EQ(outward(*image), outward(*cylinder));
    int cylinders = 0;
    for (const auto& face : image->faces()) {
        if (!face.analyticSurface) continue;
        const auto frame = MateGeometry::frameForFace(face);
        if (frame && frame->kind == MateFrameKind::Cylindrical) {
            EXPECT_NEAR(frame->radius, 2.0, 1e-6);
            ++cylinders;
        }
    }
    EXPECT_GT(cylinders, 0);
}

// A block and its mirror in its own side join into one solid twice its
// size; a drilled block mirrored keeps its volume and its bore.
TEST(PatternTest, AMirrorImageJoinsItsOriginal) {
    auto box = hz::test::makeBox(2.0, 3.0, 4.0);
    ASSERT_NE(box, nullptr);
    double maxX = -1e9;
    for (const auto& v : box->vertices()) maxX = std::max(maxX, v.point.x);
    auto image =
        Pattern::transformed(*box, hz::math::Mat4::reflection(Vec3(maxX, 0, 0), Vec3(1, 0, 0)));
    ASSERT_NE(image, nullptr);
    auto joined = hz::test::combined(*box, *image, BooleanType::Union);
    ASSERT_NE(joined, nullptr);
    EXPECT_NEAR(MassPropertiesCalculator::compute(*joined).volume, 48.0, 1e-6);
    EXPECT_EQ(joined->shellCount(), 1u);

    auto block = hz::test::makeBox(10.0, 10.0, 10.0);
    auto bore = hz::test::makeCylinder(2.0, 30.0);
    ASSERT_NE(block, nullptr);
    ASSERT_NE(bore, nullptr);
    auto drilled = hz::test::combined(*block, *bore, BooleanType::Subtract);
    ASSERT_NE(drilled, nullptr);
    const double volume = MassPropertiesCalculator::compute(*drilled).volume;
    auto mirrored =
        Pattern::transformed(*drilled, hz::math::Mat4::reflection(Vec3(20, 0, 0), Vec3(1, 0, 0)));
    ASSERT_NE(mirrored, nullptr);
    EXPECT_NEAR(enclosed(*mirrored), enclosed(*drilled), 1e-6);
    EXPECT_NEAR(MassPropertiesCalculator::compute(*mirrored).volume, volume, 1e-6);
    EXPECT_TRUE(hz::topo::GeometryValidator::isGeometricallyValid(*mirrored))
        << hz::topo::GeometryValidator::report(*mirrored);
}

// Solids gathered into one, each facing out: two bodies, neither a cavity, and one mirrored too.
TEST(PatternTest, SolidsWoundEitherWayAreGatheredFacingOut) {
    const auto box = hz::test::makeBox(10, 10, 10);
    const auto cylinder = Pattern::transformed(*hz::test::makeCylinder(2, 10),
                                               hz::math::Mat4::translation(Vec3(30, 0, 0)));
    const double vBox = MassPropertiesCalculator::compute(*box).volume;
    const double vCylinder = MassPropertiesCalculator::compute(*cylinder).volume;

    const auto both = Pattern::collect(*box, *cylinder);
    EXPECT_NEAR(MassPropertiesCalculator::compute(*both).volume, vBox + vCylinder, 1e-9);
    EXPECT_EQ(Pattern::bodyShells(*both).size(), 2u) << "two bodies, neither a cavity";

    hz::topo::Solid gathered;
    Pattern::append(gathered, *cylinder, hz::math::Mat4::identity());
    Pattern::append(gathered, *box, hz::math::Mat4::identity());
    // Mirrored, as an assembly places a mirrored component.
    Pattern::append(
        gathered, *box,
        hz::math::Mat4::translation(Vec3(0, 50, 0)) * hz::math::Mat4::scale(Vec3(-1, 1, 1)));
    EXPECT_NEAR(MassPropertiesCalculator::compute(gathered).volume, 2 * vBox + vCylinder, 1e-9);
    EXPECT_EQ(Pattern::bodyShells(gathered).size(), 3u);

    // In facets, as an import is that could not be read whole, and one of them facing in.
    const auto flat = Pattern::collect(*hz::test::turnedInsideOut(*hz::test::inFacets(*box)),
                                       *hz::test::inFacets(*cylinder));
    for (const auto& shell : flat->shells()) EXPECT_GT(hz::topo::signedVolume(shell), 0.0);
    EXPECT_EQ(Pattern::bodyShells(*flat).size(), 2u);
}
