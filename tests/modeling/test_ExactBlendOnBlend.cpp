// Blends on parts that have some already, and cut into them (stage 6, E8 and V8): a chain of steps
// as a part is built in, each of which has a formula.

#include <gtest/gtest.h>

#include <cmath>
#include <initializer_list>
#include <string>
#include <utility>
#include <vector>

#include "ExactBlendCases.h"
#include "ExactBlendResults.h"
#include "ExactBlendWalls.h"
#include "ExactBooleanResults.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Constants.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactBlend.h"

namespace {

using namespace hz::blend_cases;
using namespace hz::blend_cases::detail;
using hz::boolean_cases::measure;

/// What a blend takes of a section, and its first moment about x = 0.
Sliver takenOf(const std::vector<Vec2>& corners, std::size_t k, Blend blend, double size) {
    const Outline whole = plain(corners);
    const Outline less = outlined(corners, k, blend, size);
    return {whole.area() - less.area(), (whole.turned() - less.turned()) / (2 * kPi)};
}

/// A part, and what the steps it is made in are to take off it.
class Steps {
public:
    explicit Steps(SolidPtr part) : m_part(std::move(part)), m_volume(measure(*m_part).volume) {}

    void round(std::initializer_list<Vec3> on, double radius, double taken) {
        std::vector<hz::model::exact::BlendEdge> edges;
        for (const Vec3& at : on) edges.push_back({edgeAt(*m_part, at).topoId, radius});
        take(expectOne(hz::model::exact::fillet(*m_part, edges, name())), taken);
    }
    void bevel(const Vec3& on, double size, double taken) {
        take(expectOne(hz::model::exact::chamfer(*m_part, {edgeAt(*m_part, on).topoId}, size, size,
                                                 name())),
             taken);
    }
    void cut(const SolidPtr& tool, double taken) {
        take(one(m_part, tool, BooleanType::Subtract), taken);
    }

private:
    std::string name() const { return "step" + std::to_string(m_count); }

    void take(SolidPtr made, double taken) {
        SCOPED_TRACE(name());
        ++m_count;
        m_part = std::move(made);
        ASSERT_NE(m_part, nullptr);
        const double volume = measure(*m_part).volume;
        EXPECT_NEAR(m_volume - volume, taken, 1e-9 * volume);
        m_volume = volume;
    }

    SolidPtr m_part;
    double m_volume = 0.0;
    int m_count = 1;
};

/// A box with its upright edges rounded, its top rim over those, a hole with a bevelled rim whose
/// both edges are rounded, a bevelled bottom whose both edges are, the hole's other rim, and a hole
/// across into that with both its rims rounded: thirteen steps, eleven of them blends.
TEST(ExactBlendOnBlend, ThirteenSteps) {
    Steps steps(box());
    const auto next = [&](const auto& step) {
        if (!::testing::Test::HasFailure()) step();
    };
    const double about = 48 + 8 * kPi;  // round the box over its corners, which turn once
    const auto rim = [&](const Sliver& s) { return about * s.area - 2 * kPi * s.moment; };
    const auto hole = [](double radius, const Sliver& s) {
        return 2 * kPi * (radius * s.area + s.moment);
    };
    // On the hole's edges, and not where its seam is.
    const auto around = [](double radius, double z) {
        return Vec3(10 + radius * std::cos(1.0), 10 + radius * std::sin(1.0), z);
    };
    steps.round({{20, 20, 5}, {0, 20, 5}, {20, 0, 5}, {0, 0, 5}}, 4,
                40 * sliverOf(Blend::Fillet, 4).area);
    next([&] { steps.round({{10, 20, 10}}, 1, rim(sliverOf(Blend::Fillet, 1))); });
    next([&] { steps.cut(upright("hole", circle({10, 10}, 3), -1, 12), 90 * kPi); });
    next([&] { steps.bevel(around(3, 10), 0.8, hole(3, sliverOf(Blend::Chamfer, 0.8))); });
    // The bevel's section, out from the axis: up the wall, along it, and off over the top.
    const std::vector<Vec2> bevel = {{8, 0}, {8, 10}, {3.8, 10}, {3, 9.2}, {3, 0}};
    next([&] {
        steps.round({around(3, 9.2)}, 0.4, 2 * kPi * takenOf(bevel, 3, Blend::Fillet, 0.4).moment);
    });
    next([&] {
        steps.round({around(3.8, 10)}, 0.3, 2 * kPi * takenOf(bevel, 2, Blend::Fillet, 0.3).moment);
    });
    next([&] { steps.bevel({10, 20, 0}, 0.7, rim(sliverOf(Blend::Chamfer, 0.7))); });
    // The bottom's, in from the wall.
    const std::vector<Vec2> bottom = {{0, 0.7}, {0.7, 0}, {5, 0}, {5, 5}, {0, 5}};
    next([&] { steps.round({{10, 20, 0.7}}, 0.3, rim(takenOf(bottom, 0, Blend::Fillet, 0.3))); });
    next([&] { steps.round({{10, 19.3, 0}}, 0.2, rim(takenOf(bottom, 1, Blend::Fillet, 0.2))); });
    next([&] { steps.round({around(3, 0)}, 0.5, hole(3, sliverOf(Blend::Fillet, 0.5))); });
    // From the middle of the hole out through the wall at x = 20.
    next([&] {
        steps.cut(rodAlong("across", {10, 10, 5}, Vec3::UnitX, 2, 20),
                  40 * kPi - overDisc(2, [](double, double y) { return std::sqrt(9 - y * y); }));
    });
    next([&] {
        steps.round({{20, 10 + 2 * std::cos(1.0), 5 + 2 * std::sin(1.0)}}, 0.4,
                    hole(2, sliverOf(Blend::Fillet, 0.4)));
    });
    const EdgeRoundRod inner{
        Wall::rod({10, 10, 5}, Vec3::UnitX, 2), Wall::rod({10, 10, 0}, Vec3::UnitZ, 3), {1, 1}, 3};
    next([&] { steps.round({inner.even(10, 0)}, 0.3, inner.rounded(0.3)); });
}

/// A rim of a larger ball than the round corner it goes over is refused, and says what fits; what
/// does is made.
TEST(ExactBlendOnBlend, ARimLargerThanTheCornerItGoesOver) {
    const SolidPtr part = with(box(), Blend::Fillet, {20, 20, 5}, 1);
    const std::string why = expectRefused(rounded(*part, {{{10, 20, 10}, 3}}));
    EXPECT_NEAR(fittingOf(why), 1, 1e-6) << why;
    EXPECT_NE(why.find("carries on"), std::string::npos) << why;
    for (const double radius : {1.0, 0.999, 0.5}) {
        const SolidPtr after = expectOne(rounded(*part, {{{10, 20, 10}, radius}}));
        ASSERT_NE(after, nullptr);
        const Sliver s = sliverOf(Blend::Fillet, radius);
        EXPECT_NEAR(measure(*part).volume - measure(*after).volume,
                    (38 + kPi / 2) * s.area - kPi / 2 * s.moment, 4e-7);
    }
}

/// An edge whose faces meet smoothly is not one to round: one that a blend ends in, and one of two
/// blends that come to be one face at an end of it.
TEST(ExactBlendOnBlend, AnEdgeThatIsSmoothAlready) {
    const SolidPtr part = with(box(), Blend::Fillet, {10, 20, 10}, 2);
    const std::string all = expectRefused(rounded(*part, {{{10, 18, 10}, 0.5}}));
    EXPECT_NE(all.find("its faces already meet smoothly there"), std::string::npos) << all;
    const std::string bevel = expectRefused(bevelled(*part, {{10, 18, 10}}, 0.5, 0.5));
    EXPECT_NE(bevel.find("its faces already meet smoothly there"), std::string::npos) << bevel;

    const SolidPtr two = expectOne(rounded(*box(), {{{10, 20, 10}, 2}, {{20, 10, 10}, 2}}));
    ASSERT_NE(two, nullptr);
    const double out = 18 + std::sqrt(2.0);
    const std::string end = expectRefused(rounded(*two, {{{out, out, 8 + std::sqrt(2.0)}, 0.5}}));
    EXPECT_NE(end.find("its faces meet smoothly at a place of it"), std::string::npos) << end;
}

/// The two edges of a bevelled crossing of rods are each of the bevel, which is fitted, and a rod.
/// Rounded one by one or together they come to the same.
TEST(ExactBlendOnBlend, BothEdgesOfAFittedBevel) {
    const BlendCase crossing = named("RodsAt60Chamfer");
    const SolidPtr part = expectOne(crossing.made(*crossing.part()));
    ASSERT_NE(part, nullptr);
    std::vector<Vec3> on;
    for (const hz::topo::Edge& edge : part->edges()) {
        const auto fitted = [](const hz::topo::HalfEdge& of) {
            return of.face->exactSurface->kind() == hz::geo::SurfaceKind::Nurbs;
        };
        if (fitted(*edge.halfEdge) == fitted(*edge.halfEdge->twin)) continue;
        on.push_back(edge.exactCurve->evaluate(0.4 * edge.curveStart + 0.6 * edge.curveEnd));
    }
    ASSERT_EQ(on.size(), 2u);
    const double before = measure(*part).volume;
    double added = 0;
    SolidPtr last;  // each rounded on what the one before left
    for (const Vec3& at : on) {
        const SolidPtr alone = expectOne(rounded(*part, {{at, 0.3}}));
        ASSERT_NE(alone, nullptr);
        added += measure(*alone).volume - before;
        last = expectOne(rounded(last == nullptr ? *part : *last, {{at, 0.3}}));
        ASSERT_NE(last, nullptr);
    }
    EXPECT_GT(added, 0.01);
    const SolidPtr both = expectOne(rounded(*part, {{on[0], 0.3}, {on[1], 0.3}}));
    ASSERT_NE(both, nullptr);
    EXPECT_NEAR(measure(*both).volume, before + added, 1e-9 * before);
    EXPECT_NEAR(measure(*last).volume, before + added, 1e-9 * before);
    EXPECT_EQ(both->faceCount(), part->faceCount() + 2);
}

}  // namespace
