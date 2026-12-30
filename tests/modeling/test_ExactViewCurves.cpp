// The curves a view of a part shows (exactview/Curves.h).

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include "ExactBooleanCases.h"
#include "ExactShapes.h"
#include "ExactSweptParts.h"
#include "exactboolean/Operand.h"
#include "exactboolean/Probe.h"
#include "exactview/Curves.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/DraftSpline.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactExtrude.h"
#include "horizon/modeling/ExactPrimitives.h"

namespace {

using hz::boolean_cases::block;
using hz::boolean_cases::kPi;
using hz::boolean_cases::named;
using hz::boolean_cases::pin;
using hz::boolean_cases::Shape;
using hz::boolean_cases::SolidPtr;
using hz::geo::CircleCurve;
using hz::geo::CurveKind;
using hz::math::ModelTolerance;
using hz::math::Vec2;
using hz::math::Vec3;
using hz::model::BooleanType;
using hz::model::DrawingProjection;
using hz::model::ProjectedEdge;
using hz::model::StandardView;
using hz::model::ViewProjection;
using hz::model::exact::BooleanOutcome;
using hz::model::exact::curvesOf;
using hz::model::exact::Operand;
using hz::model::exact::ViewCurve;
using hz::model::exact::ViewCurves;
using hz::model::exact::ViewPlane;
using hz::model::exact::Where;
using Kind = ProjectedEdge::Kind;

/// A part made ready, and the curves of a view of it.
struct Seen {
    ModelTolerance tolerance;
    Operand part;
    ViewPlane plane;
    ViewCurves view;

    Seen(const SolidPtr& solid, const ViewProjection& from) : plane(from) {
        const Operand rough = hz::model::exact::prepare(*solid, {});
        tolerance = ModelTolerance::forExtent(rough.bounds.diagonal());
        part = hz::model::exact::prepare(*solid, tolerance);
        EXPECT_EQ(part.problem, "");
        view = curvesOf(part, plane, tolerance);
        EXPECT_EQ(view.problem, "");
    }
    Seen(const SolidPtr& solid, StandardView from)
        : Seen(solid, DrawingProjection::standardView(from)) {}

    std::vector<ViewCurve> of(Kind kind) const {
        std::vector<ViewCurve> some;
        for (const ViewCurve& curve : view.curves) {
            if (curve.kind == kind) some.push_back(curve);
        }
        return some;
    }
    std::vector<ViewCurve> of(CurveKind kind) const {
        std::vector<ViewCurve> some;
        for (const ViewCurve& curve : view.curves) {
            if (curve.piece.curve->kind() == kind) some.push_back(curve);
        }
        return some;
    }
    std::string face(const std::optional<std::size_t>& f) const {
        return f ? part.faces[*f].face->topoId.tag() : "";
    }
};

SolidPtr combined(const SolidPtr& a, const SolidPtr& b, BooleanType how) {
    auto made = hz::model::exact::combine(*a, *b, how);
    EXPECT_EQ(made.outcome, BooleanOutcome::Made) << made.reason;
    return hz::model::exact::gather(made.bodies);
}

using Entities = std::vector<std::shared_ptr<hz::draft::DraftEntity>>;

SolidPtr raised(const Entities& profile, double height, const std::string& name) {
    return named(
        hz::model::exact::extrude(profile, hz::draft::SketchPlane(), Vec3(0, 0, 1), height, name));
}

/// The plate of the budgets: 200 by 100 by 10, with 40 holes.
SolidPtr plate() {
    Entities profile;
    const std::array<Vec2, 4> corners = {Vec2(0, 0), Vec2(200, 0), Vec2(200, 100), Vec2(0, 100)};
    for (std::size_t i = 0; i < 4; ++i) {
        profile.push_back(std::make_shared<hz::draft::DraftLine>(corners[i], corners[(i + 1) % 4]));
    }
    for (int i = 0; i < 40; ++i) {
        const Vec2 centre(15.0 + 20.0 * (i % 8) + 3.0 * (i / 8), 12.0 + 19.0 * (i / 8));
        profile.push_back(std::make_shared<hz::draft::DraftCircle>(centre, 4.0));
    }
    return raised(profile, 10.0, "plate");
}

Vec3 middle(const ViewCurve& curve) {
    return curve.piece.curve->evaluate(0.5 * (curve.piece.lo + curve.piece.hi));
}

/// Checks what @p seen says is beside each of its curves: a little to the left and to the right of
/// it, whether the face there looks at the viewer at the curve's own depth.
void checkSides(const Seen& seen, const std::string& what) {
    const double size = seen.part.bounds.diagonal();
    const double top = seen.plane.height(seen.part.bounds.center()) + size;
    for (const ViewCurve& curve : seen.view.curves) {
        const auto& piece = curve.piece;
        // Beside one that is hardly there a face may be narrower than any step.
        if ((piece.curve->evaluate(piece.hi) - piece.curve->evaluate(piece.lo)).length() <
            1e-2 * size) {
            continue;
        }
        const double s = piece.lo + 0.41 * (piece.hi - piece.lo);
        const Vec3 at = piece.curve->evaluate(s);
        const double height = seen.plane.height(piece.placeAt(s));
        Vec3 way = piece.curve->derivatives(s).d1;
        way = way / way.length();
        const Vec3 toLeft(-way.y, way.x, 0.0);
        for (const bool left : {true, false}) {
            const auto& said = left ? curve.left : curve.right;
            // Whether the face is there a step off, no farther up or down than its slope allows.
            const auto isThere = [&](std::size_t f, double step) {
                const auto& face = seen.part.faces[f];
                const Vec3 beside = at + toLeft * (left ? step : -step);
                const hz::geo::LineCurve sight(seen.plane.place(beside, top),
                                               seen.plane.toViewer * -1.0);
                const auto met = hz::geo::intersect::intersect(
                    sight, {0.0, 3.0 * size}, face.face->exactSurface, face.box, seen.tolerance);
                return std::any_of(met.points.begin(), met.points.end(), [&](const auto& p) {
                    if (pointInFace(face, p.uv, seen.tolerance.linear) == Where::Outside) {
                        return false;
                    }
                    const Vec3 n = face.face->exactSurface->normal(p.uv.x, p.uv.y) *
                                   (face.face->reversed ? -1.0 : 1.0);
                    const double lean = n.dot(seen.plane.toViewer);
                    // As at an outline, or, steeper, where one comes to a cusp.
                    const double reach = 3.0 * step / lean + 6.0 * size * std::cbrt(step / size);
                    return lean > 0.0 && std::abs(top - p.t - height) < reach;
                });
            };
            if (said) {
                // Nearer where the face is narrow there.
                EXPECT_TRUE(isThere(*said, 1e-4 * size) || isThere(*said, 1e-5 * size) ||
                            isThere(*said, 1e-6 * size) || isThere(*said, 1e-7 * size))
                    << what << ": " << curve.source.tag() << ", " << (left ? "left" : "right")
                    << " of it no " << seen.face(said) << " at " << at.x << ", " << at.y << ", "
                    << height << ", " << piece.hi - piece.lo << " long";
            }
            if (curve.edge == nullptr) continue;
            const auto* one = curve.edge->halfEdge->face;
            const auto* two = curve.edge->halfEdge->twin->face;
            for (std::size_t f = 0; f < seen.part.faces.size(); ++f) {
                if (seen.part.faces[f].face != one && seen.part.faces[f].face != two) continue;
                if (said == f || curve.left == f || curve.right == f) continue;
                // It is said to look away or to be seen edge on: so it does, at the edge.
                const auto at3 = hz::model::exact::placeOn(seen.part.faces[f].face == one
                                                               ? *curve.edge->halfEdge
                                                               : *curve.edge->halfEdge->twin,
                                                           piece.timeAt(s), seen.tolerance.linear);
                const Vec3 n = seen.part.faces[f].face->exactSurface->normal(at3.uv.x, at3.uv.y) *
                               (seen.part.faces[f].face->reversed ? -1.0 : 1.0);
                EXPECT_LE(n.dot(seen.plane.toViewer), 1e-6)
                    << what << ": " << curve.source.tag() << " beside " << seen.face(f);
            }
        }
    }
}

}  // namespace

TEST(ExactViewCurves, ABoxFromTheFrontIsItsFrontAndItsBack) {
    const SolidPtr box = named(block({0, 0, 0}, {30, 20, 10}));
    const Seen seen(box, StandardView::Front);
    ASSERT_EQ(seen.view.curves.size(), 8u);
    int front = 0;
    for (const ViewCurve& curve : seen.view.curves) {
        EXPECT_EQ(curve.kind, Kind::Edge);
        EXPECT_EQ(curve.piece.curve->kind(), CurveKind::Line);
        EXPECT_NE(curve.source.tag(), "");
        // The faces between its front and its back are seen edge on.
        if (curve.left || curve.right) {
            ++front;
            EXPECT_TRUE(curve.bounds());
            // The front face, beside its middle.
            const Vec3 at = middle(curve);
            const Vec3 way = curve.piece.curve->derivatives(curve.piece.lo).d1;
            const Vec3 inward = Vec3(15, 5, 0) - at;
            EXPECT_EQ(way.cross(inward).z > 0.0, curve.left.has_value());
        }
    }
    EXPECT_EQ(front, 4);
    EXPECT_EQ(std::count(seen.view.edgeOn.begin(), seen.view.edgeOn.end(), 1), 4);
}

TEST(ExactViewCurves, ThePlateIsTwelveLinesAndEightyCircles) {
    const SolidPtr part = plate();
    ASSERT_NE(part, nullptr);
    const Seen corner(part, StandardView::Isometric);
    // Each of 12 lines and 80 rounds, the rounds in two parts: along one the wall of the hole looks
    // at the viewer, and along the other it looks away.
    EXPECT_EQ(corner.of(Kind::Edge).size(), 12u + 160u);
    EXPECT_EQ(corner.of(CurveKind::Ellipse).size(), 160u);
    std::map<std::string, double> rounds;
    for (const ViewCurve& curve : corner.of(CurveKind::Ellipse)) {
        rounds[curve.source.tag()] += curve.piece.hi - curve.piece.lo;
    }
    EXPECT_EQ(rounds.size(), 80u);
    for (const auto& [name, turn] : rounds) EXPECT_NEAR(turn, 2.0 * kPi, 1e-12) << name;
    EXPECT_EQ(corner.of(Kind::Silhouette).size(), 80u);
    EXPECT_EQ(corner.of(Kind::Tangent).size(), 0u);
    // The outlines of holes, two of each.
    std::map<std::string, int> names;
    for (const ViewCurve& curve : corner.of(Kind::Silhouette)) {
        EXPECT_TRUE(curve.covered);
        ++names[curve.source.tag()];
    }
    EXPECT_EQ(names.size(), 80u);
    EXPECT_TRUE(std::all_of(names.begin(), names.end(), [](const auto& name) {
        return name.second == 1 && (name.first.find("/outline:1") != std::string::npos ||
                                    name.first.find("/outline:2") != std::string::npos);
    }));

    const Seen top(part, StandardView::Top);
    const auto circles = top.of(CurveKind::Circle);
    ASSERT_EQ(circles.size(), 80u);
    for (const ViewCurve& circle : circles) {
        EXPECT_NEAR(static_cast<const CircleCurve&>(*circle.piece.curve).radius(), 4.0, 1e-12);
        EXPECT_NEAR(circle.piece.hi - circle.piece.lo, 2.0 * kPi, 1e-12);
    }
    EXPECT_EQ(top.view.curves.size(), 88u);

    // From the front a rim is a line there and a line back, and the walls' two lines each.
    const Seen front(part, StandardView::Front);
    EXPECT_EQ(front.view.curves.size(), 8u + 160u + 80u);
    EXPECT_EQ(front.of(CurveKind::Line).size(), front.view.curves.size());
}

TEST(ExactViewCurves, ACylindersSides) {
    const SolidPtr part = named(pin({50, 30, 5}, 7.0, 20.0));
    const Seen seen(part, StandardView::Front);
    const auto sides = seen.of(Kind::Silhouette);
    ASSERT_EQ(sides.size(), 2u);
    for (const ViewCurve& side : sides) {
        EXPECT_FALSE(side.covered);
        EXPECT_TRUE(side.bounds());
        const bool right = middle(side).x > 50.0;
        EXPECT_NEAR(middle(side).x, right ? 57.0 : 43.0, 1e-12);
        EXPECT_NEAR(middle(side).y, 15.0, 1e-12);
        EXPECT_NEAR(side.piece.hi - side.piece.lo, 20.0, 1e-12);
        // Counted counter-clockwise from the lower left: the right one first.
        EXPECT_NE(side.source.tag().find(right ? "/outline:1" : "/outline:2"), std::string::npos)
            << side.source.tag();
    }
    // Each rim, a half before and a half behind: the wall looks at the viewer beside the one.
    const auto rims = seen.of(Kind::Edge);
    ASSERT_EQ(rims.size(), 4u);
    EXPECT_EQ(std::count_if(rims.begin(), rims.end(), [](const auto& c) { return c.bounds(); }), 2);
    for (const ViewCurve& rim : rims) EXPECT_NEAR(rim.piece.hi - rim.piece.lo, 14.0, 1e-12);
    checkSides(seen, "a cylinder");
}

TEST(ExactViewCurves, ASlotsEndsAreEdgesWhereItsSidesTurnAway) {
    // Two straight sides and two round ends, which go over into one another.
    Entities profile;
    profile.push_back(std::make_shared<hz::draft::DraftLine>(Vec2(0, 0), Vec2(30, 0)));
    profile.push_back(std::make_shared<hz::draft::DraftArc>(Vec2(30, 5), 5.0, -kPi / 2, kPi / 2));
    profile.push_back(std::make_shared<hz::draft::DraftLine>(Vec2(30, 10), Vec2(0, 10)));
    profile.push_back(std::make_shared<hz::draft::DraftArc>(Vec2(0, 5), 5.0, kPi / 2, 1.5 * kPi));
    const SolidPtr part = raised(profile, 8.0, "slot");
    ASSERT_NE(part, nullptr);

    // From the right the straight sides are seen edge on and the round end turns from the viewer
    // just where it meets them: that is one line, the edge.
    const Seen end(part, StandardView::Right);
    const auto lines = end.of(Kind::Silhouette);
    ASSERT_EQ(lines.size(), 2u);
    for (const ViewCurve& line : lines) {
        EXPECT_NE(line.edge, nullptr);
        EXPECT_TRUE(line.bounds());
    }
    EXPECT_EQ(end.of(Kind::Tangent).size(), 2u);  // the far end's, which looks away
    checkSides(end, "a slot from its end");

    // From a corner they are lines where two faces go over into one another.
    const Seen corner(part, StandardView::Isometric);
    EXPECT_EQ(corner.of(Kind::Tangent).size(), 4u);
    EXPECT_EQ(corner.of(Kind::Silhouette).size(), 2u);
    checkSides(corner, "a slot from a corner");
}

TEST(ExactViewCurves, ABallIsACircleWhicheverWayItsSeamRuns) {
    for (const Vec3& axis : {Vec3(0, 0, 1), Vec3(0, 1, 0), Vec3(1, 2, 3)}) {
        const SolidPtr ball = named(hz::model::exact::makeSphere(
            hz::geo::Frame::fromAxis({1, 2, 3}, axis / axis.length()), 6.0));
        for (const StandardView from : {StandardView::Front, StandardView::Isometric}) {
            const Seen seen(ball, from);
            ASSERT_EQ(seen.view.curves.size(), 1u);
            const ViewCurve& round = seen.view.curves[0];
            ASSERT_EQ(round.piece.curve->kind(), CurveKind::Circle);
            EXPECT_NEAR(static_cast<const CircleCurve&>(*round.piece.curve).radius(), 6.0, 1e-12);
            EXPECT_NEAR(round.piece.hi - round.piece.lo, 2.0 * kPi, 1e-12);
            EXPECT_FALSE(round.covered);
            EXPECT_NE(round.source.tag().find("/outline:1"), std::string::npos);
            checkSides(seen, "a ball");
        }
    }
}

TEST(ExactViewCurves, ABallCutOffShowsAnArc) {
    const auto ball =
        named(hz::model::exact::makeSphere(hz::boolean_cases::frameAt({0, 0, 0}), 5.0));
    const SolidPtr rest =
        combined(ball, named(block({-9, -9, 3}, {9, 9, 9})), BooleanType::Subtract);
    const Seen seen(rest, StandardView::Front);
    const auto round = seen.of(Kind::Silhouette);
    double turn = 0.0;
    for (const ViewCurve& arc : round) {
        ASSERT_EQ(arc.piece.curve->kind(), CurveKind::Circle);
        EXPECT_EQ(arc.source, round[0].source);
        turn += arc.piece.hi - arc.piece.lo;
    }
    // All of the circle but what is above 3: twice the angle whose sine is 4/5.
    EXPECT_NEAR(turn, 2.0 * kPi - 2.0 * std::asin(0.8), 1e-9);
    checkSides(seen, "a ball cut off");
}

TEST(ExactViewCurves, ARingFromItsSide) {
    const SolidPtr ring =
        named(hz::model::exact::makeTorus(hz::boolean_cases::frameAt({0, 0, 0}), 10.0, 3.0));
    const Seen side(ring, StandardView::Front);
    // The two rounds of the tube, each half of it bulging and half hollow, and its level lines,
    // each a half before and a half behind.
    double bulging = 0.0;
    double hollow = 0.0;
    for (const ViewCurve& curve : side.view.curves) {
        EXPECT_EQ(curve.kind, Kind::Silhouette);
        if (curve.piece.curve->kind() == CurveKind::Circle) {
            (curve.covered ? hollow : bulging) += curve.piece.hi - curve.piece.lo;
        } else {
            EXPECT_NEAR(std::abs(middle(curve).y), 3.0, 1e-12);
        }
    }
    EXPECT_NEAR(bulging, 2.0 * kPi, 1e-9);
    EXPECT_NEAR(hollow, 2.0 * kPi, 1e-9);
    checkSides(side, "a ring from its side");
    checkSides(Seen(ring, StandardView::Isometric), "a ring from a corner");
    const Seen top(ring, StandardView::Top);
    ASSERT_EQ(top.view.curves.size(), 2u);
    // Both go all the way round: the longer one is the first.
    for (const ViewCurve& curve : top.view.curves) {
        const double radius = static_cast<const CircleCurve&>(*curve.piece.curve).radius();
        const bool outer = curve.source.tag().find("/outline:1") != std::string::npos;
        EXPECT_NEAR(radius, outer ? 13.0 : 7.0, 1e-12);
        EXPECT_FALSE(curve.covered);
    }
}

// A sheet knows an outline by its number, so one keeps its own when a cut takes another of its
// face away: here a cylinder's, a ring's, and those of a wall raised on a spline.
TEST(ExactViewCurves, AnOutlineKeepsItsNumberWhenAnotherIsCutOff) {
    // The names of the outlines that a view shows, each by where its middle is in the view.
    const auto outlinesOf = [](const SolidPtr& part, StandardView from) {
        std::map<std::string, Vec2> places;
        const Seen seen(part, from);
        for (const ViewCurve& curve : seen.of(Kind::Silhouette)) {
            const Vec3 at = middle(curve);
            places[curve.source.tag()] = Vec2(at.x, at.y);
        }
        return places;
    };
    const SolidPtr cylinder = named(pin({0, 0, 0}, 50.0, 40.0));
    const auto two = outlinesOf(cylinder, StandardView::Front);
    ASSERT_EQ(two.size(), 2u);
    const auto left = outlinesOf(
        combined(cylinder, named(block({40, -60, -5}, {70, 60, 45})), BooleanType::Subtract),
        StandardView::Front);
    ASSERT_EQ(left.size(), 1u);
    ASSERT_EQ(two.count(left.begin()->first), 1u) << left.begin()->first;
    EXPECT_NEAR(two.at(left.begin()->first).x, -50.0, 1e-9);

    const SolidPtr ring =
        named(hz::model::exact::makeTorus(hz::boolean_cases::frameAt({0, 0, 0}), 30.0, 5.0));
    const auto inner =
        outlinesOf(combined(ring, named(pin({0, 0, -10}, 33.0, 20.0)), BooleanType::Intersect),
                   StandardView::Top);
    ASSERT_EQ(inner.size(), 1u);
    EXPECT_NE(inner.begin()->first.find("/outline:2"), std::string::npos) << inner.begin()->first;

    // A C open to the right: its back, its two tips and the bottom of its mouth.
    const std::vector<Vec2> c = {{0, -20}, {25, -22}, {25, -10}, {8, -8},  {8, 8},
                                 {25, 10}, {25, 22},  {0, 20},   {-12, 8}, {-12, -8}};
    const SolidPtr wall = raised({std::make_shared<hz::draft::DraftSpline>(c, true)}, 10.0, "wall");
    ASSERT_NE(wall, nullptr);
    const auto four = outlinesOf(wall, StandardView::Front);
    ASSERT_EQ(four.size(), 4u);
    const auto three =
        outlinesOf(combined(wall, named(block({15, -30, -5}, {40, 0, 15})), BooleanType::Subtract),
                   StandardView::Front);
    ASSERT_EQ(three.size(), 3u);
    for (const auto& [name, place] : three) {
        ASSERT_EQ(four.count(name), 1u) << name;
        EXPECT_NEAR(four.at(name).x, place.x, 1e-6) << name;
    }
}

TEST(ExactViewCurves, AHoleThroughARodCutsItsOutline) {
    // Drilled through where its outline runs, from the front.
    const SolidPtr rod = named(pin({0, 0, 0}, 10.0, 60.0));
    const SolidPtr drill = named(hz::boolean_cases::rod({-20, 0, 30}, {20, 0, 30}, 4.0, {0, 0, 1}));
    const SolidPtr part = combined(rod, drill, BooleanType::Subtract);
    const Seen seen(part, StandardView::Front);
    std::map<std::string, std::vector<double>> parts;
    for (const ViewCurve& curve : seen.of(Kind::Silhouette)) {
        if (!curve.covered) parts[curve.source.tag()].push_back(curve.piece.hi - curve.piece.lo);
    }
    // Each side in two parts under one name.
    ASSERT_EQ(parts.size(), 2u);
    for (const auto& [name, lengths] : parts) {
        ASSERT_EQ(lengths.size(), 2u) << name;
        EXPECT_NEAR(lengths[0], 26.0, 1e-6);
        EXPECT_NEAR(lengths[1], 26.0, 1e-6);
    }
    checkSides(seen, "a drilled rod");
}

TEST(ExactViewCurves, LoftedAndSweptFacesHaveOutlinesToo) {
    int outlines = 0;
    for (const auto& part : hz::swept_cases::allParts(10.0)) {
        std::string why;
        const SolidPtr solid = part.made(why);
        if (solid == nullptr) continue;  // a case that is refused
        for (const Vec3& way : {Vec3(0, 1, 0), Vec3(-1, 0, 0), Vec3(-3, 2, -1)}) {
            const Seen seen(solid, ViewProjection{{0, 0, 0}, way, {0, 0, 1}});
            checkSides(seen, part.name);
            outlines += static_cast<int>(seen.of(Kind::Silhouette).size());
        }
    }
    EXPECT_GT(outlines, 50);
}

TEST(ExactViewCurves, WhatIsBesideTheCurvesOfRandomParts) {
    constexpr int kParts = 120;
    std::mt19937 rng(11);
    int checked = 0;
    for (int k = 0; k < kParts; ++k) {
        const Shape a = hz::boolean_cases::randomShape(rng, static_cast<unsigned>(k), 10.0, 2.0);
        const Shape b =
            hz::boolean_cases::randomShape(rng, static_cast<unsigned>(rng() % 7), 10.0, 6.0);
        const SolidPtr one = named(a.made());
        const SolidPtr two = named(b.made());
        const auto how = std::array{BooleanType::Union, BooleanType::Subtract,
                                    BooleanType::Intersect}[static_cast<std::size_t>(k % 3)];
        auto made = hz::model::exact::combine(*one, *two, how);
        if (made.outcome != BooleanOutcome::Made) continue;
        const Vec3 way = hz::boolean_cases::randomDirection(rng);
        const Vec3 up = hz::boolean_cases::randomDirection(rng);
        const SolidPtr part = hz::model::exact::gather(made.bodies);
        const Seen seen(part, ViewProjection{{0, 0, 0}, way, up});
        checkSides(seen, "part " + std::to_string(k));
        ++checked;
    }
    EXPECT_GT(checked, 80);
}
