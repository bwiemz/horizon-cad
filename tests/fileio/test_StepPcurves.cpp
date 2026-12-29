// Each edge of a curved face goes out to STEP with its course on that face (a PCURVE), in step with
// its curve in space: at one parameter the two are at one place. Checked on the written text by the
// formulas of ISO 10303-42 alone, as another program reads it, on every kind of surface there is.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <map>
#include <memory>
#include <regex>
#include <string>
#include <utility>
#include <vector>

#include "../modeling/PoleSolids.h"
#include "../modeling/SplineSolids.h"
#include "horizon/fileio/StepFormat.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/Pcurve.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/math/Constants.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactBlend.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/topology/Solid.h"
#include "horizon/topology/TopologyID.h"

namespace {

namespace geo = hz::geo;
namespace topo = hz::topo;
namespace exact = hz::model::exact;
using hz::math::Vec3;
using SolidPtr = std::unique_ptr<topo::Solid>;

/// A written file's entities by number, and what the formulas make of them.
class Written {
public:
    explicit Written(const std::string& text) {
        // "#<number> = <entity>;". Neither this nor a list in it is read by a regular expression:
        // libstdc++ goes one call deeper for each character of either, and a spline's are long
        // enough to run out of stack.
        const std::string gives = " = ";
        for (std::size_t from = text.find('#'); from != std::string::npos;) {
            const std::size_t after = text.find_first_not_of("0123456789", from + 1);
            if (after == std::string::npos) break;
            const std::size_t end = text.find(';', after);
            if (after > from + 1 && text.compare(after, gives.size(), gives) == 0 &&
                end != std::string::npos) {
                entities_[std::stoi(text.substr(from + 1, after - from - 1))] =
                    text.substr(after + gives.size(), end - after - gives.size());
                from = text.find('#', end);
            } else {
                from = text.find('#', after);
            }
        }
    }

    const std::map<int, std::string>& entities() const { return entities_; }
    const std::string& at(int id) const { return entities_.at(id); }
    bool is(int id, const std::string& kind) const { return at(id).rfind(kind + "(", 0) == 0; }

    static std::vector<int> refs(const std::string& text) {
        static const std::regex kRef(R"(#(\d+))");
        std::vector<int> out;
        for (auto m = std::sregex_iterator(text.begin(), text.end(), kRef);
             m != std::sregex_iterator(); ++m) {
            out.push_back(std::stoi((*m)[1]));
        }
        return out;
    }
    std::vector<int> refsOf(int id) const { return refs(at(id)); }

    /// The numbers with a point in them in @p text.
    static std::vector<double> reals(const std::string& text) {
        static const std::regex kReal(R"([-+]?\d+\.\d*(?:E[-+]?\d+)?)");
        std::vector<double> out;
        for (auto m = std::sregex_iterator(text.begin(), text.end(), kReal);
             m != std::sregex_iterator(); ++m) {
            out.push_back(std::stod(m->str()));
        }
        return out;
    }
    /// A point or a direction, of a place in (u, v) the third 0.
    Vec3 point(int id) const {
        const std::vector<double> x = reals(at(id));
        return {x.at(0), x.at(1), x.size() > 2 ? x[2] : 0.0};
    }

    struct Placement {
        Vec3 origin, x, y, z;
    };
    Placement placement(int id) const {
        const std::vector<int> r = refsOf(id);
        Placement p;
        p.origin = point(r.at(0));
        p.z = point(r.at(1)).normalized();
        const Vec3 x = point(r.at(2));
        p.x = (x - p.z * x.dot(p.z)).normalized();
        p.y = p.z.cross(p.x);
        return p;
    }

    /// What is in each pair of brackets of @p text that holds something, and of @p these alone.
    static std::vector<std::string> bracketsOf(const std::string& text, const char* these) {
        std::vector<std::string> out;
        for (auto from = text.find('('); from != std::string::npos; from = text.find('(', from)) {
            const std::size_t to = text.find_first_not_of(these, ++from);
            if (to == std::string::npos) break;
            if (to > from && text[to] == ')') out.push_back(text.substr(from, to - from));
        }
        return out;
    }

    /// The numbers in each pair of brackets of @p text that holds only numbers.
    static std::vector<std::vector<double>> lists(const std::string& text) {
        std::vector<std::vector<double>> out;
        for (const std::string& inside : bracketsOf(text, "-+0123456789.,E")) {
            std::vector<double> values;
            static const std::regex kNumber(R"([^,]+)");
            for (auto n = std::sregex_iterator(inside.begin(), inside.end(), kNumber);
                 n != std::sregex_iterator(); ++n) {
                values.push_back(std::stod(n->str()));
            }
            out.push_back(std::move(values));
        }
        return out;
    }
    static std::vector<double> knots(const std::vector<double>& times,
                                     const std::vector<double>& values) {
        std::vector<double> out;
        for (std::size_t i = 0; i < values.size(); ++i) {
            out.insert(out.end(), static_cast<std::size_t>(times.at(i)), values[i]);
        }
        return out;
    }

    struct Curve {
        std::function<Vec3(double)> at;
        std::string kind;
        double low = -HUGE_VAL, high = HUGE_VAL;
        /// Of a line or a conic: the parameter of a point of it.
        std::function<double(const Vec3&)> parameter;
    };
    /// @p id, in space or in (u, v).
    Curve curve(int id) const {
        Curve c;
        const std::string& text = at(id);
        c.kind = text.substr(0, text.find('('));
        if (c.kind == "LINE") {
            const std::vector<int> r = refsOf(id);
            const Vec3 from = point(r.at(0));
            const double length = reals(at(r.at(1))).at(0);
            const Vec3 way = point(refsOf(r.at(1)).at(0)).normalized() * length;
            c.at = [=](double t) { return from + way * t; };
            c.parameter = [=](const Vec3& p) { return (p - from).dot(way) / way.dot(way); };
            return c;
        }
        if (c.kind == "CIRCLE" || c.kind == "ELLIPSE") {
            const Placement p = placement(refsOf(id).at(0));
            const std::vector<double> r = reals(text);
            const double a = r.at(0);
            const double b = r.size() > 1 ? r[1] : a;
            c.at = [=](double t) {
                return p.origin + p.x * (a * std::cos(t)) + p.y * (b * std::sin(t));
            };
            c.parameter = [=](const Vec3& q) {
                const double t =
                    std::atan2((q - p.origin).dot(p.y) / b, (q - p.origin).dot(p.x) / a);
                return t < -1e-9 ? t + hz::math::kTwoPi : t;
            };
            return c;
        }
        std::vector<Vec3> points;
        for (const int r : refsOf(id)) points.push_back(point(r));
        const auto numbers = lists(text);
        const std::vector<double> u = knots(numbers.at(0), numbers.at(1));
        std::vector<double> weights(points.size(), 1.0);
        if (numbers.size() > 2) weights = numbers[2];
        const int degree = static_cast<int>(u.size() - points.size()) - 1;
        const auto spline = std::make_shared<geo::NurbsCurve>(points, weights, u, degree);
        c.kind = "B_SPLINE";
        c.at = [spline](double t) { return spline->evaluate(t); };
        c.low = spline->tMin();
        c.high = spline->tMax();
        return c;
    }

    /// How far round (u, v) it is to the same place: a turn, or the range of a B-spline surface.
    double period(int id) const {
        const std::string& text = at(id);
        if (text.find("B_SPLINE_SURFACE") == std::string::npos) return hz::math::kTwoPi;
        const auto spline = splineSurface(text);
        return spline->uMax() - spline->uMin();
    }

    std::function<Vec3(double, double)> surface(int id) const {
        const std::string& text = at(id);
        if (text.find("B_SPLINE_SURFACE") != std::string::npos) {
            return [spline = splineSurface(text)](double s, double t) {
                return spline->evaluate(s, t);
            };
        }
        const Placement p = placement(refsOf(id).at(0));
        const std::vector<double> r = reals(text);
        const auto round = [p](double u, double out, double up) {
            return p.origin + (p.x * std::cos(u) + p.y * std::sin(u)) * out + p.z * up;
        };
        const std::string kind = text.substr(0, text.find('('));
        if (kind == "CYLINDRICAL_SURFACE") {
            return [=](double u, double v) { return round(u, r.at(0), v); };
        }
        if (kind == "CONICAL_SURFACE") {
            return [=](double u, double v) { return round(u, r.at(0) + v * std::tan(r.at(1)), v); };
        }
        if (kind == "SPHERICAL_SURFACE") {
            return [=](double u, double v) {
                return round(u, r.at(0) * std::cos(v), r.at(0) * std::sin(v));
            };
        }
        if (kind == "TOROIDAL_SURFACE" || kind == "DEGENERATE_TOROIDAL_SURFACE") {
            return [=](double u, double v) {
                return round(u, r.at(0) + r.at(1) * std::cos(v), r.at(1) * std::sin(v));
            };
        }
        ADD_FAILURE() << kind;
        return [=](double, double) { return p.origin; };
    }

private:
    std::shared_ptr<const geo::NurbsSurface> splineSurface(const std::string& text) const {
        // The net's rows are the brackets that hold references alone.
        std::vector<std::vector<Vec3>> net;
        for (const std::string& row : bracketsOf(text, "#0123456789,")) {
            if (row.front() != '#') continue;  // how often each knot is there
            net.emplace_back();
            for (const int r : refs(row)) net.back().push_back(point(r));
        }
        const auto numbers = lists(text);
        const std::vector<double> u = knots(numbers.at(0), numbers.at(2));
        const std::vector<double> v = knots(numbers.at(1), numbers.at(3));
        std::vector<std::vector<double>> weights(net.size(),
                                                 std::vector<double>(net.front().size(), 1.0));
        if (numbers.size() > 4) weights.assign(numbers.begin() + 4, numbers.end());
        return std::make_shared<geo::NurbsSurface>(
            net, weights, u, v, static_cast<int>(u.size() - net.size()) - 1,
            static_cast<int>(v.size() - net.front().size()) - 1);
    }

    std::map<int, std::string> entities_;
};

/// What was found in a file: how many courses there are on each kind of surface, and how far the
/// worst is out of step.
struct Courses {
    std::map<std::string, int> on;
    int seams = 0;
    double worst = 0.0;
};

/// Checks every edge of @p solid as written. Its courses keep to its curves within @p within.
Courses check(const topo::Solid& solid, double within) {
    Courses found;
    const Written file(hz::io::StepFormat::toString({&solid}));
    for (const auto& [id, text] : file.entities()) {
        if (!file.is(id, "ADVANCED_FACE")) continue;
        const int surface = Written::refs(text).back();
        if (file.is(surface, "PLANE")) continue;
        const std::string& entity = file.at(surface);
        const std::string kind = entity.find("B_SPLINE_SURFACE") != std::string::npos
                                     ? "B_SPLINE_SURFACE"
                                     : entity.substr(0, entity.find('('));
        const auto on = file.surface(surface);
        // How often each edge is in the face.
        std::map<int, int> edges;
        const std::vector<int> faceRefs = Written::refs(text);
        for (std::size_t b = 0; b + 1 < faceRefs.size(); ++b) {
            const int loop = file.refsOf(faceRefs[b]).at(0);
            if (!file.is(loop, "EDGE_LOOP")) continue;
            for (const int oriented : file.refsOf(loop)) ++edges[file.refsOf(oriented).at(0)];
        }
        for (const auto& [edge, times] : edges) {
            SCOPED_TRACE(kind + ", edge #" + std::to_string(edge));
            const std::vector<int> r = file.refsOf(edge);
            const bool seam = times == 2;
            EXPECT_TRUE(file.is(r.at(2), seam ? "SEAM_CURVE" : "SURFACE_CURVE"))
                << file.at(r.at(2));
            const std::vector<int> parts = file.refsOf(r.at(2));
            const Written::Curve curve = file.curve(parts.at(0));
            // The edge's range, as a reader finds it: from its ends.
            const bool with = file.at(edge).find(",.T.)") != std::string::npos;
            Vec3 start = file.point(file.refsOf(r.at(0)).at(0));
            Vec3 end = file.point(file.refsOf(r.at(1)).at(0));
            if (!with) std::swap(start, end);
            double low = curve.low;
            double high = curve.high;
            if (curve.parameter) {
                low = curve.parameter(start);
                high = curve.parameter(end);
                if (curve.kind != "LINE" && high <= low + 1e-9) high += hz::math::kTwoPi;
            }
            EXPECT_LT(low, high);
            EXPECT_LT((curve.at(low) - start).length(), within);
            EXPECT_LT((curve.at(high) - end).length(), within);
            std::vector<Written::Curve> courses;
            for (std::size_t i = 1; i < parts.size(); ++i) {
                EXPECT_TRUE(file.is(parts[i], "PCURVE"));
                const std::vector<int> p = file.refsOf(parts[i]);
                if (p.at(0) == surface) courses.push_back(file.curve(file.refsOf(p.at(1)).at(0)));
            }
            EXPECT_EQ(courses.size(), static_cast<std::size_t>(times));
            for (const Written::Curve& course : courses) {
                ++found.on[kind];
                EXPECT_LE(course.low, low + 1e-9);
                EXPECT_GE(course.high, high - 1e-9);
                for (int i = 0; i <= 200; ++i) {
                    const double t = low + (high - low) * i / 200;
                    const Vec3 uv = course.at(t);
                    const double apart = (on(uv.x, uv.y) - curve.at(t)).length();
                    found.worst = std::max(found.worst, apart);
                    EXPECT_LE(apart, within) << t;
                    if (apart > within) break;
                }
            }
            if (seam && courses.size() == 2) {
                // Its two sides are a turn apart, the one across from the other.
                ++found.seams;
                const Vec3 between = courses[1].at(low) - courses[0].at(low);
                EXPECT_NEAR(between.length(), file.period(surface), 1e-9);
                const Vec3 along = courses[0].at(high) - courses[0].at(low);
                EXPECT_NEAR(between.dot(along), 0.0, 1e-6 * std::max(1.0, along.length()));
            }
        }
    }
    return found;
}

/// The same, of @p solid as it is and turned over in a mirror, whose frames are left-handed.
Courses checkBothWays(const topo::Solid& solid, double within) {
    const Courses found = check(solid, within);
    SCOPED_TRACE("in a mirror");
    const auto mirrored =
        hz::model::Pattern::transformed(solid, hz::math::Mat4::scale(Vec3(-1.0, 1.0, 1.0)));
    EXPECT_NE(mirrored, nullptr);
    if (mirrored != nullptr) {
        EXPECT_EQ(check(*mirrored, within).on, found.on);
    }
    return found;
}

geo::Frame aslant() {
    return geo::Frame::fromAxis({1.0, -2.0, 0.5}, {0.3, -0.5, 1.0}, {1.0, 0.2, 0.0});
}

/// @p solid with a name on each of its faces and edges, as a blend asks for.
SolidPtr named(SolidPtr solid) {
    int n = 0;
    for (auto& face : solid->faces()) {
        face.topoId = topo::TopologyID::fromTag("part/face:" + std::to_string(n++));
    }
    for (auto& edge : solid->edges()) {
        edge.topoId = topo::TopologyID::fromTag("part/edge:" + std::to_string(n++));
    }
    return solid;
}

SolidPtr made(const topo::Solid& a, const topo::Solid& b, hz::model::BooleanType how) {
    auto result = exact::combine(a, b, how);
    EXPECT_EQ(result.bodies.size(), 1u) << result.reason;
    return result.bodies.empty() ? nullptr : std::move(result.bodies.front());
}

}  // namespace

TEST(StepPcurves, PrimitivesEdgesAreOnTheirFaces) {
    const Courses rod = checkBothWays(*exact::makeCylinder(aslant(), 2.0, 5.0), 1e-9);
    EXPECT_EQ(rod.on, (std::map<std::string, int>{{"CYLINDRICAL_SURFACE", 4}}));
    EXPECT_EQ(rod.seams, 1);
    const Courses cone = checkBothWays(*exact::makeCone(aslant(), 3.0, 1.0, 4.0), 1e-9);
    EXPECT_EQ(cone.on, (std::map<std::string, int>{{"CONICAL_SURFACE", 4}}));
    const Courses pointed = checkBothWays(*exact::makeCone(aslant(), 3.0, 0.0, 4.0), 1e-9);
    EXPECT_EQ(pointed.on, (std::map<std::string, int>{{"CONICAL_SURFACE", 3}}));
    const Courses ball = checkBothWays(*exact::makeSphere(aslant(), 3.0), 1e-9);
    EXPECT_EQ(ball.on, (std::map<std::string, int>{{"SPHERICAL_SURFACE", 2}}));
    const Courses ring = checkBothWays(*exact::makeTorus(aslant(), 5.0, 1.5), 1e-9);
    EXPECT_EQ(ring.on, (std::map<std::string, int>{{"TOROIDAL_SURFACE", 4}}));
    EXPECT_EQ(ring.seams, 2);
}

// Circles of a ball that go round no axis of it, ellipses of a rod, and what is fitted where two
// rods, or a rod and a cone, meet: none of them straight in (u, v).
TEST(StepPcurves, CutsAreOnTheirFacesInStep) {
    using hz::model::BooleanType;
    const auto ball = exact::makeSphere(aslant(), 3.0);
    const auto block = exact::makeBlock({1.5, -20, -20}, {20, 20, 20});
    const Courses flat = checkBothWays(*made(*ball, *block, BooleanType::Subtract), 1.5e-7);
    EXPECT_GT(flat.on.at("SPHERICAL_SURFACE"), 1);

    const auto rod =
        exact::makeCylinder(geo::Frame{{0, 0, -10}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, 2.0, 20.0);
    const auto turned = exact::makeBox(geo::Frame::fromAxis({0, 0, 4}, {0.4, 0.3, 1.0}, {1, 0, 0}),
                                       30.0, 30.0, 30.0);
    const Courses oval = checkBothWays(*made(*rod, *turned, BooleanType::Subtract), 1.5e-7);
    EXPECT_GT(oval.on.at("CYLINDRICAL_SURFACE"), 3);

    const auto across =
        exact::makeCylinder(geo::Frame::fromAxis({0, -8, 0}, {0, 1, 0}, {1, 0, 0}), 1.2, 16.0);
    checkBothWays(*made(*rod, *across, BooleanType::Union), 1e-6);
    const auto cone =
        exact::makeCone(geo::Frame{{0, 0, -5}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, 4.0, 1.0, 10.0);
    checkBothWays(*made(*cone, *across, BooleanType::Subtract), 1e-6);
}

// A torus whose tube crosses its axis: its outer part, and its inner one, which a file has half a
// turn on and running the other way.
TEST(StepPcurves, TheTwoPartsOfATorusThatCrossesItself) {
    for (const double major : {3.0, -3.0}) {
        SCOPED_TRACE(major);
        const auto whole = hz::pole_solids::fromPoleToPole("part/skin", major, 5.0, false);
        const Courses skin = checkBothWays(*whole, 1e-9);
        EXPECT_GT(skin.on.at("DEGENERATE_TOROIDAL_SURFACE"), 0);
        const auto cut = made(*whole, *exact::makeBlock({0.5, -20, -20}, {20, 20, 20}),
                              hz::model::BooleanType::Subtract);
        ASSERT_NE(cut, nullptr);
        checkBothWays(*cut, 1e-6);
    }
}

// The faces of blends: rods, rings, balls at corners, and B-splines where the radius changes.
TEST(StepPcurves, BlendsEdgesAreOnTheirFaces) {
    const auto block = named(exact::makeBlock({0, 0, 0}, {10, 8, 6}));
    std::vector<exact::BlendEdge> edges;
    for (const auto& e : block->edges()) edges.push_back({e.topoId, 1.0});
    const auto rounded = exact::fillet(*block, edges, "f");
    ASSERT_EQ(rounded.bodies.size(), 1u) << rounded.reason;
    const Courses all = checkBothWays(*rounded.bodies.front(), 1.5e-7);
    EXPECT_GT(all.on.at("CYLINDRICAL_SURFACE"), 12);
    EXPECT_GT(all.on.at("SPHERICAL_SURFACE"), 8);

    exact::BlendEdge changing{block->edges().front().topoId, 0.0, {{0.0, 0.5}, {1.0, 2.0}}};
    const auto growing = exact::fillet(*block, {changing}, "f");
    ASSERT_EQ(growing.bodies.size(), 1u) << growing.reason;
    checkBothWays(*growing.bodies.front(), 1e-6);

    const auto rod = named(exact::makeCylinder(aslant(), 4.0, 5.0));
    edges.clear();
    for (const auto& e : rod->edges()) {
        if (e.halfEdge->face != e.halfEdge->twin->face) edges.push_back({e.topoId, 0.7});
    }
    const auto rims = exact::fillet(*rod, edges, "f");
    ASSERT_EQ(rims.bodies.size(), 1u) << rims.reason;
    const Courses rings = checkBothWays(*rims.bodies.front(), 1.5e-7);
    EXPECT_GT(rings.on.at("TOROIDAL_SURFACE"), 4);
}

// Where a cut leaves both sides of a ring's long seam in one window of (u, v), as is no matter to
// this kernel, they go out a turn apart all the same: a reader takes the face to lie between them.
// Each side was written in the same place.
TEST(StepPcurves, TheSidesOfARingsSeamsGoOutATurnApart) {
    const auto ring = exact::makeTorus(geo::Frame{}, 5.0, 1.5);
    for (const Vec3& at : {Vec3(-3, -4, 0), Vec3(3, 4, 0), Vec3(-4.6, 3.1, 0)}) {
        SCOPED_TRACE(at.x);
        const auto drill =
            exact::makeCylinder(geo::Frame::fromAxis(at, {0, 0, 1}, {1, 0, 0}), 0.5, 5.0);
        const auto cut = made(*ring, *drill, hz::model::BooleanType::Subtract);
        ASSERT_NE(cut, nullptr);
        EXPECT_EQ(checkBothWays(*cut, 1e-6).seams, 3);
    }
}

// A closed B-spline wall whose rims start past its join, as another program writes one: the course
// of its seam's far side is past the end of the surface's range, where a surface that closes goes
// on. It was written along the join itself, 1.6 mm off on a rod of 30.
TEST(StepPcurves, ASeamBesideAClosedSplinesJoinIsWhereItIs) {
    const double kPi = hz::math::kPi;
    for (const double degrees : {0.0, 0.5, 2.0, 3.0, 90.0, 358.0}) {
        SCOPED_TRACE(degrees);
        const double start = degrees * kPi / 180.0;
        const Vec3 out(std::cos(start), std::sin(start), 0.0);
        const auto line = geo::LineCurve(Vec3(30, 0, 0), Vec3(0, 0, 1)).toNurbs(0.0, 20.0);
        const auto wall = std::make_shared<geo::NurbsSurface>(
            geo::NurbsSurface::makeRevolution(*line, Vec3(0, 0, 0), Vec3(0, 0, 1), 2.0 * kPi));
        const auto low =
            std::make_shared<geo::CircleCurve>(geo::Frame::fromAxis({0, 0, 0}, {0, 0, 1}, out), 30);
        const auto high = std::make_shared<geo::CircleCurve>(
            geo::Frame::fromAxis({0, 0, 20}, {0, 0, 1}, out), 30);
        const auto under =
            std::make_shared<geo::Plane>(geo::Frame::fromAxis({0, 0, 0}, {0, 0, -1}, {1, 0, 0}));
        const auto over =
            std::make_shared<geo::Plane>(geo::Frame::fromAxis({0, 0, 20}, {0, 0, 1}, {1, 0, 0}));
        hz::pole_solids::Assembly rod;
        auto* a = rod.vertex(low->evaluate(0.0));
        auto* b = rod.vertex(high->evaluate(0.0));
        auto* side = rod.face("rod/side", wall);
        auto* bottom = rod.face("rod/bottom", under);
        auto* top = rod.face("rod/top", over);
        const auto half = [&](topo::Vertex* v, const geo::Surface& on, const geo::Curve3& c,
                              double from, double to) {
            const geo::Pcurve p = geo::pcurveOn(on, c, from, to, 1e-9);
            EXPECT_EQ(p.problem, "");
            auto* h = rod.halfEdge(v, p.curve);
            h->pcurveStart = p.start;
            h->pcurveEnd = p.end;
            return h;
        };
        auto* lowIn = half(a, *wall, *low, 0.0, 2.0 * kPi);
        auto* lowOut = half(a, *under, *low, 2.0 * kPi, 0.0);
        auto* highOut = half(b, *over, *high, 0.0, 2.0 * kPi);
        auto* highIn = half(b, *wall, *high, 2.0 * kPi, 0.0);
        rod.loop(bottom, {lowOut});
        rod.loop(top, {highOut});
        rod.loop(side, {highIn});
        topo::Wire* inner = side->outerLoop;
        rod.loop(side, {lowIn});
        side->innerLoops.push_back(inner);
        rod.edge(lowIn, lowOut, low, 0.0, 2.0 * kPi);
        rod.edge(highOut, highIn, high, 0.0, 2.0 * kPi);
        const auto band = rod.take();
        // Read, it has a seam.
        const auto read =
            hz::io::StepFormat::fromString(hz::io::StepFormat::toString({band.get()}));
        ASSERT_EQ(read.size(), 1u) << hz::io::StepFormat::lastError();
        EXPECT_EQ(checkBothWays(*read.front(), 1.5e-7).seams, 1);
    }
}

// A closed edge that runs back down a B-spline goes out on it turned; one whose knots go on past
// its ends, unevenly, is turned about their middle, not its own. Its course was 1.4 mm off.
TEST(StepPcurves, AClosedEdgeDownASplineWithUnevenKnots) {
    for (const bool clamped : {false, true}) {
        SCOPED_TRACE(clamped);
        constexpr int kPoints = 9;
        const auto step = [](int i) {
            const int at = (i + 2 * kPoints) % kPoints;
            return at % 3 == 0 ? 2.0 : 0.7 + 0.1 * at;
        };
        std::vector<double> knots = {-step(-1) - step(-2) - step(-3)};
        for (int i = -3; i < kPoints + 3; ++i) knots.push_back(knots.back() + step(i));
        std::vector<Vec3> points;
        for (int i = 0; i < kPoints + 3; ++i) {
            const double at = -hz::math::kTwoPi * (i % kPoints) / kPoints;
            points.push_back({30.0 * std::cos(at), 24.0 * std::sin(at), 0.0});
        }
        geo::NurbsCurve ring(points, std::vector<double>(points.size(), 1.0), knots, 3);
        if (clamped) ring = ring.segment(ring.tMin(), ring.tMax());
        const auto rim = std::make_shared<geo::NurbsCurve>(ring);
        const auto prism =
            hz::spline_solids::prismOver({{rim, rim->tMax(), rim->tMin()}}, 20.0, "prism");
        for (topo::Face& face : prism->faces()) {
            if (face.exactSurface->kind() == geo::SurfaceKind::Nurbs) face.reversed = true;
        }
        const Courses found = checkBothWays(*prism, 1e-6);
        EXPECT_EQ(found.seams, 1);
        EXPECT_LT(found.worst, 1e-6);
    }
}

// However large or small the part is, in proportion.
TEST(StepPcurves, LargeAndSmallPartsKeepInStepToo) {
    for (const double size : {1e-3, 1.0, 1e3, 1e6}) {
        SCOPED_TRACE(size);
        const auto ball = exact::makeSphere(geo::Frame{}, 3.0 * size);
        const auto rod = exact::makeCylinder(
            geo::Frame::fromAxis(Vec3(1.1, 0.4, -4.0) * size, {0.1, 0.2, 1.0}, {1, 0, 0}),
            0.9 * size, 9.0 * size);
        const auto cut = made(*ball, *rod, hz::model::BooleanType::Subtract);
        ASSERT_NE(cut, nullptr);
        check(*cut, 1e-6 * size);
    }
}
