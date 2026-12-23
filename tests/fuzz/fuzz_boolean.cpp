// Fuzz target: Booleans of exact solids, one after another. The bytes decode to two to four solids
// (primitives, prisms and turned profiles), each placed on a grid, on one before it, or anywhere,
// and moved a few tolerances off that or not, and to what each does to what the ones before it
// made. A Boolean may be refused, with its reason; one that is not must be named throughout, hold
// just the points that the solids' closed forms say, and have the volume that its parts add up to.
// (Each body is validated by combine() itself.) A violation aborts.
//
// generate_seeds.cpp writes the seeds in this order of bytes.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <optional>
#include <random>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "ExactBooleanOracle.h"
#include "ExactMass.h"
#include "ExactShapes.h"
#include "horizon/geometry/Frame.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/BooleanOp.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/Naming.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/Solid.h"

namespace {

using hz::boolean_cases::pointOf;
using hz::boolean_cases::Recipe;
using hz::boolean_cases::Shape;
using hz::boolean_cases::SolidPtr;
using hz::geo::Frame;
using hz::math::ModelTolerance;
using hz::math::Vec2;
using hz::math::Vec3;
using hz::model::BooleanType;
using hz::model::exact::BooleanOutcome;
using hz::model::exact::BooleanResult;

constexpr double kPi = hz::boolean_cases::kPi;

[[noreturn]] void fail(const std::string& what) {
    std::fprintf(stderr, "%s\n", what.c_str());
    std::abort();
}

/// Reads bytes in order; past the end, zeros.
struct Reader {
    const uint8_t* data;
    size_t size;
    size_t pos = 0;

    uint8_t byte() { return pos < size ? data[pos++] : uint8_t{0}; }
    /// Half a unit to four of them by halves, or any size up to that.
    double length() {
        const int b = byte();
        if (b < 128) return 0.5 * (1 + b % 8);
        return 4.0 * (static_cast<double>((b - 128) * 256 + byte()) + 1.0) / 32768.0;
    }
    double component() { return static_cast<double>(static_cast<int8_t>(byte())) / 128.0; }
    Vec3 direction() {
        const double x = component();
        const double y = component();
        return {x, y, component()};
    }
};

/// The axes of @p f taken another way round (0: as they are), at @p origin.
std::optional<Frame> alongAxes(Reader& in, const Frame& f, const Vec3& origin) {
    const std::array<Vec3, 3> axes = {f.x, f.y, f.z};
    const unsigned b = in.byte();
    const std::size_t up = (b + 2) % 3;
    const std::size_t seam = (up + 1 + b / 3 % 2) % 3;
    return Frame::fromAxis(origin, axes[up] * (b / 6 % 2 == 0 ? 1.0 : -1.0),
                           axes[seam] * (b / 12 % 2 == 0 ? 1.0 : -1.0));
}

/// Where a solid is put, after @p before.
std::optional<Frame> place(Reader& in, const Shape* before) {
    const unsigned how = in.byte();
    std::optional<Frame> frame;
    if (how % 4 == 3) {
        const Vec3 origin = in.direction() * 4.0;
        const Vec3 axis = in.direction();
        const Vec3 hint = in.direction();
        if (axis.cross(hint).length() < 1e-3) return std::nullopt;
        frame = Frame::fromAxis(origin, axis, hint);
    } else if (how % 4 == 2 && before != nullptr) {
        // At its middle, its side, its foot or its top.
        const std::array<Vec3, 4> at = {
            {{0, 0, 0}, {before->a, 0, 0}, {0.5 * before->a, 0, 0}, {0, 0, before->c}}};
        frame = alongAxes(in, before->frame, pointOf(before->frame, at[in.byte() % 4U]));
    } else {
        const Frame grid = how % 4 == 1 && before != nullptr ? before->frame : Frame{};
        const double x = 0.5 * (in.byte() % 9);
        const double y = 0.5 * (in.byte() % 9);
        const double z = 0.5 * (in.byte() % 9);
        frame = alongAxes(in, grid, pointOf(grid, {x, y, z}));
    }
    if (how / 4 % 4 == 1 && frame) {
        // A quarter of a tolerance to 64 of them, about.
        const double off = 1e-6 * std::ldexp(1.0, in.byte() % 9 - 2);
        frame->origin += in.direction() * off;
    }
    return frame;
}

/// A polygon: an L of the sizes read, or a star about a middle far enough out to turn about x = 0.
std::vector<Vec2> polygon(Reader& in) {
    const unsigned b = in.byte();
    if (b % 2 == 0) {
        const double wide = in.length();
        const double high = in.length();
        const double x = std::min(wide, in.length());
        const double y = std::min(high, in.length());
        if (!(x < wide) || !(y < high)) return {{0, 0}, {wide, 0}, {wide, high}, {0, high}};
        return {{0, 0}, {wide, 0}, {wide, y}, {x, y}, {x, high}, {0, high}};
    }
    const int n = 3 + static_cast<int>(b / 2 % 6);
    std::vector<double> out(static_cast<std::size_t>(n));
    for (double& reach : out) reach = in.length();
    const double middle = *std::max_element(out.begin(), out.end());
    std::vector<Vec2> corners;
    for (int i = 0; i < n; ++i) {
        const double turn = 2.0 * kPi * i / n;
        corners.emplace_back(middle + out[static_cast<size_t>(i)] * std::cos(turn),
                             out[static_cast<size_t>(i)] * std::sin(turn));
    }
    return corners;
}

std::optional<Shape> shape(Reader& in, const Shape* before) {
    Shape made;
    made.kind = static_cast<Shape::Kind>(in.byte() % 8);
    const std::optional<Frame> frame = place(in, before);
    if (!frame) return std::nullopt;
    made.frame = *frame;
    switch (made.kind) {
        case Shape::Kind::Prism:
        case Shape::Kind::Turned:
            made.corners = polygon(in);
            made.a = made.corners[1].x;
            made.c = in.length();
            break;
        case Shape::Kind::Sector: {
            made.a = in.length();
            const unsigned b = in.byte();
            made.b = b < 128 ? kPi / 6.0 * (1 + b % 11) : 2.0 * kPi * (b - 127) / 130.0;
            made.c = made.a;
            break;
        }
        case Shape::Kind::Cone:
            made.a = in.length();
            made.b = in.byte() % 2 == 0 ? 0.0 : in.length();
            made.c = in.length();
            break;
        case Shape::Kind::Torus:
            made.a = in.length();
            // Open in the middle: a horn's cusp, like a spindle's, no document takes (Ruling 9).
            made.b = std::min(in.length(), 0.875 * made.a);
            made.c = made.b;
            break;
        default:
            made.a = in.length();
            made.b = in.length();
            made.c = in.length();
    }
    return made;
}

SolidPtr named(const Shape& shape, int which) {
    SolidPtr solid = shape.made();
    if (solid == nullptr) return nullptr;
    hz::model::scopeToFeature(*solid, "s" + std::to_string(which));
    hz::model::nameEdgesLogically(*solid);
    return solid;
}

/// Every face and edge has a name, and no two the same.
void checkNames(const BooleanResult& result) {
    std::set<std::string> names;
    const auto name = [&](const hz::topo::TopologyID& id) {
        if (!id.isValid()) fail("something without a name");
        if (!names.insert(id.tag()).second) fail("two things named " + id.tag());
    };
    for (const SolidPtr& body : result.bodies) {
        for (const hz::topo::Face& face : body->faces()) name(face.topoId);
        for (const hz::topo::Edge& edge : body->edges()) name(edge.topoId);
    }
}

struct Size {
    double volume = 0.0;
    double area = 0.0;
    double error = 0.0;  ///< the volume's, at the most, as it is estimated
};

Size measure(const hz::topo::Solid& solid) {
    const auto m = hz::model::detail::measureExact(solid, nullptr, nullptr);
    if (!m.properties.valid) fail("it cannot be measured: " + m.properties.problem);
    return {m.properties.volume, m.properties.surfaceArea, m.estimatedError * m.properties.volume};
}

Size measure(const BooleanResult& result) {
    Size all;
    for (const SolidPtr& body : result.bodies) {
        const Size one = measure(*body);
        if (!(one.volume > 0.0)) fail("a body of no volume");
        all.volume += one.volume;
        all.area += one.area;
        all.error += one.error;
    }
    return all;
}

/// One Boolean, looked at from every side. Empty where it was refused.
std::optional<BooleanResult> combined(const hz::topo::Solid& a, const hz::topo::Solid& b,
                                      BooleanType type) {
    BooleanResult result = hz::model::exact::combine(a, b, type);
    switch (result.outcome) {
        case BooleanOutcome::Refused:
            if (result.reason.empty()) fail("refused without a reason");
            return std::nullopt;
        case BooleanOutcome::Cancelled:
            fail("cancelled by nobody");
        case BooleanOutcome::Empty:
            if (!result.bodies.empty()) fail("a body in nothing");
            return result;
        case BooleanOutcome::Made:
            break;
    }
    if (result.bodies.empty()) fail("no body in what was made");
    checkNames(result);
    return result;
}

}  // namespace

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size) {
    if (size > 256) return 0;
    Reader in{data, size};
    const int solids = 2 + in.byte() % 3;
    std::mt19937 rng(static_cast<unsigned>(size));

    const std::optional<Shape> first = shape(in, nullptr);
    if (!first) return 0;
    Recipe recipe{*first, {}};
    SolidPtr current = named(*first, 0);
    if (current == nullptr) return 0;
    double coarsest = 0.0;
    for (int k = 1; k < solids; ++k) {
        const std::optional<Shape> next =
            shape(in, recipe.then.empty() ? &recipe.first : &recipe.then.back().shape);
        if (!next) return 0;
        const auto type = static_cast<BooleanType>(in.byte() % 3);
        const SolidPtr tool = named(*next, k);
        if (tool == nullptr) return 0;
        recipe.then.push_back({type, *next});

        coarsest = std::max(
            coarsest,
            ModelTolerance::forExtent(hz::topo::exactExtent({current.get(), tool.get()})).linear);
        const std::optional<BooleanResult> made = combined(*current, *tool, type);
        if (!made) return 0;
        const std::string wrong = hz::boolean_cases::disagreement(
            recipe, made->bodies, ModelTolerance{coarsest}, rng, 64 / (k + 1));
        if (!wrong.empty()) fail(wrong);

        // The other side of it: what they share and what is left of the first add up to that, and
        // what they share and what they come to together, to both.
        const BooleanType other =
            type == BooleanType::Intersect ? BooleanType::Subtract : BooleanType::Intersect;
        if (const std::optional<BooleanResult> rest = combined(*current, *tool, other)) {
            const Size a = measure(*current);
            const Size b = measure(*tool);
            const Size one = measure(*made);
            const Size two = measure(*rest);
            const double whole = type == BooleanType::Union ? a.volume + b.volume : a.volume;
            // What is thinner than the tolerance between two of their faces is in neither.
            const double within = 1e-9 * (a.volume + b.volume) +
                                  4.0 * coarsest * (a.area + b.area) +
                                  4.0 * (a.error + b.error + one.error + two.error);
            if (!(std::abs(one.volume + two.volume - whole) <= within)) {
                fail("the volumes do not add up: " + std::to_string(one.volume) + " and " +
                     std::to_string(two.volume) + " of " + std::to_string(whole));
            }
        }
        current = hz::model::exact::gather(made->bodies);
        if (current == nullptr) return 0;  // nothing is left to go on with
    }
    return 0;
}
