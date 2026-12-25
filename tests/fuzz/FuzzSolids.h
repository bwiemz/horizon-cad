#pragma once

// The solids that the fuzz targets of the exact kernel read from their bytes, and what is asked of
// any body it makes.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "ExactMass.h"
#include "ExactShapes.h"
#include "horizon/geometry/Frame.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/Naming.h"
#include "horizon/topology/Solid.h"

namespace hz::fuzz {

using boolean_cases::pointOf;
using boolean_cases::Shape;
using boolean_cases::SolidPtr;
using geo::Frame;
using math::Vec2;
using math::Vec3;

using boolean_cases::kPi;

[[noreturn]] inline void fail(const std::string& what) {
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
inline std::optional<Frame> alongAxes(Reader& in, const Frame& f, const Vec3& origin) {
    const std::array<Vec3, 3> axes = {f.x, f.y, f.z};
    const unsigned b = in.byte();
    const std::size_t up = (b + 2) % 3;
    const std::size_t seam = (up + 1 + b / 3 % 2) % 3;
    return Frame::fromAxis(origin, axes[up] * (b / 6 % 2 == 0 ? 1.0 : -1.0),
                           axes[seam] * (b / 12 % 2 == 0 ? 1.0 : -1.0));
}

/// Where a solid is put, after @p before.
inline std::optional<Frame> place(Reader& in, const Shape* before) {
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
inline std::vector<Vec2> polygon(Reader& in) {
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

inline std::optional<Shape> shape(Reader& in, const Shape* before) {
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

inline SolidPtr named(const Shape& shape, int which) {
    SolidPtr solid = shape.made();
    if (solid == nullptr) return nullptr;
    model::scopeToFeature(*solid, "s" + std::to_string(which));
    model::nameEdgesLogically(*solid);
    return solid;
}

/// Every face and edge of @p bodies has a name, and no two the same.
inline void checkNames(const std::vector<SolidPtr>& bodies) {
    std::set<std::string> names;
    const auto name = [&](const topo::TopologyID& id) {
        if (!id.isValid()) fail("something without a name");
        if (!names.insert(id.tag()).second) fail("two things named " + id.tag());
    };
    for (const SolidPtr& body : bodies) {
        for (const topo::Face& face : body->faces()) name(face.topoId);
        for (const topo::Edge& edge : body->edges()) name(edge.topoId);
    }
}

struct Size {
    double volume = 0.0;
    double area = 0.0;
    double error = 0.0;  ///< the volume's, at the most, as it is estimated
};

inline Size measure(const topo::Solid& solid) {
    const auto m = model::detail::measureExact(solid, nullptr, nullptr);
    if (!m.properties.valid) fail("it cannot be measured: " + m.properties.problem);
    return {m.properties.volume, m.properties.surfaceArea, m.estimatedError * m.properties.volume};
}

inline Size measure(const std::vector<SolidPtr>& bodies) {
    Size all;
    for (const SolidPtr& body : bodies) {
        const Size one = measure(*body);
        if (!(one.volume > 0.0)) fail("a body of no volume");
        all.volume += one.volume;
        all.area += one.area;
        all.error += one.error;
    }
    return all;
}

}  // namespace hz::fuzz
