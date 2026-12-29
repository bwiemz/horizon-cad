#pragma once

// Whether a shell of any exact solid is what it should be, place by place, by how far each is from
// the solid's own faces: for the random shells, the fuzzer and the comparison with OpenCASCADE. No
// GoogleTest.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include "ExactBlendOracle.h"
#include "horizon/modeling/ExactReface.h"

namespace hz::blend_cases {

/// What was asked of a shell.
struct AskedShell {
    double thickness = 0.0;
    std::vector<topo::TopologyID> open;

    model::exact::RefaceResult of(const topo::Solid& part) const {
        return model::exact::shell(part, thickness, open, "s");
    }
};

/// The walls of a part to be hollowed, and how far a place is from them.
class Walls {
public:
    Walls(const topo::Solid& part, const AskedShell& asked)
        : m_tolerance(topo::exactTolerance(part)),
          m_part(model::exact::prepare(part, m_tolerance)),
          m_thickness(asked.thickness) {
        for (const model::exact::FaceDomain& face : m_part.faces) {
            m_isOpen.push_back(std::find(asked.open.begin(), asked.open.end(), face.face->topoId) !=
                               asked.open.end());
        }
    }

    enum class Is { Wall, Hollow, Outside, Unknown };

    /// What is to be at @p p: the wall wherever a side is nearer than it is thick; and nothing
    /// where the nearest place of all of them is inside one and farther, unless an edge that turns
    /// in is so near that the two walls beside it, which go on until they meet, may be there.
    /// Nearer an open face's edge than anything else, that depends on how the two meet; and so all
    /// round one that turns in, where the wall ends on what the open face goes on as.
    Is at(const Vec3& p) const {
        const auto where = model::exact::pointInSolid(m_part, p, m_tolerance);
        if (!where.problem.empty() || where.where == model::exact::Where::On) return Is::Unknown;
        if (where.where == model::exact::Where::Outside) return Is::Outside;
        double inside = 1e300;  // the nearest place inside a side
        for (std::size_t i = 0; i < m_part.faces.size(); ++i) {
            if (m_isOpen[i]) continue;
            const model::exact::FaceDomain& face = m_part.faces[i];
            const Vec2 uv = face.face->exactSurface->invert(p);
            const double off = face.face->exactSurface->evaluate(uv.x, uv.y).distanceTo(p);
            if (off < inside && model::exact::pointInFace(face, uv, m_tolerance.linear) !=
                                    model::exact::Where::Outside) {
                inside = off;
            }
        }
        double onEdge = 1e300;  // on an edge between two sides
        double onRim = 1e300;   // on an open face's
        bool mayMeet = false;
        for (const model::exact::EdgeDomain& edge : m_part.edges) {
            const topo::Edge& own = *edge.edge;
            const std::array<bool, 2> open = {isOpen(own.halfEdge->face),
                                              isOpen(own.halfEdge->twin->face)};
            if (open[0] && open[1]) continue;
            if (own.halfEdge->face == own.halfEdge->twin->face) continue;  // a seam
            const model::exact::Nearest nearest =
                model::exact::nearestOn(*own.exactCurve, edge.lo, edge.hi, p);
            if (open[0] || open[1]) {
                onRim = std::min(onRim, nearest.distance);
                if (nearest.distance <= reachOf(own, nearest.t, true)) return Is::Unknown;
            } else {
                onEdge = std::min(onEdge, nearest.distance);
            }
            mayMeet = mayMeet || nearest.distance <= reachOf(own, nearest.t, false);
        }
        const double near = 20.0 * m_tolerance.linear;
        const double off = std::min(inside, onEdge);
        if (onRim < off) return Is::Unknown;
        if (off < m_thickness - near) return Is::Wall;
        if (off <= m_thickness + near || mayMeet || onRim <= off + near || onEdge <= inside) {
            return Is::Unknown;
        }
        return Is::Hollow;
    }

    /// What is wrong with @p result, by @p count places in the part's box; empty when nothing is.
    std::string wrongWith(const model::exact::RefaceResult& result, std::mt19937& rng,
                          int count) const {
        const Vec3 low = m_part.bounds.min();
        const Vec3 size = m_part.bounds.max() - low;
        return wrongAt(result, count, [&]() -> std::optional<Vec3> {
            const double x = boolean_cases::uniform(rng, 0.0, 1.0);
            const double y = boolean_cases::uniform(rng, 0.0, 1.0);
            const double z = boolean_cases::uniform(rng, 0.0, 1.0);
            return low + Vec3(x * size.x, y * size.y, z * size.z);
        });
    }

    /// The same by @p count places in and just past its walls, which few in its box are where those
    /// are thin.
    std::string wrongBySides(const model::exact::RefaceResult& result, std::mt19937& rng,
                             int count) const {
        return wrongAt(result, count, [&]() -> std::optional<Vec3> {
            const std::size_t i = rng() % m_part.faces.size();
            const model::exact::FaceDomain& face = m_part.faces[i];
            const auto& box = face.box;
            Vec2 uv;  // one after another, that it be the same place with every compiler
            uv.y = boolean_cases::uniform(rng, box.v.min, box.v.max);
            uv.x = boolean_cases::uniform(rng, box.u.min, box.u.max);
            const double deep = boolean_cases::uniform(rng, 0.1, 2.0) * m_thickness;
            if (m_isOpen[i] || model::exact::pointInFace(face, uv, m_tolerance.linear) !=
                                   model::exact::Where::Inside) {
                return std::nullopt;
            }
            const geo::Surface& surface = *face.face->exactSurface;
            const double in = face.face->reversed ? deep : -deep;
            return surface.evaluate(uv.x, uv.y) + surface.normal(uv.x, uv.y) * in;
        });
    }

private:
    /// What is wrong with @p result at @p count of the places that @p next gives, where it does.
    template <typename Next>
    std::string wrongAt(const model::exact::RefaceResult& result, int count,
                        const Next& next) const {
        const SolidPtr all = model::exact::gather(result.bodies);
        if (all == nullptr) return "nothing is made";
        const model::exact::Operand after = model::exact::prepare(*all, m_tolerance);
        if (!m_part.problem.empty() || !after.problem.empty()) {
            return "it cannot be laid out: " + m_part.problem + after.problem;
        }
        for (int i = 0; i < count; ++i) {
            const std::optional<Vec3> place = next();
            if (!place) continue;
            const Vec3 p = *place;
            const Is is = at(p);
            if (is == Is::Unknown) continue;
            const auto found = model::exact::pointInSolid(after, p, m_tolerance);
            if (!found.problem.empty() || found.where == model::exact::Where::On) continue;
            if ((found.where == model::exact::Where::Inside) == (is == Is::Wall)) continue;
            std::array<char, 160> text{};
            std::snprintf(text.data(), text.size(), "%s at (%.17g, %.17g, %.17g)",
                          is == Is::Wall      ? "the wall is missing"
                          : is == Is::Outside ? "there is something outside the part"
                                              : "it is not hollow",
                          p.x, p.y, p.z);
            return text.data();
        }
        return "";
    }

    math::ModelTolerance m_tolerance;
    model::exact::Operand m_part;
    double m_thickness;
    std::vector<bool> m_isOpen;

    bool isOpen(const topo::Face* face) const {
        for (std::size_t i = 0; i < m_part.faces.size(); ++i) {
            if (m_part.faces[i].face == face) return m_isOpen[i];
        }
        return false;
    }

    /// How far from @p edge, at @p t, two walls that meet there can be, or, with one of its faces
    /// open, a wall and what that goes on as: 0 where it sticks out, but for a wall that leans out
    /// from the open face, whose inner side goes on flat to that.
    double reachOf(const topo::Edge& edge, double t, bool isRim) const {
        const topo::HalfEdge& h = *edge.halfEdge;
        const geo::CurveDerivatives d = edge.exactCurve->derivatives(t);
        const auto out = [&](const topo::Face& face) {
            const Vec2 uv = face.exactSurface->invert(d.point);
            return face.exactSurface->normal(uv.x, uv.y) * (face.reversed ? -1.0 : 1.0);
        };
        const Vec3 one = out(*h.face);
        const Vec3 two = out(*h.twin->face);
        const Vec3 way = d.d1 * (edge.curveEnd > edge.curveStart ? 1.0 : -1.0);
        const double turn = one.cross(two).dot(way) / way.length();
        if (turn > -1e-9) {
            return isRim && one.dot(two) > 0.0 ? 1.5 * m_thickness / std::max(turn, 1e-9) : 0.0;
        }
        if (isRim) return -turn < 0.02 ? 1e300 : 2.0 * m_thickness / -turn;
        // Between the two the walls go on to where their inner sides meet; and round ones farther.
        const double half = std::sqrt(std::max(0.5 * (1.0 + one.dot(two)), 0.0));
        return half > 0.0 ? 1.5 * m_thickness / half : 1e300;
    }
};

/// One to three open faces of @p part, and a wall from a quarter of its extent down to a
/// three-hundredth of it.
inline AskedShell randomShell(const topo::Solid& part, unsigned seed) {
    std::vector<const topo::Face*> faces;
    for (const topo::Face& face : part.faces()) {
        if (face.alive) faces.push_back(&face);
    }
    std::mt19937 rng(seed);
    AskedShell asked;
    const double extent = topo::exactTolerance(part).linear * 1e7;
    asked.thickness = extent * std::pow(10.0, boolean_cases::uniform(rng, -2.5, -0.6));
    unsigned many = 1;
    if (rng() % 3 == 0) many = 2 + static_cast<unsigned>(rng() % 2);
    for (unsigned i = 0; i < many; ++i) {
        const topo::TopologyID& id = faces[rng() % faces.size()]->topoId;
        if (std::find(asked.open.begin(), asked.open.end(), id) == asked.open.end()) {
            asked.open.push_back(id);
        }
    }
    return asked;
}

}  // namespace hz::blend_cases
