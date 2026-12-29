#pragma once

// Whether a draft of any exact solid is what it should be, face by face and place by place, from
// what a draft is: for the random drafts, the fuzzer and the comparison with OpenCASCADE. No
// GoogleTest.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <map>
#include <optional>
#include <random>
#include <set>
#include <string>
#include <vector>

#include "ExactBlendOracle.h"
#include "exactblend/Rolled.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/math/Constants.h"
#include "horizon/modeling/ExactReface.h"

namespace hz::blend_cases {

/// What was asked of a draft.
struct AskedDraft {
    Vec3 pull = Vec3::UnitZ;  ///< a unit vector
    Vec3 neutral;
    double rate = 0.0;  ///< the angle's tangent

    model::exact::RefaceResult of(const topo::Solid& part) const {
        return model::exact::draft(part, pull, neutral, std::atan(rate));
    }
    double heightOf(const Vec3& p) const { return (p - neutral).dot(pull); }
};

/// The faces of a part that is drafted, and where a place of the result is to come from.
class Leans {
public:
    Leans(const topo::Solid& part, const AskedDraft& asked)
        : m_asked(asked),
          m_tolerance(topo::exactTolerance(part)),
          m_part(model::exact::prepare(part, m_tolerance)) {
        for (const model::exact::FaceDomain& face : m_part.faces) {
            m_faces.emplace(face.face->topoId.tag(), &face);
        }
        for (const model::exact::EdgeDomain& edge : m_part.edges) {
            for (int i = 0; i <= 8; ++i) {
                const double t = edge.lo + (edge.hi - edge.lo) * i / 8.0;
                m_farthest = std::max(m_farthest,
                                      std::abs(asked.heightOf(edge.edge->exactCurve->evaluate(t))));
            }
        }
        for (const model::exact::FaceDomain& face : m_part.faces) {
            if (standsUp(face)) m_sides.insert(face.face);
        }
        // A round is there because of two faces, and goes where they go: by itself it leans only
        // where both do.
        for (std::size_t before = m_sides.size() + 1; before != m_sides.size();) {
            before = m_sides.size();
            for (const model::exact::FaceDomain& face : m_part.faces) {
                const auto radius = model::exact::rolledRadius(face, m_tolerance);
                if (!radius) continue;
                std::set<const topo::Face*> walls;
                for (const auto& ring : face.rings) {
                    for (const topo::HalfEdge* h : ring) {
                        if (h->twin->face != h->face && model::exact::wentAlong(*h, *radius)) {
                            walls.insert(h->twin->face);
                        }
                    }
                }
                if (walls.size() > 1 &&
                    std::any_of(walls.begin(), walls.end(),
                                [&](const topo::Face* wall) { return m_sides.count(wall) == 0; })) {
                    m_sides.erase(face.face);
                }
            }
        }
    }

    /// Whether any face of the part is a side.
    bool hasSides() const { return !m_sides.empty(); }

    /// What is wrong with @p result; empty when nothing is.
    std::string wrongWith(const model::exact::RefaceResult& result) const {
        const SolidPtr all = model::exact::gather(result.bodies);
        if (all == nullptr) return "nothing is made";
        const model::exact::Operand after = model::exact::prepare(*all, m_tolerance);
        if (!m_part.problem.empty() || !after.problem.empty()) {
            return "it cannot be laid out: " + m_part.problem + after.problem;
        }
        std::map<std::string, const model::exact::FaceDomain*> now;
        std::set<std::string> left;
        for (const auto& [name, face] : m_faces) left.insert(pieceOf(name));
        for (const model::exact::FaceDomain& face : after.faces) {
            const std::string name = face.face->topoId.tag();
            if (!now.emplace(name, &face).second) return name + " is there twice";
            left.erase(pieceOf(name));
        }
        if (!left.empty()) return *left.begin() + " is lost";
        for (const auto& [name, face] : now) {
            auto was = m_faces.find(name);
            if (was == m_faces.end()) was = m_faces.find(pieceOf(name));
            if (was == m_faces.end()) return name + " is new";
            const std::string wrong = wrongIn(*was->second, *face, now);
            if (!wrong.empty()) return name + wrong;
        }
        return "";
    }

private:
    using Faces = std::map<std::string, const model::exact::FaceDomain*>;

    AskedDraft m_asked;
    math::ModelTolerance m_tolerance;
    model::exact::Operand m_part;
    Faces m_faces;
    std::set<const topo::Face*> m_sides;
    double m_farthest = 0.0;  ///< from the neutral plane

    /// What a face's name is of: a round may be in several pieces, all but the first of which have
    /// a number, and in more or fewer once it is drafted.
    static std::string pieceOf(const std::string& name) {
        const std::size_t number = name.rfind('#');
        const bool isRound = name.find("/fillet/") != std::string::npos;
        return isRound && number != std::string::npos ? name.substr(0, number) : name;
    }

    static Vec3 outAt(const model::exact::FaceDomain& face, const Vec2& uv) {
        return face.face->exactSurface->normal(uv.x, uv.y) * (face.face->reversed ? -1.0 : 1.0);
    }

    /// Places all over @p face and on its border, by their parameters.
    std::vector<Vec2> placesOf(const model::exact::FaceDomain& face) const {
        std::vector<Vec2> all;
        for (const model::exact::UvPiece& piece : face.pieces) {
            if (piece.curve == nullptr) continue;
            for (int i = 0; i < 6; ++i) {
                const double t = piece.t0 + (piece.t1 - piece.t0) * i / 5.0;
                all.push_back(piece.curve->evaluate(t) + piece.shift);
            }
        }
        for (const Vec3& p : model::exact::placesIn(face, m_tolerance)) {
            all.push_back(face.face->exactSurface->invert(p));
        }
        return all;
    }

    bool standsUp(const model::exact::FaceDomain& face) const {
        const std::vector<Vec2> places = placesOf(face);
        return std::all_of(places.begin(), places.end(), [&](const Vec2& uv) {
            return std::abs(outAt(face, uv).dot(m_asked.pull)) <= 0.5 + 1e-6;
        });
    }

    /// How far @p p is from @p face, all its places and no more.
    double farFrom(const model::exact::FaceDomain& face, const Vec3& p) const {
        const Vec2 uv = face.face->exactSurface->invert(p);
        if (model::exact::pointInFace(face, uv, m_tolerance.linear) !=
            model::exact::Where::Outside) {
            return face.face->exactSurface->evaluate(uv.x, uv.y).distanceTo(p);
        }
        double least = 1e300;
        for (const auto& ring : face.rings) {
            for (const topo::HalfEdge* h : ring) {
                const topo::Edge& edge = *h->edge;
                least =
                    std::min(least, model::exact::nearestOn(
                                        *edge.exactCurve, std::min(edge.curveStart, edge.curveEnd),
                                        std::max(edge.curveStart, edge.curveEnd), p)
                                        .distance);
            }
        }
        return least;
    }

    /// The place of @p surface nearest @p p, on what a B-spline goes on as where that is past its
    /// ends.
    static geo::SurfaceDerivatives nearestOf(const geo::Surface& surface, const Vec3& p) {
        Vec2 uv = surface.invert(p);
        if (surface.kind() != geo::SurfaceKind::Nurbs) return surface.derivatives(uv.x, uv.y);
        const auto& spline = static_cast<const geo::NurbsSurface&>(surface);
        geo::SurfaceDerivatives d = surface.derivatives(uv.x, uv.y);
        for (int i = 0; i < 20; ++i) {
            const Vec3 off = p - d.point;
            const double e = d.du.dot(d.du);
            const double f = d.du.dot(d.dv);
            const double g = d.dv.dot(d.dv);
            const double both = e * g - f * f;
            if (!(both > 0.0)) break;
            uv = uv + Vec2(g * off.dot(d.du) - f * off.dot(d.dv),
                           e * off.dot(d.dv) - f * off.dot(d.du)) *
                          (1.0 / both);
            const auto next = spline.continued(uv.x, uv.y);
            if (!next) break;
            d = *next;
        }
        return d;
    }

    static std::string at(const std::string& what, double by, const Vec3& p) {
        std::array<char, 120> text{};
        std::snprintf(text.data(), text.size(), " by %.2g at (%.17g, %.17g, %.17g)", by, p.x, p.y,
                      p.z);
        return what + text.data();
    }

    std::string wrongIn(const model::exact::FaceDomain& was, const model::exact::FaceDomain& is,
                        const Faces& now) const {
        const geo::Surface& old = *was.face->exactSurface;
        const geo::Surface& surface = *is.face->exactSurface;
        const bool leans = m_sides.count(was.face) != 0;
        // One that is a fillet may have been made again, with its radius, instead.
        const bool isMadeAgain = was.face->topoId.tag().find("/fillet/") != std::string::npos &&
                                 model::exact::rolledRadius(was, m_tolerance).has_value();
        const double near = 5.0 * m_tolerance.linear;
        constexpr double kFacing = 2e-6;
        bool isElsewhere = false;
        for (const Vec2& uv : placesOf(is)) {
            const Vec3 p = surface.evaluate(uv.x, uv.y);
            const Vec3 out = outAt(is, uv);
            if (!(out.length() > 0.5)) continue;  // a tip
            Vec3 from = p;
            Vec3 faced = out;
            if (leans) {
                // Its outline there has moved out by one distance: the way out across the pull is
                // what it was, and it is as much more up the pull as the side leaned out.
                const double up = out.dot(m_asked.pull);
                const Vec3 flat = out - m_asked.pull * up;
                const Vec3 across = flat / flat.length();
                from = p - across * (m_asked.heightOf(p) * m_asked.rate);
                faced = across + m_asked.pull * (up / flat.length() + m_asked.rate);
                faced = faced / faced.length();
            }
            const geo::SurfaceDerivatives d = nearestOf(old, from);
            if (const double off = d.point.distanceTo(from); off > near) {
                isElsewhere = true;
                if (leans && !isMadeAgain) return at(" is off where it leans to", off, p);
                break;
            }
            if (!(d.du.length() > 1e-3 * m_part.bounds.diagonal())) continue;  // by a tip
            Vec3 before = d.du.cross(d.dv);
            before = before * ((was.face->reversed ? -1.0 : 1.0) / before.length());
            // Past the tip that a cone had it goes on to the one it has, inside out.
            if (old.kind() == geo::SurfaceKind::Cone && before.dot(faced) < 0.0) {
                before = before * -1.0;
            }
            if (before.distanceTo(faced) > kFacing) {
                isElsewhere = true;  // a round may go through where it was
                if (leans && !isMadeAgain) {
                    return at(" faces another way", before.distanceTo(faced), p);
                }
                break;
            }
            // It cannot be far from where it was, but where its border is that of a flat angle or a
            // sharp one.
            const double most = 100.0 * m_farthest * std::abs(m_asked.rate) + near;
            if (const double far = farFrom(was, from); far > most) {
                return at(" is far from where it was", far, p);
            }
        }
        if (!isElsewhere) return "";
        // It has moved: it has to be a round, of the radius it had, on what is beside it now.
        const std::optional<double> radius = model::exact::rolledRadius(is, m_tolerance);
        if (!radius) return " is not where it was, and is no round";
        const std::string before = offTheBall(was, *radius, m_faces, false);
        if (!before.empty()) return ": the round it was " + before;
        const std::string after = offTheBall(is, *radius, now, true);
        return after.empty() ? "" : ": the round it is " + after;
    }

    /// Why a ball of @p radius does not leave @p face as it goes along, touching the faces that go
    /// over into it, which are among @p all; empty where it does. Where these are @p drafted, it is
    /// to touch what they were, leant, and not only what they go on as past their ends.
    std::string offTheBall(const model::exact::FaceDomain& face, double radius, const Faces& all,
                           bool drafted) const {
        std::set<const model::exact::FaceDomain*> beside;
        for (const auto& ring : face.rings) {
            for (const topo::HalfEdge* h : ring) {
                if (h->twin->face == face.face || !isSmooth(*h->edge)) continue;
                const model::exact::FaceDomain* other = all.at(h->twin->face->topoId.tag());
                // Beside another round, but one that it goes along, it touches nothing.
                if (model::exact::rolledRadius(*other, m_tolerance) &&
                    !model::exact::wentAlong(*h, radius)) {
                    continue;
                }
                beside.insert(other);
            }
        }
        for (const Vec2& uv : placesOf(face)) {
            const Vec3 p = face.face->exactSurface->evaluate(uv.x, uv.y);
            const Vec3 centre = p - outAt(face, uv) * radius;
            for (const model::exact::FaceDomain* other : beside) {
                const std::string name = other->face->topoId.tag();
                const geo::SurfaceDerivatives on = nearestOf(*other->face->exactSurface, centre);
                const double near = 20.0 * m_tolerance.linear;
                const double off = on.point.distanceTo(centre) - std::abs(radius);
                if (std::abs(off) > near) return at("does not touch " + name, off, p);
                const model::exact::FaceDomain& was = *m_faces.at(name);
                if (!drafted || m_sides.count(was.face) == 0) continue;
                const Vec3 out = (centre - on.point) / on.point.distanceTo(centre);
                const Vec3 flat = out - m_asked.pull * out.dot(m_asked.pull);
                const Vec3 across =
                    flat / flat.length() *
                    (out.dot(on.du.cross(on.dv)) * (other->face->reversed ? -1.0 : 1.0) < 0.0
                         ? -1.0
                         : 1.0);
                const Vec3 from = on.point - across * (m_asked.heightOf(on.point) * m_asked.rate);
                const double away = nearestOf(*was.face->exactSurface, from).point.distanceTo(from);
                if (away > near) return at("goes along no such " + name, away, p);
            }
        }
        return "";
    }
};

/// A draft of @p part by up to 15 degrees either way, along an axis or one of its edges, about a
/// plane somewhere in it or at an end.
inline AskedDraft randomDraft(const topo::Solid& part, unsigned seed) {
    std::mt19937 rng(seed);
    AskedDraft asked;
    std::vector<Vec3> ways = {Vec3::UnitX, Vec3::UnitY, Vec3::UnitZ};
    std::vector<Vec3> corners;
    for (const topo::Edge& edge : part.edges()) {
        if (!edge.alive || edge.exactCurve == nullptr) continue;
        const Vec3 from = edge.exactCurve->evaluate(edge.curveStart);
        const Vec3 to = edge.exactCurve->evaluate(edge.curveEnd);
        corners.push_back(from);
        if (edge.exactCurve->kind() == geo::CurveKind::Line) {
            ways.push_back((to - from) / (to - from).length());
        }
    }
    asked.pull = ways[rng() % ways.size()];
    if (rng() % 2 == 0) asked.pull = asked.pull * -1.0;
    asked.neutral = corners[rng() % corners.size()];
    if (rng() % 2 == 0) {
        const Vec3 other = corners[rng() % corners.size()];
        asked.neutral =
            asked.neutral + (other - asked.neutral) * boolean_cases::uniform(rng, 0.0, 1.0);
    }
    const double angle = std::pow(10.0, boolean_cases::uniform(rng, -1.0, 1.18));
    const double way = rng() % 2 == 0 ? 1.0 : -1.0;
    asked.rate = way * std::tan(angle * math::kPi / 180.0);
    return asked;
}

}  // namespace hz::blend_cases
