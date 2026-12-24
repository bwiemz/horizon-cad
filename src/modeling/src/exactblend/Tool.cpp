#include "Tool.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <sstream>
#include <utility>

#include "../exactboolean/Probe.h"
#include "Body.h"
#include "End.h"
#include "Roll.h"
#include "horizon/geometry/surfaces/SignedDistance.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace hz::model::exact {

using math::Vec2;
using math::Vec3;

namespace {

/// Places looked at along a stretch to see that it stays on its face.
constexpr int kLooks = 16;
/// The digits of a length in what is said to a person: a radius a hair too large is told from the
/// largest there can be.
constexpr int kDigits = 10;
/// How far a blend is from the edge at least, in tolerances: less is no change.
constexpr double kLeast = 2.0;

/// One edge's blend, but for what joins it to others.
struct Strip {
    Rolled rolled;
    std::array<End, 2> ends;  ///< none for an edge that closes
    std::string problem;
    bool tooLarge = false;  ///< whether a smaller ball may fit
};

std::string said(double length) {
    std::ostringstream out;
    out.precision(kDigits);
    out << length;
    return out.str();
}

class Maker {
public:
    Maker(const Operand& part, const Group& group, const std::string& feature,
          const math::ModelTolerance& tolerance)
        : m_part(part),
          m_group(group),
          m_feature(feature),
          m_tolerance(tolerance),
          m_reach(2.0 * part.bounds.diagonal()) {}

    Tool made() {
        Tool tool;
        if (m_group.edges.size() != 1) {
            tool.problem = "fillets that meet at a corner are not supported yet";
            return tool;
        }
        const Taken& one = m_group.edges.front();
        Strip strip = stripOf(one, one.radius);
        if (strip.problem.empty()) finish(one, strip);
        if (!strip.problem.empty()) {
            tool.problem = why(one, strip);
            return tool;
        }
        tool.convex = strip.rolled.convex;
        Body body(!tool.convex);
        const std::string name = m_feature + "/fillet/" + one.edge().topoId.tag();
        tool.blends.push_back(name);
        put(body, one, strip, name);
        tool.body = body.made(m_tolerance, tool.problem);
        if (tool.body == nullptr) {
            tool.problem = "the fillet of the edge " + nameOf(one.edge()) +
                           " is not a sound body: " + tool.problem;
        } else if (!touches(*tool.body, name, one.radius)) {
            tool.body = nullptr;
            tool.problem = "the fillet of the edge " + nameOf(one.edge()) +
                           " would not touch its faces smoothly";
        }
        return tool;
    }

private:
    const FaceDomain& domainOf(const topo::Face& face) const {
        return *std::find_if(m_part.faces.begin(), m_part.faces.end(),
                             [&](const FaceDomain& each) { return each.face == &face; });
    }

    // --- One edge's blend

    /// The blend of @p one with a ball of @p radius, as far as what makes it fit or not.
    Strip stripOf(const Taken& one, double radius) const {
        Strip strip;
        const auto fails = [&strip](std::string why, bool tooLarge) {
            strip.problem = std::move(why);
            strip.tooLarge = tooLarge;
            return std::move(strip);
        };
        strip.rolled = roll(*one.along, radius, m_tolerance);
        if (!strip.rolled.problem.empty()) {
            return fails(strip.rolled.problem, strip.rolled.largest > 0.0);
        }
        const topo::Edge& edge = one.edge();
        const Vec3 on = edge.exactCurve->evaluate(0.5 * (edge.curveStart + edge.curveEnd));
        const auto off = geo::signedDistance(*strip.rolled.surface, on);
        if (off && std::abs(*off) <= kLeast * m_tolerance.linear) {
            return fails("it would change less of the part than can be told", false);
        }
        const bool open = one.along->origin != one.along->twin->origin;
        std::array<Line, 2>& touches = strip.rolled.touches;
        if (open) {
            for (const bool atStart : {true, false}) {
                End& end = strip.ends[atStart ? 0 : 1];
                end = endOf(*one.along, atStart, strip.rolled, m_reach, m_tolerance);
                if (!end.problem.empty()) return fails(end.problem, end.tooLarge);
            }
            for (const std::size_t i : {0u, 1u}) {
                Line& touch = touches[i];
                if (touch.curve == nullptr) continue;
                touch.from = strip.ends[0].stop[i];
                touch.to = strip.ends[1].stop[i];
                const double speed = touch.curve->derivatives(touch.from).d1.length();
                if (!((touch.to - touch.from) * speed > m_tolerance.linear)) {
                    return fails("the edge is too short for it", true);
                }
            }
        }
        const std::array<const topo::Face*, 2> faces = {one.along->face, one.along->twin->face};
        for (const std::size_t i : {0u, 1u}) {
            const FaceDomain& face = domainOf(*faces[i]);
            bool stays = staysOn(face, touches[i], m_tolerance);
            if (open) {
                for (const End& end : strip.ends) {
                    const Stretch& run = end.side[i];
                    stays =
                        stays && (!end.beyond[i] ||
                                  staysOn(face, {run.curve, run.from, run.to, {}}, m_tolerance));
                }
            }
            if (!stays) return fails("it would run over the edge of " + nameOf(*faces[i]), true);
        }
        return strip;
    }

    /// What costs more to find, once it is known to fit.
    void finish(const Taken& one, Strip& strip) const {
        if (one.along->origin == one.along->twin->origin) return;
        for (End& end : strip.ends) {
            crossAt(end, strip.rolled, m_reach, m_tolerance);
            if (end.problem.empty()) continue;
            strip.problem = end.problem;
            strip.tooLarge = false;
            return;
        }
    }

    /// What is said of @p one that cannot be blended as @p strip has it.
    std::string why(const Taken& one, const Strip& strip) const {
        std::string text = "the edge " + nameOf(one.edge()) + " cannot be rounded by " +
                           said(one.radius) + ": " + strip.problem;
        if (!strip.tooLarge) return text;
        const auto fits = [&](double r) { return stripOf(one, r).problem.empty(); };
        const double most = largestThat(fits, one.radius);
        if (!(most > 0.0)) return text;
        return text + "; it can be at most " + said(shortOf(most, fits));
    }

    /// @p most as a person would say it: as it is where that is a round number, else a little less
    /// in four digits, so that it does not leave a face a width too small to tell.
    template <class Fits>
    double shortOf(double most, const Fits& fits) const {
        const auto unitOf = [&](int digits) {
            return std::pow(10.0, std::floor(std::log10(most)) - digits + 1);
        };
        const double round = std::round(most / unitOf(3)) * unitOf(3);
        if (std::abs(round - most) <= 2.0 * m_tolerance.linear && fits(round)) return round;
        const double less = std::floor((most - 100.0 * m_tolerance.linear) / unitOf(4)) * unitOf(4);
        return less > 0.0 ? less : most;
    }

    /// Whether the blend @p name of @p body faces against the sides it touches all along them, as a
    /// ball does the planes it lies on.
    bool touches(const topo::Solid& body, const std::string& name, double radius) const {
        const double angle = std::max(kSmooth, 0.1 * m_tolerance.linear / radius);
        const auto out = [](const topo::HalfEdge& h, double part) {
            const Vec2 uv =
                h.pcurve->evaluate(h.pcurveStart + (h.pcurveEnd - h.pcurveStart) * part);
            return h.face->exactSurface->normal(uv.x, uv.y) * (h.face->reversed ? -1.0 : 1.0);
        };
        const std::string side = name + kOnPart;
        for (const topo::Edge& edge : body.edges()) {
            if (!edge.alive) continue;
            const topo::HalfEdge* h = edge.halfEdge;
            if (h->face->topoId.tag() != name) h = h->twin;
            if (h->face->topoId.tag() != name || h->twin->face->topoId.tag().rfind(side, 0) != 0) {
                continue;
            }
            for (int i = 0; i <= kLooks; ++i) {
                const double part = static_cast<double>(i) / kLooks;
                if ((out(*h, part) + out(*h->twin, 1.0 - part)).length() > angle) return false;
            }
        }
        return true;
    }

    // --- The body

    /// Puts @p strip into @p body with the loops an edge that sticks out has.
    void put(Body& body, const Taken& one, const Strip& strip, const std::string& name) const {
        using Way = Body::Way;
        const topo::Edge& edge = one.edge();
        const bool own = one.along == edge.halfEdge;
        const Stretch course{edge.exactCurve, own ? edge.curveStart : edge.curveEnd,
                             own ? edge.curveEnd : edge.curveStart, edge.tolerance};
        const std::array<const topo::Face*, 2> faces = {one.along->face, one.along->twin->face};
        const bool closed = one.along->origin == one.along->twin->origin;
        const std::array<Line, 2>& touches = strip.rolled.touches;

        // The corners: the edge's own, and those of the two lines, at the start and at the end.
        const topo::Vertex& start = *one.along->origin;
        const topo::Vertex& finish = *one.along->twin->origin;
        const int from = body.corner(start.point, start.tolerance);
        const int to = closed ? from : body.corner(finish.point, finish.tolerance);
        const Way middle{body.edge(course, from, to), true};
        std::array<std::array<int, 2>, 2> at{};  // [line][start or end]
        std::array<std::optional<Way>, 2> line;
        for (const std::size_t i : {0u, 1u}) {
            const Line& touch = touches[i];
            if (touch.curve == nullptr) {
                if (!closed) at[i][0] = at[i][1] = body.corner(touch.point);
                continue;
            }
            const auto place = [&](double t, std::size_t e) {
                const double off = closed ? 0.0 : strip.ends[e].across.tolerance;
                return body.corner(touch.curve->evaluate(t), off);
            };
            at[i][0] = place(touch.from, 0);
            at[i][1] = closed ? at[i][0] : place(touch.to, 1);
            line[i] =
                Way{body.edge({touch.curve, touch.from, touch.to, 0.0}, at[i][0], at[i][1]), true};
        }

        const std::array<int, 2> side = {
            body.face(faces[0]->exactSurface, faces[0]->reversed == strip.rolled.convex,
                      name + kOnPart + "0"),
            body.face(faces[1]->exactSurface, faces[1]->reversed == strip.rolled.convex,
                      name + kOnPart + "1")};
        const int blend = body.face(strip.rolled.surface, true, name);
        if (closed) {
            body.loop(side[0], {middle});
            body.loop(side[1], {middle.back()});
            if (const std::optional<Way>& left = line[0]) {
                body.loop(side[0], {left->back()});
                body.loop(blend, {*left});
            }
            if (const std::optional<Way>& right = line[1]) {
                body.loop(side[1], {*right});
                body.loop(blend, {right->back()});
            }
            return;
        }
        std::array<std::array<Way, 2>, 2> out{};  // from the edge's corner to each line's, by end
        std::array<Way, 2> across{};              // from the left line to the right, by end
        for (const std::size_t e : {0u, 1u}) {
            const End& end = strip.ends[e];
            for (const std::size_t i : {0u, 1u}) {
                out[e][i] = {body.edge(end.side[i], e == 0 ? from : to, at[i][e]), true};
            }
            across[e] = {body.edge(end.across, at[0][e], at[1][e]), true};
            const int cap =
                body.face(end.face->exactSurface, end.reversed, name + kAtEnd + std::to_string(e));
            if (e == 0) {
                body.loop(cap, {out[e][0], across[e], out[e][1].back()});
            } else {
                body.loop(cap, {out[e][1], across[e].back(), out[e][0].back()});
            }
        }
        const auto round = [&](int face, std::initializer_list<std::optional<Way>> ways) {
            std::vector<Way> loop;
            for (const std::optional<Way>& way : ways) {
                if (way) loop.push_back(*way);
            }
            body.loop(face, std::move(loop));
        };
        const auto turned = [](const std::optional<Way>& way) {
            return way ? std::optional<Way>(way->back()) : std::nullopt;
        };
        round(side[0], {middle, out[1][0], turned(line[0]), out[0][0].back()});
        round(side[1], {middle.back(), out[0][1], line[1], out[1][1].back()});
        round(blend, {line[0], across[1], turned(line[1]), across[0].back()});
    }

    const Operand& m_part;
    const Group& m_group;
    const std::string& m_feature;
    const math::ModelTolerance& m_tolerance;
    double m_reach;
};

}  // namespace

Tool toolOf(const Operand& part, const Group& group, const std::string& feature,
            const math::ModelTolerance& tolerance) {
    return Maker(part, group, feature, tolerance).made();
}

}  // namespace hz::model::exact
