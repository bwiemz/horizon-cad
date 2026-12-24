#include "Tool.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <map>
#include <optional>
#include <set>
#include <sstream>
#include <utility>

#include "../exactboolean/Probe.h"
#include "Band.h"
#include "Body.h"
#include "End.h"
#include "Roll.h"
#include "Strike.h"
#include "horizon/geometry/surfaces/SignedDistance.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactBoolean.h"

namespace hz::model::exact {

using math::Vec2;
using math::Vec3;

namespace {

/// Places looked at along a stretch to see that it stays on its face.
constexpr int kLooks = 16;
/// How often, and to what part of it, a size that is to be said is made less until it fits.
constexpr int kTries = 40;
constexpr double kLess = 0.999;
/// The digits of a length in what is said to a person: a radius a hair too large is told from the
/// largest there can be.
constexpr int kDigits = 10;
/// How far a blend is from the edge at least, in tolerances: less is no change.
constexpr double kLeast = 2.0;

/// One edge's blend, but for what joins it to others.
struct Strip {
    Band band;
    std::array<End, 2> ends;  ///< none for an edge that closes
    std::string problem;
    bool tooLarge = false;  ///< whether a smaller one may fit
};

std::string lengthSaid(double length) {
    std::ostringstream out;
    out.precision(kDigits);
    out << length;
    return out.str();
}

class Maker {
public:
    Maker(const Operand& part, BlendKind kind, const std::string& feature,
          const math::ModelTolerance& tolerance)
        : m_part(part),
          m_round(kind == BlendKind::Fillet),
          m_named(feature + (m_round ? "/fillet/" : "/chamfer/")),
          m_tolerance(tolerance),
          m_reach(2.0 * part.bounds.diagonal()) {}

    Tools of(const Group& group) const {
        Tools tools;
        tools.problem = notYet(group);
        std::vector<Alone> alone;
        for (const Taken& one : group.edges) {
            if (!tools.problem.empty()) return tools;
            alone.push_back(made(one, tools.problem));
        }
        if (!tools.problem.empty()) return tools;
        tools.problem = clash(group, alone);
        // Each with one it touches: two that do not are no one body.
        for (std::size_t first = 0; first < alone.size(); ++first) {
            if (alone[first].body == nullptr) continue;
            Tool tool;
            tool.convex = alone[first].convex;
            std::set<const topo::Vertex*> corners;
            std::optional<std::size_t> next = first;
            while (next && tools.problem.empty()) {
                const Taken& one = group.edges[*next];
                corners.insert({one.along->origin, one.along->twin->origin});
                join(tool, std::move(alone[*next]), one, tools.problem);
                next.reset();
                for (std::size_t i = first; i < alone.size() && !next; ++i) {
                    const topo::HalfEdge& along = *group.edges[i].along;
                    const bool meets =
                        corners.count(along.origin) != 0 || corners.count(along.twin->origin) != 0;
                    if (alone[i].body != nullptr && alone[i].convex == tool.convex && meets) {
                        next = i;
                    }
                }
            }
            if (!tools.problem.empty()) return tools;
            tools.all.push_back(std::move(tool));
        }
        return tools;
    }

private:
    /// One edge's tool, as if it were alone.
    struct Alone {
        std::unique_ptr<topo::Solid> body;
        bool convex = false;
        std::string name;                  ///< of the blend
        std::array<bool, 2> wrapped = {};  ///< whether the part goes on round its start, its end
    };

    /// What of @p group is still to come.
    std::string notYet(const Group& group) const {
        if (group.edges.size() == 1) return {};
        if (m_round) return "fillets that meet at a corner are not supported yet";
        for (const Taken& one : group.edges) {
            if (carriesOn(*one.along) != nullptr || carriesOn(*one.along->twin) != nullptr) {
                return "chamfers along edges that carry on from one another are not supported yet";
            }
        }
        return {};
    }

    /// Why those of @p alone that share a corner cannot run on there until they cut one another.
    static std::string clash(const Group& group, const std::vector<Alone>& alone) {
        struct Seen {
            std::size_t count = 0;
            bool convex = false, wrapped = false;
        };
        std::map<const topo::Vertex*, Seen> corners;
        for (std::size_t i = 0; i < alone.size(); ++i) {
            const topo::HalfEdge& along = *group.edges[i].along;
            if (along.origin == along.twin->origin) continue;
            for (const std::size_t e : {0u, 1u}) {
                Seen& seen = corners[e == 0 ? along.origin : along.twin->origin];
                if (seen.count++ == 0) seen.convex = alone[i].convex;
                seen.wrapped = seen.wrapped || alone[i].wrapped[e];
                const std::string edge = "the edge " + nameOf(group.edges[i].edge());
                if (seen.convex != alone[i].convex) {
                    return edge +
                           " meets another at a corner where one of them sticks out and one"
                           " does not, which is not supported yet";
                }
                if (seen.count > 1 && seen.wrapped) {
                    return edge +
                           " meets another at a corner that the part goes round, which is"
                           " not supported yet";
                }
            }
        }
        return {};
    }

    Alone made(const Taken& one, std::string& problem) const {
        Alone alone;
        Strip strip = stripOf(one, one.size);
        if (strip.problem.empty()) finish(one, strip);
        if (!strip.problem.empty()) {
            problem = why(one, strip);
            return alone;
        }
        alone.convex = strip.band.convex;
        for (const std::size_t e : {0u, 1u}) {
            alone.wrapped[e] = strip.ends[e].beyond[0] || strip.ends[e].beyond[1];
        }
        alone.name = m_named + one.edge().topoId.tag();
        Body body(!alone.convex);
        put(body, one, strip, alone.name);
        const std::string what = std::string("the ") + (m_round ? "fillet" : "chamfer") +
                                 " of the edge " + nameOf(one.edge());
        alone.body = body.made(m_tolerance, problem);
        if (alone.body == nullptr) {
            problem = what + " is not a sound body: " + problem;
        } else if (m_round && !touches(*alone.body, alone.name, one.size[0])) {
            problem = what + " would not touch its faces smoothly";
        }
        return alone;
    }

    /// Joins @p alone, the blend of @p one, to @p tool.
    static void join(Tool& tool, Alone alone, const Taken& one, std::string& problem) {
        tool.blends.push_back(alone.name);
        if (tool.body == nullptr) {
            tool.body = std::move(alone.body);
            return;
        }
        BooleanResult both = combine(*tool.body, *alone.body, BooleanType::Union);
        if (both.outcome != BooleanOutcome::Made || both.bodies.size() != 1) {
            problem = "the blend of the edge " + nameOf(one.edge()) +
                      " could not be joined to those it meets" +
                      (both.reason.empty() ? std::string() : ": " + both.reason);
            return;
        }
        tool.body = std::move(both.bodies.front());
        for (const std::string& name : tool.blends) {
            const auto left = std::count_if(
                tool.body->faces().begin(), tool.body->faces().end(),
                [&](const topo::Face& face) { return face.alive && face.topoId.tag() == name; });
            if (left != 1) {
                problem = name + " would be cut away, or in two, by the others it meets";
                return;
            }
        }
    }

    const FaceDomain& domainOf(const topo::Face& face) const {
        return *std::find_if(m_part.faces.begin(), m_part.faces.end(),
                             [&](const FaceDomain& each) { return each.face == &face; });
    }

    // --- One edge's blend

    /// The blend of @p one of that @p size, as far as what makes it fit or not.
    Strip stripOf(const Taken& one, const Sizes& size) const {
        Strip strip;
        const auto fails = [&strip](std::string why, bool tooLarge) {
            strip.problem = std::move(why);
            strip.tooLarge = tooLarge;
            return std::move(strip);
        };
        strip.band = m_round ? roll(*one.along, size[0], m_tolerance)
                             : strike(*one.along, size, m_tolerance);
        if (!strip.band.problem.empty()) {
            return fails(strip.band.problem, strip.band.largest > 0.0);
        }
        const topo::Edge& edge = one.edge();
        const Vec3 on = edge.exactCurve->evaluate(0.5 * (edge.curveStart + edge.curveEnd));
        const auto off = geo::signedDistance(*strip.band.surface, on);
        if (off && std::abs(*off) <= kLeast * m_tolerance.linear) {
            return fails("it would change less of the part than can be told", false);
        }
        const bool open = one.along->origin != one.along->twin->origin;
        std::array<Line, 2>& touches = strip.band.touches;
        if (open) {
            for (const bool atStart : {true, false}) {
                End& end = strip.ends[atStart ? 0 : 1];
                end = endOf(*one.along, atStart, strip.band, m_reach, m_tolerance);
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
            crossAt(end, strip.band, m_reach, m_tolerance);
            if (end.problem.empty()) continue;
            strip.problem = end.problem;
            strip.tooLarge = false;
            return;
        }
    }

    /// What is said of @p one that cannot be blended as @p strip has it.
    std::string why(const Taken& one, const Strip& strip) const {
        const bool even = one.size[0] == one.size[1];
        const auto said = [&](const Sizes& size) {
            return lengthSaid(size[0]) + (even ? "" : " and " + lengthSaid(size[1]));
        };
        std::string text = "the edge " + nameOf(one.edge()) + " cannot be " +
                           (m_round ? "rounded" : "bevelled") + " by " + said(one.size) + ": " +
                           strip.problem;
        if (!strip.tooLarge) return text;
        // In the same proportion.
        const auto withLeft = [&](double left) {
            return Sizes{left, one.size[1] * (left / one.size[0])};
        };
        const auto fits = [&](const Sizes& size) { return stripOf(one, size).problem.empty(); };
        const double most =
            largestThat([&](double left) { return fits(withLeft(left)); }, one.size[0]);
        if (!(most > 0.0)) return text;
        double left = shortOf(most, [&](double each) { return fits(withLeft(each)); });
        for (int i = 0; i < kTries; ++i) {
            // Said in few digits the proportion is another, which may not fit where that did.
            const Sizes size = {left, even ? left : shorter(withLeft(left)[1])};
            if (fits(size)) return text + "; it can be at most " + said(size);
            left = shorter(left * kLess);
        }
        return text;
    }

    /// @p length to @p digits, no more than it is.
    static double shorter(double length, int digits = 4) {
        const double unit = std::pow(10.0, std::floor(std::log10(length)) - digits + 1);
        return std::floor(length / unit) * unit;
    }

    /// @p most as a person would say it: as it is where that is a round number, else a little less
    /// in four digits, so that it does not leave a face a width too small to tell.
    template <class Fits>
    double shortOf(double most, const Fits& fits) const {
        const double unit = std::pow(10.0, std::floor(std::log10(most)) - 2);
        const double round = std::round(most / unit) * unit;
        if (std::abs(round - most) <= 2.0 * m_tolerance.linear && fits(round)) return round;
        const double less = most - 100.0 * m_tolerance.linear;
        return less > 0.0 ? shorter(less) : most;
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
        const std::array<Line, 2>& touches = strip.band.touches;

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
            body.face(faces[0]->exactSurface, faces[0]->reversed == strip.band.convex,
                      name + kOnPart + "0"),
            body.face(faces[1]->exactSurface, faces[1]->reversed == strip.band.convex,
                      name + kOnPart + "1")};
        const int blend = body.face(strip.band.surface, strip.band.facesEdge, name);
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
    bool m_round;
    std::string m_named;  // what the blends' names start with
    const math::ModelTolerance& m_tolerance;
    double m_reach;
};

}  // namespace

Tools toolsOf(const Operand& part, const Group& group, BlendKind kind, const std::string& feature,
              const math::ModelTolerance& tolerance) {
    return Maker(part, kind, feature, tolerance).of(group);
}

}  // namespace hz::model::exact
