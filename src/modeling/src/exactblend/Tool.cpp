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
#include <vector>

#include "../exactboolean/Extents.h"
#include "../exactboolean/Probe.h"
#include "Band.h"
#include "Body.h"
#include "Chain.h"
#include "End.h"
#include "Roll.h"
#include "Strike.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/geometry/surfaces/SignedDistance.h"
#include "horizon/math/BoundingBox.h"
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

/// The blend of a chain of edges, but for what joins it to others.
struct Strip {
    std::vector<Band> bands;  ///< of each edge
    /// Where each edge's starts, and for a chain that does not close where the last one's ends.
    std::vector<End> ends;
    std::string problem;
    std::size_t at = 0;     ///< the edge that has it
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
        const std::vector<Chain> chains = chainsOf(group);
        if (m_round && chains.size() > 1) {
            tools.problem = "fillets that meet at a corner are not supported yet";
        }
        std::vector<Alone> alone;
        for (const Chain& chain : chains) {
            if (tools.problem.empty()) tools.problem = comesBack(chain);
            if (!tools.problem.empty()) return tools;
            alone.push_back(made(chain, tools.problem));
        }
        if (!tools.problem.empty()) return tools;
        tools.problem = clash(chains, alone);
        // Each with one it touches: two that do not are no one body.
        for (std::size_t first = 0; first < alone.size(); ++first) {
            if (alone[first].body == nullptr) continue;
            Tool tool;
            tool.convex = alone[first].convex;
            std::set<const topo::Vertex*> corners;
            std::optional<std::size_t> next = first;
            while (next && tools.problem.empty()) {
                const Chain& chain = chains[*next];
                corners.insert({chain.start(), chain.end()});
                join(tool, std::move(alone[*next]), chain, tools.problem);
                next.reset();
                for (std::size_t i = first; i < alone.size() && !next; ++i) {
                    const bool meets = corners.count(chains[i].start()) != 0 ||
                                       corners.count(chains[i].end()) != 0;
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
    /// One chain's tool, as if it were alone.
    struct Alone {
        std::unique_ptr<topo::Solid> body;
        bool convex = false;
        std::vector<std::string> names;    ///< of its blends
        std::array<bool, 2> wrapped = {};  ///< whether the part goes on round its start, its end
    };

    /// Why @p chain has no blend that ends at its two ends, where they are one corner.
    static std::string comesBack(const Chain& chain) {
        if (chain.closes || chain.start() != chain.end()) return {};
        const std::string edge = "the edge " + nameOf(chain.edges.front().edge());
        return edge +
               (chain.edges.size() == 1 ? " comes" : " and those that carry on from it come") +
               " back to where it starts at a corner, which is not supported yet";
    }

    /// Why those of @p alone that share a corner cannot run on there until they cut one another.
    static std::string clash(const std::vector<Chain>& chains, const std::vector<Alone>& alone) {
        struct Seen {
            std::size_t count = 0;
            bool convex = false, wrapped = false, within = false;
        };
        std::map<const topo::Vertex*, Seen> corners;
        for (std::size_t i = 0; i < alone.size(); ++i) {
            const Chain& chain = chains[i];
            for (std::size_t k = 0; k <= chain.edges.size(); ++k) {
                const bool last = k == chain.edges.size();
                if (last && chain.closes) break;
                const Taken& one = chain.edges[last ? k - 1 : k];
                const bool within = chain.closes || (k > 0 && !last);
                Seen& seen = corners[last ? chain.end() : one.along->origin];
                if (seen.count++ == 0) seen.convex = alone[i].convex;
                seen.within = seen.within || within;
                seen.wrapped = seen.wrapped || (!within && alone[i].wrapped[last ? 1 : 0]);
                if (seen.count == 1) continue;
                const std::string edge = "the edge " + nameOf(one.edge());
                if (seen.within) {
                    return edge +
                           " meets another at a corner where one of them carries on, which is"
                           " not supported yet";
                }
                if (seen.convex != alone[i].convex) {
                    return edge +
                           " meets another at a corner where one of them sticks out and one"
                           " does not, which is not supported yet";
                }
                if (seen.wrapped) {
                    return edge +
                           " meets another at a corner that the part goes round, which is"
                           " not supported yet";
                }
            }
        }
        return {};
    }

    Alone made(const Chain& chain, std::string& problem) const {
        Alone alone;
        const Sizes& size = chain.edges.front().size;
        Strip strip = stripOf(chain, size);
        if (strip.problem.empty()) finish(chain, strip);
        if (!strip.problem.empty()) {
            problem = why(chain, strip);
            return alone;
        }
        alone.convex = strip.bands.front().convex;
        if (!chain.closes) {
            for (const std::size_t e : {0u, 1u}) {
                const End& end = e == 0 ? strip.ends.front() : strip.ends.back();
                alone.wrapped[e] = end.beyond[0] || end.beyond[1];
            }
        }
        Body body(!alone.convex);
        put(body, chain, strip, alone.names);
        const std::string what = std::string("the ") + (m_round ? "fillet" : "chamfer") +
                                 " of the edge " + nameOf(chain.edges.front().edge());
        alone.body = body.made(m_tolerance, problem);
        if (alone.body == nullptr) {
            problem = what + " is not a sound body: " + problem;
        } else if (m_round && !touches(*alone.body, alone.names, size[0])) {
            problem = what + " would not touch its faces smoothly";
        }
        return alone;
    }

    /// Joins @p alone, the blend of @p chain, to @p tool.
    static void join(Tool& tool, Alone alone, const Chain& chain, std::string& problem) {
        tool.blends.insert(tool.blends.end(), alone.names.begin(), alone.names.end());
        if (tool.body == nullptr) {
            tool.body = std::move(alone.body);
            return;
        }
        BooleanResult both = combine(*tool.body, *alone.body, BooleanType::Union);
        if (both.outcome != BooleanOutcome::Made || both.bodies.size() != 1) {
            problem = "the blend of the edge " + nameOf(chain.edges.front().edge()) +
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

    // ---- One chain's blend

    /// The blend of @p chain of that @p size, as far as what makes it fit or not.
    Strip stripOf(const Chain& chain, const Sizes& size) const {
        Strip strip;
        const auto fails = [&strip](std::size_t at, std::string why, bool tooLarge) {
            strip.problem = std::move(why);
            strip.at = at;
            strip.tooLarge = tooLarge;
            return std::move(strip);
        };
        const std::vector<Taken>& edges = chain.edges;
        const std::size_t count = edges.size();
        for (std::size_t k = 0; k < count; ++k) {
            strip.bands.push_back(m_round ? roll(*edges[k].along, size[0], m_tolerance)
                                          : strike(*edges[k].along, size, m_tolerance));
            const Band& band = strip.bands.back();
            if (!band.problem.empty()) return fails(k, band.problem, band.largest > 0.0);
            const topo::Edge& edge = edges[k].edge();
            const Vec3 on = edge.exactCurve->evaluate(0.5 * (edge.curveStart + edge.curveEnd));
            const auto off = geo::signedDistance(*band.surface, on);
            if (off && std::abs(*off) <= kLeast * m_tolerance.linear) {
                return fails(k, "it would change less of the part than can be told", false);
            }
        }

        const auto stopsAt = [&](std::size_t k, bool atStart) {
            End end = endOf(*edges[k].along, atStart, strip.bands[k], m_reach, m_tolerance);
            for (const std::size_t i : {0u, 1u}) {
                Line& touch = strip.bands[k].touches[i];
                if (!end.problem.empty() || touch.curve == nullptr) continue;
                (atStart ? touch.from : touch.to) = end.stop[i];
                end.at[i] = touch.curve->evaluate(end.stop[i]);
            }
            return end;
        };
        for (std::size_t k = 0; k < count; ++k) {
            const bool ring = chain.closes && count == 1;
            if (ring) {
                strip.ends.push_back(ringOf(edges[k], strip.bands[k]));
            } else if (k == 0 && !chain.closes) {
                strip.ends.push_back(stopsAt(k, true));
            } else {
                const std::size_t before = k == 0 ? count - 1 : k - 1;
                strip.ends.push_back(jointOf(edges[before], strip.bands[before], edges[k],
                                             strip.bands[k], m_tolerance));
            }
            const End& end = strip.ends.back();
            if (!end.problem.empty()) return fails(k, end.problem, end.tooLarge);
        }
        if (!chain.closes) {
            strip.ends.push_back(stopsAt(count - 1, false));
            const End& end = strip.ends.back();
            if (!end.problem.empty()) return fails(count - 1, end.problem, end.tooLarge);
        }

        for (std::size_t k = 0; k < count; ++k) {
            const topo::HalfEdge& along = *edges[k].along;
            const std::array<const topo::Face*, 2> faces = {along.face, along.twin->face};
            for (const std::size_t i : {0u, 1u}) {
                const Line& touch = strip.bands[k].touches[i];
                if (touch.curve != nullptr) {
                    const double speed = touch.curve->derivatives(touch.from).d1.length();
                    if (!((touch.to - touch.from) * speed > m_tolerance.linear)) {
                        return fails(k, "the edge is too short for it", true);
                    }
                }
                const FaceDomain& face = domainOf(*faces[i]);
                bool stays = staysOn(face, touch, m_tolerance);
                const auto runsOn = [&](const End& end) {
                    const Stretch& run = end.side[i];
                    stays =
                        stays && (!end.beyond[i] ||
                                  staysOn(face, {run.curve, run.from, run.to, {}}, m_tolerance));
                };
                if (!chain.closes && k == 0) runsOn(strip.ends.front());
                if (!chain.closes && k + 1 == count) runsOn(strip.ends.back());
                if (!stays) {
                    return fails(k, "it would run over the edge of " + nameOf(*faces[i]), true);
                }
            }
        }
        if (const auto met = meetsItself(chain, strip)) {
            return fails(met->at, "it would run into itself on " + nameOf(*met->face), true);
        }
        return strip;
    }

    /// Where a strip runs into itself: at an edge of its chain, and on a face.
    struct Meeting {
        std::size_t at = 0;
        const topo::Face* face = nullptr;
    };

    /// Where a line that bounds @p strip on a face comes to another one there, but for the one it
    /// goes on in: across a narrow place, or from its one end to its other.
    std::optional<Meeting> meetsItself(const Chain& chain, const Strip& strip) const {
        struct Piece {
            Stretch run;
            math::BoundingBox box;
            Meeting at;
        };
        for (const std::size_t i : {0u, 1u}) {
            std::vector<Piece> row;
            const auto add = [&](const Stretch& run, std::size_t k) {
                if (run.curve == nullptr) return;
                const topo::HalfEdge& along = *chain.edges[k].along;
                const topo::Face* face = i == 0 ? along.face : along.twin->face;
                const math::BoundingBox box = curveBounds(*run.curve, run.from, run.to);
                row.push_back({run, grown(box, m_tolerance.linear), {k, face}});
            };
            const std::size_t count = chain.edges.size();
            if (!chain.closes) add(strip.ends.front().side[i], 0);
            for (std::size_t k = 0; k < count; ++k) {
                const Line& touch = strip.bands[k].touches[i];
                add({touch.curve, touch.from, touch.to, 0.0}, k);
            }
            if (!chain.closes) add(strip.ends.back().side[i], count - 1);
            const auto next = [&](std::size_t a, std::size_t b) {
                return b == a + 1 || (chain.closes && b == 0 && a + 1 == row.size());
            };
            for (std::size_t a = 0; a < row.size(); ++a) {
                for (std::size_t b = a + 1; b < row.size(); ++b) {
                    if (row[a].at.face != row[b].at.face || !row[a].box.intersects(row[b].box)) {
                        continue;
                    }
                    const bool met = next(a, b) || next(b, a)
                                         ? (next(a, b) && foldsBack(row[a].run, row[b].run)) ||
                                               (next(b, a) && foldsBack(row[b].run, row[a].run))
                                         : meet(row[a].run, row[b].run);
                    if (met) return row[b].at;
                }
            }
        }
        return std::nullopt;
    }

    geo::intersect::CurveCurveIntersection between(const Stretch& a, const Stretch& b) const {
        const auto range = [](const Stretch& s) {
            return geo::Interval{std::min(s.from, s.to), std::max(s.from, s.to)};
        };
        return geo::intersect::intersect(*a.curve, range(a), *b.curve, range(b), m_tolerance);
    }

    bool meet(const Stretch& a, const Stretch& b) const {
        const auto met = between(a, b);
        return !met.points.empty() || !met.overlaps.empty();
    }

    /// Whether @p b, which goes on from the end of @p a, goes back along it.
    bool foldsBack(const Stretch& a, const Stretch& b) const {
        const auto heading = [](const Stretch& s, double at) {
            return s.curve->derivatives(at).d1.normalized() * (s.to > s.from ? 1.0 : -1.0);
        };
        const Vec3 in = heading(a, a.to);
        const Vec3 on = heading(b, b.from);
        return in.dot(on) < 0.0 && in.cross(on).length() <= kSmooth &&
               !between(a, b).overlaps.empty();
    }

    /// Where the blend @p band of @p one, a ring, comes round to where it starts.
    static End ringOf(const Taken& one, const Band& band) {
        End end;
        end.corner = one.along->origin;
        for (const std::size_t i : {0u, 1u}) {
            const Line& touch = band.touches[i];
            end.at[i] = touch.curve ? touch.curve->evaluate(touch.from) : touch.point;
        }
        return end;
    }

    /// What costs more to find, once it is known to fit.
    void finish(const Chain& chain, Strip& strip) const {
        if (chain.closes) return;
        for (const bool atStart : {true, false}) {
            End& end = atStart ? strip.ends.front() : strip.ends.back();
            crossAt(end, atStart ? strip.bands.front() : strip.bands.back(), m_reach, m_tolerance);
            if (end.problem.empty()) continue;
            strip.problem = end.problem;
            strip.at = atStart ? 0 : chain.edges.size() - 1;
            strip.tooLarge = false;
            return;
        }
    }

    /// What is said of @p chain, which cannot be blended as @p strip has it.
    std::string why(const Chain& chain, const Strip& strip) const {
        const Sizes& asked = chain.edges.front().size;
        const Taken& one = chain.edges[strip.at];
        const bool even = asked[0] == asked[1];
        const auto said = [&](const Sizes& size) {
            return lengthSaid(size[0]) + (even ? "" : " and " + lengthSaid(size[1]));
        };
        std::string text = "the edge " + nameOf(one.edge()) +
                           (one.followed ? ", which carries on from one that is chosen," : "") +
                           " cannot be " + (m_round ? "rounded" : "bevelled") + " by " +
                           said(asked) + ": " + strip.problem;
        if (!strip.tooLarge) return text;
        // In the same proportion.
        const auto withLeft = [&](double left) {
            return Sizes{left, asked[1] * (left / asked[0])};
        };
        const auto fits = [&](const Sizes& size) { return stripOf(chain, size).problem.empty(); };
        const double most =
            largestThat([&](double left) { return fits(withLeft(left)); }, asked[0]);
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

    /// Whether the blends @p names of @p body face against the sides they touch all along them, as
    /// a ball does the planes it lies on.
    bool touches(const topo::Solid& body, const std::vector<std::string>& names,
                 double radius) const {
        const double angle = std::max(kSmooth, 0.1 * m_tolerance.linear / radius);
        const auto out = [](const topo::HalfEdge& h, double part) {
            const Vec2 uv =
                h.pcurve->evaluate(h.pcurveStart + (h.pcurveEnd - h.pcurveStart) * part);
            return h.face->exactSurface->normal(uv.x, uv.y) * (h.face->reversed ? -1.0 : 1.0);
        };
        const std::set<std::string> blends(names.begin(), names.end());
        const auto isBlend = [&](const topo::HalfEdge& h) {
            return blends.count(h.face->topoId.tag()) != 0;
        };
        const auto isSide = [&](const topo::HalfEdge& h) {
            const std::string& tag = h.face->topoId.tag();
            const std::size_t at = tag.rfind(kOnPart);
            return at != std::string::npos && blends.count(tag.substr(0, at)) != 0;
        };
        for (const topo::Edge& edge : body.edges()) {
            if (!edge.alive) continue;
            const topo::HalfEdge* h = isBlend(*edge.halfEdge) ? edge.halfEdge : edge.halfEdge->twin;
            if (!isBlend(*h) || !isSide(*h->twin)) continue;
            for (int i = 0; i <= kLooks; ++i) {
                const double part = static_cast<double>(i) / kLooks;
                if ((out(*h, part) + out(*h->twin, 1.0 - part)).length() > angle) return false;
            }
        }
        return true;
    }

    // ---- The body

    using Way = Body::Way;
    using Ways = std::vector<std::optional<Way>>;

    /// Puts what lies between two rows of edges into a body: @p onward, one along each edge of the
    /// chain, and @p backward, on its right; @p over runs from the one to the other where each
    /// starts, and where the last one ends. There is a new face, of @p face, wherever something
    /// runs over; where nothing does a single one goes all round.
    template <class FaceOf>
    static void between(Body& body, bool closes, const Ways& onward, const Ways& backward,
                        const Ways& over, const FaceOf& face) {
        const std::size_t count = onward.size();
        const auto there = [&](std::vector<Way>& loop, std::size_t from, std::size_t to) {
            for (std::size_t k = from; k < to; ++k) {
                if (const std::optional<Way>& way = onward[k % count]) loop.push_back(*way);
            }
        };
        const auto back = [&](std::vector<Way>& loop, std::size_t from, std::size_t to) {
            for (std::size_t k = to; k > from; --k) {
                if (const std::optional<Way>& way = backward[(k - 1) % count]) {
                    loop.push_back(way->back());
                }
            }
        };
        std::vector<std::size_t> cuts;
        for (std::size_t k = 0; k < over.size(); ++k) {
            if (over[k]) cuts.push_back(k);
        }
        if (cuts.empty()) {
            const int all = face(0);
            std::array<std::vector<Way>, 2> loops;
            there(loops[0], 0, count);
            back(loops[1], 0, count);
            for (std::vector<Way>& loop : loops) {
                if (!loop.empty()) body.loop(all, std::move(loop));
            }
            return;
        }
        if (closes) cuts.push_back(cuts.front() + count);  // round to the first again
        for (std::size_t c = 0; c + 1 < cuts.size(); ++c) {
            std::vector<Way> loop;
            there(loop, cuts[c], cuts[c + 1]);
            if (const std::optional<Way>& way = over[cuts[c + 1] % over.size()]) {
                loop.push_back(*way);
            }
            back(loop, cuts[c], cuts[c + 1]);
            if (const std::optional<Way>& way = over[cuts[c]]) loop.push_back(way->back());
            body.loop(face(cuts[c]), std::move(loop));
        }
    }

    /// Puts @p strip into @p body with the loops a chain that sticks out has, and the names of its
    /// blends into @p names.
    void put(Body& body, const Chain& chain, const Strip& strip,
             std::vector<std::string>& names) const {
        const std::vector<Taken>& edges = chain.edges;
        const std::size_t count = edges.size();
        const std::size_t places = strip.ends.size();
        const auto named = [&](std::size_t k) { return m_named + edges[k].edge().topoId.tag(); };

        // The corners: the edges' own, and those of the two lines. Two of these are one where the
        // line between them has no length.
        std::vector<int> own;
        own.reserve(places);
        for (const End& end : strip.ends) {
            own.push_back(body.corner(end.corner->point, end.corner->tolerance));
        }
        std::array<std::vector<int>, 2> of = {std::vector<int>(places, -1),
                                              std::vector<int>(places, -1)};
        const auto corner = [&](std::size_t i, std::size_t place) {
            std::size_t first = place % places;
            for (std::size_t step = 0; step < places; ++step) {
                if (first == 0 && !chain.closes) break;
                const std::size_t before = (first + count - 1) % count;
                if (strip.bands[before].touches[i].curve != nullptr) break;
                first = step + 1 < places ? before : 0;
            }
            int& is = of[i][first];
            if (is < 0)
                is = body.corner(strip.ends[first].at[i], strip.ends[first].across.tolerance);
            return is;
        };

        Ways middle;
        std::array<Ways, 2> line;
        for (std::size_t k = 0; k < count; ++k) {
            const topo::Edge& edge = edges[k].edge();
            const bool forward = edges[k].along == edge.halfEdge;
            const Stretch course{edge.exactCurve, forward ? edge.curveStart : edge.curveEnd,
                                 forward ? edge.curveEnd : edge.curveStart, edge.tolerance};
            middle.emplace_back(Way{body.edge(course, own[k], own[(k + 1) % places]), true});
            for (const std::size_t i : {0u, 1u}) {
                const Line& touch = strip.bands[k].touches[i];
                std::optional<Way>& way = line[i].emplace_back();
                if (touch.curve == nullptr) continue;
                way = Way{body.edge({touch.curve, touch.from, touch.to, 0.0}, corner(i, k),
                                    corner(i, k + 1)),
                          true};
            }
        }
        std::array<Ways, 2> out;  // from the edges' corners to each line's
        Ways across;              // from the left line to the right
        for (std::size_t k = 0; k < places; ++k) {
            const End& end = strip.ends[k];
            for (const std::size_t i : {0u, 1u}) {
                std::optional<Way>& way = out[i].emplace_back();
                if (end.side[i].curve == nullptr) continue;
                way = Way{body.edge(end.side[i], own[k], corner(i, k)), true};
            }
            std::optional<Way>& way = across.emplace_back();
            if (end.across.curve == nullptr) continue;
            way = Way{body.edge(end.across, corner(0, k), corner(1, k)), true};
        }

        const auto side = [&](std::size_t i) {
            return [&, i](std::size_t k) {
                const topo::HalfEdge& along = *edges[k].along;
                const topo::Face& face = i == 0 ? *along.face : *along.twin->face;
                return body.face(face.exactSurface, face.reversed == strip.bands[k].convex,
                                 named(k) + kOnPart + std::to_string(i));
            };
        };
        Ways inward;  // from the right line to the edges' corners
        for (const std::optional<Way>& way : out[1]) {
            inward.push_back(way ? std::optional<Way>(way->back()) : std::nullopt);
        }
        between(body, chain.closes, middle, line[0], out[0], side(0));
        between(body, chain.closes, line[1], middle, inward, side(1));
        between(body, chain.closes, line[0], line[1], across, [&](std::size_t k) {
            names.push_back(named(k));
            return body.face(strip.bands[k].surface, strip.bands[k].facesEdge, named(k));
        });
        if (chain.closes) return;
        for (const bool atStart : {true, false}) {
            const std::size_t e = atStart ? 0 : count;
            const End& end = strip.ends[e];
            const int cap =
                body.face(end.face->exactSurface, end.reversed,
                          named(atStart ? 0 : count - 1) + kAtEnd + (atStart ? "0" : "1"));
            std::vector<Way> loop;
            for (const std::optional<Way>& way : {out[0][e], across[e], inward[e]}) {
                if (way) loop.push_back(*way);
            }
            if (!atStart) {
                std::reverse(loop.begin(), loop.end());
                for (Way& way : loop) way = way.back();
            }
            body.loop(cap, std::move(loop));
        }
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
