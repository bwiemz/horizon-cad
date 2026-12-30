#include "Web.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <optional>
#include <utility>

#include "../exactboolean/Extents.h"
#include "../exactboolean/Probe.h"
#include "Body.h"
#include "Changing.h"
#include "Roll.h"
#include "Strike.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/geometry/surfaces/SignedDistance.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/Vec3.h"

namespace hz::model::exact {

using math::Vec3;

namespace {

/// How far a blend is from the edge at least, in tolerances: less is no change.
constexpr double kLeast = 2.0;
constexpr const char* kTooLittle = "it would change less of the part than can be told";
/// Two lines that meet at more than this angle, in radians, do so at one place only, whatever is
/// this many tolerances from it.
constexpr double kAngle = 1e-3;
constexpr double kOneplace = 1e3;
/// Places looked at along a blend's border to see that it is smooth.
constexpr int kLooks = 16;

const topo::Face& faceOf(const Taken& one, std::size_t side) {
    return *(side == 0 ? one.along->face : one.along->twin->face);
}

Web& failed(Web& web, std::size_t at, std::string why, bool tooLarge) {
    web.problem = std::move(why);
    web.at = at;
    web.tooLarge = tooLarge;
    return web;
}

/// Sets that grow together.
class Together {
public:
    explicit Together(std::size_t count) : m_parent(count) {
        std::iota(m_parent.begin(), m_parent.end(), std::size_t{0});
    }
    std::size_t firstOf(std::size_t i) {
        while (m_parent[i] != i) i = m_parent[i] = m_parent[m_parent[i]];
        return i;
    }
    void join(std::size_t i, std::size_t j) {
        i = firstOf(i);
        j = firstOf(j);
        m_parent[std::max(i, j)] = std::min(i, j);
    }

private:
    std::vector<std::size_t> m_parent;
};

/// Which pieces of @p web go over into one another on one surface.
Together onOneSurface(const Web& web) {
    Together one(web.pieces.size());
    std::map<std::pair<std::size_t, std::size_t>, std::size_t> at;
    for (std::size_t p = 0; p < web.pieces.size(); ++p) {
        for (const Web::Piece::Tie& tie : web.pieces[p].ties) at[{tie.corner, tie.ending}] = p;
    }
    for (std::size_t c = 0; c < web.corners.size(); ++c) {
        const std::vector<Corner::Ending>& ends = web.corners[c].ends;
        if (ends.size() == 2 && ends[0].across.empty()) one.join(at[{c, 0}], at[{c, 1}]);
    }
    return one;
}

/// The places of @p web's corners by one count for all: those that a line of no length runs between
/// are one.
struct Places {
    explicit Places(const Web& web) : of(0) {
        std::size_t count = 0;
        for (const Corner& corner : web.corners) {
            first.push_back(count);
            count += corner.places.size();
        }
        of = Together(count);
        for (const Web::Piece& piece : web.pieces) {
            for (const std::size_t i : {0u, 1u}) {
                if (piece.band.touches[i].curve != nullptr) continue;
                const auto at = [&](std::size_t e) {
                    const Web::Piece::Tie& tie = piece.ties[e];
                    return first[tie.corner] + web.corners[tie.corner].ends[tie.ending].at[i];
                };
                of.join(at(0), at(1));
            }
        }
    }
    std::size_t at(std::size_t corner, std::size_t place) {
        return of.firstOf(first[corner] + place);
    }

    std::vector<std::size_t> first;  // of each corner
    Together of;
};

// ---- Whether it fits

/// A stretch that bounds a web on a face of the part, from place to place of its corners.
struct Border {
    Stretch run;
    math::BoundingBox box;
    std::array<std::size_t, 2> ends;  ///< by Places
    std::size_t piece = 0;
};

geo::intersect::CurveCurveIntersection between(const Stretch& a, const Stretch& b,
                                               const math::ModelTolerance& tolerance) {
    const auto range = [](const Stretch& s) {
        return geo::Interval{std::min(s.from, s.to), std::max(s.from, s.to)};
    };
    return geo::intersect::intersect(*a.curve, range(a), *b.curve, range(b), tolerance);
}

/// Which way @p border leaves its end @p e.
Vec3 leaving(const Border& border, std::size_t e) {
    const Stretch run = e == 0 ? border.run : border.run.back();
    return run.curve->derivatives(run.from).d1.normalized() * (run.to > run.from ? 1.0 : -1.0);
}

/// Whether @p a and @p b come to one another but where the one goes on in the other.
bool meet(const Border& a, const Border& b, const math::ModelTolerance& tolerance) {
    if (!a.box.intersects(b.box)) return false;
    std::vector<Vec3> shared;
    bool alongside = false;
    bool apart = true;
    for (const std::size_t i : {0u, 1u}) {
        for (const std::size_t j : {0u, 1u}) {
            if (a.ends[i] != b.ends[j]) continue;
            shared.push_back(i == 0 ? a.run.start() : a.run.end());
            const Vec3 one = leaving(a, i);
            const Vec3 other = leaving(b, j);
            alongside = alongside || (one.dot(other) > 0.0 && one.cross(other).length() <= kSmooth);
            apart = apart && one.cross(other).length() > kAngle;
        }
    }
    if (shared.empty()) {
        const auto met = between(a.run, b.run, tolerance);
        return !met.points.empty() || !met.overlaps.empty();
    }
    // The one goes back along the other, or crosses it once more farther on.
    if (alongside) return !between(a.run, b.run, tolerance).overlaps.empty();
    if (!apart) return false;
    const auto met = between(a.run, b.run, tolerance);
    return std::any_of(met.points.begin(), met.points.end(), [&](const auto& p) {
        return std::all_of(shared.begin(), shared.end(), [&](const Vec3& at) {
            return p.point.distanceTo(at) > kOneplace * tolerance.linear;
        });
    });
}

/// What bounds @p web on each face of the part: the bands' lines, and what runs across the face
/// where they end.
std::map<const topo::Face*, std::vector<Border>> bordersOf(const Web& web,
                                                           const math::ModelTolerance& tolerance) {
    Places places(web);
    std::map<const topo::Face*, std::vector<Border>> borders;
    const auto add = [&](const topo::Face* face, const Stretch& run, std::size_t piece,
                         std::array<std::size_t, 2> ends) {
        if (run.curve == nullptr) return;
        borders[face].push_back(
            {run,
             grown(curveBounds(*run.curve, std::min(run.from, run.to), std::max(run.from, run.to)),
                   tolerance.linear),
             ends, piece});
    };
    for (std::size_t p = 0; p < web.pieces.size(); ++p) {
        const Web::Piece& piece = web.pieces[p];
        for (const std::size_t i : {0u, 1u}) {
            const auto at = [&](std::size_t e) {
                const Web::Piece::Tie& tie = piece.ties[e];
                return places.at(tie.corner, web.corners[tie.corner].ends[tie.ending].at[i]);
            };
            const Line& line = piece.band.touches[i];
            add(&faceOf(piece.one, i), {line.curve, line.from, line.to, 0.0}, p, {at(0), at(1)});
        }
        for (const Web::Piece::Tie& tie : piece.ties) {
            const Corner& corner = web.corners[tie.corner];
            for (const std::size_t i : {0u, 1u}) {
                for (const Corner::Step& step : corner.ends[tie.ending].out[i]) {
                    const Corner::Run& run = corner.runs[step.run];
                    if (run.on != &faceOf(piece.one, i)) continue;
                    add(run.on, run.along, p,
                        {places.at(tie.corner, run.from), places.at(tie.corner, run.to)});
                }
            }
        }
    }
    return borders;
}

/// Sees that every line of @p web is on its face, and none meets another.
void checkFit(Web& web, const Making& making) {
    const math::ModelTolerance& tolerance = making.tolerance;
    for (std::size_t p = 0; p < web.pieces.size(); ++p) {
        const Web::Piece& piece = web.pieces[p];
        for (const std::size_t i : {0u, 1u}) {
            const Line& touch = piece.band.touches[i];
            if (touch.curve != nullptr) {
                const double speed = touch.curve->derivatives(touch.from).d1.length();
                if (!((touch.to - touch.from) * speed > tolerance.linear)) {
                    failed(web, p, "the edge is too short for it", true);
                    return;
                }
            }
            const FaceDomain& face = domainOf(making.part, faceOf(piece.one, i));
            bool stays = staysOn(face, touch, tolerance);
            for (const Web::Piece::Tie& tie : piece.ties) {
                const Corner& corner = web.corners[tie.corner];
                for (const Corner::Step& step : corner.ends[tie.ending].out[i]) {
                    const Corner::Run& run = corner.runs[step.run];
                    if (!stays || run.on != face.face || run.along.curve == nullptr) continue;
                    stays = staysOn(face, {run.along.curve, run.along.from, run.along.to, {}},
                                    tolerance);
                }
            }
            if (!stays) {
                failed(web, p, "it would run over the edge of " + nameOf(*face.face), true);
                return;
            }
        }
    }
    for (const auto& [face, borders] : bordersOf(web, tolerance)) {
        for (std::size_t a = 0; a < borders.size(); ++a) {
            for (std::size_t b = a + 1; b < borders.size(); ++b) {
                if (!meet(borders[a], borders[b], tolerance)) continue;
                const std::size_t p = std::max(borders[a].piece, borders[b].piece);
                failed(web, p, "it would run into itself on " + nameOf(*face), true);
                return;
            }
        }
    }
}

/// Whether the fillet @p piece faces against its two faces all along the lines it touches them in,
/// as a ball does the planes it lies on.
bool touches(const Web::Piece& piece, const math::ModelTolerance& tolerance) {
    const Band& band = piece.band;
    const double least = piece.one.size[0] * std::min(piece.part.share[0], piece.part.share[1]);
    const double angle = std::max(kSmooth, 0.1 * tolerance.linear / least);
    const auto out = [](const geo::Surface& surface, bool reversed, const Vec3& at) {
        const math::Vec2 uv = surface.invert(at);
        return surface.normal(uv.x, uv.y) * (reversed ? -1.0 : 1.0);
    };
    for (const std::size_t i : {0u, 1u}) {
        const Line& line = band.touches[i];
        if (line.curve == nullptr) continue;
        const topo::Face& face = faceOf(piece.one, i);
        for (int k = 0; k <= kLooks; ++k) {
            const Vec3 at = line.curve->evaluate(line.from + (line.to - line.from) * k / kLooks);
            const Vec3 ball = out(*band.surface, band.facesEdge, at);
            const Vec3 side = out(*face.exactSurface, face.reversed == band.convex, at);
            if ((ball + side).length() > angle) return false;
        }
    }
    return true;
}

/// @p part of @p one, of a chain of @p size, with its band.
Web::Piece pieceOf(const Taken& one, const Part& part, const Sizes& size, const Making& making) {
    Web::Piece piece;
    piece.one = one;
    piece.one.size = size;
    piece.part = part;
    const topo::Edge& edge = one.edge();
    const bool own = one.along == edge.halfEdge;
    piece.course = {edge.exactCurve, own ? edge.curveStart : edge.curveEnd,
                    own ? edge.curveEnd : edge.curveStart, edge.tolerance, &edge};
    if (!one.stops.empty()) {
        // By the way its radii were given, whichever way it is gone along.
        const std::vector<Part> all = partsOf(one.stops);
        const auto place = std::find_if(all.begin(), all.end(),
                                        [&](const Part& each) { return each.at == part.at; });
        const auto k = static_cast<std::size_t>(place - all.begin());
        if (all.size() > 1) {
            const bool onward = own != one.fromItsEnd;
            piece.one.name += "/" + std::to_string(onward ? k : all.size() - 1 - k);
        }
        const Measured measured(*one.along);
        piece.course.from = measured.parameterAt(part.at[0]);
        piece.course.to = measured.parameterAt(part.at[1]);
    }
    piece.band = making.round ? roll(*one.along, size[0], making.tolerance, part)
                              : strike(*one.along, size, making.tolerance);
    return piece;
}

}  // namespace

std::vector<Arrival> Web::arrivals(std::size_t corner) const {
    std::vector<Arrival> all(corners[corner].ends.size());
    for (const Piece& piece : pieces) {
        for (const std::size_t e : {0u, 1u}) {
            if (piece.ties[e].corner != corner) continue;
            all[piece.ties[e].ending] = {piece.one.along, e == 0, &piece.band};
        }
    }
    return all;
}

const FaceDomain& domainOf(const Operand& part, const topo::Face& face) {
    return *std::find_if(part.faces.begin(), part.faces.end(),
                         [&](const FaceDomain& each) { return each.face == &face; });
}

Web webOf(const std::vector<Chain>& chains, const std::vector<Sizes>& sizes,
          const std::function<bool(const topo::Vertex&)>& alone, const Making& making) {
    Web web;
    const math::ModelTolerance& tolerance = making.tolerance;
    std::vector<std::vector<std::size_t>> of;  // the pieces of each chain
    for (std::size_t c = 0; c < chains.size(); ++c) {
        of.emplace_back();
        for (const Taken& one : chains[c].edges) {
            for (const Part& part : partsOf(one.stops)) {
                of.back().push_back(web.pieces.size());
                web.pieces.push_back(pieceOf(one, part, sizes[c], making));
                const Web::Piece& piece = web.pieces.back();
                const std::size_t at = web.pieces.size() - 1;
                if (std::min(sizes[c][0], sizes[c][1]) <= tolerance.linear) {
                    return std::move(failed(web, at, kTooLittle, false));
                }
                if (!piece.band.problem.empty()) {
                    return std::move(failed(web, at, piece.band.problem, piece.band.tooLarge));
                }
                const Vec3 on =
                    piece.course.curve->evaluate(0.5 * (piece.course.from + piece.course.to));
                const auto off = geo::signedDistance(*piece.band.surface, on);
                if (off && std::abs(*off) <= kLeast * tolerance.linear) {
                    return std::move(failed(web, at, kTooLittle, false));
                }
            }
        }
    }

    // The ends of the pieces at each corner, a start as 0 and an end as 1.
    using End = std::pair<std::size_t, std::size_t>;
    const auto arrival = [&](const End& end) {
        const Web::Piece& piece = web.pieces[end.first];
        return Arrival{piece.one.along, end.second == 0, &piece.band};
    };
    const auto put = [&](Corner corner, const topo::Vertex* vertex, const std::vector<End>& ends) {
        for (std::size_t e = 0; e < ends.size(); ++e) {
            web.pieces[ends[e].first].ties[ends[e].second] = {web.corners.size(), e};
        }
        if (!corner.problem.empty() && web.problem.empty()) {
            failed(web, ends[corner.at].first, corner.problem, corner.tooLarge);
        }
        web.corners.push_back(std::move(corner));
        web.of.push_back(vertex);
        return web.problem.empty();
    };
    std::vector<std::pair<const topo::Vertex*, std::vector<End>>> free;
    for (std::size_t c = 0; c < chains.size(); ++c) {
        const Chain& chain = chains[c];
        const std::vector<std::size_t>& pieces = of[c];
        for (std::size_t k = 0; k < pieces.size(); ++k) {
            if (k == 0 && !chain.closes) continue;
            const std::size_t before = pieces[k == 0 ? pieces.size() - 1 : k - 1];
            const End from{before, 1};
            const End to{pieces[k], 0};
            const Web::Piece& piece = web.pieces[pieces[k]];
            if (piece.part.at[0] > 0.0) {
                const Corner::Place at{piece.course.start(), piece.course.tolerance};
                if (!put(jointWithin(arrival(from), arrival(to), at, tolerance), nullptr,
                         {from, to})) {
                    return web;
                }
                continue;
            }
            if (!put(pieces.size() == 1 ? ringOf(arrival(to))
                                        : jointOf(arrival(from), arrival(to), piece.one.size,
                                                  making.reach, tolerance),
                     piece.one.along->origin, {from, to})) {
                return web;
            }
        }
        if (chain.closes) continue;
        for (const auto& [vertex, end] : {std::pair(chain.start(), End{pieces.front(), 0}),
                                          std::pair(chain.end(), End{pieces.back(), 1})}) {
            const auto found =
                std::find_if(free.begin(), free.end(),
                             [v = vertex](const auto& each) { return each.first == v; });
            if (found == free.end() || alone(*vertex)) {
                free.push_back({vertex, {end}});
            } else {
                found->second.push_back(end);
            }
        }
    }
    for (const auto& [vertex, ends] : free) {
        std::vector<Arrival> arrivals;
        arrivals.reserve(ends.size());
        for (const End& end : ends) arrivals.push_back(arrival(end));
        Corner corner = ends.size() == 1 ? stopOf(arrivals.front(), making.reach, tolerance)
                        : ends.size() == 2
                            ? mitreOf(arrivals[0], arrivals[1], making.reach, tolerance)
                            : ballOf(arrivals, web.pieces[ends.front().first].one.size[0],
                                     making.reach, tolerance);
        if (!put(std::move(corner), vertex, ends)) return web;
    }
    for (Web::Piece& piece : web.pieces) {
        for (const std::size_t i : {0u, 1u}) {
            Line& touch = piece.band.touches[i];
            if (touch.curve == nullptr) continue;
            const auto stop = [&](std::size_t e) {
                return web.corners[piece.ties[e].corner].ends[piece.ties[e].ending].stop[i];
            };
            touch.from = stop(0);
            touch.to = stop(1);
        }
    }
    checkFit(web, making);
    return web;
}

void finish(Web& web, const Making& making) {
    for (std::size_t p = 0; p < web.pieces.size() && making.round; ++p) {
        if (touches(web.pieces[p], making.tolerance)) continue;
        failed(web, p, "it would not touch its faces smoothly", false);
        return;
    }
    for (std::size_t c = 0; c < web.corners.size(); ++c) {
        Corner& corner = web.corners[c];
        const std::vector<Arrival> arrivals = web.arrivals(c);
        findCrossings(corner, arrivals, making.reach, making.tolerance);
        std::string problem = corner.problem;
        bool tooLarge = corner.tooLarge;
        std::size_t at = corner.at;
        for (std::size_t e = 0; e < arrivals.size() && problem.empty(); ++e) {
            for (const std::vector<Corner::Step>& steps : corner.ends[e].out) {
                for (const Corner::Step& step : steps) {
                    const Corner::Run& run = corner.runs[step.run];
                    if (run.on == nullptr || run.crossing.face == nullptr || !problem.empty()) {
                        continue;
                    }
                    if (staysOn(domainOf(making.part, *run.on),
                                {run.along.curve, run.along.from, run.along.to, {}},
                                making.tolerance)) {
                        continue;
                    }
                    problem = "it would run over the edge of " + nameOf(*run.on);
                    tooLarge = true;
                    at = e;
                }
            }
        }
        if (problem.empty()) continue;
        for (std::size_t p = 0; p < web.pieces.size(); ++p) {
            for (const Web::Piece::Tie& tie : web.pieces[p].ties) {
                if (tie.corner == c && tie.ending == at) failed(web, p, problem, tooLarge);
            }
        }
        return;
    }
}

// ---- The body

std::string Naming::blend(const Taken& one) const {
    return feature + (round ? "/fillet/" : "/chamfer/") + one.name;
}

std::string Naming::patch(const topo::Vertex& corner) const {
    return feature + "/blend/corner:" + std::to_string(corners.at(&corner));
}

namespace {

/// Lays a web out as a body: every face from the edges round it, each of which is there once.
class Layout {
public:
    Layout(const Web& web, const Naming& naming, std::vector<std::string>& names)
        : m_web(web),
          m_naming(naming),
          m_names(names),
          m_convex(web.pieces.front().band.convex),
          m_body(!m_convex),
          m_places(web) {}

    std::unique_ptr<topo::Solid> made(const math::ModelTolerance& tolerance, std::string& problem) {
        edges();
        sides();
        bands();
        caps();
        if (!m_problem.empty()) {
            problem = m_problem;
            return nullptr;
        }
        return m_body.made(tolerance, problem);
    }

private:
    using Way = Body::Way;
    /// An edge of the body as it goes round a face, and which line or edge of the part of which
    /// piece it is, if it is one: what bounds one face with it on the other side.
    struct Leg {
        Way way;
        std::size_t facing = kNone;
    };
    static constexpr std::size_t kNone = static_cast<std::size_t>(-1);

    /// The body's corner at @p place of the web's corner @p c.
    int place(std::size_t c, std::size_t place) {
        const auto [at, fresh] = m_corners.emplace(m_places.at(c, place), 0);
        if (fresh) {
            const Corner::Place& is = m_web.corners[c].places[place];
            at->second = m_body.corner(is.at, is.tolerance);
        }
        return at->second;
    }

    Way edge(const Stretch& along, int from, int to) {
        m_ends.push_back({from, to});
        return {m_body.edge(along, from, to), true};
    }

    void edges() {
        for (std::size_t c = 0; c < m_web.corners.size(); ++c) {
            m_runs.emplace_back();
            for (const Corner::Run& run : m_web.corners[c].runs) {
                m_runs.back().push_back(edge(run.along, place(c, run.from), place(c, run.to)));
            }
        }
        for (const Web::Piece& piece : m_web.pieces) {
            const auto at = [&](std::size_t e, std::optional<std::size_t> side) {
                const Web::Piece::Tie& tie = piece.ties[e];
                const Corner& corner = m_web.corners[tie.corner];
                return place(tie.corner, side ? corner.ends[tie.ending].at[*side] : 0);
            };
            m_middle.push_back(edge(piece.course, at(0, std::nullopt), at(1, std::nullopt)));
            std::array<std::optional<Way>, 2>& lines = m_lines.emplace_back();
            for (const std::size_t i : {0u, 1u}) {
                const Line& touch = piece.band.touches[i];
                if (touch.curve == nullptr) continue;
                lines[i] = edge({touch.curve, touch.from, touch.to, 0.0}, at(0, i), at(1, i));
            }
        }
    }

    /// @p steps of corner @p c as the border of a face has them that keeps on their left where
    /// they run @p onward.
    void add(std::vector<Leg>& legs, std::size_t c, const std::vector<Corner::Step>& steps,
             bool onward) const {
        for (const Corner::Step& step : steps) {
            const Way way = m_runs[c][step.run];
            legs.push_back({step.forward == onward ? way : way.back(), kNone});
        }
    }

    /// The faces that lie on the part's own. Of a blend's left one the edge is run along and the
    /// line back, of its right one the other way.
    void sides() {
        std::vector<const topo::Face*> order;
        std::map<const topo::Face*, std::vector<Leg>> legs;
        for (std::size_t p = 0; p < m_web.pieces.size(); ++p) {
            const Web::Piece& piece = m_web.pieces[p];
            for (const std::size_t i : {0u, 1u}) {
                const topo::Face* face = &faceOf(piece.one, i);
                if (legs.count(face) == 0) order.push_back(face);
                std::vector<Leg>& of = legs[face];
                const bool left = i == 0;
                const std::size_t facing = 2 * p + i;
                of.push_back({left ? m_middle[p] : m_middle[p].back(), facing});
                if (const std::optional<Way>& line = m_lines[p][i]) {
                    of.push_back({left ? line->back() : *line, facing});
                }
                for (const std::size_t e : {0u, 1u}) {
                    const Web::Piece::Tie& tie = piece.ties[e];
                    add(of, tie.corner, m_web.corners[tie.corner].ends[tie.ending].out[i],
                        left == (e == 1));
                }
            }
        }
        for (const topo::Face* face : order) {
            for (auto& [loops, first] : loopsOf(legs[face])) {
                const Web::Piece& piece = m_web.pieces[first / 2];
                put(face->exactSurface, face->reversed == m_convex,
                    m_naming.blend(piece.one) + kOnPart + std::to_string(first % 2), loops);
            }
        }
    }

    /// The blends: one for those that go over into one another on one surface.
    void bands() {
        Together one = onOneSurface(m_web);
        std::map<std::size_t, std::vector<Leg>> legs;
        for (std::size_t p = 0; p < m_web.pieces.size(); ++p) {
            std::vector<Leg>& of = legs[one.firstOf(p)];
            const std::optional<Way>& left = m_lines[p][0];
            const std::optional<Way>& right = m_lines[p][1];
            if (left) of.push_back({*left, p});
            if (right) of.push_back({right->back(), p});
            for (const std::size_t e : {0u, 1u}) {
                const Web::Piece::Tie& tie = m_web.pieces[p].ties[e];
                add(of, tie.corner, m_web.corners[tie.corner].ends[tie.ending].across, e == 1);
            }
        }
        for (const auto& [p, of] : legs) {
            const Web::Piece& piece = m_web.pieces[p];
            // By the first of its edges in the part's order.
            std::size_t first = p;
            for (std::size_t q = 0; q < m_web.pieces.size(); ++q) {
                const auto place = [&](std::size_t k) { return m_web.pieces[k].one.place; };
                if (one.firstOf(q) == p && place(q) < place(first)) first = q;
            }
            m_names.push_back(m_naming.blend(m_web.pieces[first].one));
            const auto loops = loopsOf(of);
            if (loops.size() != 1 && m_problem.empty()) {
                m_problem = m_names.back() + " would be in several parts";
            }
            if (!loops.empty()) {
                put(piece.band.surface, piece.band.facesEdge, m_names.back(), loops.front().first);
            }
        }
    }

    void caps() {
        for (std::size_t c = 0; c < m_web.corners.size(); ++c) {
            const Corner& corner = m_web.corners[c];
            const std::vector<Arrival> arrivals = m_web.arrivals(c);
            for (std::size_t k = 0; k < corner.caps.size(); ++k) {
                const Corner::Cap& cap = corner.caps[k];
                std::string name;
                if (cap.kind == Corner::Cap::Kind::Patch) {
                    name = m_naming.patch(*m_web.of[c]);
                    m_names.push_back(name);
                } else if (cap.kind == Corner::Cap::Kind::Over) {
                    // By the end of its edge that it is at, as that runs itself.
                    const topo::HalfEdge& along = *arrivals[cap.of].along;
                    const bool atStart =
                        arrivals[cap.of].atStart == (along.edge->halfEdge == &along);
                    name = m_naming.blend(pieceBy(arrivals[cap.of]).one) + kOver +
                           (atStart ? "0" : "1");
                    m_names.push_back(name);
                } else {
                    const Arrival& of = arrivals[cap.of];
                    name = m_naming.blend(pieceBy(of).one) + kAtEnd + (of.atStart ? "0" : "1") +
                           (corner.caps.size() > 1 ? "." + std::to_string(k) : "");
                }
                std::vector<Leg> legs;
                add(legs, c, cap.round, true);
                for (const auto& [loops, first] : loopsOf(legs)) {
                    put(cap.surface, cap.reversed, name, loops);
                }
            }
        }
    }

    const Web::Piece& pieceBy(const Arrival& of) const {
        return *std::find_if(m_web.pieces.begin(), m_web.pieces.end(),
                             [&](const Web::Piece& each) { return &each.band == of.band; });
    }

    void put(const std::shared_ptr<const geo::Surface>& surface, bool reversed,
             const std::string& name, const std::vector<std::vector<Way>>& loops) {
        const int face = m_body.face(surface, reversed, name);
        for (const std::vector<Way>& loop : loops) m_body.loop(face, loop);
    }

    /// The faces @p legs go round, as their loops, each with the least it faces: from the end of
    /// each to the one that starts there. Two loops the same is on either side of bound one face.
    std::vector<std::pair<std::vector<std::vector<Way>>, std::size_t>> loopsOf(
        const std::vector<Leg>& legs) {
        const auto end = [&](const Leg& leg, bool start) {
            const auto& [from, to] = m_ends[static_cast<std::size_t>(leg.way.edge)];
            return leg.way.forward == start ? from : to;
        };
        std::map<int, std::size_t> starting;
        for (std::size_t k = 0; k < legs.size(); ++k) {
            if (!starting.emplace(end(legs[k], true), k).second && m_problem.empty()) {
                m_problem =
                    "a face of it would touch itself at a corner, which is not supported yet";
            }
        }
        if (!m_problem.empty()) return {};
        std::vector<std::size_t> of(legs.size(), kNone);
        std::vector<std::vector<Way>> loops;
        std::map<std::size_t, std::size_t> facing;  // the loop that has it first
        std::vector<std::pair<std::size_t, std::size_t>> same;
        std::vector<std::size_t> least;
        for (std::size_t k = 0; k < legs.size(); ++k) {
            if (of[k] != kNone) continue;
            loops.emplace_back();
            least.push_back(kNone);
            for (std::size_t at = k; of[at] == kNone;) {
                of[at] = loops.size() - 1;
                loops.back().push_back(legs[at].way);
                if (const std::size_t f = legs[at].facing; f != kNone) {
                    least.back() = std::min(least.back(), f);
                    const auto [has, fresh] = facing.emplace(f, loops.size() - 1);
                    if (!fresh) same.push_back({has->second, loops.size() - 1});
                }
                const auto next = starting.find(end(legs[at], false));
                if (next == starting.end()) {
                    m_problem = "a face of it does not close";
                    return {};
                }
                at = next->second;
            }
        }
        Together one(loops.size());
        for (const auto& [a, b] : same) one.join(a, b);
        std::map<std::size_t, std::pair<std::vector<std::vector<Way>>, std::size_t>> faces;
        for (std::size_t l = 0; l < loops.size(); ++l) {
            auto& [all, first] =
                faces.emplace(one.firstOf(l), std::pair(std::vector<std::vector<Way>>{}, kNone))
                    .first->second;
            all.push_back(std::move(loops[l]));
            first = std::min(first, least[l]);
        }
        std::vector<std::pair<std::vector<std::vector<Way>>, std::size_t>> result;
        result.reserve(faces.size());
        for (auto& [l, face] : faces) result.push_back(std::move(face));
        return result;
    }

    const Web& m_web;
    const Naming& m_naming;
    std::vector<std::string>& m_names;
    bool m_convex;
    Body m_body;
    std::string m_problem;
    Places m_places;
    std::map<std::size_t, int> m_corners;  // of the places edges come to, the body's corners
    std::vector<std::vector<Way>> m_runs;  // of each corner, the body's edges
    std::vector<Way> m_middle;             // of each piece, along the part's edge
    std::vector<std::array<std::optional<Way>, 2>> m_lines;  // and along its two lines
    std::vector<std::pair<int, int>> m_ends;                 // of each of the body's edges
};

}  // namespace

std::vector<std::shared_ptr<const geo::Surface>> surfacesOf(const Web& web) {
    Together one = onOneSurface(web);
    std::vector<std::shared_ptr<const geo::Surface>> surfaces;
    surfaces.reserve(web.pieces.size());
    for (std::size_t p = 0; p < web.pieces.size(); ++p) {
        surfaces.push_back(web.pieces[one.firstOf(p)].band.surface);
    }
    return surfaces;
}

std::unique_ptr<topo::Solid> bodyOf(const Web& web, const Naming& naming,
                                    const math::ModelTolerance& tolerance,
                                    std::vector<std::string>& names, std::string& problem) {
    return Layout(web, naming, names).made(tolerance, problem);
}

}  // namespace hz::model::exact
