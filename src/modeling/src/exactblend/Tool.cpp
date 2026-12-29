#include "Tool.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <sstream>
#include <utility>
#include <vector>

#include "../exactboolean/Probe.h"
#include "Across.h"
#include "Band.h"
#include "Corner.h"
#include "Offset.h"
#include "Web.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactBoolean.h"

namespace hz::model::exact {

using math::Vec2;
using math::Vec3;

namespace {

/// How often, and to what part of it, a size that is to be said is made less until it fits.
constexpr int kTries = 40;
constexpr double kLess = 0.999;
/// How often the largest size that fits is halved in on: until it is known to this part of the
/// least that is any help. One whose whole body has to be sound less often, as each is a whole
/// body; and of that this much is said, for one that only just misses itself has edges too close to
/// be told apart.
constexpr int kHalvings = 40;
constexpr double kFine = 1e-3;
constexpr int kBodies = 14;
constexpr double kClear = 0.99;
/// The places looked at from either end of a band to its middle to see that it keeps to one side of
/// a face, and by how much of the tolerance it may be over: more than it stands off its fit.
constexpr int kPlaces = 48;
constexpr double kOffAPlane = 0.05;
/// A face this many times as wide as the resolution can be told well from none.
constexpr double kNarrow = 100.0;
/// What is wrong with a blend that takes away all there is between it and another.
constexpr const char* kIntoAnother = " would run into the blend of another edge";

/// How the blends that end at a corner end there.
enum class Meets {
    Stops,  ///< one, on the faces there
    Goes,   ///< in the others: two in a mitre, more in a ball's piece
    RunsOn  ///< each as if alone, until the others cut it
};

class Maker {
public:
    Maker(const Operand& part, const Naming& naming, const math::ModelTolerance& tolerance,
          Search& search)
        : m_making{part, naming.round, tolerance, 2.0 * part.bounds.diagonal()},
          m_naming(naming),
          m_search(search) {}

    Tools of(const Group& group) const {
        Tools tools;
        const std::vector<Chain> chains = chainsOf(group);
        std::map<const topo::Vertex*, Meets> corners;
        tools.problem = cornersOf(chains, corners);
        if (!tools.problem.empty()) return tools;

        // One body for those that go over into one another, all round.
        std::vector<Alone> alone;
        for (const std::vector<std::size_t>& together : bodiesOf(chains, corners)) {
            std::vector<Chain> own;
            own.reserve(together.size());
            for (const std::size_t c : together) own.push_back(chains[c]);
            alone.push_back(made(own, corners, tools));
            if (!tools.problem.empty()) return tools;
        }
        // Each with one it touches, for two that do not are no one body; and those two by two, so
        // that most of the joins are of small ones.
        for (bool joined = true; joined;) {
            joined = false;
            std::vector<Alone> left;
            for (std::size_t i = 0; i < alone.size(); ++i) {
                if (alone[i].body == nullptr) continue;
                const auto other =
                    std::find_if(alone.begin() + static_cast<std::ptrdiff_t>(i) + 1, alone.end(),
                                 [&](const Alone& each) { return touch(alone[i], each); });
                if (other != alone.end()) {
                    join(alone[i], std::move(*other), tools.problem);
                    if (!tools.problem.empty()) {
                        tools.tooLarge = TooLarge{largestOf(chains), std::nullopt};
                        return tools;
                    }
                    joined = true;
                }
                left.push_back(std::move(alone[i]));
            }
            alone = std::move(left);
        }
        const std::map<std::string, std::size_t> chainOf = named(chains);
        tools.all.reserve(alone.size());
        for (Alone& each : alone) {
            tools.problem = overlapIn(*each.body, chains, chainOf);
            if (!tools.problem.empty()) {
                tools.tooLarge = TooLarge{largestOf(chains), std::nullopt};
                return tools;
            }
            tools.all.push_back({std::move(each.body), largestOf(chains), each.convex,
                                 std::move(each.names), std::move(each.touching)});
        }
        return tools;
    }

private:
    /// One body, as if it were alone.
    struct Alone {
        std::unique_ptr<topo::Solid> body;
        bool convex = false;
        std::string edge;                               ///< the first of its edges
        std::vector<std::string> names;                 ///< of its blends
        std::vector<const topo::Vertex*> corners = {};  ///< where it runs on into others
        Touching touching = {};
    };

    /// The largest of the sizes of @p chains.
    static Sizes largestOf(const std::vector<Chain>& chains) {
        Sizes largest = chains.front().edges.front().size;
        for (const Chain& chain : chains) {
            const Sizes& size = chain.edges.front().size;
            if (std::max(size[0], size[1]) > std::max(largest[0], largest[1])) largest = size;
        }
        return largest;
    }

    /// Which of @p chains the blend of each name is of.
    std::map<std::string, std::size_t> named(const std::vector<Chain>& chains) const {
        std::map<std::string, std::size_t> names;
        for (std::size_t c = 0; c < chains.size(); ++c) {
            for (const Taken& one : chains[c].edges) names.emplace(m_naming.blend(one), c);
        }
        return names;
    }

    /// What is wrong with @p body, of the blends of @p chains, where two of them touch that have no
    /// corner in common: what was between them is gone. Empty where there are none.
    static std::string overlapIn(const topo::Solid& body, const std::vector<Chain>& chains,
                                 const std::map<std::string, std::size_t>& chainOf) {
        const auto of = [&](const topo::Face& face) {
            const std::string& name = face.topoId.tag();
            auto found = chainOf.find(name);
            // Or a piece of one along which the size changes one way and then another.
            const std::size_t last = name.find_last_not_of("0123456789");
            if (found == chainOf.end() && last != std::string::npos && name[last] == '/') {
                found = chainOf.find(name.substr(0, last));
            }
            return found == chainOf.end() ? chains.size() : found->second;
        };
        for (const topo::Edge& edge : body.edges()) {
            if (!edge.alive) continue;
            const topo::Face& face = *edge.halfEdge->face;
            const std::size_t a = of(face);
            const std::size_t b = of(*edge.halfEdge->twin->face);
            if (a == b || a == chains.size() || b == chains.size()) continue;
            const auto endsAt = [&](const topo::Vertex* corner) {
                return corner == chains[b].start() || corner == chains[b].end();
            };
            if (!endsAt(chains[a].start()) && !endsAt(chains[a].end())) {
                return face.topoId.tag() + kIntoAnother;
            }
        }
        return {};
    }

    /// How the blends of @p chains meet at each of the corners they end at. Why they cannot, where
    /// they cannot.
    std::string cornersOf(const std::vector<Chain>& chains,
                          std::map<const topo::Vertex*, Meets>& corners) const {
        struct Seen {
            std::vector<Arrival> ends;
            std::vector<const Taken*> of;
            bool within = false;  ///< one of the chains goes on through it
        };
        std::map<const topo::Vertex*, Seen> seen;
        std::vector<const topo::Vertex*> order;
        for (const Chain& chain : chains) {
            for (std::size_t k = 0; k < chain.edges.size(); ++k) {
                const Taken& one = chain.edges[k];
                for (const bool atStart : {true, false}) {
                    const topo::Vertex* corner =
                        atStart ? one.along->origin : one.along->twin->origin;
                    const auto [at, fresh] = seen.try_emplace(corner);
                    if (fresh) order.push_back(corner);
                    const bool ends = !chain.closes && k == (atStart ? 0 : chain.edges.size() - 1);
                    if (ends) {
                        at->second.ends.push_back({one.along, atStart, nullptr});
                        at->second.of.push_back(&one);
                    } else {
                        at->second.within = true;
                    }
                }
            }
        }
        bool several = false;  // whether more than two chamfers meet somewhere
        for (const topo::Vertex* corner : order) {
            const Seen& at = seen[corner];
            if (at.ends.empty()) continue;
            const std::string edge = "the edge " + nameOf(at.of.back()->edge());
            if (at.within) {
                return edge +
                       " meets another at a corner where that carries on, which is not supported"
                       " yet";
            }
            const bool convex = sticksOut(*at.ends.front().along);
            if (std::any_of(at.ends.begin(), at.ends.end(),
                            [&](const Arrival& end) { return sticksOut(*end.along) != convex; })) {
                return edge +
                       " meets another at a corner where one of them sticks out and one does not,"
                       " which is not supported yet";
            }
            Meets& meets = corners[corner];
            meets = at.ends.size() == 1 ? Meets::Stops
                    : at.ends.size() == 2
                        ? (canMitre(at.ends[0], at.ends[1]) ? Meets::Goes : Meets::RunsOn)
                    : m_making.round ? Meets::Goes
                                     : Meets::RunsOn;
            several = several || (at.ends.size() > 2 && meets == Meets::RunsOn);
            if (at.ends.size() > 2 && m_making.round) {
                const Sizes& size = at.of.front()->size;
                if (std::any_of(at.of.begin(), at.of.end(), [&](const Taken* one) {
                        return !one->stops.empty() || one->size != size;
                    })) {
                    return edge +
                           " meets others at a corner where the radii are not all the same: no"
                           " one ball rolls into it, which is not supported yet";
                }
            }
        }
        // A body that ran on into itself would be none: with such a corner about, so do those where
        // two meet, but for the ones that the part goes round, where nothing else will do.
        if (!several) return {};
        for (auto& [corner, meets] : corners) {
            if (meets == Meets::Goes && !goesRound(seen[corner].ends)) meets = Meets::RunsOn;
        }
        return {};
    }

    /// Whether the part goes round the corner @p ends, two that can be mitred, meet at: the edge
    /// between their other faces sticks out where they do not, or the other way about.
    static bool goesRound(const std::vector<Arrival>& ends) {
        const auto between = edgeBetween(ends[0], ends[1]);
        return between != nullptr && sticksOut(*between) != sticksOut(*ends[0].along);
    }

    /// The @p chains that make one body each, by their numbers.
    static std::vector<std::vector<std::size_t>> bodiesOf(
        const std::vector<Chain>& chains, const std::map<const topo::Vertex*, Meets>& corners) {
        std::vector<std::size_t> of(chains.size());
        std::map<const topo::Vertex*, std::size_t> at;
        for (std::size_t c = 0; c < chains.size(); ++c) {
            of[c] = c;
            if (chains[c].closes) continue;
            for (const topo::Vertex* corner : {chains[c].start(), chains[c].end()}) {
                if (corners.at(corner) != Meets::Goes) continue;
                const auto [found, fresh] = at.emplace(corner, of[c]);
                if (fresh || found->second == of[c]) continue;
                const std::size_t one = std::max(found->second, of[c]);
                const std::size_t into = std::min(found->second, of[c]);
                for (std::size_t k = 0; k <= c; ++k) {
                    if (of[k] == one) of[k] = into;
                }
                for (auto& [each, body] : at) {
                    if (body == one) body = into;
                }
            }
        }
        std::map<std::size_t, std::vector<std::size_t>> bodies;
        for (std::size_t c = 0; c < chains.size(); ++c) bodies[of[c]].push_back(c);
        std::vector<std::vector<std::size_t>> all;
        all.reserve(bodies.size());
        for (auto& [first, body] : bodies) all.push_back(std::move(body));
        return all;
    }

    Alone made(const std::vector<Chain>& chains,
               const std::map<const topo::Vertex*, Meets>& corners, Tools& tools) const {
        std::string& problem = tools.problem;
        Alone alone;
        alone.edge = nameOf(chains.front().edges.front().edge());
        const auto runsOn = [&corners](const topo::Vertex& corner) {
            return corners.at(&corner) == Meets::RunsOn;
        };
        std::vector<Sizes> sizes;
        std::set<const topo::Vertex*> ends;
        for (const Chain& chain : chains) {
            sizes.push_back(chain.edges.front().size);
            if (chain.closes) continue;
            for (const topo::Vertex* corner : {chain.start(), chain.end()}) {
                if (!runsOn(*corner)) continue;
                if (!ends.insert(corner).second) {
                    problem = "the edge " + alone.edge +
                              " and those it meets come back to one corner, which is not"
                              " supported yet";
                    return alone;
                }
            }
        }
        alone.corners.assign(ends.begin(), ends.end());
        Web web = webOf(chains, sizes, runsOn, m_making);
        if (web.problem.empty()) finish(web, m_making);
        if (!web.problem.empty()) {
            tools.tooLarge = tooLarge({chains, sizes, runsOn}, web);
            problem = cannot(web.pieces[web.at].one, web.problem);
            return alone;
        }
        for (std::size_t c = 0; c < web.corners.size(); ++c) {
            const Corner& corner = web.corners[c];
            const bool past = std::any_of(corner.runs.begin(), corner.runs.end(),
                                          [](const Corner::Run& run) { return run.on != nullptr; });
            if (past && ends.count(web.of[c]) != 0) {
                problem = "the edge " + alone.edge +
                          " meets others at a corner that the part goes round, which is not"
                          " supported yet";
                return alone;
            }
        }
        const auto surfaces = surfacesOf(web);
        for (std::size_t p = 0; p < web.pieces.size(); ++p) {
            const Web::Piece& piece = web.pieces[p];
            for (const std::size_t i : {0u, 1u}) {
                const topo::HalfEdge& along = *piece.one.along;
                const auto& on = (i == 0 ? along : *along.twin).face->exactSurface;
                if (piece.band.touches[i].curve && staysOff(piece.band, *on)) {
                    alone.touching.emplace_back(surfaces[p], on);
                }
            }
        }
        // One that goes over into another touches the face that is the other's own at a place, if
        // it does not cross that: too little to be found by how the surfaces lie.
        for (std::size_t c = 0; c < web.corners.size(); ++c) {
            if (web.corners[c].ends.size() != 2) continue;
            const std::vector<Arrival> arrivals = web.arrivals(c);
            for (const std::size_t e : {0u, 1u}) {
                const Band& band = *arrivals[e].band;
                if (band.surface->kind() != geo::SurfaceKind::Nurbs) continue;
                for (const std::size_t i : {0u, 1u}) {
                    const auto beside = [i](const Arrival& end) {
                        return (i == 0 ? end.along : end.along->twin)->face;
                    };
                    const topo::Face* face = beside(arrivals[1 - e]);
                    if (face != beside(arrivals[e]) &&
                        (passes(band, *face->exactSurface) ||
                         isClearOfAllOn(band, *face->exactSurface))) {
                        alone.touching.emplace_back(band.surface, face->exactSurface);
                    }
                }
            }
        }
        alone.convex = web.pieces.front().band.convex;
        alone.body = bodyOf(web, m_naming, m_making.tolerance, alone.names, problem);
        if (alone.body == nullptr) {
            const Taken& largest = largestIn(chains);
            tools.tooLarge = TooLarge{largest.size,
                                      atMost({chains, sizes, runsOn}, largest.size, UpTo::AllOfIt)};
            problem = tools.tooLarge->smaller
                          ? cannot(largest, "its blend would run into itself")
                          : std::string("the ") + (m_making.round ? "fillet" : "chamfer") +
                                " of the edge " + alone.edge + " is not a sound body: " + problem;
        }
        return alone;
    }

    /// The kind of surface that @p surface is, as far as it goes: itself, or what a B-spline runs
    /// along; one of no kind is itself.
    const geo::Surface& kindOf(const geo::Surface& surface) const {
        const auto* spline = dynamic_cast<const geo::NurbsSurface*>(&surface);
        if (spline == nullptr) return surface;
        const auto [at, isNew] = m_kinds.try_emplace(spline);
        if (isNew) at->second = exact::kindOf(*spline, m_making.tolerance);
        return at->second ? *at->second : surface;
    }

    /// Whether a blend's band keeps to one side of @p surface, which it goes over into, wherever
    /// there is a face on that: both a ball and what is straight across do of a plane; and a ball
    /// that is rounder than those, as every one is that rolls on them, of a cylinder, a sphere and
    /// the one nappe of a cone.
    bool staysOff(const Band& band, const geo::Surface& surface) const {
        const geo::Surface& kind = kindOf(surface);
        switch (kind.kind()) {
            case geo::SurfaceKind::Plane:
                return true;
            case geo::SurfaceKind::Cylinder:
            case geo::SurfaceKind::Sphere:
                return band.rolled;
            case geo::SurfaceKind::Cone:
                // A B-spline does not go past the apex.
                return band.rolled &&
                       (&kind != &surface ||
                        1 == std::count_if(m_making.part.faces.begin(), m_making.part.faces.end(),
                                           [&](const FaceDomain& each) {
                                               return each.face->exactSurface.get() == &surface;
                                           }));
            case geo::SurfaceKind::Torus:
            case geo::SurfaceKind::Nurbs:
                return band.rolled && isNowhereNearer(band, surface);
        }
        return false;
    }

    /// Whether no place of @p surface is nearer the path of the ball that leaves @p band than those
    /// where the ball touches its faces: then it does not come through what the ball leaves.
    bool isNowhereNearer(const Band& band, const geo::Surface& surface) const {
        return isPassed(band, [&](const Vec3& centre, double radius) {
            const Vec2 uv = surface.invert(centre);
            return centre.distanceTo(surface.evaluate(uv.x, uv.y)) >= radius;
        });
    }

    /// The same of each face of the part that is on @p surface.
    bool isClearOfAllOn(const Band& band, const geo::Surface& surface) const {
        return std::all_of(
            m_making.part.faces.begin(), m_making.part.faces.end(), [&](const FaceDomain& each) {
                return each.face->exactSurface.get() != &surface || isClearOf(band, each);
            });
    }

    /// The same of one: where its surface is nearer, that is beyond its border, and the border is
    /// no nearer.
    bool isClearOf(const Band& band, const FaceDomain& face) const {
        const geo::Surface& surface = *face.face->exactSurface;
        if (!band.rolled || !hasOneNearest(surface, band)) return false;
        const auto isOff = [&](const topo::HalfEdge& h, const Vec3& centre, double radius) {
            const topo::Edge& edge = *h.edge;
            const geo::Curve3& curve = *edge.exactCurve;
            double t = curve.closestParameter(centre);
            if (!curve.periodic()) {
                t = std::clamp(t, std::min(edge.curveStart, edge.curveEnd),
                               std::max(edge.curveStart, edge.curveEnd));
            }
            return curve.evaluate(t).distanceTo(centre) >= radius;
        };
        return isPassed(band, [&](const Vec3& centre, double radius) {
            const Vec2 uv = surface.invert(centre);
            if (centre.distanceTo(surface.evaluate(uv.x, uv.y)) >= radius) return true;
            if (pointInFace(face, uv, m_making.tolerance.linear) != Where::Outside) return false;
            return std::all_of(face.rings.begin(), face.rings.end(), [&](const auto& ring) {
                return std::all_of(ring.begin(), ring.end(), [&](const topo::HalfEdge* h) {
                    return isOff(*h, centre, radius);
                });
            });
        });
    }

    /// Whether a face on @p surface is nearest a ball that leaves @p band by where the surface is,
    /// or by its border: not on the other side of what is rounder than the ball.
    static bool hasOneNearest(const geo::Surface& surface, const Band& band) {
        const double radius = radiusOf(band);
        switch (surface.kind()) {
            case geo::SurfaceKind::Plane:
            case geo::SurfaceKind::Nurbs:
                return true;
            case geo::SurfaceKind::Cylinder:
                return static_cast<const geo::Cylinder&>(surface).radius() >= radius;
            case geo::SurfaceKind::Sphere:
                return static_cast<const geo::Sphere&>(surface).radius() >= radius;
            default:
                return false;
        }
    }

    /// The radius of the ball that leaves @p band; nothing where that has no path.
    static double radiusOf(const Band& band) {
        if (!band.path.curve || !band.touches[0].curve) return 0.0;
        const double at = band.touches[0].from;
        return band.path.curve->evaluate(at).distanceTo(band.touches[0].curve->evaluate(at));
    }

    /// Whether @p passes says so of the ball that leaves @p band all along its path: of its centre
    /// there, and how near that may come.
    template <class Passes>
    bool isPassed(const Band& band, const Passes& passes) const {
        if (!band.path.curve || !band.touches[0].curve || !band.touches[1].curve) return false;
        const double lo = std::min(band.touches[0].from, band.touches[1].from);
        const double hi = std::max(band.touches[0].to, band.touches[1].to);
        const double radius = radiusOf(band);
        // As close as half the ball, but for a long path that would be more than it is worth.
        const double length = band.path.curve->derivatives(0.5 * (lo + hi)).d1.length() * (hi - lo);
        const int places = std::clamp(static_cast<int>(2.0 * length / radius), 2 * kPlaces, 200);
        for (int i = 0; i <= places; ++i) {
            const Vec3 centre = band.path.curve->evaluate(lo + (hi - lo) * i / places);
            if (!passes(centre, radius - kOffAPlane * m_making.tolerance.linear)) return false;
        }
        return true;
    }

    /// Whether a blend's band is on one side of @p surface from end to end, though it may touch it:
    /// no ball of it reaches through that, and no straight line across it, whose two ends are on
    /// one side of a plane.
    bool passes(const Band& band, const geo::Surface& of) const {
        const geo::Surface& surface = kindOf(of);
        const bool isPlane = surface.kind() == geo::SurfaceKind::Plane;
        if (surface.kind() == geo::SurfaceKind::Nurbs || (!band.rolled && !isPlane)) return false;
        if (!band.touches[0].curve || !band.touches[1].curve) return false;
        if (band.rolled && !band.path.curve) return false;
        const auto offAt = [&](const Vec3& at) {
            const Vec2 uv = surface.invert(at);
            return (at - surface.evaluate(uv.x, uv.y)).dot(surface.normal(uv.x, uv.y));
        };
        // How far from it the least is of what is there, on either side.
        const auto from = [&](double t, double side) {
            const Vec3 left = band.touches[0].curve->evaluate(t);
            if (!band.rolled) {
                return std::min(side * offAt(left),
                                side * offAt(band.touches[1].curve->evaluate(t)));
            }
            const Vec3 centre = band.path.curve->evaluate(t);
            return side * offAt(centre) - centre.distanceTo(left);
        };
        const double lo = std::min(band.touches[0].from, band.touches[1].from);
        const double hi = std::max(band.touches[0].to, band.touches[1].to);
        // By what is off it, where it touches it all along.
        const double middle = 0.5 * (lo + hi);
        const double off = band.rolled ? offAt(band.path.curve->evaluate(middle))
                                       : offAt(band.touches[0].curve->evaluate(middle)) +
                                             offAt(band.touches[1].curve->evaluate(middle));
        const double side = off >= 0.0 ? 1.0 : -1.0;
        // Closer and closer to its ends, where it is to touch: there the first that it leaves by is
        // what tells.
        const double least = -kOffAPlane * m_making.tolerance.linear;
        for (int i = 1; i <= kPlaces; ++i) {
            const double by = 0.5 * (hi - lo) * i / kPlaces;
            if (from(lo + by, side) < least || from(hi - by, side) < least) return false;
        }
        for (double by = 0.5 * (hi - lo) / kPlaces; by > 1e-6 * (hi - lo); by *= 0.5) {
            if (from(lo + by, side) < least || from(hi - by, side) < least) return false;
        }
        return from(lo, side) >= least && from(hi, side) >= least;
    }

    /// Whether @p one and @p other run on into one another at a corner.
    static bool touch(const Alone& one, const Alone& other) {
        return other.body != nullptr &&
               std::any_of(one.corners.begin(), one.corners.end(), [&](const topo::Vertex* corner) {
                   return std::find(other.corners.begin(), other.corners.end(), corner) !=
                          other.corners.end();
               });
    }

    /// Joins @p other to @p one.
    static void join(Alone& one, Alone other, std::string& problem) {
        const auto add = [](auto& to, const auto& from) {
            to.insert(to.end(), from.begin(), from.end());
        };
        add(one.names, other.names);
        add(one.corners, other.corners);
        add(one.touching, other.touching);
        BooleanResult both = combine(*one.body, *other.body, BooleanType::Union, one.touching);
        other.body.reset();
        if (both.outcome != BooleanOutcome::Made || both.bodies.size() != 1) {
            problem = "the blend of the edge " + other.edge +
                      " could not be joined to those it meets" +
                      (both.reason.empty() ? std::string() : ": " + both.reason);
            return;
        }
        one.body = std::move(both.bodies.front());
        for (const std::string& name : one.names) {
            const auto left = std::count_if(
                one.body->faces().begin(), one.body->faces().end(),
                [&](const topo::Face& face) { return face.alive && face.topoId.tag() == name; });
            if (left != 1) {
                problem = name + " would be cut away, or in two, by the others it meets";
                return;
            }
        }
    }

    /// What is to be one body: its chains, how large each is to be, and whether its corners are cut
    /// by the others.
    struct Wanted {
        const std::vector<Chain>& chains;
        const std::vector<Sizes>& sizes;
        const std::function<bool(const topo::Vertex&)>& runsOn;
    };

    /// How far a body is made to see whether it can be.
    enum class UpTo { ItsBands, ItsCorners, AllOfIt };

    /// Whether @p wanted can be made up to @p upTo, with those of its chains that are of @p own
    /// size of @p size instead.
    bool fits(const Wanted& wanted, const Sizes& own, const Sizes& size, UpTo upTo) const {
        std::vector<Sizes> sizes = wanted.sizes;
        for (Sizes& each : sizes) {
            if (each == own) each = size;
        }
        Web web = webOf(wanted.chains, sizes, wanted.runsOn, m_making);
        if (web.problem.empty() && upTo != UpTo::ItsBands) finish(web, m_making);
        if (!web.problem.empty() || upTo != UpTo::AllOfIt) return web.problem.empty();
        std::vector<std::string> names;
        std::string problem;
        return bodyOf(web, m_naming, m_making.tolerance, names, problem) != nullptr;
    }

    /// That @p one, one of @p wanted, cannot be blended for @p reason.
    std::string cannot(const Taken& one, const std::string& reason) const {
        return "the edge " + nameOf(one.edge()) +
               (one.followed ? ", which carries on from one that is chosen," : "") + " cannot be " +
               (m_making.round ? "rounded" : "bevelled") + " by " +
               (one.stops.empty() ? "" : "up to ") + sizeSaid(one.size) + ": " + reason;
    }

    /// Of the sizes in the proportion of @p own, and with it those of the same size, the others as
    /// they are, the largest that @p wanted can be made of up to @p upTo; none where there is none.
    /// What fits need not be all that is smaller than the largest that does.
    std::optional<Sizes> atMost(const Wanted& wanted, const Sizes& own, UpTo upTo) const {
        const bool even = own[0] == own[1];
        const auto withLeft = [&](double left) { return Sizes{left, own[1] * (left / own[0])}; };
        const auto fitsAt = [&](const Sizes& size, UpTo far) {
            return m_search.of([&] { return fits(wanted, own, size, far); });
        };
        const auto fit = [&](double left) { return fitsAt(withLeft(left), upTo); };
        // One that leaves a face about as wide as can be told is no help: none is looked for there.
        const double least = 2.0 * kNarrow * m_making.tolerance.linear;
        double most = 0.0;
        // None is larger than the part.
        double over = own[0] * std::min(1.0, m_making.reach / std::max(own[0], own[1]));
        const bool all = upTo == UpTo::AllOfIt;
        for (int i = 0; i < (all ? kBodies : kHalvings) && over > least; ++i) {
            if (over - most <= kFine * least || !m_search.mayGoOn()) break;
            const double middle = 0.5 * (most + over);
            (fit(middle) ? most : over) = middle;
        }
        if (all) most *= kClear;
        if (!(most > least)) return std::nullopt;
        double left = shortOf(most, fit);
        for (int i = 0; i < kTries; ++i) {
            // Said in few digits the proportion is another, which may not fit where that did.
            const Sizes size = {left, even ? left : shorter(withLeft(left)[1])};
            // What was found so far, the whole blend of which is still to be tried.
            if (!m_search.mayGoOn()) return size;
            if (fitsAt(size, upTo)) {
                // What its bands and corners allow may still run into itself.
                if (upTo != UpTo::AllOfIt && !fitsAt(size, UpTo::AllOfIt)) {
                    if (const auto less = atMost(wanted, own, UpTo::AllOfIt)) return less;
                }
                return size;
            }
            left = shorter(left * kLess);
        }
        return std::nullopt;
    }

    /// Whether @p wanted cannot be made as @p web has it for being too large, and what may do.
    std::optional<TooLarge> tooLarge(const Wanted& wanted, const Web& web) const {
        if (!web.tooLarge) return std::nullopt;
        const Sizes& size = web.pieces[web.at].one.size;
        // What it crosses at its corners is looked at where it came as far as that.
        const bool isCrossed =
            webOf(wanted.chains, wanted.sizes, wanted.runsOn, m_making).problem.empty();
        return TooLarge{size, atMost(wanted, size, isCrossed ? UpTo::ItsCorners : UpTo::ItsBands)};
    }

    static const Taken& largestIn(const std::vector<Chain>& chains) {
        const Taken* largest = &chains.front().edges.front();
        for (const Chain& chain : chains) {
            const Taken& one = chain.edges.front();
            if (one.size[0] > largest->size[0]) largest = &one;
        }
        return *largest;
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
        if (std::abs(round - most) <= 2.0 * m_making.tolerance.linear && fits(round)) return round;
        return shorter(most - kNarrow * m_making.tolerance.linear);
    }

    Making m_making;
    const Naming& m_naming;
    Search& m_search;
    /// What each B-spline that was asked about runs along; null where it is of no kind.
    mutable std::map<const geo::NurbsSurface*, std::unique_ptr<geo::Surface>> m_kinds;
};

}  // namespace

std::string sizeSaid(const Sizes& size) {
    // A radius a hair too large is told from the largest there can be.
    constexpr int kDigits = 10;
    std::ostringstream out;
    out.precision(kDigits);
    out << size[0];
    if (size[0] != size[1]) out << " and " << size[1];
    return out.str();
}

Tools toolsOf(const Operand& part, const Group& group, const Naming& naming,
              const math::ModelTolerance& tolerance, Search& search) {
    return Maker(part, naming, tolerance, search).of(group);
}

}  // namespace hz::model::exact
