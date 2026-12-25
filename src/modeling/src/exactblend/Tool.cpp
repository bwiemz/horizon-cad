#include "Tool.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <map>
#include <set>
#include <sstream>
#include <utility>
#include <vector>

#include "Across.h"
#include "Band.h"
#include "Corner.h"
#include "Web.h"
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
/// The digits of a length in what is said to a person: a radius a hair too large is told from the
/// largest there can be.
constexpr int kDigits = 10;

std::string lengthSaid(double length) {
    std::ostringstream out;
    out.precision(kDigits);
    out << length;
    return out.str();
}

/// How the blends that end at a corner end there.
enum class Meets {
    Stops,  ///< one, on the faces there
    Goes,   ///< in the others: two in a mitre, more in a ball's piece
    RunsOn  ///< each as if alone, until the others cut it
};

class Maker {
public:
    Maker(const Operand& part, const Naming& naming, const math::ModelTolerance& tolerance)
        : m_making{part, naming.round, tolerance, 2.0 * part.bounds.diagonal()}, m_naming(naming) {}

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
            alone.push_back(made(own, corners, tools.problem));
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
                    if (!tools.problem.empty()) return tools;
                    joined = true;
                }
                left.push_back(std::move(alone[i]));
            }
            alone = std::move(left);
        }
        tools.all.reserve(alone.size());
        for (Alone& each : alone) {
            tools.all.push_back({std::move(each.body), each.convex, std::move(each.names),
                                 std::move(each.touching)});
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
               const std::map<const topo::Vertex*, Meets>& corners, std::string& problem) const {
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
            problem = why(chains, sizes, runsOn, web);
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
        for (const Web::Piece& piece : web.pieces) {
            for (const std::size_t i : {0u, 1u}) {
                const topo::HalfEdge& along = *piece.one.along;
                const geo::Surface* on = (i == 0 ? along : *along.twin).face->exactSurface.get();
                if (piece.band.touches[i].curve && staysOff(piece.band, *on)) {
                    alone.touching.emplace_back(piece.band.surface.get(), on);
                }
            }
        }
        alone.convex = web.pieces.front().band.convex;
        alone.body = bodyOf(web, m_naming, m_making.tolerance, alone.names, problem);
        if (alone.body == nullptr) {
            problem = std::string("the ") + (m_making.round ? "fillet" : "chamfer") +
                      " of the edge " + alone.edge + " is not a sound body: " + problem;
        }
        return alone;
    }

    /// Whether a blend's band keeps to one side of @p surface, which it goes over into, wherever
    /// there is a face on that: both a ball and what is straight across do of a plane; and a ball
    /// that is rounder than those, as every one is that rolls on them, of a cylinder, a sphere and
    /// the one nappe of a cone.
    bool staysOff(const Band& band, const geo::Surface& surface) const {
        switch (surface.kind()) {
            case geo::SurfaceKind::Plane:
                return true;
            case geo::SurfaceKind::Cylinder:
            case geo::SurfaceKind::Sphere:
                return band.rolled;
            case geo::SurfaceKind::Cone:
                return band.rolled &&
                       1 == std::count_if(m_making.part.faces.begin(), m_making.part.faces.end(),
                                          [&](const FaceDomain& each) {
                                              return each.face->exactSurface.get() == &surface;
                                          });
            case geo::SurfaceKind::Torus:
            case geo::SurfaceKind::Nurbs:
                return false;
        }
        return false;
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

    /// What is said of @p chains, which cannot be blended by @p asked as @p web has it.
    std::string why(const std::vector<Chain>& chains, const std::vector<Sizes>& asked,
                    const std::function<bool(const topo::Vertex&)>& runsOn, const Web& web) const {
        const Taken& one = web.pieces[web.at].one;
        const Sizes& own = one.size;
        const bool even = own[0] == own[1];
        const auto said = [&](const Sizes& size) {
            return lengthSaid(size[0]) + (even ? "" : " and " + lengthSaid(size[1]));
        };
        std::string text = "the edge " + nameOf(one.edge()) +
                           (one.followed ? ", which carries on from one that is chosen," : "") +
                           " cannot be " + (m_making.round ? "rounded" : "bevelled") + " by " +
                           (one.stops.empty() ? "" : "up to ") + said(own) + ": " + web.problem;
        if (!web.tooLarge) return text;
        // In the same proportion, and with it those of the same size: the others as they are.
        const auto withLeft = [&](double left) { return Sizes{left, own[1] * (left / own[0])}; };
        const auto fits = [&](const Sizes& size) {
            std::vector<Sizes> sizes = asked;
            for (Sizes& each : sizes) {
                if (each == own) each = size;
            }
            return webOf(chains, sizes, runsOn, m_making).problem.empty();
        };
        const double most = largestThat([&](double left) { return fits(withLeft(left)); }, own[0]);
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
        if (std::abs(round - most) <= 2.0 * m_making.tolerance.linear && fits(round)) return round;
        const double less = most - 100.0 * m_making.tolerance.linear;
        return less > 0.0 ? shorter(less) : most;
    }

    Making m_making;
    const Naming& m_naming;
};

}  // namespace

Tools toolsOf(const Operand& part, const Group& group, const Naming& naming,
              const math::ModelTolerance& tolerance) {
    return Maker(part, naming, tolerance).of(group);
}

}  // namespace hz::model::exact
