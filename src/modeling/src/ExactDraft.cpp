#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <exception>
#include <iterator>
#include <map>
#include <memory>
#include <numeric>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "exactblend/AtOrigin.h"
#include "exactblend/Crossing.h"
#include "exactblend/Net.h"
#include "exactblend/Reface.h"
#include "exactblend/Rolled.h"
#include "exactblend/Slant.h"
#include "exactboolean/Operand.h"
#include "exactboolean/Places.h"
#include "exactboolean/Work.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/math/Constants.h"
#include "horizon/modeling/BooleanOp.h"
#include "horizon/modeling/ExactBlend.h"
#include "horizon/modeling/ExactReface.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/topology/ExactTolerance.h"

namespace hz::model::exact {

using math::Vec3;

namespace {

/// What the faces of the fillets that are made again are named by until they have their old names.
const char* const kAgain = "draft-again";
/// How far past the end of what leans a round may go along it, by its radius.
constexpr double kRoll = 3.0;

std::size_t at(int i) {
    return static_cast<std::size_t>(i);
}

RefaceResult refused(std::string why) {
    RefaceResult result;
    result.reason = std::move(why);
    return result;
}

std::string nameOf(const topo::Face& face) {
    return face.topoId.tag();
}

/// The faces of a part, by number, and what they are to one another.
class Faces {
public:
    explicit Faces(const Operand& part) : m_part(part) {
        for (std::size_t f = 0; f < part.faces.size(); ++f) {
            m_number.emplace(part.faces[f].face, static_cast<int>(f));
            m_radius.push_back(
                rolledRadius(part.faces[f], topo::exactTolerance(*part.solid)).value_or(0.0));
        }
    }

    int count() const { return static_cast<int>(m_part.faces.size()); }
    const FaceDomain& domain(int number) const { return m_part.faces[at(number)]; }
    const topo::Face& face(int number) const { return *domain(number).face; }
    /// Of the ball that it is a round of, as rolledRadius() gives it: below 0 where that rolled
    /// outside; 0 for a face that is none.
    double radius(int number) const { return m_radius[at(number)]; }

    /// Runs @p run on each half-edge of a face's border, with the number of the face beyond it.
    template <class Do>
    void eachSide(int number, const Do& run) const {
        for (const auto& ring : domain(number).rings) {
            for (const topo::HalfEdge* h : ring) {
                const topo::Face* other = h->twin->face;
                if (other != h->face) run(*h, m_number.at(other));
            }
        }
    }

    /// Whether it is what a ball left that rolled between two faces, or, in a corner, rolls over
    /// from one round into the others.
    bool isRound(int number) const {
        if (radius(number) == 0.0) return false;
        std::set<int> along;
        std::set<int> into;
        bool isAllSmooth = true;
        eachSide(number, [&](const topo::HalfEdge& h, int other) {
            if (wentAlong(h, radius(number))) along.insert(other);
            if (isSmooth(*h.edge)) {
                into.insert(other);
            } else {
                isAllSmooth = false;
            }
        });
        return along.size() > 1 || (isAllSmooth && into.size() > 1);
    }

private:
    const Operand& m_part;
    std::map<const topo::Face*, int> m_number;
    std::vector<double> m_radius;
};

/// A round along what leans: it goes, and is made again.
struct Round {
    std::string name;
    double radius = 0.0;
    std::optional<Vec3> centre;     ///< of a ball
    std::set<std::string> joins{};  ///< the rounds that go over into it, less their numbers
};

/// A place on an edge of a body.
struct Spot {
    const topo::Edge* on = nullptr;  ///< null once there is none that it is on
    Vec3 at;
};

/// An edge that a round is along when it is not there.
struct Sharp {
    std::string between;  ///< its name, less the number that tells it from others of its two faces
    Spot place;           ///< on it, in the part as that is by now
    Vec3 was;             ///< where that was before the sides leaned
    double radius = 0.0;  ///< of its round
    std::string name;     ///< of its round's face
};

/// Those that were made together.
struct Rounds {
    std::vector<Round> all;
    std::vector<Sharp> edges;
};

/// @p tag less the number at its end that tells one of several from the others.
std::string unnumbered(const std::string& tag) {
    const std::size_t at = tag.rfind('#');
    if (at == std::string::npos || at + 1 == tag.size() ||
        tag.find_first_not_of("0123456789", at + 1) != std::string::npos) {
        return tag;
    }
    return tag.substr(0, at);
}

/// What a face's name says of the feature that made it, where it is of a blend.
std::string makerOf(const std::string& name) {
    const std::size_t at = std::min(name.find("/fillet/"), name.find("/blend/"));
    return at == std::string::npos ? "" : name.substr(0, at);
}

class Drafting {
public:
    Drafting(const topo::Solid& part, const Slant& slant)
        : m_part(part), m_slant(slant), m_tolerance(topo::exactTolerance(part)) {}

    RefaceResult made() {
        const Operand laid = prepare(m_part, m_tolerance);
        if (!laid.problem.empty()) return refused(laid.problem);
        const Faces faces(laid);
        for (int f = 0; f < faces.count(); ++f) {
            if (isSide(faces.domain(f), m_slant, m_tolerance)) {
                m_sides.insert(nameOf(faces.face(f)));
            }
        }
        leaveRounds(faces);
        if (m_sides.empty()) {
            RefaceResult result = refused("no face of it stands along the pull");
            result.isWithoutSides = true;
            return result;
        }
        if (m_slant.rate == 0.0) return with({});
        // A round that a side goes over into in the neutral plane goes along with that where it
        // can, as it does wherever else the plane is; else it stays, with an edge between them.
        RefaceResult result;
        for (const Taken taken : {Taken::All, Taken::ButStill, Taken::WithUpright}) {
            const std::optional<std::vector<Rounds>> rounds = roundsOf(faces, taken);
            if (!rounds) continue;
            RefaceResult made = inAnyOrder(*rounds);
            if (made.outcome != BooleanOutcome::Refused) return made;
            if (result.reason.empty()) result = std::move(made);
        }
        return result;
    }

private:
    const topo::Solid& m_part;
    Slant m_slant;
    math::ModelTolerance m_tolerance;
    std::set<std::string> m_sides;

    /// Which rounds are made again: those that go over into the sides; but for the ones that do so
    /// in the neutral plane alone; or with the upright ones too, sides themselves, that were made
    /// in one with any of them or that one comes to.
    enum class Taken { All, ButStill, WithUpright };

    /// with() @p rounds, those of several features in the order of the part's faces, which is
    /// mostly theirs, or else in the other; or at once, where they are of one radius: one ball
    /// leaves them all.
    RefaceResult inAnyOrder(std::vector<Rounds> rounds) const {
        RefaceResult result = with(rounds);
        if (result.outcome != BooleanOutcome::Refused || rounds.size() < 2) return result;
        std::reverse(rounds.begin(), rounds.end());
        RefaceResult other = with(rounds);
        if (other.outcome != BooleanOutcome::Refused) return other;
        Rounds all;
        for (Rounds& each : rounds) {
            std::move(each.all.begin(), each.all.end(), std::back_inserter(all.all));
        }
        const double radius = all.all.front().radius;
        if (std::all_of(all.all.begin(), all.all.end(), [&](const Round& round) {
                return std::abs(round.radius - radius) <= m_tolerance.linear;
            })) {
            other = with({std::move(all)});
        }
        return other.outcome != BooleanOutcome::Refused ? std::move(other) : std::move(result);
    }

    bool isSideFace(const topo::Face& face) const { return m_sides.count(nameOf(face)) != 0; }

    /// Takes from the sides the rounds that go along what is none: one that is there because of two
    /// faces goes where they go.
    void leaveRounds(const Faces& faces) {
        for (bool isAny = true; isAny;) {
            isAny = false;
            for (int f = 0; f < faces.count(); ++f) {
                if (!isSideFace(faces.face(f)) || !faces.isRound(f)) continue;
                bool goesAlongOther = false;
                faces.eachSide(f, [&](const topo::HalfEdge& h, int other) {
                    if (!isSideFace(faces.face(other)) && !isStill(*h.edge) &&
                        wentAlong(h, faces.radius(f))) {
                        goesAlongOther = true;
                    }
                });
                if (!goesAlongOther) continue;
                m_sides.erase(nameOf(faces.face(f)));
                isAny = true;
            }
        }
    }

    /// The rounds that go over into the sides, and those that lie on one of them or meet one at
    /// the end of an edge, by the features that made them, in the order of the part's faces.
    /// Nothing where those of @p which are the same as Taken::All.
    std::optional<std::vector<Rounds>> roundsOf(const Faces& faces, Taken which) const {
        bool isAnyOther = which == Taken::All;
        std::set<int> taken;
        std::vector<int> found;
        const auto take = [&](int f) {
            if (taken.insert(f).second) found.push_back(f);
        };
        for (int f = 0; f < faces.count(); ++f) {
            if (!isSideFace(faces.face(f))) continue;
            faces.eachSide(f, [&](const topo::HalfEdge& h, int other) {
                if (!isSmooth(*h.edge) || isSideFace(faces.face(other))) return;
                if (isStill(*h.edge)) {
                    if (!faces.isRound(other)) return;
                    if (which == Taken::ButStill) {
                        isAnyOther = true;
                        return;
                    }
                }
                if (!faces.isRound(other)) throw Refusal{cannotFollow(faces.face(other), *h.face)};
                take(other);
            });
        }
        const auto takeThoseBeside = [&] {
            while (!found.empty()) {
                const int f = found.back();
                found.pop_back();
                faces.eachSide(f, [&](const topo::HalfEdge& h, int other) {
                    // What it goes along was there before it.
                    if (isSideFace(faces.face(other)) || wentAlong(h, faces.radius(f))) return;
                    if (faces.isRound(other)) take(other);
                });
            }
        };
        takeThoseBeside();
        for (bool isMore = which == Taken::WithUpright; isMore;) {
            isMore = false;
            std::set<std::string> makers;
            for (const int f : taken) makers.insert(makerOf(nameOf(faces.face(f))));
            for (int f = 0; f < faces.count(); ++f) {
                const std::string maker = makerOf(nameOf(faces.face(f)));
                if (maker.empty() || taken.count(f) != 0 || !isSideFace(faces.face(f)) ||
                    !faces.isRound(f)) {
                    continue;
                }
                bool isBesideOne = makers.count(maker) != 0;
                faces.eachSide(f, [&](const topo::HalfEdge&, int other) {
                    isBesideOne = isBesideOne || taken.count(other) != 0;
                });
                if (!isBesideOne) continue;
                take(f);
                isMore = true;
                isAnyOther = true;
            }
            takeThoseBeside();
        }
        if (!isAnyOther) return std::nullopt;
        std::vector<Rounds> all;
        std::map<std::string, std::size_t> byMaker;
        for (const int f : taken) {
            const topo::Face& face = faces.face(f);
            const auto [maker, isNew] = byMaker.emplace(makerOf(nameOf(face)), all.size());
            if (isNew) all.emplace_back();
            Round round{nameOf(face), std::abs(faces.radius(f)), std::nullopt};
            if (face.exactSurface->kind() == geo::SurfaceKind::Sphere) {
                round.centre = static_cast<const geo::Sphere&>(*face.exactSurface).frame().origin;
                faces.eachSide(f, [&](const topo::HalfEdge& h, int other) {
                    if (isSmooth(*h.edge))
                        round.joins.insert(unnumbered(nameOf(faces.face(other))));
                });
            }
            all[maker->second].all.push_back(std::move(round));
        }
        return all;
    }

    static std::string cannotFollow(const topo::Face& face, const topo::Face& side) {
        return nameOf(face) + " goes over smoothly into " + nameOf(side) +
               ", and is no round that can follow it";
    }

    /// Whether @p edge is in the neutral plane, so that it stays where it is.
    bool isStill(const topo::Edge& edge) const {
        for (int i = 0; i <= 4; ++i) {
            const double t = edge.curveStart + (edge.curveEnd - edge.curveStart) * i / 4.0;
            if (!(std::abs(m_slant.heightOf(edge.exactCurve->evaluate(t))) <= m_tolerance.linear)) {
                return false;
            }
        }
        return true;
    }

    /// The part drafted, its @p rounds taken off from the last to the first and made again in
    /// their order.
    RefaceResult with(std::vector<Rounds> rounds) const {
        std::unique_ptr<topo::Solid> now;
        Spots spots;
        for (const topo::Edge& edge : m_part.edges()) {
            if (edge.alive) spots.emplace(&edge, Spot{&edge, middleOf(edge)});
        }
        const auto follow = [&](const Refaced& made, bool leans) {
            std::map<const topo::Edge*, const Fate*> fates;
            for (const Fate& fate : made.fates) {
                for (const topo::Edge* edge : fate.was) fates.emplace(edge, &fate);
            }
            const auto go = [&](Spot& spot) {
                const auto found = fates.find(spot.on);
                followed(spot, found == fates.end() ? nullptr : found->second, leans);
            };
            for (auto& [edge, spot] : spots) go(spot);
            for (Rounds& each : rounds) {
                for (Sharp& sharp : each.edges) go(sharp.place);
            }
        };
        for (auto each = rounds.rbegin(); each != rounds.rend(); ++each) {
            Refaced bare = without(*each, now ? *now : m_part);
            if (!bare.body) return refused(bare.problem);
            std::vector<Sharp> edges = std::move(each->edges);
            each->edges.clear();
            follow(bare, false);
            each->edges = std::move(edges);
            now = std::move(bare.body);
        }
        double largest = 0.0;
        for (const Rounds& each : rounds) {
            for (const Round& round : each.all) largest = std::max(largest, round.radius);
        }
        Refaced leaned = leaning(now ? *now : m_part, kRoll * largest);
        if (!leaned.body) return refused(leaned.problem);
        for (Rounds& each : rounds) {
            for (Sharp& sharp : each.edges) sharp.was = sharp.place.at;
        }
        follow(leaned, true);
        const Operand laid = prepare(*leaned.body, m_tolerance);
        if (!laid.problem.empty()) return refused(laid.problem);
        if (const std::string both = crossingIn(laid, m_tolerance); !both.empty()) {
            return refused(both + " run into one another");
        }
        RefaceResult result;
        result.bodies = Pattern::separate(*leaned.body);
        for (const Rounds& each : rounds) {
            stopIfCancelled();
            if (std::string why = roundAgain(result.bodies, each); !why.empty()) {
                return refused(std::move(why));
            }
        }
        if (std::string why = lostFrom(result.bodies); !why.empty()) return refused(std::move(why));
        nameAsBefore(result.bodies, placesOf(spots, rounds));
        result.outcome = BooleanOutcome::Made;
        return result;
    }

    /// The body of @p net with its faces as they are, but for what @p run makes of them.
    template <class Do>
    Refaced moved(Net net, const Do& run) const {
        std::vector<NewFace> made;
        made.reserve(net.faces.size());
        for (const Net::Face& face : net.faces) {
            NewFace& one = made.emplace_back();
            one.surface = face.was->exactSurface;
            one.reversed = face.was->reversed;
            one.name = nameOf(*face.was);
            one.isMoved = false;
            run(*face.was, one);
        }
        RefaceRules how;
        how.along = [this](const Vec3& p, const Vec3& out) { return m_slant.moved(p, out); };
        // What is no side has no more of the part's cross-sections than it had.
        how.strays = [this](const Vec3& was, const Vec3& p) {
            return std::abs(m_slant.heightOf(p) - m_slant.heightOf(was));
        };
        how.keepsAll = true;
        Refaced result = refaced(std::move(net), std::move(made), m_tolerance, how);
        if (!result.body) return result;
        nameEdgesByFaces(*result.body);
        // What stands off by no more than the model's resolution is where it should be.
        for (topo::Edge& edge : result.body->edges()) {
            if (edge.tolerance <= m_tolerance.linear) edge.tolerance = 0.0;
        }
        for (topo::Vertex& vertex : result.body->vertices()) {
            if (vertex.tolerance <= m_tolerance.linear) vertex.tolerance = 0.0;
        }
        return result;
    }

    static Net netOfAll(const topo::Solid& part) {
        std::vector<const topo::Face*> of;
        for (const topo::Face& face : part.faces()) {
            if (face.alive) of.push_back(&face);
        }
        return netOf(of);
    }

    /// @p part without @p rounds, whose edges it finds.
    Refaced without(Rounds& rounds, const topo::Solid& part) const {
        std::map<std::string, double> radii;
        for (const Round& round : rounds.all) radii.emplace(round.name, round.radius);
        Net net = netOfAll(part);
        std::vector<std::string> names;
        names.reserve(net.faces.size());
        for (const Net::Face& face : net.faces) names.push_back(nameOf(*face.was));
        Refaced bare = moved(std::move(net), [&](const topo::Face& was, NewFace& one) {
            if (radii.count(nameOf(was)) != 0) one.surface = nullptr;
        });
        rounds.edges.clear();
        for (const Fate& each : bare.fates) {
            if (each.instead < 0) continue;
            const std::string& name = names[at(each.instead)];
            for (const topo::Edge* edge : each.is) {
                const Vec3 middle = middleOf(*edge);
                rounds.edges.push_back({unnumbered(edge->topoId.tag()), Spot{edge, middle}, middle,
                                        radii.at(name), name});
            }
        }
        return bare;
    }

    static Vec3 middleOf(const topo::Edge& edge) {
        return edge.exactCurve->evaluate(0.5 * (edge.curveStart + edge.curveEnd));
    }

    /// Where the place @p is on @p edge goes when the sides beside it lean, but for how far it goes
    /// along the edge with what is at its ends.
    Vec3 leant(const topo::Edge& edge, const Vec3& is) const {
        Vec3 to = is;
        for (const topo::HalfEdge* h : {edge.halfEdge, edge.halfEdge->twin}) {
            if (!isSideFace(*h->face)) continue;
            const geo::Surface& surface = *h->face->exactSurface;
            const math::Vec2 uv = surface.invert(is);
            const Vec3 out = surface.normal(uv.x, uv.y) * (h->face->reversed ? -1.0 : 1.0);
            to = to + (m_slant.moved(is, out) - is);
        }
        return to;
    }

    /// The nearest place to @p p on @p edge.
    static Nearest nearestIn(const topo::Edge& edge, const Vec3& p) {
        return nearestOn(*edge.exactCurve, std::min(edge.curveStart, edge.curveEnd),
                         std::max(edge.curveStart, edge.curveEnd), p);
    }

    /// Takes @p spot to the body made of the one it is on, with the @p fate of its edge there,
    /// null for one that has none: as far along that where it is one edge still.
    void followed(Spot& spot, const Fate* fate, bool leans) const {
        if (fate == nullptr || fate->is.empty()) {
            spot.on = nullptr;
            return;
        }
        const topo::Edge& was = *spot.on;
        if (leans && fate->was.size() == 1 && fate->is.size() == 1) {
            const topo::Edge& is = *fate->is.front();
            double part =
                (nearestIn(was, spot.at).t - was.curveStart) / (was.curveEnd - was.curveStart);
            // Its half-edge on a face runs as it did.
            if (nameOf(*is.halfEdge->face) != nameOf(*was.halfEdge->face)) part = 1.0 - part;
            spot = {&is,
                    is.exactCurve->evaluate(is.curveStart + part * (is.curveEnd - is.curveStart))};
            return;
        }
        const Vec3 near = leans ? leant(was, spot.at) : spot.at;
        double least = 1e300;
        for (const topo::Edge* is : fate->is) {
            const auto nearest = nearestIn(*is, near);
            if (nearest.distance >= least) continue;
            least = nearest.distance;
            spot = {is, is->exactCurve->evaluate(nearest.t)};
        }
    }

    using Spots = std::map<const topo::Edge*, Spot>;
    /// Where a place on each edge of the part, of which @p spots says what it is on, is now. One
    /// of a round is where that has gone with its edge.
    std::map<const topo::Edge*, Vec3> placesOf(const Spots& spots,
                                               const std::vector<Rounds>& rounds) const {
        std::map<const topo::Edge*, Vec3> places;
        for (const auto& [edge, spot] : spots) {
            Vec3& place = places[edge];
            place = spot.at;
            if (spot.on != nullptr) continue;
            const std::string one = nameOf(*edge->halfEdge->face);
            const std::string other = nameOf(*edge->halfEdge->twin->face);
            double least = 1e300;
            place = leant(*edge, spot.at);
            for (const Rounds& each : rounds) {
                for (const Sharp& sharp : each.edges) {
                    const double off = sharp.was.distanceTo(spot.at);
                    if ((sharp.name != one && sharp.name != other) || off >= least) continue;
                    least = off;
                    place = spot.at + (sharp.place.at - sharp.was);
                }
            }
        }
        return places;
    }

    /// The name of the edge of @p part that @p sharp is now; empty where there is none.
    static std::string edgeOf(const topo::Solid& part, const Sharp& sharp) {
        std::string found;
        double least = 1e300;
        for (const topo::Edge& edge : part.edges()) {
            if (!edge.alive || unnumbered(edge.topoId.tag()) != sharp.between) continue;
            const double off = nearestIn(edge, sharp.place.at).distance;
            if (off < least) {
                least = off;
                found = edge.topoId.tag();
            }
        }
        return found;
    }

    /// @p part, of which no round is left that a side goes over into, with its sides leaning; what
    /// they are of goes on for @p room past them, if there is so much.
    Refaced leaning(const topo::Solid& part, double room) const {
        const Operand laid = prepare(part, m_tolerance);
        if (!laid.problem.empty()) return {nullptr, laid.problem};
        std::map<const topo::Face*, geo::intersect::UvBox> boxes;
        // A B-spline is fitted once, over all of it that is a side's.
        std::map<std::pair<const geo::Surface*, bool>, geo::intersect::UvBox> parts;
        for (const FaceDomain& each : laid.faces) {
            boxes.emplace(each.face, each.box);
            const auto [found, isNew] = parts.emplace(
                std::pair(each.face->exactSurface.get(), each.face->reversed), each.box);
            if (isNew) continue;
            geo::intersect::UvBox& all = found->second;
            all.u = {std::min(all.u.min, each.box.u.min), std::max(all.u.max, each.box.u.max)};
            all.v = {std::min(all.v.min, each.box.v.min), std::max(all.v.max, each.box.v.max)};
        }
        Net net = netOfAll(part);
        for (Net::Edge& edge : net.edges) {
            if (!edge.alive || !edge.smooth || m_slant.rate == 0.0) continue;
            const topo::Face& one = *net.faces[at(edge.faces[0])].was;
            const topo::Face& two = *net.faces[at(edge.faces[1])].was;
            if (isSideFace(one) == isSideFace(two)) continue;
            if (!isStill(*edge.was.front()->edge)) {
                throw Refusal{isSideFace(one) ? cannotFollow(two, one) : cannotFollow(one, two)};
            }
            edge.smooth = false;  // it is an edge now
        }
        std::map<std::pair<const geo::Surface*, bool>, Offset> splines;
        return moved(std::move(net), [&](const topo::Face& was, NewFace& one) {
            if (!isSideFace(was) || m_slant.rate == 0.0) return;
            stopIfCancelled();
            one.isMoved = true;
            const std::pair key(was.exactSurface.get(), was.reversed);
            Offset to;
            if (was.exactSurface->kind() == geo::SurfaceKind::Nurbs) {
                const auto [found, isNew] = splines.emplace(key, Offset());
                if (isNew) {
                    found->second = exact::leaning(was.exactSurface, was.reversed, parts.at(key),
                                                   m_slant, room, m_tolerance);
                }
                to = found->second;
            } else {
                to = exact::leaning(was.exactSurface, was.reversed, boxes.at(&was), m_slant, room,
                                    m_tolerance);
            }
            if (!to.surface) throw Refusal{one.name + " cannot lean so: " + to.problem};
            one.surface = std::move(to.surface);
        });
    }

    /// Makes @p rounds again on @p bodies, along their edges, with the names they had. Why they
    /// cannot be, else empty.
    std::string roundAgain(std::vector<std::unique_ptr<topo::Solid>>& bodies,
                           const Rounds& rounds) const {
        if (rounds.edges.empty()) return "its rounds have no edge left to go along";
        const std::unique_ptr<topo::Solid> part = gather(bodies);
        std::vector<BlendEdge> edges;
        std::map<std::string, std::string> names;  // of the faces to be, by their edges'
        for (const Sharp& sharp : rounds.edges) {
            const std::string edge = edgeOf(*part, sharp);
            if (edge.empty()) return sharp.name + " would have no edge left to go along";
            // What was in two pieces may be in one now.
            if (!names.emplace(std::string(kAgain) + "/fillet/" + edge, sharp.name).second)
                continue;
            edges.push_back({topo::TopologyID::fromTag(edge), sharp.radius});
        }
        BlendResult rounded = fillet(*part, edges, kAgain);
        if (rounded.outcome != BooleanOutcome::Made) {
            return "its rounds have no place along the leaning sides: " + rounded.reason;
        }
        bodies = std::move(rounded.bodies);
        std::set<std::string> had;  // a piece there was is no other one's name
        for (const topo::Face& each : m_part.faces()) {
            if (each.alive) had.insert(nameOf(each));
        }
        std::set<std::string> taken;
        for (const auto& body : bodies) {
            for (const topo::Face& each : body->faces()) {
                if (each.alive) taken.insert(each.topoId.tag());
            }
        }
        const auto nameBefore = [&names](const topo::Face& face) -> std::string {
            const std::string tag = nameOf(face);
            if (tag.rfind(kAgain, 0) != 0) return tag;
            // One that is in several pieces has them numbered.
            auto found = names.find(tag);
            if (found == names.end()) found = names.find(unnumbered(tag));
            return found == names.end() ? "" : found->second;
        };
        for (const auto& body : bodies) {
            std::map<const topo::Face*, std::string> before;
            for (const topo::Face& each : body->faces()) {
                if (!each.alive || nameOf(each).rfind(kAgain, 0) != 0) continue;
                std::string& name = before[&each];
                name = nameBefore(each);
                if (name.empty()) name = ballAt(each, rounds, nameBefore);
            }
            for (topo::Face& each : body->faces()) {
                const auto found = before.find(&each);
                if (found == before.end()) continue;
                const std::string& old = found->second;
                if (old.empty()) return "its rounds would go where there were none";
                std::string name = old;
                for (int i = 1; taken.count(name) != 0 || (name != old && had.count(name) != 0);
                     ++i) {
                    name = unnumbered(old) + "#" + std::to_string(i);
                }
                taken.insert(name);
                each.topoId = topo::TopologyID::fromTag(name);
            }
            nameEdgesByFaces(*body);
        }
        return {};
    }

    /// The name of the ball in a corner that @p made is in the place of, which joins the most of
    /// the rounds that that did, by what @p nameBefore says they were; empty where there is none.
    template <class Before>
    static std::string ballAt(const topo::Face& made, const Rounds& rounds,
                              const Before& nameBefore) {
        if (made.exactSurface->kind() != geo::SurfaceKind::Sphere) return {};
        const Vec3 centre = static_cast<const geo::Sphere&>(*made.exactSurface).frame().origin;
        std::set<std::string> joins;
        std::vector<const topo::Wire*> loops(made.innerLoops.begin(), made.innerLoops.end());
        loops.push_back(made.outerLoop);
        for (const topo::Wire* loop : loops) {
            const topo::HalfEdge* h = loop->halfEdge;
            do {
                if (isSmooth(*h->edge)) joins.insert(unnumbered(nameBefore(*h->twin->face)));
                h = h->next;
            } while (h != loop->halfEdge);
        }
        std::string nearest;
        std::ptrdiff_t most = 0;
        double least = 1e300;
        for (const Round& round : rounds.all) {
            if (!round.centre) continue;
            const auto alike =
                std::count_if(round.joins.begin(), round.joins.end(),
                              [&joins](const std::string& name) { return joins.count(name) != 0; });
            const double off = round.centre->distanceTo(centre);
            if (alike < most || (alike == most && off >= least)) continue;
            most = alike;
            least = off;
            nearest = round.name;
        }
        return nearest;
    }

    /// Why the faces of @p bodies are not those of the part; empty where they are. A round may be
    /// in more pieces than it was, or in fewer.
    std::string lostFrom(const std::vector<std::unique_ptr<topo::Solid>>& bodies) const {
        const auto nameIn = [](const topo::Face& face) {
            const std::string name = nameOf(face);
            return makerOf(name).empty() ? name : unnumbered(name);
        };
        std::set<std::string> left;
        for (const topo::Face& each : m_part.faces()) {
            if (each.alive) left.insert(nameIn(each));
        }
        const std::set<std::string> all = left;
        std::set<std::string> seen;
        for (const auto& body : bodies) {
            for (const topo::Face& each : body->faces()) {
                if (!each.alive) continue;
                if (all.count(nameIn(each)) == 0) return nameOf(each) + " would be new";
                if (!seen.insert(nameOf(each)).second)
                    return nameOf(each) + " would be there twice";
                left.erase(nameIn(each));
            }
        }
        return left.empty() ? "" : *left.begin() + " would have no place left";
    }

    /// The faces beside @p edge, by their names, those of a round's pieces alike.
    static std::pair<std::string, std::string> beside(const topo::Edge& edge) {
        const auto nameIn = [](const topo::Face& face) {
            const std::string name = nameOf(face);
            return makerOf(name).empty() ? name : unnumbered(name);
        };
        std::pair<std::string, std::string> faces(nameIn(*edge.halfEdge->face),
                                                  nameIn(*edge.halfEdge->twin->face));
        if (faces.second < faces.first) std::swap(faces.first, faces.second);
        return faces;
    }

    using Beside = std::pair<std::string, std::string>;
    /// Edges that are one line: each goes on from another where nothing but a seam comes to them.
    using Line = std::vector<const topo::Edge*>;

    /// The lines that @p edges are, by the faces beside them.
    static std::map<Beside, std::vector<Line>> linesOf(const Line& edges) {
        std::map<const topo::Vertex*, std::vector<std::size_t>> ends;
        std::vector<Beside> faces;
        faces.reserve(edges.size());
        for (std::size_t e = 0; e < edges.size(); ++e) {
            faces.push_back(beside(*edges[e]));
            if (faces[e].first == faces[e].second) continue;
            ends[edges[e]->halfEdge->origin].push_back(e);
            ends[edges[e]->halfEdge->twin->origin].push_back(e);
        }
        std::vector<std::size_t> of(edges.size());  // the first of its line, or one nearer to that
        std::iota(of.begin(), of.end(), std::size_t{0});
        const auto firstOf = [&of](std::size_t e) {
            while (of[e] != e) e = of[e];
            return e;
        };
        for (const auto& [corner, there] : ends) {
            if (there.size() != 2 || faces[there[0]] != faces[there[1]]) continue;
            const std::size_t one = firstOf(there[0]);
            const std::size_t other = firstOf(there[1]);
            of[std::max(one, other)] = std::min(one, other);
        }
        std::map<std::size_t, Line> lines;
        for (std::size_t e = 0; e < edges.size(); ++e) lines[firstOf(e)].push_back(edges[e]);
        std::map<Beside, std::vector<Line>> all;
        for (auto& [first, line] : lines) all[faces[first]].push_back(std::move(line));
        return all;
    }

    /// Which of @p to is the nearest for each of @p from, that of the least @p off first and each
    /// for one alone; @p to's count where there is none left.
    template <class From, class To, class Off>
    static std::vector<std::size_t> paired(const std::vector<From>& from, const std::vector<To>& to,
                                           const Off& off) {
        struct Match {
            double off = 0.0;
            std::size_t from = 0;
            std::size_t to = 0;
        };
        std::vector<Match> matches;
        matches.reserve(from.size() * to.size());
        for (std::size_t i = 0; i < from.size(); ++i) {
            for (std::size_t k = 0; k < to.size(); ++k) {
                matches.push_back({off(from[i], to[k]), i, k});
            }
        }
        std::stable_sort(matches.begin(), matches.end(),
                         [](const Match& a, const Match& b) { return a.off < b.off; });
        std::vector<std::size_t> found(from.size(), to.size());
        std::vector<bool> isTaken(to.size(), false);
        for (const Match& match : matches) {
            if (found[match.from] != to.size() || isTaken[match.to]) continue;
            found[match.from] = match.to;
            isTaken[match.to] = true;
        }
        return found;
    }

    /// The names of edges, those of the part first, and what the edges made of it are called.
    struct Names {
        std::set<std::string> all;
        std::map<const topo::Edge*, std::string> now;

        /// Whether any but those of @p line is @p whole, or a piece of it.
        bool isOfAnother(const std::string& whole, const Line& line) const {
            const std::string piece = whole + "/piece:";
            const auto isOther = [&line](const std::string& name) {
                return std::none_of(line.begin(), line.end(), [&name](const topo::Edge* edge) {
                    return edge->topoId.tag() == name;
                });
            };
            if (all.count(whole) != 0 && isOther(whole)) return true;
            for (auto name = all.lower_bound(piece);
                 name != all.end() && name->compare(0, piece.size(), piece) == 0; ++name) {
                if (isOther(*name)) return true;
            }
            return false;
        }
        /// Calls @p line, all there is now of what was @p whole, that; where it is several edges,
        /// or another line is of that name, each a piece of it that none was.
        void call(const Line& line, const std::string& whole, const char* part = "/piece:") {
            if (line.size() == 1 && part == std::string("/piece:") && !isOfAnother(whole, {})) {
                all.insert(whole);
                now[line.front()] = whole;
                return;
            }
            int number = 0;
            for (const topo::Edge* edge : line) {
                std::string& name = now[edge];
                do {
                    name = whole + part + std::to_string(number++);
                } while (!all.insert(name).second);
            }
        }
    };

    /// Names @p is, what the line @p was is now, by its edges' names: each that of the stretch it
    /// is, where it is in as many, the seams coming to it where they did.
    template <class Off>
    static void nameLine(const Line& was, const Line& is, const Off& apart, Names& names) {
        const std::vector<std::size_t> each = paired(was, is, apart);
        bool isSame = was.size() == is.size();
        for (std::size_t w = 0; w < was.size() && isSame; ++w) {
            const double off = apart(was[w], is[each[w]]);
            isSame = std::none_of(is.begin(), is.end(), [&](const topo::Edge* other) {
                return apart(was[w], other) < off;
            });
        }
        if (isSame) {
            for (std::size_t w = 0; w < was.size(); ++w) {
                names.now[is[each[w]]] = was[w]->topoId.tag();
            }
            return;
        }
        // What all of it was called, where no other line is a piece of that.
        std::string whole = was.front()->topoId.tag();
        if (was.size() > 1) {
            const std::string all = whole.substr(0, whole.rfind("/piece:"));
            if (!names.isOfAnother(all, was)) whole = all;
            if (is.size() == 1) {
                for (const topo::Edge* edge : was) names.all.erase(edge->topoId.tag());
            }
        }
        names.call(is, whole);
    }

    /// Gives the edges of @p bodies the names they had in the part, and the faces the other names
    /// they went by. Of several lines between the same two faces each has the name of the one
    /// nearest to where it goes; and of a line whose seams come to it elsewhere now, or no more,
    /// the edges have none that another stretch of it had. A line that was not there is named after
    /// its faces.
    void nameAsBefore(const std::vector<std::unique_ptr<topo::Solid>>& bodies,
                      const std::map<const topo::Edge*, Vec3>& places) const {
        std::map<std::string, const topo::Face*> faces;
        for (const topo::Face& face : m_part.faces()) {
            if (face.alive) faces.emplace(nameOf(face), &face);
        }
        Names names;
        Line had;
        for (const topo::Edge& edge : m_part.edges()) {
            if (!edge.alive || !edge.topoId.isValid()) continue;
            had.push_back(&edge);
            names.all.insert(edge.topoId.tag());
        }
        Line made;
        for (const auto& body : bodies) {
            for (topo::Face& face : body->faces()) {
                const auto was = faces.find(nameOf(face));
                if (face.alive && was != faces.end()) face.alsoNamed = was->second->alsoNamed;
            }
            for (const topo::Edge& edge : body->edges()) {
                if (edge.alive) made.push_back(&edge);
            }
        }
        const auto apart = [&places](const topo::Edge* was, const topo::Edge* is) {
            return nearestIn(*is, places.at(was)).distance;
        };
        const auto linesApart = [&apart](const Line& was, const Line& is) {
            double least = 1e300;
            for (const topo::Edge* one : was) {
                for (const topo::Edge* other : is) least = std::min(least, apart(one, other));
            }
            return least;
        };
        std::map<Beside, std::vector<Line>> before = linesOf(had);
        std::vector<Line> fresh;
        for (const auto& [between, lines] : linesOf(made)) {
            const std::vector<Line>& were = before[between];
            const std::vector<std::size_t> goes = paired(were, lines, linesApart);
            for (std::size_t w = 0; w < were.size(); ++w) {
                if (goes[w] != lines.size()) nameLine(were[w], lines[goes[w]], apart, names);
            }
            for (std::size_t k = 0; k < lines.size(); ++k) {
                if (std::count(goes.begin(), goes.end(), k) == 0) fresh.push_back(lines[k]);
            }
        }
        for (const Line& line : fresh) {
            const std::string one = nameOf(*line.front()->halfEdge->face);
            const std::string other = nameOf(*line.front()->halfEdge->twin->face);
            names.call(line, edgeNameBetween(one, other), one == other ? ":" : "/piece:");
        }
        for (const auto& body : bodies) {
            for (topo::Edge& edge : body->edges()) {
                if (edge.alive) edge.topoId = topo::TopologyID::fromTag(names.now.at(&edge));
            }
        }
    }
};

}  // namespace

RefaceResult draft(const topo::Solid& part, const Vec3& pull, const Vec3& neutral, double angle) {
    const double length = pull.length();
    if (!std::isfinite(length) || !(length > 0.0)) return refused("the pull needs a direction");
    if (!std::isfinite(neutral.length())) return refused("the neutral plane needs a place");
    if (!(std::abs(angle) < 0.5 * math::kPi)) {
        return refused("a draft's angle must be less than 90 degrees");
    }
    Slant slant{pull / length, neutral, std::tan(angle)};
    RefaceResult result;
    try {
        // At the origin the neutral plane is as far from the part as it was.
        auto there =
            runAtOrigin<RefaceResult>(part, [&](const topo::Solid& near, const Vec3& back) {
                Slant here = slant;
                here.neutral = here.neutral - back;
                return Drafting(near, here).made();
            });
        result = there ? std::move(*there) : Drafting(part, slant).made();
    } catch (const Refusal& refusal) {
        result = refused(refusal.why);
    } catch (const std::exception& e) {
        result = refused(std::string("the draft could not be made: ") + e.what());
    }
    if (!BooleanCancellation::requested()) return result;
    RefaceResult cancelled = refused("cancelled");
    cancelled.outcome = BooleanOutcome::Cancelled;
    return cancelled;
}

}  // namespace hz::model::exact
