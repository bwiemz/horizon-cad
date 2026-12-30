#include "Assemble.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <exception>
#include <map>
#include <memory>
#include <numeric>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include "../ExactMass.h"
#include "Flush.h"
#include "Places.h"
#include "Poles.h"
#include "Probe.h"
#include "Work.h"
#include "horizon/geometry/Pcurve.h"
#include "horizon/geometry/curves/Curve2D.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/curves/IntersectionCurve.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/math/Constants.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/BooleanWork.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/SeamInsertion.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/ExactValidator.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/LoopUnwrap.h"

namespace hz::model::exact {

using math::Vec2;
using math::Vec3;

namespace {

/// Faces that stand closer than this round an edge (radians) are looked at farther out from it.
constexpr double kStandApart = 1e-3;

/// How far out faces round an edge are first looked at, in tolerances, and the farthest, as a
/// part of the edge's length or, beside a shorter edge, of the least radius they bend by there.
constexpr double kFirstOut = 8.0;
constexpr double kFarthestOut = 0.25;
constexpr double kFarthestRound = 0.1;

/// How many times its own tolerance, or the model's, an edge or a vertex may be found to stand
/// off, and have that tolerance grow to it.
constexpr double kMayStandOff = 4.0;

/// How often a body's tolerances are grown before it is given up: once for its edges, and again
/// for what the first shows.
constexpr int kGrowings = 3;

/// Marks the names edges have while their body is put together, by the number of what they are
/// a stretch of; no name of a user's starts so.
constexpr char kMark = '\x01';

std::size_t at(int i) {
    return static_cast<std::size_t>(i);
}

/// Sets of things joined two by two, each known by its first.
class Joined {
public:
    explicit Joined(std::size_t count) : of_(count) { std::iota(of_.begin(), of_.end(), 0); }
    int firstOf(int i) {
        while (of_[at(i)] != i) i = of_[at(i)] = of_[at(of_[at(i)])];
        return i;
    }
    void join(int i, int j) {
        i = firstOf(i);
        j = firstOf(j);
        of_[at(std::max(i, j))] = std::min(i, j);
    }

private:
    std::vector<int> of_;
};

/// Whether an operation keeps a region that lies where one of solid @p s does, and turns it over.
enum class Fate { Drop, Keep, TurnOver };

Fate fateOf(BooleanType type, const RegionAt& region) {
    const int s = region.solid;
    if (region.where == Where::On) {
        // The two solids share it: the first one's is kept or neither is. On the same side of it
        // both, it is the skin of what they have in common and of the two together; on opposite
        // sides it is inside the two together, and still the first one's without the second.
        const bool kept = region.sameWay != (type == BooleanType::Subtract);
        return s == kFirst && kept ? Fate::Keep : Fate::Drop;
    }
    const bool inside = region.where == Where::Inside;
    switch (type) {
        case BooleanType::Union:
            return inside ? Fate::Drop : Fate::Keep;
        case BooleanType::Intersect:
            return inside ? Fate::Keep : Fate::Drop;
        case BooleanType::Subtract:
            break;
    }
    if (s == kFirst) return inside ? Fate::Drop : Fate::Keep;
    return inside ? Fate::TurnOver : Fate::Drop;
}

class Assembler {
public:
    Assembler(const Operand& a, const Operand& b, const Imprint& imprint, const Sections& sections,
              const Split& one, const Split& two, const Classified& classified, BooleanType type,
              const math::ModelTolerance& tolerance)
        : operand_{&a, &b},
          split_{&one, &two},
          imprint_(imprint),
          sections_(sections),
          regions_(classified.regions),
          type_(type),
          tolerance_(tolerance),
          pieces_(imprint.pieces.size()) {}

    Assembled run() {
        choose();
        pairUp();
        closeTouches();
        dissolve();
        makeFaces();
        for (const std::vector<int>& faces : shells()) {
            stopIfCancelled();
            parts_.push_back(buildSound(faces));
        }
        nameEdges();
        return bodies();
    }

private:
    /// A side of a face to be, along a piece or a section.
    struct Half {
        int edge = -1;        ///< of Imprint::pieces, or past them of Sections::all
        bool forward = true;  ///< whether it runs that from its start to its end
        int region = -1;      ///< of regions_
        const LoopSide* side = nullptr;
        double from = 0.0, to = 0.0;  ///< of the side's course, as this runs it
        int next = -1, prev = -1, twin = -1;
        bool gone = false;
    };

    /// A face of either solid: the solid, and its place in that operand's faces.
    using Source = std::pair<int, std::size_t>;

    /// A face to be.
    struct Made {
        /// The faces it is of. It has the first one's surface and name.
        std::vector<Source> sources;
        bool reversed = false;
        std::vector<std::vector<int>> loops;
        bool ordered = true;  ///< its outer loop is known to be the first, or it has none
        bool bounded = true;  ///< it has one
        bool thin = true;     ///< all of it is too thin to exist
        bool whole = false;   ///< it is one of a solid's faces as it was, with its seams
        /// The first one's surface, but for a ball's in a frame of its own (clearOfPoles).
        std::shared_ptr<const geo::Surface> surface;
        std::string name;
        std::vector<topo::TopologyID> alsoNamed;
    };

    /// One connected set of faces, a solid by itself.
    struct Part {
        std::unique_ptr<topo::Solid> solid;
        /// What each edge is a stretch of: pieces, or sections past them. A seam laid here is none.
        std::unordered_map<const topo::Edge*, std::vector<int>> of;
        std::unordered_map<const topo::Face*, int> made;  ///< which of faces_ each is
        /// The vertices where it touches itself: more than one at a place.
        std::unordered_set<const topo::Vertex*> touching;
        std::vector<Vec3> inside;  ///< a point well inside each of its regions
        double volume = 0.0;       ///< negative for a cavity
        double soundTo = 0.0;      ///< the resolution it was settled by
    };

    // --- What is an edge ------------------------------------------------------------------

    bool isSection(int edge) const { return at(edge) >= pieces_; }
    const EdgePiece& piece(int edge) const { return imprint_.pieces[at(edge)]; }
    const Section& section(int edge) const { return sections_.all[at(edge) - pieces_]; }

    const std::shared_ptr<const geo::Curve3>& curveOf(int edge) const {
        return isSection(edge) ? section(edge).curve : piece(edge).curve;
    }
    std::pair<double, double> rangeOf(int edge) const {
        return isSection(edge) ? std::make_pair(section(edge).t0, section(edge).t1)
                               : std::make_pair(piece(edge).t0, piece(edge).t1);
    }
    std::pair<int, int> endsOf(int edge) const {
        return isSection(edge) ? std::make_pair(section(edge).start, section(edge).end)
                               : std::make_pair(piece(edge).start, piece(edge).end);
    }
    double toleranceOf(int edge) const {
        return isSection(edge) ? section(edge).tolerance : piece(edge).tolerance;
    }
    Vec3 middleOf(int edge) const {
        const auto [t0, t1] = rangeOf(edge);
        return curveOf(edge)->evaluate(0.5 * (t0 + t1));
    }

    const topo::Face& faceOf(int region) const { return *regions_[at(region)].region->source; }
    const FaceDomain& domainOf(const Source& source) const {
        return operand_[at(source.first)]->faces[source.second];
    }
    Source sourceOf(int region) const {
        return {regions_[at(region)].solid, regions_[at(region)].face};
    }
    std::string nameAt(const Half& half) const { return nameOf(faceOf(half.region)); }
    int originOf(const Half& half) const {
        const auto [start, end] = endsOf(half.edge);
        return half.forward ? start : end;
    }

    // --- Choosing -------------------------------------------------------------------------

    void choose() {
        reversed_.resize(regions_.size(), false);
        for (std::size_t r = 0; r < regions_.size(); ++r) {
            const RegionAt& at_ = regions_[r];
            const Fate fate = fateOf(type_, at_);
            firstHalf_.emplace_back();
            kept_.push_back(fate != Fate::Drop);
            if (fate == Fate::Drop) continue;
            const bool reversed = at_.region->source->reversed != (fate == Fate::TurnOver);
            reversed_[r] = reversed;
            for (const RegionLoop& loop : at_.region->loops) {
                const int first = static_cast<int>(halves_.size());
                const int n = static_cast<int>(loop.sides.size());
                firstHalf_[r].push_back(first);
                // A loop has the region on its left as seen against du x dv; a face's half-edges
                // have it on their left as seen from outside.
                for (int k = 0; k < n; ++k) {
                    const LoopSide& side = loop.sides[at(reversed ? n - 1 - k : k)];
                    Half half;
                    half.edge = side.place + (side.section ? static_cast<int>(pieces_) : 0);
                    half.forward = side.forward != reversed;
                    half.region = static_cast<int>(r);
                    half.side = &side;
                    half.from = reversed ? side.to : side.from;
                    half.to = reversed ? side.from : side.to;
                    half.next = first + (k + 1) % n;
                    half.prev = first + (k + n - 1) % n;
                    halves_.push_back(half);
                }
            }
        }
    }

    // --- Joining at the edges -------------------------------------------------------------

    void pairUp() {
        std::vector<std::vector<int>> along(pieces_ + sections_.all.size());
        for (std::size_t h = 0; h < halves_.size(); ++h) {
            along[at(halves_[h].edge)].push_back(static_cast<int>(h));
        }
        const auto join = [&](int h, int t) {
            halves_[at(h)].twin = t;
            halves_[at(t)].twin = h;
        };
        for (std::size_t e = 0; e < along.size(); ++e) {
            std::vector<int>& here = along[e];
            if (here.empty()) continue;
            const auto forward = std::count_if(here.begin(), here.end(),
                                               [&](int h) { return halves_[at(h)].forward; });
            if (2 * static_cast<std::size_t>(forward) != here.size()) {
                doesNotClose(static_cast<int>(e), here);
            }
            if (here.size() == 2) {
                join(here[0], here[1]);
                continue;
            }
            orderRound(static_cast<int>(e), here);
            // One run forward has its material behind it as the edge is gone round, one run
            // backward before it: each of these goes with the next.
            for (std::size_t i = 0; i < here.size(); ++i) {
                if (halves_[at(here[i])].forward) continue;
                const int next = here[(i + 1) % here.size()];
                if (!halves_[at(next)].forward) doesNotClose(static_cast<int>(e), here);
                join(here[i], next);
            }
        }
    }

    /// Along a line in which two faces only touch, pairUp() has parted what is on its two sides.
    /// Where they are one body all the same, by another way round, its faces are not cut there.
    /// Such a line is a section, or an edge that lies along it: a round face's seam.
    void closeTouches() {
        std::map<int, std::vector<int>> along;
        for (std::size_t h = 0; h < halves_.size(); ++h) {
            const int e = halves_[h].edge;
            if (!isSection(e) || section(e).touch) along[e].push_back(static_cast<int>(h));
        }
        // Both sides of each of two faces are left: were they to cross there, one side of each
        // would be.
        std::erase_if(along, [&](const auto& edge) {
            const std::vector<int>& here = edge.second;
            return here.size() != 4 || std::any_of(here.begin(), here.end(), [&](int h) {
                       return std::count_if(here.begin(), here.end(), [&](int t) {
                                  return sourceOf(halves_[at(h)].region) ==
                                         sourceOf(halves_[at(t)].region);
                              }) != 2;
                   });
        });
        if (along.empty()) return;
        Joined joined(regions_.size());
        for (const Half& half : halves_) {
            joined.join(half.region, halves_[at(half.twin)].region);
        }
        for (const auto& [e, here] : along) {
            const int first = joined.firstOf(halves_[at(here.front())].region);
            if (std::any_of(here.begin(), here.end(), [&](int h) {
                    return joined.firstOf(halves_[at(h)].region) != first;
                })) {
                continue;
            }
            for (const int h : here) {
                for (const int t : here) {
                    if (h != t &&
                        sourceOf(halves_[at(h)].region) == sourceOf(halves_[at(t)].region)) {
                        halves_[at(h)].twin = t;
                    }
                }
            }
        }
    }

    [[noreturn]] void doesNotClose(int e, const std::vector<int>& here) const {
        for (const int s : {kFirst, kSecond}) {
            for (const FaceSplit& face : split_[at(s)]->faces) {
                for (const FaceRegion& thin : face.thin) {
                    if (runsAlong(thin, e)) thinner(*thin.source, middleOf(e));
                }
            }
        }
        std::string names;
        for (const int h : here) names += (names.empty() ? "" : ", ") + nameAt(halves_[at(h)]);
        throw Refusal{"the faces that meet at an edge near " + placeOf(middleOf(e)) +
                      " do not close there: " + names};
    }

    [[noreturn]] static void thinner(const topo::Face& face, const Vec3& near) {
        throw Refusal{"a part of face " + nameOf(face) + " is thinner than can be told, near " +
                      placeOf(near)};
    }

    bool runsAlong(const FaceRegion& region, int e) const {
        const int place = isSection(e) ? e - static_cast<int>(pieces_) : e;
        return std::any_of(region.loops.begin(), region.loops.end(), [&](const RegionLoop& loop) {
            return std::any_of(loop.sides.begin(), loop.sides.end(), [&](const LoopSide& side) {
                return side.section == isSection(e) && side.place == place;
            });
        });
    }

    /// The least radius that the surfaces of the faces along @p here bend by at @p p, each the way
    /// it leaves the edge there (@p ways, unit vectors); none's (0) where one is a B-spline, which
    /// may bend otherwise a little farther on, or none can be told.
    double leastRadius(const std::vector<int>& here, const std::vector<Vec3>& ways,
                       const Vec3& p) const {
        double most = 0.0;
        for (std::size_t i = 0; i < here.size(); ++i) {
            const geo::Surface& surface = *faceOf(halves_[at(here[i])].region).exactSurface;
            if (surface.kind() == geo::SurfaceKind::Nurbs) return 0.0;
            if (surface.kind() == geo::SurfaceKind::Plane) continue;
            const Vec2 uv = surface.invert(p);
            const geo::SurfaceDerivatives d = surface.derivatives(uv.x, uv.y);
            const double uu = d.du.dot(d.du);
            const double uvs = d.du.dot(d.dv);
            const double vv = d.dv.dot(d.dv);
            const double det = uu * vv - uvs * uvs;
            if (!(det > 1e-12 * uu * vv)) return 0.0;
            const double a = (d.du.dot(ways[i]) * vv - d.dv.dot(ways[i]) * uvs) / det;
            const double b = (d.dv.dot(ways[i]) * uu - d.du.dot(ways[i]) * uvs) / det;
            const Vec3 bend = d.duu * (a * a) + d.duv * (2.0 * a * b) + d.dvv * (b * b);
            most = std::max(most, std::abs(bend.dot(surface.normal(uv.x, uv.y))));
        }
        return most > 0.0 ? 1.0 / most : 0.0;
    }

    /// Puts @p here, all the halves along edge @p e, in the order their faces stand round it,
    /// counter-clockwise about the way its curve runs.
    void orderRound(int e, std::vector<int>& here) const {
        const auto [t0, t1] = rangeOf(e);
        const auto d = curveOf(e)->derivatives(0.5 * (t0 + t1));
        const double speed = d.d1.length();
        const Vec3 along = speed > 0.0 ? d.d1 * (1.0 / speed) : d.d1;
        std::vector<Vec3> ways;
        for (const int h : here) {
            const Half& half = halves_[at(h)];
            const bool reversed = reversed_[at(half.region)];
            const bool withCurve = half.forward != reversed;
            ways.push_back(sheetAt(*faceOf(half.region).exactSurface, reversed, d.point,
                                   along * (withCurve ? 1.0 : -1.0))
                               .way);
        }
        const double reach = reachOf(tolerance_, toleranceOf(e));
        const double farthest = std::max(kFarthestOut * speed * (t1 - t0),
                                         kFarthestRound * leastRadius(here, ways, d.point));
        for (double out = 0.0; out <= farthest; out = out > 0.0 ? 2.0 * out : kFirstOut * reach) {
            // By the ways they leave the edge, and where some leave it together, by where they
            // are farther out.
            std::vector<std::pair<double, int>> turns;
            Vec3 first;
            for (std::size_t i = 0; i < here.size(); ++i) {
                Vec3 way = ways[i];
                if (out > 0.0) {
                    const geo::Surface& surface = *faceOf(halves_[at(here[i])].region).exactSurface;
                    const Vec2 uv = surface.invert(d.point + way * out);
                    way = surface.evaluate(uv.x, uv.y) - d.point;
                    way = way - along * way.dot(along);
                }
                if (i == 0) first = way;
                turns.emplace_back(i == 0 ? 0.0 : turnFrom(first, way, along), here[i]);
            }
            std::sort(turns.begin(), turns.end());
            double least = math::kTwoPi - turns.back().first;
            for (std::size_t i = 0; i + 1 < turns.size(); ++i) {
                least = std::min(least, turns[i + 1].first - turns[i].first);
            }
            if (!(out > 0.0 ? least * out > 2.0 * reach : least > kStandApart)) continue;
            for (std::size_t i = 0; i < turns.size(); ++i) here[i] = turns[i].second;
            return;
        }
        throw Refusal{"the faces " + nameAt(halves_[at(here[0])]) + " and " +
                      nameAt(halves_[at(here[1])]) + " leave an edge they share too close to be " +
                      "told apart, near " + placeOf(d.point)};
    }

    void link(int from, int to) {
        halves_[at(from)].next = to;
        halves_[at(to)].prev = from;
    }

    /// Takes away each edge with parts of one face on both its sides, or parts of two faces that
    /// are flush; what is left of the loops closes round where it was.
    void dissolve() {
        oneFace_ = Joined(regions_.size());
        changed_.assign(regions_.size(), false);
        joinFlush();
        for (std::size_t h = 0; h < halves_.size(); ++h) {
            Half& one = halves_[h];
            if (one.gone || one.twin < static_cast<int>(h)) continue;
            Half& two = halves_[at(one.twin)];
            const int face = oneFace_.firstOf(one.region);
            if (face != oneFace_.firstOf(two.region)) continue;
            // The seams of a face that nothing divides are its own.
            if (one.region == two.region && alone_[at(face)] &&
                regions_[at(one.region)].region->undivided) {
                continue;
            }
            const int before = one.prev;
            const int after = one.next;
            const int beforeTwin = two.prev;
            const int afterTwin = two.next;
            // Where one of them is a loop by itself, the other's loop closes over it.
            const bool ownLoop = after == static_cast<int>(h);
            const bool twinsLoop = afterTwin == one.twin;
            if (!ownLoop && !twinsLoop) {
                link(before, afterTwin);
                link(beforeTwin, after);
            } else if (!ownLoop) {
                link(before, after);
            } else if (!twinsLoop) {
                link(beforeTwin, afterTwin);
            }
            one.gone = two.gone = true;
            changed_[at(face)] = true;
        }
    }

    /// Finds the regions that are one face: those of one face that meet, and with them those of
    /// faces of the two solids that are flush where they meet.
    void joinFlush() {
        std::vector<std::vector<Source>> sources(regions_.size());
        alone_.assign(regions_.size(), true);
        for (std::size_t r = 0; r < regions_.size(); ++r) {
            sources[r].push_back(sourceOf(static_cast<int>(r)));
        }
        const auto join = [&](int r, int s) {
            const int first = std::min(r, s);
            const int second = std::max(r, s);
            oneFace_.join(first, second);
            alone_[at(first)] = false;
            for (const Source& source : sources[at(second)]) {
                auto& all = sources[at(first)];
                if (std::find(all.begin(), all.end(), source) == all.end()) all.push_back(source);
            }
        };
        for (const bool flush : {false, true}) {
            for (std::size_t h = 0; h < halves_.size(); ++h) {
                const Half& one = halves_[h];
                if (one.twin < static_cast<int>(h)) continue;
                const Half& two = halves_[at(one.twin)];
                const int r = oneFace_.firstOf(one.region);
                const int s = oneFace_.firstOf(two.region);
                if (r == s) continue;
                const Source mine = sourceOf(one.region);
                const Source others = sourceOf(two.region);
                if (!flush) {
                    if (mine == others) join(r, s);
                    continue;
                }
                // Faces of one solid that lie flush were told apart in it, and stay so where
                // nothing of the other's comes between them.
                if (mine.first == others.first || !faceOneWay(one, two)) continue;
                const Source& surface = sources[at(std::min(r, s))].front();
                const auto& added = sources[at(std::max(r, s))];
                if (std::all_of(added.begin(), added.end(),
                                [&](const Source& source) { return isOn(source, surface); })) {
                    join(r, s);
                }
            }
        }
    }

    /// Whether the faces of @p one and @p two, which run along one edge, have the solid on the same
    /// side there.
    bool faceOneWay(const Half& one, const Half& two) const {
        const Vec3 p = middleOf(one.edge);
        const auto outOf = [&](const Half& half) {
            const geo::Surface& surface = *faceOf(half.region).exactSurface;
            const Vec2 uv = surface.invert(p);
            return surface.normal(uv.x, uv.y) * (reversed_[at(half.region)] ? -1.0 : 1.0);
        };
        return outOf(one).dot(outOf(two)) > 0.0;
    }

    /// Whether the whole of face @p f lies on the surface of face @p on.
    bool isOn(const Source& f, const Source& on) {
        if (f == on) return true;
        const auto known = isOn_.find({f, on});
        if (known != isOn_.end()) return known->second;
        const bool is =
            liesOn(domainOf(f), *domainOf(on).face->exactSurface, reachOf(tolerance_, 0.0));
        isOn_[{f, on}] = is;
        return is;
    }

    // --- Faces ----------------------------------------------------------------------------

    void makeFaces() {
        std::vector<int> faceOfFirst(regions_.size(), -1);
        std::vector<char> placed(halves_.size(), 0);
        faceOfRegion_.assign(regions_.size(), -1);
        for (std::size_t r = 0; r < regions_.size(); ++r) {
            if (!kept_[r]) continue;
            const int number = static_cast<int>(r);
            const int first = oneFace_.firstOf(number);
            if (faceOfFirst[at(first)] < 0) {
                faceOfFirst[at(first)] = static_cast<int>(faces_.size());
                Made made;
                made.reversed = reversed_[r];
                made.ordered = !changed_[at(first)];
                made.bounded = !regions_[r].region->everywhere;
                made.name = faceOf(number).topoId.tag();
                faces_.push_back(std::move(made));
            }
            faceOfRegion_[r] = faceOfFirst[at(first)];
            Made& made = faces_[at(faceOfRegion_[r])];
            made.thin = made.thin && regions_[r].thin;
            const Source source = sourceOf(number);
            if (std::find(made.sources.begin(), made.sources.end(), source) == made.sources.end()) {
                made.sources.push_back(source);
            }
            takeName(made, faceOf(number));
            if (regions_[r].where == Where::On && regions_[r].sameWay) {
                takeName(made, faceOf(regions_[r].same));
            }
        }
        for (std::size_t r = 0; r < regions_.size(); ++r) {
            if (!kept_[r] || !faces_[at(faceOfRegion_[r])].thin) continue;
            const LoopSide& side = regions_[r].region->loops.front().sides.front();
            thinner(faceOf(static_cast<int>(r)),
                    middleOf(side.place + (side.section ? static_cast<int>(pieces_) : 0)));
        }
        for (std::size_t r = 0; r < regions_.size(); ++r) {
            if (!kept_[r]) continue;
            Made& made = faces_[at(faceOfRegion_[r])];
            // A loop's halves one after another, and where edges went, whatever loops they made.
            for (std::size_t l = 0; l < firstHalf_[r].size(); ++l) {
                const int from = firstHalf_[r][l];
                const int n = static_cast<int>(regions_[r].region->loops[l].sides.size());
                for (int h = from; h < from + n; ++h) {
                    if (halves_[at(h)].gone || placed[at(h)] != 0) continue;
                    std::vector<int> loop;
                    for (int k = h; placed[at(k)] == 0; k = halves_[at(k)].next) {
                        placed[at(k)] = 1;
                        loop.push_back(k);
                    }
                    // A face as it was keeps its seams, and so its corners twice.
                    const bool whole = regions_[r].region->undivided &&
                                       alone_[at(oneFace_.firstOf(static_cast<int>(r)))];
                    made.whole = made.whole || whole;
                    if (whole || !partWhereItTouches(loop, made.loops)) {
                        made.loops.push_back(std::move(loop));
                    } else {
                        made.ordered = false;
                    }
                }
            }
        }
        closeSlits();
        std::vector<Joint> joints;
        joints.reserve(faces_.size());
        for (Made& made : faces_) {
            Joint joint{&made.name, {}};
            for (const Source& source : made.sources) {
                joint.of.push_back(domainOf(source).face->topoId.tag());
            }
            joints.push_back(std::move(joint));
        }
        nameWhole(joints);
        for (Made& made : faces_) {
            for (const Source& source : made.sources) takeName(made, *domainOf(source).face);
        }
        std::map<std::string, std::vector<Made*>> of;
        for (Made& made : faces_) of[made.name].push_back(&made);
        std::set<std::string> names;
        for (const auto& [name, sharing] : of) names.insert(name);
        for (const auto& [name, sharing] : of) {
            if (name.empty() || sharing.size() < 2) continue;
            int k = -1;
            for (Made* made : sharing) made->name = nextPieceOf(name, k, names);
        }
    }

    /// Where @p loop comes to one place more than once, the face touches itself there with nothing
    /// of it between: puts into @p loops one for each time round instead, each with a vertex of its
    /// own there (addVertices). False, and nothing done, where it does not.
    bool partWhereItTouches(const std::vector<int>& loop, std::vector<std::vector<int>>& loops) {
        std::vector<std::vector<int>> parted;
        std::vector<int> path;
        for (const int h : loop) {
            const int place = originOf(halves_[at(h)]);
            const auto before = std::find_if(
                path.begin(), path.end(), [&](int k) { return originOf(halves_[at(k)]) == place; });
            if (before != path.end()) {
                parted.emplace_back(before, path.end());
                path.erase(before, path.end());
            }
            path.push_back(h);
        }
        if (parted.empty()) return false;
        parted.push_back(std::move(path));
        for (std::vector<int>& round : parted) {
            for (std::size_t k = 0; k < round.size(); ++k) {
                link(round[k], round[(k + 1) % round.size()]);
            }
            loops.push_back(std::move(round));
        }
        return true;
    }

    /// A loop that runs out along an edge and straight back bounds nothing. It is left where a wall
    /// of no thickness stands on a face, which pairUp() joined to it on both its sides, and the
    /// face is one by another way round: the wall's two sides have the edge between them instead.
    void closeSlits() {
        for (Made& made : faces_) {
            if (made.whole || made.loops.size() < 2) continue;
            const auto closes = [&](const std::vector<int>& loop) {
                if (loop.size() != 2) return false;
                Half& out = halves_[at(loop[0])];
                Half& back = halves_[at(loop[1])];
                if (out.edge != back.edge || out.forward == back.forward || out.twin == loop[1]) {
                    return false;
                }
                halves_[at(out.twin)].twin = back.twin;
                halves_[at(back.twin)].twin = out.twin;
                out.gone = back.gone = true;
                return true;
            };
            std::erase_if(made.loops, closes);
        }
    }

    /// Has @p made answer to the names of @p face too.
    static void takeName(Made& made, const topo::Face& face) {
        const auto take = [&](const topo::TopologyID& name) {
            if (!name.isValid() || name.tag() == made.name ||
                std::find(made.alsoNamed.begin(), made.alsoNamed.end(), name) !=
                    made.alsoNamed.end()) {
                return;
            }
            made.alsoNamed.push_back(name);
        };
        take(face.topoId);
        for (const topo::TopologyID& name : face.alsoNamed) take(name);
    }

    /// The faces that hang together by their edges, set by set.
    std::vector<std::vector<int>> shells() {
        Joined joined(faces_.size());
        for (const Half& half : halves_) {
            if (half.gone) continue;
            joined.join(faceOfRegion_[at(half.region)],
                        faceOfRegion_[at(halves_[at(half.twin)].region)]);
        }
        std::vector<std::vector<int>> members(faces_.size());
        for (std::size_t f = 0; f < faces_.size(); ++f) {
            members[at(joined.firstOf(static_cast<int>(f)))].push_back(static_cast<int>(f));
        }
        members.erase(std::remove_if(members.begin(), members.end(),
                                     [](const std::vector<int>& set) { return set.empty(); }),
                      members.end());
        return members;
    }

    // --- One shell ------------------------------------------------------------------------

    /// The shell of @p faces, its seams laid by the resolution of what it was made of, as what it
    /// is combined with next will have it, or a coarser one. A body much smaller than what it was
    /// made of is held to a finer resolution than that, its own: where it is not sound by that
    /// then, its seams are laid by it.
    Part buildSound(const std::vector<int>& faces) {
        try {
            return build(faces, false);
        } catch (const Refusal& refusal) {
            try {
                return build(faces, true);
            } catch (const Refusal&) {
                throw refusal;
            }
        }
    }

    Part build(const std::vector<int>& faces, bool byItsOwn) {
        Part part;
        part.solid = std::make_unique<topo::Solid>();
        topo::Solid& solid = *part.solid;
        topo::Shell* shell = solid.allocShell();
        shell->solid = &solid;
        std::vector<int> halves;
        for (const int f : faces) {
            for (const auto& loop : faces_[at(f)].loops) {
                halves.insert(halves.end(), loop.begin(), loop.end());
            }
        }
        std::sort(halves.begin(), halves.end());
        std::unordered_map<int, topo::HalfEdge*> madeOf;
        for (const int h : halves) madeOf[h] = solid.allocHalfEdge();
        addVertices(part, halves, madeOf);
        for (const int h : halves) {
            const Half& half = halves_[at(h)];
            topo::HalfEdge& made = *madeOf[h];
            made.next = madeOf[half.next];
            made.prev = madeOf[half.prev];
            made.twin = madeOf[half.twin];
            if (!half.forward) continue;
            topo::Edge* edge = solid.allocEdge();
            edge->halfEdge = &made;
            made.edge = made.twin->edge = edge;
            edge->exactCurve = curveOf(half.edge);
            std::tie(edge->curveStart, edge->curveEnd) = rangeOf(half.edge);
            edge->tolerance = toleranceOf(half.edge);
            edge->topoId = topo::TopologyID::fromTag(kMark + std::to_string(half.edge));
        }
        for (const int f : faces) faces_[at(f)].surface = surfaceFor(faces_[at(f)]);
        for (const int h : halves) layCourse(halves_[at(h)], *madeOf[h]);
        for (const int f : faces) {
            const Made& made = faces_[at(f)];
            topo::Face* face = solid.allocFace();
            part.made[face] = f;
            face->alsoNamed = made.alsoNamed;
            face->shell = shell;
            shell->faces.push_back(face);
            face->exactSurface = made.surface;
            face->reversed = made.reversed;
            face->topoId = topo::TopologyID::fromTag(made.name);
            for (const auto& loop : made.loops) {
                topo::Wire* wire = solid.allocWire();
                wire->halfEdge = madeOf[loop.front()];
                for (const int h : loop) madeOf[h]->face = face;
                if (face->outerLoop == nullptr && made.bounded) {
                    face->outerLoop = wire;
                } else {
                    face->innerLoops.push_back(wire);
                }
            }
            // Where a surface comes to a point a loop through it may wind round or bound a hole, as
            // its run there is taken; and a ball's loops go round it otherwise when its poles are
            // elsewhere.
            if (!made.ordered || topo::mayComeToAPoint(*made.surface)) {
                orderLoops(*face, tolerance_);
            }
        }
        for (std::size_t r = 0; r < regions_.size(); ++r) {
            const int f = faceOfRegion_[r];
            if (f >= 0 && std::binary_search(faces.begin(), faces.end(), f)) {
                if (!regions_[r].thin) part.inside.push_back(regions_[r].region->inside);
            }
        }
        laySeams(part, byItsOwn ? topo::exactTolerance(solid) : tolerance_);
        mend(part);
        settle(part);
        return part;
    }

    /// The surface @p made is to be on.
    std::shared_ptr<const geo::Surface> surfaceFor(const Made& made) const {
        const auto& own = domainOf(made.sources.front()).face->exactSurface;
        const auto* ball = dynamic_cast<const geo::Sphere*>(own.get());
        if (ball == nullptr || made.whole) return own;
        std::vector<BallEdge> edges;
        for (const std::vector<int>& loop : made.loops) {
            for (const int h : loop) {
                const Half& half = halves_[at(h)];
                BallEdge& edge = edges.emplace_back();
                const LoopSide& side = *half.side;
                edge.parallel = faceOf(half.region).exactSurface == own &&
                                isParallel(*side.course, side.from, side.to);
                const auto [from, to] = rangeOf(half.edge);
                edge.points = pointsAlong(*curveOf(half.edge), from, to);
            }
        }
        auto turned = clearOfPoles(*ball, edges);
        return turned != nullptr ? turned : own;
    }

    /// Gives @p made, which is @p half, its course on its face: the one it has, or where the face
    /// lies on another surface than the half's own (it has taken that in, or is on a ball whose
    /// poles are elsewhere), one on that.
    void layCourse(const Half& half, topo::HalfEdge& made) const {
        const Made& on = faces_[at(faceOfRegion_[at(half.region)])];
        const std::shared_ptr<const geo::Surface>& surface = on.surface;
        const topo::Face& own = faceOf(half.region);
        if (own.exactSurface == surface) {
            made.pcurve = half.side->course;
            made.pcurveStart = half.from;
            made.pcurveEnd = half.to;
            return;
        }
        auto [from, to] = rangeOf(half.edge);
        if (!half.forward) std::swap(from, to);
        // The edge may stand off its own face, and that off the other.
        const double most = 2.0 * reachOf(tolerance_, toleranceOf(half.edge));
        geo::Pcurve course = courseOn(*surface, *curveOf(half.edge), from, to, tolerance_, most);
        if (!course.problem.empty()) {
            const bool flush = sourceOf(half.region) != on.sources.front();
            throw Refusal{"face " + nameOf(own) +
                          (flush
                               ? " is flush with another whose surface its edges could not be" +
                                     std::string(" laid on: ")
                               : ": its edges could not be laid on it with its poles elsewhere: ") +
                          course.problem};
        }
        made.pcurve = std::move(course.curve);
        made.pcurveStart = course.start;
        made.pcurveEnd = course.end;
        made.edge->tolerance = std::max(made.edge->tolerance, course.deviation);
    }

    /// A vertex for each set of edges that follow one another round a place, in the order of the
    /// places. Two sets at one place, where faces share it and no edge, have one each.
    void addVertices(Part& part, const std::vector<int>& halves,
                     std::unordered_map<int, topo::HalfEdge*>& madeOf) const {
        std::vector<std::pair<int, int>> rounds;  // the place, and the first that leaves it
        std::unordered_map<int, int> seen;
        for (const int h : halves) {
            if (seen.count(h) != 0) continue;
            const int place = originOf(halves_[at(h)]);
            rounds.emplace_back(place, h);
            int k = h;
            do {
                if (originOf(halves_[at(k)]) != place) {
                    throw Refusal{"the edges that meet at a corner of face " +
                                  nameAt(halves_[at(h)]) + " do not follow one another, near " +
                                  placeOf(imprint_.vertices[at(place)].point)};
                }
                seen[k] = h;
                k = halves_[at(halves_[at(k)].twin)].next;
            } while (k != h);
        }
        std::sort(rounds.begin(), rounds.end());
        std::unordered_map<int, topo::Vertex*> vertexOf;
        for (std::size_t k = 0; k < rounds.size(); ++k) {
            const auto& [place, h] = rounds[k];
            topo::Vertex* vertex = part.solid->allocVertex();
            if ((k > 0 && rounds[k - 1].first == place) ||
                (k + 1 < rounds.size() && rounds[k + 1].first == place)) {
                part.touching.insert(vertex);
            }
            vertex->point = imprint_.vertices[at(place)].point;
            vertex->tolerance = imprint_.vertices[at(place)].tolerance;
            vertex->halfEdge = madeOf[h];
            vertexOf[h] = vertex;
        }
        for (const int h : halves) madeOf[h]->origin = vertexOf[seen[h]];
    }

    void laySeams(Part& part, const math::ModelTolerance& tolerance) const {
        topo::Solid& solid = *part.solid;
        const std::size_t count = solid.faces().size();
        const std::size_t corners = solid.vertices().size();
        for (std::size_t f = 0; f < count; ++f) {
            topo::Face& face = solid.faces()[f];
            const std::size_t before = solid.faces().size();
            const std::string why = insertSeams(solid, face, tolerance);
            if (!why.empty()) throw Refusal{"face " + nameOf(face) + ": " + why};
            // One it had to cut across has pieces, at the end.
            for (std::size_t g = before; g < solid.faces().size(); ++g) {
                part.made[&solid.faces()[g]] = part.made[&face];
            }
        }
        // One more vertex where the body touches itself at a pole is one such too.
        std::vector<const topo::Vertex*> more;
        for (std::size_t v = corners; v < solid.vertices().size(); ++v) {
            const topo::Vertex& corner = solid.vertices()[v];
            if (std::any_of(part.touching.begin(), part.touching.end(), [&](const auto* other) {
                    return (other->point - corner.point).lengthSquared() == 0.0;
                })) {
                more.push_back(&corner);
            }
        }
        part.touching.insert(more.begin(), more.end());
        // Which edge each part of one cut is of, by the name it was given.
        for (topo::Edge& edge : solid.edges()) {
            const std::string& tag = edge.topoId.tag();
            if (!tag.empty() && tag.front() == kMark) part.of[&edge] = {std::stoi(tag.substr(1))};
            edge.curve = nullptr;
        }
        for (topo::Vertex& vertex : solid.vertices()) vertex.topoId = {};
    }

    // --- Edges made whole -----------------------------------------------------------------

    /// Takes away each vertex between two stretches of one curve with nothing else at it, but one
    /// where the body touches itself, which would be told of by nothing without it. The last
    /// are looked at first, so that an edge that closes keeps the first of its vertices.
    void mend(Part& part) const {
        auto& vertices = part.solid->vertices();
        for (auto v = vertices.rbegin(); v != vertices.rend(); ++v) {
            if (!v->alive || part.touching.count(&*v) != 0) continue;
            topo::HalfEdge* out = v->halfEdge;
            topo::HalfEdge* on = out->twin->next;
            if (on == out || on->twin->next != out || on->edge == out->edge) continue;
            join(part, *out->twin, *on);
        }
        numberSeams(part);
    }

    /// Numbers the pieces of each seam laid since anew, now that some are one: by their numbers,
    /// and one alone by none.
    static void numberSeams(Part& part) {
        static constexpr std::string_view kPiece = "/piece:";
        std::map<std::string, std::map<int, topo::Edge*>> seams;
        for (topo::Edge& edge : part.solid->edges()) {
            if (!edge.alive || part.of.count(&edge) != 0) continue;
            const std::string& tag = edge.topoId.tag();
            const std::size_t at = tag.rfind(kPiece);
            // Not `<face>/piece:<k>/seam:<n>`, the whole seam of a piece.
            if (at == std::string::npos || tag.find('/', at + 1) != std::string::npos) continue;
            seams[tag.substr(0, at)][std::stoi(tag.substr(at + kPiece.size()))] = &edge;
        }
        for (const auto& [seam, pieces] : seams) {
            int k = 0;
            for (const auto& [number, edge] : pieces) {
                edge->topoId = topo::TopologyID::fromTag(
                    pieces.size() == 1 ? seam : seam + std::string(kPiece) + std::to_string(k++));
            }
        }
    }

    /// Whether an edge of the result made of @p one and one made of @p two, which meet at @p corner
    /// where nothing else does, were told apart there by a solid: two edges of it that meet at that
    /// corner with nothing else at it.
    bool toldApart(const std::vector<int>& one, const std::vector<int>& two,
                   const topo::Vertex& corner) const {
        for (const int s : {kFirst, kSecond}) {
            const Operand& solid = *operand_[at(s)];
            for (const int p : one) {
                for (const int q : two) {
                    if (isSection(p) || isSection(q)) continue;
                    const std::vector<int>& mine = piece(p).of[at(s)];
                    const std::vector<int>& others = piece(q).of[at(s)];
                    for (const int e : mine) {
                        for (const int f : others) {
                            if (e != f && cornerOfTwo(*solid.edges[at(e)].edge->halfEdge,
                                                      *solid.edges[at(f)].edge->halfEdge, corner)) {
                                return true;
                            }
                        }
                    }
                }
            }
        }
        return false;
    }

    /// Whether the edges of @p one and @p two have a corner that is no other edge's where
    /// @p corner is. (They may have another, at their other ends.)
    bool cornerOfTwo(const topo::HalfEdge& one, const topo::HalfEdge& two,
                     const topo::Vertex& corner) const {
        for (const topo::HalfEdge* out : {&one, static_cast<const topo::HalfEdge*>(one.twin)}) {
            const topo::HalfEdge* next = out->twin->next;
            if (next == out || next->edge != two.edge || next->twin->next != out) continue;
            const double reach = reachOf(tolerance_, out->origin->tolerance, corner.tolerance);
            if ((out->origin->point - corner.point).length() <= reach) return true;
        }
        return false;
    }

    /// Where a half-edge starts and ends on its edge's curve.
    static std::pair<double, double> runOf(const topo::HalfEdge& h) {
        const topo::Edge& edge = *h.edge;
        return edge.halfEdge == &h ? std::make_pair(edge.curveStart, edge.curveEnd)
                                   : std::make_pair(edge.curveEnd, edge.curveStart);
    }

    struct Course {
        std::shared_ptr<const geo::Curve2D> curve;
        double from = 0.0, to = 0.0;
        double deviation = 0.0;
    };

    /// The course on their face of @p in and then @p on, which follows it: @p curve from @p from
    /// to @p to. Nothing where it has none.
    std::optional<Course> courseOf(const topo::HalfEdge& in, const topo::HalfEdge& on,
                                   const geo::Curve3& curve, double from, double to) const {
        if (in.pcurve == on.pcurve && in.pcurveEnd == on.pcurveStart) {
            return Course{in.pcurve, in.pcurveStart, on.pcurveEnd, 0.0};
        }
        if (const auto* fitted = dynamic_cast<const geo::IntersectionCurve*>(&curve)) {
            // It has its own on both its surfaces, by its own parameter.
            if (in.face->exactSurface == fitted->surfaceA()) {
                return Course{fitted->pcurveA(), from, to, 0.0};
            }
            if (in.face->exactSurface == fitted->surfaceB()) {
                return Course{fitted->pcurveB(), from, to, 0.0};
            }
        }
        const double own = std::max(in.edge->tolerance, on.edge->tolerance);
        geo::Pcurve fitted =
            courseOn(*in.face->exactSurface, curve, from, to, tolerance_, reachOf(tolerance_, own));
        if (!fitted.problem.empty()) return std::nullopt;
        return Course{std::move(fitted.curve), fitted.start, fitted.end, fitted.deviation};
    }

    /// Moves @p course, which starts where @p was does, by whole periods to where that one's is: a
    /// loop through a pole has its place there. False where it cannot be moved.
    static bool layWhere(const topo::HalfEdge& was, Course& course) {
        const geo::Surface& surface = *was.face->exactSurface;
        const Vec2 off =
            was.pcurve->evaluate(was.pcurveStart) - course.curve->evaluate(course.from);
        const auto whole = [](double x, double period) {
            return period > 0.0 ? std::round(x / period) * period : 0.0;
        };
        const Vec2 by(whole(off.x, topo::uPeriod(surface)), whole(off.y, topo::vPeriod(surface)));
        if (by.x == 0.0 && by.y == 0.0) return true;
        course.curve = geo::shiftedPcurve(*course.curve, by);
        return course.curve != nullptr;
    }

    /// The stretch @p in and then @p on make, which leaves the vertex it comes to: of the curve
    /// they are both on, or of one made of the two they are on, where each ends there. Nothing
    /// where it is no one stretch.
    std::optional<Run> runOver(const topo::HalfEdge& in, const topo::HalfEdge& on) const {
        const auto [from, middle] = runOf(in);
        const auto [start, end] = runOf(on);
        const bool up = middle > from;
        const std::shared_ptr<const geo::Curve3>& curve = in.edge->exactCurve;
        const double reach = reachOf(tolerance_, in.edge->tolerance, on.edge->tolerance);
        if (curve != on.edge->exactCurve) {
            if (auto run = goesOn({curve, from, middle, 0.0},
                                  {on.edge->exactCurve, start, end, 0.0}, reach)) {
                return run;
            }
        }
        const geo::Interval range = curve->range();
        const double period = curve->periodic() ? range.max - range.min : 0.0;
        const double gap = start - middle;
        const double turns = period > 0.0 ? std::round(gap / period) * period : 0.0;
        const double speed = curve->derivatives(middle).d1.length();
        if (curve == on.edge->exactCurve && up == (end > start) &&
            std::abs(gap - turns) * speed <= reach) {
            // Once round is the period to the last digit.
            const double once = from + (up ? period : -period);
            const double to = end - turns;
            const bool closes = period > 0.0 && std::abs(to - once) * speed <= reach;
            return Run{curve, from, closes ? once : to, 0.0};
        }
        const auto* one = dynamic_cast<const geo::IntersectionCurve*>(curve.get());
        const auto* two = dynamic_cast<const geo::IntersectionCurve*>(on.edge->exactCurve.get());
        if (one == nullptr || two == nullptr) return std::nullopt;
        const auto both = geo::joined({one, from, middle}, {two, start, end}, reach);
        if (both == nullptr) return std::nullopt;
        return Run{both, both->range().min, both->range().max, 0.0};
    }

    /// Whether @p h starts where one of its surface's parameters runs all the way round at one
    /// point, a pole or an apex: its course on the surface breaks off there, however smoothly it
    /// goes on in space.
    bool atPoint(const topo::HalfEdge& h) const {
        const geo::Surface& surface = *h.face->exactSurface;
        const Vec2 uv = h.pcurve->evaluate(h.pcurveStart);
        const double reach = 2.0 * reachOf(tolerance_, h.edge->tolerance);
        const auto runsRound = [&](const Vec2& turn) {
            return (turn.x > 0.0 || turn.y > 0.0) &&
                   topo::runsAlongPoint(surface, uv, uv + turn, reach);
        };
        return runsRound({topo::uPeriod(surface), 0.0}) || runsRound({0.0, topo::vPeriod(surface)});
    }

    /// Makes the edges of @p in and of @p on, which leaves the vertex it comes to, one edge, where
    /// they are stretches of one.
    void join(Part& part, topo::HalfEdge& in, topo::HalfEdge& on) const {
        topo::HalfEdge& back = *in.twin;
        topo::Edge& edge = *in.edge;
        topo::Edge& rest = *on.edge;
        const auto one = part.of.find(&edge);
        const auto two = part.of.find(&rest);
        if (one != part.of.end() && two != part.of.end()) {
            if (toldApart(one->second, two->second, *on.origin)) return;
        } else if (one != two || in.face != in.twin->face) {
            return;  // two that are made of nothing are pieces of a seam laid since
        }
        if (atPoint(on) || atPoint(back)) return;
        const auto run = runOver(in, on);
        if (!run) return;
        const double first = run->from;
        const double last = run->to;
        topo::HalfEdge& backOn = *on.twin;
        auto course = courseOf(in, on, *run->curve, first, last);
        auto courseBack = courseOf(backOn, back, *run->curve, last, first);
        if (!course || !courseBack || !layWhere(in, *course) || !layWhere(backOn, *courseBack)) {
            return;
        }

        topo::Vertex* gone = on.origin;
        topo::Vertex* far = backOn.origin;
        for (auto [h, by] : {std::make_pair(&on, &in), std::make_pair(&backOn, &back)}) {
            topo::Face& face = *h->face;
            const auto start_ = [&, h = h, by = by](topo::Wire* wire) {
                if (wire != nullptr && wire->halfEdge == h) wire->halfEdge = by;
            };
            start_(face.outerLoop);
            for (topo::Wire* wire : face.innerLoops) start_(wire);
        }
        in.next = on.next;
        in.next->prev = &in;
        back.prev = backOn.prev;
        back.prev->next = &back;
        back.origin = far;
        if (far->halfEdge == &backOn) far->halfEdge = &back;
        in.pcurve = course->curve;
        in.pcurveStart = course->from;
        in.pcurveEnd = course->to;
        back.pcurve = courseBack->curve;
        back.pcurveStart = courseBack->from;
        back.pcurveEnd = courseBack->to;
        const bool forward = edge.halfEdge == &in;
        edge.exactCurve = run->curve;
        edge.curveStart = forward ? first : last;
        edge.curveEnd = forward ? last : first;
        edge.tolerance = std::max({edge.tolerance, rest.tolerance, run->tolerance,
                                   course->deviation, courseBack->deviation});
        if (two != part.of.end()) {
            one->second.insert(one->second.end(), two->second.begin(), two->second.end());
            part.of.erase(two);
        }
        gone->alive = false;
        rest.alive = false;
        on.alive = false;
        backOn.alive = false;
    }

    // --- Checking -------------------------------------------------------------------------

    /// Takes each edge's and vertex's tolerance away that is within @p resolution.
    static void dropWithin(topo::Solid& solid, double resolution) {
        for (topo::Edge& edge : solid.edges()) {
            if (edge.tolerance <= resolution) edge.tolerance = 0.0;
        }
        for (topo::Vertex& vertex : solid.vertices()) {
            if (vertex.tolerance <= resolution) vertex.tolerance = 0.0;
        }
    }

    /// What is wrong with @p solid, by @p own, its resolution. What it has of one of the two solids
    /// that is known to be sound by that resolution is not looked at again.
    std::vector<topo::ExactIssue> faultsOf(const topo::Solid& solid,
                                           const math::ModelTolerance& own) const {
        // Two sizes of one solid may part by a rounding, which is nothing to a check.
        constexpr double kSame = 1.0 + 1e-9;
        std::vector<const topo::Solid*> sound;
        for (const Operand* one : operand_) {
            const double to = one->given->soundTo();
            if (to > 0.0 && to <= kSame * own.linear) sound.push_back(one->given);
        }
        const std::atomic<bool>* cancelled = BooleanCancellation::flag();
        if (sound.empty()) return validateExact(solid, own, cancelled);
        if (checked_ == nullptr || sound != checkedOf_) {
            checked_ = std::make_unique<const topo::CheckedBefore>(sound);
            checkedOf_ = std::move(sound);
        }
        std::vector<topo::ExactIssue> found = validateChanged(solid, *checked_, own, cancelled);
        // A debug build holds every result to the whole check.
        assert(!found.empty() || BooleanCancellation::requested() ||
               validateExact(solid, own).empty());
        return found;
    }

    /// Grows the tolerances of @p part's edges and vertices to what they are found to stand off by,
    /// and checks it all over.
    void settle(Part& part) const {
        topo::Solid& solid = *part.solid;
        if (!solid.isValid() || !solid.checkEulerFormula()) {
            throw Refusal{"the faces do not close into a body: " + solid.validationReport()};
        }
        const topo::ToleranceGrowth growth(topo::exactExtent(solid));
        const math::ModelTolerance& own = growth.resolution;
        const auto grow = [&](double& tolerance, double gap) {
            if (gap <= own.effective(tolerance)) return true;
            const double most = kMayStandOff * std::max(tolerance_.linear, tolerance);
            return gap <= most && growth.grow(tolerance, gap);
        };
        for (int round = 0;; ++round) {
            const std::vector<topo::ExactIssue> issues = faultsOf(solid, own);
            stopIfCancelled();
            if (issues.empty()) break;
            bool grown = round < kGrowings;
            for (const topo::ExactIssue& issue : issues) {
                if (!grown) break;
                if (issue.kind == topo::ExactIssueKind::VertexOffCurve) {
                    const topo::Edge& edge = *issue.edge;
                    const auto off = [&](double t, const topo::Vertex& v) {
                        return (edge.exactCurve->evaluate(t) - v.point).length();
                    };
                    topo::Vertex& start = *edge.halfEdge->origin;
                    topo::Vertex& end = *edge.halfEdge->twin->origin;
                    grown = grow(start.tolerance, off(edge.curveStart, start)) &&
                            grow(end.tolerance, off(edge.curveEnd, end));
                } else if (issue.halfEdge != nullptr) {
                    const topo::HalfEdge& h = *issue.halfEdge;
                    const topo::PcurveGaps gaps = topo::pcurveGaps(h, own);
                    grown = grow(h.origin->tolerance, gaps.start) &&
                            grow(h.next->origin->tolerance, gaps.end) &&
                            grow(h.edge->tolerance, gaps.strays);
                } else if (round > 0) {
                    grown = false;
                }
            }
            if (!grown) {
                const topo::ExactIssue& issue = issues.front();
                const topo::Face* face =
                    issue.face != nullptr ? issue.face : issue.edge->halfEdge->face;
                throw Refusal{"face " + nameOf(*face) + " did not come out right: " + issue.detail};
            }
        }
        dropWithin(solid, own.linear);
        part.soundTo = own.linear;
        for (const bool coarse : {true, false}) {
            const detail::ShellVolumes found =
                detail::measureShellVolumes(solid, coarse, BooleanCancellation::flag());
            stopIfCancelled();
            if (!found.problem.empty()) {
                throw Refusal{"a body's volume could not be measured: " + found.problem};
            }
            part.volume = found.volumes.front();
            if (std::abs(part.volume) > found.errors.front()) return;
        }
        throw Refusal{"face " + nameOf(solid.faces().front()) +
                      " and those round it enclose nothing"};
    }

    // --- Names ----------------------------------------------------------------------------

    /// The name of a face or an edge of the result, and those of the ones it was put together from.
    struct Joint {
        std::string* name = nullptr;
        std::vector<std::string> of;
    };

    /// Gives what was put together from pieces of one face, or edge, that face's own name again,
    /// where no other piece of it is left.
    static void nameWhole(std::vector<Joint>& all) {
        const auto isOf = [](const std::string& name, const std::string& whole) {
            static constexpr std::string_view kPiece = "/piece:";
            return name.compare(0, whole.size(), whole) == 0 &&
                   (name.size() == whole.size() ||
                    name.compare(whole.size(), kPiece.size(), kPiece) == 0);
        };
        for (Joint& joint : all) {
            for (std::string whole = wholeOf(*joint.name); !whole.empty(); whole = wholeOf(whole)) {
                const bool together =
                    std::any_of(joint.of.begin(), joint.of.end(), [&](const std::string& name) {
                        return isOf(name, whole) && !isOf(name, *joint.name);
                    });
                if (!together || std::any_of(all.begin(), all.end(), [&](const Joint& other) {
                        return &other != &joint && isOf(*other.name, whole);
                    })) {
                    break;
                }
                *joint.name = whole;
            }
        }
    }

    /// The name of the next piece of @p whole after number @p k, which becomes its number: one that
    /// none of @p names is or is a piece of. An edge or a face that was a piece before this
    /// Boolean keeps its name, and new pieces beside it have others.
    static std::string nextPieceOf(const std::string& whole, int& k,
                                   const std::set<std::string>& names) {
        for (;;) {
            std::string name = topo::TopologyID::fromTag(whole).child("piece", ++k).tag();
            if (names.count(name) == 0 && !isUnder(names, name)) return name;
        }
    }

    /// Whether any of @p names is a piece of @p whole.
    static bool isUnder(const std::set<std::string>& names, const std::string& whole) {
        const std::string piece = whole + "/piece:";
        const auto next = names.lower_bound(piece);
        return next != names.end() && next->compare(0, piece.size(), piece) == 0;
    }

    /// The edges of the solids that part the two faces @p between and that some of @p pieces are
    /// stretches of: each by its solid and its place in it, the first solid's first.
    std::set<std::pair<int, int>> originalsOf(const std::vector<int>& pieces,
                                              const std::array<const Made*, 2>& between) const {
        std::set<std::pair<int, int>> found;
        for (const int p : pieces) {
            if (isSection(p)) continue;
            for (const int s : {kFirst, kSecond}) {
                const Operand& solid = *operand_[at(s)];
                const auto isPartOf = [&](const Made* made, const topo::Face* face) {
                    return std::any_of(
                        made->sources.begin(), made->sources.end(), [&](const Source& source) {
                            return source.first == s && solid.faces[source.second].face == face;
                        });
                };
                for (const int e : piece(p).of[at(s)]) {
                    const topo::Face* one = solid.edges[at(e)].edge->halfEdge->face;
                    const topo::Face* two = solid.edges[at(e)].edge->halfEdge->twin->face;
                    if (!(isPartOf(between[0], one) && isPartOf(between[1], two)) &&
                        !(isPartOf(between[0], two) && isPartOf(between[1], one))) {
                        continue;
                    }
                    found.emplace(s, e);
                }
            }
        }
        return found;
    }

    void nameEdges() {
        struct Named {
            topo::Edge* edge = nullptr;
            Place place{};
            std::string name;
            std::vector<std::string> of;
            bool fresh = false;  ///< named after its faces, not after an edge it is what is left of
        };
        std::vector<Named> all;
        for (Part& part : parts_) {
            for (topo::Edge& edge : part.solid->edges()) {
                const auto pieces = part.of.find(&edge);
                if (!edge.alive || pieces == part.of.end()) continue;
                const topo::Face* one = edge.halfEdge->face;
                const topo::Face* two = edge.halfEdge->twin->face;
                if (two->topoId < one->topoId) std::swap(one, two);
                const std::array<const Made*, 2> between{&faces_[at(part.made.at(one))],
                                                         &faces_[at(part.made.at(two))]};
                edge.topoId = {};
                Named named;
                named.edge = &edge;
                const auto originals = originalsOf(pieces->second, between);
                // One of the second solid's between two faces that go by the first one's names now,
                // and so by theirs too.
                const auto isFirsts = [](const Made* made) {
                    return made->sources.front().first == kFirst;
                };
                const bool renamed = !originals.empty() && originals.begin()->first != kFirst &&
                                     std::all_of(between.begin(), between.end(), isFirsts);
                if (!originals.empty() && !renamed) {
                    const auto& [s, e] = *originals.begin();
                    const auto& stretches = imprint_.piecesOf[at(s)][at(e)];
                    std::size_t first = stretches.size();
                    for (const int p : pieces->second) {
                        const auto found = std::find(stretches.begin(), stretches.end(), p);
                        first =
                            std::min(first, static_cast<std::size_t>(found - stretches.begin()));
                    }
                    // By their numbers, which are never level.
                    named.place = {2.0 * static_cast<double>(first)};
                    named.name = operand_[at(s)]->edges[at(e)].edge->topoId.tag();
                    for (const auto& [solid, place] : originals) {
                        named.of.push_back(
                            operand_[at(solid)]->edges[at(place)].edge->topoId.tag());
                    }
                } else {
                    const FaceDomain& face = domainOf(between[0]->sources.front());
                    const geo::Surface& surface = *face.face->exactSurface;
                    const Vec2 uv = surface.invert(
                        edge.exactCurve->evaluate(0.5 * (edge.curveStart + edge.curveEnd)));
                    named.place = placeInOrder(
                        face, {intoWindow(uv.x, face.box.u.min, topo::uPeriod(surface)),
                               intoWindow(uv.y, face.box.v.min, topo::vPeriod(surface))});
                }
                if (named.name.empty() && one->topoId.isValid() && two->topoId.isValid()) {
                    named.name = edgeNameBetween(one->topoId.tag(), two->topoId.tag());
                    named.fresh = true;
                }
                if (!named.name.empty()) all.push_back(std::move(named));
            }
        }
        std::vector<Joint> joints;
        joints.reserve(all.size());
        for (Named& named : all) joints.push_back({&named.name, std::move(named.of)});
        nameWhole(joints);
        std::map<std::string, std::vector<Named>> of;
        for (Named& named : all) of[named.name].push_back(named);
        std::set<std::string> names;
        for (const auto& [name, edges] : of) names.insert(name);
        for (auto& [name, edges] : of) {
            std::vector<Place> places;
            places.reserve(edges.size());
            for (const Named& named : edges) places.push_back(named.place);
            int piece = -1;
            const bool whole = edges.size() == 1 && !(edges.front().fresh && isUnder(names, name));
            // A seam is `<face>/seam:<k>`, however few there are.
            const bool seam = name.size() > 5 && name.compare(name.size() - 5, 5, "/seam") == 0;
            for (const std::size_t k : inOrder(places)) {
                edges[k].edge->topoId =
                    topo::TopologyID::fromTag(seam    ? name + ":" + std::to_string(++piece)
                                              : whole ? name
                                                      : nextPieceOf(name, piece, names));
            }
        }
    }

    // --- Bodies ---------------------------------------------------------------------------

    /// Each shell that faces out, with the cavities that lie in it.
    Assembled bodies() const {
        Assembled out;
        std::vector<std::unique_ptr<topo::Solid>>& bodies = out.bodies;
        std::vector<const Part*> outer;
        std::vector<std::vector<const Part*>> partsOf;  // of each body
        for (const Part& part : parts_) {
            if (part.volume < 0.0) continue;
            outer.push_back(&part);
            partsOf.push_back({&part});
            bodies.push_back(std::make_unique<topo::Solid>());
            append(*bodies.back(), *part.solid);
        }
        std::vector<std::optional<Operand>> prepared(outer.size());
        for (const Part& cavity : parts_) {
            if (!(cavity.volume < 0.0)) continue;
            std::optional<std::size_t> around;
            for (std::size_t b = 0; b < outer.size(); ++b) {
                if (around && outer[b]->volume >= outer[*around]->volume) continue;
                if (outer[b]->volume < -cavity.volume) continue;
                std::optional<Operand>& body = prepared[b];
                if (!body) body = prepare(*outer[b]->solid, tolerance_);
                if (holdsCavity(*body, cavity)) around = b;
            }
            if (!around) {
                throw Refusal{"the cavity of face " + nameOf(cavity.solid->faces().front()) +
                              " lies in no body"};
            }
            append(*bodies[*around], *cavity.solid);
            // It was settled as a solid by itself, and is smaller than what it is in.
            dropWithin(*bodies[*around], topo::exactTolerance(*bodies[*around]).linear);
            partsOf[*around].push_back(&cavity);
        }
        const std::array<ShellPlaces, 2> places{placesOfShells(*operand_[0]->solid),
                                                placesOfShells(*operand_[1]->solid)};
        for (std::size_t b = 0; b < bodies.size(); ++b) {
            out.origins.push_back(originOf(partsOf[b], places));
            double soundTo = 0.0;  // of its skin: a cavity is smaller, and was held to less
            for (const Part* part : partsOf[b]) soundTo = std::max(soundTo, part->soundTo);
            bodies[b]->noteSound(soundTo);
        }
        return out;
    }

    using ShellPlaces = std::unordered_map<const topo::Shell*, std::size_t>;
    static ShellPlaces placesOfShells(const topo::Solid& solid) {
        ShellPlaces places;
        for (const topo::Shell& shell : solid.shells()) places.emplace(&shell, places.size());
        return places;
    }

    /// The operands' shells that the faces of @p parts are of.
    BooleanResult::Origin originOf(const std::vector<const Part*>& parts,
                                   const std::array<ShellPlaces, 2>& places) const {
        std::array<std::set<std::size_t>, 2> of;
        for (const Part* part : parts) {
            for (const auto& [face, made] : part->made) {
                for (const auto& [solid, index] : faces_[at(made)].sources) {
                    const auto s = static_cast<std::size_t>(solid);
                    const auto shell = places[s].find(operand_[s]->faces[index].face->shell);
                    if (shell != places[s].end()) of[s].insert(shell->second);
                }
            }
        }
        return {{of[0].begin(), of[0].end()}, {of[1].begin(), of[1].end()}};
    }

    bool holdsCavity(const Operand& body, const Part& cavity) const {
        if (!body.problem.empty()) throw Refusal{body.problem};
        // One that touches the body there may lie on either side of it.
        const auto side = [&](const Vec3& p) -> std::optional<bool> {
            const Probed probed = pointInSolid(body, p, tolerance_);
            if (!probed.problem.empty() || probed.where == Where::On) return std::nullopt;
            return probed.where == Where::Inside;
        };
        for (const Vec3& p : cavity.inside) {
            if (const auto within = side(p)) return *within;
        }
        // It may touch it all along a curve through those, as a ball does the pipe it fits.
        const Operand own = prepare(*cavity.solid, tolerance_);
        for (const FaceDomain& face : own.faces) {
            for (const Vec3& p : placesIn(face, tolerance_)) {
                if (const auto within = side(p)) return *within;
            }
        }
        throw Refusal{"it could not be told which body the cavity of face " +
                      nameOf(cavity.solid->faces().front()) + " lies in"};
    }

    std::array<const Operand*, 2> operand_;
    std::array<const Split*, 2> split_;
    const Imprint& imprint_;
    const Sections& sections_;
    const std::vector<RegionAt>& regions_;
    BooleanType type_;
    math::ModelTolerance tolerance_;
    std::size_t pieces_;
    /// The two solids for faultsOf, once it is asked, and the coarser of the resolutions they
    /// passed at.
    mutable std::unique_ptr<const topo::CheckedBefore> checked_;
    mutable std::vector<const topo::Solid*> checkedOf_;

    std::vector<bool> kept_, reversed_;        ///< of each region
    std::vector<std::vector<int>> firstHalf_;  ///< of each loop of each region
    std::vector<Half> halves_;
    Joined oneFace_{0};  ///< the regions that are one face
    /// Of the first region of each face: whether it is the only one, and whether edges of it went.
    std::vector<bool> alone_, changed_;
    std::map<std::pair<Source, Source>, bool> isOn_;  ///< what isOn() has found
    std::vector<int> faceOfRegion_;                   ///< of each region kept, into faces_
    std::vector<Made> faces_;
    std::vector<Part> parts_;
};

}  // namespace

Assembled assemble(const Operand& a, const Operand& b, const Imprint& imprint,
                   const Sections& sections, const Split& one, const Split& two,
                   const Classified& classified, BooleanType type,
                   const math::ModelTolerance& tolerance) {
    Assembled out;
    if (!classified.problem.empty()) {
        out.problem = classified.problem;
        return out;
    }
    try {
        out = Assembler(a, b, imprint, sections, one, two, classified, type, tolerance).run();
    } catch (const Refusal& refusal) {
        out.problem = refusal.why;
    } catch (const std::exception& e) {
        out.problem = std::string("the faces could not be joined: ") + e.what();
    }
    return out;
}

void orderLoops(topo::Face& face, const math::ModelTolerance& tolerance) {
    const geo::Surface& surface = *face.exactSurface;
    std::vector<topo::Wire*> wires{face.outerLoop};
    wires.insert(wires.end(), face.innerLoops.begin(), face.innerLoops.end());
    const auto roundIt = [&](const topo::Wire* wire) {
        if (wire == nullptr) return false;
        std::vector<const topo::HalfEdge*> ring;
        const topo::HalfEdge* h = wire->halfEdge;
        do {
            ring.push_back(h);
            h = h->next;
        } while (h != wire->halfEdge);
        std::vector<double> allowances;
        allowances.reserve(ring.size());
        for (const topo::HalfEdge* k : ring) {
            allowances.push_back(topo::joinAllowance(*k, tolerance));
        }
        topo::LoopPolygon chain;
        // One that winds round its surface is an end of it. One through both its poles bounds what
        // is on either side of it: the face's, if it can.
        if (!topo::unwrapLoop(ring, topo::loopSamplesFor(ring, surface), surface,
                              topo::uPeriod(surface), topo::vPeriod(surface), allowances, chain,
                              topo::loopSense(face, true))) {
            return true;
        }
        return topo::loopTurn(chain, topo::uPeriod(surface), topo::vPeriod(surface)) ==
               (face.reversed ? -1 : 1);
    };
    const auto first = std::find_if(wires.begin(), wires.end(), roundIt);
    face.outerLoop = first == wires.end() ? nullptr : *first;
    if (first != wires.end()) wires.erase(first);
    wires.erase(std::remove(wires.begin(), wires.end(), nullptr), wires.end());
    face.innerLoops = std::move(wires);
}

void append(topo::Solid& to, const topo::Solid& from) {
    std::unordered_map<const topo::Vertex*, topo::Vertex*> vertexOf;
    std::unordered_map<const topo::HalfEdge*, topo::HalfEdge*> halfOf;
    std::unordered_map<const topo::Edge*, topo::Edge*> edgeOf;
    for (const topo::Vertex& v : from.vertices()) {
        if (!v.alive) continue;
        topo::Vertex* copy = to.allocVertex();
        copy->topoId = v.topoId;
        copy->point = v.point;
        copy->tolerance = v.tolerance;
        vertexOf[&v] = copy;
    }
    for (const topo::Edge& e : from.edges()) {
        if (!e.alive) continue;
        topo::Edge* copy = to.allocEdge();
        const uint32_t id = copy->id;
        *copy = e;
        copy->id = id;
        edgeOf[&e] = copy;
        for (const topo::HalfEdge* h : {e.halfEdge, e.halfEdge->twin}) {
            topo::HalfEdge* made = to.allocHalfEdge();
            const uint32_t halfId = made->id;
            *made = *h;
            made->id = halfId;
            halfOf[h] = made;
        }
    }
    for (const auto& [h, copy] : halfOf) {
        copy->origin = vertexOf.at(h->origin);
        copy->twin = halfOf.at(h->twin);
        copy->next = halfOf.at(h->next);
        copy->prev = halfOf.at(h->prev);
        copy->edge = edgeOf.at(h->edge);
    }
    for (const auto& [e, copy] : edgeOf) copy->halfEdge = halfOf.at(e->halfEdge);
    for (const auto& [v, copy] : vertexOf) {
        copy->halfEdge = v->halfEdge != nullptr ? halfOf.at(v->halfEdge) : nullptr;
    }
    for (const topo::Shell& s : from.shells()) {
        topo::Shell* shell = nullptr;
        for (const topo::Face* f : s.faces) {
            if (!f->alive) continue;
            if (shell == nullptr) {
                shell = to.allocShell();
                shell->solid = &to;
            }
            topo::Face* face = to.allocFace();
            const uint32_t id = face->id;
            *face = *f;
            face->id = id;
            face->shell = shell;
            shell->faces.push_back(face);
            const auto copied = [&](const topo::Wire* wire) {
                topo::Wire* made = to.allocWire();
                made->halfEdge = halfOf.at(wire->halfEdge);
                topo::HalfEdge* h = made->halfEdge;
                do {
                    h->face = face;
                    h = h->next;
                } while (h != made->halfEdge);
                return made;
            };
            face->outerLoop = f->outerLoop != nullptr ? copied(f->outerLoop) : nullptr;
            face->innerLoops.clear();
            for (const topo::Wire* wire : f->innerLoops) face->innerLoops.push_back(copied(wire));
        }
    }
}

}  // namespace hz::model::exact
