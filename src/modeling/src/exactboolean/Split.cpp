#include "Split.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <functional>
#include <iterator>
#include <limits>
#include <numeric>
#include <optional>
#include <tuple>
#include <utility>

#include "Extents.h"
#include "Places.h"
#include "Probe.h"
#include "Work.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/curves/Line2D.h"
#include "horizon/geometry/curves/Nurbs2D.h"
#include "horizon/math/Constants.h"
#include "horizon/topology/LoopUnwrap.h"

namespace hz::model::exact {

using math::Vec2;
using math::Vec3;

namespace {

/// Edges that leave a vertex this close together (radians) or closer are ordered by where they
/// first stand clear of each other. Two arcs that part at less than the square root of four
/// tolerances over their radius have not stood clear before they may cross again, which is well
/// below this for any arc the model can hold; and the walk only confirms what tangents this far
/// apart say.
constexpr double kNearlyTogether = 0.1;

/// How far apart, in reaches, two edges are clear of each other.
constexpr double kStandClear = 2.0;

/// The walk along two edges starts this many reaches out from their vertex, and each step is twice
/// as far.
constexpr double kFirstStep = 8.0;

/// How far, in tolerances, a point well inside a region is from each of its edges, at the least.
constexpr double kWellInside = 4.0;

/// How many parts a curved course is cut into where winding numbers are taken of it.
constexpr int kParts = 8;

/// How many chords a side is drawn as in the search for a point well inside.
constexpr int kChords = 16;

/// The most steps by which the place where a side is crossed is found.
constexpr int kCrossingSteps = 60;

/// How many of a region's sides are looked from first.
constexpr int kFirstLooks = 8;

/// How finely places on a face are told apart in their order.
constexpr double kCells = 1e6;

/// How far a face's parameter runs, whose range is @p range: round its surface, where it closes.
double widthOf(const geo::Interval& range, double period) {
    return period > 0.0 ? period : range.max - range.min;
}

/// How much farther from the edges, in proportion, a place must be to be taken before one that was
/// found earlier: more than rounding, so that the same one is taken on every platform.
constexpr double kBetter = 1.0 + 1e-6;

/// Two ways that leave a pole within this part of a turn of each other leave it together: which of
/// them is first cannot be told by the turn between them, which is known no better than the end of
/// a fitted course.
constexpr double kNoTurn = 1e-3;

/// The most steps by which a pcurve's parameter is found.
constexpr int kNewtonSteps = 12;

std::size_t at(int i) {
    return static_cast<std::size_t>(i);
}

/// @p v at length one, however short; nothing where it has no length.
Vec3 unit(const Vec3& v) {
    const double length = v.length();
    return length > 0.0 ? v * (1.0 / length) : Vec3();
}

/// A curve on the face that may bound regions of it: a piece of its own border, one side of which
/// is outside the face, or a section or a piece of the other solid's edges, both sides of which are
/// inside.
struct Arc {
    bool section = false;
    bool closes = true;  ///< a section that divides the face, if anything does
    int place = -1;
    const geo::Curve3* curve = nullptr;
    double t0 = 0.0, t1 = 0.0;
    int start = -1, end = -1;
    double tolerance = 0.0;
    std::shared_ptr<const geo::Curve2D> course;  ///< on the face, from @c from at t0 to @c to at t1
    double from = 0.0, to = 0.0;
    /// Whether the face lies on its left when it is run forward, and when it is run backward.
    std::array<bool, 2> bounds{true, true};

    bool border() const { return !(bounds[0] && bounds[1]); }
    Vec3 along(double part) const { return curve->evaluate(t0 + (t1 - t0) * part); }
};

// An arc run one way is a dart: 2 * arc run forward, and one more run backward.
int twinOf(int dart) {
    return dart ^ 1;
}

/// The darts a region has on its left, one after another.
struct Walk {
    std::vector<int> darts;
    std::vector<Vec2> shifts;  ///< by which each one's course is moved
    std::vector<UvPiece> pieces;
    Vec2 start;
    Vec2 winding;  ///< from its start to where it closes, whole periods
    int turnsU = 0, turnsV = 0;
    double area = 0.0;   ///< under it, about its start; the area it bounds where it winds nowhere
    int component = -1;  ///< of the arcs, joined at their vertices

    bool winds() const { return turnsU != 0 || turnsV != 0; }
};

/// The area under @p curve between its parameters @p t0 and @p t1, moved by @p shift, about @p o.
double areaUnder(const geo::Curve2D& curve, double t0, double t1, const Vec2& shift,
                 const Vec2& o) {
    if (dynamic_cast<const geo::Line2D*>(&curve) != nullptr) {
        return 0.5 * (curve.evaluate(t0) + shift - o).cross(curve.evaluate(t1) + shift - o);
    }
    std::vector<double> breaks{t0};
    if (const auto* spline = dynamic_cast<const geo::Nurbs2D*>(&curve)) {
        for (const double knot : spline->curve().knots()) {
            if (knot > std::min(t0, t1) && knot < std::max(t0, t1)) breaks.push_back(knot);
        }
        breaks.push_back(t1);
        std::sort(breaks.begin(), breaks.end());
        breaks.erase(std::unique(breaks.begin(), breaks.end()), breaks.end());
        if (t1 < t0) std::reverse(breaks.begin(), breaks.end());
    } else {
        for (int i = 1; i <= kParts; ++i) breaks.push_back(t0 + (t1 - t0) * i / kParts);
    }
    // Five-point Gauss-Legendre: exact for a cubic course, and to rounding for an eighth of a turn
    // of a circle.
    constexpr std::array<double, 5> kNodes = {0.0, 0.5384693101056831, -0.5384693101056831,
                                              0.9061798459386640, -0.9061798459386640};
    constexpr std::array<double, 5> kWeights = {0.5688888888888889, 0.4786286704993665,
                                                0.4786286704993665, 0.2369268850561891,
                                                0.2369268850561891};
    double twice = 0.0;
    for (std::size_t i = 0; i + 1 < breaks.size(); ++i) {
        const double middle = 0.5 * (breaks[i] + breaks[i + 1]);
        const double half = 0.5 * (breaks[i + 1] - breaks[i]);
        for (std::size_t k = 0; k < kNodes.size(); ++k) {
            const double t = middle + half * kNodes[k];
            twice +=
                half * kWeights[k] * (curve.evaluate(t) + shift - o).cross(curve.derivative(t, 1));
        }
    }
    return 0.5 * twice;
}

/// @p a with its box moved by @p by.
UvPiece moved(UvPiece piece, const Vec2& by) {
    piece.shift += by;
    piece.a += by;
    piece.b += by;
    piece.box.min += by;
    piece.box.max += by;
    return piece;
}

UvPiece straight(const Vec2& a, const Vec2& b) {
    UvPiece jump;
    jump.a = a;
    jump.b = b;
    jump.box.add(a);
    jump.box.add(b);
    return jump;
}

/// How far from the nearest whole number of periods is @p x, as that number.
int periodsIn(double x, double period) {
    return period > 0.0 ? static_cast<int>(std::lround(x / period)) : 0;
}

/// A section on a face, and its course there.
struct OnFace {
    int section = -1;
    const geo::Pcurve* course = nullptr;
};

/// How many faces of solid @p s @p section is in.
std::ptrdiff_t facesOf(const Section& section, int s) {
    return 1 + std::count_if(section.also.begin(), section.also.end(),
                             [&](const Section::AlsoOn& on) { return on.solid == s; });
}

/// One face being divided.
class Splitter {
public:
    Splitter(const Operand& solid, int which, std::size_t f, const Imprint& imprint,
             const Sections& sections, const std::vector<OnFace>& onFace,
             const std::vector<std::pair<int, std::size_t>>& lying,
             const math::ModelTolerance& tolerance, FaceSplit& out)
        : solid_(solid),
          which_(which),
          domain_(solid.faces[f]),
          surface_(*domain_.face->exactSurface),
          imprint_(imprint),
          sections_(sections),
          tolerance_(tolerance),
          periodU_(topo::uPeriod(surface_)),
          periodV_(topo::vPeriod(surface_)),
          out_(out) {
        for (const auto& ring : domain_.rings) addBorder(ring);
        for (const OnFace& on : onFace) {
            const Section& section = sections.all[at(on.section)];
            const geo::Pcurve& course = *on.course;
            Arc arc;
            arc.section = true;
            // The other solid is on both sides of it, or on neither, where the faces only touch,
            // and where two of its faces cross this one.
            arc.closes = !section.touch && facesOf(section, 1 - which) % 2 == 1;
            arc.place = on.section;
            arc.curve = section.curve.get();
            arc.t0 = section.t0;
            arc.t1 = section.t1;
            arc.start = section.start;
            arc.end = section.end;
            arc.tolerance = section.tolerance;
            arc.course = course.curve;
            arc.from = course.start;
            arc.to = course.end;
            arcs_.push_back(std::move(arc));
        }
        for (const auto& [p, l] : lying) {
            const geo::Pcurve& course = imprint.pieces[at(p)].lyingOn[l].course;
            arcs_.push_back(onPiece(p, course.curve, course.start, course.end));
        }
    }

    void run() {
        dropWhatDividesNothing();
        if (std::all_of(arcs_.begin(), arcs_.end(), [](const Arc& a) { return a.border(); })) {
            FaceRegion region = asItWas();
            const bool wide = findInside(region, false);
            (wide ? out_.regions : out_.thin).push_back(std::move(region));
            return;
        }
        for (FaceRegion& region : regions()) {
            if (findInside(region, true)) {
                out_.regions.push_back(std::move(region));
            } else {
                out_.thin.push_back(std::move(region));
            }
        }
        std::vector<Place> places;
        places.reserve(out_.regions.size());
        for (const FaceRegion& region : out_.regions) places.push_back(placeOfRegion(region));
        std::vector<FaceRegion> sorted;
        sorted.reserve(places.size());
        for (const std::size_t r : inOrder(places)) sorted.push_back(std::move(out_.regions[r]));
        out_.regions = std::move(sorted);
    }

private:
    /// Where @p region comes among the face's: by the lower corner of the box round what bounds it
    /// from outside, by how far that reaches, and by its middle, which tells the two halves of a
    /// square cut from corner to corner apart. One that winds round the face starts nowhere.
    Place placeOfRegion(const FaceRegion& region) const {
        if (region.loops.empty() || region.everywhere) return {};
        ParameterBox box;
        std::vector<Vec2> corners;
        const RegionLoop& outer = region.loops.front();
        for (std::size_t l = 0; l < region.loops.size(); ++l) {
            const RegionLoop& loop = region.loops[l];
            const bool winds = loop.windingU != 0 || loop.windingV != 0;
            if (l > 0 && !winds) break;
            for (const LoopSide& side : loop.sides) {
                for (int i = 0; i < kChords; ++i) {
                    const double t = side.from + (side.to - side.from) * i / kChords;
                    const Vec2 p = side.course->evaluate(t) + side.shift;
                    box.add(p);
                    if (l == 0) corners.push_back(p);
                }
            }
        }
        const Vec2 lo = box.min;
        Vec2 middle;
        double area = 0.0;
        for (std::size_t k = 0; k < corners.size(); ++k) {
            const Vec2 a = corners[k] - lo;
            const Vec2 b = corners[(k + 1) % corners.size()] - lo;
            const double twice = a.x * b.y - b.x * a.y;
            area += twice;
            middle += (a + b) * (twice / 3.0);
        }
        middle = area != 0.0 ? middle * (1.0 / area) : Vec2();
        Place place = placeInOrder(domain_, {intoWindow(lo.x, domain_.box.u.min, periodU_),
                                             intoWindow(lo.y, domain_.box.v.min, periodV_)});
        const double perU = kCells / widthOf(domain_.box.u, periodU_);
        const double perV = kCells / widthOf(domain_.box.v, periodV_);
        place[2] = (box.max.x - lo.x) * perU;
        place[3] = (box.max.y - lo.y) * perV;
        place[4] = middle.x * perU;
        place[5] = middle.y * perV;
        if (outer.windingU != 0) place[0] = place[2] = place[4] = place[5] = 0.0;
        if (outer.windingV != 0) place[1] = place[3] = place[4] = place[5] = 0.0;
        return place;
    }

    // --- Arcs -----------------------------------------------------------------------------

    Arc onPiece(int p, std::shared_ptr<const geo::Curve2D> course, double from, double to) const {
        const EdgePiece& piece = imprint_.pieces[at(p)];
        Arc arc;
        arc.place = p;
        arc.curve = piece.curve.get();
        arc.t0 = piece.t0;
        arc.t1 = piece.t1;
        arc.start = piece.start;
        arc.end = piece.end;
        arc.tolerance = piece.tolerance;
        arc.course = std::move(course);
        arc.from = from;
        arc.to = to;
        return arc;
    }

    /// The parameter of @p h's pcurve at the point @p p of its edge, looked for from @p guess.
    double onCourse(const topo::HalfEdge& h, const Vec3& p, double guess) const {
        const double low = std::min(h.pcurveStart, h.pcurveEnd);
        const double high = std::max(h.pcurveStart, h.pcurveEnd);
        const auto off = [&](double s) {
            const Vec2 uv = h.pcurve->evaluate(s);
            return (surface_.evaluate(uv.x, uv.y) - p).length();
        };
        const auto settle = [&](double s) {
            double far = off(s);
            for (int i = 0; i < kNewtonSteps; ++i) {
                const Vec2 uv = h.pcurve->evaluate(s);
                const Vec2 rate = h.pcurve->derivative(s, 1);
                const auto d = surface_.derivatives(uv.x, uv.y);
                const Vec3 along = d.du * rate.x + d.dv * rate.y;
                const double speed2 = along.lengthSquared();
                if (!(speed2 > 0.0)) break;
                const double next = std::clamp(s - (d.point - p).dot(along) / speed2, low, high);
                const double nextFar = off(next);
                if (!(nextFar < far)) break;
                s = next;
                far = nextFar;
            }
            return std::make_pair(far, s);
        };
        std::pair<double, double> best = settle(guess);
        if (best.first <= tolerance_.linear) return best.second;
        // A course that runs at its own pace, so that the guess was far off.
        for (int i = 0; i <= 4 * kChords; ++i) {
            best = std::min(best, settle(low + (high - low) * i / (4 * kChords)));
        }
        return best.second;
    }

    /// Whether @p h is one of a seam's two uses.
    static bool isSeam(const topo::HalfEdge& h) {
        return h.twin != nullptr && h.twin->face == h.face;
    }

    /// The pieces of @p h's edge in the order it runs them, each with its course on the face, and
    /// whether @p h runs it forward.
    std::vector<std::pair<Arc, bool>> piecesAlong(const topo::HalfEdge& h) const {
        const topo::Edge& edge = *h.edge;
        const int e = placeOfEdge(edge);
        const auto& marks = imprint_.marksOf[at(which_)][at(e)];
        const auto& pieces = imprint_.piecesOf[at(which_)][at(e)];
        const bool rising = (edge.halfEdge == &h) == (edge.curveStart < edge.curveEnd);
        const double first = rising ? h.pcurveStart : h.pcurveEnd;
        const double last = rising ? h.pcurveEnd : h.pcurveStart;
        std::vector<double> cuts{first};
        const double length = marks.back().t - marks.front().t;
        for (std::size_t k = 1; k + 1 < marks.size(); ++k) {
            const double t = marks[k].t;
            const double guess = first + (last - first) * ((t - marks.front().t) / length);
            cuts.push_back(onCourse(h, edge.exactCurve->evaluate(t), guess));
        }
        cuts.push_back(last);
        std::vector<std::pair<Arc, bool>> along;
        for (std::size_t k = 0; k < pieces.size(); ++k) {
            if (!((cuts[k + 1] - cuts[k]) * (last - first) > 0.0)) {
                throw Refusal{"edge " + nameOf(edge) + " does not follow its course on it, near " +
                              placeOf(edge.exactCurve->evaluate(marks[k].t))};
            }
            const EdgePiece& piece = imprint_.pieces[at(pieces[k])];
            const bool same = runsWith(piece, edge, marks[k].t, marks[k + 1].t);
            along.emplace_back(onPiece(pieces[k], h.pcurve, same ? cuts[k] : cuts[k + 1],
                                       same ? cuts[k + 1] : cuts[k]),
                               rising == same);
        }
        if (!rising) std::reverse(along.begin(), along.end());
        return along;
    }

    /// The pieces of @p ring, one of the face's loops, as arcs, its seams left out where the other
    /// solid does not run along them.
    void addBorder(const std::vector<const topo::HalfEdge*>& ring) {
        for (const topo::HalfEdge* h : ring) {
            // A seam is walked twice, once each way.
            const bool seam = isSeam(*h);
            if (seam && h->edge->halfEdge != h) continue;
            for (auto& [arc, forward] : piecesAlong(*h)) {
                const EdgePiece& piece = imprint_.pieces[at(arc.place)];
                if (seam && piece.lyingOn.empty() && piece.of[at(1 - which_)].empty()) continue;
                if (!seam) {
                    // The half-edge has the face on its left as seen from outside it.
                    const bool left = forward != domain_.face->reversed;
                    arc.bounds = {left, !left};
                }
                arcs_.push_back(std::move(arc));
            }
        }
    }

    int placeOfEdge(const topo::Edge& edge) const {
        const std::size_t f = static_cast<std::size_t>(&domain_ - solid_.faces.data());
        const auto& edges = solid_.edgesOf[f];
        const auto found = std::find_if(edges.begin(), edges.end(),
                                        [&](int e) { return solid_.edges[at(e)].edge == &edge; });
        return *found;
    }

    /// Whether @p piece, the stretch of @p edge between @p t0 and @p t1, runs the way the edge's
    /// curve does: it may have the curve of an edge it is shared with.
    static bool runsWith(const EdgePiece& piece, const topo::Edge& edge, double t0, double t1) {
        if (piece.curve == edge.exactCurve && piece.t0 == t0) return true;
        const double middle = 0.5 * (piece.t0 + piece.t1);
        const double t = nearestOn(*edge.exactCurve, t0, t1, piece.curve->evaluate(middle)).t;
        return piece.curve->derivatives(middle).d1.dot(edge.exactCurve->derivatives(t).d1) > 0.0;
    }

    int startOf(int dart) const {
        const Arc& arc = arcs_[at(dart / 2)];
        return dart % 2 == 0 ? arc.start : arc.end;
    }

    // --- Round a vertex -------------------------------------------------------------------

    /// The place @p part of the way along @p dart.
    Vec3 pointOn(int dart, double part) const {
        return arcs_[at(dart / 2)].along(dart % 2 == 0 ? part : 1.0 - part);
    }

    /// The farthest that anything at @p dart's start, or along it, stands from where it is given.
    double reachAt(int dart, int other) const {
        return std::max(
            reachOf(tolerance_, arcs_[at(dart / 2)].tolerance, arcs_[at(other / 2)].tolerance),
            imprint_.vertices[at(startOf(dart))].tolerance);
    }

    /// How far out along @p dart, as a part of it, its way can first be told from what stands off
    /// by @p reach.
    double firstPart(int dart, double reach) const {
        const Arc& arc = arcs_[at(dart / 2)];
        const Vec3 start = pointOn(dart, 0.0);
        const double size =
            std::max((pointOn(dart, 1.0) - start).length(), (arc.along(0.5) - start).length());
        return std::min(1.0, kFirstStep * reach / std::max(size, reach));
    }

    /// The unit direction in which @p dart leaves its start: the one it has a little way out,
    /// since within a tolerance of its end a curve may run any way (a fit does where the surfaces
    /// it is of touch).
    Vec3 leaving(int dart) const {
        const Arc& arc = arcs_[at(dart / 2)];
        const double part = std::min(0.5, firstPart(dart, reachAt(dart, dart)));
        const double t = arc.t0 + (arc.t1 - arc.t0) * (dart % 2 == 0 ? part : 1.0 - part);
        const Vec3 along = arc.curve->derivatives(t).d1 * (dart % 2 == 0 ? 1.0 : -1.0);
        return unit(along.length() > 0.0 ? along : pointOn(dart, part) - pointOn(dart, 0.0));
    }

    /// Where @p a first stands clear of @p b, both leaving one vertex: how far to the left of @p b
    /// that is (to the right is below zero). Nothing where @p a comes to its end first, or to where
    /// @p b ends; @p widest then has the farthest it stood, and which side.
    std::optional<double> clearOf(int a, int b, double& widest) const {
        const Arc& two = arcs_[at(b / 2)];
        const double reach = reachAt(a, b);
        const double ending = b % 2 == 0 ? two.t1 : two.t0;
        for (double part = firstPart(a, reach);; part = std::min(1.0, 2.0 * part)) {
            const Vec3 p = pointOn(a, part);
            const Nearest near = nearestOn(*two.curve, two.t0, two.t1, p);
            if (near.t == ending) return std::nullopt;
            const Vec3 q = two.curve->evaluate(near.t);
            const Vec2 uv = surface_.invert(q);
            const Vec3 ahead = two.curve->derivatives(near.t).d1 * (b % 2 == 0 ? 1.0 : -1.0);
            const Vec3 left = unit(surface_.normal(uv.x, uv.y).cross(ahead));
            const double off = (p - q).dot(left);
            if (std::abs(off) > std::abs(widest)) widest = off;
            if (near.distance > kStandClear * reach) return off;
            if (part >= 1.0) return std::nullopt;
        }
    }

    /// Whether @p a leaves to the left of @p b, which leaves almost the same way.
    bool leavesLeftOf(int a, int b) const {
        double widest = 0.0;
        if (const auto off = clearOf(a, b, widest)) return *off > 0.0;
        double other = 0.0;
        clearOf(b, a, other);
        // Never clear of one another: what is between them is too thin to exist, and lies the same
        // way round from either end.
        if (std::abs(other) > std::abs(widest)) widest = -other;
        if (widest == 0.0) {
            throw Refusal{"two edges run together from " +
                          placeOf(imprint_.vertices[at(startOf(a))].point)};
        }
        return widest > 0.0;
    }

    /// Puts first the darts of @p leaving, which all leave one vertex, that leave a pole there by
    /// the one side of it; how many. A face may come to one vertex by two poles: a horn's, turned
    /// through part of a turn, does from above and from below. What leaves by the one has no place
    /// among what leaves by the other.
    std::size_t bySideOfPole(std::vector<int>& leaving) const {
        for (const bool alongU : {true, false}) {
            const auto there = [&](int d) { return alongU ? poleAlongU(d) : poleAlongV(d); };
            if (std::none_of(leaving.begin(), leaving.end(), there)) continue;
            const auto rest = std::stable_partition(leaving.begin(), leaving.end(),
                                                    [&](int d) { return turnsForward(d, alongU); });
            return static_cast<std::size_t>(rest - leaving.begin());
        }
        return leaving.size();
    }

    /// The darts that leave each vertex, counter-clockwise about du x dv; each dart's place there.
    /// Those that leave it by two poles are two rounds.
    void orderRound() {
        const std::size_t darts = 2 * arcs_.size();
        rounds_.clear();
        roundOf_.assign(darts, -1);
        placeInRound_.assign(darts, 0);
        std::vector<std::pair<int, int>> byVertex;
        byVertex.reserve(darts);
        for (std::size_t d = 0; d < darts; ++d) {
            byVertex.emplace_back(startOf(static_cast<int>(d)), static_cast<int>(d));
        }
        std::sort(byVertex.begin(), byVertex.end());
        for (std::size_t i = 0; i < byVertex.size();) {
            std::vector<int> leaving;
            const int vertex = byVertex[i].first;
            for (; i < byVertex.size() && byVertex[i].first == vertex; ++i) {
                leaving.push_back(byVertex[i].second);
            }
            const std::size_t first = bySideOfPole(leaving);
            const auto side = leaving.begin() + static_cast<std::ptrdiff_t>(first);
            addRound(vertex, {leaving.begin(), side});
            addRound(vertex, {side, leaving.end()});
        }
    }

    void addRound(int vertex, std::vector<int> round) {
        if (round.empty()) return;
        // Two are in order either way, but for which of the ways between them round a pole is the
        // wider.
        if (round.size() > 2 || (round.size() == 2 && atPole(round.front()))) order(vertex, round);
        for (std::size_t k = 0; k < round.size(); ++k) {
            roundOf_[at(round[k])] = static_cast<int>(rounds_.size());
            placeInRound_[at(round[k])] = k;
        }
        rounds_.push_back(std::move(round));
    }

    /// Where @p dart starts in (u, v).
    Vec2 uvAtStart(int dart) const {
        const Arc& arc = arcs_[at(dart / 2)];
        return arc.course->evaluate(dart % 2 == 0 ? arc.from : arc.to);
    }

    /// Whether @p dart starts at a pole or an apex: where one of the parameters that wrap runs all
    /// the way round at one point.
    bool atPole(int dart) const { return poleAlongU(dart) || poleAlongV(dart); }
    bool poleAlongU(int dart) const {
        const Vec2 uv = uvAtStart(dart);
        return periodU_ > 0.0 && topo::runsAlongPoint(surface_, uv, uv + Vec2(periodU_, 0.0),
                                                      2.0 * reachAt(dart, dart));
    }
    bool poleAlongV(int dart) const {
        const Vec2 uv = uvAtStart(dart);
        return periodV_ > 0.0 && topo::runsAlongPoint(surface_, uv, uv + Vec2(0.0, periodV_),
                                                      2.0 * reachAt(dart, dart));
    }

    /// Whether the face lies below the pole at @p dart's start in v (@p alongU), or beyond it in u:
    /// where what turns round the pole counter-clockwise goes toward +u, or +v.
    bool turnsForward(int dart, bool alongU) const {
        const Arc& arc = arcs_[at(dart / 2)];
        const Vec2 middle = arc.course->evaluate(0.5 * (arc.from + arc.to));
        const Vec2 pole = uvAtStart(dart);
        return alongU ? middle.y < pole.y : middle.x > pole.x;
    }

    /// The angle, counter-clockwise about du x dv, at which @p dart leaves its start: from @p x on
    /// the tangent plane, or by the parameter that runs round it at a pole.
    double angleOf(int dart, const Vec3& place, Vec3& x) const {
        for (const bool alongU : {true, false}) {
            if (!(alongU ? poleAlongU(dart) : poleAlongV(dart))) continue;
            const Vec2 uv = uvAtStart(dart);
            const double turn = math::kTwoPi * (alongU ? uv.x / periodU_ : uv.y / periodV_);
            return std::remainder(turnsForward(dart, alongU) ? turn : -turn, math::kTwoPi);
        }
        const Vec2 uv = surface_.invert(place);
        const Vec3 normal = surface_.normal(uv.x, uv.y);
        Vec3 along = leaving(dart);
        along = along - normal * along.dot(normal);
        if (!(normal.length() > 0.5) || !(along.length() > 1e-6)) {
            throw Refusal{"an edge does not leave along it at " + placeOf(place)};
        }
        if (x.length() == 0.0) x = unit(along);
        return std::atan2(along.dot(normal.cross(x)), along.dot(x));
    }

    /// Puts the darts that leave @p vertex in order, counter-clockwise, with the widest way between
    /// two neighbours before the first of them.
    void order(int vertex, std::vector<int>& round) const {
        const Vec3 place = imprint_.vertices[at(vertex)].point;
        std::vector<std::pair<double, int>> angles;
        angles.reserve(round.size());
        Vec3 x;
        for (const int dart : round) angles.emplace_back(angleOf(dart, place, x), dart);
        std::sort(angles.begin(), angles.end());
        // Begun after the widest gap, so that none that leave close together are at opposite ends.
        const std::size_t n = angles.size();
        const auto gapBefore = [&](std::size_t i) {
            return i > 0 ? angles[i].first - angles[i - 1].first
                         : angles[0].first - angles[n - 1].first + math::kTwoPi;
        };
        std::size_t begin = 0;
        for (std::size_t i = 1; i < n; ++i) {
            if (gapBefore(i) > gapBefore(begin)) begin = i;
        }
        std::rotate(angles.begin(), angles.begin() + static_cast<std::ptrdiff_t>(begin),
                    angles.end());
        const auto apart = [&](std::size_t i, std::size_t j) {
            return std::abs(std::remainder(angles[i].first - angles[j].first, math::kTwoPi));
        };
        for (std::size_t i = 1; i < n; ++i) {
            for (std::size_t j = i; j > 0 && apart(j, j - 1) < kNearlyTogether &&
                                    leavesLeftOf(angles[j - 1].second, angles[j].second);
                 --j) {
                std::swap(angles[j], angles[j - 1]);
            }
        }
        for (std::size_t i = 0; i < n; ++i) round[i] = angles[i].second;
    }

    // --- Following the edges --------------------------------------------------------------

    /// The dart that goes on from the end of @p dart with the same region on its left: the next
    /// clockwise from the way back.
    int after(int dart) const {
        const int back = twinOf(dart);
        const std::vector<int>& round = rounds_[at(roundOf_[at(back)])];
        const std::size_t k = placeInRound_[at(back)];
        return round[(k + round.size() - 1) % round.size()];
    }

    bool bounds(int dart) const { return arcs_[at(dart / 2)].bounds[at(dart % 2)]; }

    /// The arcs' darts as closed walks.
    void follow() {
        orderRound();
        walks_.clear();
        const std::size_t darts = 2 * arcs_.size();
        walkOf_.assign(darts, -1);
        // Which arcs hang together.
        std::vector<int> into(rounds_.size());
        std::iota(into.begin(), into.end(), 0);
        const auto find = [&](int i) {
            while (into[at(i)] != i) i = into[at(i)] = into[at(into[at(i)])];
            return i;
        };
        for (std::size_t a = 0; a < arcs_.size(); ++a) {
            const int one = find(roundOf_[2 * a]);
            const int two = find(roundOf_[2 * a + 1]);
            into[at(std::max(one, two))] = std::min(one, two);
        }
        // Vertices less edges plus walks, of each part: 2 where the walks turn as edges on a
        // surface can, 0 for a part that goes both ways round a surface closed both ways.
        std::vector<int> balance(rounds_.size(), 0);
        for (std::size_t r = 0; r < rounds_.size(); ++r) ++balance[at(find(static_cast<int>(r)))];
        for (std::size_t a = 0; a < arcs_.size(); ++a) --balance[at(find(roundOf_[2 * a]))];
        for (std::size_t first = 0; first < darts; ++first) {
            if (walkOf_[first] >= 0) continue;
            Walk walk;
            walk.component = find(roundOf_[first]);
            for (int d = static_cast<int>(first); walkOf_[at(d)] < 0; d = after(d)) {
                walkOf_[at(d)] = static_cast<int>(walks_.size());
                walk.darts.push_back(d);
                if (bounds(d) != bounds(static_cast<int>(first))) {
                    throw Refusal{"the edges on it do not close round it, near " +
                                  placeOf(imprint_.vertices[at(startOf(d))].point)};
                }
            }
            ++balance[at(walk.component)];
            walks_.push_back(std::move(walk));
        }
        const bool ring = periodU_ > 0.0 && periodV_ > 0.0;
        for (std::size_t r = 0; r < rounds_.size(); ++r) {
            if (find(static_cast<int>(r)) != static_cast<int>(r) || balance[r] == 2 ||
                (ring && balance[r] == 0)) {
                continue;
            }
            throw Refusal{"the order of the edges on it cannot be told, near " +
                          placeOf(imprint_.vertices[at(startOf(rounds_[r].front()))].point)};
        }
    }

    /// Follows the edges, leaving out what has one walk on both its sides until nothing has.
    void dropWhatDividesNothing() {
        for (;;) {
            const bool divided = std::any_of(arcs_.begin(), arcs_.end(),
                                             [](const Arc& arc) { return !arc.border(); });
            if (!divided) return;
            follow();
            if (!drop([&](std::size_t a) { return walkOf_[2 * a] == walkOf_[2 * a + 1]; })) break;
        }
        unwrap();
        // Round a surface closed both ways one curve divides nothing though its walks are two.
        if (!(periodU_ > 0.0 && periodV_ > 0.0)) return;
        const std::vector<int> region = regionOfWalks();
        if (drop([&](std::size_t a) {
                return !arcs_[a].border() &&
                       region[at(walkOf_[2 * a])] == region[at(walkOf_[2 * a + 1])];
            })) {
            dropWhatDividesNothing();
        }
    }

    /// Leaves out the arcs that divide nothing, by @p nothing; whether there were any.
    template <typename Test>
    bool drop(const Test& nothing) {
        std::vector<Arc> kept;
        for (std::size_t a = 0; a < arcs_.size(); ++a) {
            if (!nothing(a)) {
                kept.push_back(arcs_[a]);
            } else if (arcs_[a].section && arcs_[a].closes) {
                throw Refusal{"a curve where the other solid crosses it does not close, near " +
                              placeOf(arcs_[a].along(0.5))};
            } else if (arcs_[a].border()) {
                throw Refusal{"the edges on it do not close round it, near " +
                              placeOf(arcs_[a].along(0.5))};
            }
        }
        const bool any = kept.size() < arcs_.size();
        arcs_ = std::move(kept);
        return any;
    }

    // --- Loops in (u, v) ------------------------------------------------------------------

    /// Each walk within the face laid out in (u, v), continuous.
    void unwrap() {
        for (Walk& walk : walks_) {
            if (!bounds(walk.darts.front())) continue;
            const auto courseOf = [&](int d) {
                const Arc& arc = arcs_[at(d / 2)];
                return d % 2 == 0 ? std::make_pair(arc.from, arc.to)
                                  : std::make_pair(arc.to, arc.from);
            };
            Vec2 end;
            for (std::size_t k = 0; k < walk.darts.size(); ++k) {
                const int d = walk.darts[k];
                const Arc& arc = arcs_[at(d / 2)];
                const auto [from, to] = courseOf(d);
                const Vec2 start = arc.course->evaluate(from);
                Vec2 shift;
                if (k == 0) {
                    walk.start = start;
                } else {
                    shift = shiftAt(d, end, start);
                    if (!same(end, start + shift)) {
                        walk.pieces.push_back(straight(end, start + shift));
                    }
                }
                walk.shifts.push_back(shift);
                addPieces(arc, from, to, shift, walk.pieces);
                walk.area += areaUnder(*arc.course, from, to, shift, walk.start);
                end = arc.course->evaluate(to) + shift;
            }
            const Vec2 shift = shiftAt(walk.darts.front(), end, walk.start);
            walk.turnsU = periodsIn(shift.x, periodU_);
            walk.turnsV = periodsIn(shift.y, periodV_);
            walk.winding = {walk.turnsU * periodU_, walk.turnsV * periodV_};
            const Vec2 close = walk.start + walk.winding;
            if (!same(end, close)) walk.pieces.push_back(straight(end, close));
            for (const UvPiece& piece : walk.pieces) {
                if (piece.curve == nullptr) {
                    walk.area += 0.5 * (piece.a - walk.start).cross(piece.b - walk.start);
                }
            }
        }
    }

    static bool same(const Vec2& a, const Vec2& b) { return a.x == b.x && a.y == b.y; }

    static void addPieces(const Arc& arc, double from, double to, const Vec2& shift,
                          std::vector<UvPiece>& pieces) {
        const bool line = dynamic_cast<const geo::Line2D*>(arc.course.get()) != nullptr;
        const int parts = line ? 1 : kParts;
        const auto param = [&](int i) { return i == parts ? to : from + (to - from) * i / parts; };
        for (int i = 0; i < parts; ++i) {
            UvPiece piece;
            piece.curve = arc.course.get();
            piece.t0 = param(i);
            piece.t1 = param(i + 1);
            piece.shift = shift;
            piece.a = arc.course->evaluate(piece.t0) + shift;
            piece.b = arc.course->evaluate(piece.t1) + shift;
            piece.bound(UvPiece::kRoughly);
            pieces.push_back(piece);
        }
    }

    /// The whole periods by which the course of @p next, which starts at @p start, goes on from
    /// @p end, where the walk came to by the dart before it.
    Vec2 shiftAt(int next, const Vec2& end, const Vec2& start) const {
        Vec2 shift;
        if (periodU_ > 0.0) {
            shift.x = poleAlongU(next) ? roundPole(next, true, start.x - end.x, periodU_)
                                       : std::round((end.x - start.x) / periodU_) * periodU_;
        }
        if (periodV_ > 0.0) {
            shift.y = poleAlongV(next) ? roundPole(next, false, start.y - end.y, periodV_)
                                       : std::round((end.y - start.y) / periodV_) * periodV_;
        }
        return shift;
    }

    /// The same at a pole, which a walk runs along clockwise from the way back to @p next with its
    /// region beside it: @p gap from the one to the other, as they are written, becomes a turn at
    /// most. Where they leave together that is nothing, or a whole turn where everything that
    /// leaves the pole does so between them.
    double roundPole(int next, bool alongU, double gap, double period) const {
        const double way = turnsForward(next, alongU) ? -1.0 : 1.0;
        const double turns = way * gap / period;
        double whole = std::ceil(turns) - 1.0;
        if (std::abs(turns - std::round(turns)) < kNoTurn) {
            // The widest way between two at a vertex is before the first of them.
            const std::vector<int>& round = rounds_[at(roundOf_[at(next)])];
            whole = std::round(turns) - (round.back() == next ? 1.0 : 0.0);
        }
        return -way * whole * period;
    }

    // --- Regions --------------------------------------------------------------------------

    /// A region as the walks it is made of.
    struct Bound {
        std::vector<int> outer;   ///< one that does not wind, or one or two that do
        std::vector<Vec2> moves;  ///< by which each is moved
        std::vector<int> holes;
        double area = 0.0;         ///< in (u, v), without its holes taken off
        std::optional<Vec2> pole;  ///< the end of a joint to the pole it closes at
    };

    /// The walks grouped into regions.
    std::vector<Bound> group() const {
        std::vector<Bound> bounds;
        std::vector<int> holes;
        std::vector<int> ends;
        for (std::size_t w = 0; w < walks_.size(); ++w) {
            const Walk& walk = walks_[w];
            if (!this->bounds(walk.darts.front())) continue;
            if (walk.winds()) {
                ends.push_back(static_cast<int>(w));
            } else if (walk.area > 0.0) {
                bounds.push_back({{static_cast<int>(w)}, {Vec2()}, {}, walk.area, {}});
            } else {
                holes.push_back(static_cast<int>(w));
            }
        }
        pairUp(ends, bounds);
        std::vector<FaceRegion> outlines(bounds.size());
        for (std::size_t b = 0; b < bounds.size(); ++b) outlineOf(bounds[b], outlines[b]);
        std::optional<std::size_t> rest;
        for (const int h : holes) {
            stopIfCancelled();
            const std::optional<std::size_t> around = regionAround(h, bounds, outlines);
            if (around) {
                bounds[*around].holes.push_back(h);
                continue;
            }
            if (!rest) {
                if (!ends.empty() || !goesAllRound()) {
                    throw Refusal{
                        "a loop on it is in no part of it, near " +
                        placeOf(imprint_.vertices[at(startOf(walks_[at(h)].darts.front()))].point)};
                }
                rest = bounds.size();
                bounds.push_back({});
            }
            bounds[*rest].holes.push_back(h);
        }
        return bounds;
    }

    /// Whether the face goes on round its surface past everything on it, as a ball or a ring does
    /// with nothing on it or with holes alone: of its own edges, its seams left out, none makes a
    /// loop that runs round it or has it inside.
    bool goesAllRound() const {
        Splitter alone(*this);
        alone.arcs_.clear();
        std::copy_if(arcs_.begin(), arcs_.end(), std::back_inserter(alone.arcs_),
                     [](const Arc& arc) { return arc.border(); });
        if (alone.arcs_.empty()) return true;
        const std::vector<const topo::HalfEdge*>& outer = domain_.rings.front();
        if (std::none_of(outer.begin(), outer.end(),
                         [](const topo::HalfEdge* h) { return isSeam(*h); })) {
            return false;
        }
        alone.follow();
        alone.unwrap();
        return std::none_of(alone.walks_.begin(), alone.walks_.end(), [&](const Walk& walk) {
            return alone.bounds(walk.darts.front()) && (walk.winds() || walk.area > 0.0);
        });
    }

    /// The loops @p ends, which wind, as bands.
    void pairUp(const std::vector<int>& ends, std::vector<Bound>& bounds) const {
        if (ends.empty()) return;
        const Walk& first = walks_[at(ends.front())];
        const int u = first.turnsU;
        const int v = first.turnsV;
        std::vector<int> ahead;  // those that wind as the first does
        std::vector<int> back;
        for (const int w : ends) {
            const Walk& walk = walks_[at(w)];
            if (walk.turnsU == u && walk.turnsV == v) {
                ahead.push_back(w);
            } else if (walk.turnsU == -u && walk.turnsV == -v) {
                back.push_back(w);
            } else {
                throw Refusal{"loops on it wind different ways round it"};
            }
        }
        std::vector<bool> taken(back.size(), false);
        for (const int w : ahead) {
            const Walk& walk = walks_[at(w)];
            std::size_t nearest = back.size();
            Vec2 move;
            double least = 0.0;
            for (std::size_t k = 0; k < back.size(); ++k) {
                const Walk& other = walks_[at(back[k])];
                // The other side of what the loop itself runs along, unless there is nothing else
                // to come to round a surface closed both ways.
                const bool ring = periodU_ > 0.0 && periodV_ > 0.0;
                if (other.component == walk.component && !(ring && back.size() == 1)) continue;
                Vec2 by;
                const double area = bandArea(walk, other, by);
                if (!(area > 0.0) || (nearest < back.size() && area >= least)) continue;
                nearest = k;
                least = area;
                move = by;
            }
            if (nearest == back.size()) {
                bounds.push_back(closedAtPoint(w));
                continue;
            }
            if (taken[nearest]) throw Refusal{"loops round it do not pair up"};
            taken[nearest] = true;
            bounds.push_back({{w, back[nearest]}, {Vec2(), move}, {}, least, {}});
        }
        for (std::size_t k = 0; k < back.size(); ++k) {
            if (!taken[k]) bounds.push_back(closedAtPoint(back[k]));
        }
    }

    /// The area between @p walk and @p other to its left, which winds the other way; @p by has the
    /// whole periods by which that is moved to be the nearest such.
    double bandArea(const Walk& walk, const Walk& other, Vec2& by) const {
        const double area = walk.area + other.area + walk.winding.cross(other.start - walk.start);
        if (!(periodU_ > 0.0 && periodV_ > 0.0)) return area;
        // Moved by m and n periods it changes by a whole number of the surface's own area: find
        // the pair that brings it between nothing and all of it.
        const double all = periodU_ * periodV_;
        // A loop's own other side is all the way round, not beside it.
        const double beside = walk.component == other.component ? 1e-9 : 0.0;
        const int wanted = -static_cast<int>(std::ceil(area / all - beside) - 1.0);
        if (wanted != 0) {
            const int reach = std::abs(wanted) * (std::abs(walk.turnsU) + std::abs(walk.turnsV));
            for (int m = -reach; m <= reach; ++m) {
                for (int n = -reach; n <= reach; ++n) {
                    if (walk.turnsU * n - walk.turnsV * m != wanted) continue;
                    const Vec2 to(m * periodU_, n * periodV_);
                    if (same(by, Vec2()) || to.lengthSquared() < by.lengthSquared()) by = to;
                }
            }
        }
        return area + walk.winding.cross(by);
    }

    /// The band between loop @p w and the pole or apex on its left.
    Bound closedAtPoint(int w) const {
        const Walk& walk = walks_[at(w)];
        std::optional<double> point;
        const bool alongU = walk.turnsV == 0 && std::abs(walk.turnsU) == 1;
        const bool alongV = walk.turnsU == 0 && std::abs(walk.turnsV) == 1;
        const auto pointBeyond = [&](bool along, bool up) {
            return topo::pointBeyond(surface_, along, up, walk.start, tolerance_.linear);
        };
        // Left of +u is +v; left of +v is -u.
        if (alongU) point = pointBeyond(true, walk.turnsU > 0);
        if (alongV) point = pointBeyond(false, walk.turnsV < 0);
        if (!point) {
            throw Refusal{"a loop round it closes on nothing, near " +
                          placeOf(imprint_.vertices[at(startOf(walk.darts.front()))].point)};
        }
        const Vec2 end = walk.start + walk.winding;
        const Vec2 pole = alongU ? Vec2(end.x, *point) : Vec2(*point, end.y);
        return {{w}, {Vec2()}, {}, walk.area + walk.winding.cross(pole - walk.start), pole};
    }

    /// The smallest of @p bounds, which @p outlines are the edges of, that holds loop @p h, a hole;
    /// none where it is in none.
    std::optional<std::size_t> regionAround(int h, const std::vector<Bound>& bounds,
                                            const std::vector<FaceRegion>& outlines) const {
        const Walk& hole = walks_[at(h)];
        const bool wraps = periodU_ > 0.0 || periodV_ > 0.0;
        std::optional<std::size_t> smallest;
        for (std::size_t b = 0; b < outlines.size(); ++b) {
            const Bound& bound = bounds[b];
            if ((smallest && bound.area >= bounds[*smallest].area) ||
                std::any_of(bound.outer.begin(), bound.outer.end(),
                            [&](int w) { return walks_[at(w)].component == hole.component; })) {
                continue;
            }
            const auto around = [&](const Vec2& uv) {
                return (wraps || outlines[b].box.holds(uv)) && holds(outlines[b], surface_, uv);
            };
            // Where the hole touches the region's edge, a point of it is on neither side: of three,
            // no two are there.
            const bool first = around(hole.start);
            const bool second = around(pointAlong(hole, 0.37));
            if (first == second ? first : around(pointAlong(hole, 0.73))) smallest = b;
        }
        return smallest;
    }

    /// A point of @p walk, @p part of the way along it by its pieces.
    static Vec2 pointAlong(const Walk& walk, double part) {
        const double place = part * static_cast<double>(walk.pieces.size());
        const auto k = std::min(static_cast<std::size_t>(place), walk.pieces.size() - 1);
        const UvPiece& piece = walk.pieces[k];
        const double along = place - static_cast<double>(k);
        if (piece.curve == nullptr) return piece.a + (piece.b - piece.a) * along;
        return piece.curve->evaluate(piece.t0 + (piece.t1 - piece.t0) * along) + piece.shift;
    }

    /// Which region is on the left of each walk.
    std::vector<int> regionOfWalks() const {
        std::vector<int> of(walks_.size(), -1);
        const std::vector<Bound> bounds = group();
        for (std::size_t b = 0; b < bounds.size(); ++b) {
            for (const int w : bounds[b].outer) of[at(w)] = static_cast<int>(b);
            for (const int w : bounds[b].holes) of[at(w)] = static_cast<int>(b);
        }
        return of;
    }

    /// The edges of @p bound in (u, v) into @p region.
    void outlineOf(const Bound& bound, FaceRegion& region) const {
        region.everywhere = bound.outer.empty();
        for (std::size_t i = 0; i < bound.outer.size(); ++i) {
            for (const UvPiece& piece : walks_[at(bound.outer[i])].pieces) {
                region.outline.push_back(moved(piece, bound.moves[i]));
            }
        }
        for (const int h : bound.holes) {
            const auto& pieces = walks_[at(h)].pieces;
            region.outline.insert(region.outline.end(), pieces.begin(), pieces.end());
        }
        if (!bound.outer.empty() && walks_[at(bound.outer.front())].winds()) {
            region.joints.push_back(jointOf(bound, region.outline));
        }
        region.box = boxAround(region);
    }

    /// The ways from the first loop of @p bound to its second and back, or to the pole it closes
    /// at, whose length along the pole is added to @p outline. Their ends are those of the
    /// outline's own pieces to the last bit, so that together they close.
    FaceRegion::Joint jointOf(const Bound& bound, std::vector<UvPiece>& outline) const {
        const Walk& walk = walks_[at(bound.outer.front())];
        const Vec2& move = bound.moves.front();
        FaceRegion::Joint joint;
        joint.from = walk.pieces.back().b + move;
        joint.backTo = walk.pieces.front().a + move;
        if (bound.pole) {
            joint.to = *bound.pole;
            joint.backFrom = joint.to - walk.winding;
            outline.push_back(straight(joint.to, joint.backFrom));
        } else {
            const Walk& other = walks_[at(bound.outer[1])];
            joint.to = other.pieces.front().a + bound.moves[1];
            joint.backFrom = other.pieces.back().b + bound.moves[1];
        }
        return joint;
    }

    static ParameterBox boxAround(const FaceRegion& region) {
        ParameterBox box;
        for (const UvPiece& piece : region.outline) box.add(piece.box);
        for (const FaceRegion::Joint& joint : region.joints) {
            for (const Vec2& p : {joint.from, joint.to, joint.backFrom, joint.backTo}) box.add(p);
        }
        return box;
    }

    RegionLoop loopOf(int w, const Vec2& move) const {
        const Walk& walk = walks_[at(w)];
        RegionLoop loop;
        loop.windingU = walk.turnsU;
        loop.windingV = walk.turnsV;
        for (std::size_t k = 0; k < walk.darts.size(); ++k) {
            const int d = walk.darts[k];
            const Arc& arc = arcs_[at(d / 2)];
            const bool forward = d % 2 == 0;
            loop.sides.push_back(sideOf(arc, forward, walk.shifts[k] + move));
        }
        return loop;
    }

    std::vector<FaceRegion> regions() const {
        const std::vector<Bound> bounds = group();
        std::vector<FaceRegion> regions;
        for (const Bound& bound : bounds) {
            FaceRegion region;
            region.source = domain_.face;
            for (std::size_t i = 0; i < bound.outer.size(); ++i) {
                region.loops.push_back(loopOf(bound.outer[i], bound.moves[i]));
            }
            for (const int h : bound.holes) region.loops.push_back(loopOf(h, Vec2()));
            outlineOf(bound, region);
            regions.push_back(std::move(region));
        }
        return regions;
    }

    /// The face with nothing on it that divides it.
    FaceRegion asItWas() const {
        const bool reversed = domain_.face->reversed;
        FaceRegion region;
        region.source = domain_.face;
        region.undivided = true;
        for (std::size_t l = 0; l < domain_.rings.size(); ++l) {
            RegionLoop loop;
            const std::size_t chords = domain_.loops[l].size() / domain_.rings[l].size();  // each
            for (std::size_t k = 0; k < domain_.rings[l].size(); ++k) {
                const Vec2 shift = domain_.loops[l][k * chords].shift;
                for (auto& [arc, forward] : piecesAlong(*domain_.rings[l][k])) {
                    loop.sides.push_back(sideOf(arc, forward != reversed, shift));
                }
            }
            // A reversed face's loops have it on their right as seen against du x dv.
            if (reversed) std::reverse(loop.sides.begin(), loop.sides.end());
            region.loops.push_back(std::move(loop));
        }
        region.outline = domain_.pieces;
        if (reversed) {
            for (UvPiece& piece : region.outline) {
                std::swap(piece.t0, piece.t1);
                std::swap(piece.a, piece.b);
            }
        }
        region.box = boxAround(region);
        return region;
    }

    static LoopSide sideOf(const Arc& arc, bool forward, const Vec2& shift) {
        return {arc.section,
                arc.place,
                forward,
                arc.course,
                forward ? arc.from : arc.to,
                forward ? arc.to : arc.from,
                shift};
    }

    // --- A point inside -------------------------------------------------------------------

    /// One side of a region as it is looked at in the search for a point inside.
    struct Drawn {
        const LoopSide* side = nullptr;
        const geo::Curve3* curve = nullptr;
        double t0 = 0.0, t1 = 0.0;
        double least = 0.0;                    ///< how far from it a point well inside is
        std::array<Vec2, kChords + 1> uv;      ///< along it as the loop runs it
        std::array<Vec3, kChords + 1> points;  ///< the same in space
        double longest = 0.0;                  ///< of its chords in space
        double bow = 0.0;                      ///< how far it stands from them at the most, about
    };

    std::vector<Drawn> draw(const FaceRegion& region) const {
        std::vector<Drawn> drawn;
        for (const RegionLoop& loop : region.loops) {
            for (const LoopSide& side : loop.sides) {
                Drawn d;
                d.side = &side;
                double own = 0.0;
                if (side.section) {
                    const Section& section = sections_.all[at(side.place)];
                    d.curve = section.curve.get();
                    d.t0 = section.t0;
                    d.t1 = section.t1;
                    own = section.tolerance;
                } else {
                    const EdgePiece& piece = imprint_.pieces[at(side.place)];
                    d.curve = piece.curve.get();
                    d.t0 = piece.t0;
                    d.t1 = piece.t1;
                    own = piece.tolerance;
                }
                d.least = kWellInside * tolerance_.effective(own);
                for (int i = 0; i <= kChords; ++i) {
                    d.uv[at(i)] = side.course->evaluate(paramOf(side, i)) + side.shift;
                    d.points[at(i)] = surface_.evaluate(d.uv[at(i)].x, d.uv[at(i)].y);
                    if (i > 0) {
                        const Vec3& before = d.points[at(i - 1)];
                        d.longest = std::max(d.longest, (d.points[at(i)] - before).length());
                        const Vec2 uv = side.course->evaluate(paramOf(side, i - 0.5)) + side.shift;
                        const Vec3 chord = (before + d.points[at(i)]) * 0.5;
                        d.bow = std::max(d.bow, (surface_.evaluate(uv.x, uv.y) - chord).length());
                    }
                }
                drawn.push_back(d);
            }
        }
        return drawn;
    }

    static double paramOf(const LoopSide& side, double chord) {
        return side.from + (side.to - side.from) * (chord / kChords);
    }

    /// A place that may be well inside, and the farthest from the region's edges it can be, about.
    struct Look {
        Vec2 uv;
        double clear = 0.0;
    };

    /// Half the way from the middle of @p chord of side @p s straight across @p region to its
    /// other edge.
    std::optional<Look> across(const FaceRegion& region, const std::vector<Drawn>& drawn,
                               std::size_t s, int chord) const {
        const LoopSide& side = *drawn[s].side;
        const double param = paramOf(side, chord + 0.5);
        const Vec2 from = side.course->evaluate(param) + side.shift;
        const Vec2 rate = side.course->derivative(param, 1) * (side.to > side.from ? 1.0 : -1.0);
        const auto d = surface_.derivatives(from.x, from.y);
        const Vec3 along = d.du * rate.x + d.dv * rate.y;
        const Vec3 left = unit(d.du.cross(d.dv).cross(along));
        const double e = d.du.dot(d.du);
        const double f = d.du.dot(d.dv);
        const double g = d.dv.dot(d.dv);
        const double det = e * g - f * f;
        if (!(det > 1e-12 * e * g)) return std::nullopt;
        const Vec2 way((g * left.dot(d.du) - f * left.dot(d.dv)) / det,
                       (e * left.dot(d.dv) - f * left.dot(d.du)) / det);
        // To where the face ends, or once round it.
        double reach = std::numeric_limits<double>::infinity();
        const auto within = [&](double x, double rateAlong, double period,
                                const geo::Interval& range) {
            if (rateAlong == 0.0) return;
            const double most =
                period > 0.0 ? period : (rateAlong > 0.0 ? range.max - x : x - range.min);
            reach = std::min(reach, most / std::abs(rateAlong));
        };
        within(from.x, way.x, periodU_, domain_.box.u);
        within(from.y, way.y, periodV_, domain_.box.v);
        if (!(reach > 0.0) || !std::isfinite(reach)) return std::nullopt;
        const Vec2 whole = way * reach;
        const double whole2 = whole.lengthSquared();
        double least = 1.0;
        const auto nearer = [&](const Vec2& p, const Vec2& start) {
            const double part = (p - start).dot(whole) / whole2;
            if (part > 1e-12 && part < least) least = part;
        };
        // Where the way meets the stretch from @p a to @p b, which bows from that chord by less
        // than its length; @p courseAt has its course from 0 to 1. Its own course is looked for,
        // not the chord: between two arcs side by side the chords cross.
        const auto meets = [&](const Vec2& a, const Vec2& b, const Vec2& start, auto&& courseAt) {
            double low = 0.0;
            double high = 1.0;
            double offLow = whole.cross(a - start);
            double offHigh = whole.cross(b - start);
            if ((offLow > 0.0) == (offHigh > 0.0)) return;
            const double nearest = std::min((a - start).dot(whole), (b - start).dot(whole));
            if (nearest - (b - a).length() * std::sqrt(whole2) > least * whole2) return;
            Vec2 p = a;
            for (int i = 0; i < kCrossingSteps && high - low > 1e-14; ++i) {
                // By the chord of what is left, and by halves where that does not close in.
                const double part = i % 3 == 2 ? 0.5 * (low + high)
                                               : low + (high - low) * (offLow / (offLow - offHigh));
                p = courseAt(part);
                const double off = whole.cross(p - start);
                if (off == 0.0) break;
                if ((off > 0.0) == (offLow > 0.0)) {
                    low = part;
                    offLow = off;
                } else {
                    high = part;
                    offHigh = off;
                }
            }
            nearer(p, start);
        };
        const auto copies = [](double lo, double hi, double boxLo, double boxHi, double period) {
            if (!(period > 0.0)) return std::make_pair(0, 0);
            return std::make_pair(static_cast<int>(std::floor((boxLo - hi) / period)),
                                  static_cast<int>(std::ceil((boxHi - lo) / period)));
        };
        const Vec2 to = from + whole;
        const auto [m0, m1] = copies(std::min(from.x, to.x), std::max(from.x, to.x),
                                     region.box.min.x, region.box.max.x, periodU_);
        const auto [n0, n1] = copies(std::min(from.y, to.y), std::max(from.y, to.y),
                                     region.box.min.y, region.box.max.y, periodV_);
        for (int m = m0; m <= m1; ++m) {
            for (int n = n0; n <= n1; ++n) {
                const Vec2 start = from + Vec2(m * periodU_, n * periodV_);
                for (std::size_t o = 0; o < drawn.size(); ++o) {
                    const LoopSide& other = *drawn[o].side;
                    // Nearly all chords lie on one side of the way.
                    bool isLeft = whole.cross(drawn[o].uv[0] - start) > 0.0;
                    for (int i = 0; i < kChords; ++i) {
                        const bool wasLeft = isLeft;
                        isLeft = whole.cross(drawn[o].uv[at(i + 1)] - start) > 0.0;
                        if (isLeft == wasLeft || (o == s && i == chord && m == 0 && n == 0)) {
                            continue;
                        }
                        meets(drawn[o].uv[at(i)], drawn[o].uv[at(i + 1)], start, [&](double part) {
                            return other.course->evaluate(paramOf(other, i + part)) + other.shift;
                        });
                    }
                }
                for (const UvPiece& piece : region.outline) {
                    if (piece.curve != nullptr) continue;
                    meets(piece.a, piece.b, start,
                          [&](double part) { return piece.a + (piece.b - piece.a) * part; });
                }
            }
        }
        Look look;
        look.uv = from + whole * (0.5 * least);
        const Vec3 p = surface_.evaluate(look.uv.x, look.uv.y);
        const Vec2 beyond = from + whole * least;
        look.clear =
            std::min((p - d.point).length(), (p - surface_.evaluate(beyond.x, beyond.y)).length());
        for (const Drawn& other : drawn) {
            look.clear = std::min(look.clear, roughly(other, p) + other.bow);
        }
        return look;
    }

    /// How far @p p is from @p side's chords.
    static double roughly(const Drawn& side, const Vec3& p) {
        double least = std::numeric_limits<double>::infinity();
        for (int i = 0; i < kChords; ++i) {
            const Vec3& a = side.points[at(i)];
            const Vec3 along = side.points[at(i + 1)] - a;
            const double length2 = along.lengthSquared();
            const double part =
                length2 > 0.0 ? std::clamp((p - a).dot(along) / length2, 0.0, 1.0) : 0.0;
            least = std::min(least, (a + along * part - p).lengthSquared());
        }
        return std::sqrt(least);
    }

    /// Takes for @p region's point inside the place among @p looks that is farthest from its edges,
    /// of those well inside it.
    bool take(FaceRegion& region, const std::vector<Drawn>& drawn, std::vector<Look> looks) const {
        constexpr int kMostTried = 8;
        for (int tried = 0; tried < kMostTried && !looks.empty(); ++tried) {
            std::size_t best = 0;
            for (std::size_t i = 1; i < looks.size(); ++i) {
                if (looks[i].clear > kBetter * looks[best].clear) best = i;
            }
            const Vec2 uv = looks[best].uv;
            looks.erase(looks.begin() + static_cast<std::ptrdiff_t>(best));
            if (!holds(region, surface_, uv)) continue;
            const Vec3 p = surface_.evaluate(uv.x, uv.y);
            double clear = std::numeric_limits<double>::infinity();
            bool well = true;
            for (const Drawn& side : drawn) {
                // Its chords stand no farther from it than half the longest of them.
                if (roughly(side, p) - 0.5 * side.longest > std::max(clear, side.least)) continue;
                const double off = nearestOn(*side.curve, side.t0, side.t1, p).distance;
                clear = std::min(clear, off);
                well = well && off > side.least;
            }
            if (!well) continue;
            region.uv = {intoWindow(uv.x, domain_.box.u.min, periodU_),
                         intoWindow(uv.y, domain_.box.v.min, periodV_)};
            region.inside = p;
            region.clear = clear;
            return true;
        }
        return false;
    }

    /// Finds a point well inside @p region; false where it is too thin to have one. A region that
    /// was @p cut out is of any shape, and more of its places are looked at before one is taken.
    bool findInside(FaceRegion& region, bool cut) const {
        stopIfCancelled();
        const std::vector<Drawn> drawn = draw(region);
        if (drawn.empty()) {
            region.uv = {0.5 * (domain_.box.u.min + domain_.box.u.max),
                         0.5 * (domain_.box.v.min + domain_.box.v.max)};
            region.inside = surface_.evaluate(region.uv.x, region.uv.y);
            region.clear = domain_.bounds.diagonal();
            return true;
        }
        std::vector<Look> looks;
        const auto lookFrom = [&](std::size_t s, int chord) {
            if (const auto look = across(region, drawn, s, chord)) looks.push_back(*look);
        };
        const std::size_t n = drawn.size();
        const std::size_t first = std::min<std::size_t>(n, at(kFirstLooks));
        for (std::size_t k = 0; k < first; ++k) {
            const std::size_t s = k * n / first;
            for (const int chord : {8, 3, 12}) {
                if (chord == 8 || (cut && 2 * n <= at(kFirstLooks))) lookFrom(s, chord);
            }
        }
        if (take(region, drawn, looks)) return true;
        // From everywhere along its edges, before it is called too thin.
        constexpr std::size_t kMostLooks = 4096;
        looks.clear();
        const std::size_t step = std::max<std::size_t>(1, n * kChords / kMostLooks);
        for (std::size_t k = 0; k < n * kChords; k += step) {
            lookFrom(k / kChords, static_cast<int>(k % kChords));
        }
        if (take(region, drawn, looks)) return true;
        const double wide = 4.0 * kWellInside * tolerance_.linear;
        if (std::any_of(looks.begin(), looks.end(),
                        [&](const Look& look) { return look.clear > wide; })) {
            throw Refusal{"no place inside a part of it could be found, near " +
                          placeOf(drawn.front().points[0])};
        }
        return false;
    }

    const Operand& solid_;
    int which_;
    const FaceDomain& domain_;
    const geo::Surface& surface_;
    const Imprint& imprint_;
    const Sections& sections_;
    math::ModelTolerance tolerance_;
    double periodU_, periodV_;
    FaceSplit& out_;
    std::vector<Arc> arcs_;
    std::vector<std::vector<int>> rounds_;   ///< the darts that leave each vertex, in order
    std::vector<int> roundOf_;               ///< of each dart, that of its start
    std::vector<std::size_t> placeInRound_;  ///< of each dart
    std::vector<Walk> walks_;
    std::vector<int> walkOf_;  ///< of each dart
};

}  // namespace

Split split(const Operand& solid, int which, const Imprint& imprint, const Sections& sections,
            const math::ModelTolerance& tolerance) {
    Split out;
    std::vector<std::vector<OnFace>> onFace(solid.faces.size());
    for (std::size_t s = 0; s < sections.all.size(); ++s) {
        const Section& section = sections.all[s];
        const int number = static_cast<int>(s);
        onFace[which == kFirst ? section.faceA : section.faceB].push_back(
            {number, which == kFirst ? &section.onA : &section.onB});
        for (const Section::AlsoOn& on : section.also) {
            if (on.solid == which) onFace[on.face].push_back({number, &on.course});
        }
    }
    std::vector<std::vector<std::pair<int, std::size_t>>> lying(solid.faces.size());
    for (std::size_t p = 0; p < imprint.pieces.size(); ++p) {
        const auto& on = imprint.pieces[p].lyingOn;
        for (std::size_t l = 0; l < on.size(); ++l) {
            if (on[l].solid == which) lying[on[l].face].emplace_back(static_cast<int>(p), l);
        }
    }
    out.faces.resize(solid.faces.size());
    for (std::size_t f = 0; f < solid.faces.size(); ++f) {
        const auto refuse = [&](const std::string& why) {
            out.problem = "face " + nameOf(*solid.faces[f].face) + " could not be divided: " + why;
        };
        try {
            Splitter(solid, which, f, imprint, sections, onFace[f], lying[f], tolerance,
                     out.faces[f])
                .run();
        } catch (const Refusal& refusal) {
            refuse(refusal.why);
        } catch (const std::exception& e) {
            refuse(e.what());
        }
        if (!out.problem.empty()) break;
    }
    return out;
}

Place placeInOrder(const FaceDomain& face, const Vec2& uv) {
    const geo::Surface& surface = *face.face->exactSurface;
    const auto cells = [](double x, const geo::Interval& range, double period) {
        const double at = (x - range.min) / widthOf(range, period) * kCells;
        return period > 0.0 && at >= kCells - 0.5 ? 0.0 : at;
    };
    return {cells(uv.x, face.box.u, topo::uPeriod(surface)),
            cells(uv.y, face.box.v, topo::vPeriod(surface))};
}

std::vector<std::size_t> inOrder(const std::vector<Place>& places) {
    std::vector<std::size_t> order(places.size());
    std::iota(order.begin(), order.end(), std::size_t{0});
    const std::function<void(std::size_t, std::size_t, std::size_t)> sort =
        [&](std::size_t first, std::size_t last, std::size_t by) {
            if (last - first < 2 || by == std::tuple_size_v<Place>) return;
            const auto at = [&](std::size_t k) { return places[order[k]][by]; };
            std::stable_sort(
                order.begin() + static_cast<std::ptrdiff_t>(first),
                order.begin() + static_cast<std::ptrdiff_t>(last),
                [&](std::size_t a, std::size_t b) { return places[a][by] < places[b][by]; });
            std::size_t start = first;
            for (std::size_t k = first + 1; k <= last; ++k) {
                if (k < last && !(at(k) - at(k - 1) > 1.0)) continue;
                sort(start, k, by + 1);
                start = k;
            }
        };
    sort(0, order.size(), 0);
    return order;
}

bool holds(const FaceRegion& region, const geo::Surface& surface, const Vec2& uv) {
    const double periodU = topo::uPeriod(surface);
    const double periodV = topo::vPeriod(surface);
    // The places of the point in every period the region reaches into.
    const auto copies = [](double x, double lo, double hi, double period) {
        if (!(period > 0.0) || !(lo <= hi)) return std::make_pair(0, 0);
        return std::make_pair(static_cast<int>(std::ceil((lo - x) / period)),
                              static_cast<int>(std::floor((hi - x) / period)));
    };
    // The joints may be drawn any way across: one that bows is as good as a straight one.
    const double across = std::max(periodU, periodV);
    const double bow = 0.1 * across;
    const ParameterBox& box = region.box;
    const auto [m0, m1] = copies(uv.x, box.min.x - bow, box.max.x + bow, periodU);
    const auto [n0, n1] = copies(uv.y, box.min.y - bow, box.max.y + bow, periodV);
    std::vector<Vec2> places;
    for (int m = m0; m <= m1; ++m) {
        for (int n = n0; n <= n1; ++n) {
            const Vec2 p(uv.x + m * periodU, uv.y + n * periodV);
            // What is outside the box the region goes round no times.
            if (p.x >= box.min.x - bow && p.x <= box.max.x + bow && p.y >= box.min.y - bow &&
                p.y <= box.max.y + bow) {
                places.push_back(p);
            }
        }
    }
    if (places.empty()) return region.everywhere;
    const auto beside = [&](const Vec2& a, const Vec2& b) {
        return std::any_of(places.begin(), places.end(), [&](const Vec2& p) {
            const Vec2 along = b - a;
            const double length2 = along.lengthSquared();
            const double part =
                length2 > 0.0 ? std::clamp((p - a).dot(along) / length2, 0.0, 1.0) : 0.0;
            return (a + along * part - p).length() <= 1e-9 * across;
        });
    };
    std::vector<UvPiece> joints;
    for (const FaceRegion::Joint& joint : region.joints) {
        // A point on a joint would be on one of its two ways and, by a rounding, on neither side
        // of the other.
        if (!beside(joint.from, joint.to) && !beside(joint.backFrom, joint.backTo)) {
            joints.push_back(straight(joint.from, joint.to));
            joints.push_back(straight(joint.backFrom, joint.backTo));
            continue;
        }
        const Vec2 along = joint.to - joint.from;
        const Vec2 aside =
            along.lengthSquared() > 0.0 ? along.perpendicular() * (bow / along.length()) : Vec2();
        const Vec2 there = (joint.from + joint.to) * 0.5 + aside;
        const Vec2 back = (joint.backFrom + joint.backTo) * 0.5 + aside;
        joints.push_back(straight(joint.from, there));
        joints.push_back(straight(there, joint.to));
        joints.push_back(straight(joint.backFrom, back));
        joints.push_back(straight(back, joint.backTo));
    }
    int turns = region.everywhere ? 1 : 0;
    bool on = false;
    for (const Vec2& p : places) {
        for (const UvPiece& piece : region.outline) turns += turnsAround(piece, p, on);
        for (const UvPiece& piece : joints) {
            bool ignored = false;
            turns += turnsAround(piece, p, ignored);
        }
    }
    return !on && turns == 1;
}

}  // namespace hz::model::exact
