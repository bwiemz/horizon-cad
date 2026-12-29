#include "Swept.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <limits>
#include <optional>
#include <sstream>
#include <utility>
#include <vector>

#include "../ProfileCurves.h"
#include "../exactblend/Body.h"
#include "../exactblend/Folds.h"
#include "../exactboolean/Places.h"
#include "../exactboolean/Work.h"
#include "Border.h"
#include "Clear.h"
#include "Meets.h"
#include "Winding.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/math/Constants.h"

namespace hz::model::exact {

namespace {

using math::Vec2;
using math::Vec3;
using Ways = std::vector<Body::Way>;

geo::Frame frameAbout(const Vec3& origin, const Vec3& x, const Vec3& y, const Vec3& z) {
    geo::Frame frame;
    frame.origin = origin;
    frame.x = x;
    frame.y = y;
    frame.z = z;
    return frame;
}

/// Where the profile is at a joint: each place of it (to the left, up) at `at + left x + up y`,
/// which is in the plane that the sweep is cut by there.
struct Section {
    Vec3 at, left, up;

    Vec3 way(const Vec2& p) const { return left * p.x + up * p.y; }
    Vec3 place(const Vec2& p) const { return at + way(p); }
};

/// What a strand runs round on some plane: `middle + x cos a + y sin a`, from a = 0 on to @c span,
/// which is where the strand starts where it runs @c forward, and where it ends otherwise.
struct Oval {
    Vec3 middle, x, y;
    double span = 0.0;
    bool forward = true;

    bool isCircle(double near) const {
        return std::abs(x.length() - y.length()) <= near &&
               std::abs(x.dot(y)) <= near * std::max(x.length(), y.length());
    }

    /// As the strand runs along it.
    Stretch stretch(double near) const {
        const auto from = [&](double start, std::shared_ptr<const geo::Curve3> curve) {
            Stretch all{std::move(curve), start, start + span};
            return forward ? all : all.back();
        };
        if (isCircle(near)) {
            const Vec3 one = x / x.length();
            Vec3 other = y - one * one.dot(y);
            other = other / other.length();
            return from(0.0, std::make_shared<geo::CircleCurve>(
                                 frameAbout(middle, one, other, one.cross(other)),
                                 0.5 * (x.length() + y.length())));
        }
        // The two ways across it that are square to each other, the longer first.
        double turn = 0.5 * std::atan2(2.0 * x.dot(y), x.dot(x) - y.dot(y));
        const auto at = [&](double a) { return x * std::cos(a) + y * std::sin(a); };
        if (turn > 0.0) turn -= math::kPi;
        const Vec3 major = at(turn), minor = at(turn + 0.5 * math::kPi);
        const Vec3 one = major / major.length();
        Vec3 other = minor - one * one.dot(minor);
        other = other / other.length();
        return from(-turn, std::make_shared<geo::EllipseCurve>(
                               frameAbout(middle, one, other, one.cross(other)), major.length(),
                               minor.length()));
    }

    /// The same as a B-spline from a = 0 to @c span.
    std::shared_ptr<geo::NurbsCurve> spline(double near) const {
        const Stretch run = stretch(near);
        return run.curve->toNurbs(std::min(run.from, run.to), std::max(run.from, run.to));
    }
};

Oval ovalOf(const Strand& strand, const Section& on) {
    Oval oval;
    oval.forward = strand.last > strand.first;
    const double start = std::min(strand.first, strand.last);
    oval.span = std::abs(strand.last - strand.first);
    const Vec3 x = on.way(strand.x), y = on.way(strand.y);
    oval.middle = on.place(strand.middle);
    oval.x = x * std::cos(start) + y * std::sin(start);
    oval.y = y * std::cos(start) - x * std::sin(start);
    return oval;
}

/// @p strand from @p from to @p to of it.
Strand partOf(const Strand& strand, double from, double to) {
    Strand part = strand;
    if (from != 0.0) part.from = strand.at(from);
    if (to != 1.0) part.to = strand.at(to);
    const double turn = strand.last - strand.first;
    part.first = strand.first + turn * from;
    part.last = strand.first + turn * to;
    return part;
}

/// The parts of @p strand, from 0 to 1, at which @p way . p is 0, in order; or where it comes
/// nearest to that, once, where that is within @p near.
std::vector<double> zerosOf(const Strand& strand, const Vec2& way, double near) {
    std::vector<double> zeros;
    if (!strand.isRound) {
        const double a = way.dot(strand.from), b = way.dot(strand.to);
        if ((a < 0.0) != (b < 0.0)) zeros.push_back(a / (a - b));
        return zeros;
    }
    const double middle = way.dot(strand.middle), x = way.dot(strand.x), y = way.dot(strand.y);
    const double most = std::hypot(x, y), toward = std::atan2(y, x);
    const double turn = strand.last - strand.first;
    const auto add = [&](double angle) {
        double goes = std::remainder(angle - strand.first, math::kTwoPi);
        if (goes * turn < 0.0) goes += std::copysign(math::kTwoPi, turn);
        const double along = goes / turn;
        if (along > 0.0 && along < 1.0) zeros.push_back(along);
    };
    if (std::abs(middle + most) <= near) {
        add(toward);
    } else if (std::abs(middle - most) <= near) {
        add(toward + math::kPi);
    } else if (std::abs(middle) < most) {
        const double by = std::acos(-middle / most);
        add(toward - by);
        add(toward + by);
    }
    std::sort(zeros.begin(), zeros.end());
    return zeros;
}

/// What a leg, or the face of an end, has of a joint: for each strand of a loop the corner that it
/// starts at, and the edges along it, in order.
struct Rim {
    std::vector<int> corners;
    std::vector<Vec3> places;  ///< of the corners
    std::vector<Ways> edges;
    std::vector<double> less;  ///< how much of the leg is left out there at each corner
};

/// A joint of the path as one loop of the profile goes through it.
struct Joint {
    Rim before, after;         ///< as the leg before it has it, and the leg after it
    Rim end;                   ///< as the face of an end of the path has it
    std::vector<Ways> across;  ///< at each corner, what is between the one leg and the other
};

Ways back(Ways ways) {
    std::reverse(ways.begin(), ways.end());
    for (Body::Way& way : ways) way = way.back();
    return ways;
}

void append(Ways& ways, const Ways& more) {
    ways.insert(ways.end(), more.begin(), more.end());
}

class Sweeping {
public:
    Sweeping(const Route& route, const Strands& strands, const SweptEnds& ends,
             const std::string& feature, const math::ModelTolerance& tolerance)
        : m_route(route),
          m_strands(strands),
          m_ends(ends),
          m_feature(feature),
          m_tolerance(tolerance),
          m_near(1e-2 * tolerance.linear) {}

    std::unique_ptr<topo::Solid> made() {
        checkTurns();
        layOut();
        checkLines();
        windUp();
        m_known.all = isAllApart();
        const std::vector<bool> areApart = m_known.all ? std::vector<bool>{} : legsApart();
        for (const auto& region : m_strands.regions) {
            std::vector<std::vector<Joint>> loops;
            loops.reserve(region.size());
            for (const StrandLoop& loop : region) {
                loops.push_back(addLoop(loop, m_feature + loop.suffix, areApart));
            }
            if (!m_route.isClosed) addEnds(loops, m_feature + region.front().suffix);
        }
        try {
            return clearOfItself(m_body, m_tolerance, m_known);
        } catch (const RunsIntoItself& it) {
            throw RunsIntoItself{{"the sweep runs into itself: " + it.why}, it.face};
        }
    }

private:
    /// How the path goes through a joint.
    struct Passage {
        Section across;       ///< the plane that halves the corner, or that of an end
        Vec2 inside;          ///< a place p is on the inside of the corner where inside . p > 0
        bool isBent = false;  ///< whether a curve leaves that plane too far from it
        std::optional<std::size_t> before, after;  ///< the legs
        Station end, start;                        ///< where the one ends, and the other starts
    };

    std::size_t legs() const { return m_route.legs.size(); }
    std::size_t jointAfter(std::size_t leg) const { return (leg + 1) % m_route.joints(); }
    bool isLine(std::size_t leg) const { return m_route.legs[leg].kind == PathCurve::Kind::Line; }

    /// The most that @p way . p is over the profile's places p, either way.
    double reachAlong(const Vec2& way) const {
        return std::max(-m_strands.leastAlong(way), m_strands.mostAlong(way));
    }

    void layOut() {
        m_in.assign(legs(), Vec2{});
        m_out.assign(legs(), Vec2{});
        for (std::size_t joint = 0; joint < m_route.joints(); ++joint) {
            Passage passage;
            const bool isFirst = !m_route.isClosed && joint == 0;
            const bool isLast = !m_route.isClosed && joint == legs();
            if (!isFirst) {
                passage.before = (joint + legs() - 1) % legs();
                passage.end = m_route.stationOn(*passage.before, 1.0);
            }
            if (!isLast) {
                passage.after = joint;
                passage.start = m_route.stationOn(joint, 0.0);
            }
            if (isFirst) {
                m_in[joint] = passage.inside = m_ends.first;
            } else if (isLast) {
                m_out[joint - 1] = m_ends.last;
                passage.inside = m_ends.last * -1.0;
            } else {
                const double turn = m_route.turnAt(joint);
                if (std::cos(0.5 * turn) < 1e-3) {
                    throw Refusal{"the path doubles back on itself at " +
                                  describePoint(m_route.legs[joint].from)};
                }
                passage.inside = {std::tan(0.5 * turn), 0.0};
                m_out[(joint + legs() - 1) % legs()] = passage.inside * -1.0;
                m_in[joint] = passage.inside;
            }
            const Station& station = isLast ? passage.end : passage.start;
            const Vec2& lean = isLast ? m_out[joint - 1] : m_in[joint];
            passage.across = {station.at, station.left + station.along * lean.x,
                              station.up + station.along * lean.y};
            for (const bool isAtEnd : {true, false}) {
                const auto& leg = isAtEnd ? passage.before : passage.after;
                if (!leg || isLine(*leg)) continue;
                passage.isBent |= isPastBending(*leg, isAtEnd, passage.inside);
            }
            m_passages.push_back(passage);
        }
    }

    /// Whether going on along a curve, as far as the plane across an end of it is off at the
    /// profile, comes farther from going on straight than is nothing. Where it does not, each
    /// surface goes on as it is up to that plane, or stops as much before.
    bool isPastBending(std::size_t leg, bool isAtEnd, const Vec2& inside) const {
        const PathCurve& curve = m_route.legs[leg];
        const double far = reachAlong(inside);
        double bend = 0.0;
        if (curve.kind == PathCurve::Kind::Arc) {
            bend = 1.0 / innermost(m_strands, curve);
        } else {
            // At the end, and as far from there, either way: it may only begin to bend.
            const double end = isAtEnd ? 1.0 : 0.0;
            const double by = far / jetAt(curve, end).d1.length();
            for (const double part : {-1.0, -0.5, 0.0, 0.5, 1.0}) {
                const Jet jet = jetAt(curve, end + part * by);
                for (const double left :
                     {m_strands.leastAlong({1.0, 0.0}), m_strands.mostAlong({1.0, 0.0})}) {
                    bend = std::max(bend, bendBeside(jet, left));
                }
            }
        }
        return 0.5 * far * far * bend > kStraight * m_tolerance.linear;
    }

    /// How fast the place @p p of the profile goes along a curve of the path at an end of it, for
    /// each part of the whole.
    double speedBeside(std::size_t leg, bool isAtEnd, const Vec2& p) const {
        const PathCurve& curve = m_route.legs[leg];
        if (curve.kind == PathCurve::Kind::Arc) return radiusAt(curve, p) * std::abs(curve.turn);
        const Going going = goingAt(curve, isAtEnd ? 1.0 : 0.0);
        return going.speed * (1.0 - going.bend * p.x);
    }

    /// Lays out the splines of the path, each as far past its ends as the planes there are.
    void windUp() {
        m_windings.resize(legs());
        for (std::size_t k = 0; k < legs(); ++k) {
            if (m_route.legs[k].kind != PathCurve::Kind::Spline) continue;
            const auto past = [&](std::size_t joint, bool isAtEnd, const Vec2& lean) {
                const double by = -m_strands.leastAlong(lean);
                if (m_passages[joint].isBent || by <= m_near) return 0.0;
                double slowest = std::numeric_limits<double>::infinity();
                for (const double left :
                     {m_strands.leastAlong({1.0, 0.0}), m_strands.mostAlong({1.0, 0.0})}) {
                    slowest = std::min(slowest, speedBeside(k, isAtEnd, {left, 0.0}));
                }
                return by / slowest;
            };
            m_windings[k] = std::make_shared<const Winding>(
                m_route.legs[k], m_route.plane, past(k, false, m_in[k]),
                past(jointAfter(k), true, m_out[k] * -1.0), reachAlong({1.0, 0.0}),
                kFitted * m_tolerance.linear);
        }
    }

    /// What is to the left of the path at the least, and at the most.
    double rightmost() const { return m_strands.leastAlong({1.0, 0.0}); }
    double leftmost() const { return m_strands.mostAlong({1.0, 0.0}); }

    /// Of each leg, whether no two places of what goes along it are one: so it is of a line, and of
    /// an arc that has its middle outside.
    std::vector<bool> legsApart() const {
        std::vector<bool> areApart(legs(), true);
        for (std::size_t k = 0; k < legs(); ++k) {
            if (!m_windings[k]) continue;
            const auto one = m_windings[k]->beside({rightmost(), 0.0});
            const auto other = m_windings[k]->beside({leftmost(), 0.0});
            const double from = one->tMin(), to = one->tMax();
            const Stretch out{one, from, to}, in{other, to, from};
            areApart[k] =
                goesOnAlong(m_windings[k]->strip(rightmost(), leftmost())) &&
                isBorderClear(
                    {{out, straight(out.end(), in.start()), in, straight(in.end(), out.start())}},
                    4.0 * m_tolerance.linear);
        }
        return areApart;
    }

    /// Makes both ends as they are for a place one up from the path, as far before the start and
    /// after the end as any place of the profile has its own.
    void endFarthest() {
        const double low = m_strands.leastAlong({0.0, 1.0}), high = m_strands.mostAlong({0.0, 1.0});
        const Vec2 first{m_ends.first.x, std::min(m_ends.first.y * low, m_ends.first.y * high)};
        const Vec2 last{m_ends.last.x, std::max(m_ends.last.y * low, m_ends.last.y * high)};
        const auto lean = [](Passage& at, const Station& station, const Vec2& by) {
            at.across.up = station.up + station.along * by.y;
        };
        lean(m_passages.front(), m_passages.front().start, first);
        lean(m_passages.back(), m_passages.back().end, last);
        m_in.front() = m_passages.front().inside = first;
        m_out.back() = last;
        m_passages.back().inside = last * -1.0;
    }

    /// Whether no two places of the whole sweep are one. Each height of the profile has places of
    /// the same strip of the path's plane only, or of less than that where an end leans up. The
    /// strip nowhere folds over, where no turn is tighter than it reaches and each leg is long
    /// enough for its corners: so no place of it is there twice where its border does not cross
    /// itself.
    bool isAllApart() const {
        for (const auto& winding : m_windings) {
            if (winding && !goesOnAlong(winding->strip(rightmost(), leftmost()))) return false;
        }
        Strand there, back;
        there.from = back.to = {rightmost(), 1.0};
        there.to = back.from = {leftmost(), 1.0};
        const StrandLoop flat{"", {there, back}, {0.0, 0.0}};
        try {
            Sweeping strip(*this);
            if (!m_route.isClosed) strip.endFarthest();
            const std::vector<Joint> joints = strip.jointsOf(flat, "");
            const std::vector<std::vector<int>> rails = strip.railsOf(flat, joints);
            std::vector<std::vector<Stretch>> border;
            for (const Ways& ways : strip.borderOf(0, 1, joints, rails)) {
                std::vector<Stretch>& loop = border.emplace_back();
                for (const Body::Way& way : ways) {
                    const Stretch& along = strip.m_body.along(way.edge);
                    loop.push_back(way.forward ? along : along.back());
                }
            }
            return isBorderClear(border, 4.0 * m_tolerance.linear);
        } catch (const Refusal&) {
            return false;  // why is said of what of the profile it is
        }
    }

    /// The least radius that anything of @p of, the profile or a strand of it, goes round an arc
    /// with.
    template <typename T>
    static double innermost(const T& of, const PathCurve& arc) {
        return arc.radius + of.leastAlong({arc.turn > 0.0 ? -1.0 : 1.0, 0.0});
    }

    /// Whether each curve has room for the profile inside it.
    void checkTurns() const {
        const double least = m_strands.leastAlong({1.0, 0.0});
        const double most = m_strands.mostAlong({1.0, 0.0});
        for (const PathCurve& leg : m_route.legs) {
            if (leg.kind == PathCurve::Kind::Line) continue;
            Tightest turn{{}, leg.radius, leg.turn > 0.0 ? most : -least};
            if (leg.kind == PathCurve::Kind::Arc) {
                if (turn.radius - turn.reach > m_tolerance.linear) continue;
                turn.at = leg.at(0.5);
            } else {
                const auto found = tooTight(leg, least, most, m_tolerance.linear);
                if (!found) continue;
                turn = *found;
            }
            std::ostringstream why;
            why.imbue(std::locale::classic());
            why.precision(6);
            why << "the path turns too tightly at " << describePoint(turn.at)
                << ": its radius there is " << turn.radius << ", and the profile reaches "
                << turn.reach << " to the inside of the turn";
            throw Refusal{why.str()};
        }
    }

    /// Whether the profile has room to turn at both ends of each line between two planes.
    void checkLines() const {
        for (std::size_t k = 0; k < legs(); ++k) {
            if (!isLine(k) || m_passages[k].isBent || m_passages[jointAfter(k)].isBent) continue;
            const double length = m_route.legs[k].length();
            if (length + m_strands.leastAlong(m_out[k] - m_in[k]) <= 2.0 * m_tolerance.linear) {
                tooShort(k);
            }
        }
    }

    [[noreturn]] void tooShort(std::size_t k) const {
        const PathCurve& leg = m_route.legs[k];
        throw Refusal{std::string("the sweep folds over itself: the path's ") +
                      (isLine(k) ? "line" : "curve") + " from " + describePoint(leg.from) + " to " +
                      describePoint(leg.to) + " is too short for the profile to turn at its ends"};
    }

    /// Whether @p strand sweeps one flat face all along the path.
    bool isFlat(const Strand& strand) const {
        return !strand.isRound && std::abs(strand.to.y - strand.from.y) <= m_near;
    }

    // ---- What a loop of the profile has at a joint

    /// A joint that is all in one plane.
    Joint plainJoint(const StrandLoop& loop, const Passage& passage) {
        const std::size_t n = loop.strands.size();
        const bool isEnd = !passage.before || !passage.after;
        Rim rim;
        for (std::size_t i = 0; i < n; ++i) {
            rim.places.push_back(passage.across.place(loop.strands[i].from));
            rim.corners.push_back(m_body.corner(rim.places.back(), loop.gaps[i]));
        }
        for (std::size_t i = 0; i < n; ++i) {
            Ways& ways = rim.edges.emplace_back();
            if (isFlat(loop.strands[i]) && !isEnd) continue;
            ways.push_back({edgeOn(passage.across, loop.strands[i], 0.0, rim.corners[i],
                                   rim.corners[(i + 1) % n]),
                            true});
        }
        rim.less.assign(n, 0.0);
        Joint joint;
        joint.across.resize(n);
        joint.before = joint.after = joint.end = std::move(rim);
        // A curve goes on past its end, or stops before it, by as much as the plane is off there.
        const auto lessOf = [&](std::size_t leg, bool isAtEnd, const Vec2& p) {
            const double off = passage.inside.dot(p);
            if (isLine(leg) || std::abs(off) <= m_near) return 0.0;
            return off / speedBeside(leg, isAtEnd, p);
        };
        for (std::size_t i = 0; i < n; ++i) {
            const Vec2& p = loop.strands[i].from;
            if (passage.before) joint.before.less[i] = lessOf(*passage.before, true, p);
            if (passage.after) joint.after.less[i] = lessOf(*passage.after, false, p);
        }
        return joint;
    }

    /// A place of a loop at a bent joint: a corner of it, or where it goes from the outside of the
    /// turn to the inside.
    struct Mark {
        std::size_t strand = 0;
        double along = 0.0;
        int side = 0;  ///< 1 inside, -1 outside, 0 on the line between the two
        /// As the leg before the joint has it, at the plane there, and as the leg after it has it.
        int before = 0, across = 0, after = 0;
        /// Of a corner outside, the edges between those.
        std::optional<int> on, off;
    };

    /// A joint with a curve on one side or both, or a slanted end of one. On the outside of the
    /// turn the profile goes on straight from the curve's end to the plane across the corner; on
    /// the inside each place of it stops where its two ways cross.
    Joint bentJoint(const StrandLoop& loop, const Passage& passage, const std::string& named) {
        const std::size_t n = loop.strands.size();
        const bool isEnd = !passage.before || !passage.after;
        const bool hasBefore = passage.before && !isLine(*passage.before);
        const bool hasAfter = passage.after && !isLine(*passage.after);
        const Section ending{passage.end.at, passage.end.left, passage.end.up};
        const Section starting{passage.start.at, passage.start.left, passage.start.up};
        const Section& square = passage.before ? ending : starting;
        const InsideOf inside(passage.before ? &m_route.legs[*passage.before] : nullptr,
                              passage.after ? &m_route.legs[*passage.after] : nullptr,
                              isEnd ? leanAt(passage) : Vec2{}, m_tolerance.linear);
        // A place this near the line between the two is on it.
        const double near = m_tolerance.linear * std::max(1.0, passage.inside.length());
        const auto depth = [&](const Vec2& p) { return passage.inside.dot(p); };
        // Of such a place, the ends of the two legs are up to twice as far from one another.
        const auto spot = [](double deep) { return 2.01 * std::abs(deep); };

        Joint joint;
        joint.across.resize(n);
        for (Rim* rim : {&joint.before, &joint.after, &joint.end}) {
            rim->edges.resize(n);
            rim->less.assign(n, 0.0);
        }
        std::vector<Mark> marks;
        for (std::size_t i = 0; i < n; ++i) {
            const Strand& strand = loop.strands[i];
            const double gap = loop.gaps[i], deep = depth(strand.from);
            Mark mark;
            mark.strand = i;
            std::array<Vec3, 3> places;
            if (std::abs(deep) <= near) {
                places.fill(square.place(strand.from));
                mark.before = mark.across = mark.after = m_body.corner(places[0], gap + spot(deep));
            } else if (deep > 0.0) {
                mark.side = 1;
                const Halt halt = inside.stopOf(strand.from);
                places.fill(m_route.plane.localToWorld(halt.at) +
                            m_route.plane.normal() * strand.from.y);
                mark.before = mark.across = mark.after = m_body.corner(places[0], gap);
                joint.before.less[i] = halt.before;
                joint.after.less[i] = halt.after;
            } else {
                mark.side = -1;
                places = {ending.place(strand.from), passage.across.place(strand.from),
                          starting.place(strand.from)};
                mark.before = mark.across = mark.after = m_body.corner(places[1], gap);
                if (hasBefore) {
                    mark.before = m_body.corner(places[0], gap);
                    mark.on = m_body.edge(within(straight(places[0], places[1]), gap), mark.before,
                                          mark.across);
                    joint.across[i].push_back({*mark.on, true});
                } else {
                    places[0] = places[1];
                }
                if (hasAfter) {
                    mark.after = m_body.corner(places[2], gap);
                    mark.off = m_body.edge(within(straight(places[1], places[2]), gap), mark.across,
                                           mark.after);
                    joint.across[i].push_back({*mark.off, true});
                } else {
                    places[2] = places[1];
                }
            }
            joint.before.corners.push_back(mark.before);
            joint.before.places.push_back(places[0]);
            joint.end.corners.push_back(mark.across);
            joint.end.places.push_back(places[1]);
            joint.after.corners.push_back(mark.after);
            joint.after.places.push_back(places[2]);
            marks.push_back(mark);
            if (isFlat(strand) && !isEnd) continue;
            const Vec2 &from = strand.from, &to = strand.to;
            for (const double along : zerosOf(strand, passage.inside, near)) {
                // One at a corner is that corner.
                const Vec2 at = strand.at(along);
                if (!strand.isRound &&
                    (std::abs(depth(from)) <= near || std::abs(depth(to)) <= near)) {
                    continue;
                }
                if (at.distanceTo(from) <= near || at.distanceTo(to) <= near) continue;
                Mark one;
                one.strand = i;
                one.along = along;
                one.before = one.across = one.after =
                    m_body.corner(square.place(at), spot(depth(at)));
                marks.push_back(one);
            }
        }

        const auto endOf = [&](std::size_t m) {
            const bool isInOne = m + 1 < marks.size() && marks[m + 1].strand == marks[m].strand;
            return isInOne ? marks[m + 1].along : 1.0;
        };
        const auto depthOf = [&](std::size_t m) {
            const Strand& strand = loop.strands[marks[m].strand];
            return depth(strand.at(0.5 * (marks[m].along + endOf(m))));
        };
        // A part of a strand is on the side that its ends are, and only one between two that are on
        // neither is asked for its middle.
        const auto sideOf = [&](std::size_t m) {
            for (const std::size_t at : {m, (m + 1) % marks.size()}) {
                if (marks[at].side != 0) return marks[at].side;
            }
            const double deep = depthOf(m);
            return std::abs(deep) <= near ? 0 : deep > 0.0 ? 1 : -1;
        };
        std::vector<int> outside(n, 0), made(n, 0);  // how many parts of each strand are outside
        for (std::size_t m = 0; m < marks.size(); ++m) {
            if (sideOf(m) < 0) ++outside[marks[m].strand];
        }
        for (std::size_t m = 0; m < marks.size(); ++m) {
            const Mark &from = marks[m], &to = marks[(m + 1) % marks.size()];
            const std::size_t i = from.strand;
            const Strand& strand = loop.strands[i];
            if (isFlat(strand) && !isEnd) continue;
            const double end = endOf(m);
            const Strand part = partOf(strand, from.along, end);
            const int side = sideOf(m);
            if (side == 0) {
                const double deep = std::max({std::abs(depth(part.at(0.0))), std::abs(depthOf(m)),
                                              std::abs(depth(part.at(1.0)))});
                addTo(joint, i, edgeOn(square, part, spot(deep), from.across, to.across));
                continue;
            }
            if (side > 0) {
                const Stretch along = insideOf(inside, strand, from.along, end);
                addTo(joint, i, m_body.edge(along, from.across, to.across));
                continue;
            }
            const int across = edgeOn(passage.across, part, 0.0, from.across, to.across);
            joint.end.edges[i].push_back({across, true});
            const std::string piece = outside[i] > 1 ? "/piece:" + std::to_string(made[i]++) : "";
            // A flat one has nothing else of its own there.
            if (isFlat(strand)) continue;
            // What goes on straight from a curve is a face of its own.
            const auto tail = [&](bool isBefore) {
                const std::size_t leg = isBefore ? *passage.before : *passage.after;
                const int curved = isBefore ? edgeOn(ending, part, 0.0, from.before, to.before)
                                            : edgeOn(starting, part, 0.0, from.after, to.after);
                (isBefore ? joint.before : joint.after).edges[i].push_back({curved, true});
                const Station& station = isBefore ? passage.end : passage.start;
                const Vec2 lean = isBefore ? leanAt(passage, true) : leanAt(passage, false);
                const double far =
                    isBefore ? -strand.leastAlong(lean * -1.0) : strand.leastAlong(lean);
                const std::string name = named + "/swept:" + strand.source +
                                         "/along:" + m_route.legs[leg].source +
                                         (isBefore ? "/after" : "/before") + piece;
                m_known.alone.insert(name);
                const int face =
                    addFace(alongLine(part, station, std::min(far, 0.0), std::max(far, 0.0)), part,
                            station, name);
                const std::optional<int>&fromUp = isBefore ? from.on : from.off,
                      &toUp = isBefore ? to.on : to.off;
                const Body::Way foot{isBefore ? curved : across, true};
                const Body::Way top{isBefore ? across : curved, false};
                Ways round{foot};
                if (toUp) round.push_back({*toUp, true});
                round.push_back(top);
                if (fromUp) round.push_back({*fromUp, false});
                m_body.loop(face, std::move(round));
            };
            if (hasBefore) {
                tail(true);
            } else {
                joint.before.edges[i].push_back({across, true});
            }
            if (hasAfter) {
                tail(false);
            } else {
                joint.after.edges[i].push_back({across, true});
            }
        }
        return joint;
    }

    /// How much farther along the path the plane at a joint is, for each step to the left and up:
    /// along the leg before it, or the one after it.
    Vec2 leanAt(const Passage& passage, bool isBefore) const {
        return isBefore ? m_out[passage.before.value_or(0)] : m_in[passage.after.value_or(0)];
    }
    Vec2 leanAt(const Passage& passage) const { return leanAt(passage, !passage.after); }

    static void addTo(Joint& joint, std::size_t strand, int edge) {
        for (Rim* rim : {&joint.before, &joint.end, &joint.after}) {
            rim->edges[strand].push_back({edge, true});
        }
    }

    /// Where @p strand stops inside a corner, from @p from to @p to of it.
    Stretch insideOf(const InsideOf& inside, const Strand& strand, double from, double to) const {
        stopIfCancelled();
        const auto world = [&](const Vec3& p) {
            return m_route.plane.localToWorld({p.x, p.y}) + m_route.plane.normal() * p.z;
        };
        const Vec2 first = strand.at(from), last = strand.at(to);
        if (!strand.isRound && std::abs(last.x - first.x) <= m_near && m_ends.first.y == 0.0) {
            // Up and down, it stops at one place of the path's plane.
            const Vec2 a = inside.stopOf(first).at, b = inside.stopOf(last).at;
            return straight(world({a.x, a.y, first.y}), world({b.x, b.y, last.y}));
        }
        const auto curve = inside.curveOf([&](double along) { return strand.at(along); }, from, to,
                                          0.005 * m_tolerance.linear);
        if (!curve) throw Refusal{"the curve where it meets itself at a corner has no simple form"};
        std::vector<Vec3> points = curve->controlPoints();
        for (Vec3& point : points) point = world(point);
        return {std::make_shared<geo::NurbsCurve>(std::move(points), curve->weights(),
                                                  curve->knots(), curve->degree()),
                from, to};
    }

    // ---- What it sweeps

    /// What @p loop has at each joint.
    std::vector<Joint> jointsOf(const StrandLoop& loop, const std::string& named) {
        std::vector<Joint> joints;
        joints.reserve(m_passages.size());
        for (const Passage& passage : m_passages) {
            joints.push_back(passage.isBent ? bentJoint(loop, passage, named)
                                            : plainJoint(loop, passage));
        }
        return joints;
    }

    /// The edges that the corners of @p loop go along, of each leg.
    std::vector<std::vector<int>> railsOf(const StrandLoop& loop,
                                          const std::vector<Joint>& joints) {
        std::vector<std::vector<int>> rails(legs());
        for (std::size_t k = 0; k < legs(); ++k) {
            const Rim &from = joints[k].after, &to = joints[jointAfter(k)].before;
            for (std::size_t i = 0; i < loop.strands.size(); ++i) {
                const Stretch along = railOf(loop.strands[i].from, k, from, to, i);
                rails[k].push_back(
                    m_body.edge(within(along, loop.gaps[i]), from.corners[i], to.corners[i]));
            }
        }
        return rails;
    }

    /// The loops round all that the strand from corner @p i to corner @p next sweeps.
    std::vector<Ways> borderOf(std::size_t i, std::size_t next, const std::vector<Joint>& joints,
                               const std::vector<std::vector<int>>& rails) const {
        const auto along = [&](std::size_t corner) {
            Ways ways;
            if (!m_route.isClosed) append(ways, joints.front().across[corner]);
            for (std::size_t k = 0; k < legs(); ++k) {
                ways.push_back({rails[k][corner], true});
                append(ways, joints[jointAfter(k)].across[corner]);
            }
            return ways;
        };
        if (m_route.isClosed) return {along(next), back(along(i))};
        Ways round = joints.front().end.edges[i];
        append(round, along(next));
        append(round, back(joints.back().end.edges[i]));
        append(round, back(along(i)));
        return {std::move(round)};
    }

    /// Adds what @p loop sweeps; @p areApart says so of each leg, or nothing where all of it is.
    std::vector<Joint> addLoop(const StrandLoop& loop, const std::string& named,
                               const std::vector<bool>& areApart) {
        const std::size_t n = loop.strands.size();
        std::vector<Joint> joints = jointsOf(loop, named);
        const std::vector<std::vector<int>> rails = railsOf(loop, joints);
        for (std::size_t i = 0; i < n; ++i) {
            const Strand& strand = loop.strands[i];
            const std::size_t next = (i + 1) % n;
            const std::string side = named + "/swept:" + strand.source + "/along:";
            if (isFlat(strand)) {
                // Called after what the path starts with, and not what goes on straight before it.
                const std::string& first = m_route.legs.front().source;
                addFlat(strand, i, next, joints, rails, side + first.substr(0, first.find('/')));
                continue;
            }
            for (std::size_t k = 0; k < legs(); ++k) {
                stopIfCancelled();
                const std::string name = side + m_route.legs[k].source;
                if (!areApart.empty() && areApart[k]) m_known.alone.insert(name);
                const int face =
                    addFace(sideOf(strand, k), strand, m_route.stationOn(k, 0.5), name);
                Ways round = joints[k].after.edges[i];
                round.push_back({rails[k][next], true});
                append(round, back(joints[jointAfter(k)].before.edges[i]));
                round.push_back({rails[k][i], false});
                m_body.loop(face, std::move(round));
            }
        }
        return joints;
    }

    /// The one face of a strand that stays in a plane all along the path.
    void addFlat(const Strand& strand, std::size_t i, std::size_t next,
                 const std::vector<Joint>& joints, const std::vector<std::vector<int>>& rails,
                 const std::string& name) {
        const Station station = m_route.stationOn(0, 0.0);
        const Vec3 at = station.at + station.up * (0.5 * (strand.from.y + strand.to.y));
        const auto plane =
            std::make_shared<geo::Plane>(frameAbout(at, station.along, station.left, station.up));
        const int face = addFace(plane, strand, station, name);
        for (Ways& round : borderOf(i, next, joints, rails)) m_body.loop(face, std::move(round));
    }

    void addEnds(const std::vector<std::vector<Joint>>& loops, const std::string& named) {
        for (const bool isLast : {false, true}) {
            const Section& on = (isLast ? m_passages.back() : m_passages.front()).across;
            const Vec3 one = on.left / on.left.length();
            Vec3 other = on.up - one * one.dot(on.up);
            other = other / other.length();
            const auto plane =
                std::make_shared<geo::Plane>(frameAbout(on.at, one, other, one.cross(other)));
            const std::string name = named + (isLast ? "/cap_top" : "/cap_bottom");
            const int face = m_body.face(plane, !isLast, name);
            for (const std::vector<Joint>& joints : loops) {
                Ways ways;
                for (const Ways& each : (isLast ? joints.back() : joints.front()).end.edges) {
                    append(ways, each);
                }
                m_body.loop(face, isLast ? std::move(ways) : back(std::move(ways)));
            }
        }
    }

    /// @p strand as it is on @p section, which it may miss by @p gap.
    int edgeOn(const Section& section, const Strand& strand, double gap, int from, int to) {
        Stretch along = strand.isRound
                            ? ovalOf(strand, section).stretch(m_near)
                            : straight(section.place(strand.from), section.place(strand.to));
        return m_body.edge(within(std::move(along), gap), from, to);
    }

    static Stretch within(Stretch stretch, double gap) {
        stretch.tolerance = gap;
        return stretch;
    }

    static Stretch straight(const Vec3& from, const Vec3& to) {
        const Vec3 by = to - from;
        return {std::make_shared<geo::LineCurve>(from, by), 0.0, by.length()};
    }

    /// What an arc of the path turns about: its middle, the way from there to where the arc starts,
    /// and the axis that it turns right-handed about.
    geo::Frame hubOf(const PathCurve& arc) const {
        const Station start = m_route.stationAt(arc.from, arc.way(0.0));
        const double side = arc.turn > 0.0 ? 1.0 : -1.0;
        const Vec3 out = start.left * -side, axis = start.up * side;
        return frameAbout(m_route.plane.localToWorld(arc.middle), out, axis.cross(out), axis);
    }

    /// How far a place of the profile is from what the arc turns about.
    static double radiusAt(const PathCurve& arc, const Vec2& p) {
        return arc.radius - (arc.turn > 0.0 ? p.x : -p.x);
    }

    /// Where the place @p p of the profile, its corner @p i, goes along the leg @p k.
    Stretch railOf(const Vec2& p, std::size_t k, const Rim& from, const Rim& to,
                   std::size_t i) const {
        const PathCurve& leg = m_route.legs[k];
        // Of a line, what one end takes from it the other may give back.
        const bool isStraight = leg.kind == PathCurve::Kind::Line;
        const double part = 1.0 - from.less[i] - to.less[i];
        const double length =
            isStraight ? (to.places[i] - from.places[i]).dot(m_route.stationOn(k, 0.0).along)
                       : part * leg.length();
        if (length <= 2.0 * m_tolerance.linear) tooShort(k);
        switch (leg.kind) {
            case PathCurve::Kind::Line:
                return straight(from.places[i], to.places[i]);
            case PathCurve::Kind::Arc: {
                geo::Frame hub = hubOf(leg);
                hub.origin = hub.origin + m_route.plane.normal() * p.y;
                const double turn = std::abs(leg.turn);
                return {std::make_shared<geo::CircleCurve>(hub, radiusAt(leg, p)),
                        turn * from.less[i], turn * (1.0 - to.less[i])};
            }
            case PathCurve::Kind::Spline:
                break;
        }
        return {m_windings[k]->beside(p), from.less[i], 1.0 - to.less[i]};
    }

    /// The surface of what @p strand, which is not flat, sweeps along the leg @p k.
    std::shared_ptr<const geo::Surface> sideOf(const Strand& strand, std::size_t k) const {
        const PathCurve& leg = m_route.legs[k];
        const auto isBent = [&](std::size_t joint) { return m_passages[joint].isBent; };
        if (m_windings[k]) {
            // Seen along the path: x to the left, and y up.
            const Section seen{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}};
            if (strand.isRound) {
                return std::make_shared<geo::NurbsSurface>(
                    m_windings[k]->sweptBy(*ovalOf(strand, seen).spline(m_near)));
            }
            const geo::NurbsCurve row({seen.place(strand.from), seen.place(strand.to)}, {1.0, 1.0},
                                      {0.0, 0.0, 1.0, 1.0}, 1);
            return std::make_shared<geo::NurbsSurface>(m_windings[k]->sweptBy(row));
        }
        if (leg.kind != PathCurve::Kind::Line) {
            const auto past = [&](std::size_t joint, const Vec2& lean) {
                const double by = -strand.leastAlong(lean);
                return isBent(joint) || by <= m_near ? 0.0 : by / innermost(strand, leg);
            };
            return roundArc(strand, leg, past(k, m_in[k]), past(jointAfter(k), m_out[k] * -1.0));
        }
        double from = strand.leastAlong(m_in[k]);
        double to = leg.length() - strand.leastAlong(m_out[k] * -1.0);
        if (isBent(k)) from = std::min(from, 0.0);
        if (isBent(jointAfter(k))) to = std::max(to, leg.length());
        return alongLine(strand, m_route.stationOn(k, 0.0), from, to);
    }

    /// The surface of @p strand going straight on, from @p from on past @p station to @p to.
    std::shared_ptr<const geo::Surface> alongLine(const Strand& strand, const Station& station,
                                                  double from, double to) const {
        const Section square{station.at, station.left, station.up};
        if (!strand.isRound) {
            const Vec3 at = square.place(strand.from), by = square.way(strand.to - strand.from);
            const Vec3 one = by / by.length();
            return std::make_shared<geo::Plane>(
                frameAbout(at, one, station.along, one.cross(station.along)));
        }
        const Oval oval = ovalOf(strand, square);
        if (oval.isCircle(m_near)) {
            const Stretch round = oval.stretch(m_near);
            const auto& circle = static_cast<const geo::CircleCurve&>(*round.curve);
            return std::make_shared<geo::Cylinder>(circle.frame(), circle.radius());
        }
        Oval first = oval;
        first.middle = first.middle + station.along * from;
        return std::make_shared<geo::NurbsSurface>(
            geo::NurbsSurface::makeExtrusion(*first.spline(m_near), station.along * (to - from)));
    }

    /// The surface of @p strand going round the arc @p leg, and on by the angle @p before what it
    /// starts at and @p after what it ends at.
    std::shared_ptr<const geo::Surface> roundArc(const Strand& strand, const PathCurve& leg,
                                                 double before, double after) const {
        const geo::Frame hub = hubOf(leg);
        const Vec3 up = m_route.plane.normal();
        if (!strand.isRound) {
            const double one = radiusAt(leg, strand.from), other = radiusAt(leg, strand.to);
            if (std::abs(other - one) <= m_near) {
                return std::make_shared<geo::Cylinder>(hub, 0.5 * (one + other));
            }
            // A cone's axis runs to its wider end, and it starts where the arc does, or ends there.
            const Vec2 &narrow = one < other ? strand.from : strand.to,
                       &wide = one < other ? strand.to : strand.from;
            const double least = std::min(one, other), rise = wide.y - narrow.y;
            const Vec3 axis = up * (rise > 0.0 ? 1.0 : -1.0);
            Vec3 out = hub.x;
            if (axis.dot(hub.z) < 0.0) {
                const double turn = std::abs(leg.turn);
                out = hub.x * std::cos(turn) + hub.y * std::sin(turn);
            }
            return std::make_shared<geo::Cone>(
                frameAbout(hub.origin + up * narrow.y, out, axis.cross(out), axis), least,
                std::atan2(std::max(one, other) - least, std::abs(rise)));
        }
        const double turn = std::abs(leg.turn);
        const double from = -std::min(before, 0.5 * (math::kTwoPi - turn)) / turn;
        const double to = 1.0 + std::min(after, 0.5 * (math::kTwoPi - turn)) / turn;
        const Station start = m_route.stationAt(leg.at(from), leg.way(from));
        const Oval oval = ovalOf(strand, {start.at, start.left, start.up});
        if (oval.isCircle(m_near)) {
            const double radius = 0.5 * (oval.x.length() + oval.y.length());
            const double major = radiusAt(leg, strand.middle);
            geo::Frame frame = hub;
            frame.origin = frame.origin + up * strand.middle.y;
            if (std::abs(major) <= m_near) return std::make_shared<geo::Sphere>(frame, radius);
            return std::make_shared<geo::Torus>(frame, major, radius);
        }
        return std::make_shared<geo::NurbsSurface>(geo::NurbsSurface::makeRevolution(
            *oval.spline(m_near), hub.origin, hub.z, turn * (to - from)));
    }

    /// A face of @p strand, as it is at @p station, on @p surface, facing out.
    int addFace(const std::shared_ptr<const geo::Surface>& surface, const Strand& strand,
                const Station& station, const std::string& name) {
        const Section on{station.at, station.left, station.up};
        const Vec2 uv = surface->invert(on.place(strand.at(0.5)));
        const bool isIn = surface->normal(uv.x, uv.y).dot(on.way(strand.out(0.5))) < 0.0;
        return m_body.face(surface, isIn, name);
    }

    /// How far off, of the tolerance, is no way off.
    static constexpr double kStraight = 0.1;
    /// How near to its spline what goes along one is, of the tolerance.
    static constexpr double kFitted = 0.05;

    const Route& m_route;
    const Strands& m_strands;
    const SweptEnds& m_ends;
    const std::string& m_feature;
    math::ModelTolerance m_tolerance;
    double m_near;  ///< what is off by no more is not off
    /// How much farther along each leg the plane is where it starts, and where it ends, for each
    /// step to the left and up.
    std::vector<Vec2> m_in, m_out;
    std::vector<Passage> m_passages;                         ///< at each joint
    std::vector<std::shared_ptr<const Winding>> m_windings;  ///< of the legs that are splines
    Body m_body{false};
    KnownClear m_known;
};

}  // namespace

std::unique_ptr<topo::Solid> sweptAlong(const Route& route, const Strands& strands,
                                        const SweptEnds& ends, const std::string& feature,
                                        const math::ModelTolerance& tolerance) {
    return Sweeping(route, strands, ends, feature, tolerance).made();
}

}  // namespace hz::model::exact
