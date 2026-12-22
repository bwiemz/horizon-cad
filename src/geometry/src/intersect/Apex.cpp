#include "Apex.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>

#include "Clip.h"
#include "Roots.h"

namespace hz::geo::intersect::detail {

namespace {

using math::Vec2;
using math::Vec3;

/// The angle by which a direction found by bisection leaves the other surface, at most.
constexpr double kInPlane = 1e-6;
/// Two directions this near are one.
constexpr double kOneRay = 1e-9;
/// The sine of the angle between the surfaces along a line under which they touch along it.
constexpr double kTangent = 1e-6;
/// Round an apex nothing is looked for within this many tolerances at least, where the surfaces
/// are straight that far: cells of a few of them do not tell two lines that leave it.
constexpr double kRoundTip = 256.0;
/// Nor nearer than where the surfaces have come apart by this many between two lines, and a cell
/// this many across is short beside its distance from the apex.
constexpr double kApart = 4.0;
/// The lines, and the other's plane, bend by no more than this over that region, and by no more
/// than this part of the least angle between them away from the lines they share.
constexpr double kStraight = 0.01;
constexpr double kBesideGap = 0.25;
/// The region is no more than this of the way to the nearest end of a line.
constexpr double kOfLine = 0.25;

/// A line of a surface out of its pole.
struct Line {
    Vec3 out;
    Vec3 n;  ///< the surface's normal along it
    Vec2 uv;
};

/// The lines of a surface out of its pole, on the side of the larger parameters or the smaller.
class Fan {
public:
    Fan(const Side& s, const Pole& p, double sign) : s_(s), p_(p), sign_(sign) {
        lines_.reserve(kRoundPole + 1);
        for (int i = 0; i <= kRoundPole; ++i) {
            lines_.push_back(at(static_cast<double>(i) / kRoundPole));
        }
        closed_ = (lines_.front().out - lines_.back().out).length() <= kOneRay;
    }

    /// Whether the box goes on past the pole that way.
    static bool runs(const Side& s, const Pole& p, double sign) {
        const Interval& r = p.alongV ? s.box().u : s.box().v;
        const double slack = 1e-9 * (r.max - r.min);
        return sign > 0.0 ? r.max > p.value + slack : r.min < p.value - slack;
    }

    bool closed() const { return closed_; }
    const std::vector<Line>& lines() const { return lines_; }

    /// The line at the fraction @p f of the way round.
    Line at(double f) const {
        Line l;
        l.out = outward(s_, p_, f, l.uv) * sign_;
        l.n = s_.at(l.uv).n;
        // A cone has no normal at its apex, and one along each line.
        if (l.n.lengthSquared() == 0.0) l.n = s_.at(along(l.uv, 0.5)).n;
        return l;
    }

    /// The place on the line that leaves at @p uv, @p part of the way to the box's end.
    Vec2 along(Vec2 uv, double part) const {
        double& x = p_.alongV ? uv.x : uv.y;
        x += (end() - p_.value) * part;
        return uv;
    }

    /// The length of the shortest line, to the end of the box.
    double shortest() const {
        double least = std::numeric_limits<double>::infinity();
        for (const Line& l : lines_) {
            least = std::min(least, (s_.at(along(l.uv, 1.0)).d.point - p_.point).length());
        }
        return least;
    }

    /// The most a line's place @p far from the pole is off its direction, as an angle.
    double bend(double far) const {
        double most = 0.0;
        for (const Line& l : lines_) {
            const Spot at = s_.at(l.uv);
            const double speed = (p_.alongV ? at.d.du : at.d.dv).length();
            const double part = std::min(1.0, far / (speed * std::abs(end() - p_.value)));
            const Vec3 way = s_.at(along(l.uv, part)).d.point - p_.point;
            most = std::max(most, (way / way.length() - l.out).length());
        }
        return most;
    }

    /// The line nearest the direction @p d.
    Line nearest(const Vec3& d) const {
        std::size_t best = 0;
        double most = -2.0;
        for (std::size_t i = 0; i < lines_.size(); ++i) {
            const double with = lines_[i].out.dot(d);
            if (with > most) {
                most = with;
                best = i;
            }
        }
        Line out = lines_[best];
        const std::size_t last = lines_.size() - 1;
        // Nearest is where d is square to the way the lines turn.
        const auto refine = [&](std::size_t i) {
            const std::optional<Line> l = square(d, i);
            if (l && l->out.dot(d) > most) {
                most = l->out.dot(d);
                out = *l;
            }
        };
        if (best > 0) refine(best - 1);
        if (best < last) refine(best);
        if (closed_ && best == 0) refine(last - 1);
        if (closed_ && best == last) refine(0);
        return out;
    }

private:
    double end() const {
        const Interval& r = p_.alongV ? s_.box().u : s_.box().v;
        return sign_ > 0.0 ? r.max : r.min;
    }

    /// The line between the @p i th and the next that @p d is beside neither way.
    std::optional<Line> square(const Vec3& d, std::size_t i) const {
        const auto aside = [&](const Line& l) { return d.dot(l.n.cross(l.out)); };
        double f0 = static_cast<double>(i) / kRoundPole;
        double f1 = static_cast<double>(i + 1) / kRoundPole;
        double g0 = aside(lines_[i]);
        double g1 = aside(lines_[i + 1]);
        if (!((g0 < 0.0) != (g1 < 0.0))) return std::nullopt;
        // The false position, the end that stays halved (the Illinois rule).
        Line l;
        int side = 0;
        for (int k = 0; k < 60; ++k) {
            const double f = (f0 * g1 - f1 * g0) / (g1 - g0);
            if (!(f > f0 && f < f1)) break;
            l = at(f);
            const double g = aside(l);
            if (std::abs(g) <= 1e-15) return l;
            if ((g < 0.0) == (g0 < 0.0)) {
                f0 = f;
                g0 = g;
                if (side < 0) g1 *= 0.5;
                side = -1;
            } else {
                f1 = f;
                g1 = g;
                if (side > 0) g0 *= 0.5;
                side = 1;
            }
        }
        return at(0.5 * (f0 + f1));
    }

    const Side& s_;
    const Pole& p_;
    double sign_;
    bool closed_ = false;
    std::vector<Line> lines_;
};

/// How a direction stands to the other surface: to its tangent plane, or to its fan.
class Facing {
public:
    explicit Facing(const Vec3& n) : n_(n) {}
    explicit Facing(Fan fan) : fan_(std::move(fan)) {}
    /// The fan it is; null for a plane's side.
    const Fan* fan() const { return fan_ ? &*fan_ : nullptr; }

    /// The angle from it, to one side or the other; and what is nearest.
    double off(const Vec3& d, Line* near = nullptr) const {
        if (!fan_) {
            if (near != nullptr) near->n = n_;
            return d.dot(n_);
        }
        const Line l = fan_->nearest(d);
        if (near != nullptr) *near = l;
        const double apart = (d - l.out).length();
        return d.dot(l.n) < 0.0 ? -apart : apart;
    }

private:
    Vec3 n_;
    std::optional<Fan> fan_;
};

/// The common lines of one fan and what it faces.
class Crossings {
public:
    Crossings(const Fan& fan, const Facing& other) : fan_(fan), other_(other) {
        for (const Line& l : fan.lines()) at_.push_back(other.off(l.out));
        find();
    }

    struct Root {
        double f = 0.0;
        Line on, other;
        double sine = 0.0;  ///< of the angle the surfaces cross at along it
    };
    const std::vector<Root>& roots() const { return roots_; }

    /// The farthest the directions between the root @p i and the next are from the other surface.
    double between(std::size_t i) const {
        const double from = roots_[i].f;
        const double to = i + 1 < roots_.size() ? roots_[i + 1].f : roots_.front().f + 1.0;
        double most = std::abs(value(turned(0.5 * (from + to))));
        for (std::size_t k = 0; k < at_.size(); ++k) {
            const double f = static_cast<double>(k) / kRoundPole;
            if ((f > from && f < to) || (f + 1.0 > from && f + 1.0 < to)) {
                most = std::max(most, std::abs(at_[k]));
            }
        }
        return most;
    }
    /// The number of stretches between() is of.
    std::size_t stretches() const {
        if (roots_.empty()) return 0;
        return fan_.closed() ? roots_.size() : roots_.size() - 1;
    }
    /// The nearest a direction comes to the other surface without being on it.
    double miss() const { return miss_; }

private:
    static double turned(double f) { return f > 1.0 ? f - 1.0 : f; }
    double value(double f) const { return other_.off(fan_.at(f).out); }

    void find() {
        miss_ = everyRoot(
            at_, 0.0, 1.0, fan_.closed(), kAtRoot, [&](double f) { return value(f); },
            [&](double f) { add(f); });
        std::sort(roots_.begin(), roots_.end(),
                  [](const Root& a, const Root& b) { return a.f < b.f; });
    }

    void add(double f) {
        Root r;
        r.f = f;
        r.on = fan_.at(f);
        // Past the other's window it changes sides without being on it.
        if (std::abs(other_.off(r.on.out, &r.other)) > kInPlane) return;
        // One along the seam is met at both ends of the turn.
        if (std::any_of(roots_.begin(), roots_.end(),
                        [&](const Root& k) { return (k.on.out - r.on.out).length() <= kOneRay; })) {
            return;
        }
        r.sine = r.on.n.cross(r.other.n).length();
        roots_.push_back(r);
    }

    const Fan& fan_;
    const Facing& other_;
    std::vector<double> at_;
    std::vector<Root> roots_;
    double miss_ = std::numeric_limits<double>::infinity();
};

/// How far the surface @p s bends from its tangent plane at @p on within @p far of it.
double bendOf(const Side& s, const Spot& on, double far) {
    const Vec3& n = on.n;
    Vec3 x = n.cross(std::abs(n.x) < 0.7 ? Vec3{1.0, 0.0, 0.0} : Vec3{0.0, 1.0, 0.0});
    x = x / x.length();
    const Vec3 y = n.cross(x);
    return far * std::max({std::abs(s.bend(on, x, x)), std::abs(s.bend(on, x, y)),
                           std::abs(s.bend(on, y, y))});
}

}  // namespace

const Pole* apexAt(const Side& s, const Vec3& point) {
    for (const Pole& p : s.poles()) {
        if (!p.smooth && (p.point - point).length() <= kPoleReach * s.tolerance()) return &p;
    }
    return nullptr;
}

CommonLines commonLines(const Side& s, const Pole& p, const Side& other, const Spot& on) {
    const double tol = s.tolerance();
    constexpr std::array<double, 2> kSides{1.0, -1.0};
    std::vector<Fan> fans;
    for (const double sign : kSides) {
        if (Fan::runs(s, p, sign)) fans.emplace_back(s, p, sign);
    }
    std::vector<Facing> facing;
    const Pole* const apex = p.smooth ? nullptr : apexAt(other, p.point);
    if (apex == nullptr) {
        facing.emplace_back(on.n);
    } else {
        for (const double sign : kSides) {
            if (Fan::runs(other, *apex, sign)) facing.emplace_back(Fan(other, *apex, sign));
        }
    }

    CommonLines out;
    double ends = std::numeric_limits<double>::infinity();
    for (const Fan& f : fans) ends = std::min(ends, f.shortest());
    for (const Facing& f : facing) {
        if (f.fan() != nullptr) ends = std::min(ends, f.fan()->shortest());
    }
    double gap = 1.0;    // how far the directions between two lines come from the other surface
    double cross = 1.0;  // the least sine the surfaces cross at
    bool touching = false;
    for (const Fan& fan : fans) {
        for (const Facing& f : facing) {
            const Crossings c(fan, f);
            std::vector<char> along(c.roots().size(), 0);  // the ones the surfaces touch along
            gap = std::min(gap, c.miss());
            for (std::size_t i = 0; i < c.roots().size(); ++i) {
                if (c.roots()[i].sine <= kTangent) along[i] = 1;
            }
            for (std::size_t i = 0; i < c.stretches(); ++i) {
                const double most = c.between(i);
                if (most * ends > tol) {
                    gap = std::min(gap, most);
                } else {
                    along[i] = along[(i + 1) % along.size()] = 1;
                }
            }
            for (std::size_t i = 0; i < c.roots().size(); ++i) {
                const Crossings::Root& r = c.roots()[i];
                if (along[i] != 0) {
                    touching = true;
                    continue;
                }
                CommonLine line;
                line.out = r.on.out;
                line.on = r.on.uv;
                line.other = r.other.uv;
                // The place may be a smooth pole of the other's.
                if (f.fan() == nullptr && !leaving(other, on, line.out, line.other)) continue;
                cross = std::min(cross, r.sine);
                out.lines.push_back(line);
            }
        }
    }
    if (p.smooth || touching) return out;

    // A cell is short beside its distance from the apex by the angle of the crossing, and stands
    // off the other surface by the tolerance at that angle again.
    const double least = std::max(kRoundTip, kApart / std::min(gap, cross * cross)) * tol;
    const double straight = std::min(kStraight, kBesideGap * gap);
    const auto holds = [&](double region) {
        return std::all_of(fans.begin(), fans.end(),
                           [&](const Fan& f) { return f.bend(region) <= straight; }) &&
               std::all_of(facing.begin(), facing.end(), [&](const Facing& f) {
                   return (f.fan() != nullptr ? f.fan()->bend(region)
                                              : bendOf(other, on, region)) <= straight;
               });
    };
    // As far as the surfaces are straight: there are as many cells at every scale.
    for (double region = kOfLine * ends; region >= least; region *= 0.25) {
        if (holds(region)) {
            out.clear = region;
            break;
        }
    }
    return out;
}

}  // namespace hz::geo::intersect::detail
