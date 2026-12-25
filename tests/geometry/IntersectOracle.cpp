#include "IntersectOracle.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/geometry/surfaces/SignedDistance.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace hz::test {

namespace {

using geo::Interval;
using geo::NurbsSurface;
using geo::Pcurve;
using geo::Surface;
using geo::intersect::Branch;
using geo::intersect::Contact;
using geo::intersect::SurfaceIntersection;
using geo::intersect::UvBox;
using math::Vec2;
using math::Vec3;

constexpr int kSamples = 64;
constexpr int kIsoLines = 64;
constexpr int kAlongIso = 160;
constexpr int kBranchSamples = 400;
/// A place found farther than this from a branch is looked for on it more finely.
constexpr double kFar = 1e-7;
/// After a jump of more samples than this a projection looks for its foot afresh.
constexpr int kNearJump = 16;

double at(const Interval& r, double f) {
    return r.min + (r.max - r.min) * f;
}

double largest(const Vec3& p) {
    return std::max({std::abs(p.x), std::abs(p.y), std::abs(p.z)});
}

/// What rounding leaves of a distance between points of this size.
double rounding(const Vec3& p) {
    return 1e-13 * (1.0 + largest(p));
}

/// A surface's signed distance, a NURBS surface's by projecting from the last nearest point.
class Distance {
public:
    explicit Distance(const Surface& s) : s_(s), nurbs_(dynamic_cast<const NurbsSurface*>(&s)) {}
    void restart() { has_ = false; }
    double operator()(const Vec3& p) {
        if (nurbs_ == nullptr) return geo::signedDistance(s_, p).value();
        const std::pair<double, double> uv =
            has_ ? nurbs_->project(p, last_.x, last_.y) : nurbs_->locate(p);
        last_ = {uv.first, uv.second};
        // From a pole there is no way on: one of its tangents is nothing. The next starts afresh.
        const geo::SurfaceDerivatives d1 = s_.derivatives(last_.x, last_.y);
        has_ = std::min(d1.du.length(), d1.dv.length()) >
               1e-3 * std::max(d1.du.length(), d1.dv.length());
        const Vec3 off = p - s_.evaluate(last_.x, last_.y);
        const double d = off.length();
        return off.dot(s_.normal(last_.x, last_.y)) < 0.0 ? -d : d;
    }
    /// The distance of @p p, which is meant to be on the surface: where the search from the last
    /// foot does not come within @p most, one that stopped at a crease of it, the whole is
    /// searched.
    double ofOneOn(const Vec3& p, double most) {
        const double d = std::abs((*this)(p));
        if (d <= most || nurbs_ == nullptr) return d;
        has_ = false;
        return std::abs((*this)(p));
    }
    /// The foot of @p p on the surface.
    Vec2 foot(const Vec3& p) {
        if (nurbs_ == nullptr) return s_.invert(p);
        (*this)(p);
        return last_;
    }

private:
    const Surface& s_;
    const NurbsSurface* nurbs_;
    Vec2 last_;
    bool has_ = false;
};

/// Whether @p x, taken round its period, is in @p r, to @p slack.
bool within(double x, const Interval& r, bool periodic, double period, double slack) {
    if (periodic) x -= period * std::floor((x - r.min + slack) / period);
    return x >= r.min - slack && x <= r.max + slack;
}

double width(const Interval& r) {
    return r.max - r.min;
}

bool inBox(const Surface& s, const UvBox& box, const Vec2& uv, double tol) {
    const geo::SurfaceDerivatives d = s.derivatives(uv.x, uv.y);
    const double su = d.du.length() > 1e-9 ? tol / d.du.length() : width(box.u) + 7.0;
    const double sv = d.dv.length() > 1e-9 ? tol / d.dv.length() : 0.0;
    return within(uv.x, box.u, s.periodicU(), width(s.uRange()), su + 1e-10) &&
           within(uv.y, box.v, s.periodicV(), width(s.vRange()), sv + 1e-10);
}

/// A branch as points, for how near a place is to it.
class Course {
public:
    explicit Course(const Branch& b) : b_(b) {
        for (int i = 0; i <= kBranchSamples; ++i) {
            points_.push_back(b.curve->evaluate(param(i)));
        }
    }
    double distance(const Vec3& p) const {
        // Every sample nearer than its neighbours is a stretch the nearest point may lie in: the
        // curve may come back beside itself closer than its samples are apart. The nearest few are
        // searched by golden section.
        std::vector<std::pair<double, int>> lows;
        const auto d2 = [&](int i) {
            return (points_[static_cast<std::size_t>(i)] - p).lengthSquared();
        };
        for (int i = 0; i <= kBranchSamples; ++i) {
            const double d = d2(i);
            if ((i > 0 && d2(i - 1) < d) || (i < kBranchSamples && d2(i + 1) < d)) continue;
            lows.emplace_back(d, i);
        }
        std::sort(lows.begin(), lows.end());
        if (lows.size() > 4) lows.resize(4);
        double best = std::numeric_limits<double>::infinity();
        for (const std::pair<double, int>& low : lows) best = std::min(best, near(p, low.second));
        // Not on it, it seems. The curve may turn back between two samples, down one side of a
        // narrow dip and up the other, of which one search finds one.
        if (best > kFar * kFar) {
            for (const std::pair<double, int>& low : lows) {
                best = std::min(best, finely(p, low.second));
            }
        }
        return std::sqrt(best);
    }
    double near(const Vec3& p, int k) const {
        const double d =
            search(p, param(std::max(k - 1, 0)), param(std::min(k + 1, kBranchSamples)));
        return std::min(d, (points_[static_cast<std::size_t>(k)] - p).lengthSquared());
    }
    /// near(), every low of a sixty-fourth of the stretch searched.
    double finely(const Vec3& p, int k) const {
        const double lo = param(std::max(k - 1, 0));
        const double hi = param(std::min(k + 1, kBranchSamples));
        constexpr int n = 64;
        const auto at = [&](int i) { return lo + (hi - lo) * i / n; };
        std::array<double, n + 1> d{};
        for (int i = 0; i <= n; ++i) {
            d[static_cast<std::size_t>(i)] = (b_.curve->evaluate(at(i)) - p).lengthSquared();
        }
        double best = std::numeric_limits<double>::infinity();
        for (int i = 0; i <= n; ++i) {
            const auto j = static_cast<std::size_t>(i);
            if ((i > 0 && d[j - 1] < d[j]) || (i < n && d[j + 1] < d[j])) continue;
            best = std::min(best, search(p, at(std::max(i - 1, 0)), at(std::min(i + 1, n))));
        }
        return best;
    }
    /// The least squared distance over [@p lo, @p hi] by golden section.
    double search(const Vec3& p, double lo, double hi) const {
        const double golden = 0.5 * (std::sqrt(5.0) - 1.0);
        const auto at = [&](double t) { return (b_.curve->evaluate(t) - p).lengthSquared(); };
        double x1 = hi - golden * (hi - lo);
        double x2 = lo + golden * (hi - lo);
        double f1 = at(x1);
        double f2 = at(x2);
        for (int r = 0; r < 60 && x1 < x2; ++r) {
            if (f1 < f2) {
                hi = x2;
                x2 = x1;
                f2 = f1;
                x1 = hi - golden * (hi - lo);
                f1 = at(x1);
            } else {
                lo = x1;
                x1 = x2;
                f1 = f2;
                x2 = lo + golden * (hi - lo);
                f2 = at(x2);
            }
        }
        return std::min(f1, f2);
    }
    const std::vector<Vec3>& points() const { return points_; }
    double param(int i) const {
        return i == kBranchSamples ? b_.t1 : b_.t0 + (b_.t1 - b_.t0) * i / kBranchSamples;
    }

private:
    const Branch& b_;
    std::vector<Vec3> points_;
};

void expectPcurve(const Branch& br, const Pcurve& pc, const Surface& s, const UvBox& box,
                  const Course& course, double tol, const std::string& where) {
    ASSERT_NE(pc.curve, nullptr) << where;
    const double slack = 1e-9 * (1.0 + std::max(std::abs(box.u.min), std::abs(box.u.max)));
    for (int i = 0; i <= kSamples; ++i) {
        const double t = pc.start + (pc.end - pc.start) * i / kSamples;
        const Vec2 uv = pc.curve->evaluate(t);
        const geo::SurfaceDerivatives d = s.derivatives(uv.x, uv.y);
        const double mu = d.du.length() > 1e-12 ? tol / d.du.length() : 1e300;
        const double mv = d.dv.length() > 1e-12 ? tol / d.dv.length() : 1e300;
        EXPECT_GE(uv.x, box.u.min - mu - slack) << where << " at " << t;
        EXPECT_LE(uv.x, box.u.max + mu + slack) << where << " at " << t;
        EXPECT_GE(uv.y, box.v.min - mv - slack) << where << " at " << t;
        EXPECT_LE(uv.y, box.v.max + mv + slack) << where << " at " << t;
        EXPECT_LE(course.distance(d.point), br.tolerance + 1e-3 * tol + rounding(d.point))
            << where << " at " << t;
    }
    const Vec2 a = pc.curve->evaluate(pc.start);
    const Vec2 b = pc.curve->evaluate(pc.end);
    EXPECT_LE((s.evaluate(a.x, a.y) - br.curve->evaluate(br.t0)).length(), tol * 1.01) << where;
    EXPECT_LE((s.evaluate(b.x, b.y) - br.curve->evaluate(br.t1)).length(), tol * 1.01) << where;
}

/// Whether @p p is joined to @p to by a stretch of @p s that stays within the tolerance of
/// @p other: both are in one touching region.
bool sameRegion(const Surface& s, const Surface& other, const Vec3& p, const Vec3& to, double tol) {
    Distance onS(s);
    Distance off(other);
    for (int i = 0; i <= 32; ++i) {
        const Vec3 q = p + (to - p) * (i / 32.0);
        const Vec2 uv = onS.foot(q);
        const Vec3 r = s.evaluate(uv.x, uv.y);
        if (std::abs(off(r)) > 1.01 * tol + rounding(r)) return false;
    }
    return true;
}

}  // namespace

double distanceTo(const Surface& s, const Vec3& p) {
    return std::abs(Distance(s)(p));
}

double distanceTo(const Branch& b, const Vec3& p) {
    return Course(b).distance(p);
}

double lengthOf(const Branch& b) {
    const Course c(b);
    double sum = 0.0;
    for (std::size_t i = 1; i < c.points().size(); ++i) {
        sum += (c.points()[i] - c.points()[i - 1]).length();
    }
    return sum;
}

double hausdorff(const Branch& a, const Branch& b) {
    const Course ca(a);
    const Course cb(b);
    double most = 0.0;
    for (std::size_t i = 0; i < ca.points().size(); i += 4) {
        most = std::max({most, cb.distance(ca.points()[i]), ca.distance(cb.points()[i])});
    }
    return most;
}

void expectOnBoth(const SurfaceIntersection& r, const Surface& a, const UvBox& boxA,
                  const Surface& b, const UvBox& boxB, double tol) {
    for (std::size_t k = 0; k < r.branches.size(); ++k) {
        const Branch& br = r.branches[k];
        const std::string where = "branch " + std::to_string(k);
        ASSERT_NE(br.curve, nullptr) << where;
        EXPECT_LT(br.t0, br.t1) << where;
        EXPECT_LE(br.tolerance, tol * (1.0 + 1e-6) + rounding(br.curve->evaluate(br.t0))) << where;
        Distance da(a);
        Distance db(b);
        for (int i = 0; i <= kSamples; ++i) {
            const double t = br.t0 + (br.t1 - br.t0) * i / kSamples;
            const Vec3 p = br.curve->evaluate(t);
            const double most = br.tolerance + 1e-3 * tol + rounding(p);
            EXPECT_LE(da.ofOneOn(p, most), most) << where << " off A at t = " << t;
            EXPECT_LE(db.ofOneOn(p, most), most) << where << " off B at t = " << t;
        }
        const Course course(br);
        expectPcurve(br, br.onA, a, boxA, course, tol, where + "'s pcurve on A");
        expectPcurve(br, br.onB, b, boxB, course, tol, where + "'s pcurve on B");
        const Vec3 start = br.curve->evaluate(br.t0);
        const Vec3 end = br.curve->evaluate(br.t1);
        if (br.closed) {
            EXPECT_LE((start - end).length(), tol) << where << " is not closed";
        }
        // It has a direction at each end.
        for (const double t : {br.t0, br.t1}) {
            EXPECT_GT(br.curve->derivatives(t).d1.length() * (br.t1 - br.t0),
                      1e-3 * (br.curve->evaluate(0.5 * (br.t0 + br.t1)) - start).length())
                << where << " stands still at t = " << t;
        }
        for (const auto& [index, p] :
             {std::pair<int, Vec3>{br.startPoint, start}, std::pair<int, Vec3>{br.endPoint, end}}) {
            if (index < 0) continue;
            ASSERT_LT(static_cast<std::size_t>(index), r.points.size()) << where;
            EXPECT_LE((r.points[static_cast<std::size_t>(index)].point - p).length(), rounding(p))
                << where << " does not end at its point";
        }
    }
    // No stretch is there twice, as two branches or as part of a longer one. (Two may touch at a
    // place: not at two.)
    for (std::size_t k = 0; k < r.branches.size(); ++k) {
        const Branch& br = r.branches[k];
        for (std::size_t j = 0; j < r.branches.size(); ++j) {
            const Branch& other = r.branches[j];
            if (j == k || other.contact != br.contact) continue;
            const Course course(other);
            const double least = br.tolerance + other.tolerance;
            EXPECT_FALSE(
                course.distance(br.curve->evaluate(br.t0 + 0.4 * (br.t1 - br.t0))) <= least &&
                course.distance(br.curve->evaluate(br.t0 + 0.5 * (br.t1 - br.t0))) <= least)
                << "branch " << k << " runs along branch " << j;
        }
    }
    for (std::size_t k = 0; k < r.points.size(); ++k) {
        const auto& p = r.points[k];
        const std::string where = "point " + std::to_string(k);
        const double most = p.tolerance + rounding(p.point);
        EXPECT_LE(p.tolerance, tol * (1.0 + 1e-6) + rounding(p.point)) << where;
        EXPECT_LE(distanceTo(a, p.point), most) << where;
        EXPECT_LE(distanceTo(b, p.point), most) << where;
        EXPECT_LE((a.evaluate(p.onA.x, p.onA.y) - p.point).length(), most) << where;
        EXPECT_LE((b.evaluate(p.onB.x, p.onB.y) - p.point).length(), most) << where;
        EXPECT_TRUE(inBox(a, boxA, p.onA, tol)) << where;
        EXPECT_TRUE(inBox(b, boxB, p.onB, tol)) << where;
    }
}

int expectComplete(const SurfaceIntersection& r, const Surface& a, const UvBox& boxA,
                   const Surface& b, const UvBox& boxB, double tol, bool onAOnly) {
    std::vector<Course> courses;
    courses.reserve(r.branches.size());
    for (const Branch& br : r.branches) courses.emplace_back(br);
    int witnesses = 0;
    int missed = 0;
    std::string first;

    const auto explained = [&](const Surface& s, const Surface& other, const Vec3& w,
                               const Vec2& uvA, const Vec2& uvB) {
        for (const Course& c : courses) {
            if (c.distance(w) <= 10.0 * tol) return true;
        }
        for (const auto& p : r.points) {
            if ((p.point - w).length() <= 10.0 * tol) return true;
            if (p.contact == Contact::Touching && sameRegion(s, other, w, p.point, tol))
                return true;
        }
        // Where the surfaces cross at a small angle a curve within the tolerance of both is as much
        // farther aside as the angle's sine is under one.
        for (std::size_t k = 0; k < r.branches.size(); ++k) {
            const auto& pts = courses[k].points();
            const auto near =
                std::min_element(pts.begin(), pts.end(), [&](const Vec3& x, const Vec3& y) {
                    return (x - w).lengthSquared() < (y - w).lengthSquared();
                });
            if (sameRegion(s, other, w, *near, tol)) return true;
        }
        for (const auto& o : r.overlaps) {
            if (inBox(a, o.onA, uvA, 10.0 * tol) && inBox(b, o.onB, uvB, 10.0 * tol)) return true;
        }
        return false;
    };

    const auto look = [&](const Surface& s, const UvBox& box, const Surface& other,
                          const UvBox& otherBox, bool swapped) {
        for (const bool alongV : {false, true}) {
            for (int i = 0; i < kIsoLines; ++i) {
                const double fixed = at(alongV ? box.u : box.v, (i + 0.5) / kIsoLines);
                const Interval& run = alongV ? box.v : box.u;
                const auto uvAt = [&](double t) {
                    return alongV ? Vec2{fixed, t} : Vec2{t, fixed};
                };
                Distance d(other);
                const auto value = [&](double t) {
                    const Vec2 uv = uvAt(t);
                    return d(s.evaluate(uv.x, uv.y));
                };
                // The distance changes by no more than the point moves, so the samples nearer to
                // the last than its distance are on its side: they need no projection.
                std::vector<Vec3> line;
                for (int k = 0; k <= kAlongIso; ++k) {
                    const Vec2 uv = uvAt(at(run, static_cast<double>(k) / kAlongIso));
                    line.push_back(s.evaluate(uv.x, uv.y));
                }
                const auto& points = line;
                double f0 = d(points[0]);
                int last = 0;
                for (int k = 1; k <= kAlongIso; ++k) {
                    const auto here = static_cast<std::size_t>(k);
                    if ((points[here] - points[static_cast<std::size_t>(last)]).length() <
                        0.9 * std::abs(f0)) {
                        continue;
                    }
                    const double t0 = at(run, static_cast<double>(k - 1) / kAlongIso);
                    const double t1 = at(run, static_cast<double>(k) / kAlongIso);
                    if (k - last > kNearJump) d.restart();
                    const double f1 = d(points[here]);
                    last = k;
                    if ((f0 < 0.0) != (f1 < 0.0) && f0 != 0.0 && f1 != 0.0) {
                        double lo = t0;
                        double hi = t1;
                        const bool negative = f0 < 0.0;
                        // The secant's root where it halves the bracket's values, the middle where
                        // it does not.
                        double flo = value(lo);
                        double fhi = f1;
                        if (flo == 0.0 || (flo < 0.0) != negative) flo = -f1;
                        for (int n = 0; n < 100; ++n) {
                            double mid = lo + (hi - lo) * (flo / (flo - fhi));
                            if (n % 3 == 2 || !(mid > lo && mid < hi)) mid = 0.5 * (lo + hi);
                            if (mid <= lo || mid >= hi) break;
                            const double f = value(mid);
                            if ((f < 0.0) == negative) {
                                lo = mid;
                                flo = f;
                            } else {
                                hi = mid;
                                fhi = f;
                            }
                            if (std::abs(f) <= 1e-13) {
                                lo = mid;
                                break;
                            }
                        }
                        const Vec2 uv = uvAt(lo);
                        const Vec3 w = s.evaluate(uv.x, uv.y);
                        const double left = std::abs(d(w));
                        const Vec2 there = d.foot(w);
                        // A cone's distance changes sign without passing zero, midway between its
                        // nappes; a place outside the other's box is no witness.
                        if (left <= 1e-9 * (1.0 + largest(w)) &&
                            inBox(other, otherBox, there, 0.0)) {
                            ++witnesses;
                            if (!explained(s, other, w, swapped ? there : uv,
                                           swapped ? uv : there)) {
                                if (missed == 0) {
                                    first = "(" + std::to_string(w.x) + ", " + std::to_string(w.y) +
                                            ", " + std::to_string(w.z) + ") on " +
                                            (swapped ? "B" : "A") +
                                            " at u = " + std::to_string(uv.x) +
                                            ", v = " + std::to_string(uv.y);
                                }
                                ++missed;
                            }
                        }
                    }
                    f0 = f1;
                }
            }
        }
    };
    look(a, boxA, b, boxB, false);
    if (!onAOnly) look(b, boxB, a, boxA, true);
    EXPECT_EQ(missed, 0) << "of " << witnesses << " places where the surfaces cross, the first "
                         << first;
    return witnesses;
}

void expectSound(const SurfaceIntersection& r, const Surface& a, const UvBox& boxA,
                 const Surface& b, const UvBox& boxB, double tol) {
    EXPECT_TRUE(r.problem.empty()) << r.problem;
    expectOnBoth(r, a, boxA, b, boxB, tol);
    expectComplete(r, a, boxA, b, boxB, tol);
}

}  // namespace hz::test
