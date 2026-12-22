// Surface against surface where it is hardest to be right (exact kernel, stage 4): near tangency,
// at sizes from a millimetre to a hundred metres, and from many threads at once.

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <functional>
#include <ostream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "IntersectCases.h"

namespace {

using hz::geo::Pcurve;
using hz::geo::intersect::intersect;
using hz::geo::intersect::Overlap;
using hz::geo::intersect::SurfacePoint;
using namespace hz::test;

/// How many of a result's branches and points are of each contact.
struct Count {
    std::size_t crossing = 0, touching = 0, crossed = 0, touched = 0;
    bool operator==(const Count& o) const {
        return crossing == o.crossing && touching == o.touching && crossed == o.crossed &&
               touched == o.touched;
    }
    friend std::ostream& operator<<(std::ostream& out, const Count& c) {
        return out << c.crossing << " crossing and " << c.touching << " touching branches, "
                   << c.crossed << " crossing and " << c.touched << " touching points";
    }
};

Count countOf(const SurfaceIntersection& r) {
    Count c;
    for (const Branch& b : r.branches) ++(b.contact == Contact::Crossing ? c.crossing : c.touching);
    for (const SurfacePoint& p : r.points)
        ++(p.contact == Contact::Crossing ? c.crossed : c.touched);
    return c;
}

/// Pairs of every kind, as Tasks 5 to 8 place them at random, @p size times as large.
std::vector<Case> randomPairs(unsigned seed, int each, double size) {
    Placing place(seed);
    std::vector<Case> out;
    const auto frame = [&] { return place.frame(size); };
    const auto between = [&](double lo, double hi) {
        return size * (0.5 * (lo + hi) + 0.5 * (hi - lo) * place.unit());
    };
    for (int i = 0; i < each; ++i) {
        const Face pipe = cylinder(frame(), between(0.5, 1.5), 5.0 * size);
        const Face ball = sphere(frame(), between(1.0, 2.0));
        const Face funnel = cone(frame(), size, 0.3 + 0.2 * place.unit(), -2.0 * size, 5.0 * size);
        const Face ring = torus(frame(), 2.5 * size, between(0.4, 1.0));
        const Face flat = plane(frame(), 10.0 * size);
        out.push_back({"plane with cylinder", flat, pipe});
        out.push_back({"plane with sphere", flat, ball});
        out.push_back({"plane with cone", flat, funnel});
        out.push_back({"plane with torus", flat, ring});
        out.push_back({"two spheres", ball, sphere(frame(), between(1.0, 2.0))});
        out.push_back({"two cylinders", pipe, cylinder(frame(), between(0.5, 1.5), 5.0 * size)});
        out.push_back({"cylinder with sphere", pipe, ball});
        out.push_back({"cone with torus", funnel, ring});
        const Face bumpy = bumps(place.engine(), 6, 6.0 * size, size, 0.0);
        const Vec3 through{3.0 * size, 3.0 * size, 0.3 * size * place.unit()};
        const Vec3 normal{0.3 * place.unit(), 0.3 * place.unit(), 1.0};
        out.push_back({"bumps with plane", bumpy, plane(at(through, normal), 6.0 * size)});
    }
    return out;
}

/// The bits of all a result says.
std::vector<double> bitsOf(const SurfaceIntersection& r) {
    std::vector<double> out;
    const auto vec3 = [&](const Vec3& p) { out.insert(out.end(), {p.x, p.y, p.z}); };
    const auto pcurve = [&](const Pcurve& pc) {
        out.insert(out.end(), {pc.start, pc.end, pc.standOff, pc.deviation});
        for (int i = 0; i <= 16; ++i) {
            const auto uv = pc.curve->evaluate(pc.start + (pc.end - pc.start) * i / 16.0);
            out.insert(out.end(), {uv.x, uv.y});
        }
    };
    const auto box = [&](const UvBox& b) {
        out.insert(out.end(), {b.u.min, b.u.max, b.v.min, b.v.max});
    };
    for (const Branch& b : r.branches) {
        out.insert(out.end(), {b.t0, b.t1, b.tolerance, b.closed ? 1.0 : 0.0,
                               b.contact == Contact::Crossing ? 0.0 : 1.0,
                               static_cast<double>(b.startPoint), static_cast<double>(b.endPoint)});
        for (int i = 0; i <= 16; ++i) vec3(b.curve->evaluate(b.t0 + (b.t1 - b.t0) * i / 16.0));
        pcurve(b.onA);
        pcurve(b.onB);
    }
    for (const SurfacePoint& p : r.points) {
        vec3(p.point);
        out.insert(out.end(), {p.onA.x, p.onA.y, p.onB.x, p.onB.y, p.tolerance,
                               p.contact == Contact::Crossing ? 0.0 : 1.0});
    }
    for (const Overlap& o : r.overlaps) {
        box(o.onA);
        box(o.onB);
        out.push_back(o.sameSense ? 1.0 : 0.0);
    }
    out.insert(out.end(),
               {static_cast<double>(r.branches.size()), static_cast<double>(r.points.size()),
                static_cast<double>(r.overlaps.size())});
    return out;
}

bool sameBits(const std::vector<double>& a, const std::vector<double>& b) {
    return a.size() == b.size() &&
           (a.empty() || std::memcmp(a.data(), b.data(), a.size() * sizeof(double)) == 0);
}

}  // namespace

TEST(IntersectRobust, NearTangentSweep) {
    // Through tangency from a thousand tolerances inside to as many outside, the closed form and
    // the general path say the same: one touching within a tolerance, crossings past it on the one
    // side and nothing on the other.
    const double tol = ModelTolerance{}.linear;
    const Frame f = Frame::fromAxis({0.3, -0.2, 0.5}, {0.2, -0.3, 1.0}, {1.0, 0.4, 0.1});
    const Frame turned = Frame::fromAxis(f.origin, f.z, f.x * std::cos(2.0) + f.y * std::sin(2.0));
    struct Sweep {
        std::string name;
        std::function<std::pair<Face, Face>(double)> at;  ///< the surfaces this far past tangency
        bool closedForm = true;
        /// What there is within the tolerance, and inside.
        Count touching, inside;
    };
    const std::vector<Sweep> sweeps = {
        {"a sphere with a plane",
         [&](double d) {
             return std::pair{sphere(f, 1.5), plane(at(f.origin + turned.x * (1.5 + d), turned.x))};
         },
         true,
         {0, 0, 0, 1},
         {1, 0, 0, 0}},
        {"a cylinder with a plane",
         [&](double d) {
             return std::pair{cylinder(f, 1.5),
                              plane(at(f.origin + turned.x * (1.5 + d), turned.x))};
         },
         true,
         {0, 1, 0, 0},
         {2, 0, 0, 0}},
        {"parallel cylinders",
         [&](double d) {
             Frame other = turned;
             other.origin = f.origin + turned.x * (2.5 + d);
             return std::pair{cylinder(f, 1.5), cylinder(other, 1.0)};
         },
         true,
         {0, 1, 0, 0},
         {2, 0, 0, 0}},
        {"a sphere in a cylinder",
         [&](double d) {
             return std::pair{sphere(f, 1.5 - d), cylinder(f, 1.5)};
         },
         true,
         {0, 1, 0, 0},
         {2, 0, 0, 0}},
        {"crossed cylinders",
         [&](double d) {
             return std::pair{cylinder(f, 1.5),
                              cylinder(at(f.origin + turned.x * (2.5 + d), turned.y), 1.0)};
         },
         false,
         {0, 0, 0, 1},
         {1, 0, 0, 0}},
    };
    for (const Sweep& s : sweeps) {
        SCOPED_TRACE(s.name);
        for (const double k : {-1000.0, -100.0, -10.0, -4.0, -2.0, -1.0, -0.5, 0.0, 0.5, 1.0, 2.0,
                               4.0, 10.0, 100.0, 1000.0}) {
            SCOPED_TRACE(k);
            const auto [a, b] = s.at(k * tol);
            // At the tolerance itself rounding says which.
            const bool either = std::abs(k) == 1.0;
            const Count outside;
            const Count want = std::abs(k) <= 1.0 ? s.touching : k < 0.0 ? s.inside : outside;
            const Count past = k < 0.0 ? s.inside : outside;
            const Count got = countOf(run(a, b));
            EXPECT_TRUE(got == want || (either && got == past)) << got << ", not " << want;
            if (!s.closedForm) continue;
            const SurfaceIntersection closed = intersect(a.s, a.box, b.s, b.box, ModelTolerance{});
            expectSound(closed, *a.s, a.box, *b.s, b.box, tol);
            EXPECT_EQ(countOf(closed), got);
        }
    }
}

TEST(IntersectRobust, ScalesFromAMillimetreToAHundredMetres) {
    for (const double size : {1e-3, 1e5}) {
        SCOPED_TRACE(size);
        const ModelTolerance tol = ModelTolerance::forExtent(size);
        std::size_t branches = 0;
        for (const Case& c : randomPairs(11, 6, size)) {
            SCOPED_TRACE(c.name);
            for (const bool closedForms : {true, false}) {
                Options options;
                options.closedForms = closedForms;
                const SurfaceIntersection r =
                    intersect(c.a.s, c.a.box, c.b.s, c.b.box, tol, options);
                EXPECT_EQ(r.problem, "");
                expectOnBoth(r, *c.a.s, c.a.box, *c.b.s, c.b.box, tol.linear);
                expectComplete(r, *c.a.s, c.a.box, *c.b.s, c.b.box, tol.linear,
                               c.name == "bumps with plane");
                branches += r.branches.size();
            }
        }
        EXPECT_GT(branches, 75u);
    }
}

TEST(IntersectRobust, SameInputsSameResults) {
    const std::vector<Case> pairs = randomPairs(12, 6, 1.0);
    const std::vector<Case> again = randomPairs(12, 6, 1.0);
    ASSERT_EQ(pairs.size(), again.size());
    for (std::size_t i = 0; i < pairs.size(); ++i) {
        SCOPED_TRACE(pairs[i].name);
        const Case& x = pairs[i];
        const Case& y = again[i];
        const ModelTolerance tol;
        EXPECT_TRUE(sameBits(bitsOf(intersect(x.a.s, x.a.box, x.b.s, x.b.box, tol, general())),
                             bitsOf(intersect(y.a.s, y.a.box, y.b.s, y.b.box, tol, general()))));
    }
}

TEST(IntersectRobust, ConcurrentCallsAgree) {
    // The surfaces are shared, NURBS among them: nothing is cached in them unguarded.
    std::vector<Case> pairs = randomPairs(13, 5, 1.0);
    for (std::size_t i = 0; pairs.size() < 50; ++i) {
        pairs.push_back({pairs[i].name + " as NURBS", asNurbs(pairs[i].a), asNurbs(pairs[i].b)});
    }
    const ModelTolerance tol;
    const auto all = [&] {
        std::vector<std::vector<double>> out;
        out.reserve(pairs.size());
        for (const Case& c : pairs) {
            out.push_back(bitsOf(intersect(c.a.s, c.a.box, c.b.s, c.b.box, tol, general())));
        }
        return out;
    };
    std::array<std::vector<std::vector<double>>, 8> got;
    std::vector<std::thread> threads;
    threads.reserve(got.size());
    for (auto& mine : got) threads.emplace_back([&all, &mine] { mine = all(); });
    for (std::thread& t : threads) t.join();
    const std::vector<std::vector<double>> want = all();
    for (std::size_t k = 0; k < got.size(); ++k) {
        ASSERT_EQ(got[k].size(), want.size());
        for (std::size_t i = 0; i < want.size(); ++i) {
            EXPECT_TRUE(sameBits(got[k][i], want[i])) << pairs[i].name << " on thread " << k;
        }
    }
}
