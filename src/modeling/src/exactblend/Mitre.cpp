#include "Mitre.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

#include "Through.h"
#include "horizon/math/Vec2.h"

namespace hz::model::exact {

using math::Vec2;
using math::Vec3;

namespace {

/// Steps of Newton's method to a place of the curve, and to the place of a surface beside one.
constexpr int kNewton = 30;
constexpr int kFeet = 4;
/// Places found one from another first, from which all others are.
constexpr std::size_t kLaid = 16;
/// How close the curve is fitted to those it is through, in tolerances, or where it is to be as
/// good as a search's, and how far it may be off the two surfaces.
constexpr double kClose = 0.05;
constexpr double kClosest = 1e-4;
constexpr double kOff = 0.5;
/// By how much of a tolerance the two may be off what they are fits of, and how far, as a part of
/// the way between the ends, that may move where they are taken to cross.
constexpr double kNoise = 0.05;
constexpr double kWander = 1e-3;
/// As firm as this it goes nowhere else.
constexpr double kFirmest = 1e6;
/// A step no longer than this part of a tolerance is none, and the most that one is made longer or
/// shorter by for what the last has told.
constexpr double kStill = 1e-5;
constexpr double kMost = 8.0;
/// The least that a plane across the way may stand to the surfaces, as a sine.
constexpr double kLeast = 0.1;
/// Two that stand across one another by more than this somewhere, as a sine, are not nearly one.
constexpr double kWell = 0.05;

class Mitre {
public:
    Mitre(const geo::Surface& one, const geo::Surface& other, const Vec3& from, const Vec3& to,
          const math::ModelTolerance& tolerance)
        : m_surfaces{&one, &other},
          m_from(from),
          m_to(to),
          m_far(from.distanceTo(to)),
          m_way((to - from) / m_far),
          m_tolerance(tolerance.linear),
          m_firm(kNoise * m_tolerance / (2.0 * kWander * m_far)) {}

    std::optional<Stretch> made(Traced how) {
        if (!(m_far > m_tolerance) || !lay()) return std::nullopt;
        if (how == Traced::NearlyOne && partWell()) return std::nullopt;
        if (how == Traced::Closely) return through(m_firm, kClosest);
        // What the two are off by themselves may take it to and fro more than a fit can follow: it
        // is then as good where it is expected.
        const auto along = through(m_firm, kClose);
        return along ? along : through(kFirmest, kClose);
    }

private:
    /// The place of a surface beside another.
    struct Foot {
        Vec2 uv;
        Vec3 at, normal;
    };
    struct Place {
        Vec3 at;
        std::array<Foot, 2> feet;
    };

    std::array<const geo::Surface*, 2> m_surfaces;
    Vec3 m_from, m_to;
    double m_far;
    Vec3 m_way;
    double m_tolerance;
    double m_firm;  ///< how firmly it is held where it is expected
    std::array<Place, kLaid + 1> m_laid;

    Place placeAt(const Vec3& at) const {
        Place place;
        place.at = at;
        for (const std::size_t i : {0u, 1u}) place.feet[i].uv = m_surfaces[i]->invert(at);
        return place;
    }

    /// Moves the feet of @p place to where they are nearest it.
    void stand(Place& place) const {
        for (const std::size_t i : {0u, 1u}) {
            Foot& foot = place.feet[i];
            const geo::Surface& surface = *m_surfaces[i];
            const geo::Interval u = surface.uRange();
            const geo::Interval v = surface.vRange();
            geo::SurfaceDerivatives s = surface.derivatives(foot.uv.x, foot.uv.y);
            for (int step = 0; step < kFeet; ++step) {
                const Vec3 gap = place.at - s.point;
                const double a = s.du.dot(s.du);
                const double b = s.du.dot(s.dv);
                const double c = s.dv.dot(s.dv);
                const double all = a * c - b * b;
                if (!(all > 0.0)) break;
                const double x = gap.dot(s.du);
                const double y = gap.dot(s.dv);
                foot.uv = foot.uv + Vec2((c * x - b * y) / all, (a * y - b * x) / all);
                if (!surface.periodicU()) foot.uv.x = std::clamp(foot.uv.x, u.min, u.max);
                if (!surface.periodicV()) foot.uv.y = std::clamp(foot.uv.y, v.min, v.max);
                s = surface.derivatives(foot.uv.x, foot.uv.y);
            }
            foot.at = s.point;
            foot.normal = surface.normal(foot.uv.x, foot.uv.y);
        }
        // Which way either surface faces is nothing to where they cross.
        if (place.feet[0].normal.dot(place.feet[1].normal) < 0.0) {
            place.feet[1].normal = place.feet[1].normal * -1.0;
        }
    }

    /// Takes @p place to where the two cross in the plane at @p s of the way, which is expected to
    /// be at @p expected, and as firmly as @p firm is held there.
    bool settle(Place& place, double s, const Vec3& expected, double firm) const {
        double before = 0.0,
               went = 0.0;  // the last step beside, as it was found and as it was taken
        for (int step = 0; step < kNewton; ++step) {
            stand(place);
            const Vec3& one = place.feet[0].normal;
            const Vec3& two = place.feet[1].normal;
            const double offOne = (place.at - place.feet[0].at).dot(one);
            const double offTwo = (place.at - place.feet[1].at).dot(two);
            // In that plane: away from both, and beside that.
            const Vec3 middle = (one + two) * 0.5;
            Vec3 up = middle - m_way * middle.dot(m_way);
            if (!(up.length() > kLeast)) return false;
            up = up / up.length();
            const Vec3 beside = m_way.cross(up);
            const double rise = -0.5 * (offOne + offTwo) / middle.dot(up);
            // Along both it is where the one goes over the other. By as much as they part there it
            // is told where that is, and where they do not, it is where it is expected.
            const Vec3 parts = one - two;
            const double tells = parts.dot(beside);
            const double apart = offOne - offTwo + parts.dot(up) * rise;
            const double back = (expected - place.at - up * rise).dot(beside);
            const double shift =
                (firm * firm * back - apart * tells) / (tells * tells + firm * firm);
            const double onward = s * m_far - (place.at - m_from).dot(m_way);
            // How they part changes along with the place: by as much as the last step has told.
            const double all = went / (before - shift);
            const bool isTold = all > 1.0 / kMost && all < kMost;
            before = shift;
            went = isTold ? shift * all : shift;
            const Vec3 by = up * rise + beside * went + m_way * onward;
            if (!(by.length() < m_far)) return false;
            place.at = place.at + by;
            if (by.length() <= kStill * m_tolerance) return true;
        }
        return false;
    }

    std::optional<Stretch> through(double firm, double close) const {
        bool isLost = false;
        const auto at = [&](double s) {
            if (s <= 0.0) return m_from;
            if (s >= 1.0) return m_to;
            Place place = m_laid[nearest(s)];
            const Vec3 expected = expectedAt(s);
            place.at = expected;
            isLost = isLost || !settle(place, s, expected, firm);
            return place.at;
        };
        const std::shared_ptr<const geo::NurbsCurve> curve =
            curveThrough(at, Course{0.0, 1.0, {}, {}}, close * m_tolerance);
        if (curve == nullptr || isLost) return std::nullopt;
        const double off = mostOff(*curve);
        if (off > kOff * m_tolerance) return std::nullopt;
        return Stretch{curve, 0.0, 1.0, off};
    }

    /// Whether the two stand well across one another anywhere on the way.
    bool partWell() const {
        return std::any_of(m_laid.begin(), m_laid.end(), [&](Place place) {
            stand(place);
            return place.feet[0].normal.cross(place.feet[1].normal).length() > kWell;
        });
    }

    static std::size_t nearest(double s) {
        return std::min(static_cast<std::size_t>(s * kLaid + 0.5), kLaid);
    }

    /// Lays the first places: from the end on, where the two part most, back to the start.
    bool lay() {
        m_laid[0] = placeAt(m_from);
        m_laid[kLaid] = placeAt(m_to);
        for (std::size_t k = kLaid; --k > 0;) {
            // In a bend through the last two and the start.
            const Vec3 last = m_laid[k + 1].at - m_from;
            const Vec3 before = k + 1 < kLaid ? m_laid[k + 2].at - m_from : last;
            const auto at = static_cast<double>(k);
            const Vec3 expected =
                k + 1 < kLaid ? m_from + last * (at * 2.0 / (at + 1.0)) - before * (at / (at + 2.0))
                              : m_from + last * (at / (at + 1.0));
            m_laid[k] = m_laid[k + 1];
            m_laid[k].at = expected;
            if (!settle(m_laid[k], at / kLaid, expected, m_firm)) return false;
        }
        return true;
    }

    /// Where the places laid say that the one at @p s is, as nothing but a smooth curve does.
    Vec3 expectedAt(double s) const {
        constexpr std::size_t kThrough = 4;
        Vec3 all;
        for (std::size_t i = 0; i <= kThrough; ++i) {
            const auto one = static_cast<double>(i);
            double weight = 1.0;
            for (std::size_t j = 0; j <= kThrough; ++j) {
                const auto other = static_cast<double>(j);
                if (j != i) weight *= (s * kThrough - other) / (one - other);
            }
            all = all + m_laid[i * (kLaid / kThrough)].at * weight;
        }
        return all;
    }

    double mostOff(const geo::NurbsCurve& curve) const {
        constexpr std::size_t kLooks = 4;  // between two of its knots
        double most = 0.0;
        const std::vector<double>& knots = curve.knots();
        for (std::size_t i = 0; i + 1 < knots.size(); ++i) {
            if (!(knots[i + 1] > knots[i])) continue;
            for (std::size_t j = 0; j <= kLooks; ++j) {
                const double s =
                    knots[i] + (knots[i + 1] - knots[i]) * static_cast<double>(j) / kLooks;
                Place place = m_laid[nearest(s)];
                place.at = curve.evaluate(s);
                stand(place);
                for (const Foot& foot : place.feet) {
                    most = std::max(most, foot.at.distanceTo(place.at));
                }
            }
        }
        return most;
    }
};

}  // namespace

std::optional<Stretch> mitreBetween(const geo::Surface& one, const geo::Surface& other,
                                    const math::Vec3& from, const math::Vec3& to, Traced how,
                                    const math::ModelTolerance& tolerance) {
    return Mitre(one, other, from, to, tolerance).made(how);
}

}  // namespace hz::model::exact
