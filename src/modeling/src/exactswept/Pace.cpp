#include "Pace.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <string>
#include <utility>

#include "../ProfileCurves.h"
#include "../exactboolean/Places.h"
#include "../exactboolean/Work.h"

namespace hz::model::exact {

using math::Vec3;

namespace {

/// Where @p f, which is not above 0 at @p low nor below it at @p high, goes through 0 between them:
/// by the chord, the end that stays counting for half each time (Illinois), or halfway where that
/// is slow.
template <class F>
double rootBetween(const F& f, double low, double high) {
    double atLow = f(low), atHigh = f(high);
    if (atLow >= 0.0) return low;
    if (atHigh <= 0.0) return high;
    double width = high - low;
    for (int n = 0; n < 200; ++n) {
        double mid = (low * atHigh - high * atLow) / (atHigh - atLow);
        if (n % 4 == 3 && high - low > 0.25 * width) mid = 0.5 * (low + high);
        if (n % 4 == 3) width = high - low;
        if (!(mid > low && mid < high)) mid = 0.5 * (low + high);
        if (!(mid > low && mid < high)) break;
        const double here = f(mid);
        if (here == 0.0) return mid;
        if (here < 0.0) {
            low = mid;
            atLow = here;
            atHigh *= 0.5;
        } else {
            high = mid;
            atHigh = here;
            atLow *= 0.5;
        }
    }
    return 0.5 * (low + high);
}

Vec3 unit(const Vec3& v) {
    return v / v.length();
}

}  // namespace

Pace::Pace(const Span& span) : m_span(span), m_between(span.heights) {
    Vec3 x = span.section(0).plane().xAxis(), normal = span.section(0).way();
    std::vector<Weighted> middles, xs, normals;
    for (std::size_t k = 0; k < span.count(); ++k) {
        const LoftOutline& section = span.section(k);
        // Turned from the plane before it to this one, and no more.
        const Vec3 axis = normal.cross(section.way());
        const double cosine = normal.dot(section.way());
        if (cosine > -0.99) {
            x = x * cosine + axis.cross(x) + axis * (axis.dot(x) / (1.0 + cosine));
        }
        normal = section.way();
        x = unit(x - normal * x.dot(normal));
        middles.push_back(weighted(section.plane().localToWorld(section.centre()), 1.0));
        xs.push_back(weighted(x, 1.0));
        normals.push_back(weighted(normal, 1.0));
        m_size = std::max({m_size, section.length(),
                           pointOf(middles.back()).distanceTo(pointOf(middles.front()))});
    }
    m_middles = m_between.controls(std::move(middles));
    m_xs = m_between.controls(std::move(xs));
    m_normals = m_between.controls(std::move(normals));
    for (const Followed* one : span.guides) {
        m_starts.push_back(one->guide.lengthTo(one->at[span.first]));
        m_length += one->guide.lengthTo(one->at[span.first + span.count() - 1]) - m_starts.back();
    }
    for (std::size_t k = 0; k < span.count(); ++k) {
        State state{span.heights[k], {}};
        for (const Followed* one : span.guides) state.at.push_back(one->at[span.first + k]);
        double along = alongOf(state);
        if (k == 0) along = 0.0;
        if (k + 1 == span.count()) along = 1.0;
        m_sections.push_back(along);
        m_states.emplace(along, std::move(state));
    }
}

Slice Pace::sliceAt(double height) const {
    const Through::Counts counts = m_between.countsAt(height);
    Slice slice;
    slice.at = pointOf(counts.of(m_middles));
    const Vec3 normal = pointOf(counts.of(m_normals));
    if (!(normal.length() > 1e-3)) {
        throw Refusal{
            "its sections turn too far from one to the next for guides; it needs another between "
            "them"};
    }
    slice.normal = unit(normal);
    const Vec3 x = pointOf(counts.of(m_xs));
    slice.x = unit(x - slice.normal * x.dot(slice.normal));
    slice.y = slice.normal.cross(slice.x);
    return slice;
}

bool Pace::isParallel() const {
    const Vec3& way = m_span.section(0).way();
    for (std::size_t k = 1; k < m_span.count(); ++k) {
        if (m_span.section(k).way().cross(way).length() > 1e-12) return false;
    }
    return true;
}

double Pace::alongOf(const State& state) const {
    double sum = 0.0;
    for (std::size_t j = 0; j < state.at.size(); ++j) {
        sum += m_span.guides[j]->guide.lengthTo(state.at[j]) - m_starts[j];
    }
    return sum / m_length;
}

/// Where each guide goes through @p slice between where it is at @p low and at @p high.
std::vector<double> Pace::placesOn(const Slice& slice, const State& low, const State& high) const {
    std::vector<double> places;
    for (std::size_t j = 0; j < m_span.guides.size(); ++j) {
        const Guide& guide = m_span.guides[j]->guide;
        places.push_back(
            rootBetween([&](double at) { return (guide.at(at) - slice.at).dot(slice.normal); },
                        low.at[j], high.at[j]));
    }
    return places;
}

void Pace::refuseTurn(const std::vector<double>& low, const std::vector<double>& high) const {
    // The one that goes farthest on while the plane stands still.
    std::size_t which = 0;
    double most = -1.0;
    for (std::size_t j = 0; j < low.size(); ++j) {
        const Guide& guide = m_span.guides[j]->guide;
        const double by = guide.lengthTo(high[j]) - guide.lengthTo(low[j]);
        if (by <= most) continue;
        most = by;
        which = j;
    }
    const Guide& guide = m_span.guides[which]->guide;
    throw Refusal{guide.name() + " turns back, or runs along the sections, at " +
                  describePoint(guide.at(0.5 * (low[which] + high[which]))) +
                  "; a guide goes on from each section to the next"};
}

/// The plane @p along the guides, which is between @p low, at @p from, and @p high, at @p to: by
/// Newton's steps from where it would be if all went on evenly. None where they do not settle
/// between the two.
std::optional<Pace::State> Pace::stepTo(double along, const State& low, double from,
                                        const State& high, double to) const {
    const std::size_t count = m_span.guides.size();
    const double part = (along - from) / (to - from);
    State state{low.height + (high.height - low.height) * part, {}};
    for (std::size_t j = 0; j < count; ++j) {
        state.at.push_back(low.at[j] + (high.at[j] - low.at[j]) * part);
    }
    constexpr int kSteps = 12;
    constexpr double kThere = 1e-13;
    std::vector<double> offs(count), rises(count), climbs(count), speeds(count);
    for (int n = 0; n < kSteps; ++n) {
        // How the plane goes on, by one a little further.
        const double by = 1e-6 * (state.height < 0.5 ? 1.0 : -1.0);
        const Slice slice = sliceAt(state.height), next = sliceAt(state.height + by);
        const double near = kThere * (m_size + slice.at.length());
        double off = (along - alongOf(state)) * m_length;
        bool isThere = std::abs(off) <= near;
        double all = 0.0;
        for (std::size_t j = 0; j < count; ++j) {
            const Guide& guide = m_span.guides[j]->guide;
            const Vec3 at = guide.at(state.at[j]), rate = guide.rate(state.at[j]);
            offs[j] = (at - slice.at).dot(slice.normal);
            isThere = isThere && std::abs(offs[j]) <= near;
            climbs[j] = rate.dot(slice.normal);
            rises[j] = (offs[j] - (at - next.at).dot(next.normal)) / by;
            speeds[j] = rate.length();
            off += speeds[j] * offs[j] / climbs[j];
            all += speeds[j] * rises[j] / climbs[j];
        }
        if (isThere) return state;
        const double on = off / all;
        state.height += on;
        bool isBetween = state.height > low.height && state.height < high.height;
        for (std::size_t j = 0; j < count; ++j) {
            state.at[j] += (rises[j] * on - offs[j]) / climbs[j];
            isBetween = isBetween && state.at[j] >= low.at[j] && state.at[j] <= high.at[j];
        }
        if (!isBetween) break;
    }
    return std::nullopt;
}

const Pace::State& Pace::at(double along) {
    const auto after = m_states.lower_bound(along);
    if (after == m_states.end()) return m_states.rbegin()->second;
    if (after->first == along || after == m_states.begin()) return after->second;
    stopIfCancelled();
    const auto before = std::prev(after);
    const State &low = before->second, &high = after->second;
    if (auto found = stepTo(along, low, before->first, high, after->first)) {
        return m_states.emplace(along, *std::move(found)).first->second;
    }
    State state;
    state.height = rootBetween(
        [&](double height) {
            return alongOf({height, placesOn(sliceAt(height), low, high)}) - along;
        },
        low.height, high.height);
    const Slice slice = sliceAt(state.height);
    state.at = placesOn(slice, low, high);
    // Where one of them turns back, there is no plane that they have come so far to.
    bool isThere = std::abs(alongOf(state) - along) <= 1e-9;
    for (std::size_t j = 0; j < state.at.size() && isThere; ++j) {
        const Vec3 at = m_span.guides[j]->guide.at(state.at[j]);
        isThere = std::abs((at - slice.at).dot(slice.normal)) <= 1e-9 * m_size;
    }
    if (!isThere) refuseTurn(low.at, high.at);
    return m_states.emplace(along, std::move(state)).first->second;
}

/// The section after which @p height is.
std::size_t Pace::before(double height) const {
    std::size_t k = 0;
    while (k + 2 < m_span.count() && height >= m_span.heights[k + 1]) ++k;
    return k;
}

/// The height at which the guide @p guide goes through the plane there at the place @p place of it.
double Pace::heightAt(std::size_t guide, double place) const {
    const Followed& one = *m_span.guides[guide];
    std::size_t k = 0;
    while (k + 2 < m_span.count() && place >= one.at[m_span.first + k + 1]) ++k;
    const Vec3 at = one.guide.at(place);
    return rootBetween(
        [&](double height) {
            const Slice slice = sliceAt(height);
            return -(at - slice.at).dot(slice.normal);
        },
        m_span.heights[k], m_span.heights[k + 1]);
}

std::vector<Pace::Change> Pace::changes() {
    std::vector<Change> changes;
    const auto add = [&](double height, int smooth) {
        const std::size_t k = before(height);
        const State &low = m_states.at(m_sections[k]), &high = m_states.at(m_sections[k + 1]);
        changes.push_back({alongOf({height, placesOn(sliceAt(height), low, high)}), smooth});
    };
    for (const double knot : m_between.knots()) {
        if (knot > 0.0 && knot < 1.0) add(knot, 2);
    }
    for (std::size_t j = 0; j < m_span.guides.size(); ++j) {
        const Followed& one = *m_span.guides[j];
        const double from = one.at[m_span.first], to = one.at[m_span.first + m_span.count() - 1];
        for (const double joint : one.guide.jointsBetween(from, to)) add(heightAt(j, joint), 1);
        for (const double knot : one.guide.knotsBetween(from, to)) add(heightAt(j, knot), 2);
    }
    return changes;
}

}  // namespace hz::model::exact
