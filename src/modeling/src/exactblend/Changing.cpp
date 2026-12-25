#include "Changing.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace hz::model::exact {

using math::Vec3;

namespace {

/// How far a stop is from the straight between its neighbours, as a part of the size, that is none.
constexpr double kStraight = 1e-12;
/// How well a piece's length is known, as a part of the whole, and how often it is halved for that.
constexpr double kLength = 1e-13;
constexpr int kHalvings = 12;
/// Steps of Newton's method, and the part of the edge that a step is none at.
constexpr int kNewton = 40;
constexpr double kNoStep = 1e-15;

/// The places and weights of Gauss and Legendre's rule with eight, on -1 to 1: one side of it.
constexpr std::array<double, 4> kPlace = {0.1834346424956498, 0.5255324099163290,
                                          0.7966664774136267, 0.9602898564975363};
constexpr std::array<double, 4> kWeight = {0.3626837833783620, 0.3137066458778873,
                                           0.2223810344533745, 0.1012285362903763};

}  // namespace

Stops turned(const Stops& stops) {
    Stops back;
    back.reserve(stops.size());
    for (auto stop = stops.rbegin(); stop != stops.rend(); ++stop) {
        back.push_back({1.0 - stop->at, stop->share});
    }
    return back;
}

std::vector<Part> partsOf(const Stops& stops) {
    if (stops.empty()) return {Part{}};
    std::vector<Part> parts;
    std::size_t from = 0;
    for (std::size_t to = 1; to < stops.size(); ++to) {
        const Stop& a = stops[from];
        const auto isOn = [&](const Stop& stop, const Stop& b) {
            const double f = (stop.at - a.at) / (b.at - a.at);
            return std::abs(a.share + f * (b.share - a.share) - stop.share) <= kStraight;
        };
        const bool goesOn =
            to + 1 < stops.size() &&
            std::all_of(stops.begin() + static_cast<std::ptrdiff_t>(from) + 1,
                        stops.begin() + static_cast<std::ptrdiff_t>(to) + 1,
                        [&](const Stop& stop) { return isOn(stop, stops[to + 1]); });
        if (goesOn) continue;
        const bool even = std::abs(stops[to].share - a.share) <= kStraight;
        parts.push_back({{a.at, stops[to].at}, {a.share, even ? a.share : stops[to].share}});
        from = to;
    }
    return parts;
}

Measured::Measured(const topo::HalfEdge& along) : m_curve(along.edge->exactCurve) {
    const topo::Edge& edge = *along.edge;
    const bool own = edge.halfEdge == &along;
    m_from = own ? edge.curveStart : edge.curveEnd;
    m_to = own ? edge.curveEnd : edge.curveStart;
    m_even = m_curve->kind() == geo::CurveKind::Line || m_curve->kind() == geo::CurveKind::Circle;
    if (m_even) {
        const double length = std::abs(m_to - m_from) * m_curve->derivatives(m_from).d1.length();
        m_panels.push_back({m_from, m_to, 0.0, length});
        return;
    }
    const double length = between(m_from, m_to);
    add(m_from, m_to, length, kLength * length, kHalvings);
}

double Measured::between(double from, double to) const {
    const double middle = 0.5 * (from + to);
    const double half = 0.5 * (to - from);
    double sum = 0.0;
    for (std::size_t k = 0; k < kPlace.size(); ++k) {
        for (const double side : {-1.0, 1.0}) {
            sum += kWeight[k] * m_curve->derivatives(middle + side * half * kPlace[k]).d1.length();
        }
    }
    return sum * std::abs(half);
}

void Measured::add(double from, double to, double length, double within, int halvings) {
    const double middle = 0.5 * (from + to);
    const double one = between(from, middle);
    const double two = between(middle, to);
    if (halvings > 0 && !(std::abs(one + two - length) <= within)) {
        add(from, middle, one, within, halvings - 1);
        add(middle, to, two, within, halvings - 1);
        return;
    }
    const double before = m_panels.empty() ? 0.0 : m_panels.back().until;
    m_panels.push_back({from, to, before, before + length});
}

double Measured::parameterAt(double part) const {
    if (part <= 0.0) return m_from;
    if (part >= 1.0) return m_to;
    const double far = part * length();
    const Panel& panel = *std::find_if(m_panels.begin(), m_panels.end() - 1,
                                       [&](const Panel& each) { return each.until >= far; });
    const double all = panel.until - panel.before;
    double t = panel.from + (panel.to - panel.from) * ((far - panel.before) / all);
    if (m_even) return t;
    const double sense = panel.to < panel.from ? -1.0 : 1.0;
    for (int i = 0; i < kNewton; ++i) {
        const double by = (far - panel.before - between(panel.from, t)) /
                          m_curve->derivatives(t).d1.length() * sense;
        const double next =
            std::clamp(t + by, std::min(panel.from, panel.to), std::max(panel.from, panel.to));
        if (std::abs(next - t) <= kNoStep * std::abs(m_to - m_from)) return next;
        t = next;
    }
    return t;
}

double Measured::reachedAt(const Vec3& point, double& t) const {
    const double sense = m_to < m_from ? -1.0 : 1.0;
    const double least = std::min(m_from, m_to);
    const double most = std::max(m_from, m_to);
    for (int i = 0; i < kNewton; ++i) {
        const geo::CurveDerivatives d = m_curve->derivatives(t);
        const double next =
            std::clamp(t + (point - d.point).dot(d.d1) / d.d1.lengthSquared(), least, most);
        const double by = std::abs(next - t);
        t = next;
        if (by <= kNoStep * (most - least)) break;
    }
    // At an end what is past it is straight on.
    if (t == least || t == most) {
        const geo::CurveDerivatives d = m_curve->derivatives(t);
        const double past = (point - d.point).dot(d.d1.normalized()) * sense;
        const bool atEnd = t == m_to;
        if (atEnd ? past > 0.0 : past < 0.0) return (atEnd ? length() : 0.0) + past;
    }
    const auto panel = std::find_if(m_panels.begin(), m_panels.end() - 1, [&](const Panel& each) {
        return (each.to - t) * sense >= 0.0;
    });
    return panel->before + between(panel->from, t);
}

}  // namespace hz::model::exact
