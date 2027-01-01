#include "Guides.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <limits>
#include <optional>
#include <sstream>
#include <utility>

#include "../Gauss.h"
#include "../ProfileCurves.h"
#include "../exactboolean/Places.h"

namespace hz::model::exact {

using math::Vec2;
using math::Vec3;

namespace {

std::string number(double value) {
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out.precision(6);
    out << value;
    return out.str();
}

/// The parts from 0 to 1 of @p curve at whose ends it is less smooth than between them.
std::vector<double> partsOf(const PathCurve& curve) {
    std::vector<double> parts{0.0};
    if (curve.kind == PathCurve::Kind::Spline) {
        const double from = curve.enters, by = curve.leaves - curve.enters;
        for (const double knot : curve.spline->knots()) {
            const double part = (knot - from) / by;
            if (part > 1e-12 && part < 1.0 - 1e-12) parts.push_back(part);
        }
        std::sort(parts.begin(), parts.end());
        parts.erase(std::unique(parts.begin(), parts.end()), parts.end());
    }
    parts.push_back(1.0);
    return parts;
}

/// How fast @p curve, a spline, goes there as its part from 0 to 1 does.
double speedOf(const PathCurve& curve, double part) {
    const double by = curve.leaves - curve.enters;
    return curve.spline->derivative(curve.enters + by * part).length() * std::abs(by);
}

double lengthBetween(const PathCurve& curve, double from, double to) {
    double sum = 0.0;
    gaussBetween(from, to, [&](double at, double counts) { sum += counts * speedOf(curve, at); });
    return sum;
}

}  // namespace

Guide::Guide(Path path, const draft::SketchPlane& plane, std::string name)
    : m_path(std::move(path)), m_plane(plane), m_name(std::move(name)), m_starts{0.0} {
    for (const PathCurve& curve : m_path.curves) {
        Lengths lengths{{0.0}, {0.0}};
        if (curve.kind == PathCurve::Kind::Spline) {
            const std::vector<double> parts = partsOf(curve);
            for (std::size_t i = 1; i < parts.size(); ++i) {
                constexpr int kEach = 4;
                for (int n = 1; n <= kEach; ++n) {
                    const double to = parts[i - 1] + (parts[i] - parts[i - 1]) * n / kEach;
                    lengths.upTo.push_back(lengths.upTo.back() +
                                           lengthBetween(curve, lengths.at.back(), to));
                    lengths.at.push_back(to);
                }
            }
        } else {
            lengths.at.push_back(1.0);
            lengths.upTo.push_back(curve.length());
        }
        m_starts.push_back(m_starts.back() + lengths.upTo.back());
        m_lengths.push_back(std::move(lengths));
    }
}

std::size_t Guide::curveAt(double place) const {
    const double whole = std::floor(std::clamp(place, 0.0, places()));
    return std::min(static_cast<std::size_t>(whole), m_path.curves.size() - 1);
}

Vec3 Guide::at(double place) const {
    const std::size_t i = curveAt(place);
    const double part = std::clamp(place - static_cast<double>(i), 0.0, 1.0);
    const PathCurve& curve = m_path.curves[i];
    if (part == 0.0) return m_plane.localToWorld(curve.from);
    if (part == 1.0) return m_plane.localToWorld(curve.to);
    return m_plane.localToWorld(curve.at(part));
}

Vec3 Guide::way(double place) const {
    const std::size_t i = curveAt(place);
    const double part = std::clamp(place - static_cast<double>(i), 0.0, 1.0);
    Vec2 way = m_path.curves[i].way(part);
    // A spline that starts or ends at a stop has a way beside that.
    if (way.length() == 0.0) way = m_path.curves[i].way(part < 0.5 ? part + 1e-6 : part - 1e-6);
    return m_plane.xAxis() * way.x + m_plane.yAxis() * way.y;
}

Vec3 Guide::wayTo(double place) const {
    const std::size_t i = curveAt(place);
    if (i == 0 || place != static_cast<double>(i)) return way(place);
    Vec2 way = m_path.curves[i - 1].way(1.0);
    if (way.length() == 0.0) way = m_path.curves[i - 1].way(1.0 - 1e-6);
    return m_plane.xAxis() * way.x + m_plane.yAxis() * way.y;
}

Vec3 Guide::rate(double place) const {
    const std::size_t i = curveAt(place);
    const double part = std::clamp(place - static_cast<double>(i), 0.0, 1.0);
    const PathCurve& curve = m_path.curves[i];
    const Vec2 way = curve.way(part);
    const double speed =
        curve.kind == PathCurve::Kind::Spline ? speedOf(curve, part) : m_lengths[i].upTo.back();
    return (m_plane.xAxis() * way.x + m_plane.yAxis() * way.y) * speed;
}

double Guide::lengthTo(double place) const {
    const std::size_t i = curveAt(place);
    const double part = std::clamp(place - static_cast<double>(i), 0.0, 1.0);
    const PathCurve& curve = m_path.curves[i];
    const Lengths& lengths = m_lengths[i];
    if (part == 1.0) return m_starts[i + 1];
    if (curve.kind != PathCurve::Kind::Spline) return m_starts[i] + lengths.upTo.back() * part;
    const auto after = std::upper_bound(lengths.at.begin(), lengths.at.end(), part);
    const auto k = static_cast<std::size_t>(std::distance(lengths.at.begin(), after)) - 1;
    return m_starts[i] + lengths.upTo[k] + lengthBetween(curve, lengths.at[k], part);
}

std::vector<double> Guide::jointsBetween(double from, double to) const {
    std::vector<double> joints;
    for (std::size_t i = 1; i < m_path.curves.size(); ++i) {
        const auto joint = static_cast<double>(i);
        if (joint > from && joint < to) joints.push_back(joint);
    }
    return joints;
}

std::vector<double> Guide::knotsBetween(double from, double to) const {
    std::vector<double> knots;
    for (std::size_t i = 0; i < m_path.curves.size(); ++i) {
        const std::vector<double> parts = partsOf(m_path.curves[i]);
        for (std::size_t k = 1; k + 1 < parts.size(); ++k) {
            const double knot = static_cast<double>(i) + parts[k];
            if (knot > from && knot < to) knots.push_back(knot);
        }
    }
    return knots;
}

std::vector<double> Guide::sampled() const {
    std::vector<double> places{0.0};
    for (std::size_t i = 0; i < m_path.curves.size(); ++i) {
        const PathCurve& curve = m_path.curves[i];
        const std::vector<double> parts = partsOf(curve);
        const int each = curve.kind == PathCurve::Kind::Line  ? 1
                         : curve.kind == PathCurve::Kind::Arc ? 32
                                                              : 8;
        for (std::size_t k = 1; k < parts.size(); ++k) {
            for (int n = 1; n <= each; ++n) {
                places.push_back(static_cast<double>(i) + parts[k - 1] +
                                 (parts[k] - parts[k - 1]) * n / each);
            }
        }
    }
    return places;
}

std::vector<double> Guide::placesOn(const Vec3& on, const Vec3& normal, double near) const {
    const auto off = [&](double place) { return (at(place) - on).dot(normal); };
    const std::vector<double> places = sampled();
    std::vector<double> offs;
    offs.reserve(places.size());
    for (const double place : places) offs.push_back(off(place));
    const std::size_t last = places.size() - 1;
    std::vector<double> found;
    for (std::size_t i = 0; i <= last; ++i) {
        if (i > 0 && offs[i - 1] * offs[i] < 0.0) {
            double low = places[i - 1], high = places[i];
            const bool isUp = offs[i] > 0.0;
            for (int n = 0; n < 100 && low < high; ++n) {
                const double mid = 0.5 * (low + high);
                if (mid <= low || mid >= high) break;
                ((off(mid) < 0.0) == isUp ? low : high) = mid;
            }
            found.push_back(low);
            continue;
        }
        if (std::abs(offs[i]) <= near) found.push_back(places[i]);
        // Where it comes nearest and turns back, by thirds.
        if (i == 0 || i == last || std::abs(offs[i]) > std::abs(offs[i - 1]) ||
            std::abs(offs[i]) > std::abs(offs[i + 1]) || offs[i] * offs[i + 1] < 0.0) {
            continue;
        }
        double low = places[i - 1], high = places[i + 1];
        while (high - low > 1e-9) {
            const double third = (high - low) / 3.0;
            if (std::abs(off(low + third)) < std::abs(off(high - third))) {
                high -= third;
            } else {
                low += third;
            }
        }
        if (std::abs(off(low)) <= near) found.push_back(low);
    }
    std::sort(found.begin(), found.end());
    return found;
}

std::vector<double> Guide::placesAt(const Vec3& point, double near) const {
    const std::vector<double> places = sampled();
    const auto by = [&](double place) { return at(place).distanceTo(point); };
    // How far it still has to go to where it is nearest, along itself.
    const auto ahead = [&](double place, bool isBefore) {
        return (point - at(place)).dot(isBefore ? wayTo(place) : way(place));
    };
    // Of two that are one place, that where one curve of it meets the next.
    const auto isJoint = [](double place) { return place == std::floor(place); };
    std::vector<double> found;
    const auto offer = [&](double place) {
        if (by(place) > near) return;
        if (found.empty() || lengthTo(place) - lengthTo(found.back()) > 4.0 * near) {
            found.push_back(place);
        } else if (std::isfinite(near) && isJoint(place) != isJoint(found.back())) {
            if (isJoint(place)) found.back() = place;
        } else if (by(place) < by(found.back())) {
            found.back() = place;
        }
    };
    offer(places.front());
    for (std::size_t i = 1; i < places.size(); ++i) {
        double low = places[i - 1], high = places[i];
        if (ahead(low, false) > 0.0 && ahead(high, true) < 0.0) {
            for (int n = 0; n < 100; ++n) {
                const double mid = 0.5 * (low + high);
                if (mid <= low || mid >= high) break;
                (ahead(mid, false) > 0.0 ? low : high) = mid;
            }
            offer(low);
        }
        offer(places[i]);
    }
    return found;
}

Guide Guide::back() const {
    Path path;
    path.isClosed = m_path.isClosed;
    for (auto curve = m_path.curves.rbegin(); curve != m_path.curves.rend(); ++curve) {
        path.curves.push_back(curve->back());
    }
    return {std::move(path), m_plane, m_name};
}

std::vector<Guide> guidesOf(const std::vector<std::shared_ptr<draft::DraftEntity>>& given,
                            const draft::SketchPlane& plane, const std::string& name) {
    std::vector<Path> paths = readPaths(given, {name, "a guide runs along"});
    std::vector<Guide> guides;
    for (std::size_t k = 0; k < paths.size(); ++k) {
        const std::string called =
            paths.size() > 1 ? name + " (curve " + std::to_string(k + 1) + ")" : name;
        if (paths[k].isClosed) {
            throw Refusal{called + " is closed; a guide runs from the first section to the last"};
        }
        guides.emplace_back(std::move(paths[k]), plane, called);
    }
    return guides;
}

namespace {

/// A place where a guide touches a section.
struct Touch {
    double at = 0.0;     ///< of the guide
    double place = 0.0;  ///< of the section
};

/// Where @p guide touches @p section, to within @p near, in order along it. Refuses one that does
/// not, with where it misses.
std::vector<Touch> touchesOf(const Guide& guide, const LoftOutline& section, double near) {
    const draft::SketchPlane& plane = section.plane();
    std::vector<Touch> touches;
    double least = std::numeric_limits<double>::infinity();
    Vec3 missed;
    for (const double at : guide.placesOn(plane.origin(), plane.normal(), near)) {
        const Vec3 there = guide.at(at);
        const Vec2 flat = plane.worldToLocal(there);
        Touch touch{at, section.nearestTo(flat)};
        for (std::size_t i = 0; i < section.corners().size(); ++i) {
            if (section.loop().curves[i].start.distanceTo(flat) <= near) {
                touch.place = section.starts()[i];
            }
        }
        const double by = plane.localToWorld(section.at(touch.place)).distanceTo(there);
        if (by < least) {
            least = by;
            missed = there;
        }
        if (by > near) continue;
        // Of two that are one place, that where one curve of it meets the next.
        const auto isJoint = [](double place) { return place == std::floor(place); };
        if (!touches.empty() &&
            guide.lengthTo(at) - guide.lengthTo(touches.back().at) <= 2.0 * near) {
            if (isJoint(at) && !isJoint(touches.back().at)) touches.back() = touch;
            continue;
        }
        touches.push_back(touch);
    }
    if (!touches.empty()) return touches;
    if (!std::isfinite(least)) {
        throw Refusal{guide.name() + " does not come to the plane of " + section.name() +
                      "; a guide touches the outline of every section"};
    }
    throw Refusal{guide.name() + " misses " + section.name() + " by " + number(least) + ", at " +
                  describePoint(missed) + "; a guide touches the outline of every section"};
}

/// The same of a section that is a point.
std::vector<Touch> touchesOfPoint(const Guide& guide, const LoftOutline& section, double near) {
    const Vec3 point = section.placeAt(0.0);
    std::vector<Touch> touches;
    for (const double at : guide.placesAt(point, near)) touches.push_back({at, 0.0});
    if (!touches.empty()) return touches;
    double nearest = 0.0, least = std::numeric_limits<double>::infinity();
    for (const double at : guide.placesAt(point, least)) {
        const double by = guide.at(at).distanceTo(point);
        if (by >= least) continue;
        least = by;
        nearest = at;
    }
    throw Refusal{guide.name() + " misses " + section.name() + ", " + describePoint(point) +
                  ", by " + number(least) + ", at " + describePoint(guide.at(nearest)) +
                  "; a guide goes through it"};
}

}  // namespace

std::vector<Followed> followedThrough(const Guide& guide, const std::vector<LoftOutline>& sections,
                                      double near) {
    const bool hasPoint = sections.front().isPoint() || sections.back().isPoint();
    std::vector<std::vector<Touch>> touches;
    touches.reserve(sections.size());
    for (const LoftOutline& section : sections) {
        touches.push_back(section.isPoint() ? touchesOfPoint(guide, section, near)
                                            : touchesOf(guide, section, near));
    }
    // From each place where it touches the first on to the next that it touches each time, either
    // way along it: the shortest that comes to the last.
    struct Run {
        std::vector<Touch> through;
        double length = std::numeric_limits<double>::infinity();
        bool isBack = false;
    };
    const auto runOf = [&](bool isBack) {
        const double sense = isBack ? -1.0 : 1.0;
        Run best;
        best.isBack = isBack;
        for (const Touch& start : touches.front()) {
            std::vector<Touch> run{start};
            for (std::size_t k = 1; k < sections.size(); ++k) {
                std::optional<Touch> next;
                for (const Touch& touch : touches[k]) {
                    if (!((touch.at - run.back().at) * sense > 0.0)) continue;
                    if (!next || (next->at - touch.at) * sense > 0.0) next = touch;
                }
                if (!next) break;
                run.push_back(*next);
            }
            if (run.size() < sections.size()) continue;
            const double length =
                std::abs(guide.lengthTo(run.back().at) - guide.lengthTo(run.front().at));
            if (length >= best.length) continue;
            best.length = length;
            best.through = std::move(run);
        }
        return best;
    };
    std::vector<Run> runs;
    for (const bool isBack : {false, true}) {
        Run run = runOf(isBack);
        if (run.through.empty()) continue;
        // To a point it comes from each side; from section to section, the shorter way.
        if (runs.empty() || hasPoint) {
            runs.push_back(std::move(run));
        } else if (run.length < runs.front().length) {
            runs.front() = std::move(run);
        }
    }
    if (runs.empty()) {
        throw Refusal{guide.name() + " does not come to the sections in their order"};
    }
    const double all = guide.places();
    std::vector<Followed> followed;
    for (const Run& run : runs) {
        Followed one{run.isBack ? guide.back() : guide, {}, {}};
        for (const Touch& touch : run.through) {
            one.at.push_back(run.isBack ? all - touch.at : touch.at);
            one.places.push_back(touch.place);
        }
        // What goes with a place of a point is that place of the section next to it.
        if (sections.back().isPoint()) one.places.back() = one.places[one.places.size() - 2];
        if (sections.front().isPoint()) one.places.front() = one.places[1];
        followed.push_back(std::move(one));
    }
    return followed;
}

void keepGuidesApart(const std::vector<Followed>& guides, const std::vector<LoftOutline>& sections,
                     double near) {
    for (std::size_t k = 0; k < sections.size(); ++k) {
        if (sections[k].isPoint()) continue;
        for (std::size_t i = 0; i < guides.size(); ++i) {
            for (std::size_t j = i + 1; j < guides.size(); ++j) {
                const Vec2 one = sections[k].at(guides[i].places[k]);
                if (one.distanceTo(sections[k].at(guides[j].places[k])) > 4.0 * near) continue;
                throw Refusal{guides[i].guide.name() + " and " + guides[j].guide.name() +
                              " meet at " + sections[k].name() + "; guides stay apart"};
            }
        }
    }
    std::vector<std::size_t> order(guides.size());
    for (std::size_t i = 0; i < order.size(); ++i) order[i] = i;
    std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
        return guides[a].places.front() < guides[b].places.front();
    });
    for (std::size_t k = 1; k < sections.size(); ++k) {
        double round = 0.0;
        for (std::size_t i = 0; i < order.size(); ++i) {
            round += wrapped(guides[order[(i + 1) % order.size()]].places[k] -
                             guides[order[i]].places[k]);
        }
        if (round < 1.5) continue;
        throw Refusal{"the guides go round " + sections[k].name() +
                      " in another order than round " + sections.front().name() +
                      "; guides do not cross"};
    }
}

double turnAt(const Guide& guide, double joint) {
    const Vec3 to = guide.wayTo(joint), from = guide.way(joint);
    return std::atan2(to.cross(from).length(), to.dot(from));
}

}  // namespace hz::model::exact
