#include "FormerSwept.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <locale>
#include <optional>
#include <sstream>
#include <utility>

#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftEllipse.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/DraftPolyline.h"
#include "horizon/drafting/DraftRectangle.h"
#include "horizon/drafting/DraftSpline.h"
#include "horizon/math/Constants.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactSweep.h"
#include "horizon/modeling/FacetResolution.h"
#include "horizon/modeling/PrimitiveFactory.h"
#include "horizon/modeling/ProfileValidator.h"

namespace hz::doc {

namespace {

using math::Vec2;

/// How far apart two ends in a sketch may be that are one place (model::exact::kSketchJoin).
constexpr double kJoin = 1e-6;

/// The places on @p arc from its start to its end but the first, in @p segmentsPerTurn chords a
/// turn, one at least.
std::vector<Vec2> chordsOf(const draft::DraftArc& arc, int segmentsPerTurn) {
    const double sweep = arc.sweepAngle();
    const int steps =
        std::max(1, static_cast<int>(std::ceil(sweep / math::kTwoPi * segmentsPerTurn - 1e-9)));
    std::vector<Vec2> places;
    places.reserve(static_cast<std::size_t>(steps));
    for (int i = 1; i < steps; ++i) {
        const double a = arc.startAngle() + sweep * static_cast<double>(i) / steps;
        places.emplace_back(arc.center().x + arc.radius() * std::cos(a),
                            arc.center().y + arc.radius() * std::sin(a));
    }
    // The end as it is stored, for what follows to start on it.
    places.push_back(arc.endPoint());
    return places;
}

/// What @p entity is, of those a path may have and none such build followed; null for any other.
const char* passedOver(const draft::DraftEntity& entity) {
    if (dynamic_cast<const draft::DraftSpline*>(&entity) != nullptr) return "a spline";
    if (dynamic_cast<const draft::DraftCircle*>(&entity) != nullptr) return "a circle";
    if (dynamic_cast<const draft::DraftEllipse*>(&entity) != nullptr) return "an ellipse";
    if (dynamic_cast<const draft::DraftRectangle*>(&entity) != nullptr) return "a rectangle";
    return nullptr;
}

std::string number(double value) {
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out.precision(6);
    out << value;
    return out.str();
}

/// Puts the places of a path one after another.
class Reader {
public:
    Reader(int segmentsPerTurn, double chordTolerance)
        : m_segmentsPerTurn(segmentsPerTurn), m_chordTolerance(chordTolerance) {}

    void read(const draft::DraftEntity& entity) {
        const std::string source = "e" + std::to_string(entity.id());
        if (const auto* polyline = dynamic_cast<const draft::DraftPolyline*>(&entity)) {
            const std::vector<Vec2>& points = polyline->points();
            for (std::size_t i = 0; i < points.size(); ++i) {
                if (i == 0) looksAcross(points[i].distanceTo(last().value_or(points[i])));
                add(points[i], source + "." + std::to_string(i == 0 ? 0 : i - 1), {});
            }
            m_leftOpen = m_leftOpen || (polyline->closed() && points.size() > 2);
        } else if (const auto* line = dynamic_cast<const draft::DraftLine*>(&entity)) {
            follow(line->start(), {line->end()}, source, {});
        } else if (const auto* arc = dynamic_cast<const draft::DraftArc*>(&entity)) {
            follow(arc->startPoint(), chordsOf(*arc, segmentsOf(*arc)), source,
                   {arc->center(), arc->radius(), true});
        } else if (const char* kind = passedOver(entity); kind != nullptr && m_passed == nullptr) {
            m_passed = kind;
        }
    }

    FormerPath path() && {
        if (m_passed != nullptr) {
            m_path.otherwise = std::string("its path has ") + m_passed + ", left out of it before";
        } else if (m_across > kJoin) {
            m_path.otherwise =
                "its path was taken straight across a gap of " + number(m_across) + " before";
        } else if (m_leftOpen) {
            m_path.otherwise = "its path closes, and its last side was left out before";
        }
        return std::move(m_path);
    }

private:
    /// The circle that a curve goes round, and whether it does so anticlockwise; or none, of 0.
    struct Round {
        Vec2 middle;
        double radius = 0.0;
        bool isForward = true;

        bool isOn(const Round& other) const {
            const double near = 1e-9 * (radius + other.radius);
            return radius > 0.0 && other.radius > 0.0 && isForward == other.isForward &&
                   middle.distanceTo(other.middle) <= near &&
                   std::abs(radius - other.radius) <= near;
        }
    };

    int segmentsOf(const draft::DraftArc& arc) const {
        return m_chordTolerance > 0.0
                   ? model::PrimitiveFactory::segmentsForTolerance(arc.radius(), m_chordTolerance)
                   : m_segmentsPerTurn;
    }

    std::optional<Vec2> last() const {
        return m_path.points.empty() ? std::nullopt : std::optional<Vec2>(m_path.points.back());
    }

    void looksAcross(double gap) { m_across = std::max(m_across, gap); }

    /// Goes on along a curve from @p start through @p after, or back from its end where that is
    /// nearer.
    void follow(const Vec2& start, std::vector<Vec2> after, const std::string& source,
                Round round) {
        if (const auto from = last()) {
            const double toStart = from->distanceTo(start);
            const double toEnd = from->distanceTo(after.back());
            if (toEnd < toStart) {
                after.pop_back();
                std::reverse(after.begin(), after.end());
                after.push_back(start);
                round.isForward = false;
            }
            looksAcross(std::min(toStart, toEnd));
        } else {
            m_path.points.push_back(start);
        }
        for (const Vec2& at : after) add(at, source, round);
    }

    void add(const Vec2& at, const std::string& source, const Round& round) {
        const auto from = last();
        // Two that are one place are no stretch.
        if (from && from->distanceTo(at) < 1e-9) return;
        if (from && !m_path.legs.empty() && m_path.legs.back().source == source) {
            ++m_path.legs.back().stretches;
        } else if (from) {
            m_path.legs.push_back({source, 1, goesOn(at, round)});
        }
        m_path.points.push_back(at);
        m_round = round;
    }

    /// Whether what goes on to @p at, round @p round, does so in the line or round the circle of
    /// what comes before.
    bool goesOn(const Vec2& at, const Round& round) const {
        const std::size_t count = m_path.points.size();
        if (count < 2) return false;
        if (round.radius > 0.0 || m_round.radius > 0.0) return round.isOn(m_round);
        const Vec2 before = m_path.points[count - 1] - m_path.points[count - 2];
        const Vec2 after = at - m_path.points[count - 1];
        return before.dot(after) > 0.0 &&
               std::abs(before.cross(after)) <= 1e-9 * before.length() * after.length();
    }

    int m_segmentsPerTurn;
    double m_chordTolerance;
    FormerPath m_path;
    const char* m_passed = nullptr;
    double m_across = 0.0;  ///< the widest gap
    bool m_leftOpen = false;
    Round m_round;  ///< that the last stretch goes round
};

}  // namespace

FormerPath formerPath(const Sketch& sketch, int segmentsPerTurn, double chordTolerance) {
    Reader reader(segmentsPerTurn, chordTolerance);
    for (const auto& entity : sketch.entities()) {
        if (!entity->construction()) reader.read(*entity);
    }
    return std::move(reader).path();
}

std::string formerRunOtherwise(const Sketch& profile, const Sketch& path, int segmentsPerTurn,
                               double chordTolerance) {
    FormerPath former = formerPath(path, segmentsPerTurn, chordTolerance);
    if (!former.otherwise.empty() || former.legs.empty()) return std::move(former).otherwise;
    const auto run = model::exact::sweepRun(profile.entities(), profile.plane(),
                                            {path.entities(), path.plane()});
    if (!run) return {};
    const Vec2 &first = former.points.front(), &last = former.points.back();
    const auto isNear = [](const Vec2& a, const Vec2& b) { return a.distanceTo(b) <= 2.0 * kJoin; };
    if (run->isClosed) return "its path closes, and was left open before";
    if (!isNear(run->at, run->from) && !isNear(run->at, run->to)) {
        return "its path goes through its profile, and was followed only on one side of it before";
    }
    if (isNear(run->to, first) && !isNear(run->to, last)) {
        return "its path was followed from its other end before";
    }
    // A line it only made longer. A curve's first chord does not go the way the curve does.
    const bool isStraight =
        former.legs.front().source.find('.') != std::string::npos ||
        std::any_of(path.entities().begin(), path.entities().end(), [&former](const auto& entity) {
            return dynamic_cast<const draft::DraftLine*>(entity.get()) != nullptr &&
                   "e" + std::to_string(entity->id()) == former.legs.front().source;
        });
    if (!isStraight && !isNear(run->from, first)) {
        return "its path starts away from its profile with an arc, and was reached aslant before";
    }
    return {};
}

bool isFlatAlong(const Sketch& profile, const std::string& source, const Sketch& path) {
    const auto outline = model::ProfileValidator::validate(profile.entities());
    for (std::size_t i = 0; i < outline.orderedEdges.size(); ++i) {
        if (i >= outline.edgeSources.size() || outline.edgeSources[i] != source) continue;
        const auto* line = dynamic_cast<const draft::DraftLine*>(outline.orderedEdges[i].get());
        if (line == nullptr) return false;
        const math::Vec3 way =
            profile.plane().localToWorld(line->end()) - profile.plane().localToWorld(line->start());
        return std::abs(way.dot(path.plane().normal())) <= 1e-9 * way.length();
    }
    return false;
}

int formerStretch(const Sketch& section, const std::string& source, const std::string& facet) {
    std::vector<std::string> numbers;
    std::istringstream in(facet);
    for (std::string part; std::getline(in, part, '.');) numbers.push_back(part);
    // The first is the chord's, of a curve cut in several.
    std::size_t at = 0;
    if (numbers.size() == 3) {
        at = 1;
    } else if (numbers.size() == 2) {
        const auto outline = model::ProfileValidator::validate(section.entities());
        for (std::size_t i = 0; i < outline.orderedEdges.size(); ++i) {
            if (i >= outline.edgeSources.size() || outline.edgeSources[i] != source) continue;
            const draft::DraftEntity* edge = outline.orderedEdges[i].get();
            if (dynamic_cast<const draft::DraftCircle*>(edge) != nullptr) at = 1;
            if (const auto* arc = dynamic_cast<const draft::DraftArc*>(edge)) {
                const bool isLens = outline.orderedEdges.size() == 2;
                const int chords =
                    model::FacetResolution{}.stepsFor(arc->radius(), arc->sweepAngle());
                at = isLens || chords > 1 ? 1 : 0;
            }
        }
    }
    if (at >= numbers.size()) return -1;
    const std::string& number = numbers[at];
    const bool isNumber =
        !number.empty() && number.size() < 9 &&
        std::all_of(number.begin(), number.end(), [](char c) { return c >= '0' && c <= '9'; });
    return isNumber ? std::stoi(number) : -1;
}

}  // namespace hz::doc
