#include "horizon/fileio/GeometricToleranceRenderer.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "SheetLines.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/DraftText.h"
#include "horizon/math/Constants.h"
#include "horizon/modeling/DrawingProjection.h"
#include "horizon/modeling/DrawingView.h"
#include "horizon/modeling/GeometricTolerance.h"

namespace hz::io {

namespace {

using Entities = std::vector<std::shared_ptr<draft::DraftEntity>>;
using math::Vec2;

constexpr double kH = GeometricToleranceRenderer::kTextHeight;
constexpr double kCell = GeometricToleranceRenderer::kFrameHeight;
constexpr double kPad = 1.0;  ///< between a cell's side and its text
/// A character's width, in text heights: a text's height is its capitals',
/// and a sans-serif digit or capital is about 0.8 of it wide. Cells are
/// sized by it, so it errs wide.
constexpr double kCharWidth = 0.85;
constexpr double kModifierRadius = 0.5 * kH;  ///< the circle of Ⓜ or Ⓛ
constexpr double kModifierGap = 0.6;          ///< between the tolerance and its modifier
constexpr double kLeader = 10.0;              ///< from the edge to a frame's shoulder
constexpr double kShoulder = 3.0;
constexpr double kArrowLength = 2.5;
constexpr double kArrowHalfAngle = 0.35;  ///< radians: about 20°
constexpr double kTriangleHalfBase = 1.5;
constexpr double kTriangleHeight = 2.6;
constexpr double kDatumLeader = 4.0;
static_assert(kTriangleHeight + kDatumLeader + kCell == GeometricToleranceRenderer::kDatumDepth,
              "a datum symbol reaches as far as the header says");
/// Where on a circle frames leave it (up and left: a callout and a diameter
/// leave up and right), and datums (down and left), in degrees.
constexpr double kFrameAngle = 135.0;
constexpr double kDatumAngle = 225.0;

void line(Entities& out, const Vec2& a, const Vec2& b) {
    out.push_back(std::make_shared<draft::DraftLine>(a, b));
}

void circle(Entities& out, const Vec2& centre, double radius) {
    out.push_back(std::make_shared<draft::DraftCircle>(centre, radius));
}

void box(Entities& out, const Vec2& low, double width, double height) {
    const Vec2 a = low;
    const Vec2 b{low.x + width, low.y};
    const Vec2 c{low.x + width, low.y + height};
    const Vec2 d{low.x, low.y + height};
    line(out, a, b);
    line(out, b, c);
    line(out, c, d);
    line(out, d, a);
}

void text(Entities& out, const Vec2& at, const std::string& s, double height,
          draft::TextAlignment alignment) {
    auto t = std::make_shared<draft::DraftText>(at, s, height);
    t->setAlignment(alignment);
    out.push_back(std::move(t));
}

/// Characters, not bytes: "⌀" is three bytes of UTF-8 and one character wide.
std::size_t characters(const std::string& s) {
    return static_cast<std::size_t>(std::count_if(s.begin(), s.end(), [](char c) {
        return (static_cast<unsigned>(static_cast<unsigned char>(c)) & 0xC0U) != 0x80U;
    }));
}

double widthOf(const std::string& s, double height) {
    return static_cast<double>(characters(s)) * kCharWidth * height;
}

/// The baseline that centres capitals of @p height in a cell from @p bottom.
double baselineIn(double bottom, double height) {
    return bottom + (kCell - height) / 2.0;  // a text's height is its capitals'
}

Vec2 turned(const Vec2& v, double angle) {
    const double c = std::cos(angle);
    const double s = std::sin(angle);
    return {v.x * c - v.y * s, v.x * s + v.y * c};
}

/// The characteristic's symbol, drawn in lines, circles and arcs about
/// @p o, @p a its half size.
void drawSymbol(Entities& out, model::GeometricCharacteristic c, const Vec2& o, double a) {
    using model::GeometricCharacteristic;
    const auto at = [&o, a](double x, double y) { return Vec2{o.x + x * a, o.y + y * a}; };
    switch (c) {
        case GeometricCharacteristic::Flatness:  // a parallelogram, leaning right
            line(out, at(-1.0, -0.4), at(0.6, -0.4));
            line(out, at(0.6, -0.4), at(1.0, 0.4));
            line(out, at(1.0, 0.4), at(-0.6, 0.4));
            line(out, at(-0.6, 0.4), at(-1.0, -0.4));
            break;
        case GeometricCharacteristic::Straightness:
            line(out, at(-1.0, 0.0), at(1.0, 0.0));
            break;
        case GeometricCharacteristic::Circularity:
            circle(out, o, 0.8 * a);
            break;
        case GeometricCharacteristic::Cylindricity: {
            // A circle between two parallel lines at 60°, touching it.
            circle(out, o, 0.6 * a);
            const Vec2 along{0.5, 0.8660254037844386};
            const Vec2 across{along.y, -along.x};
            for (const double side : {-1.0, 1.0}) {
                const Vec2 p = o + across * (0.6 * a * side);
                line(out, p - along * a, p + along * a);
            }
            break;
        }
        case GeometricCharacteristic::Perpendicularity:
            line(out, at(-1.0, -0.8), at(1.0, -0.8));
            line(out, at(0.0, -0.8), at(0.0, 1.0));
            break;
        case GeometricCharacteristic::Parallelism:
            line(out, at(-0.75, -0.8), at(0.05, 0.8));
            line(out, at(-0.05, -0.8), at(0.75, 0.8));
            break;
        case GeometricCharacteristic::Angularity:  // a base, and a line 30° from it
            line(out, at(-1.0, -0.7), at(1.0, -0.7));
            line(out, at(-1.0, -0.7), at(0.645, 0.25));
            break;
        case GeometricCharacteristic::Position:  // a circle, crossed past it
            circle(out, o, 0.6 * a);
            line(out, at(-1.0, 0.0), at(1.0, 0.0));
            line(out, at(0.0, -1.0), at(0.0, 1.0));
            break;
        case GeometricCharacteristic::Concentricity:
            circle(out, o, 0.9 * a);
            circle(out, o, 0.45 * a);
            break;
        case GeometricCharacteristic::Symmetry:  // three lines, the middle one longest
            line(out, at(-0.6, 0.55), at(0.6, 0.55));
            line(out, at(-1.0, 0.0), at(1.0, 0.0));
            line(out, at(-0.6, -0.55), at(0.6, -0.55));
            break;
        case GeometricCharacteristic::Runout: {  // an arrow, up and right
            const Vec2 tip = at(0.8, 0.8);
            line(out, at(-0.8, -0.8), tip);
            const Vec2 back{-0.7071067811865476, -0.7071067811865476};
            line(out, tip, tip + turned(back, 0.4) * (0.7 * a));
            line(out, tip, tip + turned(back, -0.4) * (0.7 * a));
            break;
        }
        case GeometricCharacteristic::Profile:  // of a surface: a closed half circle
            out.push_back(
                std::make_shared<draft::DraftArc>(at(0.0, -0.45), 0.9 * a, 0.0, math::kPi));
            line(out, at(-0.9, -0.45), at(0.9, -0.45));
            break;
    }
}

/// What a frame's tolerance cell says: its ⌀, and the tolerance as the
/// sheet states lengths.
std::string toleranceText(const model::FeatureControlFrame& f,
                          const std::function<std::string(double)>& value) {
    return (f.diameterZone ? "\xE2\x8C\x80" : "") + value(f.tolerance);
}

/// The widths of a frame's cells: its symbol's, its tolerance's, each datum's.
std::vector<double> cellsOf(const model::FeatureControlFrame& f, const std::string& tolerance) {
    std::vector<double> cells{kCell};
    double width = kPad + widthOf(tolerance, kH) + kPad;
    if (f.modifier != model::MaterialCondition::None) {
        width += kModifierGap + 2.0 * kModifierRadius;
    }
    cells.push_back(std::max(kCell, width));
    for (const std::string& label : f.datumRefs) {
        cells.push_back(std::max(kCell, 2.0 * kPad + widthOf(label, kH)));
    }
    return cells;
}

double widthOf(const std::vector<double>& cells) {
    double width = 0.0;
    for (const double c : cells) width += c;
    return width;
}

/// A frame, its lower-left corner at @p low.
void drawFrame(Entities& out, const model::FeatureControlFrame& f, const std::string& tolerance,
               const std::vector<double>& cells, const Vec2& low) {
    box(out, low, widthOf(cells), kCell);
    double x = low.x;
    for (std::size_t i = 0; i + 1 < cells.size(); ++i) {
        x += cells[i];
        line(out, {x, low.y}, {x, low.y + kCell});
    }
    drawSymbol(out, f.characteristic, {low.x + kCell / 2.0, low.y + kCell / 2.0}, 0.3 * kCell);

    const double left = low.x + cells[0] + kPad;
    text(out, {left, baselineIn(low.y, kH)}, tolerance, kH, draft::TextAlignment::Left);
    if (f.modifier != model::MaterialCondition::None) {
        const Vec2 centre{left + widthOf(tolerance, kH) + kModifierGap + kModifierRadius,
                          low.y + kCell / 2.0};
        circle(out, centre, kModifierRadius);
        constexpr double kLetter = 1.2 * kModifierRadius;
        text(out, {centre.x, centre.y - kLetter / 2.0},
             f.modifier == model::MaterialCondition::MMC ? "M" : "L", kLetter,
             draft::TextAlignment::Center);
    }
    x = low.x + cells[0] + cells[1];
    for (std::size_t i = 0; i < f.datumRefs.size(); ++i) {
        const double width = cells[i + 2];
        text(out, {x + width / 2.0, baselineIn(low.y, kH)}, f.datumRefs[i], kH,
             draft::TextAlignment::Center);
        x += width;
    }
}

using sheet::Anchor;

/// An edge as the view shows it: a circle seen end-on, or a line, straight or not.
struct Shape {
    bool circle = false;
    Vec2 centre;  ///< on the sheet, as the radius is
    double radius = 0.0;
    model::ProjectedEdge line;
    double middle = 0.5;  ///< the part of the way along the line where its frames are drawn from
};

/// The runs of a straight edge as one line, end to end.
model::ProjectedEdge joined(const std::vector<const model::ProjectedEdge*>& lines) {
    model::ProjectedEdge whole = *lines.front();
    const Vec2 start = whole.a;
    Vec2 along = whole.b - whole.a;
    double low = 0.0, high = 0.0;
    for (const model::ProjectedEdge* line : lines) {
        for (const Vec2& p : {line->a, line->b}) {
            const double t = (p - start).dot(along);
            if (t < low) whole.a = p;
            if (t > high) whole.b = p;
            low = std::min(low, t);
            high = std::max(high, t);
        }
    }
    return whole;
}

/// Whether @p lines, none of them curved, run along @p whole, end to end of them all.
bool isStraight(const std::vector<const model::ProjectedEdge*>& lines,
                const model::ProjectedEdge& whole) {
    const Vec2 along = whole.b - whole.a;
    const double length = along.length();
    if (!(length > 0.0)) return true;
    const auto isBeside = [&](const Vec2& p) {
        return std::abs(along.cross(p - whole.a)) <= 1e-3 * length * length;
    };
    return std::all_of(lines.begin(), lines.end(), [&](const model::ProjectedEdge* line) {
        return isBeside(line->a) && isBeside(line->b);
    });
}

/// The circle that @p lines are the chords of, as the rim of a hole in flat faces is; none where
/// they are of no circle, or of too little of one.
std::optional<Shape> circleOf(const std::vector<const model::ProjectedEdge*>& lines,
                              const model::DrawingView& view) {
    Vec2 centre;
    double drawn = 0.0;
    for (const model::ProjectedEdge* line : lines) {
        centre = centre + line->a + line->b;
        drawn += line->length();
    }
    const double count = 2.0 * static_cast<double>(lines.size());
    centre = centre / count;
    double radius = 0.0;
    double least = std::numeric_limits<double>::max();
    double most = 0.0;
    for (const model::ProjectedEdge* line : lines) {
        for (const Vec2& p : {line->a, line->b}) {
            const double away = p.distanceTo(centre);
            radius += away / count;
            least = std::min(least, away);
            most = std::max(most, away);
        }
    }
    if (lines.size() < 3 || most - least > 0.05 * radius || drawn < 1.5 * math::kPi * radius) {
        return std::nullopt;
    }
    Shape shape;
    shape.circle = true;
    shape.centre = view.toSheet(centre);
    shape.radius = radius * view.scale;
    return shape;
}

std::optional<Shape> shapeOf(const model::DrawingView& view, const std::string& key,
                             const Vec2& viewCentre) {
    const auto lines = sheet::linesOf(view, key);
    if (lines.empty()) return std::nullopt;
    Shape shape;
    if (std::all_of(lines.begin(), lines.end(), [](const auto* line) { return !line->curve; })) {
        shape.line = joined(lines);
        if (isStraight(lines, shape.line)) return shape;
        if (auto circle = circleOf(lines, view)) return circle;
    }
    // A circle, or most of one.
    if (const auto round = lines.front()->round()) {
        double drawn = 0.0;
        for (const model::ProjectedEdge* line : lines) {
            if (line->round() && !line->covered) drawn += line->length();
        }
        if (round->whole || drawn >= 1.5 * math::kPi * round->radius) {
            shape.circle = true;
            shape.centre = view.toSheet(round->centre);
            shape.radius = round->radius * view.scale;
            return shape;
        }
    }
    // Another curve (an arc, a spline): from where it is farthest out of the view.
    constexpr int kPlaces = 64;
    double farthest = -1.0;
    for (const model::ProjectedEdge* line : lines) {
        for (int i = 1; i < kPlaces; ++i) {
            const double part = static_cast<double>(i) / kPlaces;
            const double away = view.toSheet(line->at(part)).distanceTo(viewCentre);
            if (away <= farthest * (1.0 + 1e-9)) continue;
            farthest = away;
            shape.line = *line;
            shape.middle = part;
        }
    }
    return shape;
}

/// The point @p off the middle of a line shape, by parts of the way along it, and out of the view
/// from it.
Anchor along(const model::DrawingView& view, const Shape& shape, double off,
             const Vec2& viewCentre) {
    const double part = std::clamp(shape.middle + off, 0.05, 0.95);
    const Vec2 at = view.toSheet(shape.line.at(part));
    const Vec2 run = shape.line.at(part + 0.01) - shape.line.at(part - 0.01);
    Vec2 out;
    if (run.length() < 1e-9) {
        // An edge seen end-on, as a point: out from the view's middle.
        out = at - viewCentre;
        if (out.length() < 1e-9) out = {0.0, 1.0};
    } else {
        out = {-run.y, run.x};
        if (out.dot(at - viewCentre) < 0.0) out = -out;
    }
    return {at, out.normalized()};
}

/// The point at @p degrees round a circle shape, and out from it.
Anchor around(const Shape& shape, double degrees) {
    const Vec2 out{std::cos(degrees * math::kDegToRad), std::sin(degrees * math::kDegToRad)};
    return {shape.centre + out * shape.radius, out};
}

/// A datum feature symbol: a triangle on the edge at @p anchor, a leader out
/// from it, and the letter in a box at its end.
void drawDatum(Entities& out, const std::string& label, const Anchor& anchor) {
    const Vec2 n = anchor.out;
    const Vec2 t{-n.y, n.x};
    const Vec2 b1 = anchor.at + t * kTriangleHalfBase;
    const Vec2 b2 = anchor.at - t * kTriangleHalfBase;
    const Vec2 apex = anchor.at + n * kTriangleHeight;
    line(out, b1, b2);
    line(out, b2, apex);
    line(out, apex, b1);
    const Vec2 end = apex + n * kDatumLeader;
    line(out, apex, end);
    // The box's middle, so that the leader meets the middle of its side.
    const double reach = (kCell / 2.0) / std::max(std::abs(n.x), std::abs(n.y));
    const Vec2 middle = end + n * reach;
    box(out, {middle.x - kCell / 2.0, middle.y - kCell / 2.0}, kCell, kCell);
    text(out, {middle.x, middle.y - kH / 2.0}, label, kH, draft::TextAlignment::Center);
}

struct Framed {
    const model::FeatureControlFrame* frame;
    std::string tolerance;
    std::vector<double> cells;
};

/// Frames on one leader from @p anchor: out to an elbow, a shoulder, and the
/// frames beside it, one under another.
void drawOnLeader(Entities& out, const std::vector<Framed>& frames, const Anchor& anchor) {
    const Vec2 elbow = anchor.at + anchor.out * kLeader;
    const double side = anchor.out.x < -1e-9 ? -1.0 : 1.0;
    const Vec2 shoulder{elbow.x + side * kShoulder, elbow.y};
    line(out, anchor.at, elbow);
    line(out, elbow, shoulder);
    // Its arrow, at the edge.
    line(out, anchor.at, anchor.at + turned(anchor.out, kArrowHalfAngle) * kArrowLength);
    line(out, anchor.at, anchor.at + turned(anchor.out, -kArrowHalfAngle) * kArrowLength);
    double bottom = shoulder.y - kCell / 2.0;
    for (const Framed& f : frames) {
        const double width = widthOf(f.cells);
        drawFrame(out, *f.frame, f.tolerance, f.cells,
                  {side > 0.0 ? shoulder.x : shoulder.x - width, bottom});
        bottom -= kCell;
    }
}

}  // namespace

std::vector<std::shared_ptr<draft::DraftEntity>> GeometricToleranceRenderer::render(
    const model::DrawingView& view, const std::function<std::string(double)>& value,
    const Hangers& hangers) {
    Entities out;
    const Vec2 viewCentre = view.toSheet((view.boundsMin + view.boundsMax) * 0.5);

    // Each edge's frames and datums, in the order they were given.
    std::vector<std::string> keys;
    const auto keyAt = [&keys](const std::string& key) {
        const auto it = std::find(keys.begin(), keys.end(), key);
        if (it != keys.end()) return static_cast<std::size_t>(it - keys.begin());
        keys.push_back(key);
        return keys.size() - 1;
    };
    std::vector<std::vector<Framed>> frames;
    std::vector<std::vector<const model::DatumFeature*>> datums;
    const auto grow = [&] {
        frames.resize(keys.size());
        datums.resize(keys.size());
    };
    for (const model::FeatureControlFrame& f : view.tolerances) {
        const std::size_t k = keyAt(sheet::edgeKey(f.feature.tag()));
        grow();
        std::string tolerance = toleranceText(f, value);
        std::vector<double> cells = cellsOf(f, tolerance);
        frames[k].push_back({&f, std::move(tolerance), std::move(cells)});
    }
    for (const model::DatumFeature& d : view.datums) {
        const std::size_t k = keyAt(sheet::edgeKey(d.feature.tag()));
        grow();
        datums[k].push_back(&d);
    }

    for (std::size_t k = 0; k < keys.size(); ++k) {
        const std::optional<Shape> shape = shapeOf(view, keys[k], viewCentre);
        if (!shape) continue;
        std::size_t firstDatum = 0;
        const auto hanger = hangers.find(keys[k]);
        if (!frames[k].empty() && hanger != hangers.end()) {
            // Under the hole's callout, one under another; its datum under them.
            double bottom = hanger->second.y - kCell;
            for (const Framed& f : frames[k]) {
                drawFrame(out, *f.frame, f.tolerance, f.cells, {hanger->second.x, bottom});
                bottom -= kCell;
            }
            if (!datums[k].empty()) {
                drawDatum(out, datums[k].front()->label,
                          {{hanger->second.x + kCell / 2.0, bottom + kCell}, {0.0, -1.0}});
                firstDatum = 1;
            }
        } else if (!frames[k].empty()) {
            drawOnLeader(
                out, frames[k],
                shape->circle ? around(*shape, kFrameAngle) : along(view, *shape, 0.0, viewCentre));
        }
        // Datums along the edge, clear of its frames' leader at its middle.
        for (std::size_t i = firstDatum; i < datums[k].size(); ++i) {
            const auto n = static_cast<double>(i - firstDatum);
            const Anchor anchor =
                shape->circle
                    ? around(*shape, kDatumAngle + 30.0 * n)
                    : along(view, *shape, (frames[k].empty() ? 0.0 : -0.25) - 0.15 * n, viewCentre);
            drawDatum(out, datums[k][i]->label, anchor);
        }
    }
    return out;
}

}  // namespace hz::io
