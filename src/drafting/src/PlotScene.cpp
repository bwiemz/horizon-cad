#include "horizon/drafting/PlotScene.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include "horizon/drafting/BlockDefinition.h"
#include "horizon/drafting/DimensionStyle.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftBlockRef.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftDimension.h"
#include "horizon/drafting/DraftDocument.h"
#include "horizon/drafting/DraftEllipse.h"
#include "horizon/drafting/DraftHatch.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/DraftPolyline.h"
#include "horizon/drafting/DraftRectangle.h"
#include "horizon/drafting/DraftSpline.h"
#include "horizon/drafting/DraftText.h"
#include "horizon/drafting/Layer.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/math/Constants.h"
#include "horizon/math/MathUtils.h"

namespace hz::draft {

namespace {

constexpr int kMaxDepth = 16;  // blocks nested deeper than this are a cycle

/// A stroke's resolved look.
struct Style {
    uint32_t color = 0xFFFFFFFF;
    double width = 1.0;
    int lineType = 1;
};

/// Points along an arc from @p start through @p sweep radians, a degree or
/// less apart.
std::vector<math::Vec2> arcPoints(const math::Vec2& centre, double radius, double start,
                                  double sweep, bool includeEnd) {
    const int steps = std::max(2, static_cast<int>(std::ceil(std::abs(sweep) / math::kDegToRad)));
    std::vector<math::Vec2> points;
    points.reserve(static_cast<size_t>(steps) + 1);
    const int last = includeEnd ? steps : steps - 1;
    for (int i = 0; i <= last; ++i) {
        const double a = start + sweep * static_cast<double>(i) / static_cast<double>(steps);
        points.emplace_back(centre.x + radius * std::cos(a), centre.y + radius * std::sin(a));
    }
    return points;
}

/// The arc of an ellipse about @p centre, @p x cos t + @p y sin t, from @p start through @p sweep,
/// as cubics of a sixteenth of a turn at most, each within 7e-8 of the size of its arc.
std::vector<math::Vec2> arcCubics(const math::Vec2& centre, const math::Vec2& x,
                                  const math::Vec2& y, double start, double sweep) {
    const int pieces = std::max(1, static_cast<int>(std::ceil(sweep / (math::kPi / 8) - 1e-9)));
    const double step = sweep / pieces, reach = 4.0 / 3.0 * std::tan(step / 4);
    std::vector<math::Vec2> points;
    points.reserve(3 * static_cast<size_t>(pieces) + 1);
    const auto at = [&](double c, double s) { return centre + x * c + y * s; };
    points.push_back(at(std::cos(start), std::sin(start)));
    for (int i = 0; i < pieces; ++i) {
        const double a = start + step * i, b = start + step * (i + 1);
        points.push_back(at(std::cos(a) - reach * std::sin(a), std::sin(a) + reach * std::cos(a)));
        points.push_back(at(std::cos(b) + reach * std::sin(b), std::sin(b) - reach * std::cos(b)));
        points.push_back(at(std::cos(b), std::sin(b)));
    }
    return points;
}

/// Adds @p curve, one span of a B-spline, to @p points as cubics from its start, each halved until
/// it is within @p tolerance of the curve.
void addCubics(const geo::NurbsCurve& curve, double from, double to, double tolerance, int halvings,
               std::vector<math::Vec2>& points) {
    const auto flat = [](const math::Vec3& v) { return math::Vec2(v.x, v.y); };
    const double third = (to - from) / 3;
    const math::Vec2 a = flat(curve.evaluate(from)), d = flat(curve.evaluate(to));
    const math::Vec2 b = a + flat(curve.derivative(from)) * third;
    const math::Vec2 c = d - flat(curve.derivative(to)) * third;
    bool isNear = true;
    for (const double t : {0.25, 0.5, 0.75}) {
        const double s = 1 - t;
        const math::Vec2 p =
            a * (s * s * s) + b * (3 * s * s * t) + c * (3 * s * t * t) + d * (t * t * t);
        isNear = isNear && p.distanceTo(flat(curve.evaluate(from + (to - from) * t))) <= tolerance;
    }
    if (isNear || halvings == 0) {
        points.insert(points.end(), {b, c, d});
        return;
    }
    const double middle = (from + to) / 2;
    addCubics(curve, from, middle, tolerance, halvings - 1, points);
    addCubics(curve, middle, to, tolerance, halvings - 1, points);
}

/// @p spline as cubics; none where it is drawn as lines.
std::vector<math::Vec2> splineCubics(const DraftSpline& spline) {
    const auto curve = spline.curve();
    if (!curve) return {};
    math::BoundingBox box;
    for (const auto& p : curve->controlPoints()) box.expand(p);
    const double tolerance = 1e-7 * box.size().length();
    const std::vector<double>& knots = curve->knots();
    const math::Vec3 start = curve->evaluate(curve->tMin());
    std::vector<math::Vec2> points = {{start.x, start.y}};
    for (size_t i = static_cast<size_t>(curve->degree()); i < curve->controlPoints().size(); ++i) {
        if (!(knots[i] < knots[i + 1])) continue;
        // Cut out, for its own way at each end: it may turn at a knot.
        const geo::NurbsCurve span = curve->segment(knots[i], knots[i + 1]);
        addCubics(span, span.tMin(), span.tMax(), tolerance, 12, points);
    }
    return points;
}

class Builder {
public:
    Builder(const LayerManager& layers, const DimensionStyle& dims, PlotScene& out)
        : m_layers(layers), m_dims(dims), m_out(out) {}

    /// Plot @p e: at the top level (@p byBlock null), or inside a block
    /// reference whose resolved style @p byBlock gives what is ByBlock.
    void entity(const DraftEntity& e, const Style* byBlock, int depth) {
        const LayerProperties* layer = m_layers.getLayer(e.layer());
        if (layer != nullptr && !layer->visible) return;
        const Style s = resolve(e, layer, byBlock);

        if (const auto* ref = dynamic_cast<const DraftBlockRef*>(&e)) {
            blockContents(*ref, s, depth);
        } else if (const auto* line = dynamic_cast<const DraftLine*>(&e)) {
            stroke({line->start(), line->end()}, false, s);
        } else if (const auto* circle = dynamic_cast<const DraftCircle*>(&e)) {
            stroke(arcPoints(circle->center(), circle->radius(), 0.0, math::kTwoPi, false), true, s,
                   arcCubics(circle->center(), {circle->radius(), 0}, {0, circle->radius()}, 0.0,
                             math::kTwoPi));
        } else if (const auto* arc = dynamic_cast<const DraftArc*>(&e)) {
            stroke(
                arcPoints(arc->center(), arc->radius(), arc->startAngle(), arc->sweepAngle(), true),
                false, s,
                arcCubics(arc->center(), {arc->radius(), 0}, {0, arc->radius()}, arc->startAngle(),
                          arc->sweepAngle()));
        } else if (const auto* ellipse = dynamic_cast<const DraftEllipse*>(&e)) {
            const math::Vec2 way(std::cos(ellipse->rotation()), std::sin(ellipse->rotation()));
            stroke(ellipse->evaluate(360), false, s,
                   arcCubics(ellipse->center(), way * ellipse->semiMajor(),
                             way.perpendicular() * ellipse->semiMinor(), ellipse->start(),
                             ellipse->sweep()));
        } else if (const auto* spline = dynamic_cast<const DraftSpline*>(&e)) {
            stroke(spline->evaluate(32), false, s, splineCubics(*spline));
        } else if (const auto* polyline = dynamic_cast<const DraftPolyline*>(&e)) {
            stroke(polyline->points(), polyline->closed(), s);
        } else if (const auto* rect = dynamic_cast<const DraftRectangle*>(&e)) {
            const auto c = rect->corners();
            stroke({c[0], c[1], c[2], c[3]}, true, s);
        } else if (const auto* hatch = dynamic_cast<const DraftHatch*>(&e)) {
            stroke(hatch->boundary(), true, s);
            segments(hatch->generateHatchLines(), s);
        } else if (const auto* text = dynamic_cast<const DraftText*>(&e)) {
            const auto lines = text->lines();
            for (size_t i = 0; i < lines.size(); ++i) {
                addText(text->lineBaseline(i), lines[i], text->textHeight(), text->rotation(),
                        text->alignment(), s);
            }
        } else if (const auto* dim = dynamic_cast<const DraftDimension*>(&e)) {
            segments(dim->extensionLines(m_dims), s);
            segments(dim->dimensionLines(m_dims), s);
            segments(dim->arrowheadLines(m_dims), s);
            addText(dim->textPosition(), dim->displayText(m_dims), m_dims.textHeight, 0.0,
                    TextAlignment::Center, s);
        }
    }

    /// The contents of @p ref, placed, with @p refStyle as their ByBlock.
    void blockContents(const DraftBlockRef& ref, const Style& refStyle, int depth) {
        if (depth >= kMaxDepth || !ref.definition()) return;
        // Plotted where the block has them, then placed as the reference
        // places them, point by point (DraftBlockRef::transformPoint), a
        // block inside this one placed by its own reference first. The
        // viewport draws blocks with this every frame, so nothing is copied.
        const size_t firstStroke = m_out.strokes.size();
        const size_t firstText = m_out.texts.size();
        for (const auto& child : ref.definition()->entities) {
            if (child) entity(*child, &refStyle, depth + 1);
        }
        for (size_t i = firstStroke; i < m_out.strokes.size(); ++i) {
            for (auto& point : m_out.strokes[i].points) point = ref.transformPoint(point);
            for (auto& point : m_out.strokes[i].cubics) point = ref.transformPoint(point);
        }
        for (size_t i = firstText; i < m_out.texts.size(); ++i) place(ref, m_out.texts[i]);
    }

private:
    /// ByLayer from the layer, ByBlock from the reference; a value of its own
    /// otherwise. Inside a block, what the entity leaves unset is ByBlock.
    static Style resolve(const DraftEntity& e, const LayerProperties* layer, const Style* byBlock) {
        Style inherited;
        if (byBlock != nullptr) {
            inherited = *byBlock;
        } else if (layer != nullptr) {
            inherited = {layer->color, layer->lineWidth, layer->lineType};
        }
        Style s;
        s.color = e.color() != 0 ? e.color() : inherited.color;
        s.width = e.lineWidth() > 0.0 ? e.lineWidth() : inherited.width;
        s.lineType = e.lineType() > 0 ? e.lineType() : inherited.lineType;
        return s;
    }

    /// @p text, from where its block has it to where @p ref puts it.
    static void place(const DraftBlockRef& ref, PlotText& text) {
        const math::Vec2 at = ref.transformPoint(text.position);
        const math::Vec2 along =
            ref.transformPoint(text.position +
                               math::Vec2(std::cos(text.rotation), std::sin(text.rotation))) -
            at;
        text.position = at;
        text.height *= std::abs(ref.uniformScale());
        text.rotation = std::atan2(along.y, along.x);
        if (ref.mirrored()) {
            // Readable, not mirrored: the other way along, from its other
            // end, over the same place.
            text.rotation += math::kPi;
            if (text.alignment == TextAlignment::Left) {
                text.alignment = TextAlignment::Right;
            } else if (text.alignment == TextAlignment::Right) {
                text.alignment = TextAlignment::Left;
            }
        }
        text.rotation = math::normalizeAngle(text.rotation);
    }

    void stroke(std::vector<math::Vec2> points, bool closed, const Style& s,
                std::vector<math::Vec2> cubics = {}) {
        if (points.size() < 2) return;
        m_out.strokes.push_back(
            {std::move(points), closed, s.color, s.width, s.lineType, std::move(cubics)});
    }

    void segments(const std::vector<std::pair<math::Vec2, math::Vec2>>& lines, const Style& s) {
        for (const auto& [a, b] : lines) stroke({a, b}, false, s);
    }

    void addText(const math::Vec2& at, const std::string& text, double height, double rotation,
                 TextAlignment alignment, const Style& s) {
        if (text.empty() || !(height > 0.0)) return;
        m_out.texts.push_back({at, text, height, rotation, alignment, s.color});
    }

    const LayerManager& m_layers;
    const DimensionStyle& m_dims;
    PlotScene& m_out;
};

/// The bounds of everything in @p scene: each stroke's points, and each
/// text's extent, near enough: characters about 0.6 of the height wide,
/// placed by the alignment, turned by the rotation.
void addBounds(PlotScene& scene) {
    for (const auto& stroke : scene.strokes) {
        for (const auto& p : stroke.points) scene.bounds.expand(math::Vec3(p.x, p.y, 0.0));
    }
    for (const auto& text : scene.texts) {
        const double width = 0.6 * text.height * static_cast<double>(text.text.size());
        const double left = text.alignment == TextAlignment::Left     ? 0.0
                            : text.alignment == TextAlignment::Center ? -width / 2.0
                                                                      : -width;
        const double c = std::cos(text.rotation);
        const double sn = std::sin(text.rotation);
        const math::Vec2& at = text.position;
        for (const auto& [x, y] :
             {std::pair{left, 0.0}, std::pair{left + width, 0.0}, std::pair{left, text.height},
              std::pair{left + width, text.height}}) {
            scene.bounds.expand(math::Vec3(at.x + x * c - y * sn, at.y + x * sn + y * c, 0.0));
        }
    }
}

}  // namespace

PlotScene buildPlotScene(const DraftDocument& drawing, const LayerManager& layers,
                         const DimensionStyle& style) {
    PlotScene scene;
    Builder builder(layers, style, scene);
    for (const auto& entity : drawing.entities()) {
        if (entity) builder.entity(*entity, nullptr, 0);
    }
    addBounds(scene);
    return scene;
}

const std::vector<PaperSize>& standardPaperSizes() {
    static const std::vector<PaperSize> sizes = {
        {"A4", 210.0, 297.0},    {"A3", 297.0, 420.0},      {"A2", 420.0, 594.0},
        {"A1", 594.0, 841.0},    {"A0", 841.0, 1189.0},     {"Letter", 215.9, 279.4},
        {"Legal", 215.9, 355.6}, {"Tabloid", 279.4, 431.8},
    };
    return sizes;
}

PlotScene plotBlockReference(const DraftBlockRef& ref, const LayerManager& layers,
                             const DimensionStyle& style, uint32_t color, double width,
                             int lineType) {
    PlotScene scene;
    Builder builder(layers, style, scene);
    builder.blockContents(ref, Style{color, width, lineType}, 0);
    addBounds(scene);
    return scene;
}

double plotWeightMm(double width) {
    if (!(width > 0.0) || std::abs(width - 1.0) < 1e-9) return 0.25;
    return std::clamp(width, 0.05, 2.11);
}

std::vector<double> plotDashMm(int lineType) {
    // The viewport's patterns (GLRenderer's line shader), in centimetres.
    switch (lineType) {
        case 2:  // Dashed
            return {5.0, 3.0};
        case 3:  // Dotted
            return {0.5, 2.5};
        case 4:  // DashDot
            return {5.0, 1.5, 0.5, 1.5};
        case 5:  // Center
            return {10.0, 1.5, 2.0, 1.5};
        case 6:  // Hidden
            return {2.5, 1.5};
        case 7:  // Phantom
            return {10.0, 1.5, 2.0, 1.5, 2.0, 1.5};
        default:
            return {};
    }
}

PlotTransform plotTransform(const PlotScene& scene, const PlotLayout& layout, bool* fits) {
    PlotTransform t;
    const double printableW = std::max(layout.paperWidthMm - 2.0 * layout.marginMm, 1.0);
    const double printableH = std::max(layout.paperHeightMm - 2.0 * layout.marginMm, 1.0);
    t.paperCentre = math::Vec2(layout.paperWidthMm / 2.0, layout.paperHeightMm / 2.0);
    const math::BoundingBox& b = scene.bounds;
    double spanW = 0.0;
    double spanH = 0.0;
    if (b.isValid()) {
        t.worldCentre = math::Vec2(b.center().x, b.center().y);
        spanW = b.max().x - b.min().x;
        spanH = b.max().y - b.min().y;
    }
    if (layout.scale > 0.0) {
        t.scale = layout.scale;
    } else {
        const double inf = std::numeric_limits<double>::infinity();
        const double sx = spanW > 0.0 ? printableW / spanW : inf;
        const double sy = spanH > 0.0 ? printableH / spanH : inf;
        t.scale = std::isfinite(std::min(sx, sy)) ? std::min(sx, sy) : 1.0;
    }
    if (fits) {
        *fits = spanW * t.scale <= printableW * (1.0 + 1e-9) &&
                spanH * t.scale <= printableH * (1.0 + 1e-9);
    }
    return t;
}

uint32_t plotColor(uint32_t argb, bool monochrome) {
    if (monochrome) return 0xFF000000u;
    const double r = static_cast<double>((argb >> 16) & 0xFFu);
    const double g = static_cast<double>((argb >> 8) & 0xFFu);
    const double b = static_cast<double>(argb & 0xFFu);
    // White, or near it, is drawn on the dark viewport; on white paper it
    // would vanish, so it plots black, as CAD plotters do.
    if (0.2126 * r + 0.7152 * g + 0.0722 * b > 230.0) return 0xFF000000u;
    return 0xFF000000u | (argb & 0xFFFFFFu);
}

}  // namespace hz::draft
