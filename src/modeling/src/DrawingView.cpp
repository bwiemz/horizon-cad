#include "horizon/modeling/DrawingView.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <deque>
#include <functional>
#include <iomanip>
#include <locale>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "exactboolean/Operand.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/math/Constants.h"
#include "horizon/math/MathUtils.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactDrawing.h"
#include "horizon/modeling/FlatFaces.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"

namespace hz::model {

namespace {

/// Sets a view's box to what is round all its lines; to nothing where it has none.
void computeBounds(DrawingView& dv) {
    dv.boundsMin = dv.boundsMax = {0.0, 0.0};
    bool isFirst = true;
    for (const ProjectedEdge& e : dv.edges) {
        const auto [low, high] = e.bounds();
        if (isFirst) {
            dv.boundsMin = low;
            dv.boundsMax = high;
            isFirst = false;
            continue;
        }
        dv.boundsMin = {std::min(dv.boundsMin.x, low.x), std::min(dv.boundsMin.y, low.y)};
        dv.boundsMax = {std::max(dv.boundsMax.x, high.x), std::max(dv.boundsMax.y, high.y)};
    }
}

/// The part of the segment @p a - @p b inside the circle (@p centre, radius
/// squared @p r2), in @p outA - @p outB. False when none of it is.
bool clipToCircle(const math::Vec2& a, const math::Vec2& b, const math::Vec2& centre, double r2,
                  math::Vec2& outA, math::Vec2& outB) {
    // Solve |a + t*(b-a) - centre|^2 = r^2 for the t-interval inside the
    // circle, then intersect it with [0, 1].
    const math::Vec2 d(b.x - a.x, b.y - a.y);
    const math::Vec2 f(a.x - centre.x, a.y - centre.y);
    const double A = d.x * d.x + d.y * d.y;
    const double B = 2.0 * (f.x * d.x + f.y * d.y);
    const double C = f.x * f.x + f.y * f.y - r2;
    double tLo = 0.0;
    double tHi = 1.0;
    if (A < 1e-18) {
        // Degenerate (zero-length) segment: keep only if the point is inside.
        if (C > 0.0) return false;
    } else {
        const double disc = B * B - 4.0 * A * C;
        if (disc < 0.0) return false;  // the whole line misses the circle
        const double s = std::sqrt(disc);
        tLo = std::max(0.0, (-B - s) / (2.0 * A));
        tHi = std::min(1.0, (-B + s) / (2.0 * A));
        if (tLo >= tHi) return false;  // no portion of the segment is inside
    }
    outA = {a.x + d.x * tLo, a.y + d.y * tLo};
    outB = {a.x + d.x * tHi, a.y + d.y * tHi};
    return true;
}

/// @p e, which bends, inside the circle (@p centre, @p radius), in the order it runs.
std::vector<ProjectedEdge> cropped(const ProjectedEdge& e, const math::Vec2& centre,
                                   double radius) {
    // By parts of the way along it: a spline cut out, that it may not be taken to go on.
    std::shared_ptr<const geo::Curve3> curve = e.curve;
    double lo = e.t0, hi = e.t1;
    if (curve->kind() == geo::CurveKind::Nurbs) {
        const auto cut = curve->toNurbs(lo, hi);
        lo = cut->tMin();
        hi = cut->tMax();
        curve = cut;
    }
    geo::Frame frame;
    frame.origin = {centre.x, centre.y, 0.0};
    const geo::CircleCurve rim(frame, radius);
    const auto tolerance = math::ModelTolerance::forExtent(radius);
    const auto met =
        geo::intersect::intersect(*curve, {lo, hi}, rim, {0.0, math::kTwoPi}, tolerance);
    std::vector<double> at{0.0, 1.0};
    for (const auto& p : met.points) at.push_back((p.tA - lo) / (hi - lo));
    for (const auto& o : met.overlaps) {
        at.push_back((o.onA.min - lo) / (hi - lo));
        at.push_back((o.onA.max - lo) / (hi - lo));
    }
    std::sort(at.begin(), at.end());
    struct Stretch {
        double from, to;
    };
    std::vector<Stretch> inside;
    for (std::size_t i = 0; i + 1 < at.size(); ++i) {
        const double from = std::clamp(at[i], 0.0, 1.0);
        const double to = std::clamp(at[i + 1], 0.0, 1.0);
        if (!(to - from > 1e-12)) continue;
        if ((e.at(0.5 * (from + to)) - centre).length() > radius) continue;
        if (!inside.empty() && inside.back().to == from) {
            inside.back().to = to;
        } else {
            inside.push_back({from, to});
        }
    }
    // Round the start of a whole circle.
    const auto circle = e.round();
    if (circle && circle->whole && inside.size() > 1 && inside.front().from == 0.0 &&
        inside.back().to == 1.0) {
        inside.back().to += inside.front().to;
        inside.erase(inside.begin());
    }
    std::vector<ProjectedEdge> parts;
    parts.reserve(inside.size());
    for (const Stretch& s : inside) {
        const bool isWhole = s.from == 0.0 && s.to == 1.0;
        parts.push_back(isWhole ? e : e.between(s.from, s.to));
    }
    return parts;
}

/// Centre lines (see centreLinesOf) are drawn for round faces whose axes are this near to end-on
/// or to side-on, in radians: an imported part's may be off by its digits.
constexpr double kAxisAngle = 1e-4;
/// How far apart two faces' axes may be to be one, of their radius, and how much they may lean to
/// one another.
constexpr double kSameAxis = 1e-5;
/// How much of the way round an axis need not be there for it to have a centre line.
constexpr double kMostOpen = math::kHalfPi;

/// An axis that faces of the part go round, and how far they reach round it and along it.
struct Axis {
    math::Vec3 origin;
    math::Vec3 along, x, y;  ///< unit, and square to one another
    double radius = 0.0;     ///< the largest of its faces'
    double low = 0.0, high = 0.0;
    struct Side {
        double radius = 0.0;
        double low = 0.0, high = 0.0;                   ///< along the axis
        std::vector<std::pair<double, double>> angles;  ///< from the first to the second, about it
    };
    std::vector<Side> sides;
};

/// The widest angle that none of @p angles covers.
double widestGap(std::vector<std::pair<double, double>> angles) {
    std::sort(angles.begin(), angles.end());
    double reached = angles.front().second;
    double widest = 0.0;
    for (const auto& [from, to] : angles) {
        widest = std::max(widest, from - reached);
        reached = std::max(reached, to);
    }
    return std::max(widest, angles.front().first + math::kTwoPi - reached);
}

/// Adds the cylinder @p face, which reaches over @p box of its parameters, to the axis it goes
/// round.
void addCylinder(const geo::Cylinder& face, const geo::intersect::UvBox& box,
                 std::vector<Axis>& axes) {
    const geo::Frame& frame = face.frame();
    const double radius = face.radius();
    const double near = kSameAxis * std::max(1.0, radius);
    const auto isOn = [&](const Axis& axis) {
        const math::Vec3 off = frame.origin - axis.origin;
        return axis.along.cross(frame.z).length() <= kSameAxis &&
               (off - axis.along * off.dot(axis.along)).length() <= near;
    };
    auto axis = std::find_if(axes.begin(), axes.end(), isOn);
    if (axis == axes.end()) {
        axis = axes.insert(axes.end(), Axis{});
        axis->origin = frame.origin;
        axis->along = frame.z;
        axis->x = frame.x;
        axis->y = frame.y;
    }
    auto side = std::find_if(axis->sides.begin(), axis->sides.end(), [&](const Axis::Side& s) {
        return std::abs(s.radius - radius) <= near;
    });
    const double from = (frame.origin - axis->origin).dot(axis->along);
    const double way = frame.z.dot(axis->along) * face.axialScale();
    const double one = from + way * box.v.min;
    const double two = from + way * box.v.max;
    if (side == axis->sides.end()) {
        side = axis->sides.insert(side,
                                  Axis::Side{radius, std::min(one, two), std::max(one, two), {}});
    }
    side->low = std::min({side->low, one, two});
    side->high = std::max({side->high, one, two});
    // Its angles about the axis: the other way round where its frame turns so.
    const double width = box.u.max - box.u.min;
    const auto angleAt = [&](double u) {
        const math::Vec3 out = frame.x * std::cos(u) + frame.y * std::sin(u);
        return math::normalizeAngle(std::atan2(out.dot(axis->y), out.dot(axis->x)));
    };
    const bool isOnward = frame.x.cross(frame.y).dot(axis->x.cross(axis->y)) > 0.0;
    const double start = angleAt(isOnward ? box.u.min : box.u.max);
    side->angles.emplace_back(start, start + width);
    if (start + width > math::kTwoPi) side->angles.emplace_back(0.0, start + width - math::kTwoPi);
}

/// The centre lines of the holes and bosses of @p bodies seen through @p projection: those that go
/// at least three quarters of the way round (so not a fillet), a cross where seen end-on, an axis
/// where seen side-on. Coaxial ones of one body (a counterbore) share one, the largest.
std::vector<std::pair<math::Vec2, math::Vec2>> centreLinesOf(
    const std::vector<const topo::Solid*>& bodies, const ViewProjection& projection) {
    std::vector<std::pair<math::Vec2, math::Vec2>> lines;
    const math::Vec3 dir = projection.dir.normalized();
    for (const topo::Solid* body : bodies) {
        const auto tolerance = math::ModelTolerance::forExtent(exact::boundsOf(*body).diagonal());
        std::vector<Axis> axes;
        for (const topo::Face& face : body->faces()) {
            if (!face.alive) continue;
            const auto* round = dynamic_cast<const geo::Cylinder*>(face.exactSurface.get());
            if (round == nullptr) continue;
            const double lean = std::abs(round->frame().z.dot(dir));
            if (lean <= std::cos(kAxisAngle) && lean >= std::sin(kAxisAngle)) continue;
            std::string problem;
            const exact::FaceDomain domain = exact::layOut(face, tolerance, problem);
            if (problem.empty()) addCylinder(*round, domain.box, axes);
        }
        for (const Axis& axis : axes) {
            double radius = 0.0, low = 0.0, high = 0.0;
            for (const Axis::Side& side : axis.sides) {
                if (widestGap(side.angles) > kMostOpen + 1e-9) continue;
                low = radius > 0.0 ? std::min(low, side.low) : side.low;
                high = radius > 0.0 ? std::max(high, side.high) : side.high;
                radius = std::max(radius, side.radius);
            }
            if (!(radius > 0.0)) continue;
            const math::Vec2 c = DrawingProjection::toView(projection, axis.origin);
            if (std::abs(axis.along.dot(dir)) > 0.5) {
                // End-on: a cross to the outline.
                lines.push_back({{c.x - radius, c.y}, {c.x + radius, c.y}});
                lines.push_back({{c.x, c.y - radius}, {c.x, c.y + radius}});
            } else {
                // Side-on: its axis, end to end.
                lines.push_back(
                    {DrawingProjection::toView(projection, axis.origin + axis.along * low),
                     DrawingProjection::toView(projection, axis.origin + axis.along * high)});
            }
        }
    }
    return lines;
}

}  // namespace

const ProjectedEdge* DrawingView::lineOf(const topo::TopologyID& feature) const {
    const auto isSeen = [](const ProjectedEdge& e) {
        return !e.covered && e.visibility == ProjectedEdge::Visibility::Visible;
    };
    const ProjectedEdge* best = nullptr;
    for (const ProjectedEdge& e : edges) {
        if (e.sourceEdge != feature) continue;
        const bool isBetter =
            best == nullptr ||
            (isSeen(e) != isSeen(*best) ? isSeen(e) : e.length() > best->length());
        if (isBetter) best = &e;
    }
    return best;
}

/// The views made of some bodies, the last few of them, each by its camera; a section by the
/// spacing of its hatch too (0 for any other view).
struct DrawnBodies::Kept {
    static constexpr std::size_t kMost = 64;
    struct View {
        ViewProjection camera;
        double spacing = 0.0;
        DrawingView view;
    };
    std::mutex mutex;
    std::deque<View> views;

    /// The view kept for @p camera and @p spacing, or what @p make makes.
    template <typename Make>
    DrawingView get(const ViewProjection& camera, double spacing, const Make& make) {
        const auto isSame = [](const math::Vec3& a, const math::Vec3& b) {
            return a.x == b.x && a.y == b.y && a.z == b.z;
        };
        const std::scoped_lock lock(mutex);
        const auto found = std::find_if(views.begin(), views.end(), [&](const View& v) {
            return isSame(v.camera.origin, camera.origin) && isSame(v.camera.dir, camera.dir) &&
                   isSame(v.camera.up, camera.up) && v.spacing == spacing;
        });
        if (found != views.end()) return found->view;
        views.push_back({camera, spacing, make()});
        if (views.size() > kMost) views.pop_front();
        return views.back().view;
    }
};

DrawnBodies::DrawnBodies(std::vector<const topo::Solid*> solids)
    : m_solids(std::move(solids)), m_kept(std::make_shared<Kept>()) {
    for (const topo::Solid*& solid : m_solids) {
        if (solid == nullptr || exact::hasExactForm(*solid)) continue;
        std::string why;
        std::shared_ptr<const topo::Solid> flat = exact::flatFaced(*solid, &why);
        if (!flat) {
            if (m_problem.empty()) m_problem = why;
            continue;
        }
        solid = flat.get();
        m_made.push_back(std::move(flat));
    }
}

DrawingView DrawingGenerator::makeView(const DrawnBodies& bodies,
                                       const ViewProjection& projection) {
    return bodies.m_kept->get(projection, 0.0, [&] {
        DrawingView dv;
        dv.projection = projection;
        exact::LineDrawing lines = exact::drawn(bodies.solids(), projection);
        dv.edges = std::move(lines.edges);
        dv.problem = bodies.problem().empty() ? lines.problem : bodies.problem();
        if (!dv.edges.empty()) dv.centreLines = centreLinesOf(bodies.solids(), projection);
        computeBounds(dv);
        return dv;
    });
}

DrawingView DrawingGenerator::makeView(const DrawnBodies& bodies, StandardView view) {
    DrawingView dv = makeView(bodies, DrawingProjection::standardView(view));
    dv.kind = view;
    return dv;
}

DrawingView DrawingGenerator::auxiliaryView(const DrawnBodies& bodies, const math::Vec3& faceNormal,
                                            const math::Vec3& up) {
    // Look opposite the outward normal so the face faces the viewer.
    ViewProjection view;
    view.origin = math::Vec3(0.0, 0.0, 0.0);
    view.dir = -faceNormal;
    view.up = up;
    return makeView(bodies, view);
}

DrawingView DrawingGenerator::sectionView(const DrawnBodies& bodies, const math::Vec3& point,
                                          const math::Vec3& normal, double hatchSpacing) {
    const auto cutThere = [&] {
        DrawingView dv;
        dv.role = ViewRole::Section;
        exact::SectionDrawing cut = exact::drawnCut(bodies.solids(), point, normal, hatchSpacing);
        dv.projection = cut.view;
        dv.edges = std::move(cut.edges);
        dv.sectionHatch = std::move(cut.hatch);
        dv.problem = bodies.problem().empty() ? cut.problem : bodies.problem();
        computeBounds(dv);
        return dv;
    };
    if (!(hatchSpacing > 0.0)) return cutThere();
    return bodies.m_kept->get({point, normal, {}}, hatchSpacing, cutThere);
}

std::optional<ViewProjection> DrawingGenerator::auxiliaryProjection(const ViewProjection& from,
                                                                    const math::Vec2& a,
                                                                    const math::Vec2& b,
                                                                    const math::Vec2& centre,
                                                                    bool flip) {
    const math::Vec2 along{b.x - a.x, b.y - a.y};
    const double length = std::hypot(along.x, along.y);
    if (!std::isfinite(length) || length < 1e-9) return std::nullopt;
    const math::Vec2 e{along.x / length, along.y / length};
    const math::Vec2 middle{(a.x + b.x) / 2.0, (a.y + b.y) / 2.0};
    // Square to the line, away from the view's middle: the viewer stands
    // outside it. A line through the middle is seen from above it, or from
    // its right when it runs up the view.
    math::Vec2 n{-e.y, e.x};
    double side = (middle.x - centre.x) * n.x + (middle.y - centre.y) * n.y;
    if (!std::isfinite(side) || std::abs(side) < 1e-9 * std::max(1.0, length)) {
        side = std::abs(n.y) > 1e-12 ? n.y : n.x;
    }
    if ((side < 0.0) != flip) n = {-n.x, -n.y};

    const auto [right, up] = DrawingProjection::axes(from);
    const math::Vec3 depth = from.dir.normalized();  // into the view it is taken from
    const math::Vec3 edge = right * e.x + up * e.y;
    const math::Vec3 out = right * n.x + up * n.y;
    ViewProjection view;
    view.origin = from.origin + right * middle.x + up * middle.y;
    view.dir = out * -1.0;
    // Folded out about the line: along it on the paper is along it on the
    // part, and away from it on the paper is deeper into the view it is
    // taken from. The paper's up is e.y along it and n.y away from it.
    view.up = edge * e.y + depth * n.y;
    return view;
}

Drawing DrawingGenerator::standardViews(const DrawnBodies& bodies, double gap) {
    DrawingView front = makeView(bodies, StandardView::Front);
    DrawingView top = makeView(bodies, StandardView::Top);
    DrawingView right = makeView(bodies, StandardView::Right);
    DrawingView iso = makeView(bodies, StandardView::Isometric);

    // Lay out on a 2x2 grid anchored at the front view's lower-left, sized by the
    // front view so the columns/rows never overlap:
    //   top   | iso
    //   ------+------
    //   front | right
    const double colGap = front.width() + gap;
    const double rowGap = front.height() + gap;

    front.placement = {0.0, 0.0};
    right.placement = {colGap, 0.0};
    top.placement = {0.0, rowGap};
    iso.placement = {colGap, rowGap};

    Drawing d;
    d.views = {front, top, right, iso};
    return d;
}

const std::vector<double>& DrawingGenerator::standardScales() {
    static const std::vector<double> scales{10.0, 5.0, 2.0, 1.0, 0.5, 0.2, 0.1, 0.05, 0.02, 0.01};
    return scales;
}

std::string DrawingGenerator::scaleName(double scale) {
    const auto whole = [](double v) {
        const double r = std::round(v);
        if (std::abs(v - r) < 1e-9) return std::to_string(static_cast<long long>(r));
        // Not a standard scale: as few digits as say it ("2.5", not "2.500000"),
        // with a point. printf followed the C locale Qt sets: "2,5:1".
        std::ostringstream text;
        text.imbue(std::locale::classic());
        text << std::setprecision(4) << v;
        return text.str();
    };
    if (scale >= 1.0) return whole(scale) + ":1";
    return "1:" + whole(1.0 / scale);
}

std::optional<DrawingBalloon> DrawingGenerator::balloonFor(const DrawingView& view,
                                                           const std::string& namePrefix,
                                                           int item) {
    const ProjectedEdge* best = nullptr;
    double longest = 0.0;
    for (const ProjectedEdge& e : view.edges) {
        if (e.sourceEdge.tag().compare(0, namePrefix.size(), namePrefix) != 0) continue;
        if (e.covered || e.visibility != ProjectedEdge::Visibility::Visible) continue;
        const double length = e.length();
        if (length > longest) {
            longest = length;
            best = &e;
        }
    }
    if (best == nullptr) return std::nullopt;

    DrawingBalloon balloon;
    balloon.item = item;
    balloon.feature = best->sourceEdge;
    const math::Vec2 tip = view.toSheet(best->at(0.5));
    const math::Vec2 low = view.placement;
    const math::Vec2 high{low.x + view.sheetWidth(), low.y + view.sheetHeight()};
    // Straight out from the side of the view nearest the tip, and clear of
    // it: the leader short, and the circle off the view whatever the angle.
    const std::array<std::pair<double, math::Vec2>, 4> sides{{
        {tip.x - low.x, {-1.0, 0.0}},
        {high.x - tip.x, {1.0, 0.0}},
        {tip.y - low.y, {0.0, -1.0}},
        {high.y - tip.y, {0.0, 1.0}},
    }};
    const auto nearest = std::min_element(
        sides.begin(), sides.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    constexpr double kClearance = 8.0;
    balloon.offset =
        nearest->second * (std::max(nearest->first, 0.0) + kClearance + balloon.radius);
    return balloon;
}

Drawing DrawingGenerator::sheetLayout(const DrawnBodies& bodies, const Sheet& sheet,
                                      const TitleBlock& titleBlock, double gap, double* chosenScale,
                                      double fixedScale) {
    DrawingView front = makeView(bodies, StandardView::Front);
    DrawingView top = makeView(bodies, StandardView::Top);
    DrawingView right = makeView(bodies, StandardView::Right);
    DrawingView iso = makeView(bodies, StandardView::Isometric);

    // The space the views have: inside the margin, above the title block.
    const double x0 = sheet.margin + gap;
    const double y0 = sheet.margin + titleBlock.height + gap;
    const double spaceW = sheet.widthMm() - sheet.margin - gap - x0;
    const double spaceH = sheet.heightMm() - sheet.margin - gap - y0;

    // A two-by-two grid: Front and Top share a column (their x agrees), Front
    // and Right a row (their z agrees).
    const double col1 = std::max(front.width(), top.width());
    const double col2 = std::max(right.width(), iso.width());
    const double row1 = std::max(front.height(), right.height());
    const double row2 = std::max(top.height(), iso.height());
    double scale = standardScales().back();
    if (std::isfinite(fixedScale) && fixedScale > 0.0) {
        scale = fixedScale;
    } else {
        for (const double s : standardScales()) {
            if (s * (col1 + col2) + gap <= spaceW && s * (row1 + row2) + gap <= spaceH) {
                scale = s;
                break;
            }
        }
    }
    const double usedW = scale * (col1 + col2) + gap;
    const double usedH = scale * (row1 + row2) + gap;
    const double left = x0 + std::max(0.0, (spaceW - usedW) / 2.0);
    const double bottom = y0 + std::max(0.0, (spaceH - usedH) / 2.0);
    front.placement = {left, bottom};
    right.placement = {left + scale * col1 + gap, bottom};
    top.placement = {left, bottom + scale * row1 + gap};
    iso.placement = {left + scale * col1 + gap, bottom + scale * row1 + gap};

    Drawing d;
    d.views = {front, top, right, iso};
    for (DrawingView& v : d.views) {
        v.scale = scale;
        v.showTangentEdges = false;
    }
    if (chosenScale != nullptr) *chosenScale = scale;
    return d;
}

std::pair<math::Vec2, math::Vec2> DrawingView::sheetFootprint() const {
    const math::Vec2 low = placement;
    const math::Vec2 high{placement.x + sheetWidth(), placement.y + sheetHeight()};
    const double caption = label.empty() ? 0.0 : kCaptionRoom;
    return {{low.x, low.y - caption}, high};
}

math::Vec2 DrawingGenerator::freePlacement(const Drawing& drawing, const DrawingView& view,
                                           const Sheet& sheet, const TitleBlock& titleBlock,
                                           double gap, bool* fits) {
    // The footprint wanted, as an offset from the view's placement.
    const double caption = view.label.empty() ? 0.0 : DrawingView::kCaptionRoom;
    const double w = view.sheetWidth();
    const double h = view.sheetHeight() + caption;

    // What is taken: the views with their captions, and the title block.
    struct Box {
        double x0, y0, x1, y1;
    };
    std::vector<Box> taken;
    for (const DrawingView& v : drawing.views) {
        const auto [low, high] = v.sheetFootprint();
        taken.push_back({low.x, low.y, high.x, high.y});
    }
    const double right = sheet.widthMm() - sheet.margin;
    taken.push_back(
        {right - titleBlock.width, sheet.margin, right, sheet.margin + titleBlock.height});

    const double minX = sheet.margin + gap;
    const double minY = sheet.margin + gap;
    const double maxX = sheet.widthMm() - sheet.margin - gap;
    const double maxY = sheet.heightMm() - sheet.margin - gap;
    const auto clear = [&](double x, double y) {
        if (x < minX - 1e-9 || y < minY - 1e-9 || x + w > maxX + 1e-9 || y + h > maxY + 1e-9) {
            return false;
        }
        for (const Box& b : taken) {
            if (x < b.x1 + gap - 1e-9 && b.x0 - gap < x + w - 1e-9 && y < b.y1 + gap - 1e-9 &&
                b.y0 - gap < y + h - 1e-9) {
                return false;
            }
        }
        return true;
    };

    // Candidates: against the border, and beside each thing taken.
    std::vector<double> xs{minX, maxX - w};
    std::vector<double> ys{maxY - h, minY};
    for (const Box& b : taken) {
        xs.push_back(b.x1 + gap);
        xs.push_back(b.x0 - gap - w);
        ys.push_back(b.y1 + gap);
        ys.push_back(b.y0 - gap - h);
    }
    std::sort(xs.begin(), xs.end());
    std::sort(ys.begin(), ys.end(), std::greater<>());
    for (const double y : ys) {
        for (const double x : xs) {
            if (clear(x, y)) {
                if (fits != nullptr) *fits = true;
                return {x, y + caption};
            }
        }
    }
    if (fits != nullptr) *fits = false;
    return {sheet.widthMm() + gap, maxY - h + caption};  // beside the sheet
}

DrawingView DrawingGenerator::detailView(const DrawingView& source, const math::Vec2& center,
                                         double radius) {
    DrawingView dv;
    dv.kind = source.kind;
    dv.projection = source.projection;
    dv.problem = source.problem;

    const double r2 = radius * radius;
    for (const ProjectedEdge& e : source.edges) {
        if (e.curve) {
            for (ProjectedEdge& part : cropped(e, center, radius)) {
                dv.edges.push_back(std::move(part));
            }
            continue;
        }
        ProjectedEdge part = e;
        if (clipToCircle(e.a, e.b, center, r2, part.a, part.b)) dv.edges.push_back(std::move(part));
    }
    for (const auto& [a, b] : source.centreLines) {
        math::Vec2 clippedA;
        math::Vec2 clippedB;
        if (clipToCircle(a, b, center, r2, clippedA, clippedB)) {
            dv.centreLines.emplace_back(clippedA, clippedB);
        }
    }

    computeBounds(dv);
    return dv;
}

}  // namespace hz::model
