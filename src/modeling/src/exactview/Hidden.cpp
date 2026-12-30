#include "Hidden.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <memory>
#include <optional>
#include <tuple>
#include <utility>

#include "../exactboolean/Extents.h"
#include "../exactboolean/Probe.h"
#include "Close.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/RTree.h"

namespace hz::model::exact {

using math::BoundingBox;
using math::Vec3;
using Kind = ProjectedEdge::Kind;

namespace {

/// How far beside a curve the lines of sight go, in tolerances: far enough for its own edge not to
/// be in their way, and nearer than anything one could draw.
constexpr std::array<double, 3> kBeside = {10.0, 30.0, 4.0};
/// Where along a stretch: well off its middle, where a part that is the same on both sides has
/// things in line.
constexpr std::array<double, 5> kAlong = {0.3319, 0.7013, 0.4871, 0.1207, 0.8923};
/// So many of them are asked, of those that tell.
constexpr std::size_t kAsked = 2;
/// And so many more where those differ.
constexpr int kMore = 16;
/// Curves that stay within so many tolerances of one another are one line where it cannot be told
/// otherwise: a fitted curve stands off by up to one.
constexpr double kClose = 4.0;
/// Where a curve is asked whether it runs along another from its end on: there, and a little on.
constexpr std::array<double, 2> kFromEnd = {0.0, 0.01};
/// Ends of stretches no farther apart in the view than this are one, in tolerances.
constexpr double kOneEnd = 2.0;

/// A stretch of a curve, by the parameter of its picture.
struct Range {
    double from = 0.0, to = 0.0;
};

/// A stretch that is seen or hidden all along.
struct Stretch {
    double from = 0.0, to = 0.0;
    bool visible = false;
};

/// A curve of one of the bodies.
struct Strand {
    const ViewCurve* curve = nullptr;
    /// The curve's piece, a B-spline cut to it. What asks for the nearest place on one, or for
    /// where two cross, has it run on past its range, and there it may come back across itself.
    FlatPiece flat;
    std::size_t body = 0;
    BoundingBox box;         ///< in the view, z being the height
    std::vector<double> at;  ///< where it may change, by the parameter of its picture
    std::vector<Stretch> seen;
    std::vector<Range> under;  ///< where another line lies over it

    const FlatPiece& piece() const { return flat; }
    /// Whether what is behind its face comes into view along it.
    bool isBorder() const { return curve->bounds() && !curve->covered; }
    /// Whether a face is in view beside it that its own body does not cover for certain.
    bool mayBeSeen() const {
        return !curve->covered && (curve->left.has_value() || curve->right.has_value());
    }
};

/// Where the pictures of two curves meet: at places, and along stretches.
struct Meeting {
    struct Place {
        double a = 0.0, b = 0.0;
    };
    struct Shared {
        Range a, b;  ///< b's the place of a's ends: from may be past to
    };
    std::vector<Place> places;
    std::vector<Shared> shared;
};

/// A face, by its body and its place in that.
struct FaceAt {
    std::size_t body = 0, face = 0;
};

/// @p box as the view has it, z being the height.
BoundingBox turned(const BoundingBox& box, const ViewPlane& plane) {
    BoundingBox out;
    for (int k = 0; k < 8; ++k) {
        const Vec3 corner((k & 1) != 0 ? box.max().x : box.min().x,
                          (k & 2) != 0 ? box.max().y : box.min().y,
                          (k & 4) != 0 ? box.max().z : box.min().z);
        const Vec3 at = plane.flat(corner);
        out.expand(Vec3(at.x, at.y, plane.height(corner)));
    }
    return out;
}

/// Where two straight lines of a view, from @p a0 to @p a1 and from @p b0 to @p b1, meet or run
/// together within @p tolerance: by the parts of the way along each.
void meetLines(const Vec3& a0, const Vec3& a1, const Vec3& b0, const Vec3& b1, double tolerance,
               Meeting& out) {
    const Vec3 a = a1 - a0;
    const double long1 = a.length();
    const double long2 = (b1 - b0).length();
    if (!(long1 > 0.0) || !(long2 > 0.0)) return;
    const Vec3 way = a / long1;
    // The ends of b along a and to its left.
    const auto along = [&](const Vec3& p) { return (p - a0).dot(way); };
    const auto off = [&](const Vec3& p) { return way.cross(p - a0).z; };
    const double u0 = along(b0);
    const double u1 = along(b1);
    const double e0 = off(b0);
    const double e1 = off(b1);
    const double from = std::max(0.0, std::min(u0, u1));
    const double to = std::min(long1, std::max(u0, u1));
    if (to - from > tolerance) {
        const auto part = [&](double u) { return (u - u0) / (u1 - u0); };
        const auto apart = [&](double u) { return std::abs(e0 + (e1 - e0) * part(u)); };
        if (apart(from) <= tolerance && apart(to) <= tolerance) {
            out.shared.push_back({{from / long1, to / long1}, {part(from), part(to)}});
            return;
        }
    }
    const double turn = e0 - e1;
    if (!(std::abs(turn) > 0.0)) return;
    const double f = e0 / turn;
    const double u = u0 + (u1 - u0) * f;
    const double slack = tolerance / long2;
    if (f < -slack || f > 1.0 + slack || u < -tolerance || u > long1 + tolerance) return;
    out.places.push_back({std::clamp(u / long1, 0.0, 1.0), std::clamp(f, 0.0, 1.0)});
}

class Hider {
public:
    Hider(const std::vector<Operand>& bodies, const ViewPlane& plane,
          const math::ModelTolerance& tolerance)
        : bodies_(bodies), plane_(plane), tolerance_(tolerance), linear_(tolerance.linear) {}

    ViewLines find() {
        for (const Operand& body : bodies_) curves_.push_back(curvesOf(body, plane_, tolerance_));
        for (std::size_t b = 0; b < bodies_.size(); ++b) {
            note(curves_[b].problem);
            for (const ViewCurve& curve : curves_[b].curves) addStrand(b, curve);
        }
        layOutFaces();
        meetEveryTwo();
        for (std::size_t b = 0; b + 1 < bodies_.size(); ++b) {
            for (std::size_t c = b + 1; c < bodies_.size(); ++c) goThrough(b, c);
        }
        for (Strand& strand : strands_) look(strand);
        for (const auto& [a, b, shared] : shared_) cover(strands_[a], strands_[b], shared);
        gather();
        return std::move(out_);
    }

private:
    void note(const std::string& problem) {
        if (out_.problem.empty()) out_.problem = problem;
    }

    void addStrand(std::size_t body, const ViewCurve& curve) {
        Strand strand;
        strand.curve = &curve;
        strand.body = body;
        strand.flat = curve.piece;
        if (curve.piece.curve->kind() == geo::CurveKind::Nurbs) {
            strand.flat.curve = curve.piece.curve->toNurbs(curve.piece.lo, curve.piece.hi);
        }
        const FlatPiece& piece = strand.flat;
        const BoundingBox flat = curveBounds(*piece.curve, piece.lo, piece.hi);
        const BoundingBox high = turned(curveBounds(*piece.space, piece.from, piece.to), plane_);
        strand.box = grown(BoundingBox(Vec3(flat.min().x, flat.min().y, high.min().z),
                                       Vec3(flat.max().x, flat.max().y, high.max().z)),
                           2.0 * linear_);
        strands_.push_back(std::move(strand));
    }

    /// The faces that may be in front of something, in the view.
    void layOutFaces() {
        std::vector<std::pair<FaceAt, BoundingBox>> boxes;
        for (std::size_t b = 0; b < bodies_.size(); ++b) {
            for (std::size_t f = 0; f < bodies_[b].faces.size(); ++f) {
                if (curves_[b].edgeOn[f] != 0) continue;
                const BoundingBox box =
                    grown(turned(bodies_[b].faces[f].bounds, plane_), 2.0 * linear_);
                boxes.emplace_back(FaceAt{b, f}, box);
                top_ = boxes.size() == 1 ? box.max().z : std::max(top_, box.max().z);
                bottom_ = boxes.size() == 1 ? box.min().z : std::min(bottom_, box.min().z);
            }
        }
        faces_.load(std::move(boxes));
    }

    double heightAt(const Strand& strand, double s) const {
        return plane_.height(strand.piece().placeAt(s));
    }

    // --- Where curves meet in the view ----------------------------------------------------------

    void meetEveryTwo() {
        std::vector<std::pair<std::size_t, BoundingBox>> boxes;
        for (std::size_t i = 0; i < strands_.size(); ++i) boxes.emplace_back(i, strands_[i].box);
        math::RTree<std::size_t> index;
        index.load(std::move(boxes));
        constexpr double kFar = 1e300;
        for (std::size_t i = 0; i < strands_.size(); ++i) {
            const BoundingBox& box = strands_[i].box;
            // Whatever lies over or under it.
            const BoundingBox column(Vec3(box.min().x, box.min().y, -kFar),
                                     Vec3(box.max().x, box.max().y, kFar));
            std::vector<std::size_t> near = index.query(column);
            std::sort(near.begin(), near.end());
            for (const std::size_t k : near) {
                if (k > i) meetTwo(i, k);
            }
        }
    }

    /// Whether @p front, where it meets @p strand in the view, may hide some of that.
    static bool mayHide(const Strand& front, const Strand& strand) {
        return front.isBorder() && strand.mayBeSeen() && front.box.max().z >= strand.box.min().z;
    }

    /// How far off the height of @p strand at @p s may be: it is as far off in the view as the
    /// tolerance lets a place be, and where it goes up steeply, as beside a cusp, that is more.
    double heightRoom(const Strand& strand, double s) const {
        const Vec3 way = strand.piece().space->derivatives(strand.piece().timeAt(s)).d1;
        const double wide = plane_.flatWay(way).length();
        const double up = std::abs(way.dot(plane_.toViewer));
        return 4.0 * linear_ * (1.0 + (wide > 0.0 ? up / wide : up > 0.0 ? 1e300 : 0.0));
    }

    void meetTwo(std::size_t i, std::size_t k) {
        Strand& a = strands_[i];
        Strand& b = strands_[k];
        const bool cuts = mayHide(a, b) || mayHide(b, a);
        if (!cuts && !mayRunTogether(a, b)) return;
        const Meeting met = meet(a.piece(), b.piece());
        const auto room = [&](double s, double t) { return heightRoom(a, s) + heightRoom(b, t); };
        for (const Meeting::Place& p : met.places) {
            const double over = heightAt(a, p.a) - heightAt(b, p.b);
            const double close = room(p.a, p.b);
            if (mayHide(a, b) && over > -close) b.at.push_back(p.b);
            if (mayHide(b, a) && over < close) a.at.push_back(p.a);
        }
        for (const Meeting::Shared& s : met.shared) {
            const double one = heightAt(a, s.a.from) - heightAt(b, s.b.from);
            const double two = heightAt(a, s.a.to) - heightAt(b, s.b.to);
            const double close = std::max(room(s.a.from, s.b.from), room(s.a.to, s.b.to));
            if (mayHide(a, b) && std::max(one, two) > -close) {
                b.at.insert(b.at.end(), {s.b.from, s.b.to});
            }
            if (mayHide(b, a) && std::min(one, two) < close) {
                a.at.insert(a.at.end(), {s.a.from, s.a.to});
            }
            shared_.emplace_back(i, k, s);
        }
    }

    /// Whether the pictures of @p a and @p b may run together somewhere: an end of one is then on
    /// the other, or each closes on itself.
    bool mayRunTogether(const Strand& a, const Strand& b) const {
        const auto isOn = [&](const FlatPiece& one, double s, const FlatPiece& other) {
            const Vec3 at = one.curve->evaluate(s);
            return nearestOn(*other.curve, other.lo, other.hi, at).distance <= 2.0 * linear_;
        };
        const FlatPiece& p = a.piece();
        const FlatPiece& q = b.piece();
        // A line has nothing in common with a conic but places.
        const auto isLine = [](const FlatPiece& piece) {
            return piece.curve->kind() == geo::CurveKind::Line;
        };
        const auto isConic = [](const FlatPiece& piece) {
            return piece.curve->kind() == geo::CurveKind::Circle ||
                   piece.curve->kind() == geo::CurveKind::Ellipse;
        };
        if ((isLine(p) && isConic(q)) || (isLine(q) && isConic(p))) return false;
        return isOn(p, p.lo, q) || isOn(p, p.hi, q) || isOn(q, q.lo, p) || isOn(q, q.hi, p);
    }

    Meeting meet(const FlatPiece& a, const FlatPiece& b) {
        Meeting met;
        const double wideA = a.hi - a.lo;
        const double wideB = b.hi - b.lo;
        if (a.curve->kind() == geo::CurveKind::Line && b.curve->kind() == geo::CurveKind::Line) {
            meetLines(a.curve->evaluate(a.lo), a.curve->evaluate(a.hi), b.curve->evaluate(b.lo),
                      b.curve->evaluate(b.hi), linear_, met);
            for (Meeting::Place& p : met.places) p = {a.lo + wideA * p.a, b.lo + wideB * p.b};
            for (Meeting::Shared& s : met.shared) {
                s.a = {a.lo + wideA * s.a.from, a.lo + wideA * s.a.to};
                s.b = {b.lo + wideB * s.b.from, b.lo + wideB * s.b.to};
            }
            return met;
        }

        // Two of one picture, as are the two rims of a hole seen along what it goes through, are
        // looked at first: that they are takes long to find out the other way.
        const auto isFitted = [](const FlatPiece& piece) {
            return piece.curve->kind() == geo::CurveKind::Nurbs;
        };
        if (isFitted(a) || isFitted(b)) {
            if (const auto on = allAlong(a, b)) {
                met.shared.push_back({{a.lo, a.hi}, *on});
                return met;
            }
            if (const auto on = allAlong(b, a)) {
                Meeting::Shared s{*on, {b.lo, b.hi}};
                if (s.a.from > s.a.to) {
                    std::swap(s.a.from, s.a.to);
                    std::swap(s.b.from, s.b.to);
                }
                met.shared.push_back(s);
                return met;
            }
            if (startTogether(a, b)) {
                const auto close = closeStretches(a, b, 0.5 * kClose * linear_);
                if (std::all_of(close.begin(), close.end(),
                                [](const CloseStretch& one) { return one.together; })) {
                    return meetingOf(close);
                }
            }
        }

        const auto found =
            geo::intersect::intersect(*a.curve, {a.lo, a.hi}, *b.curve, {b.lo, b.hi}, tolerance_);
        if (!found.problem.empty()) return meetingOf(closeStretches(a, b, kClose * linear_));
        for (const auto& p : found.points) met.places.push_back({p.tA, p.tB});
        for (const auto& o : found.overlaps) {
            Meeting::Shared s{{o.onA.min, o.onA.max}, {o.onB.min, o.onB.max}};
            if (!o.sameDirection) std::swap(s.b.from, s.b.to);
            met.shared.push_back(s);
        }
        return met;
    }

    /// Where on @p to all of @p one runs: from the place of its start to that of its end. None
    /// where it does not, or passes the start of one that closes on itself.
    std::optional<Range> allAlong(const FlatPiece& one, const FlatPiece& to) const {
        // Where most do not, first.
        constexpr int kPlaces = 32;
        std::array<double, kPlaces + 1> at{};
        const auto isOn = [&](int k) {
            const Vec3 point = one.curve->evaluate(one.lo + (one.hi - one.lo) * k / kPlaces);
            const Nearest near = nearestOn(*to.curve, to.lo, to.hi, point);
            at[static_cast<std::size_t>(k)] = near.t;
            return near.distance <= 0.5 * kClose * linear_;
        };
        if (!isOn(kPlaces / 2) || !isOn(0)) return std::nullopt;
        for (int k = 1; k <= kPlaces; ++k) {
            if (k != kPlaces / 2 && !isOn(k)) return std::nullopt;
        }
        const bool goesOn = std::is_sorted(at.begin(), at.end());
        if (!goesOn && !std::is_sorted(at.rbegin(), at.rend())) return std::nullopt;
        return Range{at.front(), at.back()};
    }

    /// Whether an end of @p a or of @p b is on the other, and so is what comes next to it: as it is
    /// where the two run together, and not where one goes on from the other.
    bool startTogether(const FlatPiece& a, const FlatPiece& b) const {
        const auto isSo = [&](const FlatPiece& one, double end, double next, const FlatPiece& to) {
            return std::all_of(kFromEnd.begin(), kFromEnd.end(), [&](double part) {
                const Vec3 at = one.curve->evaluate(end + part * (next - end));
                return nearestOn(*to.curve, to.lo, to.hi, at).distance <= 0.5 * kClose * linear_;
            });
        };
        return isSo(a, a.lo, a.hi, b) || isSo(a, a.hi, a.lo, b) || isSo(b, b.lo, b.hi, a) ||
               isSo(b, b.hi, b.lo, a);
    }

    /// The meeting of two curves that come close at @p stretches. Where geo::intersect cannot tell
    /// whether they cross or run together, as in a view along a round face's axis, whose own edges
    /// all run along its rim, but fitted, a place too many does no harm: all are taken.
    static Meeting meetingOf(const std::vector<CloseStretch>& stretches) {
        Meeting met;
        for (const CloseStretch& one : stretches) {
            if (one.together) {
                met.shared.push_back({{one.from, one.to}, {one.otherFrom, one.otherTo}});
            } else {
                met.places.push_back({one.from, one.otherFrom});
                met.places.push_back({one.to, one.otherTo});
            }
        }
        return met;
    }

    /// Cuts the curves of the bodies @p b and @p c where they go through the other's faces.
    void goThrough(std::size_t b, std::size_t c) {
        if (!grown(bodies_[b].bounds, linear_).intersects(bodies_[c].bounds)) return;
        for (Strand& strand : strands_) {
            if (!strand.mayBeSeen() || (strand.body != b && strand.body != c)) continue;
            const Operand& other = bodies_[strand.body == b ? c : b];
            const FlatPiece& piece = strand.piece();
            const BoundingBox box = grown(curveBounds(*piece.space, piece.from, piece.to), linear_);
            for (const std::size_t f : other.index.query(box)) {
                const FaceDomain& face = other.faces[f];
                const auto met =
                    geo::intersect::intersect(*piece.space, {piece.from, piece.to},
                                              face.face->exactSurface, face.box, tolerance_);
                if (!met.problem.empty()) {
                    note("a curve of the view where it goes through face " + nameOf(*face.face) +
                         ": " + met.problem);
                }
                for (const auto& p : met.points) strand.at.push_back(piece.partAt(p.t));
                for (const auto& o : met.overlaps) {
                    strand.at.insert(strand.at.end(), {piece.partAt(o.t0), piece.partAt(o.t1)});
                }
            }
        }
    }

    // --- What is seen ---------------------------------------------------------------------------

    /// Whether @p piece goes farther in the view than what makes two ends one, from @p from to
    /// @p to.
    bool isLong(const FlatPiece& piece, double from, double to) const {
        if (!(to > from)) return false;
        const Vec3 a = piece.curve->evaluate(from);
        const auto apart = [&](double s) { return (piece.curve->evaluate(s) - a).length(); };
        const double least = kOneEnd * linear_;
        return apart(to) > least || apart(from + 0.4871 * (to - from)) > least;
    }

    void look(Strand& strand) {
        const FlatPiece& piece = strand.piece();
        if (!strand.mayBeSeen()) {
            strand.seen.push_back({piece.lo, piece.hi, false});
            return;
        }
        std::sort(strand.at.begin(), strand.at.end());
        double from = piece.lo;
        strand.at.push_back(piece.hi);
        for (const double to : strand.at) {
            if (!isLong(piece, from, to)) continue;
            judge(strand, from, to);
            from = to;
        }
        if (strand.seen.empty()) judge(strand, piece.lo, piece.hi);
        strand.seen.back().to = piece.hi;
    }

    enum class Verdict { Seen, Hidden, Unclear };

    /// Notes whether @p strand is seen from @p from to @p to, between which nothing that is in
    /// front of it begins or ends. What comes within a few tolerances of that, at a corner or where
    /// it all but touches the strand, makes one place tell another thing than the rest: several are
    /// asked, and where two differ the strand is divided between them.
    void judge(Strand& strand, double from, double to) {
        struct Told {
            double at = 0.0;
            bool seen = false;
        };
        if (nothingIsOver(strand, from, to)) {
            strand.seen.push_back({from, to, true});
            return;
        }
        std::vector<Told> told;
        std::vector<double> untold;
        for (const double part : kAlong) {
            const double s = from + part * (to - from);
            const Verdict verdict = besideOf(strand, s);
            if (verdict == Verdict::Unclear) {
                untold.push_back(s);
            } else {
                told.push_back({s, verdict == Verdict::Seen});
            }
            if (told.size() == kAsked) break;
        }
        if (told.empty()) ++out_.unclear;
        for (const double s : untold) {
            if (told.size() >= kAsked) break;
            told.push_back({s, isClear(strand, s)});
        }
        const auto seenAt = [&](double s) {
            const Verdict verdict = besideOf(strand, s);
            return verdict == Verdict::Unclear ? isClear(strand, s) : verdict == Verdict::Seen;
        };
        if (std::any_of(told.begin(), told.end(),
                        [&](const Told& one) { return one.seen != told.front().seen; })) {
            for (int k = 0; k < kMore; ++k) {
                const double s = from + (k + 0.5) / kMore * (to - from);
                told.push_back({s, seenAt(s)});
            }
        }
        std::sort(told.begin(), told.end(),
                  [](const Told& a, const Told& b) { return a.at < b.at; });
        for (std::size_t k = 0; k + 1 < told.size(); ++k) {
            if (told[k].seen == told[k + 1].seen) continue;
            double lo = told[k].at;
            double hi = told[k + 1].at;
            while (isLong(strand.piece(), lo, hi)) {
                const double middle = 0.5 * (lo + hi);
                if (!(middle > lo && middle < hi)) break;
                (seenAt(middle) == told[k].seen ? lo : hi) = middle;
            }
            strand.seen.push_back({from, hi, told[k].seen});
            from = hi;
        }
        strand.seen.push_back({from, to, told.back().seen});
    }

    /// Whether no face reaches over @p strand between @p from and @p to but flat ones that it is an
    /// edge of: those are not in front of it.
    bool nothingIsOver(const Strand& strand, double from, double to) const {
        const ViewCurve& curve = *strand.curve;
        const FlatPiece& piece = strand.piece();
        const BoundingBox flat = curveBounds(*piece.curve, from, to);
        const double t0 = piece.timeAt(from);
        const double t1 = piece.timeAt(to);
        const BoundingBox high =
            turned(curveBounds(*piece.space, std::min(t0, t1), std::max(t0, t1)), plane_);
        const std::vector<FaceAt> over =
            faces_.query(BoundingBox(Vec3(flat.min().x, flat.min().y, high.min().z),
                                     Vec3(flat.max().x, flat.max().y, top_ + linear_)));
        return std::all_of(over.begin(), over.end(), [&](const FaceAt& f) {
            return f.body == strand.body && (curve.left == f.face || curve.right == f.face) &&
                   bodies_[f.body].faces[f.face].face->exactSurface->kind() ==
                       geo::SurfaceKind::Plane;
        });
    }

    /// Whether @p strand is seen at @p s, by what is near beside it there.
    Verdict besideOf(const Strand& strand, double s) {
        for (const double beside : kBeside) {
            const Verdict verdict = besideOf(strand, s, beside);
            if (verdict != Verdict::Unclear) return verdict;
        }
        return Verdict::Unclear;
    }

    /// Whether @p strand is seen at @p s, by what is @p beside tolerances from there: it is where a
    /// face of its own is. One that is all but edge on is met far down it, and what hides it there
    /// need not hide the strand.
    Verdict besideOf(const Strand& strand, double s, double beside) {
        const ViewCurve& curve = *strand.curve;
        // An edge may stand off its face by its own tolerance.
        const double own =
            curve.edge != nullptr ? tolerance_.effective(curve.edge->tolerance) : linear_;
        const Vec3 at = strand.piece().curve->evaluate(s);
        const Vec3 way = strand.piece().curve->derivatives(s).d1;
        const double fast = way.length();
        if (!(fast > 0.0)) return Verdict::Unclear;
        const Vec3 left(-way.y / fast, way.x / fast, 0.0);
        const double high = heightAt(strand, s);
        Verdict all = Verdict::Unclear;
        for (const bool onLeft : {true, false}) {
            const std::optional<std::size_t>& face = onLeft ? curve.left : curve.right;
            if (!face) continue;
            const Verdict verdict =
                sight({strand.body, *face}, at + left * (onLeft ? beside * own : -beside * own),
                      high, beside * own);
            if (verdict == Verdict::Seen) return verdict;
            if (verdict == Verdict::Hidden) all = verdict;
        }
        return all;
    }

    /// The line of sight at @p at in the view, down from above everything.
    geo::LineCurve sightAt(const Vec3& at) const {
        return {plane_.place(at, top_), plane_.toViewer * -1.0};
    }

    /// Whether @p own, a face that comes to the height @p high no more than @p beside from @p at in
    /// the view, is the first thing seen there.
    Verdict sight(const FaceAt& own, const Vec3& at, double high, double beside) {
        ++out_.looks;
        const geo::LineCurve line = sightAt(at);
        const geo::Interval range{0.0, top_ - bottom_};
        const auto meetFace = [&](const FaceAt& f) {
            const FaceDomain& face = bodies_[f.body].faces[f.face];
            return geo::intersect::intersect(line, range, face.face->exactSurface, face.box,
                                             tolerance_);
        };
        // Where its own face is, the nearest to the curve of its places that look at the viewer.
        const FaceDomain& face = bodies_[own.body].faces[own.face];
        const auto mine = meetFace(own);
        std::optional<std::pair<double, double>> found;  // the height, and how the face leans there
        for (const auto& p : mine.points) {
            if (p.contact != geo::intersect::Contact::Crossing) continue;
            const double height = top_ - p.t;
            if (found && std::abs(found->first - high) <= std::abs(height - high)) continue;
            const double lean =
                face.face->exactSurface->normal(p.uv.x, p.uv.y).dot(plane_.toViewer) *
                (face.face->reversed ? -1.0 : 1.0);
            // It may be a part of the face that is far in front of the curve, or behind it. Where
            // the face turns from the viewer its height goes as the root of the distance from
            // there, which makes for twice the distance over the lean, and at a cusp for three
            // times that.
            if (!(lean > 0.0) || std::abs(height - high) * lean > 4.0 * beside) continue;
            if (pointInFace(face, p.uv, linear_) != Where::Inside) continue;
            found = {height, lean};
        }
        if (!found) return Verdict::Unclear;
        const double height = found->first;
        const double leaning = found->second;
        // What is in front of it by no more than the tolerance is in one place with it. Of two
        // faces that are both seen at a slant, one of which lies on the other, that is farther up.
        const double above = height + 2.0 * linear_;
        bool unclear = false;
        const auto hides = [&](const FaceDomain& other, const auto& met) {
            if (!met.overlaps.empty() || !met.problem.empty()) unclear = true;
            for (const auto& p : met.points) {
                if (!(top_ - p.t > above)) continue;
                const double slant = std::max(
                    leaning,
                    std::abs(
                        other.face->exactSurface->normal(p.uv.x, p.uv.y).dot(plane_.toViewer)));
                if (!((top_ - p.t - height) * slant > 2.0 * linear_)) continue;
                const Where where = pointInFace(other, p.uv, linear_);
                if (where == Where::Inside && p.contact == geo::intersect::Contact::Crossing) {
                    return true;
                }
                if (where != Where::Outside) unclear = true;
            }
            return false;
        };
        if (hides(face, mine)) return Verdict::Hidden;
        const BoundingBox column(Vec3(at.x, at.y, above), Vec3(at.x, at.y, top_ + linear_));
        std::vector<FaceAt> over = faces_.query(column);
        // What hid the last place first: most often it hides the next one too.
        const auto last = std::find_if(over.begin(), over.end(), [&](const FaceAt& f) {
            return f.body == hider_.body && f.face == hider_.face;
        });
        if (last != over.end()) std::iter_swap(over.begin(), last);
        for (const FaceAt& f : over) {
            if (f.body == own.body && f.face == own.face) continue;
            if (hides(bodies_[f.body].faces[f.face], meetFace(f))) {
                hider_ = f;
                return Verdict::Hidden;
            }
        }
        return unclear ? Verdict::Unclear : Verdict::Seen;
    }

    /// Whether anything is far in front of the height @p high at @p at in the view; unclear where
    /// all that is there is met on one of its edges.
    Verdict farInFront(const Vec3& at, double high) {
        ++out_.looks;
        const double above = high + 100.0 * linear_;
        const geo::LineCurve line = sightAt(at);
        const BoundingBox column(Vec3(at.x, at.y, above), Vec3(at.x, at.y, top_ + linear_));
        Verdict verdict = Verdict::Seen;
        for (const FaceAt& f : faces_.query(column)) {
            const FaceDomain& face = bodies_[f.body].faces[f.face];
            const auto met = geo::intersect::intersect(
                line, {0.0, top_ - bottom_}, face.face->exactSurface, face.box, tolerance_);
            for (const auto& p : met.points) {
                if (!(top_ - p.t > above)) continue;
                const Where where = pointInFace(face, p.uv, linear_);
                if (where == Where::Inside) return Verdict::Hidden;
                if (where == Where::On) verdict = Verdict::Unclear;
            }
        }
        return verdict;
    }

    /// Whether nothing is in front of @p strand itself at @p s: what is left to ask where no line
    /// beside it tells.
    bool isClear(const Strand& strand, double s) {
        const Vec3 at = strand.piece().curve->evaluate(s);
        const double high = heightAt(strand, s);
        const Verdict here = farInFront(at, high);
        if (here != Verdict::Unclear) return here == Verdict::Seen;
        // Right under an edge or a seam of what is in front: that goes on to both sides of it, or
        // ends there.
        const Vec3 way = strand.piece().curve->derivatives(s).d1;
        const double fast = way.length();
        if (!(fast > 0.0)) return true;
        const Vec3 left(-way.y / fast, way.x / fast, 0.0);
        for (const double beside : kBeside) {
            const Verdict one = farInFront(at + left * (beside * linear_), high);
            const Verdict other = farInFront(at - left * (beside * linear_), high);
            if (one == Verdict::Seen || other == Verdict::Seen) return true;
            if (one == Verdict::Hidden && other == Verdict::Hidden) return false;
        }
        return true;
    }

    // --- Lines that lie over one another --------------------------------------------------------

    /// The place on @p to of what is at @p s of @p from, whose pictures are one: @p there on the
    /// one is @p here on the other, end by end.
    static double across(const FlatPiece& from, const Range& here, double s, const FlatPiece& to,
                         const Range& there) {
        if (s == here.from) return there.from;
        if (s == here.to) return there.to;
        return nearestOn(*to.curve, std::min(there.from, there.to), std::max(there.from, there.to),
                         from.curve->evaluate(s))
            .t;
    }

    /// Notes which of @p a and @p b, whose pictures are one along @p shared, lies over the other.
    void cover(Strand& a, Strand& b, const Meeting::Shared& shared) const {
        const auto toB = [&](double s) {
            return across(a.piece(), shared.a, s, b.piece(), shared.b);
        };
        const auto toA = [&](double s) {
            return across(b.piece(), shared.b, s, a.piece(), shared.a);
        };
        for (const Stretch& one : a.seen) {
            const double lo = std::max(one.from, std::min(shared.a.from, shared.a.to));
            const double hi = std::min(one.to, std::max(shared.a.from, shared.a.to));
            if (!isLong(a.piece(), lo, hi)) continue;
            const double from = std::min(toB(lo), toB(hi));
            const double to = std::max(toB(lo), toB(hi));
            for (const Stretch& two : b.seen) {
                const double lo2 = std::max(two.from, from);
                const double hi2 = std::min(two.to, to);
                if (!isLong(b.piece(), lo2, hi2)) continue;
                const double middle = 0.5 * (lo2 + hi2);
                const double high = heightAt(b, middle);
                const double other = heightAt(a, toA(middle));
                if (isOver(a, one.visible, other, b, two.visible, high)) {
                    b.under.push_back({lo2, hi2});
                } else if (isOver(b, two.visible, high, a, one.visible, other)) {
                    a.under.push_back({std::min(toA(lo2), toA(hi2)), std::max(toA(lo2), toA(hi2))});
                }
            }
        }
    }

    /// Whether @p a, seen or not and at the height @p highA, is drawn over @p b, wherever that is:
    /// whichever of hidden lines and of smooth edges a view leaves out.
    bool isOver(const Strand& a, bool seenA, double highA, const Strand& b, bool seenB,
                double highB) const {
        const bool smoothA = a.curve->kind == Kind::Tangent;
        const bool smoothB = b.curve->kind == Kind::Tangent;
        if (smoothA && !smoothB) return false;
        if (seenA != seenB) return seenA;
        if (smoothA != smoothB) return smoothB;
        const bool edgeA = a.curve->kind == Kind::Edge;
        const bool edgeB = b.curve->kind == Kind::Edge;
        if (edgeA != edgeB) return edgeA;
        if (std::abs(highA - highB) > linear_) return highA > highB;
        return &a < &b;
    }

    // --- The lines ------------------------------------------------------------------------------

    /// A stretch of a curve in space.
    struct Run {
        const Strand* strand = nullptr;
        double from = 0.0, to = 0.0;
        bool visible = false, covered = false;

        bool like(const Run& next) const {
            return visible == next.visible && covered == next.covered &&
                   strand->curve->kind == next.strand->curve->kind;
        }
    };

    /// The stretches of @p strand that are alike in all, in the order of its picture's parameter.
    void addRuns(Strand& strand, std::vector<Run>& runs) const {
        const FlatPiece& piece = strand.piece();
        std::vector<double> at;
        at.reserve(strand.seen.size() + 2 * strand.under.size());
        for (const Stretch& s : strand.seen) at.push_back(s.to);
        for (const Range& r : strand.under) at.insert(at.end(), {r.from, r.to});
        std::sort(at.begin(), at.end());
        std::vector<Run> found;
        double from = piece.lo;
        for (const double to : at) {
            if (!isLong(piece, from, to)) continue;
            const double middle = from + 0.4871 * (to - from);
            const auto here = std::find_if(strand.seen.begin(), strand.seen.end(),
                                           [&](const Stretch& s) { return middle <= s.to; });
            const bool visible = here != strand.seen.end() ? here->visible : false;
            const bool covered =
                std::any_of(strand.under.begin(), strand.under.end(),
                            [&](const Range& r) { return middle >= r.from && middle <= r.to; });
            found.push_back({&strand, from, to, visible, covered});
            from = to;
        }
        if (found.empty()) found.push_back({&strand, piece.lo, piece.hi, false, false});
        found.back().to = piece.hi;
        for (Run& run : found) {
            run.from = piece.timeAt(run.from);
            run.to = piece.timeAt(run.to);
            if (run.from > run.to) std::swap(run.from, run.to);
        }
        if (piece.timeAt(piece.lo) > piece.timeAt(piece.hi))
            std::reverse(found.begin(), found.end());
        runs.insert(runs.end(), found.begin(), found.end());
    }

    void gather() {
        // The strands of one curve, in the order they were found.
        using Key = std::tuple<std::size_t, const topo::Edge*, const geo::Curve3*, std::string>;
        std::map<Key, std::size_t> places;
        std::vector<std::vector<Run>> curves;
        for (Strand& strand : strands_) {
            const ViewCurve& curve = *strand.curve;
            const Key key{strand.body, curve.edge, curve.piece.space.get(), curve.source.tag()};
            const auto [place, isNew] = places.emplace(key, curves.size());
            if (isNew) curves.emplace_back();
            addRuns(strand, curves[place->second]);
        }
        for (std::vector<Run>& runs : curves) addLines(runs);
    }

    /// Whether @p next goes on where @p run ends.
    bool goesOn(const Run& run, const Run& next) const {
        const geo::Curve3& curve = *run.strand->piece().space;
        const Vec3 gap = curve.evaluate(run.to) - curve.evaluate(next.from);
        return run.like(next) && gap.length() <= 2.0 * kOneEnd * linear_;
    }

    /// The picture of @p run. The pieces that it was cut into for none to cross itself are one
    /// again.
    std::vector<FlatPiece> whole(const Run& run) const {
        std::vector<FlatPiece> pieces;
        for (FlatPiece& piece :
             flattened(run.strand->piece().space, run.from, run.to, plane_, linear_)) {
            if (!pieces.empty() && !piece.folded && pieces.back().curve == piece.curve) {
                pieces.back().hi = piece.hi;
                pieces.back().to = piece.to;
            } else {
                pieces.push_back(std::move(piece));
            }
        }
        return pieces;
    }

    void addLines(std::vector<Run>& runs) {
        std::stable_sort(runs.begin(), runs.end(),
                         [](const Run& a, const Run& b) { return a.from < b.from; });
        std::vector<Run> joined;
        for (const Run& run : runs) {
            if (!joined.empty() && goesOn(joined.back(), run)) {
                joined.back().to = run.to;
            } else {
                joined.push_back(run);
            }
        }
        const geo::Curve3& curve = *runs.front().strand->piece().space;
        // Round the start of a closed one.
        if (joined.size() > 1 && curve.periodic() && goesOn(joined.back(), joined.front())) {
            joined.back().to += joined.front().to - joined.front().from;
            joined.erase(joined.begin());
        }
        for (const Run& run : joined) {
            const Strand& strand = *run.strand;
            for (FlatPiece& piece : whole(run)) {
                ViewLine line;
                line.piece = std::move(piece);
                line.body = strand.body;
                line.edge = strand.curve->edge;
                line.source = strand.curve->source;
                line.kind = strand.curve->kind;
                line.visible = run.visible;
                line.covered = run.covered;
                line.span = strand.curve->span;
                out_.lines.push_back(std::move(line));
            }
        }
    }

    const std::vector<Operand>& bodies_;
    const ViewPlane& plane_;
    const math::ModelTolerance tolerance_;
    const double linear_;
    std::vector<ViewCurves> curves_;  ///< of each body
    std::vector<Strand> strands_;
    math::RTree<FaceAt> faces_;
    double top_ = 0.0, bottom_ = 0.0;  ///< the heights of the faces
    FaceAt hider_;                     ///< what hid the last place that was hidden
    std::vector<std::tuple<std::size_t, std::size_t, Meeting::Shared>> shared_;
    ViewLines out_;
};

}  // namespace

ViewLines linesOf(const std::vector<Operand>& bodies, const ViewPlane& plane,
                  const math::ModelTolerance& tolerance) {
    return Hider(bodies, plane, tolerance).find();
}

}  // namespace hz::model::exact
