#include "Section.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <iterator>
#include <utility>

#include "Places.h"
#include "Probe.h"
#include "Work.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/BooleanOp.h"

namespace hz::model::exact {

using math::Vec2;
using math::Vec3;

namespace {

/// How many places along a stretch are looked at to tell where it runs.
constexpr int kStretchSamples = 15;

/// How far from the end of a curve a vertex may be, in reaches, to be what it ends at: an edge
/// between the two could not be told from a point.
constexpr double kEndReach = 4.0;

/// The least sine of the angle two faces cross at for how far a place is off them to say how far it
/// may be from their crossing.
constexpr double kLeastSine = 0.05;

/// How often the imprint is made again for the places the sections end at.
constexpr int kRounds = 4;

/// How many places along a stretch its course on a face is measured at, and how far from the curve
/// it may stand there, in tolerances, to be the branch's own course cut at the same fractions. (The
/// library's fitted courses keep to a tenth; an exact one with a parameter of its own does not.)
constexpr int kCourseSamples = 8;
constexpr double kCourseSlack = 0.2;

std::size_t at(int i) {
    return static_cast<std::size_t>(i);
}

/// A place a branch is cut at: a shared vertex, or a place that becomes one where a section ends
/// there.
struct Mark {
    double t = 0.0;
    int vertex = -1;     ///< -1 where there is none yet
    bool joins = false;  ///< without a vertex: whether one may be made here
};

/// A stretch of a branch between two marks.
struct Stretch {
    double t0 = 0.0, t1 = 0.0;
    Mark start, end;
};

class Sectioner {
public:
    Sectioner(const Operand& a, const Operand& b, Imprint& imprint,
              const math::ModelTolerance& tolerance, std::optional<Facing> touches, Sections& out)
        : operand_{&a, &b},
          tolerance_(tolerance),
          touches_(touches),
          imprint_(imprint),
          places_(imprint.vertices, a, b, tolerance),
          out_(out) {}

    /// The places on edges that sections end at with no vertex there.
    const std::vector<Vec3>& wanted() const { return wanted_; }

    void run() {
        const Operand& a = *operand_[0];
        for (std::size_t f = 0; f < a.faces.size(); ++f) {
            std::vector<std::size_t> near =
                operand_[1]->index.query(grown(a.faces[f].bounds, tolerance_.linear));
            std::sort(near.begin(), near.end());
            for (const std::size_t g : near) {
                charge(kWorkPerPair);
                facesMeet(f, g);
            }
        }
    }

private:
    const FaceDomain& face(int s, std::size_t f) const { return operand_[at(s)]->faces[f]; }
    std::string bothNames(std::size_t f, std::size_t g) const {
        return "face " + nameOf(*face(kFirst, f).face) + " and face " +
               nameOf(*face(kSecond, g).face);
    }

    void facesMeet(std::size_t f, std::size_t g) {
        const FaceDomain& a = face(kFirst, f);
        const FaceDomain& b = face(kSecond, g);
        geo::intersect::Options options;
        options.cancelled = BooleanCancellation::flag();
        const auto met = geo::intersect::intersect(
            a.face->exactSurface, a.box, b.face->exactSurface, b.box, tolerance_, options);
        if (!met.problem.empty()) {
            throw Refusal{"where " + bothNames(f, g) + " meet could not be found: " + met.problem};
        }
        for (const auto& o : met.overlaps) out_.overlaps.push_back({f, g, o});
        for (std::size_t i = 0; i < met.branches.size(); ++i) {
            const bool fitted = met.branches[i].curve->kind() == geo::CurveKind::Intersection;
            charge(fitted ? kWorkPerFit : kWorkPerBranch);
            const geo::intersect::Branch& branch = met.branches[i];
            if (branch.contact != geo::intersect::Contact::Crossing) {
                const Facing facing = facingAlong(branch, a, b);
                out_.touch[static_cast<std::size_t>(facing)] = true;
                if (touches_ != facing) continue;
            }
            reachVertices(branch, f, g);
            for (const Stretch& s : cut(branch, marksOn(branch, f, g, met), f, g)) {
                keep(branch, s, f, g);
            }
        }
    }

    /// How two faces that touch along @p branch face there.
    static Facing facingAlong(const geo::intersect::Branch& branch, const FaceDomain& a,
                              const FaceDomain& b) {
        const Vec3 p = branch.curve->evaluate(0.5 * (branch.t0 + branch.t1));
        const auto outOf = [&](const FaceDomain& domain) {
            const geo::Surface& surface = *domain.face->exactSurface;
            const Vec2 uv = surface.invert(p);
            return surface.normal(uv.x, uv.y) * (domain.face->reversed ? -1.0 : 1.0);
        };
        return outOf(a).dot(outOf(b)) > 0.0 ? Facing::SameWay : Facing::OppositeWays;
    }

    // --- Cutting a branch -----------------------------------------------------------------

    /// The shared vertices both faces have, in order.
    std::vector<int> verticesOfBoth(std::size_t f, std::size_t g) const {
        const auto of = [&](int s, std::size_t face) {
            std::vector<int> all;
            std::set_union(imprint_.onEdgesOf[at(s)][face].begin(),
                           imprint_.onEdgesOf[at(s)][face].end(),
                           imprint_.insideOf[at(s)][face].begin(),
                           imprint_.insideOf[at(s)][face].end(), std::back_inserter(all));
            return all;
        };
        const std::vector<int> a = of(kFirst, f);
        const std::vector<int> b = of(kSecond, g);
        std::vector<int> both;
        std::set_intersection(a.begin(), a.end(), b.begin(), b.end(), std::back_inserter(both));
        return both;
    }

    /// Lets each vertex of both faces that stands off them, as those on an edge from another system
    /// do, reach @p branch where it may be on it. What is a and b off two surfaces is no farther
    /// than (a + b) / sin(angle) from where they cross at that angle: past the resolution at a
    /// slant, though a and b are within it.
    void reachVertices(const geo::intersect::Branch& branch, std::size_t f, std::size_t g) {
        const geo::Surface& a = *face(kFirst, f).face->exactSurface;
        const geo::Surface& b = *face(kSecond, g).face->exactSurface;
        for (const int v : verticesOfBoth(f, g)) {
            const SharedVertex& vertex = imprint_.vertices[at(v)];
            const Nearest nearest = nearestOn(*branch.curve, branch.t0, branch.t1, vertex.point);
            const double reach = reachOf(tolerance_, branch.tolerance, vertex.tolerance);
            if (nearest.distance <= reach) continue;
            // One farther than its tolerance leaves it at the least angle is not on the branch.
            if (nearest.distance * kLeastSine > 2.0 * reach) continue;
            const Vec3 p = branch.curve->evaluate(nearest.t);
            double off = 0.0;
            std::array<Vec3, 2> normals;
            for (const geo::Surface* surface : {&a, &b}) {
                const Vec2 uv = surface->invert(vertex.point);
                off += (surface->evaluate(uv.x, uv.y) - vertex.point).length();
                const Vec2 there = surface->invert(p);
                normals[surface == &a ? 0 : 1] = surface->normal(there.x, there.y);
            }
            const double sine = normals[0].cross(normals[1]).length();
            if (sine < kLeastSine) continue;
            if ((nearest.distance - reachOf(tolerance_, branch.tolerance)) * sine <= off) {
                places_.grow(v, nearest.distance);
            }
        }
    }

    /// Whether the branch between @p t and @p s keeps within reach of vertex @p v.
    bool keepsNear(const geo::intersect::Branch& branch, double t, double s, int v) const {
        const SharedVertex& vertex = imprint_.vertices[at(v)];
        const double reach = reachOf(tolerance_, branch.tolerance, vertex.tolerance);
        for (int i = 0; i <= kStretchSamples; ++i) {
            const Vec3 p = branch.curve->evaluate(t + (s - t) * i / kStretchSamples);
            if (!((p - vertex.point).length() <= reach)) return false;
        }
        return true;
    }

    /// Whether @p branch closes on a curve that runs on past its range's end, so that it has no
    /// ends. (A fitted curve that closes does not run on: its two ends are one place.)
    static bool runsOn(const geo::intersect::Branch& branch) {
        return branch.closed && branch.curve->periodic();
    }

    /// Where @p branch is cut: at the vertices both faces have, and at its ends where it has any.
    std::vector<Mark> marksOn(const geo::intersect::Branch& branch, std::size_t f, std::size_t g,
                              const geo::intersect::SurfaceIntersection& met) const {
        std::vector<Mark> marks;
        for (const int v : verticesOfBoth(f, g)) {
            const SharedVertex& vertex = imprint_.vertices[at(v)];
            const Nearest nearest = nearestOn(*branch.curve, branch.t0, branch.t1, vertex.point);
            if (nearest.distance > reachOf(tolerance_, branch.tolerance, vertex.tolerance)) {
                continue;
            }
            if (runsOn(branch)) {
                // Where it closes is its start: a stretch from there is all of it, as it is.
                const bool closing = keepsNear(branch, branch.t0, nearest.t, v) ||
                                     keepsNear(branch, branch.t1, nearest.t, v);
                marks.push_back({closing ? branch.t0 : nearest.t, v, false});
                continue;
            }
            marks.push_back({nearest.t, v, false});
            // One that leaves a vertex and comes back to it has it at both its ends.
            for (const double end : {branch.t0, branch.t1}) {
                const double off = (branch.curve->evaluate(end) - vertex.point).length();
                if (off <= reachOf(tolerance_, branch.tolerance, vertex.tolerance) &&
                    !keepsNear(branch, end, nearest.t, v)) {
                    marks.push_back({end, v, false});
                }
            }
        }
        if (!runsOn(branch)) {
            for (const bool last : {false, true}) {
                const double t = last ? branch.t1 : branch.t0;
                if (std::any_of(marks.begin(), marks.end(), [&](const Mark& m) {
                        return m.vertex >= 0 && keepsNear(branch, t, m.t, m.vertex);
                    })) {
                    continue;
                }
                const int v = besideEnd(branch, t, f, g);
                if (v < 0) {
                    marks.push_back({t, -1, branch.closed || joinsAt(branch, last, met)});
                    continue;
                }
                // The end is there, and not also at the place of the curve nearest it.
                const double reach = kEndReach * reachOf(tolerance_, branch.tolerance,
                                                         imprint_.vertices[at(v)].tolerance);
                marks.erase(std::remove_if(marks.begin(), marks.end(),
                                           [&](const Mark& m) {
                                               return m.vertex == v &&
                                                      (branch.curve->evaluate(m.t) -
                                                       branch.curve->evaluate(t))
                                                              .length() <= reach &&
                                                      m.t != (last ? branch.t0 : branch.t1);
                                           }),
                            marks.end());
                marks.push_back({t, v, false});
            }
        }
        std::stable_sort(marks.begin(), marks.end(),
                         [](const Mark& x, const Mark& y) { return x.t < y.t; });
        return marks;
    }

    /// The vertex of both faces nearest the end of @p branch at @p t, within kEndReach of it; -1
    /// where there is none.
    int besideEnd(const geo::intersect::Branch& branch, double t, std::size_t f,
                  std::size_t g) const {
        const Vec3 end = branch.curve->evaluate(t);
        int nearest = -1;
        double least = 0.0;
        for (const int v : verticesOfBoth(f, g)) {
            const SharedVertex& vertex = imprint_.vertices[at(v)];
            const double off = (vertex.point - end).length();
            if (off > kEndReach * reachOf(tolerance_, branch.tolerance, vertex.tolerance)) continue;
            if (nearest < 0 || off < least) {
                nearest = v;
                least = off;
            }
        }
        return nearest;
    }

    /// Whether other branches go on from the end of @p branch at its t1 (@p last) or its t0: at a
    /// point the library names, or where another ends too.
    bool joinsAt(const geo::intersect::Branch& branch, bool last,
                 const geo::intersect::SurfaceIntersection& met) const {
        if ((last ? branch.endPoint : branch.startPoint) >= 0) return true;
        const Vec3 end = branch.curve->evaluate(last ? branch.t1 : branch.t0);
        return std::any_of(
            met.branches.begin(), met.branches.end(), [&](const geo::intersect::Branch& other) {
                if (other.contact != geo::intersect::Contact::Crossing || other.closed) {
                    return false;
                }
                const double reach = reachOf(tolerance_, branch.tolerance, other.tolerance);
                const bool atStart = (other.curve->evaluate(other.t0) - end).length() <= reach;
                const bool atEnd = (other.curve->evaluate(other.t1) - end).length() <= reach;
                // Not its own end.
                return &other == &branch ? atStart && atEnd : atStart || atEnd;
            });
    }

    std::vector<Stretch> cut(const geo::intersect::Branch& branch, const std::vector<Mark>& marks,
                             std::size_t f, std::size_t g) const {
        std::vector<Stretch> stretches;
        for (std::size_t i = 0; i + 1 < marks.size(); ++i) {
            if (!(marks[i + 1].t > marks[i].t)) {
                throw Refusal{"two places where " + bothNames(f, g) +
                              " meet cannot be told apart, near " +
                              placeOf(branch.curve->evaluate(marks[i].t))};
            }
            stretches.push_back({marks[i].t, marks[i + 1].t, marks[i], marks[i + 1]});
        }
        if (!runsOn(branch)) return stretches;
        if (marks.empty()) {
            const Mark anywhere{branch.t0, -1, true};
            stretches.push_back({branch.t0, branch.t1, anywhere, anywhere});
        } else {
            stretches.push_back({marks.back().t, marks.front().t + (branch.t1 - branch.t0),
                                 marks.back(), marks.front()});
        }
        return stretches;
    }

    // --- Choosing -------------------------------------------------------------------------

    /// Where @p p of the curve is in face @p f of solid @p s.
    Where placeIn(int s, std::size_t f, const Vec3& p, double reach) const {
        const FaceDomain& on = face(s, f);
        return pointInFace(on, on.face->exactSurface->invert(p), reach);
    }

    void keep(const geo::intersect::Branch& branch, const Stretch& s, std::size_t f,
              std::size_t g) {
        const double reach = reachOf(tolerance_, branch.tolerance);
        bool inside = false;
        bool outside = false;
        Vec3 out;
        for (int i = 1; i <= kStretchSamples; ++i) {
            const Vec3 p = branch.curve->evaluate(s.t0 + (s.t1 - s.t0) * i / (kStretchSamples + 1));
            const Where a = placeIn(kFirst, f, p, reach);
            const Where b = placeIn(kSecond, g, p, reach);
            if (a == Where::Outside || b == Where::Outside) {
                outside = true;
                out = p;
            }
            inside = inside || (a == Where::Inside && b == Where::Inside);
        }
        if (inside && outside) {
            throw Refusal{"the curve where " + bothNames(f, g) +
                          " cross leaves one of them at no place that was found, near " +
                          placeOf(out)};
        }
        // Neither: it is on an edge all the way, which divides the faces there already.
        if (!inside) return;
        Section section;
        section.curve = branch.curve;
        section.t0 = s.t0;
        section.t1 = s.t1;
        section.faceA = f;
        section.faceB = g;
        section.start = vertexAt(branch, s.start, s.t0, f, g);
        section.end = vertexAt(branch, s.end, s.t1, f, g);
        section.onA = course(branch, branch.onA, *face(kFirst, f).face->exactSurface, s, f, g);
        section.onB = course(branch, branch.onB, *face(kSecond, g).face->exactSurface, s, f, g);
        section.tolerance =
            std::max({branch.tolerance, section.onA.deviation, section.onB.deviation});
        section.touch = branch.contact != geo::intersect::Contact::Crossing;
        out_.all.push_back(std::move(section));
    }

    /// The vertex at @p mark, one end of a section at @p t: made where there is none and one may
    /// be.
    int vertexAt(const geo::intersect::Branch& branch, const Mark& mark, double t, std::size_t f,
                 std::size_t g) {
        const Vec3 point = branch.curve->evaluate(t);
        int v = mark.vertex;
        if (v < 0) {
            const double reach = reachOf(tolerance_, branch.tolerance);
            const Where inA = placeIn(kFirst, f, point, reach);
            const Where inB = placeIn(kSecond, g, point, reach);
            if (inA == Where::On || inB == Where::On) {
                // At an edge, which has to be cut there.
                wanted_.push_back(point);
                return -1;
            }
            if (!mark.joins || inA == Where::Outside || inB == Where::Outside) {
                throw Refusal{"the curve where " + bothNames(f, g) +
                              " cross ends inside both, near " + placeOf(point)};
            }
            v = places_.near(point, branch.tolerance);
            if (v < 0) v = places_.add(point, 0.0);
            putInside(kFirst, f, v);
            putInside(kSecond, g, v);
        }
        places_.grow(v, (point - imprint_.vertices[at(v)].point).length());
        return v;
    }

    void putInside(int s, std::size_t f, int v) {
        const std::vector<int>& on = imprint_.onEdgesOf[at(s)][f];
        std::vector<int>& inside = imprint_.insideOf[at(s)][f];
        if (std::binary_search(on.begin(), on.end(), v)) return;
        const auto place = std::lower_bound(inside.begin(), inside.end(), v);
        if (place == inside.end() || *place != v) inside.insert(place, v);
    }

    /// The course of the stretch @p s on @p surface, from the whole branch's, @p whole.
    geo::Pcurve course(const geo::intersect::Branch& branch, const geo::Pcurve& whole,
                       const geo::Surface& surface, const Stretch& s, std::size_t f,
                       std::size_t g) const {
        const double length = branch.t1 - branch.t0;
        geo::Pcurve part = whole;
        part.start = whole.start + (whole.end - whole.start) * ((s.t0 - branch.t0) / length);
        part.end = whole.start + (whole.end - whole.start) * ((s.t1 - branch.t0) / length);
        double off = 0.0;
        for (int i = 0; i <= kCourseSamples; ++i) {
            const double part01 = static_cast<double>(i) / kCourseSamples;
            const Vec2 uv = part.curve->evaluate(part.start + (part.end - part.start) * part01);
            const Vec3 there = branch.curve->evaluate(s.t0 + (s.t1 - s.t0) * part01);
            off = std::max(off, (surface.evaluate(uv.x, uv.y) - there).length());
        }
        if (off <= kCourseSlack * tolerance_.linear) return part;
        const double reach = reachOf(tolerance_, branch.tolerance);
        geo::Pcurve fitted = courseOn(surface, *branch.curve, s.t0, s.t1, tolerance_, reach);
        if (!fitted.problem.empty()) {
            throw Refusal{"the curve where " + bothNames(f, g) +
                          " cross has no course on one of them: " + fitted.problem};
        }
        return fitted;
    }

    std::array<const Operand*, 2> operand_;
    math::ModelTolerance tolerance_;
    std::optional<Facing> touches_;
    Imprint& imprint_;
    Places places_;
    Sections& out_;
    std::vector<Vec3> wanted_;
};

}  // namespace

Sections sections(const Operand& a, const Operand& b, Imprint& imprint,
                  const math::ModelTolerance& tolerance, std::optional<Facing> touches) {
    Sections out;
    if (!imprint.problem.empty()) {
        out.problem = imprint.problem;
        return out;
    }
    try {
        std::vector<Vec3> also;
        for (int round = 0;; ++round) {
            Sectioner sectioner(a, b, imprint, tolerance, touches, out);
            sectioner.run();
            if (sectioner.wanted().empty()) break;
            if (round == kRounds) {
                throw Refusal{
                    "the curve where two faces cross ends at an edge that does not reach "
                    "it, near " +
                    placeOf(sectioner.wanted().front())};
            }
            also.insert(also.end(), sectioner.wanted().begin(), sectioner.wanted().end());
            imprint = exact::imprint(a, b, tolerance, also);
            if (!imprint.problem.empty()) throw Refusal{imprint.problem};
            out = {};
        }
    } catch (const Refusal& refusal) {
        out.problem = refusal.why;
    } catch (const std::exception& e) {
        out.problem = std::string("where their faces cross could not be found: ") + e.what();
    }
    return out;
}

}  // namespace hz::model::exact
