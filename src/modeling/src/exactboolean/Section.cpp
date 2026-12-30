#include "Section.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <iterator>
#include <map>
#include <numeric>
#include <optional>
#include <utility>

#include "Apart.h"
#include "Extents.h"
#include "Places.h"
#include "Probe.h"
#include "Work.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/RTree.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace hz::model::exact {

using math::BoundingBox;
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

/// How far from its end, as a part of it, a section is looked at to tell whether it runs with
/// another there or only meets it.
constexpr double kALittleWay = 1.0 / 64.0;

/// How far beside a section, as parts of its length, two faces are looked at to tell whether they
/// lie on one another there.
constexpr std::array<double, 2> kBeside = {1.0 / 8.0, 1.0 / 64.0};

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
          gaps_(a, b),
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

    static bool isKnownToTouch(const FaceDomain& one, const FaceDomain& other) {
        return std::find(one.touches.begin(), one.touches.end(), other.face->exactSurface.get()) !=
               one.touches.end();
    }

    void facesMeet(std::size_t f, std::size_t g) {
        const FaceDomain& a = face(kFirst, f);
        const FaceDomain& b = face(kSecond, g);
        // An edge of the one that is in the other divides both there already.
        if (isKnownToTouch(a, b) || isKnownToTouch(b, a)) return;
        // They share what both have of it, whatever that is.
        if (a.face->exactSurface == b.face->exactSurface) {
            out_.overlaps.push_back({f, g, true});
            return;
        }
        if (gaps_.areFacesApart(f, g, 4.0 * tolerance_.linear)) return;
        const auto isSpline = [](const FaceDomain& domain) {
            return domain.face->exactSurface->kind() == geo::SurfaceKind::Nurbs;
        };
        if ((isSpline(a) || isSpline(b)) && meetAtEdges(f, g)) return;
        const auto met =
            surfacesMeet(a.face->exactSurface, a.box, b.face->exactSurface, b.box, tolerance_);
        if (!met.problem.empty()) {
            throw Refusal{"where " + bothNames(f, g) + " meet could not be found: " + met.problem};
        }
        for (const auto& o : met.overlaps) out_.overlaps.push_back({f, g, o.sameSense});
        for (std::size_t i = 0; i < met.branches.size(); ++i) {
            const bool fitted = met.branches[i].curve->kind() == geo::CurveKind::Intersection;
            charge(fitted ? kWorkPerFit : kWorkPerBranch);
            const geo::intersect::Branch& branch = met.branches[i];
            if (branch.contact != geo::intersect::Contact::Crossing) {
                const Facing facing = facingAlong(branch, a, b);
                if (touches_ != facing) {
                    bool& touch = out_.touch[static_cast<std::size_t>(facing)];
                    touch = touch || dividesBoth(branch, f, g, met);
                    continue;
                }
            }
            reachVertices(branch, f, g);
            for (const Stretch& s : cut(branch, marksOn(branch, f, g, met), f, g)) {
                keep(branch, s, f, g);
            }
        }
    }

    /// Whether two faces are known to have nothing in common but what is on an edge of one of them:
    /// the one lies on a face of the other's solid, as a side of a blend's tool does, and that has
    /// but its edges in common with the rest of its solid. Two that go over into one another
    /// smoothly there may be too nearly one for their crossing to be followed.
    bool meetAtEdges(std::size_t f, std::size_t g) {
        const auto onG = homeOf(kSecond, g);
        const auto onF = homeOf(kFirst, f);
        return (onG && *onG != f) || (onF && *onF != g);
    }

    /// The face of the other solid that the face @p f of solid @p s is a part of, on one surface.
    std::optional<std::size_t> homeOf(int s, std::size_t f) {
        const auto [known, isNew] = homes_[at(s)].try_emplace(f);
        if (isNew) {
            const std::vector<FaceDomain>& others = operand_[at(1 - s)]->faces;
            const auto home = std::find_if(others.begin(), others.end(), [&](const auto& other) {
                return isPartOf(face(s, f), other);
            });
            if (home != others.end()) {
                known->second = static_cast<std::size_t>(home - others.begin());
            }
        }
        return known->second;
    }

    /// Whether @p part is a part of @p whole, on the very same surface: no place of its border is
    /// outside that, and none of that one's inside it.
    bool isPartOf(const FaceDomain& part, const FaceDomain& whole) const {
        if (part.face->exactSurface != whole.face->exactSurface) return false;
        const auto hasNone = [&](const FaceDomain& border, const FaceDomain& in, Where where) {
            constexpr int kPlaces = 8;  // along each edge
            for (const auto& ring : border.rings) {
                for (const topo::HalfEdge* h : ring) {
                    for (int i = 0; i < kPlaces; ++i) {
                        const double by = static_cast<double>(i) / kPlaces;
                        const Vec2 uv = h->pcurve->evaluate(h->pcurveStart +
                                                            by * (h->pcurveEnd - h->pcurveStart));
                        if (pointInFace(in, uv, tolerance_.linear) == where) return false;
                    }
                }
            }
            return true;
        };
        return hasNone(part, whole, Where::Outside) && hasNone(whole, part, Where::Inside);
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

    /// Whether a stretch of a branch is anywhere inside both faces, and where it is outside one.
    struct Runs {
        bool inside = false;
        std::optional<Vec3> outside;
    };
    Runs runs(const geo::intersect::Branch& branch, const Stretch& s, std::size_t f,
              std::size_t g) const {
        const double reach = reachOf(tolerance_, branch.tolerance);
        Runs runs;
        for (int i = 1; i <= kStretchSamples; ++i) {
            const Vec3 p = branch.curve->evaluate(s.t0 + (s.t1 - s.t0) * i / (kStretchSamples + 1));
            const Where a = placeIn(kFirst, f, p, reach);
            const Where b = placeIn(kSecond, g, p, reach);
            if (a == Where::Outside || b == Where::Outside) runs.outside = p;
            runs.inside = runs.inside || (a == Where::Inside && b == Where::Inside);
        }
        return runs;
    }

    /// Whether the faces, which touch along @p branch, would be divided there if they were to be: a
    /// stretch of it is inside both. A blend touches the faces it is between along edges of its
    /// own, which divide them already.
    bool dividesBoth(const geo::intersect::Branch& branch, std::size_t f, std::size_t g,
                     const geo::intersect::SurfaceIntersection& met) const {
        try {
            const std::vector<Stretch> all = cut(branch, marksOn(branch, f, g, met), f, g);
            return std::any_of(all.begin(), all.end(),
                               [&](const Stretch& s) { return runs(branch, s, f, g).inside; });
        } catch (const Refusal&) {
            return true;  // whoever divides them is told
        }
    }

    void keep(const geo::intersect::Branch& branch, const Stretch& s, std::size_t f,
              std::size_t g) {
        const Runs on = runs(branch, s, f, g);
        if (on.inside && on.outside) {
            throw Refusal{"the curve where " + bothNames(f, g) +
                          " cross leaves one of them at no place that was found, near " +
                          placeOf(*on.outside)};
        }
        // Neither: it is on an edge all the way, which divides the faces there already.
        if (!on.inside) return;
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
    Gaps gaps_;
    /// What homeOf() has found, of each solid's faces.
    std::array<std::map<std::size_t, std::optional<std::size_t>>, 2> homes_;
    Sections& out_;
    std::vector<Vec3> wanted_;
};

/// Puts what divides a face of the one solid on the face of the other that lies on it, where that
/// is there: the edge along which a hole just touches a plate's side is no edge of that side, and
/// divides only what is flush with it. The two would then not be the same regions.
class Flusher {
public:
    Flusher(const Operand& a, const Operand& b, Imprint& imprint,
            const math::ModelTolerance& tolerance, Sections& out)
        : operand_{&a, &b}, tolerance_(tolerance), imprint_(imprint), out_(out) {}

    void run() {
        if (out_.overlaps.empty()) return;
        std::array<std::map<std::size_t, std::vector<std::size_t>>, 2> flush;
        for (const SharedOverlap& overlap : out_.overlaps) {
            flush[kFirst][overlap.faceA].push_back(overlap.faceB);
            flush[kSecond][overlap.faceB].push_back(overlap.faceA);
        }
        for (EdgePiece& piece : imprint_.pieces) {
            const std::size_t before = piece.lyingOn.size();
            for (std::size_t l = 0; l < before; ++l) {
                const int s = piece.lyingOn[l].solid;
                const auto found = flush[at(s)].find(piece.lyingOn[l].face);
                if (found == flush[at(s)].end()) continue;
                for (const std::size_t f : near(piece, 1 - s, found->second)) put(piece, 1 - s, f);
            }
        }
    }

private:
    /// Those of @p faces, of solid @p s and in order, that the middle of @p piece may be in.
    std::vector<std::size_t> near(const EdgePiece& piece, int s,
                                  const std::vector<std::size_t>& faces) const {
        constexpr std::size_t kFew = 8;
        if (faces.size() <= kFew) return faces;
        BoundingBox middle;
        middle.expand(piece.curve->evaluate(0.5 * (piece.t0 + piece.t1)));
        std::vector<std::size_t> met =
            operand_[at(s)]->index.query(grown(middle, reachOf(tolerance_, piece.tolerance)));
        std::sort(met.begin(), met.end());
        std::vector<std::size_t> both;
        std::set_intersection(faces.begin(), faces.end(), met.begin(), met.end(),
                              std::back_inserter(both));
        return both;
    }

    void put(EdgePiece& piece, int s, std::size_t f) {
        const FaceDomain& face = operand_[at(s)]->faces[f];
        const std::vector<int>& border = operand_[at(s)]->edgesOf[f];
        const std::vector<int>& edges = piece.of[at(s)];
        const auto isThere = [&](const LyingOn& l) { return l.solid == s && l.face == f; };
        const auto isItsEdge = [&](int e) {
            return std::find(border.begin(), border.end(), e) != border.end();
        };
        if (std::any_of(piece.lyingOn.begin(), piece.lyingOn.end(), isThere) ||
            std::any_of(edges.begin(), edges.end(), isItsEdge)) {
            return;
        }
        stopIfCancelled();
        const geo::Surface& surface = *face.face->exactSurface;
        const double reach = reachOf(tolerance_, piece.tolerance);
        for (int i = 1; i <= kStretchSamples; ++i) {
            const Vec3 p =
                piece.curve->evaluate(piece.t0 + (piece.t1 - piece.t0) * i / (kStretchSamples + 1));
            const Vec2 uv = surface.invert(p);
            if ((surface.evaluate(uv.x, uv.y) - p).length() > reach ||
                pointInFace(face, uv, reach) != Where::Inside) {
                return;
            }
        }
        geo::Pcurve course = courseOn(surface, *piece.curve, piece.t0, piece.t1, tolerance_, reach);
        if (!course.problem.empty()) {
            throw Refusal{"an edge that runs along face " + nameOf(*face.face) +
                          " has no course on it: " + course.problem};
        }
        piece.tolerance = std::max(piece.tolerance, course.deviation);
        piece.lyingOn.push_back({s, f, std::move(course)});
    }

    std::array<const Operand*, 2> operand_;
    math::ModelTolerance tolerance_;
    Imprint& imprint_;
    Sections& out_;
};

/// Makes one of what runs together on a face: where a solid touches itself along a line, both its
/// faces cross the other's there, each in a section of its own, or one of them in an edge. Not
/// where it does so along more than that, as a part read from a file may that is of two bodies, one
/// standing on the other: which of those faces is next round the edge could not be told.
class Sharer {
public:
    Sharer(const Operand& a, const Operand& b, Imprint& imprint,
           const math::ModelTolerance& tolerance, Sections& out)
        : operand_{&a, &b}, tolerance_(tolerance), imprint_(imprint), out_(out) {}

    /// The places at which one that runs with another ends and that one has no vertex.
    const std::vector<Vec3>& wanted() const { return wanted_; }

    void run() {
        const std::size_t sections = out_.all.size();
        if (sections == 0) return;
        gather();
        into_.resize(strands_.size());
        std::iota(into_.begin(), into_.end(), std::size_t{0});
        for (const int s : {kFirst, kSecond}) {
            for (const std::vector<std::size_t>& on : on_[at(s)]) compareOn(on, 1 - s);
        }
        if (!wanted_.empty() || !any_) return;
        std::vector<bool> gone(sections, false);
        for (std::size_t k = 0; k < sections; ++k) {
            const std::size_t first = find(k);
            if (first == k) continue;
            hand(k, first);
            gone[k] = true;
        }
        std::vector<Section> kept;
        for (std::size_t k = 0; k < sections; ++k) {
            if (!gone[k]) kept.push_back(std::move(out_.all[k]));
        }
        out_.all = std::move(kept);
    }

private:
    /// A section, or a piece that lies on a face, as it is compared.
    struct Strand {
        const geo::Curve3* curve = nullptr;
        double t0 = 0.0, t1 = 0.0;
        int start = -1, end = -1;
        double tolerance = 0.0;
        int piece = -1;  ///< which of the imprint's; -1 for a section
        BoundingBox box;
    };

    /// All the sections, by their places, and after them the pieces on faces that have sections.
    void gather() {
        for (const int s : {kFirst, kSecond}) on_[at(s)].resize(operand_[at(s)]->faces.size());
        const auto put = [&](const std::shared_ptr<const geo::Curve3>& curve, double t0, double t1,
                             int start, int end, double tolerance, int piece) {
            strands_.push_back({curve.get(), t0, t1, start, end, tolerance, piece,
                                curveBounds(*curve, t0, t1, UvPiece::kRoughly)});
        };
        for (std::size_t k = 0; k < out_.all.size(); ++k) {
            const Section& section = out_.all[k];
            put(section.curve, section.t0, section.t1, section.start, section.end,
                section.tolerance, -1);
            on_[kFirst][section.faceA].push_back(k);
            on_[kSecond][section.faceB].push_back(k);
        }
        for (std::size_t p = 0; p < imprint_.pieces.size(); ++p) {
            const EdgePiece& piece = imprint_.pieces[p];
            bool made = false;
            for (const LyingOn& l : piece.lyingOn) {
                std::vector<std::size_t>& on = on_[at(l.solid)][l.face];
                if (on.empty()) continue;
                if (!std::exchange(made, true)) {
                    put(piece.curve, piece.t0, piece.t1, piece.start, piece.end, piece.tolerance,
                        static_cast<int>(p));
                }
                on.push_back(strands_.size() - 1);
            }
        }
    }

    std::size_t find(std::size_t k) {
        while (into_[k] != k) k = into_[k] = into_[into_[k]];
        return k;
    }

    /// Compares what is on one face with one another, each being in a face of solid @p other too.
    void compareOn(const std::vector<std::size_t>& on, int other) {
        if (on.size() < 2) return;
        std::vector<std::pair<std::size_t, BoundingBox>> entries;
        entries.reserve(on.size());
        for (const std::size_t k : on) entries.emplace_back(k, strands_[k].box);
        math::RTree<std::size_t> index;
        index.load(entries);
        for (const std::size_t k : on) {
            stopIfCancelled();
            const Strand& one = strands_[k];
            std::vector<std::size_t> near =
                index.query(grown(one.box, reachOf(tolerance_, one.tolerance)));
            std::sort(near.begin(), near.end());
            for (const std::size_t j : near) {
                if (j > k && !(one.piece >= 0 && strands_[j].piece >= 0)) {
                    compare(k, j, other);
                }
            }
        }
    }

    void compare(std::size_t k, std::size_t j, int other) {
        const Strand& one = strands_[k];
        const Strand& two = strands_[j];
        const double reach = reachOf(tolerance_, one.tolerance, two.tolerance);
        if (std::minmax(one.start, one.end) == std::minmax(two.start, two.end)) {
            for (int i = 1; i <= kStretchSamples; ++i) {
                if (!isOn(one, static_cast<double>(i) / (kStretchSamples + 1), two, reach)) return;
            }
            // A piece stands for the sections that run with it, and else the first of them.
            const std::size_t x = find(k);
            const std::size_t y = find(j);
            if (x == y || lieTogether(k, j, other)) return;
            const bool swap = strands_[y].piece >= 0 || (strands_[x].piece < 0 && y < x);
            into_[swap ? x : y] = swap ? y : x;
            any_ = true;
            return;
        }
        const std::size_t before = wanted_.size();
        endsOn(one, two, reach);
        endsOn(two, one, reach);
        if (wanted_.size() > before && lieTogether(k, j, other)) wanted_.resize(before);
    }

    /// The faces of solid @p s that strand @p k is in, or bounds.
    std::vector<std::size_t> facesOf(std::size_t k, int s) const {
        if (strands_[k].piece < 0) {
            const Section& section = out_.all[k];
            return {s == kFirst ? section.faceA : section.faceB};
        }
        std::vector<std::size_t> faces;
        for (std::size_t f = 0; f < operand_[at(s)]->faces.size(); ++f) {
            if (bounds(strands_[k].piece, s, f)) faces.push_back(f);
        }
        for (const LyingOn& l : imprint_.pieces[at(strands_[k].piece)].lyingOn) {
            if (l.solid == s) faces.push_back(l.face);
        }
        return faces;
    }

    /// Whether a face of solid @p s that strand @p k is in and another that strand @p j is in lie
    /// on one another beside them.
    bool lieTogether(std::size_t k, std::size_t j, int s) const {
        const Strand& one = strands_[k];
        const std::vector<std::size_t> theirs = facesOf(j, s);
        for (const std::size_t f : facesOf(k, s)) {
            for (const std::size_t g : theirs) {
                if (f != g &&
                    lieTogether(one, operand_[at(s)]->faces[f], operand_[at(s)]->faces[g])) {
                    return true;
                }
            }
        }
        return false;
    }

    bool lieTogether(const Strand& one, const FaceDomain& f, const FaceDomain& g) const {
        const geo::Surface& mine = *f.face->exactSurface;
        const geo::Surface& others = *g.face->exactSurface;
        const auto d = one.curve->derivatives(0.5 * (one.t0 + one.t1));
        const Vec2 there = mine.invert(d.point);
        const Vec3 across = mine.normal(there.x, there.y).cross(d.d1);
        const double speed = across.length();
        if (!(speed > 0.0)) return false;
        const double size = d.d1.length() * std::abs(one.t1 - one.t0);  // its length, about
        const double reach = reachOf(tolerance_, one.tolerance);
        for (const double part : kBeside) {
            for (const double way : {part, -part}) {
                const Vec2 uv = mine.invert(d.point + across * (way * size / speed));
                const Vec3 p = mine.evaluate(uv.x, uv.y);
                const Vec2 at = others.invert(p);
                if ((others.evaluate(at.x, at.y) - p).length() <= reach &&
                    pointInFace(f, uv, reach) != Where::Outside &&
                    pointInFace(g, at, reach) != Where::Outside) {
                    return true;
                }
            }
        }
        return false;
    }

    /// Whether the place @p part of the way along @p one is on @p two.
    static bool isOn(const Strand& one, double part, const Strand& two, double reach) {
        const Vec3 p = one.curve->evaluate(one.t0 + (one.t1 - one.t0) * part);
        return grown(two.box, reach).contains(p) &&
               nearestOn(*two.curve, two.t0, two.t1, p).distance <= reach;
    }

    /// Asks for a vertex on @p two where @p one, which runs with it there, ends.
    void endsOn(const Strand& one, const Strand& two, double reach) {
        for (const bool last : {false, true}) {
            const int v = last ? one.end : one.start;
            if (v < 0 || v == two.start || v == two.end) continue;
            const auto from = [&](double part) { return last ? 1.0 - part : part; };
            if (isOn(one, from(0.0), two, reach) && isOn(one, from(kALittleWay), two, reach) &&
                isOn(one, from(8.0 * kALittleWay), two, reach)) {
                wanted_.push_back(imprint_.vertices[at(v)].point);
            }
        }
    }

    /// Whether the piece @p p is a stretch of an edge of face @p f of solid @p s.
    bool bounds(int p, int s, std::size_t f) const {
        const std::vector<int>& border = operand_[at(s)]->edgesOf[f];
        const std::vector<int>& edges = imprint_.pieces[at(p)].of[at(s)];
        return std::any_of(edges.begin(), edges.end(), [&](int e) {
            return std::find(border.begin(), border.end(), e) != border.end();
        });
    }

    /// Puts what section @p k is on the faces of on them for the strand @p first.
    void hand(std::size_t k, std::size_t first) {
        const Section& section = out_.all[k];
        const Strand& to = strands_[first];
        double off = std::max(section.tolerance, to.tolerance);
        for (int i = 1; i <= kStretchSamples; ++i) {
            const Vec3 p = section.curve->evaluate(section.t0 + (section.t1 - section.t0) * i /
                                                                    (kStretchSamples + 1));
            off = std::max(off, nearestOn(*to.curve, to.t0, to.t1, p).distance);
        }
        const std::array<std::pair<int, std::size_t>, 2> faces{
            {{kFirst, section.faceA}, {kSecond, section.faceB}}};
        for (const auto& [s, f] : faces) {
            if (isThere(first, s, f)) continue;
            geo::Pcurve course = courseOn(*operand_[at(s)]->faces[f].face->exactSurface, *to.curve,
                                          to.t0, to.t1, tolerance_, reachOf(tolerance_, off));
            if (!course.problem.empty()) {
                throw Refusal{"the curve where face " +
                              nameOf(*operand_[kFirst]->faces[section.faceA].face) + " and face " +
                              nameOf(*operand_[kSecond]->faces[section.faceB].face) +
                              " cross, which another runs with, has no course on one of them: " +
                              course.problem};
            }
            off = std::max(off, course.deviation);
            if (to.piece >= 0) {
                imprint_.pieces[at(to.piece)].lyingOn.push_back({s, f, std::move(course)});
            } else {
                out_.all[first].also.push_back({s, f, std::move(course)});
            }
        }
        if (to.piece >= 0) {
            EdgePiece& piece = imprint_.pieces[at(to.piece)];
            piece.tolerance = std::max(piece.tolerance, off);
        } else {
            Section& one = out_.all[first];
            one.tolerance = std::max(one.tolerance, off);
            one.touch = one.touch && section.touch;
        }
    }

    /// Whether strand @p k is on face @p f of solid @p s, or bounds it.
    bool isThere(std::size_t k, int s, std::size_t f) const {
        const auto sameFace = [&](const auto& on) { return on.solid == s && on.face == f; };
        if (const int p = strands_[k].piece; p >= 0) {
            const auto& on = imprint_.pieces[at(p)].lyingOn;
            return bounds(p, s, f) || std::any_of(on.begin(), on.end(), sameFace);
        }
        const Section& section = out_.all[k];
        return (s == kFirst ? section.faceA : section.faceB) == f ||
               std::any_of(section.also.begin(), section.also.end(), sameFace);
    }

    std::array<const Operand*, 2> operand_;
    math::ModelTolerance tolerance_;
    Imprint& imprint_;
    Sections& out_;
    std::vector<Strand> strands_;
    std::array<std::vector<std::vector<std::size_t>>, 2> on_;  ///< each face's strands
    std::vector<std::size_t> into_;                            ///< the strand each is part of
    bool any_ = false;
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
            if (sectioner.wanted().empty()) {
                Flusher(a, b, imprint, tolerance, out).run();
                Sharer sharer(a, b, imprint, tolerance, out);
                sharer.run();
                if (sharer.wanted().empty() || round == kRounds) break;
                also.insert(also.end(), sharer.wanted().begin(), sharer.wanted().end());
                imprint = exact::imprint(a, b, tolerance, also);
                if (!imprint.problem.empty()) throw Refusal{imprint.problem};
                out = {};
                continue;
            }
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
