#pragma once

// A picture of parts from a fine mesh of them, to hold the lines of a view against
// (exactview/Hidden.h): of each place it knows which face is in front there, and how high.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "exactboolean/Operand.h"
#include "exactboolean/Probe.h"
#include "exactview/Hidden.h"
#include "horizon/geometry/MeshData.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/SolidTessellator.h"

namespace hz::view_picture {

using math::Vec3;
using model::ProjectedEdge;
using model::exact::Operand;
using model::exact::ViewLine;
using model::exact::ViewLines;
using model::exact::ViewPlane;

class Picture {
public:
    struct Hit {
        double height = 0.0;
        std::string face;   ///< the body's place, and the face's name
        double lean = 0.0;  ///< of the triangle to the viewer, 0 to 1
    };

    /// @p chord: how far a triangle may stand off its face.
    Picture(const std::vector<Operand>& bodies, const ViewPlane& plane, double chord)
        : bodies_(bodies), plane_(plane), chord_(chord) {
        for (std::size_t b = 0; b < bodies.size(); ++b) {
            std::string problem;
            const geo::MeshData mesh =
                model::SolidTessellator::tessellate(*bodies[b].solid, chord, &problem);
            EXPECT_EQ(problem, "");
            const auto corner = [&](std::size_t k) {
                const std::size_t v = 3 * static_cast<std::size_t>(mesh.indices[k]);
                const Vec3 p(mesh.positions[v], mesh.positions[v + 1], mesh.positions[v + 2]);
                const Vec3 at = plane.flat(p);
                return Vec3(at.x, at.y, plane.height(p));
            };
            for (std::size_t t = 0; t + 2 < mesh.indices.size(); t += 3) {
                triangles_.push_back(
                    {{corner(t), corner(t + 1), corner(t + 2)},
                     std::to_string(b) + " " + mesh.faceTags[mesh.triangleFaces[t / 3]]});
            }
        }
        min_ = Vec3(1e300, 1e300, 0);
        max_ = Vec3(-1e300, -1e300, 0);
        for (const Triangle& t : triangles_) {
            for (const Vec3& p : t.at) {
                min_ = Vec3(std::min(min_.x, p.x), std::min(min_.y, p.y), 0);
                max_ = Vec3(std::max(max_.x, p.x), std::max(max_.y, p.y), 0);
            }
        }
        bins_.resize(static_cast<std::size_t>(kBins) * kBins);
        for (std::size_t t = 0; t < triangles_.size(); ++t) {
            const auto& at = triangles_[t].at;
            const auto [x0, x1] = std::minmax({at[0].x, at[1].x, at[2].x});
            const auto [y0, y1] = std::minmax({at[0].y, at[1].y, at[2].y});
            for (int i = binX(x0); i <= binX(x1); ++i) {
                for (int j = binY(y0); j <= binY(y1); ++j) bins_[bin(i, j)].push_back(t);
            }
        }
    }

    const Vec3& min() const { return min_; }
    const Vec3& max() const { return max_; }
    double chord() const { return chord_; }
    /// The same parts, from a mesh so many times finer.
    Picture finer(double times) const { return {bodies_, plane_, chord_ / times}; }

    /// What is in front at @p p.
    std::optional<Hit> at(const Vec3& p) const {
        std::optional<Hit> front;
        if (p.x < min_.x || p.x > max_.x || p.y < min_.y || p.y > max_.y) return front;
        for (const std::size_t t : bins_[bin(binX(p.x), binY(p.y))]) {
            const auto& c = triangles_[t].at;
            const auto side = [&](const Vec3& a, const Vec3& b) {
                return (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
            };
            const double all =
                (c[1].x - c[0].x) * (c[2].y - c[0].y) - (c[1].y - c[0].y) * (c[2].x - c[0].x);
            if (all == 0.0) continue;
            const double w0 = side(c[1], c[2]) / all;
            const double w1 = side(c[2], c[0]) / all;
            const double w2 = side(c[0], c[1]) / all;
            if (w0 < -1e-9 || w1 < -1e-9 || w2 < -1e-9) continue;
            const double height = w0 * c[0].z + w1 * c[1].z + w2 * c[2].z;
            if (front && front->height >= height) continue;
            const Vec3 normal = (c[1] - c[0]).cross(c[2] - c[0]);
            front = Hit{height, triangles_[t].face, std::abs(normal.z) / normal.length()};
        }
        return front;
    }

    /// Whether one of the true faces, other than those beside @p edge, is in front of @p place by
    /// no more than the picture may be off, or touches it there.
    bool isUnderAHair(const topo::Edge* edge, const Vec3& place) const {
        const geo::LineCurve line(place, plane_.toViewer);
        return std::any_of(bodies_.begin(), bodies_.end(), [&](const Operand& body) {
            const auto tolerance = math::ModelTolerance::forExtent(body.bounds.diagonal());
            const geo::Interval range{-2.0 * tolerance.linear, chord_};
            return std::any_of(body.faces.begin(), body.faces.end(), [&](const auto& face) {
                const bool isOwn = std::any_of(face.sides.begin(), face.sides.end(),
                                               [&](const auto& side) { return side.edge == edge; });
                if (isOwn) return false;
                const auto met = geo::intersect::intersect(line, range, face.face->exactSurface,
                                                           face.box, tolerance);
                return std::any_of(met.points.begin(), met.points.end(), [&](const auto& p) {
                    return model::exact::pointInFace(face, p.uv, 2.0 * tolerance.linear) !=
                           model::exact::Where::Outside;
                });
            });
        });
    }

private:
    struct Triangle {
        std::array<Vec3, 3> at;
        std::string face;
    };
    static constexpr int kBins = 64;

    static int binOf(double x, double lo, double hi) {
        return std::clamp(static_cast<int>((x - lo) / (hi - lo) * kBins), 0, kBins - 1);
    }
    int binX(double x) const { return binOf(x, min_.x, max_.x); }
    int binY(double y) const { return binOf(y, min_.y, max_.y); }
    static std::size_t bin(int i, int j) { return static_cast<std::size_t>(i * kBins + j); }

    const std::vector<Operand>& bodies_;
    const ViewPlane& plane_;
    double chord_;
    std::vector<Triangle> triangles_;
    std::vector<std::vector<std::size_t>> bins_;
    Vec3 min_, max_;
};

/// How much a comparison looked at.
struct Compared {
    int seen = 0, hidden = 0;  ///< places of lines the picture tells of
    int untold = 0;            ///< places it does not
    int changes = 0;           ///< pairs of neighbouring dots with another face, or a step, between
    int wrong = 0;
};

/// The faces beside @p line, as a picture names them.
inline std::vector<std::string> facesBeside(const ViewLine& line) {
    const std::string body = std::to_string(line.body) + " ";
    if (line.edge != nullptr) {
        return {body + line.edge->halfEdge->face->topoId.tag(),
                body + line.edge->halfEdge->twin->face->topoId.tag()};
    }
    const std::string tag = line.source.tag();
    return {body + tag.substr(0, tag.rfind("/outline:"))};
}

/// Holds @p view, drawn on @p plane, against @p picture. Each place of a line that the picture
/// tells of, being seen or hidden all round, must be so in the view; an outline must have its face
/// on one side only; and wherever another face begins in the picture, or a step, a line of the view
/// must be seen. @p size is the parts' size.
inline Compared compare(const ViewLines& view, const ViewPlane& plane, const Picture& picture,
                        double size, const std::string& what) {
    Compared out;
    // What does not agree is asked again of a finer picture.
    std::optional<Picture> finer;
    enum class Told { Seen, Hidden, No };
    const auto lookAt = [&](const Picture& from, const ViewLine& line, double s) {
        const std::vector<std::string> own = facesBeside(line);
        const double round = 3.0 * from.chord();
        // How far up or down a face may be this near one of its edges.
        const double steep = 6.0 * size * std::cbrt(round / size);
        const Vec3 at = line.piece.curve->evaluate(s);
        const double high = plane.height(line.piece.placeAt(s));
        constexpr int kLooks = 9;
        int open = 0;
        int shut = 0;
        for (int k = 0; k < kLooks; ++k) {
            const double angle = 0.3 + 0.7853981633974483 * k;
            const auto hit =
                from.at(k == 0 ? at : at + Vec3(std::cos(angle), std::sin(angle), 0.0) * round);
            const bool isOwn = hit && std::find(own.begin(), own.end(), hit->face) != own.end();
            if (!hit || hit->height - high <= 4.0 * from.chord()) {
                ++open;
            } else if (!isOwn || hit->height - high > steep) {
                ++shut;
            }
        }
        // Where its own face is a little in front of it that may be that very place, or it may
        // hide it.
        return open == kLooks ? Told::Seen : shut == kLooks ? Told::Hidden : Told::No;
    };
    // Whether the face of an outline goes on on both sides of it.
    const auto goesOn = [&](const Picture& from, const ViewLine& line, double s) {
        const std::vector<std::string> own = facesBeside(line);
        const Vec3 at = line.piece.curve->evaluate(s);
        const double high = plane.height(line.piece.placeAt(s));
        const Vec3 way = line.piece.curve->derivatives(s).d1;
        const Vec3 left = Vec3(-way.y, way.x, 0.0) * (3.0 * from.chord() / way.length());
        const auto isThere = [&](const Vec3& p) {
            const auto hit = from.at(p);
            return hit && std::find(own.begin(), own.end(), hit->face) != own.end() &&
                   std::abs(hit->height - high) <= 4.0 * from.chord();
        };
        return isThere(at + left) && isThere(at - left);
    };
    for (const ViewLine& line : view.lines) {
        constexpr int kPlaces = 9;
        for (int i = 0; i < kPlaces; ++i) {
            const double s = line.piece.lo + (line.piece.hi - line.piece.lo) * (i + 0.5) / kPlaces;
            const Told told = lookAt(picture, line, s);
            if (told == Told::No) {
                ++out.untold;
                continue;
            }
            ++(told == Told::Seen ? out.seen : out.hidden);
            const auto disagrees = [&](const Picture& from, Told how) {
                if (how == Told::No) return false;
                return line.visible != (how == Told::Seen) ||
                       (line.visible && line.kind == ProjectedEdge::Kind::Silhouette &&
                        goesOn(from, line, s));
            };
            if (!disagrees(picture, told)) continue;
            if (!finer) finer.emplace(picture.finer(20.0));
            if (!disagrees(*finer, lookAt(*finer, line, s))) continue;
            // What is in front by less than a mesh can tell, as where two faces touch.
            if (!line.visible && picture.isUnderAHair(line.edge, line.piece.placeAt(s))) continue;
            ++out.wrong;
            const Vec3 at = line.piece.curve->evaluate(s);
            ADD_FAILURE() << what << ": " << line.source.tag()
                          << (line.visible ? " (seen)" : " (hidden)") << " at " << at.x << ", "
                          << at.y << ", " << line.piece.hi - line.piece.lo << " long";
        }
    }

    // Dots a hundredth of the picture apart, and which are near a line that is seen.
    constexpr int kDots = 100;
    const double chord = picture.chord();
    const Vec3 wide = picture.max() - picture.min();
    const double step = std::max(wide.x, wide.y) / kDots;
    constexpr int kSpan = kDots + 5;
    std::vector<char> near(static_cast<std::size_t>(kSpan) * kSpan, 0);
    const auto dot = [&](int i, int j) {
        return picture.min() + Vec3((i - 0.37) * step, (j - 0.41) * step, 0.0);
    };
    for (const ViewLine& line : view.lines) {
        if (!line.visible) continue;
        const auto placeAt = [&](int k, int of) {
            return line.piece.curve->evaluate(line.piece.lo +
                                              (line.piece.hi - line.piece.lo) * k / of);
        };
        double lengthwise = 0.0;
        for (int k = 0; k < 24; ++k) {
            lengthwise =
                std::max(lengthwise, 24.0 * (placeAt(k + 1, 24) - placeAt(k, 24)).length());
        }
        const int places = std::clamp(static_cast<int>(6.0 * lengthwise / step), 60, 2000);
        for (int k = 0; k <= places; ++k) {
            const Vec3 at = placeAt(k, places);
            const Vec3 from = (at - picture.min()) * (1.0 / step) + Vec3(0.37, 0.41, 0.0);
            for (int i = static_cast<int>(std::floor(from.x)) - 1; i <= from.x + 2.0; ++i) {
                for (int j = static_cast<int>(std::floor(from.y)) - 1; j <= from.y + 2.0; ++j) {
                    if (i < 0 || j < 0 || i >= kSpan || j >= kSpan) continue;
                    if ((dot(i, j) - at).length() > 1.5 * step) continue;
                    near[static_cast<std::size_t>(i * kSpan + j)] = 1;
                }
            }
        }
    }
    std::vector<std::optional<Picture::Hit>> hits;
    for (int i = 0; i < kSpan; ++i) {
        for (int j = 0; j < kSpan; ++j) hits.push_back(picture.at(dot(i, j)));
    }
    const auto changes = [&](const std::optional<Picture::Hit>& a,
                             const std::optional<Picture::Hit>& b) {
        if (!a || !b) return a.has_value() != b.has_value();
        const bool oneBody = a->face[0] == b->face[0];
        if (oneBody && a->face != b->face) return true;
        // On one face, or where two bodies go through one another, only where it is farther from
        // one to the other than their slant takes it.
        const double lean = std::min(a->lean, b->lean);
        if (lean < 0.3) return false;
        return std::abs(a->height - b->height) > 6.0 * step / lean + 10.0 * chord;
    };
    for (int i = 0; i < kSpan; ++i) {
        for (int j = 0; j < kSpan; ++j) {
            for (const auto& [i2, j2] : {std::pair{i + 1, j}, std::pair{i, j + 1}}) {
                if (i2 >= kSpan || j2 >= kSpan) continue;
                const auto one = static_cast<std::size_t>(i * kSpan + j);
                const auto two = static_cast<std::size_t>(i2 * kSpan + j2);
                if (!changes(hits[one], hits[two])) continue;
                ++out.changes;
                if (near[one] != 0 || near[two] != 0) continue;
                ++out.wrong;
                const Vec3 at = dot(i, j);
                ADD_FAILURE() << what << ": no line is seen where "
                              << (hits[one] ? hits[one]->face : "nothing") << " ends at "
                              << (hits[two] ? hits[two]->face : "nothing") << ", at " << at.x
                              << ", " << at.y;
            }
        }
    }
    return out;
}

/// Checks that no two lines of @p view that are drawn, smooth edges apart, are one along the way,
/// and that each that is not is under one that is. @p tolerance is the view's. Ends of lines that
/// part slowly are not looked at.
inline void checkCovered(const ViewLines& view, double tolerance, const std::string& what) {
    // Each cut to its stretch: one that comes back over itself has its nearest place there.
    std::map<const ViewLine*, std::shared_ptr<const geo::Curve3>> own;
    for (const ViewLine& line : view.lines) {
        const auto& piece = line.piece;
        own[&line] = piece.curve->kind() == geo::CurveKind::Nurbs
                         ? piece.curve->toNurbs(piece.lo, piece.hi)
                         : piece.curve;
    }
    const auto passes = [&](const ViewLine& line, const Vec3& at) {
        const auto place =
            model::exact::nearestOn(*own.at(&line), line.piece.lo, line.piece.hi, at);
        return place.distance <= 3.0 * tolerance;
    };
    for (const ViewLine& line : view.lines) {
        const auto [from, to] = std::pair{line.piece.lo, line.piece.hi};
        const Vec3 first = line.piece.curve->evaluate(from);
        if ((line.piece.curve->evaluate(from + 0.52 * (to - from)) - first).length() <
                1e4 * tolerance &&
            (line.piece.curve->evaluate(to) - first).length() < 1e4 * tolerance) {
            continue;
        }
        const auto isOver = [&](const ViewLine& other) {
            if (&other == &line || other.covered) return false;
            if (other.kind == ProjectedEdge::Kind::Tangent && line.kind != other.kind) return false;
            return line.covered || other.visible == line.visible;
        };
        const std::array<double, 5> parts = {0.02, 0.31, 0.52, 0.73, 0.98};
        const auto at = [&](double part) {
            return line.piece.curve->evaluate(line.piece.lo +
                                              part * (line.piece.hi - line.piece.lo));
        };
        if (line.covered) {
            for (const double part : parts) {
                EXPECT_TRUE(std::any_of(view.lines.begin(), view.lines.end(),
                                        [&](const ViewLine& other) {
                                            return isOver(other) && passes(other, at(part));
                                        }))
                    << what << ": nothing is over " << line.source.tag() << " at " << at(part).x
                    << ", " << at(part).y;
            }
            continue;
        }
        if (line.kind == ProjectedEdge::Kind::Tangent) continue;
        for (const ViewLine& other : view.lines) {
            if (!isOver(other)) continue;
            EXPECT_FALSE(std::all_of(parts.begin(), parts.end(),
                                     [&](double part) { return passes(other, at(part)); }))
                << what << ": " << line.source.tag() << " is under " << other.source.tag() << " at "
                << at(0.5).x << ", " << at(0.5).y;
        }
    }
}

}  // namespace hz::view_picture
