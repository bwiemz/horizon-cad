#include "horizon/modeling/MateGeometry.h"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <vector>

#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/modeling/EdgeProjection.h"
#include "horizon/modeling/FacePlane.h"
#include "horizon/modeling/Naming.h"
#include "horizon/topology/Queries.h"

namespace hz::model {

using hz::math::Vec3;

MateFrame MateFrame::transformed(const math::Mat4& m) const {
    MateFrame out = *this;
    out.origin = m.transformPoint(origin);
    out.direction = m.transformDirection(direction).normalized();
    return out;
}

const topo::Face* MateGeometry::findFace(const topo::Solid& solid, const topo::TopologyID& id) {
    return model::findFace(solid, id.tag());
}

namespace {

/// Points of a surface, each with its normal, a unit vector.
struct Samples {
    std::vector<Vec3> points;
    std::vector<Vec3> normals;
};

Samples samplesOf(const geo::NurbsSurface& surface) {
    const double u0 = surface.uMin(), u1 = surface.uMax();
    const double v0 = surface.vMin(), v1 = surface.vMax();

    // Sample surface points and normals on a 5x5 parameter grid, each point
    // with its normal: a degenerate sample (an apex, a pole) is left out
    // whole. Keeping its point and not its normal put the two lists out of
    // step, and every fit below reads them in pairs.
    std::vector<Vec3> sampled;
    std::vector<Vec3> sampledNormals;
    for (int i = 0; i < 5; ++i) {
        for (int j = 0; j < 5; ++j) {
            const double u = u0 + (u1 - u0) * (0.25 * i);
            const double v = v0 + (v1 - v0) * (0.25 * j);
            const Vec3 n = surface.normal(u, v);
            if (n.length() < 1e-12) continue;
            sampled.push_back(surface.evaluate(u, v));
            sampledNormals.push_back(n.normalized());
        }
    }
    // Nor a sample at a point the patch collapses to (a sphere's pole, a
    // cone's apex): several parameters meet there, and its normal, however
    // long, is none of the surface's.
    double extent = 0.0;
    for (const Vec3& p : sampled) extent = std::max(extent, (p - sampled.front()).length());
    const double coincident = 1e-9 * std::max(extent, 1.0);
    Samples samples;
    for (size_t i = 0; i < sampled.size(); ++i) {
        const bool collapsed = std::any_of(sampled.begin(), sampled.end(), [&](const Vec3& q) {
            return &q != &sampled[i] && (q - sampled[i]).length() <= coincident;
        });
        if (collapsed) continue;
        samples.points.push_back(sampled[i]);
        samples.normals.push_back(sampledNormals[i]);
    }
    return samples;
}

/// The point of the line through @p on along @p way, a unit vector, that is nearest to the part's
/// origin.
Vec3 nearestOn(const Vec3& on, const Vec3& way) {
    return on - way * on.dot(way);
}

/// The frame of the cone @p face is on: from its apex, along its axis into the part of it that
/// @p face is.
MateFrame frameOf(const geo::Cone& cone, const topo::Face& face) {
    MateFrame frame;
    frame.kind = MateFrameKind::Conical;
    const double slope = std::tan(cone.halfAngle());
    frame.direction = cone.frame().z.normalized();
    frame.origin = cone.frame().origin - frame.direction * (cone.radius() / slope);
    frame.angle = std::abs(cone.halfAngle());
    // By the corner that is farthest along: one may be the apex.
    double along = 0.0;
    for (const auto* v : topo::faceVertices(&face)) {
        const double at = (v->point - frame.origin).dot(frame.direction);
        if (std::abs(at) > std::abs(along)) along = at;
    }
    if (along < 0.0) frame.direction = frame.direction * -1.0;
    return frame;
}

}  // namespace

std::optional<MateFrame> MateGeometry::exactFrame(const topo::Face& face) {
    MateFrame frame;
    if (const auto plane = planeOf(face, 1.0)) {
        frame.kind = MateFrameKind::Planar;
        frame.origin = plane->origin;
        frame.direction = plane->normal;
        return frame;
    }
    const geo::Surface* surface = face.exactSurface.get();
    if (const auto* cylinder = dynamic_cast<const geo::Cylinder*>(surface)) {
        frame.kind = MateFrameKind::Cylindrical;
        frame.direction = cylinder->frame().z.normalized();
        frame.origin = nearestOn(cylinder->frame().origin, frame.direction);
        frame.radius = cylinder->radius();
        return frame;
    }
    if (const auto* cone = dynamic_cast<const geo::Cone*>(surface)) return frameOf(*cone, face);
    if (const auto* sphere = dynamic_cast<const geo::Sphere*>(surface)) {
        frame.kind = MateFrameKind::Spherical;
        frame.origin = sphere->frame().origin;
        frame.direction = Vec3::UnitZ;
        frame.radius = sphere->radius();
        return frame;
    }
    // One of a part read from a file may be round and held as a B-spline.
    if (const auto* spline = dynamic_cast<const geo::NurbsSurface*>(surface)) {
        const Samples samples = samplesOf(*spline);
        if (samples.normals.size() >= 4) return roundFrame(samples.points, samples.normals);
    }
    return std::nullopt;
}

std::optional<MateFrame> MateGeometry::frameForFace(const topo::Face& face) {
    if (face.exactSurface && !face.analyticSurface) return exactFrame(face);
    // Prefer the ideal surface the face approximates over its carrier.
    // Curved primitives are faceted, so a lateral facet's carrier is a plane
    // and would yield a planar mate frame; the analytic surface is what lets
    // one pick on that facet still resolve the cylinder it belongs to.
    const auto* carrier = face.analyticSurface ? face.analyticSurface.get() : face.surface.get();
    if (carrier == nullptr) return std::nullopt;
    const auto& surface = *carrier;
    const Samples samples = samplesOf(surface);
    const std::vector<Vec3>& normals = samples.normals;
    if (normals.size() < 4) return std::nullopt;

    // Planar test: all normals agree.
    constexpr double kPlanarTol = 1e-6;
    bool planar = true;
    for (const auto& n : normals) {
        if (n.dot(normals.front()) < 1.0 - kPlanarTol) {
            planar = false;
            break;
        }
    }

    if (planar) {
        MateFrame frame;
        frame.kind = MateFrameKind::Planar;
        frame.direction = normals.front();
        // Out of the part. The surface's normal follows the way it was laid
        // out, and a box's bottom, back and left faces, an extrusion's
        // bottom cap and the sides of a profile drawn clockwise face in: a
        // Tangent mate put a cylinder inside the box, and a Distance or an
        // Angle mate measured from the inside. The face's loop, by its
        // solid's winding, says which side is out.
        if (face.shell != nullptr && face.shell->solid != nullptr) {
            const Vec3 out = topo::loopNormal(&face) * outwardSign(*face.shell->solid);
            if (out.dot(frame.direction) < 0.0) frame.direction = frame.direction * -1.0;
        }
        // Origin: centroid of the face's vertex loop (more representative
        // than the parameter-space midpoint for trimmed faces).
        auto verts = topo::faceVertices(&face);
        if (!verts.empty()) {
            Vec3 sum = Vec3::Zero;
            for (const auto* v : verts) sum = sum + v->point;
            frame.origin = sum * (1.0 / static_cast<double>(verts.size()));
        } else {
            frame.origin = surface.evaluate(0.5 * (surface.uMin() + surface.uMax()),
                                            0.5 * (surface.vMin() + surface.vMax()));
        }
        return frame;
    }
    return roundFrame(samples.points, normals);
}

std::optional<MateFrame> MateGeometry::roundFrame(const std::vector<Vec3>& points,
                                                  const std::vector<Vec3>& normals) {
    const auto count = static_cast<Eigen::Index>(points.size());
    double scale = 0.0;
    for (const Vec3& p : points) scale = std::max(scale, (p - points.front()).length());
    const double fitTol = 1e-6 * std::max(scale, 1.0);

    // Sphere (Phase 160): every sample its centre plus radius times its
    // normal, one centre and one radius for all.
    {
        Eigen::MatrixXd A(3 * count, 4);
        Eigen::VectorXd b(3 * count);
        for (Eigen::Index i = 0; i < count; ++i) {
            const Vec3& p = points[static_cast<size_t>(i)];
            const Vec3& n = normals[static_cast<size_t>(i)];
            const double pc[3] = {p.x, p.y, p.z};
            const double nc[3] = {n.x, n.y, n.z};
            for (int k = 0; k < 3; ++k) {
                A.row(3 * i + k) << (k == 0 ? 1.0 : 0.0), (k == 1 ? 1.0 : 0.0),
                    (k == 2 ? 1.0 : 0.0), nc[k];
                b(3 * i + k) = pc[k];
            }
        }
        const Eigen::Vector4d fit = A.colPivHouseholderQr().solve(b);
        const double fitError = (A * fit - b).lpNorm<Eigen::Infinity>();
        if (std::abs(fit(3)) > fitTol && fitError < fitTol) {
            MateFrame frame;
            frame.kind = MateFrameKind::Spherical;
            frame.origin = Vec3(fit(0), fit(1), fit(2));
            frame.direction = Vec3::UnitZ;
            frame.radius = std::abs(fit(3));
            return frame;
        }
    }

    // Cylindrical extraction.
    // Axis direction: the vector orthogonal to all sampled normals — the
    // eigenvector of sum(n nᵀ) with the smallest eigenvalue.
    Eigen::Matrix3d scatter = Eigen::Matrix3d::Zero();
    for (const auto& n : normals) {
        Eigen::Vector3d en(n.x, n.y, n.z);
        scatter += en * en.transpose();
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(scatter);
    if (eig.eigenvalues()(0) > 1e-6 * eig.eigenvalues()(2)) {
        return conicalFrame(points, normals, fitTol);  // not a cylinder: a cone, or nothing
    }
    Eigen::Vector3d eAxis = eig.eigenvectors().col(0);
    Vec3 axis(eAxis.x(), eAxis.y(), eAxis.z());
    axis = axis.normalized();

    // Radius and axis point via least squares in the plane orthogonal to
    // the axis: for each sample, origin_perp + r * n_perp = p_perp.
    Vec3 e1 = axis.cross(std::abs(axis.x) < 0.9 ? Vec3(1, 0, 0) : Vec3(0, 1, 0)).normalized();
    Vec3 e2 = axis.cross(e1).normalized();

    Eigen::MatrixXd A(2 * count, 3);
    Eigen::VectorXd b(2 * count);
    for (Eigen::Index i = 0; i < count; ++i) {
        const Vec3& p = points[static_cast<size_t>(i)];
        const Vec3& n = normals[static_cast<size_t>(i)];
        A(2 * i, 0) = 1.0;
        A(2 * i, 1) = 0.0;
        A(2 * i, 2) = e1.dot(n);
        b(2 * i) = e1.dot(p);
        A(2 * i + 1, 0) = 0.0;
        A(2 * i + 1, 1) = 1.0;
        A(2 * i + 1, 2) = e2.dot(n);
        b(2 * i + 1) = e2.dot(p);
    }
    Eigen::Vector3d sol = A.colPivHouseholderQr().solve(b);
    // The normals across a narrow piece of a cone are all but square to a line too: one across the
    // cone, that no cylinder of these points has for its axis.
    if ((A * sol - b).lpNorm<Eigen::Infinity>() > fitTol) {
        return conicalFrame(points, normals, fitTol);
    }

    MateFrame frame;
    frame.kind = MateFrameKind::Cylindrical;
    frame.direction = axis;
    frame.origin = e1 * sol(0) + e2 * sol(1);
    frame.radius = std::abs(sol(2));
    return frame;
}

std::optional<MateFrame> MateGeometry::conicalFrame(const std::vector<Vec3>& points,
                                                    const std::vector<Vec3>& normals,
                                                    double tolerance) {
    // A cone's normals make one angle with its axis: their tips lie on a
    // circle of the unit sphere, in a plane facing along the axis.
    const auto count = static_cast<Eigen::Index>(normals.size());
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    for (const Vec3& n : normals) mean += Eigen::Vector3d(n.x, n.y, n.z);
    mean /= static_cast<double>(count);
    Eigen::Matrix3d spread = Eigen::Matrix3d::Zero();
    for (const Vec3& n : normals) {
        const Eigen::Vector3d d = Eigen::Vector3d(n.x, n.y, n.z) - mean;
        spread += d * d.transpose();
    }
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(spread);
    const Eigen::Vector3d e = eig.eigenvectors().col(0);
    Vec3 axis = Vec3(e.x(), e.y(), e.z()).normalized();
    const double along = axis.dot(Vec3(mean.x(), mean.y(), mean.z()));
    for (const Vec3& n : normals) {
        if (std::abs(n.dot(axis) - along) > 1e-6) return std::nullopt;
    }
    // Its apex is on every tangent plane: n . apex = n . p for each sample.
    Eigen::MatrixXd A(count, 3);
    Eigen::VectorXd b(count);
    for (Eigen::Index i = 0; i < count; ++i) {
        const Vec3& n = normals[static_cast<size_t>(i)];
        A.row(i) << n.x, n.y, n.z;
        b(i) = n.dot(points[static_cast<size_t>(i)]);
    }
    const Eigen::Vector3d apex = A.colPivHouseholderQr().solve(b);
    if ((A * apex - b).lpNorm<Eigen::Infinity>() > tolerance) return std::nullopt;
    MateFrame frame;
    frame.kind = MateFrameKind::Conical;
    frame.origin = Vec3(apex.x(), apex.y(), apex.z());
    // Pointing from the apex into the cone.
    Vec3 centroid;
    for (const Vec3& p : points) centroid = centroid + p;
    centroid = centroid * (1.0 / static_cast<double>(points.size()));
    if ((centroid - frame.origin).dot(axis) < 0.0) axis = axis * -1.0;
    frame.direction = axis;
    frame.angle = std::asin(std::clamp(std::abs(along), 0.0, 1.0));  // from the axis to the side
    return frame;
}

namespace {

/// The frame that all of @p edges, exact ones, lie on, a line or a circle; nullopt where they are
/// not on one, as the two lines in which a plane cuts a cylinder's side.
std::optional<MateFrame> frameOnAll(const std::vector<const topo::Edge*>& edges) {
    std::vector<Vec3> ends;
    double size = 0.0;
    for (const topo::Edge* e : edges) {
        for (const double t : {e->curveStart, 0.5 * (e->curveStart + e->curveEnd), e->curveEnd}) {
            ends.push_back(e->exactCurve->evaluate(t));
            size = std::max(size, (ends.back() - ends.front()).length());
        }
    }
    const double near = 10.0 * math::ModelTolerance::forExtent(size).linear;
    MateFrame frame;
    const geo::Curve3* first = edges.front()->exactCurve.get();
    if (const auto* circle = dynamic_cast<const geo::CircleCurve*>(first)) {
        frame.kind = MateFrameKind::Circle;
        frame.origin = circle->frame().origin;
        frame.direction = circle->frame().z.normalized();
        frame.radius = circle->radius();
    } else {
        frame.kind = MateFrameKind::Line;
        frame.origin = ends.front();
        frame.direction = first->derivatives(edges.front()->curveStart).d1.normalized();
    }
    const bool isOne = std::all_of(ends.begin(), ends.end(), [&](const Vec3& p) {
        const Vec3 d = p - frame.origin;
        const double along = d.dot(frame.direction);
        const double off = (d - frame.direction * along).length();
        return frame.kind == MateFrameKind::Line
                   ? off <= near
                   : std::abs(along) <= near && std::abs(off - frame.radius) <= near;
    });
    if (!isOne) return std::nullopt;
    return frame;
}

}  // namespace

std::optional<MateFrame> MateGeometry::frameForEdge(const topo::Solid& solid,
                                                    const std::string& edge) {
    // Its pieces. Where no edge goes by the name, those of the face flush with one that did.
    std::vector<const topo::Edge*> edges;
    for (const bool flush : {false, true}) {
        if (!edges.empty()) break;
        for (const auto& e : solid.edges()) {
            const topo::HalfEdge* he = e.halfEdge;
            if (!e.topoId.isValid() || he == nullptr || he->origin == nullptr ||
                he->next == nullptr || he->next->origin == nullptr) {
                continue;
            }
            if (flush ? !isFlushEdge(e, edge) : wholeEdgeName(e.topoId.tag()) != edge) continue;
            edges.push_back(&e);
        }
    }
    return frameForEdges(edges);
}

std::optional<MateFrame> MateGeometry::frameForEdges(const std::vector<const topo::Edge*>& edges) {
    if (edges.empty()) return std::nullopt;
    // One that is a chord is no line of its own.
    const auto allAre = [&edges](const auto& is) {
        return std::all_of(edges.begin(), edges.end(), [&is](const topo::Edge* e) {
            return e->exactCurve != nullptr && e->analyticCurve == nullptr &&
                   is(e->exactCurve->kind());
        });
    };
    if (allAre([](geo::CurveKind kind) { return kind == geo::CurveKind::Line; }) ||
        allAre([](geo::CurveKind kind) { return kind == geo::CurveKind::Circle; })) {
        return frameOnAll(edges);
    }
    // Every point of it that the part keeps, its chords' ends; and those along a curve that may
    // be round or straight and is held as a B-spline.
    std::vector<Vec3> points;
    for (const topo::Edge* e : edges) {
        points.push_back(e->halfEdge->origin->point);
        if (e->exactCurve && e->exactCurve->kind() != geo::CurveKind::Line) {
            constexpr int kParts = 8;
            for (int k = 1; k < kParts; ++k) {
                points.push_back(e->exactCurve->evaluate(
                    e->curveStart + (e->curveEnd - e->curveStart) * k / kParts));
            }
        }
        points.push_back(e->halfEdge->next->origin->point);
    }
    Vec3 far = points.front();
    for (const Vec3& p : points) {
        if ((p - points.front()).length() > (far - points.front()).length()) far = p;
    }
    const double span = (far - points.front()).length();
    if (span < 1e-12) return std::nullopt;
    const Vec3 along = (far - points.front()) * (1.0 / span);
    const double tolerance = 1e-9 * std::max(span, 1.0);

    // Straight: a line, through its first point.
    Vec3 widest = points.front();
    double off = 0.0;
    for (const Vec3& p : points) {
        const Vec3 d = p - points.front();
        const double o = (d - along * d.dot(along)).length();
        if (o > off) {
            off = o;
            widest = p;
        }
    }
    if (off <= tolerance) {
        MateFrame frame;
        frame.kind = MateFrameKind::Line;
        frame.origin = points.front();
        frame.direction = along;
        return frame;
    }

    // Round: the circle through three points well apart, which the others
    // must be on.
    const Vec3 a = points.front();
    const Vec3 ab = far - a;
    const Vec3 ac = widest - a;
    const Vec3 normal = ab.cross(ac);
    const double n2 = normal.dot(normal);
    if (n2 < 1e-24) return std::nullopt;
    const Vec3 centre =
        a + (normal.cross(ab) * ac.dot(ac) + ac.cross(normal) * ab.dot(ab)) * (0.5 / n2);
    const double radius = (a - centre).length();
    const Vec3 unit = normal.normalized();
    for (const Vec3& p : points) {
        if (std::abs((p - centre).length() - radius) > 1e-6 * std::max(radius, 1.0) ||
            std::abs((p - centre).dot(unit)) > 1e-6 * std::max(radius, 1.0)) {
            return std::nullopt;  // neither straight nor round
        }
    }
    MateFrame frame;
    frame.kind = MateFrameKind::Circle;
    frame.origin = centre;
    frame.direction = unit;
    frame.radius = radius;
    return frame;
}

}  // namespace hz::model
