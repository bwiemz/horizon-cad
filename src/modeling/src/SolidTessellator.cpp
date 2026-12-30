#include "horizon/modeling/SolidTessellator.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "horizon/geometry/curves/Curve3.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/HalfEdge.h"

namespace hz::model {

using hz::math::Vec3;

namespace {

/// @p mesh, an exact face's, added to @p out: its corners in the order its triangles come to them,
/// each shaded by the surface's normal there, or by its triangle where the surface has none.
void appendFace(const FaceMesh& mesh, geo::MeshData& out) {
    const auto add = [&out](const Vec3& p, const Vec3& n) {
        const auto index = static_cast<uint32_t>(out.positions.size() / 3);
        out.positions.insert(out.positions.end(), {static_cast<float>(p.x), static_cast<float>(p.y),
                                                   static_cast<float>(p.z)});
        out.normals.insert(out.normals.end(), {static_cast<float>(n.x), static_cast<float>(n.y),
                                               static_cast<float>(n.z)});
        return index;
    };
    constexpr uint32_t kNone = std::numeric_limits<uint32_t>::max();
    std::vector<uint32_t> placeOf(mesh.points.size(), kNone);
    for (const auto& triangle : mesh.triangles) {
        const Vec3& first = mesh.points[triangle[0]];
        Vec3 flat = (mesh.points[triangle[1]] - first).cross(mesh.points[triangle[2]] - first);
        const double flatLength = flat.length();
        flat = flatLength > 1e-30 ? flat / flatLength : Vec3(0, 0, 1);
        for (const std::uint32_t corner : triangle) {
            const Vec3 normal = corner < mesh.normals.size() ? mesh.normals[corner] : Vec3();
            const double length = normal.length();
            if (!(length > 1e-30)) {
                out.indices.push_back(add(mesh.points[corner], flat));
                continue;
            }
            if (placeOf[corner] == kNone)
                placeOf[corner] = add(mesh.points[corner], normal / length);
            out.indices.push_back(placeOf[corner]);
        }
    }
}

/// A face's unit normal from its outer loop (Newell's method), or zero.
Vec3 loopNormal(const topo::Face& face) {
    Vec3 normal;
    if (!face.outerLoop || !face.outerLoop->halfEdge) return normal;
    const topo::HalfEdge* start = face.outerLoop->halfEdge;
    const topo::HalfEdge* he = start;
    size_t guard = 0;
    do {
        if (!he->origin || !he->next || !he->next->origin) return Vec3();
        const Vec3& a = he->origin->point;
        const Vec3& b = he->next->origin->point;
        normal.x += (a.y - b.y) * (a.z + b.z);
        normal.y += (a.z - b.z) * (a.x + b.x);
        normal.z += (a.x - b.x) * (a.y + b.y);
        he = he->next;
    } while (he && he != start && ++guard < 1000000);
    const double len = normal.length();
    return len > 1e-30 ? normal / len : Vec3();
}

/// Whether the edge between @p a and @p b, two flat faces that each stand for a round one, is one
/// the part shows: not a seam between two facets of one round face (the same surface, or two
/// meeting at a gentle bend), nor a line across one flat face split in two.
bool showsAsEdge(const topo::Face& a, const topo::Face& b,
                 std::unordered_map<const topo::Face*, Vec3>& normals) {
    if (a.analyticSurface == b.analyticSurface) return false;
    const auto normalOf = [&normals](const topo::Face& f) {
        const auto it = normals.find(&f);
        if (it != normals.end()) return it->second;
        return normals.emplace(&f, loopNormal(f)).first->second;
    };
    constexpr double kSmooth = 0.8660254037844387;  // cos 30 degrees
    return normalOf(a).dot(normalOf(b)) <= kSmooth;
}

/// The angle between two directions; 0 when either is zero.
double turnBetween(const Vec3& a, const Vec3& b) {
    if (a.lengthSquared() <= 0.0 || b.lengthSquared() <= 0.0) return 0.0;
    return std::atan2(a.cross(b).length(), a.dot(b));
}

/// Points along an exact edge's curve, @p curve from @p t0 to @p t1, strictly between its ends:
/// each chord within half the tolerance of @p fineness of the curve at its middle and turning by at
/// most half its angle (TrimmedFaceMesher's sampling of the faces' boundaries), so that the line
/// runs where the faces it parts meet.
void sampleBetween(const geo::Curve3& curve, double t0, double t1, const MeshFineness& fineness,
                   const std::function<void(const Vec3&)>& add) {
    if (curve.kind() == geo::CurveKind::Line) return;  // its ends are all of it
    constexpr int kPieces = 8;  // a closed curve's ends meet: its middle is found first
    constexpr int kDepth = 10;  // at most 8 x 1024 chords
    const double most = 0.5 * fineness.maxAngle;  // radians
    const double sag = 0.5 * fineness.chordTolerance;
    const std::function<void(double, const Vec3&, double, const Vec3&, int)> split =
        [&](double a, const Vec3& pa, double b, const Vec3& pb, int depth) {
            const double m = 0.5 * (a + b);
            const Vec3 pm = curve.evaluate(m);
            const Vec3 chord = pb - pa;
            const double length2 = chord.lengthSquared();
            const double along =
                length2 > 0.0 ? std::clamp((pm - pa).dot(chord) / length2, 0.0, 1.0) : 0.0;
            const double off = (pm - (pa + chord * along)).length();
            const double turn = turnBetween(curve.derivatives(a).d1, curve.derivatives(b).d1);
            if (depth < kDepth && (off > sag || turn > most)) {
                split(a, pa, m, pm, depth + 1);
                add(pm);
                split(m, pm, b, pb, depth + 1);
            }
        };
    Vec3 last = curve.evaluate(t0);
    for (int i = 1; i <= kPieces; ++i) {
        const double a = t0 + (t1 - t0) * static_cast<double>(i - 1) / kPieces;
        const double b = t0 + (t1 - t0) * static_cast<double>(i) / kPieces;
        const Vec3 pb = curve.evaluate(b);
        split(a, last, b, pb, 0);
        if (i < kPieces) add(pb);
        last = pb;
    }
}

/// @p solid meshed as @p options say, one fineness for all of it; each face that cannot be, finer
/// than that: one whose tolerance is wider than itself may be drawn by a finer one alone.
/// @p options say then how fine each face is.
std::vector<FaceMesh> meshOrFiner(const topo::Solid& solid, MeshOptions& options) {
    constexpr int kFinerTries = 2;
    constexpr double kFiner = 4.0;  // times as fine, each
    std::vector<FaceMesh> meshes = TrimmedFaceMesher::meshSolid(solid, options);
    std::unordered_map<const topo::Face*, MeshFineness> finer;
    for (int i = 0; i < kFinerTries; ++i) {
        std::size_t found = 0;
        for (const FaceMesh& mesh : meshes) {
            if (mesh.problem.empty()) continue;
            finer.emplace(mesh.face, options).first->second.chordTolerance /= kFiner;
            ++found;
        }
        if (found == 0 || (options.cancelled != nullptr && *options.cancelled)) break;
        MeshOptions tried = options;
        const MeshFineness usual = options;
        tried.finenessOf = [finer, usual](const topo::Face& face) {
            const auto it = finer.find(&face);
            return it != finer.end() ? it->second : usual;
        };
        std::vector<FaceMesh> again = TrimmedFaceMesher::meshSolid(solid, tried);
        const auto left = static_cast<std::size_t>(
            std::count_if(again.begin(), again.end(),
                          [](const FaceMesh& mesh) { return !mesh.problem.empty(); }));
        if (left > found) break;
        meshes = std::move(again);
        options = std::move(tried);
        if (left == 0) break;
    }
    return meshes;
}

/// The edges the part shows, as polylines along their curves. An edge with its face on both sides
/// (a seam of a periodic face) is never one.
void appendEdges(const topo::Solid& solid, const MeshOptions& options, geo::MeshData& out) {
    std::unordered_map<const topo::Face*, Vec3> normals;
    for (const auto& edge : solid.edges()) {
        const topo::HalfEdge* he = edge.halfEdge;
        if (!edge.exactCurve || !he || !he->origin || !he->next || !he->next->origin || !he->face) {
            continue;
        }
        const topo::Face* other = he->twin != nullptr ? he->twin->face : nullptr;
        if (other == he->face) continue;
        if (other != nullptr && he->face->analyticSurface && other->analyticSurface &&
            !showsAsEdge(*he->face, *other, normals)) {
            continue;
        }
        geo::MeshData::Edge shown;
        shown.tag = edge.topoId.tag();
        const auto add = [&shown](const Vec3& p) {
            shown.points.push_back(static_cast<float>(p.x));
            shown.points.push_back(static_cast<float>(p.y));
            shown.points.push_back(static_cast<float>(p.z));
        };
        // From its vertex to its other, along its curve between (curveStart to curveEnd).
        add(he->origin->point);
        if (edge.curveEnd != edge.curveStart) {
            MeshFineness own = options;
            if (options.finenessOf) own = finenessOfEdge(edge, options.finenessOf);
            sampleBetween(*edge.exactCurve, edge.curveStart, edge.curveEnd, own, add);
        }
        add(he->next->origin->point);
        out.edges.push_back(std::move(shown));
    }
}

}  // namespace

double SolidTessellator::displayTolerance(double extent) {
    // The owner's tolerance; a size that cannot be measured is drawn to the least.
    const double owners = kDisplayRelativeTolerance * extent;
    if (!(owners > kDisplayTolerance) || !std::isfinite(owners)) return kDisplayTolerance;
    // Stepped down to the quarter octave below it (Ruling 29): log2 may round a size on a step
    // either way, so one a last bit above the owner's is taken a step down.
    const double steps = std::floor(kDisplayStepsPerOctave * std::log2(owners / kDisplayTolerance));
    double stepped = kDisplayTolerance * std::exp2(steps / kDisplayStepsPerOctave);
    if (stepped > owners) {
        stepped = kDisplayTolerance * std::exp2((steps - 1.0) / kDisplayStepsPerOctave);
    }
    return stepped;
}

double SolidTessellator::displayTolerance(const topo::Solid& solid) {
    return displayTolerance(topo::exactExtent(solid));
}

double SolidTessellator::displayTolerance(const std::vector<const topo::Solid*>& bodies) {
    return displayTolerance(topo::exactExtent(bodies));
}

geo::MeshData SolidTessellator::tessellate(const topo::Solid& solid) {
    return tessellate(solid, displayTolerance(solid));
}

geo::MeshData SolidTessellator::tessellate(
    const topo::Solid& solid, double tolerance, std::string* problem,
    const std::atomic<bool>* cancelled,
    const std::function<MeshFineness(const topo::Face&)>& finenessOf) {
    geo::MeshData result;

    // Each triangle records the face it came from, by name, so a click on it names the face. A face
    // that cannot be meshed is said, not thrown, and left out.
    MeshOptions options;
    options.chordTolerance = tolerance;
    options.maxAngle = kDisplayMaxAngle;
    options.finenessOf = finenessOf;
    options.cancelled = cancelled;
    if (problem != nullptr) problem->clear();
    const std::vector<FaceMesh> meshes =
        finenessOf ? TrimmedFaceMesher::meshSolid(solid, options) : meshOrFiner(solid, options);
    for (const FaceMesh& mesh : meshes) {
        const std::string& tag = mesh.face->topoId.tag();
        if (!mesh.problem.empty() && problem != nullptr && problem->empty()) {
            *problem = tag + ": " + mesh.problem;
        }
        if (mesh.triangles.empty()) continue;
        appendFace(mesh, result);
        const auto face = static_cast<uint32_t>(result.faceTags.size());
        result.faceTags.push_back(tag);
        result.triangleFaces.resize(result.indices.size() / 3, face);
    }
    appendEdges(solid, options, result);

    return result;
}

}  // namespace hz::model
