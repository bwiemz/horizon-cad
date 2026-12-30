#include "PartShape.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <exception>
#include <iomanip>
#include <optional>
#include <sstream>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

#include "horizon/geometry/Frame.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/IntersectionCurve.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Constants.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/SolidTessellator.h"
#include "horizon/modeling/TrimmedFaceMesher.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/HalfEdge.h"

namespace hz::doc {

namespace {

/// An FNV-1a hash of 64-bit words, and of the things a body is defined by, bit for bit.
class Hash {
public:
    std::uint64_t value() const { return m_hash; }

    Hash& word(std::uint64_t w) {
        for (int i = 0; i < 8; ++i) {
            m_hash ^= (w >> (8 * i)) & 0xFFU;
            m_hash *= 1099511628211ULL;
        }
        return *this;
    }
    Hash& real(double value) {
        if (value == 0.0) value = 0.0;  // -0 as 0: a read may give either for a direction's 0
        std::uint64_t bits = 0;
        std::memcpy(&bits, &value, sizeof bits);
        return word(bits);
    }
    Hash& point(const math::Vec3& p) { return real(p.x).real(p.y).real(p.z); }
    Hash& text(const std::string& s) {
        word(s.size());
        for (const char c : s) {
            m_hash ^= static_cast<unsigned char>(c);
            m_hash *= 1099511628211ULL;
        }
        return *this;
    }
    Hash& frame(const geo::Frame& f) { return point(f.origin).point(f.x).point(f.y).point(f.z); }
    Hash& reals(const std::vector<double>& values) {
        word(values.size());
        for (const double v : values) real(v);
        return *this;
    }

    /// A surface by its definition: its kind, frame and sizes, or a B-spline's degrees, control
    /// points, weights and knots.
    Hash& surface(const geo::Surface& s) {
        word(static_cast<std::uint64_t>(s.kind()));
        if (const auto* plane = dynamic_cast<const geo::Plane*>(&s)) {
            return frame(plane->frame()).real(plane->scale());
        }
        if (const auto* cylinder = dynamic_cast<const geo::Cylinder*>(&s)) {
            return frame(cylinder->frame()).real(cylinder->radius()).real(cylinder->axialScale());
        }
        if (const auto* cone = dynamic_cast<const geo::Cone*>(&s)) {
            return frame(cone->frame())
                .real(cone->radius())
                .real(cone->halfAngle())
                .real(cone->axialScale());
        }
        if (const auto* sphere = dynamic_cast<const geo::Sphere*>(&s)) {
            return frame(sphere->frame()).real(sphere->radius());
        }
        if (const auto* torus = dynamic_cast<const geo::Torus*>(&s)) {
            return frame(torus->frame()).real(torus->majorRadius()).real(torus->minorRadius());
        }
        if (const auto* spline = dynamic_cast<const geo::NurbsSurface*>(&s)) {
            word(static_cast<std::uint64_t>(spline->degreeU()));
            word(static_cast<std::uint64_t>(spline->degreeV()));
            for (const auto& row : spline->controlPoints()) {
                word(row.size());
                for (const math::Vec3& p : row) point(p);
            }
            for (const auto& row : spline->weights()) reals(row);
            return reals(spline->knotsU()).reals(spline->knotsV());
        }
        // A kind with no definition read here: its map, at points within its ranges.
        for (const double fu : {0.13, 0.5, 0.87}) {
            for (const double fv : {0.21, 0.5, 0.79}) {
                point(s.evaluate(within(s.uRange(), fu), within(s.vRange(), fv)));
            }
        }
        return *this;
    }

    /// A curve by its definition: its kind, its line, frame and radii, or a B-spline's degree,
    /// control points, weights and knots (its own, or its fit's where two surfaces cross).
    Hash& curve(const geo::Curve3& c) {
        word(static_cast<std::uint64_t>(c.kind()));
        if (const auto* line = dynamic_cast<const geo::LineCurve*>(&c)) {
            return point(line->origin()).point(line->direction()).real(line->scale());
        }
        if (const auto* circle = dynamic_cast<const geo::CircleCurve*>(&c)) {
            return frame(circle->frame()).real(circle->radius());
        }
        if (const auto* ellipse = dynamic_cast<const geo::EllipseCurve*>(&c)) {
            return frame(ellipse->frame())
                .real(ellipse->majorRadius())
                .real(ellipse->minorRadius());
        }
        if (const auto* spline = dynamic_cast<const geo::NurbsCurve*>(&c)) {
            word(static_cast<std::uint64_t>(spline->degree()));
            word(spline->controlPoints().size());
            for (const math::Vec3& p : spline->controlPoints()) point(p);
            return reals(spline->weights()).reals(spline->knots());
        }
        if (const auto* found = dynamic_cast<const geo::IntersectionCurve*>(&c)) {
            // Its fit is what is drawn; the surfaces it is on are the faces'.
            return real(found->tolerance()).curve(*found->fit());
        }
        for (const double f : {0.13, 0.5, 0.87}) point(c.evaluate(within(c.range(), f)));
        return *this;
    }

private:
    /// A parameter @p f of the way along @p range, or about @p f where it is unbounded.
    static double within(const geo::Interval& range, double f) {
        if (!std::isfinite(range.min) || !std::isfinite(range.max)) return f;
        return range.min + f * (range.max - range.min);
    }

    std::uint64_t m_hash = 14695981039346656037ULL;
};

/// A body's fingerprint: its counts, and each face in order (its names follow that order) by its
/// sense, its holes and its exact surface's definition, with every edge and vertex of its loops:
/// each edge's exact curve's definition, its range and its tolerance, and each vertex's point and
/// tolerance, bit for bit (0 and -0 alike). Two bodies that differ in any of these differ in it,
/// as near as 64 bits can tell, and their meshes are never taken one for the other.
///
/// A body read from the STEP text a part keeps of it (a worker's copy of the document) is read
/// the same every time, and gives the same: its faces in the same order, each definition written
/// to 17 digits and read back. The read stores a face's edges and vertices in another order and
/// walks its loops from other half-edges, so they count as a set, each edge's range whichever way
/// it runs. The first such read may define a body a little otherwise than the import it was
/// written from (a frame renormalised in its last bit, a surface's scale folded into its
/// parameters, a range moved with it): a worker's first build after an import meshes it
/// again, and each later one reuses that.
std::uint64_t fingerprint(const topo::Solid& body) {
    Hash hash;
    hash.word(body.vertices().size()).word(body.edges().size());
    hash.word(body.faces().size()).word(body.shells().size());
    const std::size_t limit = 2 * body.edges().size() + 1;
    for (const auto& f : body.faces()) {
        hash.word(f.alive ? 1U : 0U).word(f.reversed ? 1U : 0U).word(f.innerLoops.size());
        if (f.exactSurface) {
            hash.surface(*f.exactSurface);
        } else {
            hash.word(0U);
        }
        // Its loops' edges and vertices, in whichever order they are walked: a sum of their own.
        std::uint64_t around = 0;
        std::vector<const topo::Wire*> loops{f.outerLoop};
        loops.insert(loops.end(), f.innerLoops.begin(), f.innerLoops.end());
        for (const topo::Wire* loop : loops) {
            if (loop == nullptr || loop->halfEdge == nullptr) continue;
            const topo::HalfEdge* he = loop->halfEdge;
            std::size_t guard = 0;
            do {
                Hash piece;
                if (he->origin != nullptr) {
                    piece.point(he->origin->point).real(he->origin->tolerance);
                }
                if (const topo::Edge* e = he->edge; e != nullptr) {
                    if (e->exactCurve) piece.curve(*e->exactCurve);
                    piece.real(std::min(e->curveStart, e->curveEnd))
                        .real(std::max(e->curveStart, e->curveEnd))
                        .real(e->tolerance);
                }
                around += piece.value();
                he = he->next;
            } while (he != nullptr && he != loop->halfEdge && ++guard <= limit);
        }
        hash.word(around);
    }
    return hash.value();
}

/// What a body is made from: its fingerprint, and its names: each face's in
/// order (fingerprint's order), and its edges' as a set (a read stores them in another order). Two
/// features alike but for their names (their IDs, or how they name edges) differ in it.
std::uint64_t definitionOf(const topo::Solid& body) {
    Hash hash;
    hash.word(fingerprint(body));
    for (const auto& f : body.faces()) hash.text(f.topoId.tag());
    std::uint64_t edges = 0;
    for (const auto& e : body.edges()) edges += Hash().text(e.topoId.tag()).value();
    return hash.word(edges).value();
}

/// What the shape of a part whose bodies are defined by @p definitions (definitionOf, in order) is
/// made from (PartShape::madeFrom).
std::string madeFrom(const std::vector<std::uint64_t>& definitions) {
    std::ostringstream out;
    out << std::hex;
    for (std::size_t k = 0; k < definitions.size(); ++k) {
        if (k > 0) out << ' ';
        out << definitions[k];
    }
    return out.str();
}

/// How finely each of a part's features is drawn, for a body of the part.
class Fineness {
public:
    /// @p asked as makeShape() is given it, for a body of the size @p extent whose other faces are
    /// drawn at @p tolerance.
    Fineness(const std::map<std::string, DrawnFineness>& asked, double tolerance, double extent)
        : m_asked(asked),
          m_usual{tolerance, model::SolidTessellator::kDisplayMaxAngle},
          // As fine as the most chords a turn that may be asked for, about the widest circle.
          m_finest(0.5 * extent * (1.0 - std::cos(math::kPi / kMaxFacetSegments))) {}

    /// What @p face is asked to be meshed at, by the feature it is named for; nothing where that is
    /// as every other. A hollow's wall ("shell/inner:rod/side") is drawn as the face it stands
    /// inside.
    const DrawnFineness* askedOf(const topo::Face& face) const {
        constexpr std::string_view kInside = "inner:";
        std::string_view tag = face.topoId.tag();
        std::size_t end = tag.find_first_of("/~");
        while (end != std::string_view::npos && tag.substr(end + 1).starts_with(kInside)) {
            tag.remove_prefix(end + 1 + kInside.size());
            end = tag.find_first_of("/~");
        }
        const auto found = m_asked.find(std::string(tag.substr(0, end)));
        return found == m_asked.end() ? nullptr : &found->second;
    }

    /// The same as the mesher takes it, after so many tries (@p times) at which a face could not be
    /// meshed so: twice as far each time from a finer one than the usual, and the usual at once in
    /// place of a coarser.
    model::MeshFineness of(const topo::Face& face, int times) const {
        const DrawnFineness* asked = askedOf(face);
        if (asked == nullptr) return m_usual;
        model::MeshFineness own = m_usual;
        const double coarser = std::exp2(times);
        if (asked->chordTolerance > 0.0) {
            own.chordTolerance = std::max(asked->chordTolerance, m_finest);
            if (own.chordTolerance > m_usual.chordTolerance) return times > 0 ? m_usual : own;
            own.chordTolerance =
                std::min(own.chordTolerance * coarser * coarser, m_usual.chordTolerance);
            return own;
        }
        // The mesher's chords turn by half the angle between two of its triangles.
        own.maxAngle = std::min(4.0 * math::kPi / asked->segmentsPerTurn, math::kPi);
        if (own.maxAngle < m_usual.maxAngle) {
            own.maxAngle = std::min(own.maxAngle * coarser, m_usual.maxAngle);
            return own;
        }
        if (times > 0) return m_usual;
        // So few of them stand farther off a round face than the tolerance lets them, of which the
        // mesher gives each direction half.
        const double off =
            widestRadius(face) * (1.0 - std::cos(math::kPi / asked->segmentsPerTurn));
        own.chordTolerance = std::max(own.chordTolerance, 2.01 * off);
        return own;
    }

    /// Whether every face of @p body is meshed as every other, after so many tries.
    bool isUsual(const topo::Solid& body, int times) const {
        return m_asked.empty() ||
               std::all_of(body.faces().begin(), body.faces().end(), [&](const topo::Face& face) {
                   if (!face.alive) return true;
                   const model::MeshFineness own = of(face, times);
                   return own.chordTolerance == m_usual.chordTolerance &&
                          own.maxAngle == m_usual.maxAngle;
               });
    }

private:
    /// The radius of the widest circle on @p face's surface; 0 for one that has none, or whose are
    /// not known.
    static double widestRadius(const topo::Face& face) {
        const geo::Surface* surface = face.exactSurface.get();
        if (const auto* cylinder = dynamic_cast<const geo::Cylinder*>(surface)) {
            return cylinder->radius();
        }
        if (const auto* sphere = dynamic_cast<const geo::Sphere*>(surface)) return sphere->radius();
        if (const auto* torus = dynamic_cast<const geo::Torus*>(surface)) {
            return torus->majorRadius() + torus->minorRadius();
        }
        const auto* cone = dynamic_cast<const geo::Cone*>(surface);
        if (cone == nullptr || face.outerLoop == nullptr) return 0.0;
        // At its corners: it has one on each of its rims.
        double widest = 0.0;
        const geo::Frame& frame = cone->frame();
        std::vector<const topo::Wire*> loops{face.outerLoop};
        loops.insert(loops.end(), face.innerLoops.begin(), face.innerLoops.end());
        for (const topo::Wire* loop : loops) {
            const topo::HalfEdge* he = loop != nullptr ? loop->halfEdge : nullptr;
            const topo::HalfEdge* const start = he;
            while (he != nullptr && he->origin != nullptr) {
                const math::Vec3 from = he->origin->point - frame.origin;
                widest = std::max(widest, (from - frame.z * from.dot(frame.z)).length());
                he = he->next;
                if (he == start) break;
            }
        }
        return widest;
    }

    const std::map<std::string, DrawnFineness>& m_asked;
    model::MeshFineness m_usual;
    double m_finest;
};

/// A body defined by @p definition (definitionOf) meshed at @p tolerance, but for the features that
/// @p fineness says otherwise of: its BodyMesh::fingerprint.
std::uint64_t meshedFrom(std::uint64_t definition, double tolerance,
                         const std::map<std::string, DrawnFineness>& fineness) {
    Hash hash;
    hash.word(definition).real(tolerance);
    for (const auto& [feature, drawn] : fineness) {
        hash.text(feature);
        hash.word(static_cast<std::uint64_t>(drawn.segmentsPerTurn)).real(drawn.chordTolerance);
    }
    return hash.value();
}

/// A body meshed (meshBody).
struct Meshed {
    std::shared_ptr<const geo::MeshData> mesh;  ///< null where it was cancelled
    std::string notDrawn;
};

/// @p body, one of a part's, meshed on its own at @p tolerance, the part's, but for the features
/// that
/// @p asked says otherwise of: as near to that as each of its faces can be. Stops between faces
/// once
/// @p control is cancelled.
Meshed meshBody(const topo::Solid& body, double tolerance,
                const std::map<std::string, DrawnFineness>& asked, const BuildControl* control) {
    const std::atomic<bool>* cancel = control != nullptr ? &control->cancel : nullptr;
    const Fineness fineness(asked, tolerance, topo::exactExtent(body));
    for (int times = 0;; ++times) {
        const bool isLast = fineness.isUsual(body, times);
        std::function<model::MeshFineness(const topo::Face&)> own;
        if (!isLast) own = [&](const topo::Face& face) { return fineness.of(face, times); };
        Meshed meshed;
        auto mesh =
            model::SolidTessellator::tessellate(body, tolerance, &meshed.notDrawn, cancel, own);
        if (cancel != nullptr && *cancel) return {};
        if (!isLast && !meshed.notDrawn.empty()) continue;
        meshed.mesh = std::make_shared<const geo::MeshData>(std::move(mesh));
        return meshed;
    }
}

/// The meshes of @p bodies as one: each one's vertices, triangles (their corners
/// and faces counted on from those of the meshes before it), faces' names and edges after the
/// last's. The names are as they are: no two bodies have a face or an edge of one name. Where each
/// is in it goes to @p stretches.
geo::MeshData joined(const std::vector<BodyMesh>& bodies,
                     std::vector<BodyMesh::Stretch>& stretches) {
    geo::MeshData out;
    std::size_t positions = 0;
    std::size_t indices = 0;
    std::size_t faces = 0;
    std::size_t edges = 0;
    for (const BodyMesh& body : bodies) {
        positions += body.mesh->positions.size();
        indices += body.mesh->indices.size();
        faces += body.mesh->faceTags.size();
        edges += body.mesh->edges.size();
    }
    out.positions.reserve(positions);
    out.normals.reserve(positions);
    out.indices.reserve(indices);
    out.triangleFaces.reserve(indices / 3);
    out.faceTags.reserve(faces);
    out.edges.reserve(edges);
    for (const BodyMesh& body : bodies) {
        const geo::MeshData& mesh = *body.mesh;
        const auto vertexBase = static_cast<std::uint32_t>(out.positions.size() / 3);
        const auto faceBase = static_cast<std::uint32_t>(out.faceTags.size());
        stretches.push_back({out.positions.size() / 3, mesh.positions.size() / 3,
                             out.indices.size(), mesh.indices.size(), out.faceTags.size(),
                             mesh.faceTags.size(), out.edges.size(), mesh.edges.size()});
        out.positions.insert(out.positions.end(), mesh.positions.begin(), mesh.positions.end());
        out.normals.insert(out.normals.end(), mesh.normals.begin(), mesh.normals.end());
        for (const std::uint32_t i : mesh.indices) out.indices.push_back(vertexBase + i);
        for (const std::uint32_t f : mesh.triangleFaces) out.triangleFaces.push_back(faceBase + f);
        out.faceTags.insert(out.faceTags.end(), mesh.faceTags.begin(), mesh.faceTags.end());
        out.edges.insert(out.edges.end(), mesh.edges.begin(), mesh.edges.end());
    }
    return out;
}

/// Says what @p shape, whose bodies are meshed, has to say.
void takeNotes(PartShape& shape, const std::string& flatImports) {
    for (const BodyMesh& body : shape.bodies) {
        if (body.notDrawn.empty()) continue;
        shape.noteKind = PartNoteKind::NotDrawn;
        if (!shape.note.empty()) shape.note += "; ";
        shape.note += body.notDrawn;
    }
    if (shape.noteKind == PartNoteKind::None && !flatImports.empty()) {
        shape.noteKind = PartNoteKind::ImportedInFlatFaces;
        shape.note = flatImports;
    }
}

}  // namespace

std::shared_ptr<const geo::MeshData> PartShape::meshOf(std::size_t k) const {
    const BodyMesh& body = bodies.at(k);
    if (!body.within || mesh == nullptr) return body.mesh;
    const BodyMesh::Stretch& at = *body.within;
    const auto cut = [](const auto& all, std::size_t first, std::size_t count) {
        const auto from = all.begin() + static_cast<std::ptrdiff_t>(first);
        return std::decay_t<decltype(all)>(from, from + static_cast<std::ptrdiff_t>(count));
    };
    auto out = std::make_shared<geo::MeshData>();
    out->positions = cut(mesh->positions, 3 * at.vertex, 3 * at.vertices);
    out->normals = cut(mesh->normals, 3 * at.vertex, 3 * at.vertices);
    out->indices = cut(mesh->indices, at.index, at.indices);
    for (std::uint32_t& i : out->indices) i -= static_cast<std::uint32_t>(at.vertex);
    out->triangleFaces = cut(mesh->triangleFaces, at.index / 3, at.indices / 3);
    for (std::uint32_t& f : out->triangleFaces) f -= static_cast<std::uint32_t>(at.face);
    out->faceTags = cut(mesh->faceTags, at.face, at.faces);
    out->edges = cut(mesh->edges, at.edge, at.edges);
    return out;
}

std::shared_ptr<const PartShape> makeShape(BuiltPart& part,
                                           const std::map<std::string, DrawnFineness>& fineness,
                                           const std::shared_ptr<const PartShape>& previous,
                                           BuildControl* control) noexcept {
    std::shared_ptr<PartShape> made;
    std::vector<std::unique_ptr<topo::Solid>> bodies;
    const auto unmeshed = [&](const char* why) noexcept -> std::shared_ptr<const PartShape> {
        try {
            if (made == nullptr) made = std::make_shared<PartShape>();
            if (bodies.empty()) bodies = part.takeBodies();
            if (made->solid == nullptr) made->solid = gather(std::move(bodies));
            made->mesh = std::make_shared<const geo::MeshData>();
            made->bodies.clear();
            made->madeFrom.clear();
            made->noteKind = PartNoteKind::NotDrawn;
            made->note = why;
            return made;
        } catch (...) {
            return nullptr;
        }
    };
    try {
        made = std::make_shared<PartShape>();
        std::vector<std::uint64_t> definitions;  // each body's, in order
        for (const topo::Solid* body : part.bodies()) definitions.push_back(definitionOf(*body));
        made->madeFrom = madeFrom(definitions);
        if (!fineness.empty()) {
            made->madeFrom += " drawn: " + std::to_string(meshedFrom(0, 0.0, fineness));
        }
        if (!part.flatImports().empty()) made->madeFrom += " flat: " + part.flatImports();
        if (previous && !previous->madeFrom.empty() && previous->madeFrom == made->madeFrom) {
            // Reused whole; none meshed now.
            if (previous->bodiesMeshed == 0) return previous;
            auto reused = std::make_shared<PartShape>(*previous);
            reused->bodiesMeshed = 0;
            return reused;
        }

        // A step of its own, done however it ends.
        struct Step {
            BuildControl* control;
            explicit Step(BuildControl* counted) : control(counted) {}
            Step(const Step&) = delete;
            Step& operator=(const Step&) = delete;
            ~Step() {
                if (control != nullptr) control->done = control->total.load();
            }
        };
        if (control != nullptr) control->total.fetch_add(1);
        const Step step(control);

        // Each body at the part's display tolerance, of all its bodies; a previous body meshed as
        // finely, alike and named alike, is taken as it was.
        bodies = part.takeBodies();
        std::vector<const topo::Solid*> parts;
        parts.reserve(bodies.size());
        for (const auto& body : bodies) parts.push_back(body.get());
        const double tolerance = model::SolidTessellator::displayTolerance(parts);
        std::unordered_map<std::uint64_t, std::size_t> before;
        for (std::size_t k = 0; previous && k < previous->bodies.size(); ++k) {
            before.emplace(previous->bodies[k].fingerprint, k);
        }
        made->bodies.resize(bodies.size());
        const Fineness all(fineness, tolerance, 0.0);
        for (std::size_t k = 0; k < bodies.size(); ++k) {
            // Those of the features the body has a face of: another's change leaves it be.
            std::map<std::string, DrawnFineness> its;
            for (const topo::Face& face : bodies[k]->faces()) {
                if (fineness.empty() || !face.alive) continue;
                if (const DrawnFineness* asked = all.askedOf(face)) {
                    const std::string& tag = face.topoId.tag();
                    its.emplace(tag.substr(0, tag.find_first_of("/~")), *asked);
                }
            }
            made->isDrawnAlike = made->isDrawnAlike && its.empty();
            BodyMesh& body = made->bodies[k];
            body.fingerprint = meshedFrom(definitions[k], tolerance, its);
            if (const auto found = before.find(body.fingerprint); found != before.end()) {
                body.mesh = previous->meshOf(found->second);
                body.notDrawn = previous->bodies[found->second].notDrawn;
                continue;
            }
            Meshed meshed = meshBody(*bodies[k], tolerance, its, control);
            if (meshed.mesh == nullptr) return nullptr;
            ++made->bodiesMeshed;
            body.mesh = std::move(meshed.mesh);
            body.notDrawn = std::move(meshed.notDrawn);
        }
        takeNotes(*made, part.flatImports());

        // The bodies' meshes one after the other, which holds them from then on.
        made->mesh = made->bodies.front().mesh;
        if (made->bodies.size() > 1) {
            std::vector<BodyMesh::Stretch> stretches;
            made->mesh = std::make_shared<const geo::MeshData>(joined(made->bodies, stretches));
            for (std::size_t k = 0; k < stretches.size(); ++k) {
                made->bodies[k].within = stretches[k];
                made->bodies[k].mesh.reset();
            }
        }
        made->solid = gather(std::move(bodies));
        return made;
    } catch (const std::exception& e) {
        return unmeshed(e.what());
    } catch (...) {
        return unmeshed("it could not be meshed");
    }
}

}  // namespace hz::doc
