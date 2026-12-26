#include "Body.h"

#include <algorithm>
#include <array>
#include <optional>
#include <set>
#include <utility>

#include "../exactboolean/Assemble.h"
#include "../exactboolean/Operand.h"
#include "horizon/geometry/Pcurve.h"
#include "horizon/modeling/ExactCheck.h"
#include "horizon/modeling/SeamInsertion.h"
#include "horizon/topology/LoopUnwrap.h"
#include "horizon/topology/TopologyID.h"

namespace hz::model::exact {

namespace {

std::size_t at(int i) {
    return static_cast<std::size_t>(i);
}

/// Gives each set of faces of @p solid that is joined by edges a shell of its own: they are all in
/// @p first.
void apart(topo::Solid& solid, topo::Shell* first) {
    std::set<const topo::Face*> found;
    bool isFirst = true;
    const std::vector<topo::Face*> all = first->faces;
    for (topo::Face* start : all) {
        if (!found.insert(start).second) continue;
        topo::Shell* shell = isFirst ? first : solid.allocShell();
        shell->solid = &solid;
        shell->faces = {start};
        isFirst = false;
        for (std::size_t i = 0; i < shell->faces.size(); ++i) {
            topo::Face* face = shell->faces[i];
            face->shell = shell;
            const auto walk = [&](const topo::Wire* wire) {
                const topo::HalfEdge* h = wire->halfEdge;
                do {
                    topo::Face* beside = h->twin->face;
                    if (found.insert(beside).second) shell->faces.push_back(beside);
                    h = h->next;
                } while (h != wire->halfEdge);
            };
            if (face->outerLoop != nullptr) walk(face->outerLoop);
            for (const topo::Wire* wire : face->innerLoops) walk(wire);
        }
    }
}

}  // namespace

int Body::corner(const math::Vec3& at, double tolerance) {
    m_corners.push_back({at, tolerance});
    return static_cast<int>(m_corners.size()) - 1;
}

int Body::edge(const Stretch& along, int from, int to) {
    m_edges.push_back({along, from, to});
    return static_cast<int>(m_edges.size()) - 1;
}

int Body::face(std::shared_ptr<const geo::Surface> surface, bool reversed, std::string name) {
    m_faces.push_back({std::move(surface), reversed, std::move(name), {}});
    return static_cast<int>(m_faces.size()) - 1;
}

void Body::loop(int face, std::vector<Way> ways) {
    if (m_mirrored) {
        std::reverse(ways.begin(), ways.end());
        for (Way& way : ways) way = way.back();
    }
    m_faces[at(face)].loops.push_back(std::move(ways));
}

std::unique_ptr<topo::Solid> Body::made(const math::ModelTolerance& tolerance,
                                        std::string& problem) const {
    auto solid = std::make_unique<topo::Solid>();
    topo::Shell* shell = solid->allocShell();
    shell->solid = solid.get();

    std::vector<topo::Vertex*> corners;
    corners.reserve(m_corners.size());
    for (const Corner& corner : m_corners) {
        topo::Vertex* v = corners.emplace_back(solid->allocVertex());
        v->point = corner.at;
        v->tolerance = corner.tolerance;
    }
    std::vector<std::array<topo::HalfEdge*, 2>> halves;  // each edge's, forward and back
    halves.reserve(m_edges.size());
    for (const Edge& edge : m_edges) {
        topo::Edge* e = solid->allocEdge();
        topo::HalfEdge* on = solid->allocHalfEdge();
        topo::HalfEdge* back = solid->allocHalfEdge();
        on->origin = corners[at(edge.from)];
        back->origin = corners[at(edge.to)];
        on->twin = back;
        back->twin = on;
        on->edge = back->edge = e;
        for (topo::HalfEdge* h : {on, back}) {
            if (h->origin->halfEdge == nullptr) h->origin->halfEdge = h;
        }
        e->halfEdge = on;
        e->exactCurve = edge.along.curve;
        e->curveStart = edge.along.from;
        e->curveEnd = edge.along.to;
        e->tolerance = edge.along.tolerance;
        halves.push_back({on, back});
    }

    for (const Face& given : m_faces) {
        topo::Face* face = solid->allocFace();
        face->topoId = topo::TopologyID::fromTag(given.name);
        face->exactSurface = given.surface;
        face->reversed = given.reversed;
        face->shell = shell;
        shell->faces.push_back(face);
        for (const std::vector<Way>& ways : given.loops) {
            topo::Wire* wire = solid->allocWire();
            topo::HalfEdge* before = nullptr;
            for (const Way& way : ways) {
                topo::HalfEdge* h = halves[at(way.edge)][way.forward ? 0 : 1];
                if (h->face != nullptr) {
                    problem = "an edge of it is used twice one way";
                    return nullptr;
                }
                h->face = face;
                const Stretch& along = m_edges[at(way.edge)].along;
                const Stretch run = way.forward ? along : along.back();
                std::optional<geo::Pcurve> own;
                if (run.of != nullptr) own = ownCourse(*given.surface, *run.of, run.from, run.to);
                geo::Pcurve course =
                    own ? *std::move(own)
                        : courseOn(*given.surface, *run.curve, run.from, run.to, tolerance,
                                   2.0 * reachOf(tolerance, along.tolerance));
                if (!course.problem.empty()) {
                    problem =
                        "an edge of it could not be laid on " + given.name + ": " + course.problem;
                    return nullptr;
                }
                h->pcurve = std::move(course.curve);
                h->pcurveStart = course.start;
                h->pcurveEnd = course.end;
                h->edge->tolerance = std::max(h->edge->tolerance, course.deviation);
                if (before == nullptr) {
                    wire->halfEdge = h;
                } else {
                    before->next = h;
                    h->prev = before;
                }
                before = h;
            }
            before->next = wire->halfEdge;
            wire->halfEdge->prev = before;
            if (face->outerLoop == nullptr) {
                face->outerLoop = wire;
            } else {
                face->innerLoops.push_back(wire);
            }
        }
    }
    for (const auto& pair : halves) {
        if (pair[0]->face == nullptr || pair[1]->face == nullptr) {
            problem = "an edge of it has one face only";
            return nullptr;
        }
    }
    apart(*solid, shell);
    for (topo::Face& face : solid->faces()) orderLoops(face, tolerance);
    if (std::string why = insertSeams(*solid, tolerance); !why.empty()) {
        problem = std::move(why);
        return nullptr;
    }
    const auto issues = checkExact(*solid, tolerance);
    if (!issues.empty()) {
        problem = issues.front().detail;
        return nullptr;
    }
    return solid;
}

}  // namespace hz::model::exact
