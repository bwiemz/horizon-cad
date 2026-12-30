#include "Body.h"

#include <algorithm>
#include <array>
#include <map>
#include <optional>
#include <utility>

#include "../exactboolean/Assemble.h"
#include "../exactboolean/Operand.h"
#include "horizon/geometry/Pcurve.h"
#include "horizon/modeling/ExactCheck.h"
#include "horizon/modeling/SeamInsertion.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/LoopUnwrap.h"
#include "horizon/topology/TopologyID.h"

namespace hz::model::exact {

namespace {

std::size_t at(int i) {
    return static_cast<std::size_t>(i);
}

/// Gives each set of faces of @p solid that is joined by edges a shell of its own: they are all in
/// @p first. In each they are in the order they were in, which pieces that a later cut makes of
/// them are numbered by.
void apart(topo::Solid& solid, topo::Shell* first) {
    const std::vector<topo::Face*> all = first->faces;
    std::map<const topo::Face*, topo::Shell*> shellOf;
    for (topo::Face* start : all) {
        if (shellOf.count(start) != 0) continue;
        topo::Shell* shell = shellOf.empty() ? first : solid.allocShell();
        shell->solid = &solid;
        shellOf.emplace(start, shell);
        std::vector<const topo::Face*> found{start};
        for (std::size_t i = 0; i < found.size(); ++i) {
            const auto walk = [&](const topo::Wire* wire) {
                const topo::HalfEdge* h = wire->halfEdge;
                do {
                    if (shellOf.emplace(h->twin->face, shell).second) {
                        found.push_back(h->twin->face);
                    }
                    h = h->next;
                } while (h != wire->halfEdge);
            };
            const topo::Face* face = found[i];
            if (face->outerLoop != nullptr) walk(face->outerLoop);
            for (const topo::Wire* wire : face->innerLoops) walk(wire);
        }
    }
    first->faces.clear();
    for (topo::Face* face : all) {
        face->shell = shellOf.at(face);
        face->shell->faces.push_back(face);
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

std::unique_ptr<topo::Solid> Body::made(const math::ModelTolerance& tolerance, std::string& problem,
                                        std::string* crossed) const {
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
                    problem = "an edge of face " + given.name + " is used twice one way";
                    return nullptr;
                }
                h->face = face;
                const Stretch& along = m_edges[at(way.edge)].along;
                const Stretch run = way.forward ? along : along.back();
                std::optional<geo::Pcurve> own;
                if (run.of != nullptr) own = ownCourse(*given.surface, *run.of, run.from, run.to);
                // One that is on the surface is laid out as it runs. Only where it is not does the
                // form nearest to it do, which may be off to the side.
                geo::Pcurve course;
                if (own) {
                    course = *std::move(own);
                } else {
                    for (const double most : {0.0, 2.0}) {
                        course = courseOn(*given.surface, *run.curve, run.from, run.to, tolerance,
                                          most * reachOf(tolerance, along.tolerance));
                        if (course.problem.empty()) break;
                    }
                }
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
        if (pair[0]->face != nullptr && pair[1]->face != nullptr) continue;
        const topo::Face* one = pair[0]->face != nullptr ? pair[0]->face : pair[1]->face;
        problem = one == nullptr ? "an edge of it has no face"
                                 : "an edge of face " + one->topoId.tag() + " has no other";
        return nullptr;
    }
    apart(*solid, shell);
    for (topo::Face& face : solid->faces()) orderLoops(face, tolerance);
    // By index: a band cut in two adds a face.
    for (std::size_t f = 0; f < solid->faces().size(); ++f) {
        const std::string why = insertSeams(*solid, solid->faces()[f], tolerance);
        if (why.empty()) continue;
        problem = "face " + solid->faces()[f].topoId.tag() + ": " + why;
        return nullptr;
    }
    // What stands off by no more than the solid's own resolution has no tolerance of its own, and
    // what stands off by more a little room for rounding.
    const topo::ToleranceGrowth growth(topo::exactExtent(*solid));
    const auto settle = [&growth](double& standsOff) {
        const double gap = std::exchange(standsOff, 0.0);
        if (!growth.grow(standsOff, gap)) standsOff = gap;
    };
    for (topo::Edge& edge : solid->edges()) settle(edge.tolerance);
    for (topo::Vertex& vertex : solid->vertices()) settle(vertex.tolerance);
    const auto issues = checkExact(*solid, tolerance);
    if (!issues.empty()) {
        const topo::ExactIssue& issue = issues.front();
        const topo::Face* face = issue.face;
        if (face == nullptr && issue.edge != nullptr) face = issue.edge->halfEdge->face;
        problem =
            face == nullptr ? issue.detail : "face " + face->topoId.tag() + ": " + issue.detail;
        if (crossed != nullptr && issue.face != nullptr &&
            (issue.kind == topo::ExactIssueKind::LoopSelfIntersects ||
             issue.kind == topo::ExactIssueKind::LoopsCross)) {
            *crossed = issue.face->topoId.tag();
        }
        return nullptr;
    }
    return solid;
}

}  // namespace hz::model::exact
