#include "horizon/topology/Solid.h"

#include <algorithm>
#include <sstream>
#include <unordered_set>

namespace hz::topo {

Solid::Solid() = default;

// -- Pool allocators ---------------------------------------------------------

Vertex* Solid::allocVertex() {
    auto& v = changed().m_vertices.emplace_back();
    v.id = m_nextId++;
    return &v;
}

HalfEdge* Solid::allocHalfEdge() {
    auto& he = changed().m_halfEdges.emplace_back();
    he.id = m_nextId++;
    return &he;
}

Edge* Solid::allocEdge() {
    auto& e = changed().m_edges.emplace_back();
    e.id = m_nextId++;
    return &e;
}

Wire* Solid::allocWire() {
    auto& w = changed().m_wires.emplace_back();
    w.id = m_nextId++;
    return &w;
}

Face* Solid::allocFace() {
    auto& f = changed().m_faces.emplace_back();
    f.id = m_nextId++;
    return &f;
}

Shell* Solid::allocShell() {
    auto& s = changed().m_shells.emplace_back();
    s.id = m_nextId++;
    return &s;
}

// -- Const views -------------------------------------------------------------

const std::deque<Vertex>& Solid::vertices() const {
    return m_vertices;
}

const std::deque<Edge>& Solid::edges() const {
    return m_edges;
}

const std::deque<Face>& Solid::faces() const {
    return m_faces;
}

const std::deque<Shell>& Solid::shells() const {
    return m_shells;
}

namespace {

/// The entities of @p pool an Euler kill has not taken.
template <typename T>
size_t liveIn(const std::deque<T>& pool) {
    return static_cast<size_t>(
        std::count_if(pool.begin(), pool.end(), [](const T& entity) { return entity.alive; }));
}

}  // namespace

size_t Solid::vertexCount() const {
    return liveIn(m_vertices);
}

size_t Solid::edgeCount() const {
    return liveIn(m_edges);
}

size_t Solid::faceCount() const {
    return liveIn(m_faces);
}

size_t Solid::shellCount() const {
    return m_shells.size();
}

// -- Validation --------------------------------------------------------------

bool Solid::isValid() const {
    return checkEulerFormula() && checkManifold();
}

int Solid::eulerCharacteristicLessRings() const {
    int rings = 0;
    for (const auto& face : m_faces) {
        if (face.alive) rings += static_cast<int>(face.innerLoops.size());
    }
    return static_cast<int>(vertexCount()) - static_cast<int>(edgeCount()) +
           static_cast<int>(faceCount()) - rings;
}

bool Solid::checkEulerFormula() const {
    // Euler–Poincaré for the boundary of a solid:
    //   V − E + F − R = 2(S − G)
    // with R the inner loops (rings) of faces and G the genus, the number of
    // handles (through-holes). The genus is not stored, but it is never
    // negative, so the left side must be even and at most 2S. (The check used
    // to read V − E + F = 2(S − R): it rejected every torus and every face with
    // a hole through the part — a plate with a hole among them.)
    const int x = eulerCharacteristicLessRings();
    return x % 2 == 0 && x <= 2 * static_cast<int>(m_shells.size());
}

int Solid::genus() const {
    return static_cast<int>(m_shells.size()) - eulerCharacteristicLessRings() / 2;
}

bool Solid::checkManifold() const {
    // 1) Every half-edge must have a twin, and twins must be reciprocal.
    for (const auto& he : m_halfEdges) {
        if (!he.alive) continue;
        if (he.twin == nullptr) {
            return false;
        }
        if (he.twin->twin != &he) {
            return false;
        }
    }

    // 2) Every half-edge loop (next chain) must be closed. Each loop is
    // walked once, not once from each of its half-edges: a face of 50,000
    // edges took that many walks round it, and the check most of a minute.
    // A walk that comes to a half-edge of a loop already walked round never
    // comes back to where it started.
    std::unordered_set<const HalfEdge*> walked;
    walked.reserve(m_halfEdges.size());
    for (const auto& he : m_halfEdges) {
        if (!he.alive || walked.count(&he) != 0) continue;
        const HalfEdge* cursor = &he;
        size_t limit = m_halfEdges.size();
        size_t count = 0;
        do {
            if (cursor->next == nullptr) {
                return false;
            }
            walked.insert(cursor);
            cursor = cursor->next;
            ++count;
            if (count > limit) {
                return false;  // Infinite loop.
            }
            if (cursor != &he && walked.count(cursor) != 0) return false;
        } while (cursor != &he);
    }

    // 3) Every half-edge's prev must be consistent with next.
    for (const auto& he : m_halfEdges) {
        if (!he.alive) continue;
        if (he.next == nullptr || he.next->prev != &he) {
            return false;
        }
    }

    // 4) Every edge must have exactly two half-edges.
    for (const auto& edge : m_edges) {
        if (!edge.alive) continue;
        if (edge.halfEdge == nullptr) {
            return false;
        }
        if (edge.halfEdge->twin == nullptr) {
            return false;
        }
        if (edge.halfEdge->edge != &edge || edge.halfEdge->twin->edge != &edge) {
            return false;
        }
    }

    return true;
}

std::string Solid::validationReport() const {
    std::ostringstream out;

    // Euler formula
    {
        const auto V = static_cast<int>(vertexCount());
        const auto E = static_cast<int>(edgeCount());
        const auto F = static_cast<int>(faceCount());
        const auto S = static_cast<int>(m_shells.size());
        const int x = eulerCharacteristicLessRings();
        const int R = V - E + F - x;
        if (!checkEulerFormula()) {
            out << "Euler formula FAIL: V(" << V << ") - E(" << E << ") + F(" << F << ") - R(" << R
                << ") = " << x << ", which must be even and at most 2*S(" << S << ") = " << 2 * S
                << "\n";
        } else {
            out << "Euler formula OK: V=" << V << " E=" << E << " F=" << F << " R=" << R
                << " S=" << S << " genus=" << genus() << "\n";
        }
    }

    // Manifold checks (detailed)
    int twinErrors = 0;
    int loopErrors = 0;
    int prevErrors = 0;

    for (const auto& he : m_halfEdges) {
        if (!he.alive) continue;
        if (he.twin == nullptr || he.twin->twin != &he) {
            ++twinErrors;
        }
    }

    for (const auto& he : m_halfEdges) {
        if (!he.alive) continue;
        const HalfEdge* cursor = &he;
        size_t limit = m_halfEdges.size();
        size_t count = 0;
        bool ok = true;
        do {
            if (cursor->next == nullptr) {
                ok = false;
                break;
            }
            cursor = cursor->next;
            ++count;
            if (count > limit) {
                ok = false;
                break;
            }
        } while (cursor != &he);
        if (!ok) {
            ++loopErrors;
        }
    }

    for (const auto& he : m_halfEdges) {
        if (!he.alive) continue;
        if (he.next == nullptr || he.next->prev != &he) {
            ++prevErrors;
        }
    }

    if (twinErrors > 0) {
        out << "Twin errors: " << twinErrors << " half-edges with bad twin linkage\n";
    }
    if (loopErrors > 0) {
        out << "Loop errors: " << loopErrors << " half-edges in non-closed loops\n";
    }
    if (prevErrors > 0) {
        out << "Prev errors: " << prevErrors << " half-edges with inconsistent prev/next\n";
    }
    if (twinErrors == 0 && loopErrors == 0 && prevErrors == 0) {
        out << "Manifold checks OK\n";
    }

    return out.str();
}

}  // namespace hz::topo
