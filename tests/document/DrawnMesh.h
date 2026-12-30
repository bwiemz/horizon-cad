#pragma once

// What a part's mesh, as it is drawn, is asked of in the tests.

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <utility>

#include "horizon/geometry/MeshData.h"
#include "horizon/math/Vec3.h"

namespace hz::drawn {

/// Where the corner @p k of @p mesh is.
inline math::Vec3 cornerAt(const geo::MeshData& mesh, std::uint32_t k) {
    return {mesh.positions[3 * k], mesh.positions[3 * k + 1], mesh.positions[3 * k + 2]};
}

/// How many triangles @p mesh has.
inline std::size_t triangles(const geo::MeshData& mesh) {
    return mesh.indices.size() / 3;
}

/// What its triangles enclose.
inline double volume(const geo::MeshData& mesh) {
    double sixfold = 0.0;
    for (std::size_t t = 0; t + 2 < mesh.indices.size(); t += 3) {
        sixfold +=
            cornerAt(mesh, mesh.indices[t])
                .dot(
                    cornerAt(mesh, mesh.indices[t + 1]).cross(cornerAt(mesh, mesh.indices[t + 2])));
    }
    return sixfold / 6.0;
}

/// Whether its triangles close: every side of one is run as often one way as the other, by where
/// its ends are.
inline bool isClosed(const geo::MeshData& mesh) {
    std::map<std::array<float, 3>, std::size_t> places;
    const auto at = [&](std::uint32_t k) {
        const std::array<float, 3> point{mesh.positions[3 * k], mesh.positions[3 * k + 1],
                                         mesh.positions[3 * k + 2]};
        return places.emplace(point, places.size()).first->second;
    };
    std::map<std::pair<std::size_t, std::size_t>, int> sides;
    for (std::size_t t = 0; t + 2 < mesh.indices.size(); t += 3) {
        const std::array<std::size_t, 3> c{at(mesh.indices[t]), at(mesh.indices[t + 1]),
                                           at(mesh.indices[t + 2])};
        for (std::size_t k = 0; k < 3; ++k) {
            const std::size_t from = c[k];
            const std::size_t to = c[(k + 1) % 3];
            if (from != to) sides[{std::min(from, to), std::max(from, to)}] += from < to ? 1 : -1;
        }
    }
    return !sides.empty() &&
           std::all_of(sides.begin(), sides.end(), [](const auto& s) { return s.second == 0; });
}

/// How many chords the edge named @p tag is drawn with; 0 where it is not there.
inline std::size_t chordsOf(const geo::MeshData& mesh, const std::string& tag) {
    std::size_t chords = 0;
    for (const auto& edge : mesh.edges) {
        if (edge.tag == tag && !edge.points.empty()) chords += edge.points.size() / 3 - 1;
    }
    return chords;
}

}  // namespace hz::drawn
