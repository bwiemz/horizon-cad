#pragma once

// A part's faces meshed, for tests that ask whether its exact faces can be, and what the triangles
// come to. (What is drawn of a part, at the display's fineness, is in DrawnMesh.h.)

#include <array>
#include <atomic>
#include <cstddef>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "horizon/math/Vec3.h"
#include "horizon/modeling/TrimmedFaceMesher.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/Solid.h"

namespace hz::test {

/// The faces of a part, meshed.
struct FaceMeshes {
    std::vector<model::FaceMesh> faces;
    std::string problem;  ///< the first face that could not be, and why: "<its name>: <why>"

    [[nodiscard]] std::size_t triangles() const {
        std::size_t count = 0;
        for (const model::FaceMesh& face : faces) count += face.triangles.size();
        return count;
    }
    /// The area of the triangles, of the faces whose names start with @p named.
    [[nodiscard]] double area(std::string_view named = {}) const {
        double twice = 0.0;
        for (const model::FaceMesh& face : faces) {
            if (face.face->topoId.tag().rfind(named, 0) != 0) continue;
            for (const std::array<std::uint32_t, 3>& t : face.triangles) {
                const math::Vec3& at = face.points[t[0]];
                twice += (face.points[t[1]] - at).cross(face.points[t[2]] - at).length();
            }
        }
        return twice / 2.0;
    }
    /// What the triangles enclose, negative where they face into it. About a point of their own:
    /// about the origin, what a part far from it encloses is lost in the rounding.
    [[nodiscard]] double volume() const {
        double sixfold = 0.0;
        const math::Vec3* from = nullptr;
        for (const model::FaceMesh& face : faces) {
            for (const std::array<std::uint32_t, 3>& t : face.triangles) {
                if (from == nullptr) from = &face.points[t[0]];
                sixfold += (face.points[t[0]] - *from)
                               .dot((face.points[t[1]] - *from).cross(face.points[t[2]] - *from));
            }
        }
        return sixfold / 6.0;
    }
};

/// How near a mesh of @p solid is held to it where a test names no tolerance: a ten-thousandth of
/// its size.
inline double chordToleranceOf(const topo::Solid& solid) {
    return 1e-4 * topo::exactExtent(solid);
}

/// The faces of @p solid meshed to within @p tolerance of them (chordToleranceOf it by itself).
inline FaceMeshes meshed(const topo::Solid& solid, std::optional<double> tolerance = std::nullopt,
                         const std::atomic<bool>* cancelled = nullptr) {
    model::MeshOptions options;
    options.chordTolerance = tolerance.value_or(chordToleranceOf(solid));
    options.cancelled = cancelled;
    FaceMeshes out;
    out.faces = model::TrimmedFaceMesher::meshSolid(solid, options);
    for (const model::FaceMesh& face : out.faces) {
        if (face.problem.empty()) continue;
        out.problem = face.face->topoId.tag() + ": " + face.problem;
        break;
    }
    return out;
}

}  // namespace hz::test
