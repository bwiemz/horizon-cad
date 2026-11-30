#pragma once

#include <string>

#include "horizon/geometry/MeshData.h"
#include "horizon/topology/Solid.h"

namespace hz::io {

/// 3MF (3D Manufacturing Format, core specification 1.3): the part's
/// tessellation as one mesh object in millimetres, in the ZIP package slicers
/// read. A mesh's corners are shared between the triangles that meet there,
/// as the format requires: corners at the same point are one vertex, and a
/// triangle left with two corners the same is dropped.
class ThreeMfExport {
public:
    /// The chord tolerance a solid is meshed at, as for STL.
    static constexpr double kTolerance = 0.1;

    /// The package's model part (3D/3dmodel.model) for @p mesh, titled
    /// @p title when one is given.
    static std::string modelXml(const geo::MeshData& mesh, const std::string& title = {});
    /// The package's bytes. Empty, with why in @p error, when the mesh has
    /// no triangle left or the package cannot be made.
    static std::string toBytes(const geo::MeshData& mesh, const std::string& title = {},
                               std::string* error = nullptr);
    /// Write the solid to @p path, atomically, meshed at kTolerance. False,
    /// with why in @p error, when a face of it cannot be meshed, it has no
    /// surface, or the file cannot be written.
    static bool save(const std::string& path, const topo::Solid& solid,
                     const std::string& title = {}, std::string* error = nullptr);
    /// Write @p mesh to @p path, atomically, its triangles as they are.
    static bool save(const std::string& path, const geo::MeshData& mesh,
                     const std::string& title = {}, std::string* error = nullptr);
};

}  // namespace hz::io
