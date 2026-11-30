#pragma once

#include <string>
#include <vector>

#include "horizon/geometry/MeshData.h"
#include "horizon/topology/Solid.h"

namespace hz::io {

/// 3MF (3D Manufacturing Format, core specification 1.3): the part's
/// tessellation as mesh objects in millimetres, in the ZIP package slicers
/// read. An object's corners are shared between the triangles that meet
/// there, as the format requires: corners at the same point are one vertex,
/// and a triangle left with two corners the same is dropped. Each object is
/// welded on its own, so two that touch (an assembly's components) keep
/// their own corners and each stays a closed surface.
class ThreeMfExport {
public:
    /// The chord tolerance a solid is meshed at, as for STL.
    static constexpr double kTolerance = 0.1;

    /// The package's model part (3D/3dmodel.model) for @p objects, one
    /// object and build item each, titled @p title when one is given. An
    /// object with no triangle left is left out.
    static std::string modelXml(const std::vector<geo::MeshData>& objects,
                                const std::string& title = {});
    /// The model part for one object.
    static std::string modelXml(const geo::MeshData& mesh, const std::string& title = {});
    /// The package's bytes for one object. Empty, with why in @p error, when
    /// it has no triangle left or the package cannot be made.
    static std::string toBytes(const geo::MeshData& mesh, const std::string& title = {},
                               std::string* error = nullptr);
    /// The package's bytes for @p objects; empty, with why, when none has a
    /// triangle left.
    static std::string toBytes(const std::vector<geo::MeshData>& objects,
                               const std::string& title = {}, std::string* error = nullptr);
    /// Write the solid to @p path, atomically, meshed at kTolerance. False,
    /// with why in @p error, when a face of it cannot be meshed, it has no
    /// surface, or the file cannot be written.
    static bool save(const std::string& path, const topo::Solid& solid,
                     const std::string& title = {}, std::string* error = nullptr);
    /// Write @p solids, each an object of its own (an assembly's components,
    /// placed), meshed at kTolerance.
    static bool save(const std::string& path, const std::vector<const topo::Solid*>& solids,
                     const std::string& title = {}, std::string* error = nullptr);
    /// Write @p mesh to @p path, atomically, its triangles as they are.
    static bool save(const std::string& path, const geo::MeshData& mesh,
                     const std::string& title = {}, std::string* error = nullptr);
};

}  // namespace hz::io
