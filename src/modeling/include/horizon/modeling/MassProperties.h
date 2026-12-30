#pragma once

#include <atomic>
#include <string>
#include <vector>

#include "horizon/math/Mat3.h"
#include "horizon/math/Vec3.h"
#include "horizon/topology/Solid.h"

namespace hz::model {

/// A material with a mass density (kg/m³). Presets cover common engineering
/// materials; callers may also supply a custom one.
struct Material {
    std::string name;
    double density = 1000.0;  ///< kg/m³

    static Material steel() { return {"Steel", 7850.0}; }
    static Material aluminum() { return {"Aluminum", 2700.0}; }
    static Material titanium() { return {"Titanium", 4500.0}; }
    static Material absPlastic() { return {"ABS Plastic", 1050.0}; }
};

/// Volume, surface area, and inertial properties of a solid.
///
/// With no material the density is taken as 1, so @c mass equals @c volume and
/// @c inertia is the unit-density (geometric) tensor — scale by a density to get
/// physical values. Lengths are in model units; interpret the derived units
/// accordingly (e.g. mm → volume in mm³).
struct MassProperties {
    double volume = 0.0;       ///< enclosed volume (always reported positive)
    double surfaceArea = 0.0;  ///< boundary area
    math::Vec3 centerOfMass;   ///< volume-weighted centroid
    math::Mat3 inertia;        ///< tensor about the center of mass (× density)
    double mass = 0.0;         ///< density × volume
    double density = 1.0;      ///< density used (1 when no material)
    bool valid = false;        ///< false if the solid encloses nothing that could be measured
    /// Why the properties are not valid, where that is known: the face that could not be
    /// measured and why ("<face>: <why>"). Empty when they are valid.
    std::string problem;
    /// The error the integration estimates of the volume and the area, relative, the larger, with
    /// what edges standing off their surfaces (tolerances beyond the resolution) leave uncertain.
    double estimatedError = 0.0;
    /// Where that estimate is above the tolerance asked for and nothing finer can bring it nearer
    /// (a thin wall, or a tolerance finer than the integration can tell), what says so: "its error
    /// estimate stops at <e>", e the estimatedError. Empty otherwise: what edges off their surfaces
    /// leave uncertain is in the estimate, and is no reason for one.
    std::string note;
};

/// One shell's signed volume, and the estimate of its error (shellVolumes).
struct ShellVolume {
    double volume = 0.0;
    double error = 0.0;
};

class MassPropertiesCalculator {
public:
    /// The mass properties of @p solid, integrated on its exact faces, each over its own region of
    /// its own surface to 1e-11 of the face; a thin wall's faces are taken tighter until the
    /// estimated error of the volume and the area is within @p tolerance, relative, or nothing
    /// finer brings it nearer (MassProperties::note). When @p material is null a unit density is
    /// used. A face that has no exact surface, or cannot be integrated, leaves the result not
    /// valid, with its problem; it is never measured another way. Set @p cancelled to stop it, and
    /// its result is not valid. Nothing throws: a failure is a result that is not valid.
    static MassProperties compute(const topo::Solid& solid, const Material* material = nullptr,
                                  double tolerance = 1e-10,
                                  const std::atomic<bool>* cancelled = nullptr);

    /// The volume each of @p solid's shells encloses, in the solid's shell order, signed by which
    /// way its faces face: positive for a shell whose faces face out of what it encloses,
    /// negative for one whose faces face into it (a void's, or a shell written inside out),
    /// each with the estimate of its error. compute() normalises that sign away; a reader that
    /// must tell such a shell needs it. Each exact face is integrated on its surface as
    /// compute() integrates it; with @p coarse, to a ten-thousandth of each face's size by a
    /// lower-order rule, several times cheaper: its sign is beyond doubt where its volume is well
    /// beyond its estimate.
    /// (A flat face bounded by straight edges, coarse, by the polygon formulas, which are exact
    /// for it.) With @p which (by shell index), only the shells
    /// it marks are measured; each other is given volume 0 and an infinite error. Empty, with
    /// why in @p problem, where a face cannot be integrated, a volume is not finite, or
    /// @p cancelled is set. Nothing throws.
    static std::vector<ShellVolume> shellVolumes(const topo::Solid& solid, bool coarse = false,
                                                 std::string* problem = nullptr,
                                                 const std::atomic<bool>* cancelled = nullptr,
                                                 const std::vector<bool>& which = {});
};

}  // namespace hz::model
