#include "horizon/modeling/MassProperties.h"

#include <array>
#include <atomic>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "ExactMass.h"
#include "MassIntegrals.h"

namespace hz::model {

using hz::math::Mat3;
using hz::math::Vec3;

namespace {

// Eberly, "Polyhedral Mass Properties (Revisited)": the 10 volume integrals
// {1, x, y, z, x², y², z², xy, yz, zx} over a boundary of triangles.
void subexpressions(double w0, double w1, double w2, double& f1, double& f2, double& f3, double& g0,
                    double& g1, double& g2) {
    const double t0 = w0 + w1;
    f1 = t0 + w2;
    const double t1 = w0 * w0;
    const double t2 = t1 + w1 * t0;
    f2 = t2 + w2 * f1;
    f3 = w0 * t1 + w1 * t2 + w2 * f2;
    g0 = f2 + w0 * (f1 + w0);
    g1 = f2 + w1 * (f1 + w1);
    g2 = f2 + w2 * (f1 + w2);
}

}  // namespace

namespace detail {

void Measures::addVolume(const Vec3& p0, const Vec3& p1, const Vec3& p2) {
    const double a1 = p1.x - p0.x, b1 = p1.y - p0.y, c1 = p1.z - p0.z;
    const double a2 = p2.x - p0.x, b2 = p2.y - p0.y, c2 = p2.z - p0.z;
    const double d0 = b1 * c2 - b2 * c1;
    const double d1 = a2 * c1 - a1 * c2;
    const double d2 = a1 * b2 - a2 * b1;

    double f1x, f2x, f3x, g0x, g1x, g2x;
    double f1y, f2y, f3y, g0y, g1y, g2y;
    double f1z, f2z, f3z, g0z, g1z, g2z;
    subexpressions(p0.x, p1.x, p2.x, f1x, f2x, f3x, g0x, g1x, g2x);
    subexpressions(p0.y, p1.y, p2.y, f1y, f2y, f3y, g0y, g1y, g2y);
    subexpressions(p0.z, p1.z, p2.z, f1z, f2z, f3z, g0z, g1z, g2z);

    sums[0] += d0 * f1x;
    sums[1] += d0 * f2x;
    sums[2] += d1 * f2y;
    sums[3] += d2 * f2z;
    sums[4] += d0 * f3x;
    sums[5] += d1 * f3y;
    sums[6] += d2 * f3z;
    sums[7] += d0 * (p0.y * g0x + p1.y * g1x + p2.y * g2x);
    sums[8] += d1 * (p0.z * g0y + p1.z * g1y + p2.z * g2y);
    sums[9] += d2 * (p0.x * g0z + p1.x * g1z + p2.x * g2z);
}

MassProperties finish(const Measures& measures, double density) {
    MassProperties props;
    props.density = density;

    constexpr double kOneDiv6 = 1.0 / 6.0;
    constexpr double kOneDiv24 = 1.0 / 24.0;
    constexpr double kOneDiv60 = 1.0 / 60.0;
    constexpr double kOneDiv120 = 1.0 / 120.0;
    const std::array<double, 10> mult = {kOneDiv6,  kOneDiv24, kOneDiv24,  kOneDiv24,  kOneDiv60,
                                         kOneDiv60, kOneDiv60, kOneDiv120, kOneDiv120, kOneDiv120};
    std::array<double, 10> intg = measures.sums;
    if (intg[0] < 0.0) {  // normalize inward/outward sign to positive volume
        for (double& v : intg) v = -v;
    }
    for (size_t k = 0; k < 10; ++k) intg[k] *= mult[k];

    props.surfaceArea = measures.area;
    props.volume = intg[0];
    if (props.volume <= 0.0) return props;  // degenerate

    const Vec3 cm(intg[1] / props.volume, intg[2] / props.volume, intg[3] / props.volume);
    props.centerOfMass = measures.origin + cm;

    const double rho = props.density;
    const double ixx = rho * (intg[5] + intg[6] - props.volume * (cm.y * cm.y + cm.z * cm.z));
    const double iyy = rho * (intg[4] + intg[6] - props.volume * (cm.z * cm.z + cm.x * cm.x));
    const double izz = rho * (intg[4] + intg[5] - props.volume * (cm.x * cm.x + cm.y * cm.y));
    const double ixy = -rho * (intg[7] - props.volume * cm.x * cm.y);
    const double iyz = -rho * (intg[8] - props.volume * cm.y * cm.z);
    const double izx = -rho * (intg[9] - props.volume * cm.z * cm.x);

    props.inertia.at(0, 0) = ixx;
    props.inertia.at(1, 1) = iyy;
    props.inertia.at(2, 2) = izz;
    props.inertia.at(0, 1) = props.inertia.at(1, 0) = ixy;
    props.inertia.at(1, 2) = props.inertia.at(2, 1) = iyz;
    props.inertia.at(0, 2) = props.inertia.at(2, 0) = izx;

    props.mass = rho * props.volume;
    // A part so large that its moments pass the largest double has no finite inertia to give.
    bool finite = std::isfinite(props.volume) && std::isfinite(props.surfaceArea) &&
                  std::isfinite(props.mass) && std::isfinite(cm.x) && std::isfinite(cm.y) &&
                  std::isfinite(cm.z);
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) finite = finite && std::isfinite(props.inertia.at(i, j));
    }
    if (!finite) {
        props.problem = "its mass properties are not finite";
        return props;
    }
    props.valid = true;
    return props;
}

}  // namespace detail

MassProperties MassPropertiesCalculator::compute(const topo::Solid& solid, const Material* material,
                                                 double tolerance,
                                                 const std::atomic<bool>* cancelled) {
    return detail::measureExact(solid, material, cancelled, tolerance).properties;
}

std::vector<ShellVolume> MassPropertiesCalculator::shellVolumes(const topo::Solid& solid,
                                                                bool coarse, std::string* problem,
                                                                const std::atomic<bool>* cancelled,
                                                                const std::vector<bool>& which) {
    detail::ShellVolumes measured = detail::measureShellVolumes(solid, coarse, cancelled, which);
    if (problem != nullptr) *problem = std::move(measured.problem);
    std::vector<ShellVolume> out;
    out.reserve(measured.volumes.size());
    for (std::size_t i = 0; i < measured.volumes.size() && i < measured.errors.size(); ++i) {
        out.push_back({measured.volumes[i], measured.errors[i]});
    }
    return out;
}

}  // namespace hz::model
