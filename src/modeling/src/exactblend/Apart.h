#pragma once

// Whether there is a plane between two things, each told by points whose hull it lies in, as a
// B-spline does in that of its control points: then they do not cross, and nothing need be followed
// to say so.

#include <memory>
#include <vector>

#include "../exactboolean/Operand.h"
#include "Body.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/math/Vec3.h"

namespace hz::model::exact {

/// Points whose hull holds @p edge; none where it has no such form.
std::vector<math::Vec3> hullOf(const EdgeDomain& edge);

/// Points whose hull holds @p face: of a flat one, or one made of straight lines, those of its
/// edges, of another those of its surface over its box; none where it has no such form.
std::vector<math::Vec3> hullOf(const FaceDomain& face, const Operand& body);

/// Whether some way has every one of @p ways, unit vectors, going along it.
bool goTogether(const std::vector<math::Vec3>& ways);

/// Whether some plane has every point of @p a more than @p margin on one side of it and every point
/// of @p b on the other, but for what they share: up to two places, @p shared, which it goes
/// through, and what of either is between these. False may only mean that none was found.
bool isPlaneBetween(const std::vector<math::Vec3>& a, const std::vector<math::Vec3>& b,
                    const std::vector<math::Vec3>& shared, double margin);

/// An edge, or a face over its box, as a B-spline that is cut in halves as often as it is asked to
/// be, and each of them once.
class InParts {
public:
    explicit InParts(const EdgeDomain& edge);
    explicit InParts(const FaceDomain& face);
    explicit InParts(const Stretch& along);

    /// The points whose hull holds it; none where it has no such form.
    const std::vector<math::Vec3>& hull() const { return m_hull; }
    /// How long it is, the way that it is longer, at the most.
    double length() const { return m_length; }
    /// Its two halves that way.
    const std::vector<InParts>& halves() const;
    /// Whether @p place is one of its corners, which its control points there are.
    bool comesTo(const math::Vec3& place, double margin) const;

private:
    explicit InParts(std::shared_ptr<const geo::NurbsCurve> curve);
    explicit InParts(std::shared_ptr<const geo::NurbsSurface> surface);

    std::shared_ptr<const geo::NurbsCurve> m_curve;
    std::shared_ptr<const geo::NurbsSurface> m_surface;
    std::vector<math::Vec3> m_hull;
    double m_length = 0.0;
    bool m_isLongerInU = false;
    mutable std::vector<InParts> m_halves;
};

/// The same of two things that bend round one another so that no one plane is between them: cut in
/// halves, and those again, until there is one between every two parts. Not for a flat face, whose
/// hull is that of its edges.
bool areInPartsApart(const InParts& a, const InParts& b, const std::vector<math::Vec3>& shared,
                     double margin);

}  // namespace hz::model::exact
