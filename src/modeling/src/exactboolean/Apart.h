#pragma once

// Whether there is a plane between two things, each told by points whose hull it lies in, as a
// B-spline does in that of its control points: then they do not cross, and nothing need be followed
// to say so.

#include <array>
#include <cstddef>
#include <memory>
#include <optional>
#include <vector>

#include "Operand.h"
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

/// The part of @p surface over @p box, which is wider than all round by no more than rounding makes
/// it; null where there is none.
std::shared_ptr<const geo::NurbsSurface> partOver(const geo::Surface& surface,
                                                  const geo::intersect::UvBox& box);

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
    /// The stretch of @p curve between two of its parameters, whichever is first.
    InParts(const geo::Curve3& curve, double from, double to);
    explicit InParts(std::shared_ptr<const geo::NurbsSurface> surface);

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

/// What of two solids' edges and faces plainly has nothing in common, told where there is no closed
/// form of how they meet: the search for that takes far longer.
class Gaps {
public:
    Gaps(const Operand& a, const Operand& b) : m_of{&a, &b} {
        for (std::size_t s = 0; s < 2; ++s) {
            m_edges[s].resize(m_of[s]->edges.size());
            m_faces[s].resize(m_of[s]->faces.size());
        }
    }

    /// Whether there are more than @p margin between the first solid's face @p f and the second's
    /// @p g. False may only mean that it was not found so.
    bool areFacesApart(std::size_t f, std::size_t g, double margin);
    /// The same of solid @p s's edge @p e and the other's face @p f.
    bool isEdgeApart(std::size_t s, std::size_t e, std::size_t f, double margin);

private:
    std::array<const Operand*, 2> m_of;
    std::array<std::vector<std::optional<InParts>>, 2> m_edges, m_faces;

    const InParts& partsOfFace(std::size_t s, std::size_t f);
};

}  // namespace hz::model::exact
