#pragma once

// A blend whose size changes along its edge: given at places of it, by its length, and straight
// between them.

#include <array>
#include <memory>
#include <vector>

#include "horizon/geometry/curves/Curve3.h"
#include "horizon/math/Vec3.h"
#include "horizon/topology/HalfEdge.h"

namespace hz::model::exact {

/// A place along an edge, as the part of its length from where a half-edge of it starts, and what
/// part of the blend's size it has there.
struct Stop {
    double at = 0.0;
    double share = 1.0;

    bool operator==(const Stop& other) const { return at == other.at && share == other.share; }
};
/// From 0 to 1. None where the size is the same all along.
using Stops = std::vector<Stop>;

/// @p stops as the other half-edge runs.
Stops turned(const Stops& stops);

/// A piece of an edge between two stops.
struct Part {
    std::array<double, 2> at = {0.0, 1.0};
    std::array<double, 2> share = {1.0, 1.0};

    bool changes() const { return share[0] != share[1]; }
};

/// The pieces an edge falls into by @p stops, but none at one it goes straight on over.
std::vector<Part> partsOf(const Stops& stops);

/// An edge by its length, as one of its half-edges runs.
class Measured {
public:
    explicit Measured(const topo::HalfEdge& along);

    double length() const { return m_panels.back().until; }
    /// The parameter of the edge's curve where @p part of its length is done.
    double parameterAt(double part) const;
    /// How far along it a place is, and the way that grows, by as much as the place moves so.
    struct Reached {
        double far = 0.0;
        math::Vec3 grows;
    };
    /// Of the place of it nearest @p point, looked for from the parameter @p t, which becomes that
    /// place's. Past its ends it is measured straight on, even where the edge would bend.
    Reached reachedAt(const math::Vec3& point, double& t) const;

private:
    /// A piece of it short enough to be measured in one go.
    struct Panel {
        double from = 0.0, to = 0.0;
        double before = 0.0, until = 0.0;  ///< the length up to where it starts, and ends
    };
    void add(double from, double to, double length, double within, int halvings);
    double between(double from, double to) const;

    std::shared_ptr<const geo::Curve3> m_curve;
    double m_from = 0.0, m_to = 0.0;  // the curve's parameters, as the half-edge runs
    bool m_even = false;              // its length goes with those
    std::vector<Panel> m_panels;
};

}  // namespace hz::model::exact
