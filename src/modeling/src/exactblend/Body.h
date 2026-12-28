#pragma once

// A closed body put together from its corners, edges and faces, each edge made once for the two
// faces it is between.

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec3.h"
#include "horizon/topology/Solid.h"

namespace hz::model::exact {

/// A curve from one of its parameters to another, either way.
struct Stretch {
    std::shared_ptr<const geo::Curve3> curve;
    double from = 0.0, to = 0.0;
    /// How far it may stand off what it is on, where that is more than none.
    double tolerance = 0.0;
    const topo::Edge* of = nullptr;  ///< the edge that it is of, where that lies on such faces

    math::Vec3 start() const { return curve->evaluate(from); }
    math::Vec3 end() const { return curve->evaluate(to); }
    Stretch back() const { return {curve, to, from, tolerance, of}; }
};

class Body {
public:
    /// An edge as a loop runs along it.
    struct Way {
        int edge = 0;
        bool forward = true;

        Way back() const { return {edge, !forward}; }
    };

    /// The loops given are to run round their faces counter-clockwise as seen from outside; the
    /// other way where the body is @p mirrored, as one is whose faces were worked out for its
    /// mirror image.
    explicit Body(bool mirrored) : m_mirrored(mirrored) {}

    int corner(const math::Vec3& at, double tolerance = 0.0);
    /// An edge from one corner to another, or round to the same one.
    int edge(const Stretch& along, int from, int to);
    /// Where @p edge runs.
    const Stretch& along(int edge) const { return m_edges[static_cast<std::size_t>(edge)].along; }
    /// A face on @p surface whose way out is its normal's, or the other way where @p reversed.
    int face(std::shared_ptr<const geo::Surface> surface, bool reversed, std::string name);
    void loop(int face, std::vector<Way> ways);

    /// The solid, with a shell for each set of faces that edges join; null, with why in @p problem,
    /// where an edge is not used once each way or cannot be laid on a face, or the solid is not
    /// sound (model::checkExact).
    /// Where the outlines of a face cross, as they do on a body that runs into itself, its name is
    /// in @p crossed.
    std::unique_ptr<topo::Solid> made(const math::ModelTolerance& tolerance, std::string& problem,
                                      std::string* crossed = nullptr) const;

private:
    struct Corner {
        math::Vec3 at;
        double tolerance;
    };
    struct Edge {
        Stretch along;
        int from, to;
    };
    struct Face {
        std::shared_ptr<const geo::Surface> surface;
        bool reversed;
        std::string name;
        std::vector<std::vector<Way>> loops;
    };

    bool m_mirrored;
    std::vector<Corner> m_corners;
    std::vector<Edge> m_edges;
    std::vector<Face> m_faces;
};

}  // namespace hz::model::exact
