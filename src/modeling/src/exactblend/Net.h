#pragma once

// The faces of a body, the edges between them and the corners those meet at, as something that a
// face can go from, its neighbours taking its place, or be put into.

#include <array>
#include <cstddef>
#include <map>
#include <string>
#include <vector>

#include "Body.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"

namespace hz::model::exact {

/// A body without its faces' seams, which are no edges of it: a rod's side has two loops here, and
/// a ball none. Its faces, edges and corners keep their numbers; those that have gone are not
/// alive.
struct Net {
    using Way = Body::Way;

    struct Corner {
        math::Vec3 was;
        std::map<int, math::Vec2> on;  ///< where it was on its faces, in any period
        bool alive = true;
        int instead = -1;  ///< the face that came to this point: one of its links is its edge
    };
    /// A place on what an edge was, and where that was on the faces it is between.
    struct Place {
        math::Vec3 at;
        std::array<math::Vec2, 2> on;
    };
    struct Edge {
        int from = 0, to = 0;           ///< one corner, where it comes back to that
        std::array<int, 2> faces = {};  ///< the one whose border runs along it, then the other
        /// What it was: the first face's own, one after another; none for one that was not there.
        std::vector<const topo::HalfEdge*> was;
        std::vector<Place> places;  ///< along that, or what it takes the place of
        bool smooth = false;        ///< its faces went over into one another there
        bool alive = true;
        bool isLink = false;  ///< it was a point: across a face that was put in, or in a corner
        int instead = -1;     ///< the face that it is in the place of

        bool closes() const { return from == to; }
    };
    struct Face {
        const topo::Face* was = nullptr;  ///< null for one that was not there
        std::vector<std::vector<Way>> loops;
        bool alive = true;
    };

    std::vector<Corner> corners;
    std::vector<Edge> edges;
    std::vector<Face> faces;

    /// The face whose border goes along @p way, and the one on the other side.
    int faceOf(const Way& way) const { return edge(way).faces[way.forward ? 0 : 1]; }
    int beyond(const Way& way) const { return edge(way).faces[way.forward ? 1 : 0]; }
    int start(const Way& way) const { return way.forward ? edge(way).from : edge(way).to; }
    int end(const Way& way) const { return way.forward ? edge(way).to : edge(way).from; }

    /// How many ends of edges there are at each corner.
    std::vector<int> ends() const;

    /// Makes one corner of the two ends of @p edge, which goes.
    void collapse(int edge);
    /// Takes @p face out, all of whose edges across have gone: what is on its two sides meets in
    /// one edge then, or in a corner where it has no side left. Why it cannot be, else empty.
    std::string close(int face);
    /// Takes @p face out where it lies along one face alone, and comes to a point on its other
    /// side: a ball in a corner. That one comes to the point too, and the corner may come apart
    /// there. False where it is no such face.
    bool closeToPoint(int face);
    /// Puts a face between those that @p edge is between, as wide as a wall is thick: @p edge stays
    /// that of its face @p side, and the other one gets an edge of its own. Where it does not
    /// close, two links go across the new one, from the one's corners to the other's. Its number.
    int open(int edge, int side);
    /// The ways out of @p corner, each on the border of the face before the next one's: the one
    /// that a way is beyond of has the next in its own. None where they are not all in one round.
    std::vector<Way> star(int corner) const;
    /// Makes several corners of @p corner, whose star() is @p ways, one for each of @p triangles:
    /// those are of the numbers of ways, whose faces are the corners of a polygon that they divide.
    /// Where two of them have a side in common that is none of the polygon's, a link is between
    /// those faces.
    void split(int corner, const std::vector<Way>& ways,
               const std::vector<std::array<int, 3>>& triangles);
    /// Makes one edge of any two between the same two faces with nothing else where they meet, and
    /// the one curve in both.
    void join();

private:
    const Edge& edge(const Way& way) const { return edges[static_cast<std::size_t>(way.edge)]; }
    Face& face(int number) { return faces[static_cast<std::size_t>(number)]; }
    const Face& face(int number) const { return faces[static_cast<std::size_t>(number)]; }
    /// Puts @p with in the place of the ways from @p first on, @p count of them round the loop.
    static void replace(std::vector<Way>& loop, std::size_t first, std::size_t count,
                        const std::vector<Way>& with);
    std::pair<const std::vector<Way>*, std::size_t> find(const Way& way) const;
    std::pair<std::vector<Way>*, std::size_t> find(const Way& way);
    void unite(int kept, int gone);
};

/// The net of @p faces, which close.
Net netOf(const std::vector<const topo::Face*>& faces);

}  // namespace hz::model::exact
