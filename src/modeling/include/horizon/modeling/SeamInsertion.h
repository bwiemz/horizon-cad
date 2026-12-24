#pragma once

// Seams for periodic faces that have none. Solid Edge, Alibre, NX and Onshape write a cylinder's
// side between its two rims as a band: two loops, each once round the surface, and no seam. The
// exact kernel's loops close in (u, v), so such a face is given the seam its file left out.

#include <string>
#include <vector>

#include "horizon/math/ModelTolerance.h"
#include "horizon/topology/Solid.h"

namespace hz::model {

/// Gives every face of @p solid whose surface is periodic in u, and whose loops wind round it,
/// a seam: each winding loop's edges are split where they cross u0 (the outer loop's first
/// vertex's u), and a seam edge along the surface's u0 iso-curve joins the splits, used once
/// each way. Exact fields and carriers are both split. Empty on success; else why.
///
/// - **Or v.** A face whose loops wind round in v instead (round a torus's tube, a pipe's elbow;
///   a B-spline closed that way) gets its seam along v the same way.
/// - **Both ways.** A band whose two loops each wind once round both ways, opposite ways (a
///   helical band on a torus), gets both seams. Seamed along u alone, its region would span more
///   than a period in v, which no face's may; so once seamed along u it is cut in two across,
///   along the iso-curve of v that halves its span (topo::euler::makeEdgeFace), and each piece
///   spans less than a period each way. The pieces share the band's surfaces and sense and are
///   its pieces, `<face>/piece:0` and `/piece:1`, so a reference to the band takes both; the seam
///   along u and the cut, `<face>/seam:0` and `/seam:1`, each lie between them. Such a band
///   with a hole is refused, with why.
/// - **Past where it started.** A face whose loops wind neither way but run over more than a
///   period (a strip round a cylinder whose slanted ends pass one another) is cut across likewise,
///   along u or v, until each piece spans less than one: `<face>/piece:<k>` with `<face>/seam:<0
///   for u, 1 for v>` between them, the holes with the piece they are in. Where every line across
///   meets the loop more than twice, or a hole, the part of one that lies in the face cuts it.
/// - **To a point.** A face one of whose loops winds round it, and no other, where its surface
///   comes to a point beyond (a sphere's pole, a cone's apex, a B-spline closed to a point): the
///   seam runs from the loop to a new vertex there.
/// - **With nothing round it.** A face with no outer loop, the whole of a closed surface but for
///   its holes: a sphere (a B-spline between two such points) gets a seam from pole to pole, and a
///   torus (a B-spline closed both ways) one each way round.
/// - **A hole that touches the point.** Where a hole of a face comes to a pole or an apex that the
///   face's outer loop comes to as well (by its seam, whether laid here or there already), the two
///   are one loop: the hole becomes part of the outer loop, on its way round the point. A body
///   that then touches itself there, coming to the point in several parts, gets a vertex for each.
/// - **The seam's curve** is the surface's own iso-curve, parametrised by the other parameter:
///   a LineCurve on a cylinder or a cone, a CircleCurve meridian on a sphere or a torus (a
///   parallel for a torus's v seam), and on a B-spline the NurbsCurve it gives exactly. Where
///   none is exact, no seam is laid, and why says so.
/// - **Where it runs.** u0 is tried first. Where u0 runs through another loop of the face (a
///   hole), or a winding loop crosses it more than once, the seam takes the middle of one of the
///   widest gaps between the loops' vertices and holes instead, up to 16 lines in all. A line
///   where the two loops it joins touch, or that runs beside a curve of theirs within ten degrees
///   of it, is taken only where no other will do.
/// - **From hole to hole.** Where no line is clear (a tube pierced all round; a rim that every
///   line crosses more than once), the seam is in pieces along one, each across a part of it that
///   lies in the face, `<face>/seam:<0 or 1>/piece:<k>`: of each line the fewest pieces that lead
///   from one end to the other, and of the lines the one of fewest pieces that leaves the face
///   running over no more than a period and joins no two loops where they touch. A loop may cross
///   the line up to 64 times. Where none of the 16 leaves the face within a period, 16 more are
///   tried, spread round.
/// - **Which way round.** On a surface periodic in the seam's direction too (a torus), a seam
///   between two loops can run either way round; it runs the way that keeps the face on the side
///   its `reversed` says.
/// - **What it needs.** But for those two, exactly two loops that wind round, once each and
///   opposite ways. A face that already has a seam is given no other, and only a hole that
///   touches its pole is changed. A face without an exact surface, or with a loop that does not
///   close or a half-edge without a pcurve, is untouched: the exact validator says why of those.
/// - **Loops that wind the same way** are refused, with why: no seam closes them. Where one is a
///   rim read the wrong way round, turnBackwardRims, run first, turns it.
/// - **The splits.** Each new vertex lies on its edge's exact curve. Both of the edge's
///   half-edges keep their pcurves, split at the matching parameters, and the vertex's tolerance
///   covers how far those pcurves have it. Each new edge keeps its edge's tolerance, and the
///   seam's tolerance covers how far its curve passes from the vertices it joins. A caller with a
///   limit on tolerances holds these to it. The parts of a split edge are its pieces,
///   `<edge>/piece:<k>`, so a reference to the edge takes them all; the seam is
///   `<face>/seam:<0 for u, 1 for v>`.
/// - **Failure.** A face that cannot be given its seam may be left with edges split, or seamed
///   along u and not cut. The solid stays combinatorially valid.
std::string insertSeams(topo::Solid& solid, const math::ModelTolerance& tolerance);

/// insertSeams for the one face @p face of @p solid, so that a caller can say which face could
/// not have its seam. Splitting an edge also splits its twin's half-edge, on the face next to it;
/// a band cut in two adds its second piece at the end of the solid's faces.
std::string insertSeams(topo::Solid& solid, topo::Face& face,
                        const math::ModelTolerance& tolerance);

/// Turns each rim of @p solid that reads the wrong way round on both its faces, before any seam
/// is laid; returns the faces whose loops it turned, each once. A rim is a closed edge alone in
/// its loop on each of its two faces. A part file saved before the exact kernel holds rims the
/// wrong way round: its writer told which way an edge's curve runs by the vertex it starts at, and
/// a closed edge's two ends are one vertex, so a rim whose carrier ran against it reads back
/// against both its faces' other loops.
///
/// - **What says so.** A band's two loops (two loops each once round its surface the one way,
///   insertSeams's) must wind opposite ways; an inner loop of a face whose surface wraps neither
///   way must run against its outer loop. Turning a rim turns its loop on both faces. A loop that
///   is not a rim is taken as written, as is a hole nothing says the way of (a band's, a hole in
///   a face that wraps, one whose area says nothing).
/// - **Which rims.** The rims these tie together are turned as every tie says. Where a tie holds a
///   rim to a loop taken as written, that decides them; where none does, the fewer rims are turned
///   that satisfy them all, and none where as many could be turned either way. Rims whose ties
///   cannot all hold are left as written, and their bands are refused by insertSeams.
/// - **Senses.** A face's sense is not changed: a caller that took a face's sense from its loops
///   takes it again for each face returned.
std::vector<topo::Face*> turnBackwardRims(topo::Solid& solid,
                                          const math::ModelTolerance& tolerance);

}  // namespace hz::model
