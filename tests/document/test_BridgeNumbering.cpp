// Ruling 21: a bridge copy's facets, chords and seams are numbered as master's were. Master's
// Stable facets and edges were already `<face>/facet:<k>`, `<edge>/chord:<k>` and
// `<face>/seam:<k>`, and a saved reference binds by its whole name before its logical one
// (FilletOp's edges, MateGeometry's faces): a name that is still there but on another facet or
// chord would bind it silently. So each name master gave that the bridge still has names the same
// place, and each master gave that the bridge has not is accounted for.
//
// The tables are master's Stable output at 1709c556 (before the extrude was exact; its primitives'
// Stable path was PrimitiveFactory, scopeToFeature, nameFacetsLogically and nameEdgesLogically, and
// the extrude's its faceted prism, or its Booleans for a profile of several loops), and, for the
// revolves, at 9314271e (before the revolve was exact: its faceted rings sewn, or their Booleans
// for a profile of several loops), at 8 segments a turn: each face's name with the centroid of its
// outer loop, each edge's with its midpoint. "{k}" in a name is the k-th entity of the profile
// ("e<id>" in the tag). Every revolve turns its profile, drawn at x >= 0, about the sketch's y
// axis through its origin; a lemon, an apple and an ogive are recorded at 12 segments too
// (master's code path, re-enabled on this branch for the recording, reproduced its 8-segment
// lemon exactly). The
// hole tools are each type of hole 5 across and 6 deep into the top of a 20 x 20 x 10 box at its
// middle (a counterbore 9 across and 3 deep, a countersink 10 across at 90 degrees), as HoleFeature
// built its tool to cut. The base flanges' tables are master's at 8fea3e9d (before its bends
// were exact), each line of a flange's polygon numbered by the order the build made it, and the
// exact flange's own names, after its sketch (Ruling 28), at places checked against master's; their
// caps' places are master's own at 6e822892, its flange's caps' loops started where its prism
// started them (Ruling 44: the flange's faceted copy is master's own construction; at 8fea3e9d the
// polygon went through the extrude's bridge, whose caps' loops start elsewhere, and a non-convex
// loop's centroid here is read from its start).

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <iterator>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "horizon/document/Document.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/document/Sketch.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/math/Constants.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/Extrude.h"
#include "horizon/modeling/Faceting.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/Revolve.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"

using hz::doc::PrimitiveFeature;
using hz::doc::SheetMetalFeature;
using hz::math::kPi;
using hz::math::Vec2;
using hz::math::Vec3;
using Profile = std::vector<std::shared_ptr<hz::draft::DraftEntity>>;

namespace {

/// A face's ("F <name>") outer loop's centroid, or an edge's ("E <name>") midpoint.
struct Place {
    const char* tag;
    double x, y, z;
};

// clang-format off
const Place kCylinder[] = {
    {"E primitive_1/edge:bottom|side/chord:0", 0.707106781187, -1.70710678119, 0},
    {"E primitive_1/edge:bottom|side/chord:1", -0.707106781187, -1.70710678119, 0},
    {"E primitive_1/edge:bottom|side/chord:2", -1.70710678119, -0.707106781187, 0},
    {"E primitive_1/edge:bottom|side/chord:3", -1.70710678119, 0.707106781187, 0},
    {"E primitive_1/edge:bottom|side/chord:4", -0.707106781187, 1.70710678119, 0},
    {"E primitive_1/edge:bottom|side/chord:5", 0.707106781187, 1.70710678119, 0},
    {"E primitive_1/edge:bottom|side/chord:6", 1.70710678119, 0.707106781187, 0},
    {"E primitive_1/edge:bottom|side/chord:7", 1.70710678119, -0.707106781187, 0},
    {"E primitive_1/edge:side|top/chord:0", 1.70710678119, 0.707106781187, 5},
    {"E primitive_1/edge:side|top/chord:1", 0.707106781187, 1.70710678119, 5},
    {"E primitive_1/edge:side|top/chord:2", -0.707106781187, 1.70710678119, 5},
    {"E primitive_1/edge:side|top/chord:3", -1.70710678119, 0.707106781187, 5},
    {"E primitive_1/edge:side|top/chord:4", -1.70710678119, -0.707106781187, 5},
    {"E primitive_1/edge:side|top/chord:5", -0.707106781187, -1.70710678119, 5},
    {"E primitive_1/edge:side|top/chord:6", 0.707106781187, -1.70710678119, 5},
    {"E primitive_1/edge:side|top/chord:7", 1.70710678119, -0.707106781187, 5},
    {"E primitive_1/side/seam:0", 1.41421356237, 1.41421356237, 2.5},
    {"E primitive_1/side/seam:1", 2, 0, 2.5},
    {"E primitive_1/side/seam:2", 0, 2, 2.5},
    {"E primitive_1/side/seam:3", -1.41421356237, 1.41421356237, 2.5},
    {"E primitive_1/side/seam:4", -2, 0, 2.5},
    {"E primitive_1/side/seam:5", -1.41421356237, -1.41421356237, 2.5},
    {"E primitive_1/side/seam:6", 0, -2, 2.5},
    {"E primitive_1/side/seam:7", 1.41421356237, -1.41421356237, 2.5},
    {"F primitive_1/bottom", 0, 0, 0},
    {"F primitive_1/side/facet:0", 1.70710678119, 0.707106781187, 2.5},
    {"F primitive_1/side/facet:1", 0.707106781187, 1.70710678119, 2.5},
    {"F primitive_1/side/facet:2", -0.707106781187, 1.70710678119, 2.5},
    {"F primitive_1/side/facet:3", -1.70710678119, 0.707106781187, 2.5},
    {"F primitive_1/side/facet:4", -1.70710678119, -0.707106781187, 2.5},
    {"F primitive_1/side/facet:5", -0.707106781187, -1.70710678119, 2.5},
    {"F primitive_1/side/facet:6", 0.707106781187, -1.70710678119, 2.5},
    {"F primitive_1/side/facet:7", 1.70710678119, -0.707106781187, 2.5},
    {"F primitive_1/top", 0, 0, 5},
};
const Place kPlacedCylinder[] = {
    {"E primitive_1/edge:bottom|side/chord:0", 1.91354789371, -3.01896973943, 4.2415089522},
    {"E primitive_1/edge:bottom|side/chord:1", 0.557920970703, -2.82368094155, 4.59384108391},
    {"E primitive_1/edge:bottom|side/chord:2", -0.538742052585, -2.14589101918, 4.01252272493},
    {"E primitive_1/edge:bottom|side/chord:3", -0.734030850463, -1.3826401164, 2.8380822859},
    {"E primitive_1/edge:bottom|side/chord:4", 0.0864521062872, -0.981030260568, 1.7584910478},
    {"E primitive_1/edge:bottom|side/chord:5", 1.4420790293, -1.17631905845, 1.40615891609},
    {"E primitive_1/edge:bottom|side/chord:6", 2.53874205259, -1.85410898082, 1.98747727507},
    {"E primitive_1/edge:bottom|side/chord:7", 2.73403085046, -2.6173598836, 3.1619177141},
    {"E primitive_1/edge:side|top/chord:0", 3.78442425039, 2.29816501187, 4.47884167068},
    {"E primitive_1/edge:side|top/chord:1", 2.6877612271, 2.97595493424, 3.89752331171},
    {"E primitive_1/edge:side|top/chord:2", 1.33213430409, 3.17124373212, 4.24985544341},
    {"E primitive_1/edge:side|top/chord:3", 0.511651347343, 2.76963387629, 5.32944668151},
    {"E primitive_1/edge:side|top/chord:4", 0.706940145221, 2.0063829735, 6.50388712054},
    {"E primitive_1/edge:side|top/chord:5", 1.80360316851, 1.32859305113, 7.08520547952},
    {"E primitive_1/edge:side|top/chord:6", 3.15923009152, 1.13330425325, 6.73287334781},
    {"E primitive_1/edge:side|top/chord:7", 3.97971304827, 1.53491410909, 5.65328210971},
    {"E primitive_1/side/seam:0", 2.78317922404, 0.644099101247, 2.71890962707},
    {"E primitive_1/side/seam:1", 3.53998707894, -0.200043070195, 3.74740931868},
    {"E primitive_1/side/seam:2", 1.34666103236, 1.15553677455, 2.58477260073},
    {"E primitive_1/side/seam:3", 0.0719253780156, 1.034676697, 3.42357389049},
    {"E primitive_1/side/seam:4", -0.294304881136, 0.352317062882, 4.74395507693},
    {"E primitive_1/side/seam:5", 0.462502973771, -0.49182510856, 5.77245476854},
    {"E primitive_1/side/seam:6", 1.89902116544, -1.00326278186, 5.90659179488},
    {"E primitive_1/side/seam:7", 3.17375681979, -0.882402704315, 5.06779050513},
    {"F primitive_1/bottom", 1, -2, 3},
    {"F primitive_1/side/facet:0", 3.16158315149, 0.222028015526, 3.23315947288},
    {"F primitive_1/side/facet:1", 2.0649201282, 0.899817937898, 2.6518411139},
    {"F primitive_1/side/facet:2", 0.70929320519, 1.09510673578, 3.00417324561},
    {"F primitive_1/side/facet:3", -0.11118975156, 0.693496879942, 4.08376448371},
    {"F primitive_1/side/facet:4", 0.0840990463177, -0.0697540228391, 5.25820492274},
    {"F primitive_1/side/facet:5", 1.18076206961, -0.747543945211, 5.83952328171},
    {"F primitive_1/side/facet:6", 2.53638899262, -0.942832743089, 5.48719115},
    {"F primitive_1/side/facet:7", 3.35687194937, -0.541222887255, 4.40759991191},
    {"F primitive_1/top", 2.24568219781, 2.15227399269, 5.49136439561},
};
const Place kSphere[] = {
    {"E primitive_1/band/seam:0", 1.81066017178, 0.75, 2.12132034356},
    {"E primitive_1/band/seam:1", 0.75, 0.75, 2.56066017178},
    {"E primitive_1/band/seam:10", -0.75, -0.75, 2.56066017178},
    {"E primitive_1/band/seam:11", -0.75, -1.81066017178, 2.12132034356},
    {"E primitive_1/band/seam:12", 0, -1.06066017178, 2.56066017178},
    {"E primitive_1/band/seam:13", 0.75, -1.81066017178, 2.12132034356},
    {"E primitive_1/band/seam:14", 0.75, -0.75, 2.56066017178},
    {"E primitive_1/band/seam:15", 1.81066017178, -0.75, 2.12132034356},
    {"E primitive_1/band/seam:16", 2.56066017178, 1.06066017178, 0},
    {"E primitive_1/band/seam:17", 1.81066017178, 1.81066017178, 1.06066017178},
    {"E primitive_1/band/seam:18", 2.56066017178, 0, 1.06066017178},
    {"E primitive_1/band/seam:19", 1.06066017178, 2.56066017178, 0},
    {"E primitive_1/band/seam:2", 1.06066017178, 0, 2.56066017178},
    {"E primitive_1/band/seam:20", 0, 2.56066017178, 1.06066017178},
    {"E primitive_1/band/seam:21", -1.06066017178, 2.56066017178, 0},
    {"E primitive_1/band/seam:22", -1.81066017178, 1.81066017178, 1.06066017178},
    {"E primitive_1/band/seam:23", -2.56066017178, 1.06066017178, 0},
    {"E primitive_1/band/seam:24", -2.56066017178, 0, 1.06066017178},
    {"E primitive_1/band/seam:25", -2.56066017178, -1.06066017178, 0},
    {"E primitive_1/band/seam:26", -1.81066017178, -1.81066017178, 1.06066017178},
    {"E primitive_1/band/seam:27", -1.06066017178, -2.56066017178, 0},
    {"E primitive_1/band/seam:28", 0, -2.56066017178, 1.06066017178},
    {"E primitive_1/band/seam:29", 1.06066017178, -2.56066017178, 0},
    {"E primitive_1/band/seam:3", 0.75, 1.81066017178, 2.12132034356},
    {"E primitive_1/band/seam:30", 1.81066017178, -1.81066017178, 1.06066017178},
    {"E primitive_1/band/seam:31", 2.56066017178, -1.06066017178, 0},
    {"E primitive_1/band/seam:32", 1.81066017178, 0.75, -2.12132034356},
    {"E primitive_1/band/seam:33", 1.81066017178, 1.81066017178, -1.06066017178},
    {"E primitive_1/band/seam:34", 2.56066017178, 0, -1.06066017178},
    {"E primitive_1/band/seam:35", 0.75, 1.81066017178, -2.12132034356},
    {"E primitive_1/band/seam:36", 0, 2.56066017178, -1.06066017178},
    {"E primitive_1/band/seam:37", -0.75, 1.81066017178, -2.12132034356},
    {"E primitive_1/band/seam:38", -1.81066017178, 1.81066017178, -1.06066017178},
    {"E primitive_1/band/seam:39", -1.81066017178, 0.75, -2.12132034356},
    {"E primitive_1/band/seam:4", 0, 1.06066017178, 2.56066017178},
    {"E primitive_1/band/seam:40", -2.56066017178, 0, -1.06066017178},
    {"E primitive_1/band/seam:41", -1.81066017178, -0.75, -2.12132034356},
    {"E primitive_1/band/seam:42", -1.81066017178, -1.81066017178, -1.06066017178},
    {"E primitive_1/band/seam:43", -0.75, -1.81066017178, -2.12132034356},
    {"E primitive_1/band/seam:44", 0, -2.56066017178, -1.06066017178},
    {"E primitive_1/band/seam:45", 0.75, -1.81066017178, -2.12132034356},
    {"E primitive_1/band/seam:46", 1.81066017178, -1.81066017178, -1.06066017178},
    {"E primitive_1/band/seam:47", 1.81066017178, -0.75, -2.12132034356},
    {"E primitive_1/band/seam:48", 0.75, 0.75, -2.56066017178},
    {"E primitive_1/band/seam:49", 1.06066017178, 0, -2.56066017178},
    {"E primitive_1/band/seam:5", -0.75, 1.81066017178, 2.12132034356},
    {"E primitive_1/band/seam:50", 0, 1.06066017178, -2.56066017178},
    {"E primitive_1/band/seam:51", -0.75, 0.75, -2.56066017178},
    {"E primitive_1/band/seam:52", -1.06066017178, 0, -2.56066017178},
    {"E primitive_1/band/seam:53", -0.75, -0.75, -2.56066017178},
    {"E primitive_1/band/seam:54", 0, -1.06066017178, -2.56066017178},
    {"E primitive_1/band/seam:55", 0.75, -0.75, -2.56066017178},
    {"E primitive_1/band/seam:6", -0.75, 0.75, 2.56066017178},
    {"E primitive_1/band/seam:7", -1.81066017178, 0.75, 2.12132034356},
    {"E primitive_1/band/seam:8", -1.06066017178, 0, 2.56066017178},
    {"E primitive_1/band/seam:9", -1.81066017178, -0.75, 2.12132034356},
    {"F primitive_1/band/facet:0", 1.20710678119, 0.5, 2.41421356237},
    {"F primitive_1/band/facet:1", 0.5, 1.20710678119, 2.41421356237},
    {"F primitive_1/band/facet:10", -0.914213562373, 2.20710678119, 1},
    {"F primitive_1/band/facet:11", -2.20710678119, 0.914213562373, 1},
    {"F primitive_1/band/facet:12", -2.20710678119, -0.914213562373, 1},
    {"F primitive_1/band/facet:13", -0.914213562373, -2.20710678119, 1},
    {"F primitive_1/band/facet:14", 0.914213562373, -2.20710678119, 1},
    {"F primitive_1/band/facet:15", 2.20710678119, -0.914213562373, 1},
    {"F primitive_1/band/facet:16", 2.20710678119, 0.914213562373, -1},
    {"F primitive_1/band/facet:17", 0.914213562373, 2.20710678119, -1},
    {"F primitive_1/band/facet:18", -0.914213562373, 2.20710678119, -1},
    {"F primitive_1/band/facet:19", -2.20710678119, 0.914213562373, -1},
    {"F primitive_1/band/facet:2", -0.5, 1.20710678119, 2.41421356237},
    {"F primitive_1/band/facet:20", -2.20710678119, -0.914213562373, -1},
    {"F primitive_1/band/facet:21", -0.914213562373, -2.20710678119, -1},
    {"F primitive_1/band/facet:22", 0.914213562373, -2.20710678119, -1},
    {"F primitive_1/band/facet:23", 2.20710678119, -0.914213562373, -1},
    {"F primitive_1/band/facet:24", 1.20710678119, 0.5, -2.41421356237},
    {"F primitive_1/band/facet:25", 0.5, 1.20710678119, -2.41421356237},
    {"F primitive_1/band/facet:26", -0.5, 1.20710678119, -2.41421356237},
    {"F primitive_1/band/facet:27", -1.20710678119, 0.5, -2.41421356237},
    {"F primitive_1/band/facet:28", -1.20710678119, -0.5, -2.41421356237},
    {"F primitive_1/band/facet:29", -0.5, -1.20710678119, -2.41421356237},
    {"F primitive_1/band/facet:3", -1.20710678119, 0.5, 2.41421356237},
    {"F primitive_1/band/facet:30", 0.5, -1.20710678119, -2.41421356237},
    {"F primitive_1/band/facet:31", 1.20710678119, -0.5, -2.41421356237},
    {"F primitive_1/band/facet:4", -1.20710678119, -0.5, 2.41421356237},
    {"F primitive_1/band/facet:5", -0.5, -1.20710678119, 2.41421356237},
    {"F primitive_1/band/facet:6", 0.5, -1.20710678119, 2.41421356237},
    {"F primitive_1/band/facet:7", 1.20710678119, -0.5, 2.41421356237},
    {"F primitive_1/band/facet:8", 2.20710678119, 0.914213562373, 1},
    {"F primitive_1/band/facet:9", 0.914213562373, 2.20710678119, 1},
};
const Place kFrustum[] = {
    {"E primitive_1/edge:bottom|side/chord:0", 1.06066017178, -2.56066017178, 0},
    {"E primitive_1/edge:bottom|side/chord:1", -1.06066017178, -2.56066017178, 0},
    {"E primitive_1/edge:bottom|side/chord:2", -2.56066017178, -1.06066017178, 0},
    {"E primitive_1/edge:bottom|side/chord:3", -2.56066017178, 1.06066017178, 0},
    {"E primitive_1/edge:bottom|side/chord:4", -1.06066017178, 2.56066017178, 0},
    {"E primitive_1/edge:bottom|side/chord:5", 1.06066017178, 2.56066017178, 0},
    {"E primitive_1/edge:bottom|side/chord:6", 2.56066017178, 1.06066017178, 0},
    {"E primitive_1/edge:bottom|side/chord:7", 2.56066017178, -1.06066017178, 0},
    {"E primitive_1/edge:side|top/chord:0", 0.853553390593, 0.353553390593, 4},
    {"E primitive_1/edge:side|top/chord:1", 0.353553390593, 0.853553390593, 4},
    {"E primitive_1/edge:side|top/chord:2", -0.353553390593, 0.853553390593, 4},
    {"E primitive_1/edge:side|top/chord:3", -0.853553390593, 0.353553390593, 4},
    {"E primitive_1/edge:side|top/chord:4", -0.853553390593, -0.353553390593, 4},
    {"E primitive_1/edge:side|top/chord:5", -0.353553390593, -0.853553390593, 4},
    {"E primitive_1/edge:side|top/chord:6", 0.353553390593, -0.853553390593, 4},
    {"E primitive_1/edge:side|top/chord:7", 0.853553390593, -0.353553390593, 4},
    {"E primitive_1/side/seam:0", 1.41421356237, 1.41421356237, 2},
    {"E primitive_1/side/seam:1", 2, 0, 2},
    {"E primitive_1/side/seam:2", 0, 2, 2},
    {"E primitive_1/side/seam:3", -1.41421356237, 1.41421356237, 2},
    {"E primitive_1/side/seam:4", -2, 0, 2},
    {"E primitive_1/side/seam:5", -1.41421356237, -1.41421356237, 2},
    {"E primitive_1/side/seam:6", 0, -2, 2},
    {"E primitive_1/side/seam:7", 1.41421356237, -1.41421356237, 2},
    {"F primitive_1/bottom", 0, 0, 0},
    {"F primitive_1/side/facet:0", 1.84936567962, 0.766032346285, 1.66666666667},
    {"F primitive_1/side/facet:1", 0.766032346285, 1.84936567962, 1.66666666667},
    {"F primitive_1/side/facet:2", -0.766032346285, 1.84936567962, 1.66666666667},
    {"F primitive_1/side/facet:3", -1.84936567962, 0.766032346285, 1.66666666667},
    {"F primitive_1/side/facet:4", -1.84936567962, -0.766032346285, 1.66666666667},
    {"F primitive_1/side/facet:5", -0.766032346285, -1.84936567962, 1.66666666667},
    {"F primitive_1/side/facet:6", 0.766032346285, -1.84936567962, 1.66666666667},
    {"F primitive_1/side/facet:7", 1.84936567962, -0.766032346285, 1.66666666667},
    {"F primitive_1/top", 0, 0, 4},
};
const Place kConeToItsTop[] = {
    {"E primitive_1/edge:bottom|side/chord:0", 0.707106781187, -1.70710678119, 0},
    {"E primitive_1/edge:bottom|side/chord:1", -0.707106781187, -1.70710678119, 0},
    {"E primitive_1/edge:bottom|side/chord:2", -1.70710678119, -0.707106781187, 0},
    {"E primitive_1/edge:bottom|side/chord:3", -1.70710678119, 0.707106781187, 0},
    {"E primitive_1/edge:bottom|side/chord:4", -0.707106781187, 1.70710678119, 0},
    {"E primitive_1/edge:bottom|side/chord:5", 0.707106781187, 1.70710678119, 0},
    {"E primitive_1/edge:bottom|side/chord:6", 1.70710678119, 0.707106781187, 0},
    {"E primitive_1/edge:bottom|side/chord:7", 1.70710678119, -0.707106781187, 0},
    {"E primitive_1/side/seam:0", 0.707106781187, 0.707106781187, 1.5},
    {"E primitive_1/side/seam:1", 1, 0, 1.5},
    {"E primitive_1/side/seam:2", 0, 1, 1.5},
    {"E primitive_1/side/seam:3", -0.707106781187, 0.707106781187, 1.5},
    {"E primitive_1/side/seam:4", -1, 0, 1.5},
    {"E primitive_1/side/seam:5", -0.707106781187, -0.707106781187, 1.5},
    {"E primitive_1/side/seam:6", 0, -1, 1.5},
    {"E primitive_1/side/seam:7", 0.707106781187, -0.707106781187, 1.5},
    {"F primitive_1/bottom", 0, 0, 0},
    {"F primitive_1/side/facet:0", 1.13807118746, 0.471404520791, 1},
    {"F primitive_1/side/facet:1", 0.471404520791, 1.13807118746, 1},
    {"F primitive_1/side/facet:2", -0.471404520791, 1.13807118746, 1},
    {"F primitive_1/side/facet:3", -1.13807118746, 0.471404520791, 1},
    {"F primitive_1/side/facet:4", -1.13807118746, -0.471404520791, 1},
    {"F primitive_1/side/facet:5", -0.471404520791, -1.13807118746, 1},
    {"F primitive_1/side/facet:6", 0.471404520791, -1.13807118746, 1},
    {"F primitive_1/side/facet:7", 1.13807118746, -0.471404520791, 1},
};
const Place kConeFromItsBottom[] = {
    {"E primitive_1/edge:side|top/chord:0", 1.70710678119, 0.707106781187, 3},
    {"E primitive_1/edge:side|top/chord:1", 0.707106781187, 1.70710678119, 3},
    {"E primitive_1/edge:side|top/chord:2", -0.707106781187, 1.70710678119, 3},
    {"E primitive_1/edge:side|top/chord:3", -1.70710678119, 0.707106781187, 3},
    {"E primitive_1/edge:side|top/chord:4", -1.70710678119, -0.707106781187, 3},
    {"E primitive_1/edge:side|top/chord:5", -0.707106781187, -1.70710678119, 3},
    {"E primitive_1/edge:side|top/chord:6", 0.707106781187, -1.70710678119, 3},
    {"E primitive_1/edge:side|top/chord:7", 1.70710678119, -0.707106781187, 3},
    {"E primitive_1/side/seam:0", 0.707106781187, 0.707106781187, 1.5},
    {"E primitive_1/side/seam:1", 1, 0, 1.5},
    {"E primitive_1/side/seam:2", 0, 1, 1.5},
    {"E primitive_1/side/seam:3", -0.707106781187, 0.707106781187, 1.5},
    {"E primitive_1/side/seam:4", -1, 0, 1.5},
    {"E primitive_1/side/seam:5", -0.707106781187, -0.707106781187, 1.5},
    {"E primitive_1/side/seam:6", 0, -1, 1.5},
    {"E primitive_1/side/seam:7", 0.707106781187, -0.707106781187, 1.5},
    {"F primitive_1/side/facet:0", 1.13807118746, 0.471404520791, 2},
    {"F primitive_1/side/facet:1", 0.471404520791, 1.13807118746, 2},
    {"F primitive_1/side/facet:2", -0.471404520791, 1.13807118746, 2},
    {"F primitive_1/side/facet:3", -1.13807118746, 0.471404520791, 2},
    {"F primitive_1/side/facet:4", -1.13807118746, -0.471404520791, 2},
    {"F primitive_1/side/facet:5", -0.471404520791, -1.13807118746, 2},
    {"F primitive_1/side/facet:6", 0.471404520791, -1.13807118746, 2},
    {"F primitive_1/side/facet:7", 1.13807118746, -0.471404520791, 2},
    {"F primitive_1/top", 0, 0, 3},
};
const Place kTorus[] = {
    {"E primitive_1/patch/seam:0", 5.54809703886, 2.29809703886, 0},
    {"E primitive_1/patch/seam:1", 4.06586399182, 4.06586399182, 0.75},
    {"E primitive_1/patch/seam:10", 4.06586399182, 4.06586399182, -0.75},
    {"E primitive_1/patch/seam:11", 5.75, 0, -0.75},
    {"E primitive_1/patch/seam:12", 2.29809703886, 5.54809703886, 0},
    {"E primitive_1/patch/seam:13", 0, 5.75, 0.75},
    {"E primitive_1/patch/seam:14", 1.76776695297, 4.26776695297, 1.5},
    {"E primitive_1/patch/seam:15", 0, 4.25, 0.75},
    {"E primitive_1/patch/seam:16", 1.23743686708, 2.98743686708, 0},
    {"E primitive_1/patch/seam:17", 0, 4.25, -0.75},
    {"E primitive_1/patch/seam:18", 1.76776695297, 4.26776695297, -1.5},
    {"E primitive_1/patch/seam:19", 0, 5.75, -0.75},
    {"E primitive_1/patch/seam:2", 4.26776695297, 1.76776695297, 1.5},
    {"E primitive_1/patch/seam:20", -2.29809703886, 5.54809703886, 0},
    {"E primitive_1/patch/seam:21", -4.06586399182, 4.06586399182, 0.75},
    {"E primitive_1/patch/seam:22", -1.76776695297, 4.26776695297, 1.5},
    {"E primitive_1/patch/seam:23", -3.00520382004, 3.00520382004, 0.75},
    {"E primitive_1/patch/seam:24", -1.23743686708, 2.98743686708, 0},
    {"E primitive_1/patch/seam:25", -3.00520382004, 3.00520382004, -0.75},
    {"E primitive_1/patch/seam:26", -1.76776695297, 4.26776695297, -1.5},
    {"E primitive_1/patch/seam:27", -4.06586399182, 4.06586399182, -0.75},
    {"E primitive_1/patch/seam:28", -5.54809703886, 2.29809703886, 0},
    {"E primitive_1/patch/seam:29", -5.75, 0, 0.75},
    {"E primitive_1/patch/seam:3", 5.75, 0, 0.75},
    {"E primitive_1/patch/seam:30", -4.26776695297, 1.76776695297, 1.5},
    {"E primitive_1/patch/seam:31", -4.25, 0, 0.75},
    {"E primitive_1/patch/seam:32", -2.98743686708, 1.23743686708, 0},
    {"E primitive_1/patch/seam:33", -4.25, 0, -0.75},
    {"E primitive_1/patch/seam:34", -4.26776695297, 1.76776695297, -1.5},
    {"E primitive_1/patch/seam:35", -5.75, 0, -0.75},
    {"E primitive_1/patch/seam:36", -5.54809703886, -2.29809703886, 0},
    {"E primitive_1/patch/seam:37", -4.06586399182, -4.06586399182, 0.75},
    {"E primitive_1/patch/seam:38", -4.26776695297, -1.76776695297, 1.5},
    {"E primitive_1/patch/seam:39", -3.00520382004, -3.00520382004, 0.75},
    {"E primitive_1/patch/seam:4", 3.00520382004, 3.00520382004, 0.75},
    {"E primitive_1/patch/seam:40", -2.98743686708, -1.23743686708, 0},
    {"E primitive_1/patch/seam:41", -3.00520382004, -3.00520382004, -0.75},
    {"E primitive_1/patch/seam:42", -4.26776695297, -1.76776695297, -1.5},
    {"E primitive_1/patch/seam:43", -4.06586399182, -4.06586399182, -0.75},
    {"E primitive_1/patch/seam:44", -2.29809703886, -5.54809703886, 0},
    {"E primitive_1/patch/seam:45", 0, -5.75, 0.75},
    {"E primitive_1/patch/seam:46", -1.76776695297, -4.26776695297, 1.5},
    {"E primitive_1/patch/seam:47", 0, -4.25, 0.75},
    {"E primitive_1/patch/seam:48", -1.23743686708, -2.98743686708, 0},
    {"E primitive_1/patch/seam:49", 0, -4.25, -0.75},
    {"E primitive_1/patch/seam:5", 2.98743686708, 1.23743686708, 0},
    {"E primitive_1/patch/seam:50", -1.76776695297, -4.26776695297, -1.5},
    {"E primitive_1/patch/seam:51", 0, -5.75, -0.75},
    {"E primitive_1/patch/seam:52", 2.29809703886, -5.54809703886, 0},
    {"E primitive_1/patch/seam:53", 4.06586399182, -4.06586399182, 0.75},
    {"E primitive_1/patch/seam:54", 1.76776695297, -4.26776695297, 1.5},
    {"E primitive_1/patch/seam:55", 3.00520382004, -3.00520382004, 0.75},
    {"E primitive_1/patch/seam:56", 1.23743686708, -2.98743686708, 0},
    {"E primitive_1/patch/seam:57", 3.00520382004, -3.00520382004, -0.75},
    {"E primitive_1/patch/seam:58", 1.76776695297, -4.26776695297, -1.5},
    {"E primitive_1/patch/seam:59", 4.06586399182, -4.06586399182, -0.75},
    {"E primitive_1/patch/seam:6", 4.25, 0, 0.75},
    {"E primitive_1/patch/seam:60", 5.54809703886, -2.29809703886, 0},
    {"E primitive_1/patch/seam:61", 4.26776695297, -1.76776695297, 1.5},
    {"E primitive_1/patch/seam:62", 2.98743686708, -1.23743686708, 0},
    {"E primitive_1/patch/seam:63", 4.26776695297, -1.76776695297, -1.5},
    {"E primitive_1/patch/seam:7", 3.00520382004, 3.00520382004, -0.75},
    {"E primitive_1/patch/seam:8", 4.26776695297, 1.76776695297, -1.5},
    {"E primitive_1/patch/seam:9", 4.25, 0, -0.75},
    {"F primitive_1/patch/facet:0", 4.93576525865, 2.04446091082, 0.717391304348},
    {"F primitive_1/patch/facet:1", 3.66525867725, 1.51819985372, 0.794117647059},
    {"F primitive_1/patch/facet:10", -1.51819985372, 3.66525867725, -0.794117647059},
    {"F primitive_1/patch/facet:11", -2.04446091082, 4.93576525865, -0.717391304348},
    {"F primitive_1/patch/facet:12", -4.93576525865, 2.04446091082, 0.717391304348},
    {"F primitive_1/patch/facet:13", -3.66525867725, 1.51819985372, 0.794117647059},
    {"F primitive_1/patch/facet:14", -3.66525867725, 1.51819985372, -0.794117647059},
    {"F primitive_1/patch/facet:15", -4.93576525865, 2.04446091082, -0.717391304348},
    {"F primitive_1/patch/facet:16", -4.93576525865, -2.04446091082, 0.717391304348},
    {"F primitive_1/patch/facet:17", -3.66525867725, -1.51819985372, 0.794117647059},
    {"F primitive_1/patch/facet:18", -3.66525867725, -1.51819985372, -0.794117647059},
    {"F primitive_1/patch/facet:19", -4.93576525865, -2.04446091082, -0.717391304348},
    {"F primitive_1/patch/facet:2", 3.66525867725, 1.51819985372, -0.794117647059},
    {"F primitive_1/patch/facet:20", -2.04446091082, -4.93576525865, 0.717391304348},
    {"F primitive_1/patch/facet:21", -1.51819985372, -3.66525867725, 0.794117647059},
    {"F primitive_1/patch/facet:22", -1.51819985372, -3.66525867725, -0.794117647059},
    {"F primitive_1/patch/facet:23", -2.04446091082, -4.93576525865, -0.717391304348},
    {"F primitive_1/patch/facet:24", 2.04446091082, -4.93576525865, 0.717391304348},
    {"F primitive_1/patch/facet:25", 1.51819985372, -3.66525867725, 0.794117647059},
    {"F primitive_1/patch/facet:26", 1.51819985372, -3.66525867725, -0.794117647059},
    {"F primitive_1/patch/facet:27", 2.04446091082, -4.93576525865, -0.717391304348},
    {"F primitive_1/patch/facet:28", 4.93576525865, -2.04446091082, 0.717391304348},
    {"F primitive_1/patch/facet:29", 3.66525867725, -1.51819985372, 0.794117647059},
    {"F primitive_1/patch/facet:3", 4.93576525865, 2.04446091082, -0.717391304348},
    {"F primitive_1/patch/facet:30", 3.66525867725, -1.51819985372, -0.794117647059},
    {"F primitive_1/patch/facet:31", 4.93576525865, -2.04446091082, -0.717391304348},
    {"F primitive_1/patch/facet:4", 2.04446091082, 4.93576525865, 0.717391304348},
    {"F primitive_1/patch/facet:5", 1.51819985372, 3.66525867725, 0.794117647059},
    {"F primitive_1/patch/facet:6", 1.51819985372, 3.66525867725, -0.794117647059},
    {"F primitive_1/patch/facet:7", 2.04446091082, 4.93576525865, -0.717391304348},
    {"F primitive_1/patch/facet:8", -2.04446091082, 4.93576525865, 0.717391304348},
    {"F primitive_1/patch/facet:9", -1.51819985372, 3.66525867725, 0.794117647059},
};
const Place kBox[] = {
    {"E primitive_1/edge:back|bottom", 1, 3, 0},
    {"E primitive_1/edge:back|left", 0, 3, 2},
    {"E primitive_1/edge:back|right", 2, 3, 2},
    {"E primitive_1/edge:back|top", 1, 3, 4},
    {"E primitive_1/edge:bottom|front", 1, 0, 0},
    {"E primitive_1/edge:bottom|left", 0, 1.5, 0},
    {"E primitive_1/edge:bottom|right", 2, 1.5, 0},
    {"E primitive_1/edge:front|left", 0, 0, 2},
    {"E primitive_1/edge:front|right", 2, 0, 2},
    {"E primitive_1/edge:front|top", 1, 0, 4},
    {"E primitive_1/edge:left|top", 0, 1.5, 4},
    {"E primitive_1/edge:right|top", 2, 1.5, 4},
    {"F primitive_1/back", 1, 3, 2},
    {"F primitive_1/bottom", 1, 1.5, 0},
    {"F primitive_1/front", 1, 0, 2},
    {"F primitive_1/left", 0, 1.5, 2},
    {"F primitive_1/right", 2, 1.5, 2},
    {"F primitive_1/top", 1, 1.5, 4},
};
const Place kSlotUp[] = {
    {"E x/edge:cap_bottom|side:{0}", 10, -5, 0},
    {"E x/edge:cap_bottom|side:{1}/chord:0", 21.767766953, -4.26776695297, 0},
    {"E x/edge:cap_bottom|side:{1}/chord:1", 24.267766953, -1.76776695297, 0},
    {"E x/edge:cap_bottom|side:{1}/chord:2", 24.267766953, 1.76776695297, 0},
    {"E x/edge:cap_bottom|side:{1}/chord:3", 21.767766953, 4.26776695297, 0},
    {"E x/edge:cap_bottom|side:{2}", 10, 5, 0},
    {"E x/edge:cap_bottom|side:{3}/chord:0", -1.76776695297, 4.26776695297, 0},
    {"E x/edge:cap_bottom|side:{3}/chord:1", -4.26776695297, 1.76776695297, 0},
    {"E x/edge:cap_bottom|side:{3}/chord:2", -4.26776695297, -1.76776695297, 0},
    {"E x/edge:cap_bottom|side:{3}/chord:3", -1.76776695297, -4.26776695297, 0},
    {"E x/edge:cap_top|side:{0}", 10, -5, 3},
    {"E x/edge:cap_top|side:{1}/chord:0", 21.767766953, -4.26776695297, 3},
    {"E x/edge:cap_top|side:{1}/chord:1", 24.267766953, -1.76776695297, 3},
    {"E x/edge:cap_top|side:{1}/chord:2", 24.267766953, 1.76776695297, 3},
    {"E x/edge:cap_top|side:{1}/chord:3", 21.767766953, 4.26776695297, 3},
    {"E x/edge:cap_top|side:{2}", 10, 5, 3},
    {"E x/edge:cap_top|side:{3}/chord:0", -1.76776695297, 4.26776695297, 3},
    {"E x/edge:cap_top|side:{3}/chord:1", -4.26776695297, 1.76776695297, 3},
    {"E x/edge:cap_top|side:{3}/chord:2", -4.26776695297, -1.76776695297, 3},
    {"E x/edge:cap_top|side:{3}/chord:3", -1.76776695297, -4.26776695297, 3},
    {"E x/edge:side:{0}|side:{1}", 20, -5, 1.5},
    {"E x/edge:side:{0}|side:{3}", 0, -5, 1.5},
    {"E x/edge:side:{1}|side:{2}", 20, 5, 1.5},
    {"E x/edge:side:{2}|side:{3}", 0, 5, 1.5},
    {"E x/side:{1}/seam:0", 23.5355339059, -3.53553390593, 1.5},
    {"E x/side:{1}/seam:1", 25, 0, 1.5},
    {"E x/side:{1}/seam:2", 23.5355339059, 3.53553390593, 1.5},
    {"E x/side:{3}/seam:0", -3.53553390593, 3.53553390593, 1.5},
    {"E x/side:{3}/seam:1", -5, 0, 1.5},
    {"E x/side:{3}/seam:2", -3.53553390593, -3.53553390593, 1.5},
    {"F x/cap_bottom", 10, 0, 0},
    {"F x/cap_top", 10, 0, 3},
    {"F x/side:{0}", 10, -5, 1.5},
    {"F x/side:{1}/facet:0", 21.767766953, -4.26776695297, 1.5},
    {"F x/side:{1}/facet:1", 24.267766953, -1.76776695297, 1.5},
    {"F x/side:{1}/facet:2", 24.267766953, 1.76776695297, 1.5},
    {"F x/side:{1}/facet:3", 21.767766953, 4.26776695297, 1.5},
    {"F x/side:{2}", 10, 5, 1.5},
    {"F x/side:{3}/facet:0", -1.76776695297, 4.26776695297, 1.5},
    {"F x/side:{3}/facet:1", -4.26776695297, 1.76776695297, 1.5},
    {"F x/side:{3}/facet:2", -4.26776695297, -1.76776695297, 1.5},
    {"F x/side:{3}/facet:3", -1.76776695297, -4.26776695297, 1.5},
};
const Place kSlotDown[] = {
    {"E x/edge:cap_bottom|side:{0}", 10, -5, 0},
    {"E x/edge:cap_bottom|side:{1}/chord:0", 21.767766953, -4.26776695297, 0},
    {"E x/edge:cap_bottom|side:{1}/chord:1", 24.267766953, -1.76776695297, 0},
    {"E x/edge:cap_bottom|side:{1}/chord:2", 24.267766953, 1.76776695297, 0},
    {"E x/edge:cap_bottom|side:{1}/chord:3", 21.767766953, 4.26776695297, 0},
    {"E x/edge:cap_bottom|side:{2}", 10, 5, 0},
    {"E x/edge:cap_bottom|side:{3}/chord:0", -1.76776695297, 4.26776695297, 0},
    {"E x/edge:cap_bottom|side:{3}/chord:1", -4.26776695297, 1.76776695297, 0},
    {"E x/edge:cap_bottom|side:{3}/chord:2", -4.26776695297, -1.76776695297, 0},
    {"E x/edge:cap_bottom|side:{3}/chord:3", -1.76776695297, -4.26776695297, 0},
    {"E x/edge:cap_top|side:{0}", 10, -5, -3},
    {"E x/edge:cap_top|side:{1}/chord:0", 21.767766953, -4.26776695297, -3},
    {"E x/edge:cap_top|side:{1}/chord:1", 24.267766953, -1.76776695297, -3},
    {"E x/edge:cap_top|side:{1}/chord:2", 24.267766953, 1.76776695297, -3},
    {"E x/edge:cap_top|side:{1}/chord:3", 21.767766953, 4.26776695297, -3},
    {"E x/edge:cap_top|side:{2}", 10, 5, -3},
    {"E x/edge:cap_top|side:{3}/chord:0", -1.76776695297, 4.26776695297, -3},
    {"E x/edge:cap_top|side:{3}/chord:1", -4.26776695297, 1.76776695297, -3},
    {"E x/edge:cap_top|side:{3}/chord:2", -4.26776695297, -1.76776695297, -3},
    {"E x/edge:cap_top|side:{3}/chord:3", -1.76776695297, -4.26776695297, -3},
    {"E x/edge:side:{0}|side:{1}", 20, -5, -1.5},
    {"E x/edge:side:{0}|side:{3}", 0, -5, -1.5},
    {"E x/edge:side:{1}|side:{2}", 20, 5, -1.5},
    {"E x/edge:side:{2}|side:{3}", 0, 5, -1.5},
    {"E x/side:{1}/seam:0", 23.5355339059, -3.53553390593, -1.5},
    {"E x/side:{1}/seam:1", 25, 0, -1.5},
    {"E x/side:{1}/seam:2", 23.5355339059, 3.53553390593, -1.5},
    {"E x/side:{3}/seam:0", -3.53553390593, 3.53553390593, -1.5},
    {"E x/side:{3}/seam:1", -5, 0, -1.5},
    {"E x/side:{3}/seam:2", -3.53553390593, -3.53553390593, -1.5},
    {"F x/cap_bottom", 10, 0, 0},
    {"F x/cap_top", 10, 0, -3},
    {"F x/side:{0}", 10, -5, -1.5},
    {"F x/side:{1}/facet:0", 21.767766953, -4.26776695297, -1.5},
    {"F x/side:{1}/facet:1", 24.267766953, -1.76776695297, -1.5},
    {"F x/side:{1}/facet:2", 24.267766953, 1.76776695297, -1.5},
    {"F x/side:{1}/facet:3", 21.767766953, 4.26776695297, -1.5},
    {"F x/side:{2}", 10, 5, -1.5},
    {"F x/side:{3}/facet:0", -1.76776695297, 4.26776695297, -1.5},
    {"F x/side:{3}/facet:1", -4.26776695297, 1.76776695297, -1.5},
    {"F x/side:{3}/facet:2", -4.26776695297, -1.76776695297, -1.5},
    {"F x/side:{3}/facet:3", -1.76776695297, -4.26776695297, -1.5},
};
const Place kClockwiseSlotUp[] = {
    {"E x/edge:cap_bottom|side:{0}", 10, 5, 0},
    {"E x/edge:cap_bottom|side:{1}/chord:0", 21.767766953, 4.26776695297, 0},
    {"E x/edge:cap_bottom|side:{1}/chord:1", 24.267766953, 1.76776695297, 0},
    {"E x/edge:cap_bottom|side:{1}/chord:2", 24.267766953, -1.76776695297, 0},
    {"E x/edge:cap_bottom|side:{1}/chord:3", 21.767766953, -4.26776695297, 0},
    {"E x/edge:cap_bottom|side:{2}", 10, -5, 0},
    {"E x/edge:cap_bottom|side:{3}/chord:0", -1.76776695297, -4.26776695297, 0},
    {"E x/edge:cap_bottom|side:{3}/chord:1", -4.26776695297, -1.76776695297, 0},
    {"E x/edge:cap_bottom|side:{3}/chord:2", -4.26776695297, 1.76776695297, 0},
    {"E x/edge:cap_bottom|side:{3}/chord:3", -1.76776695297, 4.26776695297, 0},
    {"E x/edge:cap_top|side:{0}", 10, 5, 3},
    {"E x/edge:cap_top|side:{1}/chord:0", 21.767766953, 4.26776695297, 3},
    {"E x/edge:cap_top|side:{1}/chord:1", 24.267766953, 1.76776695297, 3},
    {"E x/edge:cap_top|side:{1}/chord:2", 24.267766953, -1.76776695297, 3},
    {"E x/edge:cap_top|side:{1}/chord:3", 21.767766953, -4.26776695297, 3},
    {"E x/edge:cap_top|side:{2}", 10, -5, 3},
    {"E x/edge:cap_top|side:{3}/chord:0", -1.76776695297, -4.26776695297, 3},
    {"E x/edge:cap_top|side:{3}/chord:1", -4.26776695297, -1.76776695297, 3},
    {"E x/edge:cap_top|side:{3}/chord:2", -4.26776695297, 1.76776695297, 3},
    {"E x/edge:cap_top|side:{3}/chord:3", -1.76776695297, 4.26776695297, 3},
    {"E x/edge:side:{0}|side:{1}", 20, 5, 1.5},
    {"E x/edge:side:{0}|side:{3}", 0, 5, 1.5},
    {"E x/edge:side:{1}|side:{2}", 20, -5, 1.5},
    {"E x/edge:side:{2}|side:{3}", 0, -5, 1.5},
    {"E x/side:{1}/seam:0", 23.5355339059, 3.53553390593, 1.5},
    {"E x/side:{1}/seam:1", 25, 0, 1.5},
    {"E x/side:{1}/seam:2", 23.5355339059, -3.53553390593, 1.5},
    {"E x/side:{3}/seam:0", -3.53553390593, -3.53553390593, 1.5},
    {"E x/side:{3}/seam:1", -5, 0, 1.5},
    {"E x/side:{3}/seam:2", -3.53553390593, 3.53553390593, 1.5},
    {"F x/cap_bottom", 10, 0, 0},
    {"F x/cap_top", 10, 0, 3},
    {"F x/side:{0}", 10, 5, 1.5},
    {"F x/side:{1}/facet:0", 21.767766953, -4.26776695297, 1.5},
    {"F x/side:{1}/facet:1", 24.267766953, -1.76776695297, 1.5},
    {"F x/side:{1}/facet:2", 24.267766953, 1.76776695297, 1.5},
    {"F x/side:{1}/facet:3", 21.767766953, 4.26776695297, 1.5},
    {"F x/side:{2}", 10, -5, 1.5},
    {"F x/side:{3}/facet:0", -1.76776695297, 4.26776695297, 1.5},
    {"F x/side:{3}/facet:1", -4.26776695297, 1.76776695297, 1.5},
    {"F x/side:{3}/facet:2", -4.26776695297, -1.76776695297, 1.5},
    {"F x/side:{3}/facet:3", -1.76776695297, -4.26776695297, 1.5},
};
const Place kClockwiseSlotDown[] = {
    {"E x/edge:cap_bottom|side:{0}", 10, 5, 0},
    {"E x/edge:cap_bottom|side:{1}/chord:0", 21.767766953, 4.26776695297, 0},
    {"E x/edge:cap_bottom|side:{1}/chord:1", 24.267766953, 1.76776695297, 0},
    {"E x/edge:cap_bottom|side:{1}/chord:2", 24.267766953, -1.76776695297, 0},
    {"E x/edge:cap_bottom|side:{1}/chord:3", 21.767766953, -4.26776695297, 0},
    {"E x/edge:cap_bottom|side:{2}", 10, -5, 0},
    {"E x/edge:cap_bottom|side:{3}/chord:0", -1.76776695297, -4.26776695297, 0},
    {"E x/edge:cap_bottom|side:{3}/chord:1", -4.26776695297, -1.76776695297, 0},
    {"E x/edge:cap_bottom|side:{3}/chord:2", -4.26776695297, 1.76776695297, 0},
    {"E x/edge:cap_bottom|side:{3}/chord:3", -1.76776695297, 4.26776695297, 0},
    {"E x/edge:cap_top|side:{0}", 10, 5, -3},
    {"E x/edge:cap_top|side:{1}/chord:0", 21.767766953, 4.26776695297, -3},
    {"E x/edge:cap_top|side:{1}/chord:1", 24.267766953, 1.76776695297, -3},
    {"E x/edge:cap_top|side:{1}/chord:2", 24.267766953, -1.76776695297, -3},
    {"E x/edge:cap_top|side:{1}/chord:3", 21.767766953, -4.26776695297, -3},
    {"E x/edge:cap_top|side:{2}", 10, -5, -3},
    {"E x/edge:cap_top|side:{3}/chord:0", -1.76776695297, -4.26776695297, -3},
    {"E x/edge:cap_top|side:{3}/chord:1", -4.26776695297, -1.76776695297, -3},
    {"E x/edge:cap_top|side:{3}/chord:2", -4.26776695297, 1.76776695297, -3},
    {"E x/edge:cap_top|side:{3}/chord:3", -1.76776695297, 4.26776695297, -3},
    {"E x/edge:side:{0}|side:{1}", 20, 5, -1.5},
    {"E x/edge:side:{0}|side:{3}", 0, 5, -1.5},
    {"E x/edge:side:{1}|side:{2}", 20, -5, -1.5},
    {"E x/edge:side:{2}|side:{3}", 0, -5, -1.5},
    {"E x/side:{1}/seam:0", 23.5355339059, 3.53553390593, -1.5},
    {"E x/side:{1}/seam:1", 25, 0, -1.5},
    {"E x/side:{1}/seam:2", 23.5355339059, -3.53553390593, -1.5},
    {"E x/side:{3}/seam:0", -3.53553390593, -3.53553390593, -1.5},
    {"E x/side:{3}/seam:1", -5, 0, -1.5},
    {"E x/side:{3}/seam:2", -3.53553390593, 3.53553390593, -1.5},
    {"F x/cap_bottom", 10, 0, 0},
    {"F x/cap_top", 10, 0, -3},
    {"F x/side:{0}", 10, 5, -1.5},
    {"F x/side:{1}/facet:0", 21.767766953, -4.26776695297, -1.5},
    {"F x/side:{1}/facet:1", 24.267766953, -1.76776695297, -1.5},
    {"F x/side:{1}/facet:2", 24.267766953, 1.76776695297, -1.5},
    {"F x/side:{1}/facet:3", 21.767766953, 4.26776695297, -1.5},
    {"F x/side:{2}", 10, -5, -1.5},
    {"F x/side:{3}/facet:0", -1.76776695297, 4.26776695297, -1.5},
    {"F x/side:{3}/facet:1", -4.26776695297, 1.76776695297, -1.5},
    {"F x/side:{3}/facet:2", -4.26776695297, -1.76776695297, -1.5},
    {"F x/side:{3}/facet:3", -1.76776695297, -4.26776695297, -1.5},
};
const Place kDisc[] = {
    {"E x/edge:cap_bottom|side:{0}/chord:0", 8.12132034356, 6.12132034356, 0},
    {"E x/edge:cap_bottom|side:{0}/chord:1", 5.12132034356, 9.12132034356, 0},
    {"E x/edge:cap_bottom|side:{0}/chord:2", 0.87867965644, 9.12132034356, 0},
    {"E x/edge:cap_bottom|side:{0}/chord:3", -2.12132034356, 6.12132034356, 0},
    {"E x/edge:cap_bottom|side:{0}/chord:4", -2.12132034356, 1.87867965644, 0},
    {"E x/edge:cap_bottom|side:{0}/chord:5", 0.87867965644, -1.12132034356, 0},
    {"E x/edge:cap_bottom|side:{0}/chord:6", 5.12132034356, -1.12132034356, 0},
    {"E x/edge:cap_bottom|side:{0}/chord:7", 8.12132034356, 1.87867965644, 0},
    {"E x/edge:cap_top|side:{0}/chord:0", 8.12132034356, 6.12132034356, 3},
    {"E x/edge:cap_top|side:{0}/chord:1", 5.12132034356, 9.12132034356, 3},
    {"E x/edge:cap_top|side:{0}/chord:2", 0.87867965644, 9.12132034356, 3},
    {"E x/edge:cap_top|side:{0}/chord:3", -2.12132034356, 6.12132034356, 3},
    {"E x/edge:cap_top|side:{0}/chord:4", -2.12132034356, 1.87867965644, 3},
    {"E x/edge:cap_top|side:{0}/chord:5", 0.87867965644, -1.12132034356, 3},
    {"E x/edge:cap_top|side:{0}/chord:6", 5.12132034356, -1.12132034356, 3},
    {"E x/edge:cap_top|side:{0}/chord:7", 8.12132034356, 1.87867965644, 3},
    {"E x/side:{0}/seam:0", 9, 4, 1.5},
    {"E x/side:{0}/seam:1", 7.24264068712, 8.24264068712, 1.5},
    {"E x/side:{0}/seam:2", 3, 10, 1.5},
    {"E x/side:{0}/seam:3", -1.24264068712, 8.24264068712, 1.5},
    {"E x/side:{0}/seam:4", -3, 4, 1.5},
    {"E x/side:{0}/seam:5", -1.24264068712, -0.242640687119, 1.5},
    {"E x/side:{0}/seam:6", 3, -2, 1.5},
    {"E x/side:{0}/seam:7", 7.24264068712, -0.242640687119, 1.5},
    {"F x/cap_bottom", 3, 4, 0},
    {"F x/cap_top", 3, 4, 3},
    {"F x/side:{0}/facet:0", 8.12132034356, 6.12132034356, 1.5},
    {"F x/side:{0}/facet:1", 5.12132034356, 9.12132034356, 1.5},
    {"F x/side:{0}/facet:2", 0.87867965644, 9.12132034356, 1.5},
    {"F x/side:{0}/facet:3", -2.12132034356, 6.12132034356, 1.5},
    {"F x/side:{0}/facet:4", -2.12132034356, 1.87867965644, 1.5},
    {"F x/side:{0}/facet:5", 0.87867965644, -1.12132034356, 1.5},
    {"F x/side:{0}/facet:6", 5.12132034356, -1.12132034356, 1.5},
    {"F x/side:{0}/facet:7", 8.12132034356, 1.87867965644, 1.5},
};
const Place kHalfDisc[] = {
    {"E x/edge:cap_bottom|side:{0}", 0, 0, 0},
    {"E x/edge:cap_bottom|side:{1}/chord:0", 4.26776695297, 1.76776695297, 0},
    {"E x/edge:cap_bottom|side:{1}/chord:1", 1.76776695297, 4.26776695297, 0},
    {"E x/edge:cap_bottom|side:{1}/chord:2", -1.76776695297, 4.26776695297, 0},
    {"E x/edge:cap_bottom|side:{1}/chord:3", -4.26776695297, 1.76776695297, 0},
    {"E x/edge:cap_top|side:{0}", 0, 0, 2},
    {"E x/edge:cap_top|side:{1}/chord:0", 4.26776695297, 1.76776695297, 2},
    {"E x/edge:cap_top|side:{1}/chord:1", 1.76776695297, 4.26776695297, 2},
    {"E x/edge:cap_top|side:{1}/chord:2", -1.76776695297, 4.26776695297, 2},
    {"E x/edge:cap_top|side:{1}/chord:3", -4.26776695297, 1.76776695297, 2},
    {"E x/edge:side:{0}|side:{1}/chord:0", -5, 0, 1},
    {"E x/edge:side:{0}|side:{1}/chord:1", 5, 0, 1},
    {"E x/side:{1}/seam:0", 3.53553390593, 3.53553390593, 1},
    {"E x/side:{1}/seam:1", 0, 5, 1},
    {"E x/side:{1}/seam:2", -3.53553390593, 3.53553390593, 1},
    {"F x/cap_bottom", 0, 2.01184463531, 0},
    {"F x/cap_top", 0, 2.01184463531, 2},
    {"F x/side:{0}", 0, 0, 1},
    {"F x/side:{1}/facet:0", 4.26776695297, 1.76776695297, 1},
    {"F x/side:{1}/facet:1", 1.76776695297, 4.26776695297, 1},
    {"F x/side:{1}/facet:2", -1.76776695297, 4.26776695297, 1},
    {"F x/side:{1}/facet:3", -4.26776695297, 1.76776695297, 1},
};
const Place kPlate[] = {
    {"E edge:x/cap_bottom/piece:0|x~hole0/side:{4}/chord:0", 15.732233047, 28.232233047, 0},
    {"E edge:x/cap_bottom/piece:0|x~hole0/side:{4}/chord:1", 18.232233047, 25.732233047, 0},
    {"E edge:x/cap_bottom/piece:0|x~hole0/side:{4}/chord:2", 21.767766953, 25.732233047, 0},
    {"E edge:x/cap_bottom/piece:0|x~hole0/side:{4}/chord:3", 24.267766953, 28.232233047, 0},
    {"E edge:x/cap_bottom/piece:0|x~hole1/side:{5}/chord:0", 63.1715728753, 27.1715728753, 0},
    {"E edge:x/cap_bottom/piece:0|x~hole1/side:{5}/chord:1", 67.1715728753, 23.1715728753, 0},
    {"E edge:x/cap_bottom/piece:0|x~hole1/side:{5}/chord:2", 72.8284271247, 23.1715728753, 0},
    {"E edge:x/cap_bottom/piece:0|x~hole1/side:{5}/chord:3", 76.8284271247, 27.1715728753, 0},
    {"E edge:x/cap_bottom/piece:1|x~hole0/side:{4}/chord:0", 24.267766953, 31.767766953, 0},
    {"E edge:x/cap_bottom/piece:1|x~hole0/side:{4}/chord:1", 21.767766953, 34.267766953, 0},
    {"E edge:x/cap_bottom/piece:1|x~hole0/side:{4}/chord:2", 18.232233047, 34.267766953, 0},
    {"E edge:x/cap_bottom/piece:1|x~hole0/side:{4}/chord:3", 15.732233047, 31.767766953, 0},
    {"E edge:x/cap_bottom/piece:1|x~hole1/side:{5}/chord:0", 76.8284271247, 32.8284271247, 0},
    {"E edge:x/cap_bottom/piece:1|x~hole1/side:{5}/chord:1", 72.8284271247, 36.8284271247, 0},
    {"E edge:x/cap_bottom/piece:1|x~hole1/side:{5}/chord:2", 67.1715728753, 36.8284271247, 0},
    {"E edge:x/cap_bottom/piece:1|x~hole1/side:{5}/chord:3", 63.1715728753, 32.8284271247, 0},
    {"E edge:x/cap_top/piece:0|x~hole0/side:{4}/chord:0", 15.732233047, 31.767766953, 10},
    {"E edge:x/cap_top/piece:0|x~hole0/side:{4}/chord:1", 18.232233047, 34.267766953, 10},
    {"E edge:x/cap_top/piece:0|x~hole0/side:{4}/chord:2", 21.767766953, 34.267766953, 10},
    {"E edge:x/cap_top/piece:0|x~hole0/side:{4}/chord:3", 24.267766953, 31.767766953, 10},
    {"E edge:x/cap_top/piece:0|x~hole1/side:{5}/chord:0", 63.1715728753, 32.8284271247, 10},
    {"E edge:x/cap_top/piece:0|x~hole1/side:{5}/chord:1", 67.1715728753, 36.8284271247, 10},
    {"E edge:x/cap_top/piece:0|x~hole1/side:{5}/chord:2", 72.8284271247, 36.8284271247, 10},
    {"E edge:x/cap_top/piece:0|x~hole1/side:{5}/chord:3", 76.8284271247, 32.8284271247, 10},
    {"E edge:x/cap_top/piece:1|x~hole0/side:{4}/chord:0", 24.267766953, 28.232233047, 10},
    {"E edge:x/cap_top/piece:1|x~hole0/side:{4}/chord:1", 21.767766953, 25.732233047, 10},
    {"E edge:x/cap_top/piece:1|x~hole0/side:{4}/chord:2", 18.232233047, 25.732233047, 10},
    {"E edge:x/cap_top/piece:1|x~hole0/side:{4}/chord:3", 15.732233047, 28.232233047, 10},
    {"E edge:x/cap_top/piece:1|x~hole1/side:{5}/chord:0", 76.8284271247, 27.1715728753, 10},
    {"E edge:x/cap_top/piece:1|x~hole1/side:{5}/chord:1", 72.8284271247, 23.1715728753, 10},
    {"E edge:x/cap_top/piece:1|x~hole1/side:{5}/chord:2", 67.1715728753, 23.1715728753, 10},
    {"E edge:x/cap_top/piece:1|x~hole1/side:{5}/chord:3", 63.1715728753, 27.1715728753, 10},
    {"E x/edge:cap_bottom/piece:0|cap_bottom/piece:1/chord:0", 89, 30, 0},
    {"E x/edge:cap_bottom/piece:0|cap_bottom/piece:1/chord:1", 7.5, 30, 0},
    {"E x/edge:cap_bottom/piece:0|cap_bottom/piece:1/chord:2", 43.5, 30, 0},
    {"E x/edge:cap_bottom/piece:0|side:{0}", 50, 0, 0},
    {"E x/edge:cap_bottom/piece:0|side:{1}", 100, 15, 0},
    {"E x/edge:cap_bottom/piece:0|side:{3}", 0, 15, 0},
    {"E x/edge:cap_bottom/piece:1|side:{1}", 100, 45, 0},
    {"E x/edge:cap_bottom/piece:1|side:{2}", 50, 60, 0},
    {"E x/edge:cap_bottom/piece:1|side:{3}", 0, 45, 0},
    {"E x/edge:cap_top/piece:0|cap_top/piece:1/chord:0", 89, 30, 10},
    {"E x/edge:cap_top/piece:0|cap_top/piece:1/chord:1", 7.5, 30, 10},
    {"E x/edge:cap_top/piece:0|cap_top/piece:1/chord:2", 43.5, 30, 10},
    {"E x/edge:cap_top/piece:0|side:{1}", 100, 45, 10},
    {"E x/edge:cap_top/piece:0|side:{2}", 50, 60, 10},
    {"E x/edge:cap_top/piece:0|side:{3}", 0, 45, 10},
    {"E x/edge:cap_top/piece:1|side:{0}", 50, 0, 10},
    {"E x/edge:cap_top/piece:1|side:{1}", 100, 15, 10},
    {"E x/edge:cap_top/piece:1|side:{3}", 0, 15, 10},
    {"E x/edge:side:{0}|side:{1}", 100, 0, 5},
    {"E x/edge:side:{0}|side:{3}", 0, 0, 5},
    {"E x/edge:side:{1}|side:{2}", 100, 60, 5},
    {"E x/edge:side:{2}|side:{3}", 0, 60, 5},
    {"E x~hole0/side:{4}/seam:0", 25, 30, 5},
    {"E x~hole0/side:{4}/seam:1", 23.5355339059, 33.5355339059, 5},
    {"E x~hole0/side:{4}/seam:2", 20, 35, 5},
    {"E x~hole0/side:{4}/seam:3", 16.4644660941, 33.5355339059, 5},
    {"E x~hole0/side:{4}/seam:4", 15, 30, 5},
    {"E x~hole0/side:{4}/seam:5", 16.4644660941, 26.4644660941, 5},
    {"E x~hole0/side:{4}/seam:6", 20, 25, 5},
    {"E x~hole0/side:{4}/seam:7", 23.5355339059, 26.4644660941, 5},
    {"E x~hole1/side:{5}/seam:0", 78, 30, 5},
    {"E x~hole1/side:{5}/seam:1", 75.6568542495, 35.6568542495, 5},
    {"E x~hole1/side:{5}/seam:2", 70, 38, 5},
    {"E x~hole1/side:{5}/seam:3", 64.3431457505, 35.6568542495, 5},
    {"E x~hole1/side:{5}/seam:4", 62, 30, 5},
    {"E x~hole1/side:{5}/seam:5", 64.3431457505, 24.3431457505, 5},
    {"E x~hole1/side:{5}/seam:6", 70, 22, 5},
    {"E x~hole1/side:{5}/seam:7", 75.6568542495, 24.3431457505, 5},
    {"F x/cap_bottom/piece:0", 49.599388981, 16.4592372, 0},
    {"F x/cap_bottom/piece:1", 50.3682529339, 45.0098118875, 0},
    {"F x/cap_top/piece:0", 49.599388981, 43.5407628, 10},
    {"F x/cap_top/piece:1", 50.3682529339, 14.9901881125, 10},
    {"F x/side:{0}", 50, 0, 5},
    {"F x/side:{1}", 100, 30, 5},
    {"F x/side:{2}", 50, 60, 5},
    {"F x/side:{3}", 0, 30, 5},
    {"F x~hole0/side:{4}/facet:0", 24.267766953, 31.767766953, 5},
    {"F x~hole0/side:{4}/facet:1", 21.767766953, 34.267766953, 5},
    {"F x~hole0/side:{4}/facet:2", 18.232233047, 34.267766953, 5},
    {"F x~hole0/side:{4}/facet:3", 15.732233047, 31.767766953, 5},
    {"F x~hole0/side:{4}/facet:4", 15.732233047, 28.232233047, 5},
    {"F x~hole0/side:{4}/facet:5", 18.232233047, 25.732233047, 5},
    {"F x~hole0/side:{4}/facet:6", 21.767766953, 25.732233047, 5},
    {"F x~hole0/side:{4}/facet:7", 24.267766953, 28.232233047, 5},
    {"F x~hole1/side:{5}/facet:0", 76.8284271247, 32.8284271247, 5},
    {"F x~hole1/side:{5}/facet:1", 72.8284271247, 36.8284271247, 5},
    {"F x~hole1/side:{5}/facet:2", 67.1715728753, 36.8284271247, 5},
    {"F x~hole1/side:{5}/facet:3", 63.1715728753, 32.8284271247, 5},
    {"F x~hole1/side:{5}/facet:4", 63.1715728753, 27.1715728753, 5},
    {"F x~hole1/side:{5}/facet:5", 67.1715728753, 23.1715728753, 5},
    {"F x~hole1/side:{5}/facet:6", 72.8284271247, 23.1715728753, 5},
    {"F x~hole1/side:{5}/facet:7", 76.8284271247, 27.1715728753, 5},
};
const Place kIsland[] = {
    {"E edge:x/cap_bottom/piece:0|x~hole0/side:{4}", 20, 10, 0},
    {"E edge:x/cap_bottom/piece:0|x~hole0/side:{5}", 30, 15, 0},
    {"E edge:x/cap_bottom/piece:0|x~hole0/side:{7}", 10, 15, 0},
    {"E edge:x/cap_bottom/piece:1|x~hole0/side:{5}", 30, 25, 0},
    {"E edge:x/cap_bottom/piece:1|x~hole0/side:{6}", 20, 30, 0},
    {"E edge:x/cap_bottom/piece:1|x~hole0/side:{7}", 10, 25, 0},
    {"E edge:x/cap_top/piece:0|x~hole0/side:{4}", 25, 10, 4},
    {"E edge:x/cap_top/piece:0|x~hole0/side:{5}", 30, 20, 4},
    {"E edge:x/cap_top/piece:0|x~hole0/side:{6}", 25, 30, 4},
    {"E edge:x/cap_top/piece:1|x~hole0/side:{4}", 15, 10, 4},
    {"E edge:x/cap_top/piece:1|x~hole0/side:{6}", 15, 30, 4},
    {"E edge:x/cap_top/piece:1|x~hole0/side:{7}", 10, 20, 4},
    {"E x/edge:cap_bottom/piece:0|cap_bottom/piece:1/chord:0", 5, 20, 0},
    {"E x/edge:cap_bottom/piece:0|cap_bottom/piece:1/chord:1", 35, 20, 0},
    {"E x/edge:cap_bottom/piece:0|side:{0}", 20, 0, 0},
    {"E x/edge:cap_bottom/piece:0|side:{1}", 40, 10, 0},
    {"E x/edge:cap_bottom/piece:0|side:{3}", 0, 10, 0},
    {"E x/edge:cap_bottom/piece:1|side:{1}", 40, 30, 0},
    {"E x/edge:cap_bottom/piece:1|side:{2}", 20, 40, 0},
    {"E x/edge:cap_bottom/piece:1|side:{3}", 0, 30, 0},
    {"E x/edge:cap_top/piece:0|cap_top/piece:1/chord:0", 20, 35, 4},
    {"E x/edge:cap_top/piece:0|cap_top/piece:1/chord:1", 20, 5, 4},
    {"E x/edge:cap_top/piece:0|side:{0}", 30, 0, 4},
    {"E x/edge:cap_top/piece:0|side:{1}", 40, 20, 4},
    {"E x/edge:cap_top/piece:0|side:{2}", 30, 40, 4},
    {"E x/edge:cap_top/piece:1|side:{0}", 10, 0, 4},
    {"E x/edge:cap_top/piece:1|side:{2}", 10, 40, 4},
    {"E x/edge:cap_top/piece:1|side:{3}", 0, 20, 4},
    {"E x/edge:side:{0}|side:{1}", 40, 0, 2},
    {"E x/edge:side:{0}|side:{3}", 0, 0, 2},
    {"E x/edge:side:{1}|side:{2}", 40, 40, 2},
    {"E x/edge:side:{2}|side:{3}", 0, 40, 2},
    {"E x~hole0/edge:side:{4}|side:{5}", 30, 10, 2},
    {"E x~hole0/edge:side:{4}|side:{7}", 10, 10, 2},
    {"E x~hole0/edge:side:{5}|side:{6}", 30, 30, 2},
    {"E x~hole0/edge:side:{6}|side:{7}", 10, 30, 2},
    {"E x~region1/edge:cap_bottom|side:{8}/chord:0", 18.232233047, 15.732233047, 0},
    {"E x~region1/edge:cap_bottom|side:{8}/chord:1", 15.732233047, 18.232233047, 0},
    {"E x~region1/edge:cap_bottom|side:{8}/chord:2", 15.732233047, 21.767766953, 0},
    {"E x~region1/edge:cap_bottom|side:{8}/chord:3", 18.232233047, 24.267766953, 0},
    {"E x~region1/edge:cap_bottom|side:{8}/chord:4", 21.767766953, 24.267766953, 0},
    {"E x~region1/edge:cap_bottom|side:{8}/chord:5", 24.267766953, 21.767766953, 0},
    {"E x~region1/edge:cap_bottom|side:{8}/chord:6", 24.267766953, 18.232233047, 0},
    {"E x~region1/edge:cap_bottom|side:{8}/chord:7", 21.767766953, 15.732233047, 0},
    {"E x~region1/edge:cap_top|side:{8}/chord:0", 21.767766953, 24.267766953, 4},
    {"E x~region1/edge:cap_top|side:{8}/chord:1", 18.232233047, 24.267766953, 4},
    {"E x~region1/edge:cap_top|side:{8}/chord:2", 15.732233047, 21.767766953, 4},
    {"E x~region1/edge:cap_top|side:{8}/chord:3", 15.732233047, 18.232233047, 4},
    {"E x~region1/edge:cap_top|side:{8}/chord:4", 18.232233047, 15.732233047, 4},
    {"E x~region1/edge:cap_top|side:{8}/chord:5", 21.767766953, 15.732233047, 4},
    {"E x~region1/edge:cap_top|side:{8}/chord:6", 24.267766953, 18.232233047, 4},
    {"E x~region1/edge:cap_top|side:{8}/chord:7", 24.267766953, 21.767766953, 4},
    {"E x~region1/side:{8}/seam:0", 23.5355339059, 23.5355339059, 2},
    {"E x~region1/side:{8}/seam:1", 25, 20, 2},
    {"E x~region1/side:{8}/seam:2", 20, 25, 2},
    {"E x~region1/side:{8}/seam:3", 16.4644660941, 23.5355339059, 2},
    {"E x~region1/side:{8}/seam:4", 15, 20, 2},
    {"E x~region1/side:{8}/seam:5", 16.4644660941, 16.4644660941, 2},
    {"E x~region1/side:{8}/seam:6", 20, 15, 2},
    {"E x~region1/side:{8}/seam:7", 23.5355339059, 16.4644660941, 2},
    {"F x/cap_bottom/piece:0", 18.7878787879, 11.5151515152, 0},
    {"F x/cap_bottom/piece:1", 21.2121212121, 28.4848484848, 0},
    {"F x/cap_top/piece:0", 28.4848484848, 21.2121212121, 4},
    {"F x/cap_top/piece:1", 11.5151515152, 18.7878787879, 4},
    {"F x/side:{0}", 20, 0, 2},
    {"F x/side:{1}", 40, 20, 2},
    {"F x/side:{2}", 20, 40, 2},
    {"F x/side:{3}", 0, 20, 2},
    {"F x~hole0/side:{4}", 20, 10, 2},
    {"F x~hole0/side:{5}", 30, 20, 2},
    {"F x~hole0/side:{6}", 20, 30, 2},
    {"F x~hole0/side:{7}", 10, 20, 2},
    {"F x~region1/cap_bottom", 20, 20, 0},
    {"F x~region1/cap_top", 20, 20, 4},
    {"F x~region1/side:{8}/facet:0", 24.267766953, 21.767766953, 2},
    {"F x~region1/side:{8}/facet:1", 21.767766953, 24.267766953, 2},
    {"F x~region1/side:{8}/facet:2", 18.232233047, 24.267766953, 2},
    {"F x~region1/side:{8}/facet:3", 15.732233047, 21.767766953, 2},
    {"F x~region1/side:{8}/facet:4", 15.732233047, 18.232233047, 2},
    {"F x~region1/side:{8}/facet:5", 18.232233047, 15.732233047, 2},
    {"F x~region1/side:{8}/facet:6", 21.767766953, 15.732233047, 2},
    {"F x~region1/side:{8}/facet:7", 24.267766953, 18.232233047, 2},
};
const Place kObliqueSlot[] = {
    {"E x/edge:cap_bottom|side:{0}", 10, -5, 0},
    {"E x/edge:cap_bottom|side:{1}/chord:0", 21.767766953, -4.26776695297, 0},
    {"E x/edge:cap_bottom|side:{1}/chord:1", 24.267766953, -1.76776695297, 0},
    {"E x/edge:cap_bottom|side:{1}/chord:2", 24.267766953, 1.76776695297, 0},
    {"E x/edge:cap_bottom|side:{1}/chord:3", 21.767766953, 4.26776695297, 0},
    {"E x/edge:cap_bottom|side:{2}", 10, 5, 0},
    {"E x/edge:cap_bottom|side:{3}/chord:0", -1.76776695297, 4.26776695297, 0},
    {"E x/edge:cap_bottom|side:{3}/chord:1", -4.26776695297, 1.76776695297, 0},
    {"E x/edge:cap_bottom|side:{3}/chord:2", -4.26776695297, -1.76776695297, 0},
    {"E x/edge:cap_bottom|side:{3}/chord:3", -1.76776695297, -4.26776695297, 0},
    {"E x/edge:cap_top|side:{0}", 10.8466487815, -5.56443252103, 2.82216260515},
    {"E x/edge:cap_top|side:{1}/chord:0", 22.6144157345, -4.832199474, 2.82216260515},
    {"E x/edge:cap_top|side:{1}/chord:1", 25.1144157345, -2.332199474, 2.82216260515},
    {"E x/edge:cap_top|side:{1}/chord:2", 25.1144157345, 1.20333443194, 2.82216260515},
    {"E x/edge:cap_top|side:{1}/chord:3", 22.6144157345, 3.70333443194, 2.82216260515},
    {"E x/edge:cap_top|side:{2}", 10.8466487815, 4.43556747897, 2.82216260515},
    {"E x/edge:cap_top|side:{3}/chord:0", -0.921118171421, 3.70333443194, 2.82216260515},
    {"E x/edge:cap_top|side:{3}/chord:1", -3.42111817142, 1.20333443194, 2.82216260515},
    {"E x/edge:cap_top|side:{3}/chord:2", -3.42111817142, -2.332199474, 2.82216260515},
    {"E x/edge:cap_top|side:{3}/chord:3", -0.921118171421, -4.832199474, 2.82216260515},
    {"E x/edge:side:{0}|side:{1}", 20.4233243908, -5.28221626052, 1.41108130258},
    {"E x/edge:side:{0}|side:{3}", 0.423324390773, -5.28221626052, 1.41108130258},
    {"E x/edge:side:{1}|side:{2}", 20.4233243908, 4.71778373948, 1.41108130258},
    {"E x/edge:side:{2}|side:{3}", 0.423324390773, 4.71778373948, 1.41108130258},
    {"E x/side:{1}/seam:0", 23.9588582967, -3.81775016645, 1.41108130258},
    {"E x/side:{1}/seam:1", 25.4233243908, -0.282216260515, 1.41108130258},
    {"E x/side:{1}/seam:2", 23.9588582967, 3.25331764542, 1.41108130258},
    {"E x/side:{3}/seam:0", -3.11220951516, 3.25331764542, 1.41108130258},
    {"E x/side:{3}/seam:1", -4.57667560923, -0.282216260515, 1.41108130258},
    {"E x/side:{3}/seam:2", -3.11220951516, -3.81775016645, 1.41108130258},
    {"F x/cap_bottom", 10, 0, 0},
    {"F x/cap_top", 10.8466487815, -0.56443252103, 2.82216260515},
    {"F x/side:{0}", 10.4233243908, -5.28221626052, 1.41108130258},
    {"F x/side:{1}/facet:0", 22.1910913437, -4.54998321348, 1.41108130258},
    {"F x/side:{1}/facet:1", 24.6910913437, -2.04998321348, 1.41108130258},
    {"F x/side:{1}/facet:2", 24.6910913437, 1.48555069245, 1.41108130258},
    {"F x/side:{1}/facet:3", 22.1910913437, 3.98555069245, 1.41108130258},
    {"F x/side:{2}", 10.4233243908, 4.71778373948, 1.41108130258},
    {"F x/side:{3}/facet:0", -1.34444256219, 3.98555069245, 1.41108130258},
    {"F x/side:{3}/facet:1", -3.84444256219, 1.48555069245, 1.41108130258},
    {"F x/side:{3}/facet:2", -3.84444256219, -2.04998321348, 1.41108130258},
    {"F x/side:{3}/facet:3", -1.34444256219, -4.54998321348, 1.41108130258},
};

const Place kTurnedRectangle[] = {
    {"E x/edge:revolved:{0}|revolved:{1}/chord:0", 2.56066017178, 0, -1.06066017178},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:1", 1.06066017178, 0, -2.56066017178},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:2", -1.06066017178, 0, -2.56066017178},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:3", -2.56066017178, 0, -1.06066017178},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:4", -2.56066017178, 0, 1.06066017178},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:5", -1.06066017178, 0, 2.56066017178},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:6", 1.06066017178, 0, 2.56066017178},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:7", 2.56066017178, 0, 1.06066017178},
    {"E x/edge:revolved:{1}|revolved:{2}/chord:0", 2.56066017178, 5, -1.06066017178},
    {"E x/edge:revolved:{1}|revolved:{2}/chord:1", 1.06066017178, 5, -2.56066017178},
    {"E x/edge:revolved:{1}|revolved:{2}/chord:2", -1.06066017178, 5, -2.56066017178},
    {"E x/edge:revolved:{1}|revolved:{2}/chord:3", -2.56066017178, 5, -1.06066017178},
    {"E x/edge:revolved:{1}|revolved:{2}/chord:4", -2.56066017178, 5, 1.06066017178},
    {"E x/edge:revolved:{1}|revolved:{2}/chord:5", -1.06066017178, 5, 2.56066017178},
    {"E x/edge:revolved:{1}|revolved:{2}/chord:6", 1.06066017178, 5, 2.56066017178},
    {"E x/edge:revolved:{1}|revolved:{2}/chord:7", 2.56066017178, 5, 1.06066017178},
    {"E x/revolved:{1}/seam:0", 2.12132034356, 2.5, -2.12132034356},
    {"E x/revolved:{1}/seam:1", 3, 2.5, 0},
    {"E x/revolved:{1}/seam:2", 1.83697019872e-16, 2.5, -3},
    {"E x/revolved:{1}/seam:3", -2.12132034356, 2.5, -2.12132034356},
    {"E x/revolved:{1}/seam:4", -3, 2.5, -3.67394039744e-16},
    {"E x/revolved:{1}/seam:5", -2.12132034356, 2.5, 2.12132034356},
    {"E x/revolved:{1}/seam:6", -5.51091059616e-16, 2.5, 3},
    {"E x/revolved:{1}/seam:7", 2.12132034356, 2.5, 2.12132034356},
    {"F x/revolved:{0}", 3.48909435263e-17, 0, -2.40517170169e-17},
    {"F x/revolved:{1}/facet:0", 2.56066017178, 2.5, -1.06066017178},
    {"F x/revolved:{1}/facet:1", 1.06066017178, 2.5, -2.56066017178},
    {"F x/revolved:{1}/facet:2", -1.06066017178, 2.5, -2.56066017178},
    {"F x/revolved:{1}/facet:3", -2.56066017178, 2.5, -1.06066017178},
    {"F x/revolved:{1}/facet:4", -2.56066017178, 2.5, 1.06066017178},
    {"F x/revolved:{1}/facet:5", -1.06066017178, 2.5, 2.56066017178},
    {"F x/revolved:{1}/facet:6", 1.06066017178, 2.5, 2.56066017178},
    {"F x/revolved:{1}/facet:7", 2.56066017178, 2.5, 1.06066017178},
    {"F x/revolved:{2}", -8.72273588158e-17, 5, 3.48909435263e-17},
};
const Place kTurnedRectangleQuarter[] = {
    {"E x/edge:cap_end|cap_start", 0, 2.5, 0},
    {"E x/edge:cap_end|revolved:{0}", 9.18485099361e-17, 0, -1.5},
    {"E x/edge:cap_end|revolved:{1}", 1.83697019872e-16, 2.5, -3},
    {"E x/edge:cap_end|revolved:{2}", 9.18485099361e-17, 5, -1.5},
    {"E x/edge:cap_start|revolved:{0}", 1.5, 0, 0},
    {"E x/edge:cap_start|revolved:{1}", 3, 2.5, 0},
    {"E x/edge:cap_start|revolved:{2}", 1.5, 5, 0},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:0", 2.56066017178, 0, -1.06066017178},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:1", 1.06066017178, 0, -2.56066017178},
    {"E x/edge:revolved:{1}|revolved:{2}/chord:0", 2.56066017178, 5, -1.06066017178},
    {"E x/edge:revolved:{1}|revolved:{2}/chord:1", 1.06066017178, 5, -2.56066017178},
    {"E x/revolved:{0}/seam:0", 1.06066017178, 0, -1.06066017178},
    {"E x/revolved:{1}/seam:0", 2.12132034356, 2.5, -2.12132034356},
    {"E x/revolved:{2}/seam:0", 1.06066017178, 5, -1.06066017178},
    {"F x/cap_end", 9.18485099361e-17, 2.5, -1.5},
    {"F x/cap_start", 1.5, 2.5, 0},
    {"F x/revolved:{0}/facet:0", 1.70710678119, 0, -0.707106781187},
    {"F x/revolved:{0}/facet:1", 0.707106781187, 0, -1.70710678119},
    {"F x/revolved:{1}/facet:0", 2.56066017178, 2.5, -1.06066017178},
    {"F x/revolved:{1}/facet:1", 1.06066017178, 2.5, -2.56066017178},
    {"F x/revolved:{2}/facet:0", 1.70710678119, 5, -0.707106781187},
    {"F x/revolved:{2}/facet:1", 0.707106781187, 5, -1.70710678119},
};
const Place kTurnedTriangle[] = {
    {"E x/edge:revolved:{1}|revolved:{0}/chord:0", 2.56066017178, 0, -1.06066017178},
    {"E x/edge:revolved:{1}|revolved:{0}/chord:1", 1.06066017178, 0, -2.56066017178},
    {"E x/edge:revolved:{1}|revolved:{0}/chord:2", -1.06066017178, 0, -2.56066017178},
    {"E x/edge:revolved:{1}|revolved:{0}/chord:3", -2.56066017178, 0, -1.06066017178},
    {"E x/edge:revolved:{1}|revolved:{0}/chord:4", -2.56066017178, 0, 1.06066017178},
    {"E x/edge:revolved:{1}|revolved:{0}/chord:5", -1.06066017178, 0, 2.56066017178},
    {"E x/edge:revolved:{1}|revolved:{0}/chord:6", 1.06066017178, 0, 2.56066017178},
    {"E x/edge:revolved:{1}|revolved:{0}/chord:7", 2.56066017178, 0, 1.06066017178},
    {"E x/revolved:{1}/seam:0", 1.06066017178, 2, -1.06066017178},
    {"E x/revolved:{1}/seam:1", 1.5, 2, 0},
    {"E x/revolved:{1}/seam:2", 9.18485099361e-17, 2, -1.5},
    {"E x/revolved:{1}/seam:3", -1.06066017178, 2, -1.06066017178},
    {"E x/revolved:{1}/seam:4", -1.5, 2, -1.83697019872e-16},
    {"E x/revolved:{1}/seam:5", -1.06066017178, 2, 1.06066017178},
    {"E x/revolved:{1}/seam:6", -2.75545529808e-16, 2, 1.5},
    {"E x/revolved:{1}/seam:7", 1.06066017178, 2, 1.06066017178},
    {"F x/revolved:{0}", 3.48909435263e-17, 0, -2.40517170169e-17},
    {"F x/revolved:{1}/facet:0", 1.70710678119, 1.33333333333, -0.707106781187},
    {"F x/revolved:{1}/facet:1", 0.707106781187, 1.33333333333, -1.70710678119},
    {"F x/revolved:{1}/facet:2", -0.707106781187, 1.33333333333, -1.70710678119},
    {"F x/revolved:{1}/facet:3", -1.70710678119, 1.33333333333, -0.707106781187},
    {"F x/revolved:{1}/facet:4", -1.70710678119, 1.33333333333, 0.707106781187},
    {"F x/revolved:{1}/facet:5", -0.707106781187, 1.33333333333, 1.70710678119},
    {"F x/revolved:{1}/facet:6", 0.707106781187, 1.33333333333, 1.70710678119},
    {"F x/revolved:{1}/facet:7", 1.70710678119, 1.33333333333, 0.707106781187},
};
const Place kTurnedSemicircle[] = {
    {"E x/revolved:{0}/seam:0", 1.20710678119, -1.41421356237, -0.5},
    {"E x/revolved:{0}/seam:1", 0.707106781187, -1.70710678119, 0},
    {"E x/revolved:{0}/seam:10", 0.707106781187, 1.70710678119, 0},
    {"E x/revolved:{0}/seam:11", 0.5, -1.41421356237, -1.20710678119},
    {"E x/revolved:{0}/seam:12", -1.4039921706e-16, -1.70710678119, -0.707106781187},
    {"E x/revolved:{0}/seam:13", 1.04530142769e-16, -0.707106781187, -1.70710678119},
    {"E x/revolved:{0}/seam:14", 0.707106781187, -4.89858719659e-16, -1.70710678119},
    {"E x/revolved:{0}/seam:15", 1.04530142769e-16, 0.707106781187, -1.70710678119},
    {"E x/revolved:{0}/seam:16", 0.5, 1.41421356237, -1.20710678119},
    {"E x/revolved:{0}/seam:17", 1.04530142769e-16, 1.70710678119, -0.707106781187},
    {"E x/revolved:{0}/seam:18", -0.5, -1.41421356237, -1.20710678119},
    {"E x/revolved:{0}/seam:19", -0.5, -1.70710678119, -0.5},
    {"E x/revolved:{0}/seam:2", 0.5, -1.70710678119, -0.5},
    {"E x/revolved:{0}/seam:20", -1.20710678119, -0.707106781187, -1.20710678119},
    {"E x/revolved:{0}/seam:21", -0.707106781187, -4.89858719659e-16, -1.70710678119},
    {"E x/revolved:{0}/seam:22", -1.20710678119, 0.707106781187, -1.20710678119},
    {"E x/revolved:{0}/seam:23", -0.5, 1.41421356237, -1.20710678119},
    {"E x/revolved:{0}/seam:24", -0.5, 1.70710678119, -0.5},
    {"E x/revolved:{0}/seam:25", -1.20710678119, -1.41421356237, -0.5},
    {"E x/revolved:{0}/seam:26", -0.707106781187, -1.70710678119, -8.65956056235e-17},
    {"E x/revolved:{0}/seam:27", -1.70710678119, -0.707106781187, -2.09060285538e-16},
    {"E x/revolved:{0}/seam:28", -1.70710678119, -4.89858719659e-16, -0.707106781187},
    {"E x/revolved:{0}/seam:29", -1.70710678119, 0.707106781187, -2.09060285538e-16},
    {"E x/revolved:{0}/seam:3", 1.20710678119, -0.707106781187, -1.20710678119},
    {"E x/revolved:{0}/seam:30", -1.20710678119, 1.41421356237, -0.5},
    {"E x/revolved:{0}/seam:31", -0.707106781187, 1.70710678119, -8.65956056235e-17},
    {"E x/revolved:{0}/seam:32", -1.20710678119, -1.41421356237, 0.5},
    {"E x/revolved:{0}/seam:33", -0.5, -1.70710678119, 0.5},
    {"E x/revolved:{0}/seam:34", -1.20710678119, -0.707106781187, 1.20710678119},
    {"E x/revolved:{0}/seam:35", -1.70710678119, -4.89858719659e-16, 0.707106781187},
    {"E x/revolved:{0}/seam:36", -1.20710678119, 0.707106781187, 1.20710678119},
    {"E x/revolved:{0}/seam:37", -1.20710678119, 1.41421356237, 0.5},
    {"E x/revolved:{0}/seam:38", -0.5, 1.70710678119, 0.5},
    {"E x/revolved:{0}/seam:39", -0.5, -1.41421356237, 1.20710678119},
    {"E x/revolved:{0}/seam:4", 1.70710678119, -4.89858719659e-16, -0.707106781187},
    {"E x/revolved:{0}/seam:40", -3.13590428307e-16, -1.70710678119, 0.707106781187},
    {"E x/revolved:{0}/seam:41", -3.13590428307e-16, -0.707106781187, 1.70710678119},
    {"E x/revolved:{0}/seam:42", -0.707106781187, -4.89858719659e-16, 1.70710678119},
    {"E x/revolved:{0}/seam:43", -3.13590428307e-16, 0.707106781187, 1.70710678119},
    {"E x/revolved:{0}/seam:44", -0.5, 1.41421356237, 1.20710678119},
    {"E x/revolved:{0}/seam:45", -6.8661068478e-17, 1.70710678119, 0.707106781187},
    {"E x/revolved:{0}/seam:46", 0.5, -1.41421356237, 1.20710678119},
    {"E x/revolved:{0}/seam:47", 0.5, -1.70710678119, 0.5},
    {"E x/revolved:{0}/seam:48", 1.20710678119, -0.707106781187, 1.20710678119},
    {"E x/revolved:{0}/seam:49", 0.707106781187, -4.89858719659e-16, 1.70710678119},
    {"E x/revolved:{0}/seam:5", 1.70710678119, -0.707106781187, 0},
    {"E x/revolved:{0}/seam:50", 1.20710678119, 0.707106781187, 1.20710678119},
    {"E x/revolved:{0}/seam:51", 0.5, 1.41421356237, 1.20710678119},
    {"E x/revolved:{0}/seam:52", 0.5, 1.70710678119, 0.5},
    {"E x/revolved:{0}/seam:53", 1.20710678119, -1.41421356237, 0.5},
    {"E x/revolved:{0}/seam:54", 1.70710678119, -4.89858719659e-16, 0.707106781187},
    {"E x/revolved:{0}/seam:55", 1.20710678119, 1.41421356237, 0.5},
    {"E x/revolved:{0}/seam:6", 1.20710678119, 0.707106781187, -1.20710678119},
    {"E x/revolved:{0}/seam:7", 1.20710678119, 1.41421356237, -0.5},
    {"E x/revolved:{0}/seam:8", 1.70710678119, 0.707106781187, 0},
    {"E x/revolved:{0}/seam:9", 0.5, 1.70710678119, -0.5},
    {"F x/revolved:{0}/facet:0.0", 0.804737854124, -1.60947570825, -0.333333333333},
    {"F x/revolved:{0}/facet:0.1", 0.333333333333, -1.60947570825, -0.804737854124},
    {"F x/revolved:{0}/facet:0.2", -0.333333333333, -1.60947570825, -0.804737854124},
    {"F x/revolved:{0}/facet:0.3", -0.804737854124, -1.60947570825, -0.333333333333},
    {"F x/revolved:{0}/facet:0.4", -0.804737854124, -1.60947570825, 0.333333333333},
    {"F x/revolved:{0}/facet:0.5", -0.333333333333, -1.60947570825, 0.804737854124},
    {"F x/revolved:{0}/facet:0.6", 0.333333333333, -1.60947570825, 0.804737854124},
    {"F x/revolved:{0}/facet:0.7", 0.804737854124, -1.60947570825, 0.333333333333},
    {"F x/revolved:{0}/facet:1.0", 1.47140452079, -0.666666666667, -0.609475708249},
    {"F x/revolved:{0}/facet:1.1", 0.609475708249, -0.666666666667, -1.47140452079},
    {"F x/revolved:{0}/facet:1.2", -0.609475708249, -0.666666666667, -1.47140452079},
    {"F x/revolved:{0}/facet:1.3", -1.47140452079, -0.666666666667, -0.609475708249},
    {"F x/revolved:{0}/facet:1.4", -1.47140452079, -0.666666666667, 0.609475708249},
    {"F x/revolved:{0}/facet:1.5", -0.609475708249, -0.666666666667, 1.47140452079},
    {"F x/revolved:{0}/facet:1.6", 0.609475708249, -0.666666666667, 1.47140452079},
    {"F x/revolved:{0}/facet:1.7", 1.47140452079, -0.666666666667, 0.609475708249},
    {"F x/revolved:{0}/facet:2.0", 1.47140452079, 0.666666666667, -0.609475708249},
    {"F x/revolved:{0}/facet:2.1", 0.609475708249, 0.666666666667, -1.47140452079},
    {"F x/revolved:{0}/facet:2.2", -0.609475708249, 0.666666666667, -1.47140452079},
    {"F x/revolved:{0}/facet:2.3", -1.47140452079, 0.666666666667, -0.609475708249},
    {"F x/revolved:{0}/facet:2.4", -1.47140452079, 0.666666666667, 0.609475708249},
    {"F x/revolved:{0}/facet:2.5", -0.609475708249, 0.666666666667, 1.47140452079},
    {"F x/revolved:{0}/facet:2.6", 0.609475708249, 0.666666666667, 1.47140452079},
    {"F x/revolved:{0}/facet:2.7", 1.47140452079, 0.666666666667, 0.609475708249},
    {"F x/revolved:{0}/facet:3.0", 0.804737854124, 1.60947570825, -0.333333333333},
    {"F x/revolved:{0}/facet:3.1", 0.333333333333, 1.60947570825, -0.804737854124},
    {"F x/revolved:{0}/facet:3.2", -0.333333333333, 1.60947570825, -0.804737854124},
    {"F x/revolved:{0}/facet:3.3", -0.804737854124, 1.60947570825, -0.333333333333},
    {"F x/revolved:{0}/facet:3.4", -0.804737854124, 1.60947570825, 0.333333333333},
    {"F x/revolved:{0}/facet:3.5", -0.333333333333, 1.60947570825, 0.804737854124},
    {"F x/revolved:{0}/facet:3.6", 0.333333333333, 1.60947570825, 0.804737854124},
    {"F x/revolved:{0}/facet:3.7", 0.804737854124, 1.60947570825, 0.333333333333},
};
const Place kTurnedSemicircleQuarter[] = {
    {"E x/edge:cap_end|cap_start", -1.22464679915e-16, 0, 0},
    {"E x/edge:cap_end|revolved:{0}/chord:0", -1.4039921706e-16, -1.70710678119, -0.707106781187},
    {"E x/edge:cap_end|revolved:{0}/chord:1", 1.04530142769e-16, -0.707106781187, -1.70710678119},
    {"E x/edge:cap_end|revolved:{0}/chord:2", 1.04530142769e-16, 0.707106781187, -1.70710678119},
    {"E x/edge:cap_end|revolved:{0}/chord:3", 1.04530142769e-16, 1.70710678119, -0.707106781187},
    {"E x/edge:cap_start|revolved:{0}/chord:0", 0.707106781187, -1.70710678119, 0},
    {"E x/edge:cap_start|revolved:{0}/chord:1", 1.70710678119, -0.707106781187, 0},
    {"E x/edge:cap_start|revolved:{0}/chord:2", 1.70710678119, 0.707106781187, 0},
    {"E x/edge:cap_start|revolved:{0}/chord:3", 0.707106781187, 1.70710678119, 0},
    {"E x/revolved:{0}/seam:0", 1.20710678119, -1.41421356237, -0.5},
    {"E x/revolved:{0}/seam:1", 0.5, -1.70710678119, -0.5},
    {"E x/revolved:{0}/seam:2", 1.20710678119, -0.707106781187, -1.20710678119},
    {"E x/revolved:{0}/seam:3", 1.70710678119, -4.89858719659e-16, -0.707106781187},
    {"E x/revolved:{0}/seam:4", 1.20710678119, 0.707106781187, -1.20710678119},
    {"E x/revolved:{0}/seam:5", 1.20710678119, 1.41421356237, -0.5},
    {"E x/revolved:{0}/seam:6", 0.5, 1.70710678119, -0.5},
    {"E x/revolved:{0}/seam:7", 0.5, -1.41421356237, -1.20710678119},
    {"E x/revolved:{0}/seam:8", 0.707106781187, -4.89858719659e-16, -1.70710678119},
    {"E x/revolved:{0}/seam:9", 0.5, 1.41421356237, -1.20710678119},
    {"F x/cap_end", 2.88652018745e-17, -7.85046229342e-17, -0.804737854124},
    {"F x/cap_start", 0.804737854124, -1.57009245868e-16, 0},
    {"F x/revolved:{0}/facet:0.0", 0.804737854124, -1.60947570825, -0.333333333333},
    {"F x/revolved:{0}/facet:0.1", 0.333333333333, -1.60947570825, -0.804737854124},
    {"F x/revolved:{0}/facet:1.0", 1.47140452079, -0.666666666667, -0.609475708249},
    {"F x/revolved:{0}/facet:1.1", 0.609475708249, -0.666666666667, -1.47140452079},
    {"F x/revolved:{0}/facet:2.0", 1.47140452079, 0.666666666667, -0.609475708249},
    {"F x/revolved:{0}/facet:2.1", 0.609475708249, 0.666666666667, -1.47140452079},
    {"F x/revolved:{0}/facet:3.0", 0.804737854124, 1.60947570825, -0.333333333333},
    {"F x/revolved:{0}/facet:3.1", 0.333333333333, 1.60947570825, -0.804737854124},
};
const Place kTurnedTorus[] = {
    {"E x/revolved:{0}/seam:0", 4.13908729653, 0.353553390593, -4.13908729653},
    {"E x/revolved:{0}/seam:1", 4.87132034356, 0.707106781187, -2.01776695297},
    {"E x/revolved:{0}/seam:10", 2.93198051534, 0.353553390593, -2.93198051534},
    {"E x/revolved:{0}/seam:100", -1.76776695297, -1, 4.26776695297},
    {"E x/revolved:{0}/seam:101", -9.83431803578e-16, -0.853553390593, 5.35355339059},
    {"E x/revolved:{0}/seam:102", -2.01776695297, -0.707106781187, 4.87132034356},
    {"E x/revolved:{0}/seam:103", -1.07528031351e-15, -0.353553390593, 5.85355339059},
    {"E x/revolved:{0}/seam:104", 4.13908729653, 0.353553390593, 4.13908729653},
    {"E x/revolved:{0}/seam:105", 2.01776695297, 0.707106781187, 4.87132034356},
    {"E x/revolved:{0}/seam:106", 2.12132034356, 0, 5.12132034356},
    {"E x/revolved:{0}/seam:107", 3.78553390593, 0.853553390593, 3.78553390593},
    {"E x/revolved:{0}/seam:108", 1.76776695297, 1, 4.26776695297},
    {"E x/revolved:{0}/seam:109", 3.28553390593, 0.853553390593, 3.28553390593},
    {"E x/revolved:{0}/seam:11", 3.41421356237, 1.22464679915e-16, -1.41421356237},
    {"E x/revolved:{0}/seam:110", 1.51776695297, 0.707106781187, 3.66421356237},
    {"E x/revolved:{0}/seam:111", 2.93198051534, 0.353553390593, 2.93198051534},
    {"E x/revolved:{0}/seam:112", 1.41421356237, 1.22464679915e-16, 3.41421356237},
    {"E x/revolved:{0}/seam:113", 2.93198051534, -0.353553390593, 2.93198051534},
    {"E x/revolved:{0}/seam:114", 1.51776695297, -0.707106781187, 3.66421356237},
    {"E x/revolved:{0}/seam:115", 3.28553390593, -0.853553390593, 3.28553390593},
    {"E x/revolved:{0}/seam:116", 1.76776695297, -1, 4.26776695297},
    {"E x/revolved:{0}/seam:117", 3.78553390593, -0.853553390593, 3.78553390593},
    {"E x/revolved:{0}/seam:118", 2.01776695297, -0.707106781187, 4.87132034356},
    {"E x/revolved:{0}/seam:119", 4.13908729653, -0.353553390593, 4.13908729653},
    {"E x/revolved:{0}/seam:12", 4.14644660941, 0.353553390593, 0},
    {"E x/revolved:{0}/seam:120", 4.87132034356, 0.707106781187, 2.01776695297},
    {"E x/revolved:{0}/seam:121", 5.12132034356, 0, 2.12132034356},
    {"E x/revolved:{0}/seam:122", 4.26776695297, 1, 1.76776695297},
    {"E x/revolved:{0}/seam:123", 3.66421356237, 0.707106781187, 1.51776695297},
    {"E x/revolved:{0}/seam:124", 3.41421356237, 1.22464679915e-16, 1.41421356237},
    {"E x/revolved:{0}/seam:125", 3.66421356237, -0.707106781187, 1.51776695297},
    {"E x/revolved:{0}/seam:126", 4.26776695297, -1, 1.76776695297},
    {"E x/revolved:{0}/seam:127", 4.87132034356, -0.707106781187, 2.01776695297},
    {"E x/revolved:{0}/seam:13", 2.93198051534, -0.353553390593, -2.93198051534},
    {"E x/revolved:{0}/seam:14", 3.66421356237, -0.707106781187, -1.51776695297},
    {"E x/revolved:{0}/seam:15", 4.14644660941, -0.353553390593, 0},
    {"E x/revolved:{0}/seam:16", 3.28553390593, -0.853553390593, -3.28553390593},
    {"E x/revolved:{0}/seam:17", 4.26776695297, -1, -1.76776695297},
    {"E x/revolved:{0}/seam:18", 4.64644660941, -0.853553390593, 0},
    {"E x/revolved:{0}/seam:19", 3.78553390593, -0.853553390593, -3.78553390593},
    {"E x/revolved:{0}/seam:2", 5.85355339059, 0.353553390593, 0},
    {"E x/revolved:{0}/seam:20", 4.87132034356, -0.707106781187, -2.01776695297},
    {"E x/revolved:{0}/seam:21", 5.35355339059, -0.853553390593, 0},
    {"E x/revolved:{0}/seam:22", 4.13908729653, -0.353553390593, -4.13908729653},
    {"E x/revolved:{0}/seam:23", 5.85355339059, -0.353553390593, 0},
    {"E x/revolved:{0}/seam:24", 3.58426771171e-16, 0.353553390593, -5.85355339059},
    {"E x/revolved:{0}/seam:25", 2.01776695297, 0.707106781187, -4.87132034356},
    {"E x/revolved:{0}/seam:26", 2.12132034356, 0, -5.12132034356},
    {"E x/revolved:{0}/seam:27", 3.27810601193e-16, 0.853553390593, -5.35355339059},
    {"E x/revolved:{0}/seam:28", 1.76776695297, 1, -4.26776695297},
    {"E x/revolved:{0}/seam:29", 2.84512798381e-16, 0.853553390593, -4.64644660941},
    {"E x/revolved:{0}/seam:3", 5.12132034356, 0, -2.12132034356},
    {"E x/revolved:{0}/seam:30", 1.51776695297, 0.707106781187, -3.66421356237},
    {"E x/revolved:{0}/seam:31", 2.53896628402e-16, 0.353553390593, -4.14644660941},
    {"E x/revolved:{0}/seam:32", 1.41421356237, 1.22464679915e-16, -3.41421356237},
    {"E x/revolved:{0}/seam:33", 2.53896628402e-16, -0.353553390593, -4.14644660941},
    {"E x/revolved:{0}/seam:34", 1.51776695297, -0.707106781187, -3.66421356237},
    {"E x/revolved:{0}/seam:35", 2.84512798381e-16, -0.853553390593, -4.64644660941},
    {"E x/revolved:{0}/seam:36", 1.76776695297, -1, -4.26776695297},
    {"E x/revolved:{0}/seam:37", 3.27810601193e-16, -0.853553390593, -5.35355339059},
    {"E x/revolved:{0}/seam:38", 2.01776695297, -0.707106781187, -4.87132034356},
    {"E x/revolved:{0}/seam:39", 3.58426771171e-16, -0.353553390593, -5.85355339059},
    {"E x/revolved:{0}/seam:4", 3.78553390593, 0.853553390593, -3.78553390593},
    {"E x/revolved:{0}/seam:40", -4.13908729653, 0.353553390593, -4.13908729653},
    {"E x/revolved:{0}/seam:41", -2.01776695297, 0.707106781187, -4.87132034356},
    {"E x/revolved:{0}/seam:42", -2.12132034356, 0, -5.12132034356},
    {"E x/revolved:{0}/seam:43", -3.78553390593, 0.853553390593, -3.78553390593},
    {"E x/revolved:{0}/seam:44", -1.76776695297, 1, -4.26776695297},
    {"E x/revolved:{0}/seam:45", -3.28553390593, 0.853553390593, -3.28553390593},
    {"E x/revolved:{0}/seam:46", -1.51776695297, 0.707106781187, -3.66421356237},
    {"E x/revolved:{0}/seam:47", -2.93198051534, 0.353553390593, -2.93198051534},
    {"E x/revolved:{0}/seam:48", -1.41421356237, 1.22464679915e-16, -3.41421356237},
    {"E x/revolved:{0}/seam:49", -2.93198051534, -0.353553390593, -2.93198051534},
    {"E x/revolved:{0}/seam:5", 4.26776695297, 1, -1.76776695297},
    {"E x/revolved:{0}/seam:50", -1.51776695297, -0.707106781187, -3.66421356237},
    {"E x/revolved:{0}/seam:51", -3.28553390593, -0.853553390593, -3.28553390593},
    {"E x/revolved:{0}/seam:52", -1.76776695297, -1, -4.26776695297},
    {"E x/revolved:{0}/seam:53", -3.78553390593, -0.853553390593, -3.78553390593},
    {"E x/revolved:{0}/seam:54", -2.01776695297, -0.707106781187, -4.87132034356},
    {"E x/revolved:{0}/seam:55", -4.13908729653, -0.353553390593, -4.13908729653},
    {"E x/revolved:{0}/seam:56", -5.85355339059, 0.353553390593, -7.16853542343e-16},
    {"E x/revolved:{0}/seam:57", -4.87132034356, 0.707106781187, -2.01776695297},
    {"E x/revolved:{0}/seam:58", -5.12132034356, 0, -2.12132034356},
    {"E x/revolved:{0}/seam:59", -5.35355339059, 0.853553390593, -6.55621202385e-16},
    {"E x/revolved:{0}/seam:6", 5.35355339059, 0.853553390593, 0},
    {"E x/revolved:{0}/seam:60", -4.26776695297, 1, -1.76776695297},
    {"E x/revolved:{0}/seam:61", -4.64644660941, 0.853553390593, -5.69025596762e-16},
    {"E x/revolved:{0}/seam:62", -3.66421356237, 0.707106781187, -1.51776695297},
    {"E x/revolved:{0}/seam:63", -4.14644660941, 0.353553390593, -5.07793256805e-16},
    {"E x/revolved:{0}/seam:64", -3.41421356237, 1.22464679915e-16, -1.41421356237},
    {"E x/revolved:{0}/seam:65", -4.14644660941, -0.353553390593, -5.07793256805e-16},
    {"E x/revolved:{0}/seam:66", -3.66421356237, -0.707106781187, -1.51776695297},
    {"E x/revolved:{0}/seam:67", -4.64644660941, -0.853553390593, -5.69025596762e-16},
    {"E x/revolved:{0}/seam:68", -4.26776695297, -1, -1.76776695297},
    {"E x/revolved:{0}/seam:69", -5.35355339059, -0.853553390593, -6.55621202385e-16},
    {"E x/revolved:{0}/seam:7", 3.28553390593, 0.853553390593, -3.28553390593},
    {"E x/revolved:{0}/seam:70", -4.87132034356, -0.707106781187, -2.01776695297},
    {"E x/revolved:{0}/seam:71", -5.85355339059, -0.353553390593, -7.16853542343e-16},
    {"E x/revolved:{0}/seam:72", -4.13908729653, 0.353553390593, 4.13908729653},
    {"E x/revolved:{0}/seam:73", -4.87132034356, 0.707106781187, 2.01776695297},
    {"E x/revolved:{0}/seam:74", -5.12132034356, 0, 2.12132034356},
    {"E x/revolved:{0}/seam:75", -3.78553390593, 0.853553390593, 3.78553390593},
    {"E x/revolved:{0}/seam:76", -4.26776695297, 1, 1.76776695297},
    {"E x/revolved:{0}/seam:77", -3.28553390593, 0.853553390593, 3.28553390593},
    {"E x/revolved:{0}/seam:78", -3.66421356237, 0.707106781187, 1.51776695297},
    {"E x/revolved:{0}/seam:79", -2.93198051534, 0.353553390593, 2.93198051534},
    {"E x/revolved:{0}/seam:8", 3.66421356237, 0.707106781187, -1.51776695297},
    {"E x/revolved:{0}/seam:80", -3.41421356237, 1.22464679915e-16, 1.41421356237},
    {"E x/revolved:{0}/seam:81", -2.93198051534, -0.353553390593, 2.93198051534},
    {"E x/revolved:{0}/seam:82", -3.66421356237, -0.707106781187, 1.51776695297},
    {"E x/revolved:{0}/seam:83", -3.28553390593, -0.853553390593, 3.28553390593},
    {"E x/revolved:{0}/seam:84", -4.26776695297, -1, 1.76776695297},
    {"E x/revolved:{0}/seam:85", -3.78553390593, -0.853553390593, 3.78553390593},
    {"E x/revolved:{0}/seam:86", -4.87132034356, -0.707106781187, 2.01776695297},
    {"E x/revolved:{0}/seam:87", -4.13908729653, -0.353553390593, 4.13908729653},
    {"E x/revolved:{0}/seam:88", -1.07528031351e-15, 0.353553390593, 5.85355339059},
    {"E x/revolved:{0}/seam:89", -2.01776695297, 0.707106781187, 4.87132034356},
    {"E x/revolved:{0}/seam:9", 4.64644660941, 0.853553390593, 0},
    {"E x/revolved:{0}/seam:90", -2.12132034356, 0, 5.12132034356},
    {"E x/revolved:{0}/seam:91", -9.83431803578e-16, 0.853553390593, 5.35355339059},
    {"E x/revolved:{0}/seam:92", -1.76776695297, 1, 4.26776695297},
    {"E x/revolved:{0}/seam:93", -8.53538395143e-16, 0.853553390593, 4.64644660941},
    {"E x/revolved:{0}/seam:94", -1.51776695297, 0.707106781187, 3.66421356237},
    {"E x/revolved:{0}/seam:95", -7.61689885207e-16, 0.353553390593, 4.14644660941},
    {"E x/revolved:{0}/seam:96", -1.41421356237, 1.22464679915e-16, 3.41421356237},
    {"E x/revolved:{0}/seam:97", -7.61689885207e-16, -0.353553390593, 4.14644660941},
    {"E x/revolved:{0}/seam:98", -1.51776695297, -0.707106781187, 3.66421356237},
    {"E x/revolved:{0}/seam:99", -8.53538395143e-16, -0.853553390593, 4.64644660941},
    {"F x/revolved:{0}/facet:0.0", 4.99736277739, 0.350604942483, -2.06997543849},
    {"F x/revolved:{0}/facet:0.1", 2.06997543849, 0.350604942483, -4.99736277739},
    {"F x/revolved:{0}/facet:0.2", -2.06997543849, 0.350604942483, -4.99736277739},
    {"F x/revolved:{0}/facet:0.3", -4.99736277739, 0.350604942483, -2.06997543849},
    {"F x/revolved:{0}/facet:0.4", -4.99736277739, 0.350604942483, 2.06997543849},
    {"F x/revolved:{0}/facet:0.5", -2.06997543849, 0.350604942483, 4.99736277739},
    {"F x/revolved:{0}/facet:0.6", 2.06997543849, 0.350604942483, 4.99736277739},
    {"F x/revolved:{0}/facet:0.7", 4.99736277739, 0.350604942483, 2.06997543849},
    {"F x/revolved:{0}/facet:1.0", 4.57618684802, 0.850329569484, -1.89551865641},
    {"F x/revolved:{0}/facet:1.1", 1.89551865641, 0.850329569484, -4.57618684802},
    {"F x/revolved:{0}/facet:1.2", -1.89551865641, 0.850329569484, -4.57618684802},
    {"F x/revolved:{0}/facet:1.3", -4.57618684802, 0.850329569484, -1.89551865641},
    {"F x/revolved:{0}/facet:1.4", -4.57618684802, 0.850329569484, 1.89551865641},
    {"F x/revolved:{0}/facet:1.5", -1.89551865641, 0.850329569484, 4.57618684802},
    {"F x/revolved:{0}/facet:1.6", 1.89551865641, 0.850329569484, 4.57618684802},
    {"F x/revolved:{0}/facet:1.7", 4.57618684802, 0.850329569484, 1.89551865641},
    {"F x/revolved:{0}/facet:2.0", 3.97364443463, 0.85726782011, -1.64593741687},
    {"F x/revolved:{0}/facet:2.1", 1.64593741687, 0.85726782011, -3.97364443463},
    {"F x/revolved:{0}/facet:2.2", -1.64593741687, 0.85726782011, -3.97364443463},
    {"F x/revolved:{0}/facet:2.3", -3.97364443463, 0.85726782011, -1.64593741687},
    {"F x/revolved:{0}/facet:2.4", -3.97364443463, 0.85726782011, 1.64593741687},
    {"F x/revolved:{0}/facet:2.5", -1.64593741687, 0.85726782011, 3.97364443463},
    {"F x/revolved:{0}/facet:2.6", 1.64593741687, 0.85726782011, 3.97364443463},
    {"F x/revolved:{0}/facet:2.7", 3.97364443463, 0.85726782011, 1.64593741687},
    {"F x/revolved:{0}/facet:3.0", 3.5406851699, 0.357715725252, -1.46659981747},
    {"F x/revolved:{0}/facet:3.1", 1.46659981747, 0.357715725252, -3.5406851699},
    {"F x/revolved:{0}/facet:3.2", -1.46659981747, 0.357715725252, -3.5406851699},
    {"F x/revolved:{0}/facet:3.3", -3.5406851699, 0.357715725252, -1.46659981747},
    {"F x/revolved:{0}/facet:3.4", -3.5406851699, 0.357715725252, 1.46659981747},
    {"F x/revolved:{0}/facet:3.5", -1.46659981747, 0.357715725252, 3.5406851699},
    {"F x/revolved:{0}/facet:3.6", 1.46659981747, 0.357715725252, 3.5406851699},
    {"F x/revolved:{0}/facet:3.7", 3.5406851699, 0.357715725252, 1.46659981747},
    {"F x/revolved:{0}/facet:4.0", 3.5406851699, -0.357715725252, -1.46659981747},
    {"F x/revolved:{0}/facet:4.1", 1.46659981747, -0.357715725252, -3.5406851699},
    {"F x/revolved:{0}/facet:4.2", -1.46659981747, -0.357715725252, -3.5406851699},
    {"F x/revolved:{0}/facet:4.3", -3.5406851699, -0.357715725252, -1.46659981747},
    {"F x/revolved:{0}/facet:4.4", -3.5406851699, -0.357715725252, 1.46659981747},
    {"F x/revolved:{0}/facet:4.5", -1.46659981747, -0.357715725252, 3.5406851699},
    {"F x/revolved:{0}/facet:4.6", 1.46659981747, -0.357715725252, 3.5406851699},
    {"F x/revolved:{0}/facet:4.7", 3.5406851699, -0.357715725252, 1.46659981747},
    {"F x/revolved:{0}/facet:5.0", 3.97364443463, -0.85726782011, -1.64593741687},
    {"F x/revolved:{0}/facet:5.1", 1.64593741687, -0.85726782011, -3.97364443463},
    {"F x/revolved:{0}/facet:5.2", -1.64593741687, -0.85726782011, -3.97364443463},
    {"F x/revolved:{0}/facet:5.3", -3.97364443463, -0.85726782011, -1.64593741687},
    {"F x/revolved:{0}/facet:5.4", -3.97364443463, -0.85726782011, 1.64593741687},
    {"F x/revolved:{0}/facet:5.5", -1.64593741687, -0.85726782011, 3.97364443463},
    {"F x/revolved:{0}/facet:5.6", 1.64593741687, -0.85726782011, 3.97364443463},
    {"F x/revolved:{0}/facet:5.7", 3.97364443463, -0.85726782011, 1.64593741687},
    {"F x/revolved:{0}/facet:6.0", 4.57618684802, -0.850329569484, -1.89551865641},
    {"F x/revolved:{0}/facet:6.1", 1.89551865641, -0.850329569484, -4.57618684802},
    {"F x/revolved:{0}/facet:6.2", -1.89551865641, -0.850329569484, -4.57618684802},
    {"F x/revolved:{0}/facet:6.3", -4.57618684802, -0.850329569484, -1.89551865641},
    {"F x/revolved:{0}/facet:6.4", -4.57618684802, -0.850329569484, 1.89551865641},
    {"F x/revolved:{0}/facet:6.5", -1.89551865641, -0.850329569484, 4.57618684802},
    {"F x/revolved:{0}/facet:6.6", 1.89551865641, -0.850329569484, 4.57618684802},
    {"F x/revolved:{0}/facet:6.7", 4.57618684802, -0.850329569484, 1.89551865641},
    {"F x/revolved:{0}/facet:7.0", 4.99736277739, -0.350604942483, -2.06997543849},
    {"F x/revolved:{0}/facet:7.1", 2.06997543849, -0.350604942483, -4.99736277739},
    {"F x/revolved:{0}/facet:7.2", -2.06997543849, -0.350604942483, -4.99736277739},
    {"F x/revolved:{0}/facet:7.3", -4.99736277739, -0.350604942483, -2.06997543849},
    {"F x/revolved:{0}/facet:7.4", -4.99736277739, -0.350604942483, 2.06997543849},
    {"F x/revolved:{0}/facet:7.5", -2.06997543849, -0.350604942483, 4.99736277739},
    {"F x/revolved:{0}/facet:7.6", 2.06997543849, -0.350604942483, 4.99736277739},
    {"F x/revolved:{0}/facet:7.7", 4.99736277739, -0.350604942483, 2.06997543849},
};
const Place kTurnedTorusQuarter[] = {
    {"E x/edge:cap_end|revolved:{0}/chord:0", 3.58426771171e-16, 0.353553390593, -5.85355339059},
    {"E x/edge:cap_end|revolved:{0}/chord:1", 3.27810601193e-16, 0.853553390593, -5.35355339059},
    {"E x/edge:cap_end|revolved:{0}/chord:2", 2.84512798381e-16, 0.853553390593, -4.64644660941},
    {"E x/edge:cap_end|revolved:{0}/chord:3", 2.53896628402e-16, 0.353553390593, -4.14644660941},
    {"E x/edge:cap_end|revolved:{0}/chord:4", 2.53896628402e-16, -0.353553390593, -4.14644660941},
    {"E x/edge:cap_end|revolved:{0}/chord:5", 2.84512798381e-16, -0.853553390593, -4.64644660941},
    {"E x/edge:cap_end|revolved:{0}/chord:6", 3.27810601193e-16, -0.853553390593, -5.35355339059},
    {"E x/edge:cap_end|revolved:{0}/chord:7", 3.58426771171e-16, -0.353553390593, -5.85355339059},
    {"E x/edge:cap_start|revolved:{0}/chord:0", 5.85355339059, 0.353553390593, 0},
    {"E x/edge:cap_start|revolved:{0}/chord:1", 5.35355339059, 0.853553390593, 0},
    {"E x/edge:cap_start|revolved:{0}/chord:2", 4.64644660941, 0.853553390593, 0},
    {"E x/edge:cap_start|revolved:{0}/chord:3", 4.14644660941, 0.353553390593, 0},
    {"E x/edge:cap_start|revolved:{0}/chord:4", 4.14644660941, -0.353553390593, 0},
    {"E x/edge:cap_start|revolved:{0}/chord:5", 4.64644660941, -0.853553390593, 0},
    {"E x/edge:cap_start|revolved:{0}/chord:6", 5.35355339059, -0.853553390593, 0},
    {"E x/edge:cap_start|revolved:{0}/chord:7", 5.85355339059, -0.353553390593, 0},
    {"E x/revolved:{0}/seam:0", 4.13908729653, 0.353553390593, -4.13908729653},
    {"E x/revolved:{0}/seam:1", 4.87132034356, 0.707106781187, -2.01776695297},
    {"E x/revolved:{0}/seam:10", 3.66421356237, -0.707106781187, -1.51776695297},
    {"E x/revolved:{0}/seam:11", 3.28553390593, -0.853553390593, -3.28553390593},
    {"E x/revolved:{0}/seam:12", 4.26776695297, -1, -1.76776695297},
    {"E x/revolved:{0}/seam:13", 3.78553390593, -0.853553390593, -3.78553390593},
    {"E x/revolved:{0}/seam:14", 4.87132034356, -0.707106781187, -2.01776695297},
    {"E x/revolved:{0}/seam:15", 4.13908729653, -0.353553390593, -4.13908729653},
    {"E x/revolved:{0}/seam:16", 2.01776695297, 0.707106781187, -4.87132034356},
    {"E x/revolved:{0}/seam:17", 2.12132034356, 0, -5.12132034356},
    {"E x/revolved:{0}/seam:18", 1.76776695297, 1, -4.26776695297},
    {"E x/revolved:{0}/seam:19", 1.51776695297, 0.707106781187, -3.66421356237},
    {"E x/revolved:{0}/seam:2", 5.12132034356, 0, -2.12132034356},
    {"E x/revolved:{0}/seam:20", 1.41421356237, 1.22464679915e-16, -3.41421356237},
    {"E x/revolved:{0}/seam:21", 1.51776695297, -0.707106781187, -3.66421356237},
    {"E x/revolved:{0}/seam:22", 1.76776695297, -1, -4.26776695297},
    {"E x/revolved:{0}/seam:23", 2.01776695297, -0.707106781187, -4.87132034356},
    {"E x/revolved:{0}/seam:3", 3.78553390593, 0.853553390593, -3.78553390593},
    {"E x/revolved:{0}/seam:4", 4.26776695297, 1, -1.76776695297},
    {"E x/revolved:{0}/seam:5", 3.28553390593, 0.853553390593, -3.28553390593},
    {"E x/revolved:{0}/seam:6", 3.66421356237, 0.707106781187, -1.51776695297},
    {"E x/revolved:{0}/seam:7", 2.93198051534, 0.353553390593, -2.93198051534},
    {"E x/revolved:{0}/seam:8", 3.41421356237, 1.22464679915e-16, -1.41421356237},
    {"E x/revolved:{0}/seam:9", 2.93198051534, -0.353553390593, -2.93198051534},
    {"F x/cap_end", 3.06161699787e-16, 7.30850096795e-17, -5},
    {"F x/cap_start", 5, 8.34111618676e-17, 0},
    {"F x/revolved:{0}/facet:0.0", 4.99736277739, 0.350604942483, -2.06997543849},
    {"F x/revolved:{0}/facet:0.1", 2.06997543849, 0.350604942483, -4.99736277739},
    {"F x/revolved:{0}/facet:1.0", 4.57618684802, 0.850329569484, -1.89551865641},
    {"F x/revolved:{0}/facet:1.1", 1.89551865641, 0.850329569484, -4.57618684802},
    {"F x/revolved:{0}/facet:2.0", 3.97364443463, 0.85726782011, -1.64593741687},
    {"F x/revolved:{0}/facet:2.1", 1.64593741687, 0.85726782011, -3.97364443463},
    {"F x/revolved:{0}/facet:3.0", 3.5406851699, 0.357715725252, -1.46659981747},
    {"F x/revolved:{0}/facet:3.1", 1.46659981747, 0.357715725252, -3.5406851699},
    {"F x/revolved:{0}/facet:4.0", 3.5406851699, -0.357715725252, -1.46659981747},
    {"F x/revolved:{0}/facet:4.1", 1.46659981747, -0.357715725252, -3.5406851699},
    {"F x/revolved:{0}/facet:5.0", 3.97364443463, -0.85726782011, -1.64593741687},
    {"F x/revolved:{0}/facet:5.1", 1.64593741687, -0.85726782011, -3.97364443463},
    {"F x/revolved:{0}/facet:6.0", 4.57618684802, -0.850329569484, -1.89551865641},
    {"F x/revolved:{0}/facet:6.1", 1.89551865641, -0.850329569484, -4.57618684802},
    {"F x/revolved:{0}/facet:7.0", 4.99736277739, -0.350604942483, -2.06997543849},
    {"F x/revolved:{0}/facet:7.1", 2.06997543849, -0.350604942483, -4.99736277739},
};
const Place kTurnedLemon[] = {
    {"E x/revolved:{0}/seam:0", 0.750602254581, -0.684040286651, -0.310909633795},
    {"E x/revolved:{0}/seam:1", 0.439692620786, -1.20804554711, 0},
    {"E x/revolved:{0}/seam:10", 5.38468160654e-17, -4.99600361081e-16, -0.879385241572},
    {"E x/revolved:{0}/seam:11", 0.310909633795, 0.684040286651, -0.750602254581},
    {"E x/revolved:{0}/seam:12", 1.37945710495e-16, 1.20804554711, -0.439692620786},
    {"E x/revolved:{0}/seam:13", -0.310909633795, -0.684040286651, -0.750602254581},
    {"E x/revolved:{0}/seam:14", -0.310909633795, -1.20804554711, -0.310909633795},
    {"E x/revolved:{0}/seam:15", -0.621819267591, -4.4408920985e-16, -0.621819267591},
    {"E x/revolved:{0}/seam:16", -0.310909633795, 0.684040286651, -0.750602254581},
    {"E x/revolved:{0}/seam:17", -0.310909633795, 1.20804554711, -0.310909633795},
    {"E x/revolved:{0}/seam:18", -0.750602254581, -0.684040286651, -0.310909633795},
    {"E x/revolved:{0}/seam:19", -0.439692620786, -1.20804554711, -5.38468160654e-17},
    {"E x/revolved:{0}/seam:2", 0.310909633795, -1.20804554711, -0.310909633795},
    {"E x/revolved:{0}/seam:20", -0.879385241572, -4.99600361081e-16, -1.07693632131e-16},
    {"E x/revolved:{0}/seam:21", -0.750602254581, 0.684040286651, -0.310909633795},
    {"E x/revolved:{0}/seam:22", -0.439692620786, 1.20804554711, -5.38468160654e-17},
    {"E x/revolved:{0}/seam:23", -0.750602254581, -0.684040286651, 0.310909633795},
    {"E x/revolved:{0}/seam:24", -0.310909633795, -1.20804554711, 0.310909633795},
    {"E x/revolved:{0}/seam:25", -0.621819267591, -4.99600361081e-16, 0.621819267591},
    {"E x/revolved:{0}/seam:26", -0.750602254581, 0.684040286651, 0.310909633795},
    {"E x/revolved:{0}/seam:27", -0.310909633795, 1.20804554711, 0.310909633795},
    {"E x/revolved:{0}/seam:28", -0.310909633795, -0.684040286651, 0.750602254581},
    {"E x/revolved:{0}/seam:29", 3.02520783644e-17, -1.20804554711, 0.439692620786},
    {"E x/revolved:{0}/seam:3", 0.621819267591, -4.99600361081e-16, -0.621819267591},
    {"E x/revolved:{0}/seam:30", -1.61540448196e-16, -4.99600361081e-16, 0.879385241572},
    {"E x/revolved:{0}/seam:31", -0.310909633795, 0.684040286651, 0.750602254581},
    {"E x/revolved:{0}/seam:32", 3.02520783644e-17, 1.20804554711, 0.439692620786},
    {"E x/revolved:{0}/seam:33", 0.310909633795, -0.684040286651, 0.750602254581},
    {"E x/revolved:{0}/seam:34", 0.310909633795, -1.20804554711, 0.310909633795},
    {"E x/revolved:{0}/seam:35", 0.621819267591, -4.99600361081e-16, 0.621819267591},
    {"E x/revolved:{0}/seam:36", 0.310909633795, 0.684040286651, 0.750602254581},
    {"E x/revolved:{0}/seam:37", 0.310909633795, 1.20804554711, 0.310909633795},
    {"E x/revolved:{0}/seam:38", 0.750602254581, -0.684040286651, 0.310909633795},
    {"E x/revolved:{0}/seam:39", 0.750602254581, 0.684040286651, 0.310909633795},
    {"E x/revolved:{0}/seam:4", 0.750602254581, 0.684040286651, -0.310909633795},
    {"E x/revolved:{0}/seam:5", 0.879385241572, -4.99600361081e-16, 0},
    {"E x/revolved:{0}/seam:6", 0.310909633795, 1.20804554711, -0.310909633795},
    {"E x/revolved:{0}/seam:7", 0.439692620786, 1.20804554711, 0},
    {"E x/revolved:{0}/seam:8", 0.310909633795, -0.684040286651, -0.750602254581},
    {"E x/revolved:{0}/seam:9", 1.37945710495e-16, -1.20804554711, -0.439692620786},
    {"F x/revolved:{0}/facet:0.0", 0.500401503054, -1.03337712696, -0.207273089197},
    {"F x/revolved:{0}/facet:0.1", 0.207273089197, -1.03337712696, -0.500401503054},
    {"F x/revolved:{0}/facet:0.2", -0.207273089197, -1.03337712696, -0.500401503054},
    {"F x/revolved:{0}/facet:0.3", -0.500401503054, -1.03337712696, -0.207273089197},
    {"F x/revolved:{0}/facet:0.4", -0.500401503054, -1.03337712696, 0.207273089197},
    {"F x/revolved:{0}/facet:0.5", -0.207273089197, -1.03337712696, 0.500401503054},
    {"F x/revolved:{0}/facet:0.6", 0.207273089197, -1.03337712696, 0.500401503054},
    {"F x/revolved:{0}/facet:0.7", 0.500401503054, -1.03337712696, 0.207273089197},
    {"F x/revolved:{0}/facet:1.0", 0.750602254581, -4.52148393994e-16, -0.310909633795},
    {"F x/revolved:{0}/facet:1.1", 0.310909633795, -4.52148393994e-16, -0.750602254581},
    {"F x/revolved:{0}/facet:1.2", -0.310909633795, -4.37076780861e-16, -0.750602254581},
    {"F x/revolved:{0}/facet:1.3", -0.750602254581, -4.22005167728e-16, -0.310909633795},
    {"F x/revolved:{0}/facet:1.4", -0.750602254581, -4.37076780861e-16, 0.310909633795},
    {"F x/revolved:{0}/facet:1.5", -0.310909633795, -4.67220007127e-16, 0.750602254581},
    {"F x/revolved:{0}/facet:1.6", 0.310909633795, -4.52148393994e-16, 0.750602254581},
    {"F x/revolved:{0}/facet:1.7", 0.750602254581, -4.37076780861e-16, 0.310909633795},
    {"F x/revolved:{0}/facet:2.0", 0.500401503054, 1.03337712696, -0.207273089197},
    {"F x/revolved:{0}/facet:2.1", 0.207273089197, 1.03337712696, -0.500401503054},
    {"F x/revolved:{0}/facet:2.2", -0.207273089197, 1.03337712696, -0.500401503054},
    {"F x/revolved:{0}/facet:2.3", -0.500401503054, 1.03337712696, -0.207273089197},
    {"F x/revolved:{0}/facet:2.4", -0.500401503054, 1.03337712696, 0.207273089197},
    {"F x/revolved:{0}/facet:2.5", -0.207273089197, 1.03337712696, 0.500401503054},
    {"F x/revolved:{0}/facet:2.6", 0.207273089197, 1.03337712696, 0.500401503054},
    {"F x/revolved:{0}/facet:2.7", 0.500401503054, 1.03337712696, 0.207273089197},
};
const Place kTurnedPoleApex[] = {
    {"E x/edge:revolved:{0}|revolved:{1}/chord:0", 2.56066017178, 0, -1.06066017178},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:1", 1.06066017178, 0, -2.56066017178},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:2", -1.06066017178, 0, -2.56066017178},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:3", -2.56066017178, 0, -1.06066017178},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:4", -2.56066017178, 0, 1.06066017178},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:5", -1.06066017178, 0, 2.56066017178},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:6", 1.06066017178, 0, 2.56066017178},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:7", 2.56066017178, 0, 1.06066017178},
    {"E x/revolved:{0}/seam:0", 1.81066017178, -2.12132034356, -0.75},
    {"E x/revolved:{0}/seam:1", 1.06066017178, -2.56066017178, 0},
    {"E x/revolved:{0}/seam:10", -1.81066017178, -1.06066017178, -1.81066017178},
    {"E x/revolved:{0}/seam:11", -1.81066017178, -2.12132034356, -0.75},
    {"E x/revolved:{0}/seam:12", -1.06066017178, -2.56066017178, -1.29893408435e-16},
    {"E x/revolved:{0}/seam:13", -2.56066017178, -1.06066017178, -3.13590428307e-16},
    {"E x/revolved:{0}/seam:14", -1.81066017178, -2.12132034356, 0.75},
    {"E x/revolved:{0}/seam:15", -0.75, -2.56066017178, 0.75},
    {"E x/revolved:{0}/seam:16", -1.81066017178, -1.06066017178, 1.81066017178},
    {"E x/revolved:{0}/seam:17", -0.75, -2.12132034356, 1.81066017178},
    {"E x/revolved:{0}/seam:18", -4.70385642461e-16, -2.56066017178, 1.06066017178},
    {"E x/revolved:{0}/seam:19", -4.70385642461e-16, -1.06066017178, 2.56066017178},
    {"E x/revolved:{0}/seam:2", 0.75, -2.56066017178, -0.75},
    {"E x/revolved:{0}/seam:20", 0.75, -2.12132034356, 1.81066017178},
    {"E x/revolved:{0}/seam:21", 0.75, -2.56066017178, 0.75},
    {"E x/revolved:{0}/seam:22", 1.81066017178, -1.06066017178, 1.81066017178},
    {"E x/revolved:{0}/seam:23", 1.81066017178, -2.12132034356, 0.75},
    {"E x/revolved:{0}/seam:3", 1.81066017178, -1.06066017178, -1.81066017178},
    {"E x/revolved:{0}/seam:4", 2.56066017178, -1.06066017178, 0},
    {"E x/revolved:{0}/seam:5", 0.75, -2.12132034356, -1.81066017178},
    {"E x/revolved:{0}/seam:6", -2.1059882559e-16, -2.56066017178, -1.06066017178},
    {"E x/revolved:{0}/seam:7", 1.56795214154e-16, -1.06066017178, -2.56066017178},
    {"E x/revolved:{0}/seam:8", -0.75, -2.12132034356, -1.81066017178},
    {"E x/revolved:{0}/seam:9", -0.75, -2.56066017178, -0.75},
    {"E x/revolved:{1}/seam:0", 1.06066017178, 2, -1.06066017178},
    {"E x/revolved:{1}/seam:1", 1.5, 2, 0},
    {"E x/revolved:{1}/seam:2", 9.18485099361e-17, 2, -1.5},
    {"E x/revolved:{1}/seam:3", -1.06066017178, 2, -1.06066017178},
    {"E x/revolved:{1}/seam:4", -1.5, 2, -1.83697019872e-16},
    {"E x/revolved:{1}/seam:5", -1.06066017178, 2, 1.06066017178},
    {"E x/revolved:{1}/seam:6", -2.75545529808e-16, 2, 1.5},
    {"E x/revolved:{1}/seam:7", 1.06066017178, 2, 1.06066017178},
    {"F x/revolved:{0}/facet:0.0", 1.20710678119, -2.41421356237, -0.5},
    {"F x/revolved:{0}/facet:0.1", 0.5, -2.41421356237, -1.20710678119},
    {"F x/revolved:{0}/facet:0.2", -0.5, -2.41421356237, -1.20710678119},
    {"F x/revolved:{0}/facet:0.3", -1.20710678119, -2.41421356237, -0.5},
    {"F x/revolved:{0}/facet:0.4", -1.20710678119, -2.41421356237, 0.5},
    {"F x/revolved:{0}/facet:0.5", -0.5, -2.41421356237, 1.20710678119},
    {"F x/revolved:{0}/facet:0.6", 0.5, -2.41421356237, 1.20710678119},
    {"F x/revolved:{0}/facet:0.7", 1.20710678119, -2.41421356237, 0.5},
    {"F x/revolved:{0}/facet:1.0", 2.20710678119, -1, -0.914213562373},
    {"F x/revolved:{0}/facet:1.1", 0.914213562373, -1, -2.20710678119},
    {"F x/revolved:{0}/facet:1.2", -0.914213562373, -1, -2.20710678119},
    {"F x/revolved:{0}/facet:1.3", -2.20710678119, -1, -0.914213562373},
    {"F x/revolved:{0}/facet:1.4", -2.20710678119, -1, 0.914213562373},
    {"F x/revolved:{0}/facet:1.5", -0.914213562373, -1, 2.20710678119},
    {"F x/revolved:{0}/facet:1.6", 0.914213562373, -1, 2.20710678119},
    {"F x/revolved:{0}/facet:1.7", 2.20710678119, -1, 0.914213562373},
    {"F x/revolved:{1}/facet:0", 1.70710678119, 1.33333333333, -0.707106781187},
    {"F x/revolved:{1}/facet:1", 0.707106781187, 1.33333333333, -1.70710678119},
    {"F x/revolved:{1}/facet:2", -0.707106781187, 1.33333333333, -1.70710678119},
    {"F x/revolved:{1}/facet:3", -1.70710678119, 1.33333333333, -0.707106781187},
    {"F x/revolved:{1}/facet:4", -1.70710678119, 1.33333333333, 0.707106781187},
    {"F x/revolved:{1}/facet:5", -0.707106781187, 1.33333333333, 1.70710678119},
    {"F x/revolved:{1}/facet:6", 0.707106781187, 1.33333333333, 1.70710678119},
    {"F x/revolved:{1}/facet:7", 1.70710678119, 1.33333333333, 0.707106781187},
};
const Place kTurnedPoleApexQuarter[] = {
    {"E x/edge:cap_end|cap_start", -2.75545529808e-16, 0.5, 0},
    {"E x/edge:cap_end|revolved:{0}/chord:0", -2.1059882559e-16, -2.56066017178, -1.06066017178},
    {"E x/edge:cap_end|revolved:{0}/chord:1", 1.56795214154e-16, -1.06066017178, -2.56066017178},
    {"E x/edge:cap_end|revolved:{1}", 9.18485099361e-17, 2, -1.5},
    {"E x/edge:cap_start|revolved:{0}/chord:0", 1.06066017178, -2.56066017178, 0},
    {"E x/edge:cap_start|revolved:{0}/chord:1", 2.56066017178, -1.06066017178, 0},
    {"E x/edge:cap_start|revolved:{1}", 1.5, 2, 0},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:0", 2.56066017178, 0, -1.06066017178},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:1", 1.06066017178, 0, -2.56066017178},
    {"E x/revolved:{0}/seam:0", 1.81066017178, -2.12132034356, -0.75},
    {"E x/revolved:{0}/seam:1", 0.75, -2.56066017178, -0.75},
    {"E x/revolved:{0}/seam:2", 1.81066017178, -1.06066017178, -1.81066017178},
    {"E x/revolved:{0}/seam:3", 0.75, -2.12132034356, -1.81066017178},
    {"E x/revolved:{1}/seam:0", 1.06066017178, 2, -1.06066017178},
    {"F x/cap_end", -4.25511779809e-17, 0.0257214887585, -1.1066017178},
    {"F x/cap_start", 1.1066017178, 0.0257214887585, 0},
    {"F x/revolved:{0}/facet:0.0", 1.20710678119, -2.41421356237, -0.5},
    {"F x/revolved:{0}/facet:0.1", 0.5, -2.41421356237, -1.20710678119},
    {"F x/revolved:{0}/facet:1.0", 2.20710678119, -1, -0.914213562373},
    {"F x/revolved:{0}/facet:1.1", 0.914213562373, -1, -2.20710678119},
    {"F x/revolved:{1}/facet:0", 1.70710678119, 1.33333333333, -0.707106781187},
    {"F x/revolved:{1}/facet:1", 0.707106781187, 1.33333333333, -1.70710678119},
};
const Place kTurnedPoleApexAlmost[] = {
    {"E x/edge:cap_end|cap_start", -2.75545529808e-16, 0.5, 0},
    {"E x/edge:cap_end|revolved:{0}/chord:0", 1.0606585563, -2.56066017178, 0.00185120028439},
    {"E x/edge:cap_end|revolved:{0}/chord:1", 2.56065627167, -1.06066017178, 0.00446919283323},
    {"E x/edge:cap_end|revolved:{1}", 1.49999771537, 2, 0.00261799254885},
    {"E x/edge:cap_start|revolved:{0}/chord:0", 1.06066017178, -2.56066017178, 0},
    {"E x/edge:cap_start|revolved:{0}/chord:1", 2.56066017178, -1.06066017178, 0},
    {"E x/edge:cap_start|revolved:{1}", 1.5, 2, 0},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:0", 2.56089154669, 0, -1.06042874639},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:1", 1.06154604514, 0, -2.5604286036},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:2", -1.05931124575, 0, -2.56135400222},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:3", -2.55996517304, 0, -1.06266314179},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:4", -2.56181597011, 0, 1.05819354343},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:5", -1.06378003612, 0, 2.55950125509},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:6", 1.05707563964, 0, 2.56227745027},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:7", 2.55903684986, 0, 1.06489672792},
    {"E x/revolved:{0}/seam:0", 1.81082377855, -2.12132034356, -0.749836357535},
    {"E x/revolved:{0}/seam:1", 0.750163606767, -2.56066017178, -0.749836357535},
    {"E x/revolved:{0}/seam:10", -1.06065976791, -2.56066017178, -0.000925600494636},
    {"E x/revolved:{0}/seam:11", -2.56065919675, -1.06066017178, -0.00223459726749},
    {"E x/revolved:{0}/seam:12", -1.81147744462, -2.12132034356, 0.748255830364},
    {"E x/revolved:{0}/seam:13", -0.750817676708, -2.56066017178, 0.749181430858},
    {"E x/revolved:{0}/seam:14", -1.81263421798, -1.06066017178, 1.80868397106},
    {"E x/revolved:{0}/seam:15", -0.752206077229, -2.12132034356, 1.80984069393},
    {"E x/revolved:{0}/seam:16", -0.00138840052168, -2.56066017178, 1.06065926307},
    {"E x/revolved:{0}/seam:17", -0.00335189536944, -1.06066017178, 2.56065797797},
    {"E x/revolved:{0}/seam:18", 0.747465353017, -2.12132034356, 1.81180376037},
    {"E x/revolved:{0}/seam:19", 0.748853753539, -2.56066017178, 0.751144497291},
    {"E x/revolved:{0}/seam:2", 1.81105515346, -1.06066017178, -1.81026510392},
    {"E x/revolved:{0}/seam:20", 1.80789288803, -1.06066017178, 1.81342323266},
    {"E x/revolved:{0}/seam:21", 1.80951230984, -2.12132034356, 0.752995697576},
    {"E x/revolved:{0}/seam:3", 0.750626407059, -2.12132034356, -1.81049642835},
    {"E x/revolved:{0}/seam:4", 0.000462800291373, -2.56066017178, -1.06066007081},
    {"E x/revolved:{0}/seam:5", 0.0011172987401, -1.06066017178, -2.56065992802},
    {"E x/revolved:{0}/seam:6", -0.749046165253, -2.12132034356, -1.81115078399},
    {"E x/revolved:{0}/seam:7", -0.749508965545, -2.56066017178, -0.750490713179},
    {"E x/revolved:{0}/seam:8", -1.80947470974, -1.06066017178, -1.81184485819},
    {"E x/revolved:{0}/seam:9", -1.81016873346, -2.12132034356, -0.751416313674},
    {"E x/revolved:{1}/seam:0", 1.06089154669, 2, -1.06042874639},
    {"E x/revolved:{1}/seam:1", 0.00065449844873, 2, -1.49999985721},
    {"E x/revolved:{1}/seam:2", -1.05996574419, 2, -1.06135414501},
    {"E x/revolved:{1}/seam:3", -1.49999942884, 2, -0.00130899677285},
    {"E x/revolved:{1}/seam:4", -1.06181654127, 2, 1.0595025402},
    {"E x/revolved:{1}/seam:5", -0.00196349484776, 2, 1.4999987149},
    {"E x/revolved:{1}/seam:6", 1.05903913449, 2, 1.06227873537},
    {"F x/cap_end", 1.10660003235, 0.0257214887585, 0.00193138336783},
    {"F x/cap_start", 1.1066017178, 0.0257214887585, 0},
    {"F x/revolved:{0}/facet:0.0", 1.20721585236, -2.41421356237, -0.499890905023},
    {"F x/revolved:{0}/facet:0.1", 0.500417604706, -2.41421356237, -1.2069976189},
    {"F x/revolved:{0}/facet:0.2", -0.499364110169, -2.41421356237, -1.20743385599},
    {"F x/revolved:{0}/facet:0.3", -1.20677915564, -2.41421356237, -0.500944209116},
    {"F x/revolved:{0}/facet:0.4", -1.20765162975, -2.41421356237, 0.498837220243},
    {"F x/revolved:{0}/facet:0.5", -0.501470718153, -2.41421356237, 1.20656046262},
    {"F x/revolved:{0}/facet:0.6", 0.498310235345, -2.41421356237, 1.20786917358},
    {"F x/revolved:{0}/facet:0.7", 1.20634153989, -2.41421356237, 0.501997131717},
    {"F x/revolved:{0}/facet:1.0", 2.20730620989, -1, -0.914014090159},
    {"F x/revolved:{0}/facet:1.1", 0.914977122145, -1, -2.2069071859},
    {"F x/revolved:{0}/facet:1.2", -0.913050884158, -1, -2.20770481364},
    {"F x/revolved:{0}/facet:1.3", -2.20650774174, -1, -0.915939979932},
    {"F x/revolved:{0}/facet:1.4", -2.20810299707, -1, 0.912087504325},
    {"F x/revolved:{0}/facet:1.5", -0.916902663337, -1, 2.2061078775},
    {"F x/revolved:{0}/facet:1.6", 0.911123950843, -1, 2.20850076011},
    {"F x/revolved:{0}/facet:1.7", 2.20570759325, -1, 0.917865172177},
    {"F x/revolved:{1}/facet:0", 1.70726103113, 1.33333333333, -0.706952497591},
    {"F x/revolved:{1}/facet:1", 0.707697363425, 1.33333333333, -1.7069524024},
    {"F x/revolved:{1}/facet:2", -0.706207497163, 1.33333333333, -1.70756933482},
    {"F x/revolved:{1}/facet:3", -1.70664344869, 1.33333333333, -0.708442094524},
    {"F x/revolved:{1}/facet:4", -1.70787731341, 1.33333333333, 0.705462362284},
    {"F x/revolved:{1}/facet:5", -0.709186690745, 1.33333333333, 1.70633417006},
    {"F x/revolved:{1}/facet:6", 0.704717093094, 1.33333333333, 1.70818496684},
    {"F x/revolved:{1}/facet:7", 1.70602456657, 1.33333333333, 0.709931151947},
};
const Place kTurnedWasher[] = {
    {"E x/edge:revolved:{0}|revolved:{1}/chord:0", 3.41421356237, 0, -1.41421356237},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:1", 1.41421356237, 0, -3.41421356237},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:2", -1.41421356237, 0, -3.41421356237},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:3", -3.41421356237, 0, -1.41421356237},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:4", -3.41421356237, 0, 1.41421356237},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:5", -1.41421356237, 0, 3.41421356237},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:6", 1.41421356237, 0, 3.41421356237},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:7", 3.41421356237, 0, 1.41421356237},
    {"E x/edge:revolved:{0}|revolved:{3}/chord:0", 1.70710678119, 0, -0.707106781187},
    {"E x/edge:revolved:{0}|revolved:{3}/chord:1", 0.707106781187, 0, -1.70710678119},
    {"E x/edge:revolved:{0}|revolved:{3}/chord:2", -0.707106781187, 0, -1.70710678119},
    {"E x/edge:revolved:{0}|revolved:{3}/chord:3", -1.70710678119, 0, -0.707106781187},
    {"E x/edge:revolved:{0}|revolved:{3}/chord:4", -1.70710678119, 0, 0.707106781187},
    {"E x/edge:revolved:{0}|revolved:{3}/chord:5", -0.707106781187, 0, 1.70710678119},
    {"E x/edge:revolved:{0}|revolved:{3}/chord:6", 0.707106781187, 0, 1.70710678119},
    {"E x/edge:revolved:{0}|revolved:{3}/chord:7", 1.70710678119, 0, 0.707106781187},
    {"E x/edge:revolved:{1}|revolved:{2}/chord:0", 3.41421356237, 3, -1.41421356237},
    {"E x/edge:revolved:{1}|revolved:{2}/chord:1", 1.41421356237, 3, -3.41421356237},
    {"E x/edge:revolved:{1}|revolved:{2}/chord:2", -1.41421356237, 3, -3.41421356237},
    {"E x/edge:revolved:{1}|revolved:{2}/chord:3", -3.41421356237, 3, -1.41421356237},
    {"E x/edge:revolved:{1}|revolved:{2}/chord:4", -3.41421356237, 3, 1.41421356237},
    {"E x/edge:revolved:{1}|revolved:{2}/chord:5", -1.41421356237, 3, 3.41421356237},
    {"E x/edge:revolved:{1}|revolved:{2}/chord:6", 1.41421356237, 3, 3.41421356237},
    {"E x/edge:revolved:{1}|revolved:{2}/chord:7", 3.41421356237, 3, 1.41421356237},
    {"E x/edge:revolved:{2}|revolved:{3}/chord:0", 1.70710678119, 3, -0.707106781187},
    {"E x/edge:revolved:{2}|revolved:{3}/chord:1", 0.707106781187, 3, -1.70710678119},
    {"E x/edge:revolved:{2}|revolved:{3}/chord:2", -0.707106781187, 3, -1.70710678119},
    {"E x/edge:revolved:{2}|revolved:{3}/chord:3", -1.70710678119, 3, -0.707106781187},
    {"E x/edge:revolved:{2}|revolved:{3}/chord:4", -1.70710678119, 3, 0.707106781187},
    {"E x/edge:revolved:{2}|revolved:{3}/chord:5", -0.707106781187, 3, 1.70710678119},
    {"E x/edge:revolved:{2}|revolved:{3}/chord:6", 0.707106781187, 3, 1.70710678119},
    {"E x/edge:revolved:{2}|revolved:{3}/chord:7", 1.70710678119, 3, 0.707106781187},
    {"E x/revolved:{1}/seam:0", 2.82842712475, 1.5, -2.82842712475},
    {"E x/revolved:{1}/seam:1", 4, 1.5, 0},
    {"E x/revolved:{1}/seam:2", 2.44929359829e-16, 1.5, -4},
    {"E x/revolved:{1}/seam:3", -2.82842712475, 1.5, -2.82842712475},
    {"E x/revolved:{1}/seam:4", -4, 1.5, -4.89858719659e-16},
    {"E x/revolved:{1}/seam:5", -2.82842712475, 1.5, 2.82842712475},
    {"E x/revolved:{1}/seam:6", -7.34788079488e-16, 1.5, 4},
    {"E x/revolved:{1}/seam:7", 2.82842712475, 1.5, 2.82842712475},
    {"E x/revolved:{3}/seam:0", 1.41421356237, 1.5, -1.41421356237},
    {"E x/revolved:{3}/seam:1", 2, 1.5, 0},
    {"E x/revolved:{3}/seam:2", 1.22464679915e-16, 1.5, -2},
    {"E x/revolved:{3}/seam:3", -1.41421356237, 1.5, -1.41421356237},
    {"E x/revolved:{3}/seam:4", -2, 1.5, -2.44929359829e-16},
    {"E x/revolved:{3}/seam:5", -1.41421356237, 1.5, 1.41421356237},
    {"E x/revolved:{3}/seam:6", -3.67394039744e-16, 1.5, 2},
    {"E x/revolved:{3}/seam:7", 1.41421356237, 1.5, 1.41421356237},
    {"F x/revolved:{0}", -1.57009245868e-16, 0, -5.68261699153e-17},
    {"F x/revolved:{1}/facet:0", 3.41421356237, 1.5, -1.41421356237},
    {"F x/revolved:{1}/facet:1", 1.41421356237, 1.5, -3.41421356237},
    {"F x/revolved:{1}/facet:2", -1.41421356237, 1.5, -3.41421356237},
    {"F x/revolved:{1}/facet:3", -3.41421356237, 1.5, -1.41421356237},
    {"F x/revolved:{1}/facet:4", -3.41421356237, 1.5, 1.41421356237},
    {"F x/revolved:{1}/facet:5", -1.41421356237, 1.5, 3.41421356237},
    {"F x/revolved:{1}/facet:6", 1.41421356237, 1.5, 3.41421356237},
    {"F x/revolved:{1}/facet:7", 3.41421356237, 1.5, 1.41421356237},
    {"F x/revolved:{2}", -1.57009245868e-16, 3, 1.96261557335e-17},
    {"F x/revolved:{3}/facet:0", 1.70710678119, 1.5, -0.707106781187},
    {"F x/revolved:{3}/facet:1", 0.707106781187, 1.5, -1.70710678119},
    {"F x/revolved:{3}/facet:2", -0.707106781187, 1.5, -1.70710678119},
    {"F x/revolved:{3}/facet:3", -1.70710678119, 1.5, -0.707106781187},
    {"F x/revolved:{3}/facet:4", -1.70710678119, 1.5, 0.707106781187},
    {"F x/revolved:{3}/facet:5", -0.707106781187, 1.5, 1.70710678119},
    {"F x/revolved:{3}/facet:6", 0.707106781187, 1.5, 1.70710678119},
    {"F x/revolved:{3}/facet:7", 1.70710678119, 1.5, 0.707106781187},
};
const Place kTurnedWasherQuarter[] = {
    {"E x/edge:cap_end|revolved:{0}", 1.83697019872e-16, 0, -3},
    {"E x/edge:cap_end|revolved:{1}", 2.44929359829e-16, 1.5, -4},
    {"E x/edge:cap_end|revolved:{2}", 1.83697019872e-16, 3, -3},
    {"E x/edge:cap_end|revolved:{3}", 1.22464679915e-16, 1.5, -2},
    {"E x/edge:cap_start|revolved:{0}", 3, 0, 0},
    {"E x/edge:cap_start|revolved:{1}", 4, 1.5, 0},
    {"E x/edge:cap_start|revolved:{2}", 3, 3, 0},
    {"E x/edge:cap_start|revolved:{3}", 2, 1.5, 0},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:0", 3.41421356237, 0, -1.41421356237},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:1", 1.41421356237, 0, -3.41421356237},
    {"E x/edge:revolved:{0}|revolved:{3}/chord:0", 1.70710678119, 0, -0.707106781187},
    {"E x/edge:revolved:{0}|revolved:{3}/chord:1", 0.707106781187, 0, -1.70710678119},
    {"E x/edge:revolved:{1}|revolved:{2}/chord:0", 3.41421356237, 3, -1.41421356237},
    {"E x/edge:revolved:{1}|revolved:{2}/chord:1", 1.41421356237, 3, -3.41421356237},
    {"E x/edge:revolved:{2}|revolved:{3}/chord:0", 1.70710678119, 3, -0.707106781187},
    {"E x/edge:revolved:{2}|revolved:{3}/chord:1", 0.707106781187, 3, -1.70710678119},
    {"E x/revolved:{0}/seam:0", 2.12132034356, 0, -2.12132034356},
    {"E x/revolved:{1}/seam:0", 2.82842712475, 1.5, -2.82842712475},
    {"E x/revolved:{2}/seam:0", 2.12132034356, 3, -2.12132034356},
    {"E x/revolved:{3}/seam:0", 1.41421356237, 1.5, -1.41421356237},
    {"F x/cap_end", 1.83697019872e-16, 1.5, -3},
    {"F x/cap_start", 3, 1.5, 0},
    {"F x/revolved:{0}/facet:0", 2.6554994374, 0, -1.09994388185},
    {"F x/revolved:{0}/facet:1", 1.09994388185, 0, -2.6554994374},
    {"F x/revolved:{1}/facet:0", 3.41421356237, 1.5, -1.41421356237},
    {"F x/revolved:{1}/facet:1", 1.41421356237, 1.5, -3.41421356237},
    {"F x/revolved:{2}/facet:0", 2.6554994374, 3, -1.09994388185},
    {"F x/revolved:{2}/facet:1", 1.09994388185, 3, -2.6554994374},
    {"F x/revolved:{3}/facet:0", 1.70710678119, 1.5, -0.707106781187},
    {"F x/revolved:{3}/facet:1", 0.707106781187, 1.5, -1.70710678119},
};
const Place kTurnedHoled[] = {
    {"E x/edge:revolved:{0}/piece:0|revolved:{0}/piece:1/chord:0", -5.51091059616e-16, 0, 3},
    {"E x/edge:revolved:{0}/piece:0|revolved:{0}/piece:1/chord:1", 1.83697019872e-16, 0, -3},
    {"E x/edge:revolved:{0}/piece:0|revolved:{1}/chord:0", 4.26776695297, 0, 1.76776695297},
    {"E x/edge:revolved:{0}/piece:0|revolved:{1}/chord:1", 1.76776695297, 0, 4.26776695297},
    {"E x/edge:revolved:{0}/piece:0|revolved:{1}/chord:2", 1.76776695297, 0, -4.26776695297},
    {"E x/edge:revolved:{0}/piece:0|revolved:{1}/chord:3", 4.26776695297, 0, -1.76776695297},
    {"E x/edge:revolved:{0}/piece:0|revolved:{3}/chord:0", 0.353553390593, 0, 0.853553390593},
    {"E x/edge:revolved:{0}/piece:0|revolved:{3}/chord:1", 0.853553390593, 0, 0.353553390593},
    {"E x/edge:revolved:{0}/piece:0|revolved:{3}/chord:2", 0.853553390593, 0, -0.353553390593},
    {"E x/edge:revolved:{0}/piece:0|revolved:{3}/chord:3", 0.353553390593, 0, -0.853553390593},
    {"E x/edge:revolved:{0}/piece:1|revolved:{1}/chord:0", -1.76776695297, 0, 4.26776695297},
    {"E x/edge:revolved:{0}/piece:1|revolved:{1}/chord:1", -4.26776695297, 0, 1.76776695297},
    {"E x/edge:revolved:{0}/piece:1|revolved:{1}/chord:2", -4.26776695297, 0, -1.76776695297},
    {"E x/edge:revolved:{0}/piece:1|revolved:{1}/chord:3", -1.76776695297, 0, -4.26776695297},
    {"E x/edge:revolved:{0}/piece:1|revolved:{3}/chord:0", -0.353553390593, 0, -0.853553390593},
    {"E x/edge:revolved:{0}/piece:1|revolved:{3}/chord:1", -0.853553390593, 0, -0.353553390593},
    {"E x/edge:revolved:{0}/piece:1|revolved:{3}/chord:2", -0.853553390593, 0, 0.353553390593},
    {"E x/edge:revolved:{0}/piece:1|revolved:{3}/chord:3", -0.353553390593, 0, 0.853553390593},
    {"E x/edge:revolved:{1}|revolved:{2}/piece:0/chord:0", 4.26776695297, 4, -1.76776695297},
    {"E x/edge:revolved:{1}|revolved:{2}/piece:0/chord:1", -1.76776695297, 4, 4.26776695297},
    {"E x/edge:revolved:{1}|revolved:{2}/piece:0/chord:2", 1.76776695297, 4, 4.26776695297},
    {"E x/edge:revolved:{1}|revolved:{2}/piece:0/chord:3", 4.26776695297, 4, 1.76776695297},
    {"E x/edge:revolved:{1}|revolved:{2}/piece:1/chord:0", 1.76776695297, 4, -4.26776695297},
    {"E x/edge:revolved:{1}|revolved:{2}/piece:1/chord:1", -1.76776695297, 4, -4.26776695297},
    {"E x/edge:revolved:{1}|revolved:{2}/piece:1/chord:2", -4.26776695297, 4, -1.76776695297},
    {"E x/edge:revolved:{1}|revolved:{2}/piece:1/chord:3", -4.26776695297, 4, 1.76776695297},
    {"E x/edge:revolved:{2}/piece:0|revolved:{2}/piece:1/chord:0", 2.12132034356, 4, -2.12132034356},
    {"E x/edge:revolved:{2}/piece:0|revolved:{2}/piece:1/chord:1", -2.12132034356, 4, 2.12132034356},
    {"E x/edge:revolved:{2}/piece:0|revolved:{3}/chord:0", 0.853553390593, 4, -0.353553390593},
    {"E x/edge:revolved:{2}/piece:0|revolved:{3}/chord:1", 0.853553390593, 4, 0.353553390593},
    {"E x/edge:revolved:{2}/piece:0|revolved:{3}/chord:2", 0.353553390593, 4, 0.853553390593},
    {"E x/edge:revolved:{2}/piece:0|revolved:{3}/chord:3", -0.353553390593, 4, 0.853553390593},
    {"E x/edge:revolved:{2}/piece:1|revolved:{3}/chord:0", -0.853553390593, 4, 0.353553390593},
    {"E x/edge:revolved:{2}/piece:1|revolved:{3}/chord:1", -0.853553390593, 4, -0.353553390593},
    {"E x/edge:revolved:{2}/piece:1|revolved:{3}/chord:2", -0.353553390593, 4, -0.853553390593},
    {"E x/edge:revolved:{2}/piece:1|revolved:{3}/chord:3", 0.353553390593, 4, -0.853553390593},
    {"E x/revolved:{1}/seam:0", 3.53553390593, 2, -3.53553390593},
    {"E x/revolved:{1}/seam:1", 5, 2, 0},
    {"E x/revolved:{1}/seam:2", 3.06161699787e-16, 2, -5},
    {"E x/revolved:{1}/seam:3", -3.53553390593, 2, -3.53553390593},
    {"E x/revolved:{1}/seam:4", -5, 2, -6.12323399574e-16},
    {"E x/revolved:{1}/seam:5", -3.53553390593, 2, 3.53553390593},
    {"E x/revolved:{1}/seam:6", -9.18485099361e-16, 2, 5},
    {"E x/revolved:{1}/seam:7", 3.53553390593, 2, 3.53553390593},
    {"E x/revolved:{3}/seam:0", 0.707106781187, 2, -0.707106781187},
    {"E x/revolved:{3}/seam:1", 1, 2, 0},
    {"E x/revolved:{3}/seam:2", 6.12323399574e-17, 2, -1},
    {"E x/revolved:{3}/seam:3", -0.707106781187, 2, -0.707106781187},
    {"E x/revolved:{3}/seam:4", -1, 2, -1.22464679915e-16},
    {"E x/revolved:{3}/seam:5", -0.707106781187, 2, 0.707106781187},
    {"E x/revolved:{3}/seam:6", -1.83697019872e-16, 2, 1},
    {"E x/revolved:{3}/seam:7", 0.707106781187, 2, 0.707106781187},
    {"E x~hole0/revolved:{4}/seam:0", 3.85355339059, 2.35355339059, 0},
    {"E x~hole0/revolved:{4}/seam:1", 3.16421356237, 2.70710678119, -1.31066017178},
    {"E x~hole0/revolved:{4}/seam:10", -3.16421356237, 2.70710678119, -1.31066017178},
    {"E x~hole0/revolved:{4}/seam:100", -4.86144355399e-16, 1.14644660941, 2.64644660941},
    {"E x~hole0/revolved:{4}/seam:101", 1.06066017178, 1, 2.56066017178},
    {"E x~hole0/revolved:{4}/seam:102", 1.87132034356, 1.14644660941, 1.87132034356},
    {"E x~hole0/revolved:{4}/seam:103", 2.56066017178, 1, 1.06066017178},
    {"E x~hole0/revolved:{4}/seam:104", 3.35355339059, 1.14644660941, 0},
    {"E x~hole0/revolved:{4}/seam:105", 3.16421356237, 1.29289321881, -1.31066017178},
    {"E x~hole0/revolved:{4}/seam:106", 2.37132034356, 1.14644660941, -2.37132034356},
    {"E x~hole0/revolved:{4}/seam:107", 1.31066017178, 1.29289321881, -3.16421356237},
    {"E x~hole0/revolved:{4}/seam:108", 2.05345921278e-16, 1.14644660941, -3.35355339059},
    {"E x~hole0/revolved:{4}/seam:109", -1.31066017178, 1.29289321881, -3.16421356237},
    {"E x~hole0/revolved:{4}/seam:11", -3.85355339059, 2.35355339059, -4.71924182513e-16},
    {"E x~hole0/revolved:{4}/seam:110", -2.37132034356, 1.14644660941, -2.37132034356},
    {"E x~hole0/revolved:{4}/seam:111", -3.16421356237, 1.29289321881, -1.31066017178},
    {"E x~hole0/revolved:{4}/seam:112", -3.35355339059, 1.14644660941, -4.10691842556e-16},
    {"E x~hole0/revolved:{4}/seam:113", -3.16421356237, 1.29289321881, 1.31066017178},
    {"E x~hole0/revolved:{4}/seam:114", -2.37132034356, 1.14644660941, 2.37132034356},
    {"E x~hole0/revolved:{4}/seam:115", -1.31066017178, 1.29289321881, 3.16421356237},
    {"E x~hole0/revolved:{4}/seam:116", -6.16037763834e-16, 1.14644660941, 3.35355339059},
    {"E x~hole0/revolved:{4}/seam:117", 1.31066017178, 1.29289321881, 3.16421356237},
    {"E x~hole0/revolved:{4}/seam:118", 2.37132034356, 1.14644660941, 2.37132034356},
    {"E x~hole0/revolved:{4}/seam:119", 3.16421356237, 1.29289321881, 1.31066017178},
    {"E x~hole0/revolved:{4}/seam:12", -3.41421356237, 2, -1.41421356237},
    {"E x~hole0/revolved:{4}/seam:120", 3.85355339059, 1.64644660941, 0},
    {"E x~hole0/revolved:{4}/seam:121", 2.72487373415, 1.64644660941, -2.72487373415},
    {"E x~hole0/revolved:{4}/seam:122", 2.35962091257e-16, 1.64644660941, -3.85355339059},
    {"E x~hole0/revolved:{4}/seam:123", -2.72487373415, 1.64644660941, -2.72487373415},
    {"E x~hole0/revolved:{4}/seam:124", -3.85355339059, 1.64644660941, -4.71924182513e-16},
    {"E x~hole0/revolved:{4}/seam:125", -2.72487373415, 1.64644660941, 2.72487373415},
    {"E x~hole0/revolved:{4}/seam:126", -7.0788627377e-16, 1.64644660941, 3.85355339059},
    {"E x~hole0/revolved:{4}/seam:127", 2.72487373415, 1.64644660941, 2.72487373415},
    {"E x~hole0/revolved:{4}/seam:13", -3.16421356237, 2.70710678119, 1.31066017178},
    {"E x~hole0/revolved:{4}/seam:14", -2.72487373415, 2.35355339059, 2.72487373415},
    {"E x~hole0/revolved:{4}/seam:15", -3.41421356237, 2, 1.41421356237},
    {"E x~hole0/revolved:{4}/seam:16", -1.31066017178, 2.70710678119, 3.16421356237},
    {"E x~hole0/revolved:{4}/seam:17", -7.0788627377e-16, 2.35355339059, 3.85355339059},
    {"E x~hole0/revolved:{4}/seam:18", -1.41421356237, 2, 3.41421356237},
    {"E x~hole0/revolved:{4}/seam:19", 1.31066017178, 2.70710678119, 3.16421356237},
    {"E x~hole0/revolved:{4}/seam:2", 2.72487373415, 2.35355339059, -2.72487373415},
    {"E x~hole0/revolved:{4}/seam:20", 2.72487373415, 2.35355339059, 2.72487373415},
    {"E x~hole0/revolved:{4}/seam:21", 1.41421356237, 2, 3.41421356237},
    {"E x~hole0/revolved:{4}/seam:22", 3.16421356237, 2.70710678119, 1.31066017178},
    {"E x~hole0/revolved:{4}/seam:23", 3.41421356237, 2, 1.41421356237},
    {"E x~hole0/revolved:{4}/seam:24", 3.35355339059, 2.85355339059, 0},
    {"E x~hole0/revolved:{4}/seam:25", 2.56066017178, 3, -1.06066017178},
    {"E x~hole0/revolved:{4}/seam:26", 2.37132034356, 2.85355339059, -2.37132034356},
    {"E x~hole0/revolved:{4}/seam:27", 1.06066017178, 3, -2.56066017178},
    {"E x~hole0/revolved:{4}/seam:28", 2.05345921278e-16, 2.85355339059, -3.35355339059},
    {"E x~hole0/revolved:{4}/seam:29", -1.06066017178, 3, -2.56066017178},
    {"E x~hole0/revolved:{4}/seam:3", 3.41421356237, 2, -1.41421356237},
    {"E x~hole0/revolved:{4}/seam:30", -2.37132034356, 2.85355339059, -2.37132034356},
    {"E x~hole0/revolved:{4}/seam:31", -2.56066017178, 3, -1.06066017178},
    {"E x~hole0/revolved:{4}/seam:32", -3.35355339059, 2.85355339059, -4.10691842556e-16},
    {"E x~hole0/revolved:{4}/seam:33", -2.56066017178, 3, 1.06066017178},
    {"E x~hole0/revolved:{4}/seam:34", -2.37132034356, 2.85355339059, 2.37132034356},
    {"E x~hole0/revolved:{4}/seam:35", -1.06066017178, 3, 2.56066017178},
    {"E x~hole0/revolved:{4}/seam:36", -6.16037763834e-16, 2.85355339059, 3.35355339059},
    {"E x~hole0/revolved:{4}/seam:37", 1.06066017178, 3, 2.56066017178},
    {"E x~hole0/revolved:{4}/seam:38", 2.37132034356, 2.85355339059, 2.37132034356},
    {"E x~hole0/revolved:{4}/seam:39", 2.56066017178, 3, 1.06066017178},
    {"E x~hole0/revolved:{4}/seam:4", 1.31066017178, 2.70710678119, -3.16421356237},
    {"E x~hole0/revolved:{4}/seam:40", 2.64644660941, 2.85355339059, 0},
    {"E x~hole0/revolved:{4}/seam:41", 1.95710678119, 2.70710678119, -0.81066017178},
    {"E x~hole0/revolved:{4}/seam:42", 1.87132034356, 2.85355339059, -1.87132034356},
    {"E x~hole0/revolved:{4}/seam:43", 0.81066017178, 2.70710678119, -1.95710678119},
    {"E x~hole0/revolved:{4}/seam:44", 1.62048118466e-16, 2.85355339059, -2.64644660941},
    {"E x~hole0/revolved:{4}/seam:45", -0.81066017178, 2.70710678119, -1.95710678119},
    {"E x~hole0/revolved:{4}/seam:46", -1.87132034356, 2.85355339059, -1.87132034356},
    {"E x~hole0/revolved:{4}/seam:47", -1.95710678119, 2.70710678119, -0.81066017178},
    {"E x~hole0/revolved:{4}/seam:48", -2.64644660941, 2.85355339059, -3.24096236932e-16},
    {"E x~hole0/revolved:{4}/seam:49", -1.95710678119, 2.70710678119, 0.81066017178},
    {"E x~hole0/revolved:{4}/seam:5", 2.35962091257e-16, 2.35355339059, -3.85355339059},
    {"E x~hole0/revolved:{4}/seam:50", -1.87132034356, 2.85355339059, 1.87132034356},
    {"E x~hole0/revolved:{4}/seam:51", -0.81066017178, 2.70710678119, 1.95710678119},
    {"E x~hole0/revolved:{4}/seam:52", -4.86144355399e-16, 2.85355339059, 2.64644660941},
    {"E x~hole0/revolved:{4}/seam:53", 0.81066017178, 2.70710678119, 1.95710678119},
    {"E x~hole0/revolved:{4}/seam:54", 1.87132034356, 2.85355339059, 1.87132034356},
    {"E x~hole0/revolved:{4}/seam:55", 1.95710678119, 2.70710678119, 0.81066017178},
    {"E x~hole0/revolved:{4}/seam:56", 2.14644660941, 2.35355339059, 0},
    {"E x~hole0/revolved:{4}/seam:57", 1.70710678119, 2, -0.707106781187},
    {"E x~hole0/revolved:{4}/seam:58", 1.51776695297, 2.35355339059, -1.51776695297},
    {"E x~hole0/revolved:{4}/seam:59", 0.707106781187, 2, -1.70710678119},
    {"E x~hole0/revolved:{4}/seam:6", 1.41421356237, 2, -3.41421356237},
    {"E x~hole0/revolved:{4}/seam:60", 1.31431948488e-16, 2.35355339059, -2.14644660941},
    {"E x~hole0/revolved:{4}/seam:61", -0.707106781187, 2, -1.70710678119},
    {"E x~hole0/revolved:{4}/seam:62", -1.51776695297, 2.35355339059, -1.51776695297},
    {"E x~hole0/revolved:{4}/seam:63", -1.70710678119, 2, -0.707106781187},
    {"E x~hole0/revolved:{4}/seam:64", -2.14644660941, 2.35355339059, -2.62863896975e-16},
    {"E x~hole0/revolved:{4}/seam:65", -1.70710678119, 2, 0.707106781187},
    {"E x~hole0/revolved:{4}/seam:66", -1.51776695297, 2.35355339059, 1.51776695297},
    {"E x~hole0/revolved:{4}/seam:67", -0.707106781187, 2, 1.70710678119},
    {"E x~hole0/revolved:{4}/seam:68", -3.94295845463e-16, 2.35355339059, 2.14644660941},
    {"E x~hole0/revolved:{4}/seam:69", 0.707106781187, 2, 1.70710678119},
    {"E x~hole0/revolved:{4}/seam:7", -1.31066017178, 2.70710678119, -3.16421356237},
    {"E x~hole0/revolved:{4}/seam:70", 1.51776695297, 2.35355339059, 1.51776695297},
    {"E x~hole0/revolved:{4}/seam:71", 1.70710678119, 2, 0.707106781187},
    {"E x~hole0/revolved:{4}/seam:72", 2.14644660941, 1.64644660941, 0},
    {"E x~hole0/revolved:{4}/seam:73", 1.95710678119, 1.29289321881, -0.81066017178},
    {"E x~hole0/revolved:{4}/seam:74", 1.51776695297, 1.64644660941, -1.51776695297},
    {"E x~hole0/revolved:{4}/seam:75", 0.81066017178, 1.29289321881, -1.95710678119},
    {"E x~hole0/revolved:{4}/seam:76", 1.31431948488e-16, 1.64644660941, -2.14644660941},
    {"E x~hole0/revolved:{4}/seam:77", -0.81066017178, 1.29289321881, -1.95710678119},
    {"E x~hole0/revolved:{4}/seam:78", -1.51776695297, 1.64644660941, -1.51776695297},
    {"E x~hole0/revolved:{4}/seam:79", -1.95710678119, 1.29289321881, -0.81066017178},
    {"E x~hole0/revolved:{4}/seam:8", -2.72487373415, 2.35355339059, -2.72487373415},
    {"E x~hole0/revolved:{4}/seam:80", -2.14644660941, 1.64644660941, -2.62863896975e-16},
    {"E x~hole0/revolved:{4}/seam:81", -1.95710678119, 1.29289321881, 0.81066017178},
    {"E x~hole0/revolved:{4}/seam:82", -1.51776695297, 1.64644660941, 1.51776695297},
    {"E x~hole0/revolved:{4}/seam:83", -0.81066017178, 1.29289321881, 1.95710678119},
    {"E x~hole0/revolved:{4}/seam:84", -3.94295845463e-16, 1.64644660941, 2.14644660941},
    {"E x~hole0/revolved:{4}/seam:85", 0.81066017178, 1.29289321881, 1.95710678119},
    {"E x~hole0/revolved:{4}/seam:86", 1.51776695297, 1.64644660941, 1.51776695297},
    {"E x~hole0/revolved:{4}/seam:87", 1.95710678119, 1.29289321881, 0.81066017178},
    {"E x~hole0/revolved:{4}/seam:88", 2.64644660941, 1.14644660941, 0},
    {"E x~hole0/revolved:{4}/seam:89", 2.56066017178, 1, -1.06066017178},
    {"E x~hole0/revolved:{4}/seam:9", -1.41421356237, 2, -3.41421356237},
    {"E x~hole0/revolved:{4}/seam:90", 1.87132034356, 1.14644660941, -1.87132034356},
    {"E x~hole0/revolved:{4}/seam:91", 1.06066017178, 1, -2.56066017178},
    {"E x~hole0/revolved:{4}/seam:92", 1.62048118466e-16, 1.14644660941, -2.64644660941},
    {"E x~hole0/revolved:{4}/seam:93", -1.06066017178, 1, -2.56066017178},
    {"E x~hole0/revolved:{4}/seam:94", -1.87132034356, 1.14644660941, -1.87132034356},
    {"E x~hole0/revolved:{4}/seam:95", -2.56066017178, 1, -1.06066017178},
    {"E x~hole0/revolved:{4}/seam:96", -2.64644660941, 1.14644660941, -3.24096236932e-16},
    {"E x~hole0/revolved:{4}/seam:97", -2.56066017178, 1, 1.06066017178},
    {"E x~hole0/revolved:{4}/seam:98", -1.87132034356, 1.14644660941, 1.87132034356},
    {"E x~hole0/revolved:{4}/seam:99", -1.06066017178, 1, 2.56066017178},
    {"F x/revolved:{0}/piece:0", 2.07890612315, 0, 3.14018491737e-16},
    {"F x/revolved:{0}/piece:1", -1.80387818761, 0, 0.192398277913},
    {"F x/revolved:{1}/facet:0", 4.26776695297, 2, -1.76776695297},
    {"F x/revolved:{1}/facet:1", 1.76776695297, 2, -4.26776695297},
    {"F x/revolved:{1}/facet:2", -1.76776695297, 2, -4.26776695297},
    {"F x/revolved:{1}/facet:3", -4.26776695297, 2, -1.76776695297},
    {"F x/revolved:{1}/facet:4", -4.26776695297, 2, 1.76776695297},
    {"F x/revolved:{1}/facet:5", -1.76776695297, 2, 4.26776695297},
    {"F x/revolved:{1}/facet:6", 1.76776695297, 2, 4.26776695297},
    {"F x/revolved:{1}/facet:7", 4.26776695297, 2, 1.76776695297},
    {"F x/revolved:{2}/piece:0", 1.47000861713, 4, 1.47000861713},
    {"F x/revolved:{2}/piece:1", -1.13948837189, 4, -1.4115806259},
    {"F x/revolved:{3}/facet:0", 0.853553390593, 2, -0.353553390593},
    {"F x/revolved:{3}/facet:1", 0.353553390593, 2, -0.853553390593},
    {"F x/revolved:{3}/facet:2", -0.353553390593, 2, -0.853553390593},
    {"F x/revolved:{3}/facet:3", -0.853553390593, 2, -0.353553390593},
    {"F x/revolved:{3}/facet:4", -0.853553390593, 2, 0.353553390593},
    {"F x/revolved:{3}/facet:5", -0.353553390593, 2, 0.853553390593},
    {"F x/revolved:{3}/facet:6", 0.353553390593, 2, 0.853553390593},
    {"F x/revolved:{3}/facet:7", 0.853553390593, 2, 0.353553390593},
    {"F x~hole0/revolved:{4}/facet:0.0", 3.29079702092, 2.34907469348, -1.36309275708},
    {"F x~hole0/revolved:{4}/facet:0.1", 1.36309275708, 2.34907469348, -3.29079702092},
    {"F x~hole0/revolved:{4}/facet:0.2", -1.36309275708, 2.34907469348, -3.29079702092},
    {"F x~hole0/revolved:{4}/facet:0.3", -3.29079702092, 2.34907469348, -1.36309275708},
    {"F x~hole0/revolved:{4}/facet:0.4", -3.29079702092, 2.34907469348, 1.36309275708},
    {"F x~hole0/revolved:{4}/facet:0.5", -1.36309275708, 2.34907469348, 3.29079702092},
    {"F x~hole0/revolved:{4}/facet:0.6", 1.36309275708, 2.34907469348, 3.29079702092},
    {"F x~hole0/revolved:{4}/facet:0.7", 3.29079702092, 2.34907469348, 1.36309275708},
    {"F x~hole0/revolved:{4}/facet:1.0", 2.87304195382, 2.84840693952, -1.19005294254},
    {"F x~hole0/revolved:{4}/facet:1.1", 1.19005294254, 2.84840693952, -2.87304195382},
    {"F x~hole0/revolved:{4}/facet:1.2", -1.19005294254, 2.84840693952, -2.87304195382},
    {"F x~hole0/revolved:{4}/facet:1.3", -2.87304195382, 2.84840693952, -1.19005294254},
    {"F x~hole0/revolved:{4}/facet:1.4", -2.87304195382, 2.84840693952, 1.19005294254},
    {"F x~hole0/revolved:{4}/facet:1.5", -1.19005294254, 2.84840693952, 2.87304195382},
    {"F x~hole0/revolved:{4}/facet:1.6", 1.19005294254, 2.84840693952, 2.87304195382},
    {"F x~hole0/revolved:{4}/facet:1.7", 2.87304195382, 2.84840693952, 1.19005294254},
    {"F x~hole0/revolved:{4}/facet:2.0", 2.27232214722, 2.8600749272, -0.94122665146},
    {"F x~hole0/revolved:{4}/facet:2.1", 0.94122665146, 2.8600749272, -2.27232214722},
    {"F x~hole0/revolved:{4}/facet:2.2", -0.94122665146, 2.8600749272, -2.27232214722},
    {"F x~hole0/revolved:{4}/facet:2.3", -2.27232214722, 2.8600749272, -0.94122665146},
    {"F x~hole0/revolved:{4}/facet:2.4", -2.27232214722, 2.8600749272, 0.94122665146},
    {"F x~hole0/revolved:{4}/facet:2.5", -0.94122665146, 2.8600749272, 2.27232214722},
    {"F x~hole0/revolved:{4}/facet:2.6", 0.94122665146, 2.8600749272, 2.27232214722},
    {"F x~hole0/revolved:{4}/facet:2.7", 2.27232214722, 2.8600749272, 0.94122665146},
    {"F x~hole0/revolved:{4}/facet:3.0", 1.8349495922, 2.36159407437, -0.76006100736},
    {"F x~hole0/revolved:{4}/facet:3.1", 0.76006100736, 2.36159407437, -1.8349495922},
    {"F x~hole0/revolved:{4}/facet:3.2", -0.76006100736, 2.36159407437, -1.8349495922},
    {"F x~hole0/revolved:{4}/facet:3.3", -1.8349495922, 2.36159407437, -0.76006100736},
    {"F x~hole0/revolved:{4}/facet:3.4", -1.8349495922, 2.36159407437, 0.76006100736},
    {"F x~hole0/revolved:{4}/facet:3.5", -0.76006100736, 2.36159407437, 1.8349495922},
    {"F x~hole0/revolved:{4}/facet:3.6", 0.76006100736, 2.36159407437, 1.8349495922},
    {"F x~hole0/revolved:{4}/facet:3.7", 1.8349495922, 2.36159407437, 0.76006100736},
    {"F x~hole0/revolved:{4}/facet:4.0", 1.8349495922, 1.63840592563, -0.76006100736},
    {"F x~hole0/revolved:{4}/facet:4.1", 0.76006100736, 1.63840592563, -1.8349495922},
    {"F x~hole0/revolved:{4}/facet:4.2", -0.76006100736, 1.63840592563, -1.8349495922},
    {"F x~hole0/revolved:{4}/facet:4.3", -1.8349495922, 1.63840592563, -0.76006100736},
    {"F x~hole0/revolved:{4}/facet:4.4", -1.8349495922, 1.63840592563, 0.76006100736},
    {"F x~hole0/revolved:{4}/facet:4.5", -0.76006100736, 1.63840592563, 1.8349495922},
    {"F x~hole0/revolved:{4}/facet:4.6", 0.76006100736, 1.63840592563, 1.8349495922},
    {"F x~hole0/revolved:{4}/facet:4.7", 1.8349495922, 1.63840592563, 0.76006100736},
    {"F x~hole0/revolved:{4}/facet:5.0", 2.27232214722, 1.1399250728, -0.94122665146},
    {"F x~hole0/revolved:{4}/facet:5.1", 0.94122665146, 1.1399250728, -2.27232214722},
    {"F x~hole0/revolved:{4}/facet:5.2", -0.94122665146, 1.1399250728, -2.27232214722},
    {"F x~hole0/revolved:{4}/facet:5.3", -2.27232214722, 1.1399250728, -0.94122665146},
    {"F x~hole0/revolved:{4}/facet:5.4", -2.27232214722, 1.1399250728, 0.94122665146},
    {"F x~hole0/revolved:{4}/facet:5.5", -0.94122665146, 1.1399250728, 2.27232214722},
    {"F x~hole0/revolved:{4}/facet:5.6", 0.94122665146, 1.1399250728, 2.27232214722},
    {"F x~hole0/revolved:{4}/facet:5.7", 2.27232214722, 1.1399250728, 0.94122665146},
    {"F x~hole0/revolved:{4}/facet:6.0", 2.87304195382, 1.15159306048, -1.19005294254},
    {"F x~hole0/revolved:{4}/facet:6.1", 1.19005294254, 1.15159306048, -2.87304195382},
    {"F x~hole0/revolved:{4}/facet:6.2", -1.19005294254, 1.15159306048, -2.87304195382},
    {"F x~hole0/revolved:{4}/facet:6.3", -2.87304195382, 1.15159306048, -1.19005294254},
    {"F x~hole0/revolved:{4}/facet:6.4", -2.87304195382, 1.15159306048, 1.19005294254},
    {"F x~hole0/revolved:{4}/facet:6.5", -1.19005294254, 1.15159306048, 2.87304195382},
    {"F x~hole0/revolved:{4}/facet:6.6", 1.19005294254, 1.15159306048, 2.87304195382},
    {"F x~hole0/revolved:{4}/facet:6.7", 2.87304195382, 1.15159306048, 1.19005294254},
    {"F x~hole0/revolved:{4}/facet:7.0", 3.29079702092, 1.65092530652, -1.36309275708},
    {"F x~hole0/revolved:{4}/facet:7.1", 1.36309275708, 1.65092530652, -3.29079702092},
    {"F x~hole0/revolved:{4}/facet:7.2", -1.36309275708, 1.65092530652, -3.29079702092},
    {"F x~hole0/revolved:{4}/facet:7.3", -3.29079702092, 1.65092530652, -1.36309275708},
    {"F x~hole0/revolved:{4}/facet:7.4", -3.29079702092, 1.65092530652, 1.36309275708},
    {"F x~hole0/revolved:{4}/facet:7.5", -1.36309275708, 1.65092530652, 3.29079702092},
    {"F x~hole0/revolved:{4}/facet:7.6", 1.36309275708, 1.65092530652, 3.29079702092},
    {"F x~hole0/revolved:{4}/facet:7.7", 3.29079702092, 1.65092530652, 1.36309275708},
};
const Place kTurnedHoledQuarter[] = {
    {"E edge:x/cap_end/piece:0|x~hole0/revolved:{4}/chord:0", 2.01288355304e-16, 1.14644660941, -3.28728830948},
    {"E edge:x/cap_end/piece:0|x~hole0/revolved:{4}/chord:1", 2.31299560115e-16, 1.64644660941, -3.77740847853},
    {"E edge:x/cap_end/piece:0|x~hole0/revolved:{4}/chord:2", 2.31299560115e-16, 2.35355339059, -3.77740847853},
    {"E edge:x/cap_end/piece:0|x~hole0/revolved:{4}/chord:3", 2.01288355304e-16, 2.85355339059, -3.28728830948},
    {"E edge:x/cap_end/piece:1|x~hole0/revolved:{4}/chord:0", 1.58846102436e-16, 2.85355339059, -2.5941537192},
    {"E edge:x/cap_end/piece:1|x~hole0/revolved:{4}/chord:1", 1.28834897624e-16, 2.35355339059, -2.10403355015},
    {"E edge:x/cap_end/piece:1|x~hole0/revolved:{4}/chord:2", 1.28834897624e-16, 1.64644660941, -2.10403355015},
    {"E edge:x/cap_end/piece:1|x~hole0/revolved:{4}/chord:3", 1.58846102436e-16, 1.14644660941, -2.5941537192},
    {"E edge:x/cap_start/piece:0|x~hole0/revolved:{4}/chord:0", 3.28728830948, 2.85355339059, 0},
    {"E edge:x/cap_start/piece:0|x~hole0/revolved:{4}/chord:1", 3.77740847853, 2.35355339059, 0},
    {"E edge:x/cap_start/piece:0|x~hole0/revolved:{4}/chord:2", 3.77740847853, 1.64644660941, 0},
    {"E edge:x/cap_start/piece:0|x~hole0/revolved:{4}/chord:3", 3.28728830948, 1.14644660941, 0},
    {"E edge:x/cap_start/piece:1|x~hole0/revolved:{4}/chord:0", 2.5941537192, 1.14644660941, 0},
    {"E edge:x/cap_start/piece:1|x~hole0/revolved:{4}/chord:1", 2.10403355015, 1.64644660941, 0},
    {"E edge:x/cap_start/piece:1|x~hole0/revolved:{4}/chord:2", 2.10403355015, 2.35355339059, 0},
    {"E edge:x/cap_start/piece:1|x~hole0/revolved:{4}/chord:3", 2.5941537192, 2.85355339059, 0},
    {"E x/edge:cap_end/piece:0|cap_end/piece:1/chord:0", 1.8006722887e-16, 0.5, -2.94072101434},
    {"E x/edge:cap_end/piece:0|cap_end/piece:1/chord:1", 1.8006722887e-16, 3.5, -2.94072101434},
    {"E x/edge:cap_end/piece:0|revolved:{0}", 2.43114464328e-16, 0, -3.97036050717},
    {"E x/edge:cap_end/piece:0|revolved:{1}", 3.06161699787e-16, 2, -5},
    {"E x/edge:cap_end/piece:0|revolved:{2}", 2.43114464328e-16, 4, -3.97036050717},
    {"E x/edge:cap_end/piece:1|revolved:{0}", 1.20649784414e-16, 0, -1.97036050717},
    {"E x/edge:cap_end/piece:1|revolved:{2}", 1.20649784414e-16, 4, -1.97036050717},
    {"E x/edge:cap_end/piece:1|revolved:{3}", 6.12323399574e-17, 2, -1},
    {"E x/edge:cap_start/piece:0|cap_start/piece:1/chord:0", 2.94072101434, 3.5, 0},
    {"E x/edge:cap_start/piece:0|cap_start/piece:1/chord:1", 2.94072101434, 0.5, 0},
    {"E x/edge:cap_start/piece:0|revolved:{0}", 3.97036050717, 0, 0},
    {"E x/edge:cap_start/piece:0|revolved:{1}", 5, 2, 0},
    {"E x/edge:cap_start/piece:0|revolved:{2}", 3.97036050717, 4, 0},
    {"E x/edge:cap_start/piece:1|revolved:{0}", 1.97036050717, 0, 0},
    {"E x/edge:cap_start/piece:1|revolved:{2}", 1.97036050717, 4, 0},
    {"E x/edge:cap_start/piece:1|revolved:{3}", 1, 2, 0},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:0", 4.26776695297, 0, -1.76776695297},
    {"E x/edge:revolved:{0}|revolved:{1}/chord:1", 1.76776695297, 0, -4.26776695297},
    {"E x/edge:revolved:{0}|revolved:{3}/chord:0", 0.853553390593, 0, -0.353553390593},
    {"E x/edge:revolved:{0}|revolved:{3}/chord:1", 0.353553390593, 0, -0.853553390593},
    {"E x/edge:revolved:{1}|revolved:{2}/chord:0", 4.26776695297, 4, -1.76776695297},
    {"E x/edge:revolved:{1}|revolved:{2}/chord:1", 1.76776695297, 4, -4.26776695297},
    {"E x/edge:revolved:{2}|revolved:{3}/chord:0", 0.853553390593, 4, -0.353553390593},
    {"E x/edge:revolved:{2}|revolved:{3}/chord:1", 0.353553390593, 4, -0.853553390593},
    {"E x/revolved:{0}/seam:0", 2.12132034356, 0, -2.12132034356},
    {"E x/revolved:{1}/seam:0", 3.53553390593, 2, -3.53553390593},
    {"E x/revolved:{2}/seam:0", 2.12132034356, 4, -2.12132034356},
    {"E x/revolved:{3}/seam:0", 0.707106781187, 2, -0.707106781187},
    {"E x~hole0/revolved:{4}/seam:0", 3.44586224119, 2.70710678119, -0.88443923793},
    {"E x~hole0/revolved:{4}/seam:1", 3.38656866421, 2.35355339059, -1.83875675845},
    {"E x~hole0/revolved:{4}/seam:10", 2.03396380938, 3, -2.03396380938},
    {"E x~hole0/revolved:{4}/seam:11", 1.60017737832, 2.85355339059, -2.94716010788},
    {"E x~hole0/revolved:{4}/seam:12", 0.715738140389, 3, -2.78858617616},
    {"E x~hole0/revolved:{4}/seam:13", 2.13131011113, 2.70710678119, -0.547037042848},
    {"E x~hole0/revolved:{4}/seam:14", 2.32574256809, 2.85355339059, -1.26277518324},
    {"E x~hole0/revolved:{4}/seam:15", 1.55455394195, 2.70710678119, -1.55455394195},
    {"E x~hole0/revolved:{4}/seam:16", 1.26277518324, 2.85355339059, -2.32574256809},
    {"E x~hole0/revolved:{4}/seam:17", 0.547037042848, 2.70710678119, -2.13131011113},
    {"E x~hole0/revolved:{4}/seam:18", 1.85905745078, 2, -0.47715876026},
    {"E x~hole0/revolved:{4}/seam:19", 1.88633401176, 2.35355339059, -1.02419580311},
    {"E x~hole0/revolved:{4}/seam:2", 3.71811490155, 2, -0.954317520519},
    {"E x~hole0/revolved:{4}/seam:20", 1.35597587292, 2, -1.35597587292},
    {"E x~hole0/revolved:{4}/seam:21", 1.02419580311, 2.35355339059, -1.88633401176},
    {"E x~hole0/revolved:{4}/seam:22", 0.47715876026, 2, -1.85905745078},
    {"E x~hole0/revolved:{4}/seam:23", 2.13131011113, 1.29289321881, -0.547037042848},
    {"E x~hole0/revolved:{4}/seam:24", 1.88633401176, 1.64644660941, -1.02419580311},
    {"E x~hole0/revolved:{4}/seam:25", 1.55455394195, 1.29289321881, -1.55455394195},
    {"E x~hole0/revolved:{4}/seam:26", 1.02419580311, 1.64644660941, -1.88633401176},
    {"E x~hole0/revolved:{4}/seam:27", 0.547037042848, 1.29289321881, -2.13131011113},
    {"E x~hole0/revolved:{4}/seam:28", 2.78858617616, 1, -0.715738140389},
    {"E x~hole0/revolved:{4}/seam:29", 2.32574256809, 1.14644660941, -1.26277518324},
    {"E x~hole0/revolved:{4}/seam:3", 2.51337367682, 2.70710678119, -2.51337367682},
    {"E x~hole0/revolved:{4}/seam:30", 2.03396380938, 1, -2.03396380938},
    {"E x~hole0/revolved:{4}/seam:31", 1.26277518324, 1.14644660941, -2.32574256809},
    {"E x~hole0/revolved:{4}/seam:32", 0.715738140389, 1, -2.78858617616},
    {"E x~hole0/revolved:{4}/seam:33", 3.44586224119, 1.29289321881, -0.88443923793},
    {"E x~hole0/revolved:{4}/seam:34", 2.94716010788, 1.14644660941, -1.60017737832},
    {"E x~hole0/revolved:{4}/seam:35", 2.51337367682, 1.29289321881, -2.51337367682},
    {"E x~hole0/revolved:{4}/seam:36", 1.60017737832, 1.14644660941, -2.94716010788},
    {"E x~hole0/revolved:{4}/seam:37", 0.88443923793, 1.29289321881, -3.44586224119},
    {"E x~hole0/revolved:{4}/seam:38", 3.38656866421, 1.64644660941, -1.83875675845},
    {"E x~hole0/revolved:{4}/seam:39", 1.83875675845, 1.64644660941, -3.38656866421},
    {"E x~hole0/revolved:{4}/seam:4", 1.83875675845, 2.35355339059, -3.38656866421},
    {"E x~hole0/revolved:{4}/seam:5", 2.71195174584, 2, -2.71195174584},
    {"E x~hole0/revolved:{4}/seam:6", 0.954317520519, 2, -3.71811490155},
    {"E x~hole0/revolved:{4}/seam:7", 0.88443923793, 2.70710678119, -3.44586224119},
    {"E x~hole0/revolved:{4}/seam:8", 2.78858617616, 3, -0.715738140389},
    {"E x~hole0/revolved:{4}/seam:9", 2.94716010788, 2.85355339059, -1.60017737832},
    {"F x/cap_end/piece:0", 2.34602427459e-16, 2.08302295772, -3.83134839567},
    {"F x/cap_end/piece:1", 1.28805082904e-16, 2.08702326074, -2.10354663882},
    {"F x/cap_start/piece:0", 4.05622455071, 1.98269165464, 0},
    {"F x/cap_start/piece:1", 1.88683904768, 1.98129739409, 0},
    {"F x/revolved:{0}/facet:0", 2.94001723427, 0, -1.21779501204},
    {"F x/revolved:{0}/facet:1", 1.21779501204, 0, -2.94001723427},
    {"F x/revolved:{1}/facet:0", 4.26776695297, 2, -1.76776695297},
    {"F x/revolved:{1}/facet:1", 1.76776695297, 2, -4.26776695297},
    {"F x/revolved:{2}/facet:0", 2.94001723427, 4, -1.21779501204},
    {"F x/revolved:{2}/facet:1", 1.21779501204, 4, -2.94001723427},
    {"F x/revolved:{3}/facet:0", 0.853553390593, 2, -0.353553390593},
    {"F x/revolved:{3}/facet:1", 0.353553390593, 2, -0.853553390593},
    {"F x~hole0/revolved:{4}/facet:0.0", 3.58371297458, 2.34907469348, -0.919820976681},
    {"F x~hole0/revolved:{4}/facet:0.1", 2.61392047189, 2.34907469348, -2.61392047189},
    {"F x~hole0/revolved:{4}/facet:0.2", 0.919820976681, 2.34907469348, -3.58371297458},
    {"F x~hole0/revolved:{4}/facet:1.0", 3.128773261, 2.84840693952, -0.803052950153},
    {"F x~hole0/revolved:{4}/facet:1.1", 2.28209249369, 2.84840693952, -2.28209249369},
    {"F x~hole0/revolved:{4}/facet:1.2", 0.803052950153, 2.84840693952, -3.128773261},
    {"F x~hole0/revolved:{4}/facet:2.0", 2.47458299909, 2.8600749272, -0.635143876545},
    {"F x~hole0/revolved:{4}/facet:2.1", 1.80493337681, 2.8600749272, -1.80493337681},
    {"F x~hole0/revolved:{4}/facet:2.2", 0.635143876545, 2.8600749272, -2.47458299909},
    {"F x~hole0/revolved:{4}/facet:3.0", 1.9982796324, 2.36159407437, -0.512892504559},
    {"F x~hole0/revolved:{4}/facet:3.1", 1.45752298712, 2.36159407437, -1.45752298712},
    {"F x~hole0/revolved:{4}/facet:3.2", 0.512892504559, 2.36159407437, -1.9982796324},
    {"F x~hole0/revolved:{4}/facet:4.0", 1.9982796324, 1.63840592563, -0.512892504559},
    {"F x~hole0/revolved:{4}/facet:4.1", 1.45752298712, 1.63840592563, -1.45752298712},
    {"F x~hole0/revolved:{4}/facet:4.2", 0.512892504559, 1.63840592563, -1.9982796324},
    {"F x~hole0/revolved:{4}/facet:5.0", 2.47458299909, 1.1399250728, -0.635143876545},
    {"F x~hole0/revolved:{4}/facet:5.1", 1.80493337681, 1.1399250728, -1.80493337681},
    {"F x~hole0/revolved:{4}/facet:5.2", 0.635143876545, 1.1399250728, -2.47458299909},
    {"F x~hole0/revolved:{4}/facet:6.0", 3.128773261, 1.15159306048, -0.803052950153},
    {"F x~hole0/revolved:{4}/facet:6.1", 2.28209249369, 1.15159306048, -2.28209249369},
    {"F x~hole0/revolved:{4}/facet:6.2", 0.803052950153, 1.15159306048, -3.128773261},
    {"F x~hole0/revolved:{4}/facet:7.0", 3.58371297458, 1.65092530652, -0.919820976681},
    {"F x~hole0/revolved:{4}/facet:7.1", 2.61392047189, 1.65092530652, -2.61392047189},
    {"F x~hole0/revolved:{4}/facet:7.2", 0.919820976681, 1.65092530652, -3.58371297458},
};

const Place kSimpleHoleTool[] = {
    {"E hole_1/bottom/seam:0", 10.8838834765, 9.11611652352, 3.24892422622},
    {"E hole_1/bottom/seam:1", 11.25, 10, 3.24892422622},
    {"E hole_1/bottom/seam:2", 10, 8.75, 3.24892422622},
    {"E hole_1/bottom/seam:3", 9.11611652352, 9.11611652352, 3.24892422622},
    {"E hole_1/bottom/seam:4", 8.75, 10, 3.24892422622},
    {"E hole_1/bottom/seam:5", 9.11611652352, 10.8838834765, 3.24892422622},
    {"E hole_1/bottom/seam:6", 10, 11.25, 3.24892422622},
    {"E hole_1/bottom/seam:7", 10.8838834765, 10.8838834765, 3.24892422622},
    {"E hole_1/edge:top|wall/chord:0", 12.1338834765, 9.11611652352, 10.120001},
    {"E hole_1/edge:top|wall/chord:1", 10.8838834765, 7.86611652352, 10.120001},
    {"E hole_1/edge:top|wall/chord:2", 9.11611652352, 7.86611652352, 10.120001},
    {"E hole_1/edge:top|wall/chord:3", 7.86611652352, 9.11611652352, 10.120001},
    {"E hole_1/edge:top|wall/chord:4", 7.86611652352, 10.8838834765, 10.120001},
    {"E hole_1/edge:top|wall/chord:5", 9.11611652352, 12.1338834765, 10.120001},
    {"E hole_1/edge:top|wall/chord:6", 10.8838834765, 12.1338834765, 10.120001},
    {"E hole_1/edge:top|wall/chord:7", 12.1338834765, 10.8838834765, 10.120001},
    {"E hole_1/edge:wall|bottom/chord:0", 12.1338834765, 9.11611652352, 4},
    {"E hole_1/edge:wall|bottom/chord:1", 10.8838834765, 7.86611652352, 4},
    {"E hole_1/edge:wall|bottom/chord:2", 9.11611652352, 7.86611652352, 4},
    {"E hole_1/edge:wall|bottom/chord:3", 7.86611652352, 9.11611652352, 4},
    {"E hole_1/edge:wall|bottom/chord:4", 7.86611652352, 10.8838834765, 4},
    {"E hole_1/edge:wall|bottom/chord:5", 9.11611652352, 12.1338834765, 4},
    {"E hole_1/edge:wall|bottom/chord:6", 10.8838834765, 12.1338834765, 4},
    {"E hole_1/edge:wall|bottom/chord:7", 12.1338834765, 10.8838834765, 4},
    {"E hole_1/wall/seam:0", 11.767766953, 8.23223304703, 7.0600005},
    {"E hole_1/wall/seam:1", 12.5, 10, 7.0600005},
    {"E hole_1/wall/seam:2", 10, 7.5, 7.0600005},
    {"E hole_1/wall/seam:3", 8.23223304703, 8.23223304703, 7.0600005},
    {"E hole_1/wall/seam:4", 7.5, 10, 7.0600005},
    {"E hole_1/wall/seam:5", 8.23223304703, 11.767766953, 7.0600005},
    {"E hole_1/wall/seam:6", 10, 12.5, 7.0600005},
    {"E hole_1/wall/seam:7", 11.767766953, 11.767766953, 7.0600005},
    {"F hole_1/bottom/facet:0", 11.4225889843, 9.41074434901, 3.49928281748},
    {"F hole_1/bottom/facet:1", 10.589255651, 8.57741101568, 3.49928281748},
    {"F hole_1/bottom/facet:2", 9.41074434901, 8.57741101568, 3.49928281748},
    {"F hole_1/bottom/facet:3", 8.57741101568, 9.41074434901, 3.49928281748},
    {"F hole_1/bottom/facet:4", 8.57741101568, 10.589255651, 3.49928281748},
    {"F hole_1/bottom/facet:5", 9.41074434901, 11.4225889843, 3.49928281748},
    {"F hole_1/bottom/facet:6", 10.589255651, 11.4225889843, 3.49928281748},
    {"F hole_1/bottom/facet:7", 11.4225889843, 10.589255651, 3.49928281748},
    {"F hole_1/top", 10, 10, 10.120001},
    {"F hole_1/wall/facet:0", 12.1338834765, 9.11611652352, 7.0600005},
    {"F hole_1/wall/facet:1", 10.8838834765, 7.86611652352, 7.0600005},
    {"F hole_1/wall/facet:2", 9.11611652352, 7.86611652352, 7.0600005},
    {"F hole_1/wall/facet:3", 7.86611652352, 9.11611652352, 7.0600005},
    {"F hole_1/wall/facet:4", 7.86611652352, 10.8838834765, 7.0600005},
    {"F hole_1/wall/facet:5", 9.11611652352, 12.1338834765, 7.0600005},
    {"F hole_1/wall/facet:6", 10.8838834765, 12.1338834765, 7.0600005},
    {"F hole_1/wall/facet:7", 12.1338834765, 10.8838834765, 7.0600005},
};
const Place kCounterboreHoleTool[] = {
    {"E hole_1/bore/seam:0", 13.1819805153, 6.81801948466, 8.5600005},
    {"E hole_1/bore/seam:1", 14.5, 10, 8.5600005},
    {"E hole_1/bore/seam:2", 10, 5.5, 8.5600005},
    {"E hole_1/bore/seam:3", 6.81801948466, 6.81801948466, 8.5600005},
    {"E hole_1/bore/seam:4", 5.5, 10, 8.5600005},
    {"E hole_1/bore/seam:5", 6.81801948466, 13.1819805153, 8.5600005},
    {"E hole_1/bore/seam:6", 10, 14.5, 8.5600005},
    {"E hole_1/bore/seam:7", 13.1819805153, 13.1819805153, 8.5600005},
    {"E hole_1/bottom/seam:0", 10.8838834765, 9.11611652352, 3.24892422622},
    {"E hole_1/bottom/seam:1", 11.25, 10, 3.24892422622},
    {"E hole_1/bottom/seam:2", 10, 8.75, 3.24892422622},
    {"E hole_1/bottom/seam:3", 9.11611652352, 9.11611652352, 3.24892422622},
    {"E hole_1/bottom/seam:4", 8.75, 10, 3.24892422622},
    {"E hole_1/bottom/seam:5", 9.11611652352, 10.8838834765, 3.24892422622},
    {"E hole_1/bottom/seam:6", 10, 11.25, 3.24892422622},
    {"E hole_1/bottom/seam:7", 10.8838834765, 10.8838834765, 3.24892422622},
    {"E hole_1/edge:bore|boreFloor/chord:0", 13.8409902577, 8.40900974233, 7},
    {"E hole_1/edge:bore|boreFloor/chord:1", 11.5909902577, 6.15900974233, 7},
    {"E hole_1/edge:bore|boreFloor/chord:2", 8.40900974233, 6.15900974233, 7},
    {"E hole_1/edge:bore|boreFloor/chord:3", 6.15900974233, 8.40900974233, 7},
    {"E hole_1/edge:bore|boreFloor/chord:4", 6.15900974233, 11.5909902577, 7},
    {"E hole_1/edge:bore|boreFloor/chord:5", 8.40900974233, 13.8409902577, 7},
    {"E hole_1/edge:bore|boreFloor/chord:6", 11.5909902577, 13.8409902577, 7},
    {"E hole_1/edge:bore|boreFloor/chord:7", 13.8409902577, 11.5909902577, 7},
    {"E hole_1/edge:top|bore/chord:0", 13.8409902577, 8.40900974233, 10.120001},
    {"E hole_1/edge:top|bore/chord:1", 11.5909902577, 6.15900974233, 10.120001},
    {"E hole_1/edge:top|bore/chord:2", 8.40900974233, 6.15900974233, 10.120001},
    {"E hole_1/edge:top|bore/chord:3", 6.15900974233, 8.40900974233, 10.120001},
    {"E hole_1/edge:top|bore/chord:4", 6.15900974233, 11.5909902577, 10.120001},
    {"E hole_1/edge:top|bore/chord:5", 8.40900974233, 13.8409902577, 10.120001},
    {"E hole_1/edge:top|bore/chord:6", 11.5909902577, 13.8409902577, 10.120001},
    {"E hole_1/edge:top|bore/chord:7", 13.8409902577, 11.5909902577, 10.120001},
    {"E hole_1/edge:wall|boreFloor/chord:0", 12.1338834765, 9.11611652352, 7},
    {"E hole_1/edge:wall|boreFloor/chord:1", 10.8838834765, 7.86611652352, 7},
    {"E hole_1/edge:wall|boreFloor/chord:2", 9.11611652352, 7.86611652352, 7},
    {"E hole_1/edge:wall|boreFloor/chord:3", 7.86611652352, 9.11611652352, 7},
    {"E hole_1/edge:wall|boreFloor/chord:4", 7.86611652352, 10.8838834765, 7},
    {"E hole_1/edge:wall|boreFloor/chord:5", 9.11611652352, 12.1338834765, 7},
    {"E hole_1/edge:wall|boreFloor/chord:6", 10.8838834765, 12.1338834765, 7},
    {"E hole_1/edge:wall|boreFloor/chord:7", 12.1338834765, 10.8838834765, 7},
    {"E hole_1/edge:wall|bottom/chord:0", 12.1338834765, 9.11611652352, 4},
    {"E hole_1/edge:wall|bottom/chord:1", 10.8838834765, 7.86611652352, 4},
    {"E hole_1/edge:wall|bottom/chord:2", 9.11611652352, 7.86611652352, 4},
    {"E hole_1/edge:wall|bottom/chord:3", 7.86611652352, 9.11611652352, 4},
    {"E hole_1/edge:wall|bottom/chord:4", 7.86611652352, 10.8838834765, 4},
    {"E hole_1/edge:wall|bottom/chord:5", 9.11611652352, 12.1338834765, 4},
    {"E hole_1/edge:wall|bottom/chord:6", 10.8838834765, 12.1338834765, 4},
    {"E hole_1/edge:wall|bottom/chord:7", 12.1338834765, 10.8838834765, 4},
    {"E hole_1/wall/seam:0", 11.767766953, 8.23223304703, 5.5},
    {"E hole_1/wall/seam:1", 12.5, 10, 5.5},
    {"E hole_1/wall/seam:2", 10, 7.5, 5.5},
    {"E hole_1/wall/seam:3", 8.23223304703, 8.23223304703, 5.5},
    {"E hole_1/wall/seam:4", 7.5, 10, 5.5},
    {"E hole_1/wall/seam:5", 8.23223304703, 11.767766953, 5.5},
    {"E hole_1/wall/seam:6", 10, 12.5, 5.5},
    {"E hole_1/wall/seam:7", 11.767766953, 11.767766953, 5.5},
    {"F hole_1/bore/facet:0", 13.8409902577, 8.40900974233, 8.5600005},
    {"F hole_1/bore/facet:1", 11.5909902577, 6.15900974233, 8.5600005},
    {"F hole_1/bore/facet:2", 8.40900974233, 6.15900974233, 8.5600005},
    {"F hole_1/bore/facet:3", 6.15900974233, 8.40900974233, 8.5600005},
    {"F hole_1/bore/facet:4", 6.15900974233, 11.5909902577, 8.5600005},
    {"F hole_1/bore/facet:5", 8.40900974233, 13.8409902577, 8.5600005},
    {"F hole_1/bore/facet:6", 11.5909902577, 13.8409902577, 8.5600005},
    {"F hole_1/bore/facet:7", 13.8409902577, 11.5909902577, 8.5600005},
    {"F hole_1/boreFloor", 10, 10, 7},
    {"F hole_1/bottom/facet:0", 11.4225889843, 9.41074434901, 3.49928281748},
    {"F hole_1/bottom/facet:1", 10.589255651, 8.57741101568, 3.49928281748},
    {"F hole_1/bottom/facet:2", 9.41074434901, 8.57741101568, 3.49928281748},
    {"F hole_1/bottom/facet:3", 8.57741101568, 9.41074434901, 3.49928281748},
    {"F hole_1/bottom/facet:4", 8.57741101568, 10.589255651, 3.49928281748},
    {"F hole_1/bottom/facet:5", 9.41074434901, 11.4225889843, 3.49928281748},
    {"F hole_1/bottom/facet:6", 10.589255651, 11.4225889843, 3.49928281748},
    {"F hole_1/bottom/facet:7", 11.4225889843, 10.589255651, 3.49928281748},
    {"F hole_1/top", 10, 10, 10.120001},
    {"F hole_1/wall/facet:0", 12.1338834765, 9.11611652352, 5.5},
    {"F hole_1/wall/facet:1", 10.8838834765, 7.86611652352, 5.5},
    {"F hole_1/wall/facet:2", 9.11611652352, 7.86611652352, 5.5},
    {"F hole_1/wall/facet:3", 7.86611652352, 9.11611652352, 5.5},
    {"F hole_1/wall/facet:4", 7.86611652352, 10.8838834765, 5.5},
    {"F hole_1/wall/facet:5", 9.11611652352, 12.1338834765, 5.5},
    {"F hole_1/wall/facet:6", 10.8838834765, 12.1338834765, 5.5},
    {"F hole_1/wall/facet:7", 12.1338834765, 10.8838834765, 5.5},
};
const Place kCountersinkHoleTool[] = {
    {"E hole_1/bottom/seam:0", 10.8838834765, 9.11611652352, 3.24892422622},
    {"E hole_1/bottom/seam:1", 11.25, 10, 3.24892422622},
    {"E hole_1/bottom/seam:2", 10, 8.75, 3.24892422622},
    {"E hole_1/bottom/seam:3", 9.11611652352, 9.11611652352, 3.24892422622},
    {"E hole_1/bottom/seam:4", 8.75, 10, 3.24892422622},
    {"E hole_1/bottom/seam:5", 9.11611652352, 10.8838834765, 3.24892422622},
    {"E hole_1/bottom/seam:6", 10, 11.25, 3.24892422622},
    {"E hole_1/bottom/seam:7", 10.8838834765, 10.8838834765, 3.24892422622},
    {"E hole_1/edge:top|sink/chord:0", 14.3701942134, 8.18980628661, 10.120001},
    {"E hole_1/edge:top|sink/chord:1", 11.8101937134, 5.62980578661, 10.120001},
    {"E hole_1/edge:top|sink/chord:2", 8.18980628661, 5.62980578661, 10.120001},
    {"E hole_1/edge:top|sink/chord:3", 5.62980578661, 8.18980628661, 10.120001},
    {"E hole_1/edge:top|sink/chord:4", 5.62980578661, 11.8101937134, 10.120001},
    {"E hole_1/edge:top|sink/chord:5", 8.18980628661, 14.3701942134, 10.120001},
    {"E hole_1/edge:top|sink/chord:6", 11.8101937134, 14.3701942134, 10.120001},
    {"E hole_1/edge:top|sink/chord:7", 14.3701942134, 11.8101937134, 10.120001},
    {"E hole_1/edge:wall|bottom/chord:0", 12.1338834765, 9.11611652352, 4},
    {"E hole_1/edge:wall|bottom/chord:1", 10.8838834765, 7.86611652352, 4},
    {"E hole_1/edge:wall|bottom/chord:2", 9.11611652352, 7.86611652352, 4},
    {"E hole_1/edge:wall|bottom/chord:3", 7.86611652352, 9.11611652352, 4},
    {"E hole_1/edge:wall|bottom/chord:4", 7.86611652352, 10.8838834765, 4},
    {"E hole_1/edge:wall|bottom/chord:5", 9.11611652352, 12.1338834765, 4},
    {"E hole_1/edge:wall|bottom/chord:6", 10.8838834765, 12.1338834765, 4},
    {"E hole_1/edge:wall|bottom/chord:7", 12.1338834765, 10.8838834765, 4},
    {"E hole_1/edge:wall|sink/chord:0", 12.1338834765, 9.11611652352, 7.5},
    {"E hole_1/edge:wall|sink/chord:1", 10.8838834765, 7.86611652352, 7.5},
    {"E hole_1/edge:wall|sink/chord:2", 9.11611652352, 7.86611652352, 7.5},
    {"E hole_1/edge:wall|sink/chord:3", 7.86611652352, 9.11611652352, 7.5},
    {"E hole_1/edge:wall|sink/chord:4", 7.86611652352, 10.8838834765, 7.5},
    {"E hole_1/edge:wall|sink/chord:5", 9.11611652352, 12.1338834765, 7.5},
    {"E hole_1/edge:wall|sink/chord:6", 10.8838834765, 12.1338834765, 7.5},
    {"E hole_1/edge:wall|sink/chord:7", 12.1338834765, 10.8838834765, 7.5},
    {"E hole_1/sink/seam:0", 12.6940771899, 7.30592281013, 8.8100005},
    {"E hole_1/sink/seam:1", 13.8100005, 10, 8.8100005},
    {"E hole_1/sink/seam:2", 10, 6.1899995, 8.8100005},
    {"E hole_1/sink/seam:3", 7.30592281013, 7.30592281013, 8.8100005},
    {"E hole_1/sink/seam:4", 6.1899995, 10, 8.8100005},
    {"E hole_1/sink/seam:5", 7.30592281013, 12.6940771899, 8.8100005},
    {"E hole_1/sink/seam:6", 10, 13.8100005, 8.8100005},
    {"E hole_1/sink/seam:7", 12.6940771899, 12.6940771899, 8.8100005},
    {"E hole_1/wall/seam:0", 11.767766953, 8.23223304703, 5.75},
    {"E hole_1/wall/seam:1", 12.5, 10, 5.75},
    {"E hole_1/wall/seam:2", 10, 7.5, 5.75},
    {"E hole_1/wall/seam:3", 8.23223304703, 8.23223304703, 5.75},
    {"E hole_1/wall/seam:4", 7.5, 10, 5.75},
    {"E hole_1/wall/seam:5", 8.23223304703, 11.767766953, 5.75},
    {"E hole_1/wall/seam:6", 10, 12.5, 5.75},
    {"E hole_1/wall/seam:7", 11.767766953, 11.767766953, 5.75},
    {"F hole_1/bottom/facet:0", 11.4225889843, 9.41074434901, 3.49928281748},
    {"F hole_1/bottom/facet:1", 10.589255651, 8.57741101568, 3.49928281748},
    {"F hole_1/bottom/facet:2", 9.41074434901, 8.57741101568, 3.49928281748},
    {"F hole_1/bottom/facet:3", 8.57741101568, 9.41074434901, 3.49928281748},
    {"F hole_1/bottom/facet:4", 8.57741101568, 10.589255651, 3.49928281748},
    {"F hole_1/bottom/facet:5", 9.41074434901, 11.4225889843, 3.49928281748},
    {"F hole_1/bottom/facet:6", 10.589255651, 11.4225889843, 3.49928281748},
    {"F hole_1/bottom/facet:7", 11.4225889843, 10.589255651, 3.49928281748},
    {"F hole_1/sink/facet:0", 13.3801914171, 8.59987887163, 8.96014057741},
    {"F hole_1/sink/facet:1", 11.4001211284, 6.61980858293, 8.96014057741},
    {"F hole_1/sink/facet:2", 8.59987887163, 6.61980858293, 8.96014057741},
    {"F hole_1/sink/facet:3", 6.61980858293, 8.59987887163, 8.96014057741},
    {"F hole_1/sink/facet:4", 6.61980858293, 11.4001211284, 8.96014057741},
    {"F hole_1/sink/facet:5", 8.59987887163, 13.3801914171, 8.96014057741},
    {"F hole_1/sink/facet:6", 11.4001211284, 13.3801914171, 8.96014057741},
    {"F hole_1/sink/facet:7", 13.3801914171, 11.4001211284, 8.96014057741},
    {"F hole_1/top", 10, 10, 10.120001},
    {"F hole_1/wall/facet:0", 12.1338834765, 9.11611652352, 5.75},
    {"F hole_1/wall/facet:1", 10.8838834765, 7.86611652352, 5.75},
    {"F hole_1/wall/facet:2", 9.11611652352, 7.86611652352, 5.75},
    {"F hole_1/wall/facet:3", 7.86611652352, 9.11611652352, 5.75},
    {"F hole_1/wall/facet:4", 7.86611652352, 10.8838834765, 5.75},
    {"F hole_1/wall/facet:5", 9.11611652352, 12.1338834765, 5.75},
    {"F hole_1/wall/facet:6", 10.8838834765, 12.1338834765, 5.75},
    {"F hole_1/wall/facet:7", 12.1338834765, 10.8838834765, 5.75},
};

const Place kTurnedLemon12[] = {
    {"E x/revolved:{0}/seam:0", 0.683012701892, -1, -0.183012701892},
    {"E x/revolved:{0}/seam:1", 0.366025403784, -1.36602540378, 0},
    {"E x/revolved:{0}/seam:10", 0.366025403784, 1.36602540378, 0},
    {"E x/revolved:{0}/seam:11", 0.5, -1, -0.5},
    {"E x/revolved:{0}/seam:12", 0.183012701892, -1.36602540378, -0.316987298108},
    {"E x/revolved:{0}/seam:13", 0.433012701892, -0.5, -0.75},
    {"E x/revolved:{0}/seam:14", 0.683012701892, -4.89858719659e-16, -0.683012701892},
    {"E x/revolved:{0}/seam:15", 0.433012701892, 0.5, -0.75},
    {"E x/revolved:{0}/seam:16", 0.5, 1, -0.5},
    {"E x/revolved:{0}/seam:17", 0.183012701892, 1.36602540378, -0.316987298108},
    {"E x/revolved:{0}/seam:18", 0.183012701892, -1, -0.683012701892},
    {"E x/revolved:{0}/seam:19", 1.3343489442e-16, -1.36602540378, -0.366025403784},
    {"E x/revolved:{0}/seam:2", 0.316987298108, -1.36602540378, -0.183012701892},
    {"E x/revolved:{0}/seam:20", 5.30287619362e-17, -0.5, -0.866025403784},
    {"E x/revolved:{0}/seam:21", 0.25, -4.89858719659e-16, -0.933012701892},
    {"E x/revolved:{0}/seam:22", 5.30287619362e-17, 0.5, -0.866025403784},
    {"E x/revolved:{0}/seam:23", 0.183012701892, 1, -0.683012701892},
    {"E x/revolved:{0}/seam:24", 1.3343489442e-16, 1.36602540378, -0.366025403784},
    {"E x/revolved:{0}/seam:25", -0.183012701892, -1, -0.683012701892},
    {"E x/revolved:{0}/seam:26", -0.183012701892, -1.36602540378, -0.316987298108},
    {"E x/revolved:{0}/seam:27", -0.433012701892, -0.5, -0.75},
    {"E x/revolved:{0}/seam:28", -0.25, -4.89858719659e-16, -0.933012701892},
    {"E x/revolved:{0}/seam:29", -0.433012701892, 0.5, -0.75},
    {"E x/revolved:{0}/seam:3", 0.75, -0.5, -0.433012701892},
    {"E x/revolved:{0}/seam:30", -0.183012701892, 1, -0.683012701892},
    {"E x/revolved:{0}/seam:31", -0.183012701892, 1.36602540378, -0.316987298108},
    {"E x/revolved:{0}/seam:32", -0.5, -1, -0.5},
    {"E x/revolved:{0}/seam:33", -0.316987298108, -1.36602540378, -0.183012701892},
    {"E x/revolved:{0}/seam:34", -0.75, -0.5, -0.433012701892},
    {"E x/revolved:{0}/seam:35", -0.683012701892, -4.89858719659e-16, -0.683012701892},
    {"E x/revolved:{0}/seam:36", -0.75, 0.5, -0.433012701892},
    {"E x/revolved:{0}/seam:37", -0.5, 1, -0.5},
    {"E x/revolved:{0}/seam:38", -0.316987298108, 1.36602540378, -0.183012701892},
    {"E x/revolved:{0}/seam:39", -0.683012701892, -1, -0.183012701892},
    {"E x/revolved:{0}/seam:4", 0.933012701892, -4.89858719659e-16, -0.25},
    {"E x/revolved:{0}/seam:40", -0.366025403784, -1.36602540378, -4.48251839151e-17},
    {"E x/revolved:{0}/seam:41", -0.866025403784, -0.5, -1.06057523872e-16},
    {"E x/revolved:{0}/seam:42", -0.933012701892, -4.89858719659e-16, -0.25},
    {"E x/revolved:{0}/seam:43", -0.866025403784, 0.5, -1.06057523872e-16},
    {"E x/revolved:{0}/seam:44", -0.683012701892, 1, -0.183012701892},
    {"E x/revolved:{0}/seam:45", -0.366025403784, 1.36602540378, -4.48251839151e-17},
    {"E x/revolved:{0}/seam:46", -0.683012701892, -1, 0.183012701892},
    {"E x/revolved:{0}/seam:47", -0.316987298108, -1.36602540378, 0.183012701892},
    {"E x/revolved:{0}/seam:48", -0.75, -0.5, 0.433012701892},
    {"E x/revolved:{0}/seam:49", -0.933012701892, -4.89858719659e-16, 0.25},
    {"E x/revolved:{0}/seam:5", 0.866025403784, -0.5, 0},
    {"E x/revolved:{0}/seam:50", -0.75, 0.5, 0.433012701892},
    {"E x/revolved:{0}/seam:51", -0.683012701892, 1, 0.183012701892},
    {"E x/revolved:{0}/seam:52", -0.316987298108, 1.36602540378, 0.183012701892},
    {"E x/revolved:{0}/seam:53", -0.5, -1, 0.5},
    {"E x/revolved:{0}/seam:54", -0.183012701892, -1.36602540378, 0.316987298108},
    {"E x/revolved:{0}/seam:55", -0.433012701892, -0.5, 0.75},
    {"E x/revolved:{0}/seam:56", -0.683012701892, -4.89858719659e-16, 0.683012701892},
    {"E x/revolved:{0}/seam:57", -0.433012701892, 0.5, 0.75},
    {"E x/revolved:{0}/seam:58", -0.5, 1, 0.5},
    {"E x/revolved:{0}/seam:59", -0.183012701892, 1.36602540378, 0.316987298108},
    {"E x/revolved:{0}/seam:6", 0.75, 0.5, -0.433012701892},
    {"E x/revolved:{0}/seam:60", -0.183012701892, -1, 0.683012701892},
    {"E x/revolved:{0}/seam:61", 4.37845265898e-17, -1.36602540378, 0.366025403784},
    {"E x/revolved:{0}/seam:62", -1.59086285809e-16, -0.5, 0.866025403784},
    {"E x/revolved:{0}/seam:63", -0.25, -4.89858719659e-16, 0.933012701892},
    {"E x/revolved:{0}/seam:64", -1.59086285809e-16, 0.5, 0.866025403784},
    {"E x/revolved:{0}/seam:65", -0.183012701892, 1, 0.683012701892},
    {"E x/revolved:{0}/seam:66", 4.37845265898e-17, 1.36602540378, 0.366025403784},
    {"E x/revolved:{0}/seam:67", 0.183012701892, -1, 0.683012701892},
    {"E x/revolved:{0}/seam:68", 0.183012701892, -1.36602540378, 0.316987298108},
    {"E x/revolved:{0}/seam:69", 0.433012701892, -0.5, 0.75},
    {"E x/revolved:{0}/seam:7", 0.683012701892, 1, -0.183012701892},
    {"E x/revolved:{0}/seam:70", 0.25, -4.89858719659e-16, 0.933012701892},
    {"E x/revolved:{0}/seam:71", 0.433012701892, 0.5, 0.75},
    {"E x/revolved:{0}/seam:72", 0.183012701892, 1, 0.683012701892},
    {"E x/revolved:{0}/seam:73", 0.183012701892, 1.36602540378, 0.316987298108},
    {"E x/revolved:{0}/seam:74", 0.5, -1, 0.5},
    {"E x/revolved:{0}/seam:75", 0.316987298108, -1.36602540378, 0.183012701892},
    {"E x/revolved:{0}/seam:76", 0.75, -0.5, 0.433012701892},
    {"E x/revolved:{0}/seam:77", 0.683012701892, -4.89858719659e-16, 0.683012701892},
    {"E x/revolved:{0}/seam:78", 0.75, 0.5, 0.433012701892},
    {"E x/revolved:{0}/seam:79", 0.5, 1, 0.5},
    {"E x/revolved:{0}/seam:8", 0.866025403784, 0.5, 0},
    {"E x/revolved:{0}/seam:80", 0.316987298108, 1.36602540378, 0.183012701892},
    {"E x/revolved:{0}/seam:81", 0.683012701892, -1, 0.183012701892},
    {"E x/revolved:{0}/seam:82", 0.933012701892, -4.89858719659e-16, 0.25},
    {"E x/revolved:{0}/seam:83", 0.683012701892, 1, 0.183012701892},
    {"E x/revolved:{0}/seam:9", 0.316987298108, 1.36602540378, -0.183012701892},
    {"F x/revolved:{0}/facet:0.0", 0.455341801261, -1.24401693586, -0.122008467928},
    {"F x/revolved:{0}/facet:0.1", 0.333333333333, -1.24401693586, -0.333333333333},
    {"F x/revolved:{0}/facet:0.10", 0.333333333333, -1.24401693586, 0.333333333333},
    {"F x/revolved:{0}/facet:0.11", 0.455341801261, -1.24401693586, 0.122008467928},
    {"F x/revolved:{0}/facet:0.2", 0.122008467928, -1.24401693586, -0.455341801261},
    {"F x/revolved:{0}/facet:0.3", -0.122008467928, -1.24401693586, -0.455341801261},
    {"F x/revolved:{0}/facet:0.4", -0.333333333333, -1.24401693586, -0.333333333333},
    {"F x/revolved:{0}/facet:0.5", -0.455341801261, -1.24401693586, -0.122008467928},
    {"F x/revolved:{0}/facet:0.6", -0.455341801261, -1.24401693586, 0.122008467928},
    {"F x/revolved:{0}/facet:0.7", -0.333333333333, -1.24401693586, 0.333333333333},
    {"F x/revolved:{0}/facet:0.8", -0.122008467928, -1.24401693586, 0.455341801261},
    {"F x/revolved:{0}/facet:0.9", 0.122008467928, -1.24401693586, 0.455341801261},
    {"F x/revolved:{0}/facet:1.0", 0.814458557658, -0.474216576937, -0.218233512793},
    {"F x/revolved:{0}/facet:1.1", 0.596225044865, -0.474216576937, -0.596225044865},
    {"F x/revolved:{0}/facet:1.10", 0.596225044865, -0.474216576937, 0.596225044865},
    {"F x/revolved:{0}/facet:1.11", 0.814458557658, -0.474216576937, 0.218233512793},
    {"F x/revolved:{0}/facet:1.2", 0.218233512793, -0.474216576937, -0.814458557658},
    {"F x/revolved:{0}/facet:1.3", -0.218233512793, -0.474216576937, -0.814458557658},
    {"F x/revolved:{0}/facet:1.4", -0.596225044865, -0.474216576937, -0.596225044865},
    {"F x/revolved:{0}/facet:1.5", -0.814458557658, -0.474216576937, -0.218233512793},
    {"F x/revolved:{0}/facet:1.6", -0.814458557658, -0.474216576937, 0.218233512793},
    {"F x/revolved:{0}/facet:1.7", -0.596225044865, -0.474216576937, 0.596225044865},
    {"F x/revolved:{0}/facet:1.8", -0.218233512793, -0.474216576937, 0.814458557658},
    {"F x/revolved:{0}/facet:1.9", 0.218233512793, -0.474216576937, 0.814458557658},
    {"F x/revolved:{0}/facet:2.0", 0.814458557658, 0.474216576937, -0.218233512793},
    {"F x/revolved:{0}/facet:2.1", 0.596225044865, 0.474216576937, -0.596225044865},
    {"F x/revolved:{0}/facet:2.10", 0.596225044865, 0.474216576937, 0.596225044865},
    {"F x/revolved:{0}/facet:2.11", 0.814458557658, 0.474216576937, 0.218233512793},
    {"F x/revolved:{0}/facet:2.2", 0.218233512793, 0.474216576937, -0.814458557658},
    {"F x/revolved:{0}/facet:2.3", -0.218233512793, 0.474216576937, -0.814458557658},
    {"F x/revolved:{0}/facet:2.4", -0.596225044865, 0.474216576937, -0.596225044865},
    {"F x/revolved:{0}/facet:2.5", -0.814458557658, 0.474216576937, -0.218233512793},
    {"F x/revolved:{0}/facet:2.6", -0.814458557658, 0.474216576937, 0.218233512793},
    {"F x/revolved:{0}/facet:2.7", -0.596225044865, 0.474216576937, 0.596225044865},
    {"F x/revolved:{0}/facet:2.8", -0.218233512793, 0.474216576937, 0.814458557658},
    {"F x/revolved:{0}/facet:2.9", 0.218233512793, 0.474216576937, 0.814458557658},
    {"F x/revolved:{0}/facet:3.0", 0.455341801261, 1.24401693586, -0.122008467928},
    {"F x/revolved:{0}/facet:3.1", 0.333333333333, 1.24401693586, -0.333333333333},
    {"F x/revolved:{0}/facet:3.10", 0.333333333333, 1.24401693586, 0.333333333333},
    {"F x/revolved:{0}/facet:3.11", 0.455341801261, 1.24401693586, 0.122008467928},
    {"F x/revolved:{0}/facet:3.2", 0.122008467928, 1.24401693586, -0.455341801261},
    {"F x/revolved:{0}/facet:3.3", -0.122008467928, 1.24401693586, -0.455341801261},
    {"F x/revolved:{0}/facet:3.4", -0.333333333333, 1.24401693586, -0.333333333333},
    {"F x/revolved:{0}/facet:3.5", -0.455341801261, 1.24401693586, -0.122008467928},
    {"F x/revolved:{0}/facet:3.6", -0.455341801261, 1.24401693586, 0.122008467928},
    {"F x/revolved:{0}/facet:3.7", -0.333333333333, 1.24401693586, 0.333333333333},
    {"F x/revolved:{0}/facet:3.8", -0.122008467928, 1.24401693586, 0.455341801261},
    {"F x/revolved:{0}/facet:3.9", 0.122008467928, 1.24401693586, 0.455341801261},
};
const Place kTurnedLemonQuarter12[] = {
    {"E x/edge:cap_end|cap_start", 2.22044604925e-16, 0, 0},
    {"E x/edge:cap_end|revolved:{0}/chord:0", 1.3343489442e-16, -1.36602540378, -0.366025403784},
    {"E x/edge:cap_end|revolved:{0}/chord:1", 5.30287619362e-17, -0.5, -0.866025403784},
    {"E x/edge:cap_end|revolved:{0}/chord:2", 5.30287619362e-17, 0.5, -0.866025403784},
    {"E x/edge:cap_end|revolved:{0}/chord:3", 1.3343489442e-16, 1.36602540378, -0.366025403784},
    {"E x/edge:cap_start|revolved:{0}/chord:0", 0.366025403784, -1.36602540378, 0},
    {"E x/edge:cap_start|revolved:{0}/chord:1", 0.866025403784, -0.5, 0},
    {"E x/edge:cap_start|revolved:{0}/chord:2", 0.866025403784, 0.5, 0},
    {"E x/edge:cap_start|revolved:{0}/chord:3", 0.366025403784, 1.36602540378, 0},
    {"E x/revolved:{0}/seam:0", 0.683012701892, -1, -0.183012701892},
    {"E x/revolved:{0}/seam:1", 0.316987298108, -1.36602540378, -0.183012701892},
    {"E x/revolved:{0}/seam:10", 0.683012701892, -4.89858719659e-16, -0.683012701892},
    {"E x/revolved:{0}/seam:11", 0.433012701892, 0.5, -0.75},
    {"E x/revolved:{0}/seam:12", 0.5, 1, -0.5},
    {"E x/revolved:{0}/seam:13", 0.183012701892, 1.36602540378, -0.316987298108},
    {"E x/revolved:{0}/seam:14", 0.183012701892, -1, -0.683012701892},
    {"E x/revolved:{0}/seam:15", 0.25, -4.89858719659e-16, -0.933012701892},
    {"E x/revolved:{0}/seam:16", 0.183012701892, 1, -0.683012701892},
    {"E x/revolved:{0}/seam:2", 0.75, -0.5, -0.433012701892},
    {"E x/revolved:{0}/seam:3", 0.933012701892, -4.89858719659e-16, -0.25},
    {"E x/revolved:{0}/seam:4", 0.75, 0.5, -0.433012701892},
    {"E x/revolved:{0}/seam:5", 0.683012701892, 1, -0.183012701892},
    {"E x/revolved:{0}/seam:6", 0.316987298108, 1.36602540378, -0.183012701892},
    {"E x/revolved:{0}/seam:7", 0.5, -1, -0.5},
    {"E x/revolved:{0}/seam:8", 0.183012701892, -1.36602540378, -0.316987298108},
    {"E x/revolved:{0}/seam:9", 0.433012701892, -0.5, -0.75},
    {"F x/cap_end", 1.3933597553e-16, -2.44763645572e-17, -0.390992597589},
    {"F x/cap_start", 0.390992597589, -4.89527291145e-17, 0},
    {"F x/revolved:{0}/facet:0.0", 0.455341801261, -1.24401693586, -0.122008467928},
    {"F x/revolved:{0}/facet:0.1", 0.333333333333, -1.24401693586, -0.333333333333},
    {"F x/revolved:{0}/facet:0.2", 0.122008467928, -1.24401693586, -0.455341801261},
    {"F x/revolved:{0}/facet:1.0", 0.814458557658, -0.474216576937, -0.218233512793},
    {"F x/revolved:{0}/facet:1.1", 0.596225044865, -0.474216576937, -0.596225044865},
    {"F x/revolved:{0}/facet:1.2", 0.218233512793, -0.474216576937, -0.814458557658},
    {"F x/revolved:{0}/facet:2.0", 0.814458557658, 0.474216576937, -0.218233512793},
    {"F x/revolved:{0}/facet:2.1", 0.596225044865, 0.474216576937, -0.596225044865},
    {"F x/revolved:{0}/facet:2.2", 0.218233512793, 0.474216576937, -0.814458557658},
    {"F x/revolved:{0}/facet:3.0", 0.455341801261, 1.24401693586, -0.122008467928},
    {"F x/revolved:{0}/facet:3.1", 0.333333333333, 1.24401693586, -0.333333333333},
    {"F x/revolved:{0}/facet:3.2", 0.122008467928, 1.24401693586, -0.455341801261},
};
const Place kTurnedApple12[] = {
    {"E x/revolved:{0}/seam:0", 0.933012701892, -2, -0.25},
    {"E x/revolved:{0}/seam:1", 0.5, -1.86602540378, 0},
    {"E x/revolved:{0}/seam:10", 2.79903810568, -4.89858719659e-16, -0.75},
    {"E x/revolved:{0}/seam:100", -1.29903810568, -1.86602540378, 0.75},
    {"E x/revolved:{0}/seam:101", -1.86602540378, -1.73205080757, 0.5},
    {"E x/revolved:{0}/seam:102", -2.04903810568, -1.36602540378, 1.18301270189},
    {"E x/revolved:{0}/seam:103", -2.54903810568, -1, 0.683012701892},
    {"E x/revolved:{0}/seam:104", -2.48205080757, -0.5, 1.43301270189},
    {"E x/revolved:{0}/seam:105", -2.79903810568, -4.89858719659e-16, 0.75},
    {"E x/revolved:{0}/seam:106", -2.48205080757, 0.5, 1.43301270189},
    {"E x/revolved:{0}/seam:107", -2.54903810568, 1, 0.683012701892},
    {"E x/revolved:{0}/seam:108", -2.04903810568, 1.36602540378, 1.18301270189},
    {"E x/revolved:{0}/seam:109", -1.86602540378, 1.73205080757, 0.5},
    {"E x/revolved:{0}/seam:11", 2.86602540378, -0.5, 0},
    {"E x/revolved:{0}/seam:110", -1.29903810568, 1.86602540378, 0.75},
    {"E x/revolved:{0}/seam:111", -0.933012701892, 2, 0.25},
    {"E x/revolved:{0}/seam:112", -0.433012701892, 1.86602540378, 0.25},
    {"E x/revolved:{0}/seam:113", -0.683012701892, -2, 0.683012701892},
    {"E x/revolved:{0}/seam:114", -0.25, -1.86602540378, 0.433012701892},
    {"E x/revolved:{0}/seam:115", -0.75, -1.86602540378, 1.29903810568},
    {"E x/revolved:{0}/seam:116", -1.36602540378, -1.73205080757, 1.36602540378},
    {"E x/revolved:{0}/seam:117", -1.18301270189, -1.36602540378, 2.04903810568},
    {"E x/revolved:{0}/seam:118", -1.86602540378, -1, 1.86602540378},
    {"E x/revolved:{0}/seam:119", -1.43301270189, -0.5, 2.48205080757},
    {"E x/revolved:{0}/seam:12", 2.48205080757, 0.5, -1.43301270189},
    {"E x/revolved:{0}/seam:120", -2.04903810568, -4.89858719659e-16, 2.04903810568},
    {"E x/revolved:{0}/seam:121", -1.43301270189, 0.5, 2.48205080757},
    {"E x/revolved:{0}/seam:122", -1.86602540378, 1, 1.86602540378},
    {"E x/revolved:{0}/seam:123", -1.18301270189, 1.36602540378, 2.04903810568},
    {"E x/revolved:{0}/seam:124", -1.36602540378, 1.73205080757, 1.36602540378},
    {"E x/revolved:{0}/seam:125", -0.75, 1.86602540378, 1.29903810568},
    {"E x/revolved:{0}/seam:126", -0.683012701892, 2, 0.683012701892},
    {"E x/revolved:{0}/seam:127", -0.25, 1.86602540378, 0.433012701892},
    {"E x/revolved:{0}/seam:128", -0.25, -2, 0.933012701892},
    {"E x/revolved:{0}/seam:129", 2.96729548683e-16, -1.86602540378, 0.5},
    {"E x/revolved:{0}/seam:13", 2.54903810568, 1, -0.683012701892},
    {"E x/revolved:{0}/seam:130", -2.75545529808e-16, -1.86602540378, 1.5},
    {"E x/revolved:{0}/seam:131", -0.5, -1.73205080757, 1.86602540378},
    {"E x/revolved:{0}/seam:132", -4.34631815617e-16, -1.36602540378, 2.36602540378},
    {"E x/revolved:{0}/seam:133", -0.683012701892, -1, 2.54903810568},
    {"E x/revolved:{0}/seam:134", -5.26480325553e-16, -0.5, 2.86602540378},
    {"E x/revolved:{0}/seam:135", -0.75, -4.89858719659e-16, 2.79903810568},
    {"E x/revolved:{0}/seam:136", -5.26480325553e-16, 0.5, 2.86602540378},
    {"E x/revolved:{0}/seam:137", -0.683012701892, 1, 2.54903810568},
    {"E x/revolved:{0}/seam:138", -4.34631815617e-16, 1.36602540378, 2.36602540378},
    {"E x/revolved:{0}/seam:139", -0.5, 1.73205080757, 1.86602540378},
    {"E x/revolved:{0}/seam:14", 2.86602540378, 0.5, 0},
    {"E x/revolved:{0}/seam:140", -2.75545529808e-16, 1.86602540378, 1.5},
    {"E x/revolved:{0}/seam:141", -0.25, 2, 0.933012701892},
    {"E x/revolved:{0}/seam:142", 1.30196094989e-16, 1.86602540378, 0.5},
    {"E x/revolved:{0}/seam:143", 0.25, -2, 0.933012701892},
    {"E x/revolved:{0}/seam:144", 0.25, -1.86602540378, 0.433012701892},
    {"E x/revolved:{0}/seam:145", 0.75, -1.86602540378, 1.29903810568},
    {"E x/revolved:{0}/seam:146", 0.5, -1.73205080757, 1.86602540378},
    {"E x/revolved:{0}/seam:147", 1.18301270189, -1.36602540378, 2.04903810568},
    {"E x/revolved:{0}/seam:148", 0.683012701892, -1, 2.54903810568},
    {"E x/revolved:{0}/seam:149", 1.43301270189, -0.5, 2.48205080757},
    {"E x/revolved:{0}/seam:15", 2.04903810568, 1.36602540378, -1.18301270189},
    {"E x/revolved:{0}/seam:150", 0.75, -4.89858719659e-16, 2.79903810568},
    {"E x/revolved:{0}/seam:151", 1.43301270189, 0.5, 2.48205080757},
    {"E x/revolved:{0}/seam:152", 0.683012701892, 1, 2.54903810568},
    {"E x/revolved:{0}/seam:153", 1.18301270189, 1.36602540378, 2.04903810568},
    {"E x/revolved:{0}/seam:154", 0.5, 1.73205080757, 1.86602540378},
    {"E x/revolved:{0}/seam:155", 0.75, 1.86602540378, 1.29903810568},
    {"E x/revolved:{0}/seam:156", 0.25, 2, 0.933012701892},
    {"E x/revolved:{0}/seam:157", 0.25, 1.86602540378, 0.433012701892},
    {"E x/revolved:{0}/seam:158", 0.683012701892, -2, 0.683012701892},
    {"E x/revolved:{0}/seam:159", 0.433012701892, -1.86602540378, 0.25},
    {"E x/revolved:{0}/seam:16", 1.86602540378, 1.73205080757, -0.5},
    {"E x/revolved:{0}/seam:160", 1.29903810568, -1.86602540378, 0.75},
    {"E x/revolved:{0}/seam:161", 1.36602540378, -1.73205080757, 1.36602540378},
    {"E x/revolved:{0}/seam:162", 2.04903810568, -1.36602540378, 1.18301270189},
    {"E x/revolved:{0}/seam:163", 1.86602540378, -1, 1.86602540378},
    {"E x/revolved:{0}/seam:164", 2.48205080757, -0.5, 1.43301270189},
    {"E x/revolved:{0}/seam:165", 2.04903810568, -4.89858719659e-16, 2.04903810568},
    {"E x/revolved:{0}/seam:166", 2.48205080757, 0.5, 1.43301270189},
    {"E x/revolved:{0}/seam:167", 1.86602540378, 1, 1.86602540378},
    {"E x/revolved:{0}/seam:168", 2.04903810568, 1.36602540378, 1.18301270189},
    {"E x/revolved:{0}/seam:169", 1.36602540378, 1.73205080757, 1.36602540378},
    {"E x/revolved:{0}/seam:17", 2.36602540378, 1.36602540378, 0},
    {"E x/revolved:{0}/seam:170", 1.29903810568, 1.86602540378, 0.75},
    {"E x/revolved:{0}/seam:171", 0.683012701892, 2, 0.683012701892},
    {"E x/revolved:{0}/seam:172", 0.433012701892, 1.86602540378, 0.25},
    {"E x/revolved:{0}/seam:173", 0.933012701892, -2, 0.25},
    {"E x/revolved:{0}/seam:174", 1.86602540378, -1.73205080757, 0.5},
    {"E x/revolved:{0}/seam:175", 2.54903810568, -1, 0.683012701892},
    {"E x/revolved:{0}/seam:176", 2.79903810568, -4.89858719659e-16, 0.75},
    {"E x/revolved:{0}/seam:177", 2.54903810568, 1, 0.683012701892},
    {"E x/revolved:{0}/seam:178", 1.86602540378, 1.73205080757, 0.5},
    {"E x/revolved:{0}/seam:179", 0.933012701892, 2, 0.25},
    {"E x/revolved:{0}/seam:18", 1.29903810568, 1.86602540378, -0.75},
    {"E x/revolved:{0}/seam:19", 0.933012701892, 2, -0.25},
    {"E x/revolved:{0}/seam:2", 0.433012701892, -1.86602540378, -0.25},
    {"E x/revolved:{0}/seam:20", 1.5, 1.86602540378, 0},
    {"E x/revolved:{0}/seam:21", 0.433012701892, 1.86602540378, -0.25},
    {"E x/revolved:{0}/seam:22", 0.5, 1.86602540378, 0},
    {"E x/revolved:{0}/seam:23", 0.683012701892, -2, -0.683012701892},
    {"E x/revolved:{0}/seam:24", 0.25, -1.86602540378, -0.433012701892},
    {"E x/revolved:{0}/seam:25", 0.75, -1.86602540378, -1.29903810568},
    {"E x/revolved:{0}/seam:26", 1.36602540378, -1.73205080757, -1.36602540378},
    {"E x/revolved:{0}/seam:27", 1.18301270189, -1.36602540378, -2.04903810568},
    {"E x/revolved:{0}/seam:28", 1.86602540378, -1, -1.86602540378},
    {"E x/revolved:{0}/seam:29", 1.43301270189, -0.5, -2.48205080757},
    {"E x/revolved:{0}/seam:3", 1.29903810568, -1.86602540378, -0.75},
    {"E x/revolved:{0}/seam:30", 2.04903810568, -4.89858719659e-16, -2.04903810568},
    {"E x/revolved:{0}/seam:31", 1.43301270189, 0.5, -2.48205080757},
    {"E x/revolved:{0}/seam:32", 1.86602540378, 1, -1.86602540378},
    {"E x/revolved:{0}/seam:33", 1.18301270189, 1.36602540378, -2.04903810568},
    {"E x/revolved:{0}/seam:34", 1.36602540378, 1.73205080757, -1.36602540378},
    {"E x/revolved:{0}/seam:35", 0.75, 1.86602540378, -1.29903810568},
    {"E x/revolved:{0}/seam:36", 0.683012701892, 2, -0.683012701892},
    {"E x/revolved:{0}/seam:37", 0.25, 1.86602540378, -0.433012701892},
    {"E x/revolved:{0}/seam:38", 0.25, -2, -0.933012701892},
    {"E x/revolved:{0}/seam:39", 4.19194228597e-16, -1.86602540378, -0.5},
    {"E x/revolved:{0}/seam:4", 1.86602540378, -1.73205080757, -0.5},
    {"E x/revolved:{0}/seam:40", 9.18485099361e-17, -1.86602540378, -1.5},
    {"E x/revolved:{0}/seam:41", 0.5, -1.73205080757, -1.86602540378},
    {"E x/revolved:{0}/seam:42", 1.44877271872e-16, -1.36602540378, -2.36602540378},
    {"E x/revolved:{0}/seam:43", 0.683012701892, -1, -2.54903810568},
    {"E x/revolved:{0}/seam:44", 1.75493441851e-16, -0.5, -2.86602540378},
    {"E x/revolved:{0}/seam:45", 0.75, -4.89858719659e-16, -2.79903810568},
    {"E x/revolved:{0}/seam:46", 1.75493441851e-16, 0.5, -2.86602540378},
    {"E x/revolved:{0}/seam:47", 0.683012701892, 1, -2.54903810568},
    {"E x/revolved:{0}/seam:48", 1.44877271872e-16, 1.36602540378, -2.36602540378},
    {"E x/revolved:{0}/seam:49", 0.5, 1.73205080757, -1.86602540378},
    {"E x/revolved:{0}/seam:5", 1.5, -1.86602540378, 0},
    {"E x/revolved:{0}/seam:50", 9.18485099361e-17, 1.86602540378, -1.5},
    {"E x/revolved:{0}/seam:51", 0.25, 2, -0.933012701892},
    {"E x/revolved:{0}/seam:52", 2.52660774904e-16, 1.86602540378, -0.5},
    {"E x/revolved:{0}/seam:53", -0.25, -2, -0.933012701892},
    {"E x/revolved:{0}/seam:54", -0.25, -1.86602540378, -0.433012701892},
    {"E x/revolved:{0}/seam:55", -0.75, -1.86602540378, -1.29903810568},
    {"E x/revolved:{0}/seam:56", -0.5, -1.73205080757, -1.86602540378},
    {"E x/revolved:{0}/seam:57", -1.18301270189, -1.36602540378, -2.04903810568},
    {"E x/revolved:{0}/seam:58", -0.683012701892, -1, -2.54903810568},
    {"E x/revolved:{0}/seam:59", -1.43301270189, -0.5, -2.48205080757},
    {"E x/revolved:{0}/seam:6", 2.04903810568, -1.36602540378, -1.18301270189},
    {"E x/revolved:{0}/seam:60", -0.75, -4.89858719659e-16, -2.79903810568},
    {"E x/revolved:{0}/seam:61", -1.43301270189, 0.5, -2.48205080757},
    {"E x/revolved:{0}/seam:62", -0.683012701892, 1, -2.54903810568},
    {"E x/revolved:{0}/seam:63", -1.18301270189, 1.36602540378, -2.04903810568},
    {"E x/revolved:{0}/seam:64", -0.5, 1.73205080757, -1.86602540378},
    {"E x/revolved:{0}/seam:65", -0.75, 1.86602540378, -1.29903810568},
    {"E x/revolved:{0}/seam:66", -0.25, 2, -0.933012701892},
    {"E x/revolved:{0}/seam:67", -0.25, 1.86602540378, -0.433012701892},
    {"E x/revolved:{0}/seam:68", -0.683012701892, -2, -0.683012701892},
    {"E x/revolved:{0}/seam:69", -0.433012701892, -1.86602540378, -0.25},
    {"E x/revolved:{0}/seam:7", 2.54903810568, -1, -0.683012701892},
    {"E x/revolved:{0}/seam:70", -1.29903810568, -1.86602540378, -0.75},
    {"E x/revolved:{0}/seam:71", -1.36602540378, -1.73205080757, -1.36602540378},
    {"E x/revolved:{0}/seam:72", -2.04903810568, -1.36602540378, -1.18301270189},
    {"E x/revolved:{0}/seam:73", -1.86602540378, -1, -1.86602540378},
    {"E x/revolved:{0}/seam:74", -2.48205080757, -0.5, -1.43301270189},
    {"E x/revolved:{0}/seam:75", -2.04903810568, -4.89858719659e-16, -2.04903810568},
    {"E x/revolved:{0}/seam:76", -2.48205080757, 0.5, -1.43301270189},
    {"E x/revolved:{0}/seam:77", -1.86602540378, 1, -1.86602540378},
    {"E x/revolved:{0}/seam:78", -2.04903810568, 1.36602540378, -1.18301270189},
    {"E x/revolved:{0}/seam:79", -1.36602540378, 1.73205080757, -1.36602540378},
    {"E x/revolved:{0}/seam:8", 2.36602540378, -1.36602540378, 0},
    {"E x/revolved:{0}/seam:80", -1.29903810568, 1.86602540378, -0.75},
    {"E x/revolved:{0}/seam:81", -0.683012701892, 2, -0.683012701892},
    {"E x/revolved:{0}/seam:82", -0.433012701892, 1.86602540378, -0.25},
    {"E x/revolved:{0}/seam:83", -0.933012701892, -2, -0.25},
    {"E x/revolved:{0}/seam:84", -0.5, -1.86602540378, -6.12323399574e-17},
    {"E x/revolved:{0}/seam:85", -1.5, -1.86602540378, -1.83697019872e-16},
    {"E x/revolved:{0}/seam:86", -1.86602540378, -1.73205080757, -0.5},
    {"E x/revolved:{0}/seam:87", -2.36602540378, -1.36602540378, -2.89754543745e-16},
    {"E x/revolved:{0}/seam:88", -2.54903810568, -1, -0.683012701892},
    {"E x/revolved:{0}/seam:89", -2.86602540378, -0.5, -3.50986883702e-16},
    {"E x/revolved:{0}/seam:9", 2.48205080757, -0.5, -1.43301270189},
    {"E x/revolved:{0}/seam:90", -2.79903810568, -4.89858719659e-16, -0.75},
    {"E x/revolved:{0}/seam:91", -2.86602540378, 0.5, -3.50986883702e-16},
    {"E x/revolved:{0}/seam:92", -2.54903810568, 1, -0.683012701892},
    {"E x/revolved:{0}/seam:93", -2.36602540378, 1.36602540378, -2.89754543745e-16},
    {"E x/revolved:{0}/seam:94", -1.86602540378, 1.73205080757, -0.5},
    {"E x/revolved:{0}/seam:95", -1.5, 1.86602540378, -1.83697019872e-16},
    {"E x/revolved:{0}/seam:96", -0.933012701892, 2, -0.25},
    {"E x/revolved:{0}/seam:97", -0.5, 1.86602540378, -6.12323399574e-17},
    {"E x/revolved:{0}/seam:98", -0.933012701892, -2, 0.25},
    {"E x/revolved:{0}/seam:99", -0.433012701892, -1.86602540378, 0.25},
    {"F x/revolved:{0}/facet:0.0", 0.622008467928, -1.91068360252, -0.166666666667},
    {"F x/revolved:{0}/facet:0.1", 0.455341801261, -1.91068360252, -0.455341801261},
    {"F x/revolved:{0}/facet:0.10", 0.455341801261, -1.91068360252, 0.455341801261},
    {"F x/revolved:{0}/facet:0.11", 0.622008467928, -1.91068360252, 0.166666666667},
    {"F x/revolved:{0}/facet:0.2", 0.166666666667, -1.91068360252, -0.622008467928},
    {"F x/revolved:{0}/facet:0.3", -0.166666666667, -1.91068360252, -0.622008467928},
    {"F x/revolved:{0}/facet:0.4", -0.455341801261, -1.91068360252, -0.455341801261},
    {"F x/revolved:{0}/facet:0.5", -0.622008467928, -1.91068360252, -0.166666666667},
    {"F x/revolved:{0}/facet:0.6", -0.622008467928, -1.91068360252, 0.166666666667},
    {"F x/revolved:{0}/facet:0.7", -0.455341801261, -1.91068360252, 0.455341801261},
    {"F x/revolved:{0}/facet:0.8", -0.166666666667, -1.91068360252, 0.622008467928},
    {"F x/revolved:{0}/facet:0.9", 0.166666666667, -1.91068360252, 0.622008467928},
    {"F x/revolved:{0}/facet:1.0", 1.45135309183, -1.85113933754, -0.388888888889},
    {"F x/revolved:{0}/facet:1.1", 1.06246420294, -1.85113933754, -1.06246420294},
    {"F x/revolved:{0}/facet:1.10", 1.06246420294, -1.85113933754, 1.06246420294},
    {"F x/revolved:{0}/facet:1.11", 1.45135309183, -1.85113933754, 0.388888888889},
    {"F x/revolved:{0}/facet:1.2", 0.388888888889, -1.85113933754, -1.45135309183},
    {"F x/revolved:{0}/facet:1.3", -0.388888888889, -1.85113933754, -1.45135309183},
    {"F x/revolved:{0}/facet:1.4", -1.06246420294, -1.85113933754, -1.06246420294},
    {"F x/revolved:{0}/facet:1.5", -1.45135309183, -1.85113933754, -0.388888888889},
    {"F x/revolved:{0}/facet:1.6", -1.45135309183, -1.85113933754, 0.388888888889},
    {"F x/revolved:{0}/facet:1.7", -1.06246420294, -1.85113933754, 1.06246420294},
    {"F x/revolved:{0}/facet:1.8", -0.388888888889, -1.85113933754, 1.45135309183},
    {"F x/revolved:{0}/facet:1.9", 0.388888888889, -1.85113933754, 1.45135309183},
    {"F x/revolved:{0}/facet:2.0", 2.22514216018, -1.34715062811, -0.596225044865},
    {"F x/revolved:{0}/facet:2.1", 1.62891711532, -1.34715062811, -1.62891711532},
    {"F x/revolved:{0}/facet:2.10", 1.62891711532, -1.34715062811, 1.62891711532},
    {"F x/revolved:{0}/facet:2.11", 2.22514216018, -1.34715062811, 0.596225044865},
    {"F x/revolved:{0}/facet:2.2", 0.596225044865, -1.34715062811, -2.22514216018},
    {"F x/revolved:{0}/facet:2.3", -0.596225044865, -1.34715062811, -2.22514216018},
    {"F x/revolved:{0}/facet:2.4", -1.62891711532, -1.34715062811, -1.62891711532},
    {"F x/revolved:{0}/facet:2.5", -2.22514216018, -1.34715062811, -0.596225044865},
    {"F x/revolved:{0}/facet:2.6", -2.22514216018, -1.34715062811, 0.596225044865},
    {"F x/revolved:{0}/facet:2.7", -1.62891711532, -1.34715062811, 1.62891711532},
    {"F x/revolved:{0}/facet:2.8", -0.596225044865, -1.34715062811, 2.22514216018},
    {"F x/revolved:{0}/facet:2.9", 0.596225044865, -1.34715062811, 2.22514216018},
    {"F x/revolved:{0}/facet:3.0", 2.67598584656, -0.49220903648, -0.717028246542},
    {"F x/revolved:{0}/facet:3.1", 1.95895760001, -0.49220903648, -1.95895760001},
    {"F x/revolved:{0}/facet:3.10", 1.95895760001, -0.49220903648, 1.95895760001},
    {"F x/revolved:{0}/facet:3.11", 2.67598584656, -0.49220903648, 0.717028246542},
    {"F x/revolved:{0}/facet:3.2", 0.717028246542, -0.49220903648, -2.67598584656},
    {"F x/revolved:{0}/facet:3.3", -0.717028246542, -0.49220903648, -2.67598584656},
    {"F x/revolved:{0}/facet:3.4", -1.95895760001, -0.49220903648, -1.95895760001},
    {"F x/revolved:{0}/facet:3.5", -2.67598584656, -0.49220903648, -0.717028246542},
    {"F x/revolved:{0}/facet:3.6", -2.67598584656, -0.49220903648, 0.717028246542},
    {"F x/revolved:{0}/facet:3.7", -1.95895760001, -0.49220903648, 1.95895760001},
    {"F x/revolved:{0}/facet:3.8", -0.717028246542, -0.49220903648, 2.67598584656},
    {"F x/revolved:{0}/facet:3.9", 0.717028246542, -0.49220903648, 2.67598584656},
    {"F x/revolved:{0}/facet:4.0", 2.67598584656, 0.49220903648, -0.717028246542},
    {"F x/revolved:{0}/facet:4.1", 1.95895760001, 0.49220903648, -1.95895760001},
    {"F x/revolved:{0}/facet:4.10", 1.95895760001, 0.49220903648, 1.95895760001},
    {"F x/revolved:{0}/facet:4.11", 2.67598584656, 0.49220903648, 0.717028246542},
    {"F x/revolved:{0}/facet:4.2", 0.717028246542, 0.49220903648, -2.67598584656},
    {"F x/revolved:{0}/facet:4.3", -0.717028246542, 0.49220903648, -2.67598584656},
    {"F x/revolved:{0}/facet:4.4", -1.95895760001, 0.49220903648, -1.95895760001},
    {"F x/revolved:{0}/facet:4.5", -2.67598584656, 0.49220903648, -0.717028246542},
    {"F x/revolved:{0}/facet:4.6", -2.67598584656, 0.49220903648, 0.717028246542},
    {"F x/revolved:{0}/facet:4.7", -1.95895760001, 0.49220903648, 1.95895760001},
    {"F x/revolved:{0}/facet:4.8", -0.717028246542, 0.49220903648, 2.67598584656},
    {"F x/revolved:{0}/facet:4.9", 0.717028246542, 0.49220903648, 2.67598584656},
    {"F x/revolved:{0}/facet:5.0", 2.22514216018, 1.34715062811, -0.596225044865},
    {"F x/revolved:{0}/facet:5.1", 1.62891711532, 1.34715062811, -1.62891711532},
    {"F x/revolved:{0}/facet:5.10", 1.62891711532, 1.34715062811, 1.62891711532},
    {"F x/revolved:{0}/facet:5.11", 2.22514216018, 1.34715062811, 0.596225044865},
    {"F x/revolved:{0}/facet:5.2", 0.596225044865, 1.34715062811, -2.22514216018},
    {"F x/revolved:{0}/facet:5.3", -0.596225044865, 1.34715062811, -2.22514216018},
    {"F x/revolved:{0}/facet:5.4", -1.62891711532, 1.34715062811, -1.62891711532},
    {"F x/revolved:{0}/facet:5.5", -2.22514216018, 1.34715062811, -0.596225044865},
    {"F x/revolved:{0}/facet:5.6", -2.22514216018, 1.34715062811, 0.596225044865},
    {"F x/revolved:{0}/facet:5.7", -1.62891711532, 1.34715062811, 1.62891711532},
    {"F x/revolved:{0}/facet:5.8", -0.596225044865, 1.34715062811, 2.22514216018},
    {"F x/revolved:{0}/facet:5.9", 0.596225044865, 1.34715062811, 2.22514216018},
    {"F x/revolved:{0}/facet:6.0", 1.45135309183, 1.85113933754, -0.388888888889},
    {"F x/revolved:{0}/facet:6.1", 1.06246420294, 1.85113933754, -1.06246420294},
    {"F x/revolved:{0}/facet:6.10", 1.06246420294, 1.85113933754, 1.06246420294},
    {"F x/revolved:{0}/facet:6.11", 1.45135309183, 1.85113933754, 0.388888888889},
    {"F x/revolved:{0}/facet:6.2", 0.388888888889, 1.85113933754, -1.45135309183},
    {"F x/revolved:{0}/facet:6.3", -0.388888888889, 1.85113933754, -1.45135309183},
    {"F x/revolved:{0}/facet:6.4", -1.06246420294, 1.85113933754, -1.06246420294},
    {"F x/revolved:{0}/facet:6.5", -1.45135309183, 1.85113933754, -0.388888888889},
    {"F x/revolved:{0}/facet:6.6", -1.45135309183, 1.85113933754, 0.388888888889},
    {"F x/revolved:{0}/facet:6.7", -1.06246420294, 1.85113933754, 1.06246420294},
    {"F x/revolved:{0}/facet:6.8", -0.388888888889, 1.85113933754, 1.45135309183},
    {"F x/revolved:{0}/facet:6.9", 0.388888888889, 1.85113933754, 1.45135309183},
    {"F x/revolved:{0}/facet:7.0", 0.622008467928, 1.91068360252, -0.166666666667},
    {"F x/revolved:{0}/facet:7.1", 0.455341801261, 1.91068360252, -0.455341801261},
    {"F x/revolved:{0}/facet:7.10", 0.455341801261, 1.91068360252, 0.455341801261},
    {"F x/revolved:{0}/facet:7.11", 0.622008467928, 1.91068360252, 0.166666666667},
    {"F x/revolved:{0}/facet:7.2", 0.166666666667, 1.91068360252, -0.622008467928},
    {"F x/revolved:{0}/facet:7.3", -0.166666666667, 1.91068360252, -0.622008467928},
    {"F x/revolved:{0}/facet:7.4", -0.455341801261, 1.91068360252, -0.455341801261},
    {"F x/revolved:{0}/facet:7.5", -0.622008467928, 1.91068360252, -0.166666666667},
    {"F x/revolved:{0}/facet:7.6", -0.622008467928, 1.91068360252, 0.166666666667},
    {"F x/revolved:{0}/facet:7.7", -0.455341801261, 1.91068360252, 0.455341801261},
    {"F x/revolved:{0}/facet:7.8", -0.166666666667, 1.91068360252, 0.622008467928},
    {"F x/revolved:{0}/facet:7.9", 0.166666666667, 1.91068360252, 0.622008467928},
};

const Place kTurnedOgive12[] = {
    {"E x/edge:revolved:{0}|revolved:{2}/chord:0", 1.86602540378, 0, -0.5},
    {"E x/edge:revolved:{0}|revolved:{2}/chord:1", 1.36602540378, 0, -1.36602540378},
    {"E x/edge:revolved:{0}|revolved:{2}/chord:10", 1.36602540378, 0, 1.36602540378},
    {"E x/edge:revolved:{0}|revolved:{2}/chord:11", 1.86602540378, 0, 0.5},
    {"E x/edge:revolved:{0}|revolved:{2}/chord:2", 0.5, 0, -1.86602540378},
    {"E x/edge:revolved:{0}|revolved:{2}/chord:3", -0.5, 0, -1.86602540378},
    {"E x/edge:revolved:{0}|revolved:{2}/chord:4", -1.36602540378, 0, -1.36602540378},
    {"E x/edge:revolved:{0}|revolved:{2}/chord:5", -1.86602540378, 0, -0.5},
    {"E x/edge:revolved:{0}|revolved:{2}/chord:6", -1.86602540378, 0, 0.5},
    {"E x/edge:revolved:{0}|revolved:{2}/chord:7", -1.36602540378, 0, 1.36602540378},
    {"E x/edge:revolved:{0}|revolved:{2}/chord:8", -0.5, 0, 1.86602540378},
    {"E x/edge:revolved:{0}|revolved:{2}/chord:9", 0.5, 0, 1.86602540378},
    {"E x/revolved:{0}/seam:0", 1.50347897121, 1.11803398875, -0.86803398875},
    {"E x/revolved:{0}/seam:1", 1.37352154493, 2.2360679775, -0.36803398875},
    {"E x/revolved:{0}/seam:10", 2.67115769555e-16, 3.11803398875, -0.7360679775},
    {"E x/revolved:{0}/seam:11", -0.86803398875, 1.11803398875, -1.50347897121},
    {"E x/revolved:{0}/seam:12", -0.36803398875, 2.2360679775, -1.37352154493},
    {"E x/revolved:{0}/seam:13", -0.36803398875, 3.11803398875, -0.637453567427},
    {"E x/revolved:{0}/seam:14", -1.50347897121, 1.11803398875, -0.86803398875},
    {"E x/revolved:{0}/seam:15", -1.00548755618, 2.2360679775, -1.00548755618},
    {"E x/revolved:{0}/seam:16", -0.637453567427, 3.11803398875, -0.36803398875},
    {"E x/revolved:{0}/seam:17", -1.7360679775, 1.11803398875, -2.12607009175e-16},
    {"E x/revolved:{0}/seam:18", -1.37352154493, 2.2360679775, -0.36803398875},
    {"E x/revolved:{0}/seam:19", -0.7360679775, 3.11803398875, -9.014232926e-17},
    {"E x/revolved:{0}/seam:2", 1.7360679775, 1.11803398875, 0},
    {"E x/revolved:{0}/seam:20", -1.50347897121, 1.11803398875, 0.86803398875},
    {"E x/revolved:{0}/seam:21", -1.37352154493, 2.2360679775, 0.36803398875},
    {"E x/revolved:{0}/seam:22", -0.637453567427, 3.11803398875, 0.36803398875},
    {"E x/revolved:{0}/seam:23", -0.86803398875, 1.11803398875, 1.50347897121},
    {"E x/revolved:{0}/seam:24", -1.00548755618, 2.2360679775, 1.00548755618},
    {"E x/revolved:{0}/seam:25", -0.36803398875, 3.11803398875, 0.637453567427},
    {"E x/revolved:{0}/seam:26", -3.18910513762e-16, 1.11803398875, 1.7360679775},
    {"E x/revolved:{0}/seam:27", -0.36803398875, 2.2360679775, 1.37352154493},
    {"E x/revolved:{0}/seam:28", 8.6831111035e-17, 3.11803398875, 0.7360679775},
    {"E x/revolved:{0}/seam:29", 0.86803398875, 1.11803398875, 1.50347897121},
    {"E x/revolved:{0}/seam:3", 0.637453567427, 3.11803398875, -0.36803398875},
    {"E x/revolved:{0}/seam:30", 0.36803398875, 2.2360679775, 1.37352154493},
    {"E x/revolved:{0}/seam:31", 0.36803398875, 3.11803398875, 0.637453567427},
    {"E x/revolved:{0}/seam:32", 1.50347897121, 1.11803398875, 0.86803398875},
    {"E x/revolved:{0}/seam:33", 1.00548755618, 2.2360679775, 1.00548755618},
    {"E x/revolved:{0}/seam:34", 0.637453567427, 3.11803398875, 0.36803398875},
    {"E x/revolved:{0}/seam:35", 1.37352154493, 2.2360679775, 0.36803398875},
    {"E x/revolved:{0}/seam:4", 0.7360679775, 3.11803398875, 0},
    {"E x/revolved:{0}/seam:5", 0.86803398875, 1.11803398875, -1.50347897121},
    {"E x/revolved:{0}/seam:6", 1.00548755618, 2.2360679775, -1.00548755618},
    {"E x/revolved:{0}/seam:7", 0.36803398875, 3.11803398875, -0.637453567427},
    {"E x/revolved:{0}/seam:8", 1.06303504587e-16, 1.11803398875, -1.7360679775},
    {"E x/revolved:{0}/seam:9", 0.36803398875, 2.2360679775, -1.37352154493},
    {"F x/revolved:{0}/facet:0.0", 1.6322525882, 1.06137626649, -0.437360762851},
    {"F x/revolved:{0}/facet:0.1", 1.19489182535, 1.06137626649, -1.19489182535},
    {"F x/revolved:{0}/facet:0.10", 1.19489182535, 1.06137626649, 1.19489182535},
    {"F x/revolved:{0}/facet:0.11", 1.6322525882, 1.06137626649, 0.437360762851},
    {"F x/revolved:{0}/facet:0.2", 0.437360762851, 1.06137626649, -1.6322525882},
    {"F x/revolved:{0}/facet:0.3", -0.437360762851, 1.06137626649, -1.6322525882},
    {"F x/revolved:{0}/facet:0.4", -1.19489182535, 1.06137626649, -1.19489182535},
    {"F x/revolved:{0}/facet:0.5", -1.6322525882, 1.06137626649, -0.437360762851},
    {"F x/revolved:{0}/facet:0.6", -1.6322525882, 1.06137626649, 0.437360762851},
    {"F x/revolved:{0}/facet:0.7", -1.19489182535, 1.06137626649, 1.19489182535},
    {"F x/revolved:{0}/facet:0.8", -0.437360762851, 1.06137626649, 1.6322525882},
    {"F x/revolved:{0}/facet:0.9", 0.437360762851, 1.06137626649, 1.6322525882},
    {"F x/revolved:{0}/facet:1.0", 0.915681029951, 2.82404531833, -0.2453559925},
    {"F x/revolved:{0}/facet:1.1", 0.670325037451, 2.82404531833, -0.670325037451},
    {"F x/revolved:{0}/facet:1.10", 0.670325037451, 2.82404531833, 0.670325037451},
    {"F x/revolved:{0}/facet:1.11", 0.915681029951, 2.82404531833, 0.2453559925},
    {"F x/revolved:{0}/facet:1.2", 0.2453559925, 2.82404531833, -0.915681029951},
    {"F x/revolved:{0}/facet:1.3", -0.2453559925, 2.82404531833, -0.915681029951},
    {"F x/revolved:{0}/facet:1.4", -0.670325037451, 2.82404531833, -0.670325037451},
    {"F x/revolved:{0}/facet:1.5", -0.915681029951, 2.82404531833, -0.2453559925},
    {"F x/revolved:{0}/facet:1.6", -0.915681029951, 2.82404531833, 0.2453559925},
    {"F x/revolved:{0}/facet:1.7", -0.670325037451, 2.82404531833, 0.670325037451},
    {"F x/revolved:{0}/facet:1.8", -0.2453559925, 2.82404531833, 0.915681029951},
    {"F x/revolved:{0}/facet:1.9", 0.2453559925, 2.82404531833, 0.915681029951},
    {"F x/revolved:{2}", -3.23815048849e-17, 0, 6.29482353029e-17},
};

// Base flanges, "sheetmetal_1", master's at 8fea3e9d (its cross-section's polygon extruded, each
// bend cut into its bendSegments chords): "{k}" is the k-th entity the build made, master's k-th
// line of the polygon, made anew in each build (so these names never lasted from one build to the
// next; Ruling 28 names a flange after its sketch instead, and of these names only the caps' are
// still a flange's). An L of lines (0, 0), (50, 0), (50, 30), 2 thick, an inside radius of 1, 20
// wide, at 8 chords a bend, and flipped at 2; a Z (0, 0), (40, 0), (40, 30), (80, 30) as thick, at
// 2; a 60-degree bend (0, 0), (40, 0), (55, 25.98...), 1 thick, a radius of 2, 10 wide, at 8; and
// an L (0, 0), (40, 0), (40, 25) 1.5 thick, a radius of 2, 30 wide, at 2, on the YZ plane at
// x = 100 (its x along the world's y).
const Place kSheetL[] = {
    {"E sheetmetal_1/edge:cap_bottom|side:{0}", 23.5, 0, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{10}", 49, 30, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{11}", 48, 16.5, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{12}", 47.9903926402, 2.90245483899, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{13}", 47.9523324065, 2.71111312281, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{14}", 47.8776745724, 2.53087316731, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{15}", 47.7692881967, 2.3686614929, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{16}", 47.6313385071, 2.23071180326, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{17}", 47.4691268327, 2.12232542759, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{18}", 47.2888868772, 2.04766759354, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{19}", 47.097545161, 2.0096073598, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{1}", 47.292635483, 0.0288220793952, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{20}", 23.5, 2, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{21}", 0, 1, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{2}", 47.8666606316, 0.143002780628, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{3}", 48.4073804981, 0.366976282779, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{4}", 48.8940155213, 0.692135409766, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{5}", 49.3078645902, 1.10598447869, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{6}", 49.6330237172, 1.59261950192, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{7}", 49.8569972194, 2.13333936843, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{8}", 49.9711779206, 2.70736451698, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{9}", 50, 16.5, 0},
    {"E sheetmetal_1/edge:cap_top|side:{0}", 23.5, 0, 20},
    {"E sheetmetal_1/edge:cap_top|side:{10}", 49, 30, 20},
    {"E sheetmetal_1/edge:cap_top|side:{11}", 48, 16.5, 20},
    {"E sheetmetal_1/edge:cap_top|side:{12}", 47.9903926402, 2.90245483899, 20},
    {"E sheetmetal_1/edge:cap_top|side:{13}", 47.9523324065, 2.71111312281, 20},
    {"E sheetmetal_1/edge:cap_top|side:{14}", 47.8776745724, 2.53087316731, 20},
    {"E sheetmetal_1/edge:cap_top|side:{15}", 47.7692881967, 2.3686614929, 20},
    {"E sheetmetal_1/edge:cap_top|side:{16}", 47.6313385071, 2.23071180326, 20},
    {"E sheetmetal_1/edge:cap_top|side:{17}", 47.4691268327, 2.12232542759, 20},
    {"E sheetmetal_1/edge:cap_top|side:{18}", 47.2888868772, 2.04766759354, 20},
    {"E sheetmetal_1/edge:cap_top|side:{19}", 47.097545161, 2.0096073598, 20},
    {"E sheetmetal_1/edge:cap_top|side:{1}", 47.292635483, 0.0288220793952, 20},
    {"E sheetmetal_1/edge:cap_top|side:{20}", 23.5, 2, 20},
    {"E sheetmetal_1/edge:cap_top|side:{21}", 0, 1, 20},
    {"E sheetmetal_1/edge:cap_top|side:{2}", 47.8666606316, 0.143002780628, 20},
    {"E sheetmetal_1/edge:cap_top|side:{3}", 48.4073804981, 0.366976282779, 20},
    {"E sheetmetal_1/edge:cap_top|side:{4}", 48.8940155213, 0.692135409766, 20},
    {"E sheetmetal_1/edge:cap_top|side:{5}", 49.3078645902, 1.10598447869, 20},
    {"E sheetmetal_1/edge:cap_top|side:{6}", 49.6330237172, 1.59261950192, 20},
    {"E sheetmetal_1/edge:cap_top|side:{7}", 49.8569972194, 2.13333936843, 20},
    {"E sheetmetal_1/edge:cap_top|side:{8}", 49.9711779206, 2.70736451698, 20},
    {"E sheetmetal_1/edge:cap_top|side:{9}", 50, 16.5, 20},
    {"E sheetmetal_1/edge:side:{0}|side:{1}", 47, 0, 10},
    {"E sheetmetal_1/edge:side:{10}|side:{11}", 48, 30, 10},
    {"E sheetmetal_1/edge:side:{11}|side:{12}", 48, 3, 10},
    {"E sheetmetal_1/edge:side:{12}|side:{13}", 47.9807852804, 2.80490967798, 10},
    {"E sheetmetal_1/edge:side:{13}|side:{14}", 47.9238795325, 2.61731656763, 10},
    {"E sheetmetal_1/edge:side:{14}|side:{15}", 47.8314696123, 2.44442976698, 10},
    {"E sheetmetal_1/edge:side:{15}|side:{16}", 47.7071067812, 2.29289321881, 10},
    {"E sheetmetal_1/edge:side:{16}|side:{17}", 47.555570233, 2.1685303877, 10},
    {"E sheetmetal_1/edge:side:{17}|side:{18}", 47.3826834324, 2.07612046749, 10},
    {"E sheetmetal_1/edge:side:{18}|side:{19}", 47.195090322, 2.0192147196, 10},
    {"E sheetmetal_1/edge:side:{19}|side:{20}", 47, 2, 10},
    {"E sheetmetal_1/edge:side:{1}|side:{2}", 47.585270966, 0.0576441587903, 10},
    {"E sheetmetal_1/edge:side:{20}|side:{21}", 0, 2, 10},
    {"E sheetmetal_1/edge:side:{21}|side:{0}", 0, 0, 10},
    {"E sheetmetal_1/edge:side:{2}|side:{3}", 48.1480502971, 0.228361402466, 10},
    {"E sheetmetal_1/edge:side:{3}|side:{4}", 48.6667106991, 0.505591163092, 10},
    {"E sheetmetal_1/edge:side:{4}|side:{5}", 49.1213203436, 0.87867965644, 10},
    {"E sheetmetal_1/edge:side:{6}|side:{5}", 49.4944088369, 1.33328930094, 10},
    {"E sheetmetal_1/edge:side:{6}|side:{7}", 49.7716385975, 1.8519497029, 10},
    {"E sheetmetal_1/edge:side:{7}|side:{8}", 49.9423558412, 2.41472903395, 10},
    {"E sheetmetal_1/edge:side:{8}|side:{9}", 50, 3, 10},
    {"E sheetmetal_1/edge:side:{9}|side:{10}", 50, 30, 10},
    {"F sheetmetal_1/cap_bottom", 32.1430747369, 10.8333075408, 0},
    {"F sheetmetal_1/cap_top", 32.1437117297, 10.2470005924, 20},
    {"F sheetmetal_1/side:{0}", 23.5, 0, 10},
    {"F sheetmetal_1/side:{10}", 49, 30, 10},
    {"F sheetmetal_1/side:{11}", 48, 16.5, 10},
    {"F sheetmetal_1/side:{12}", 47.9903926402, 2.90245483899, 10},
    {"F sheetmetal_1/side:{13}", 47.9523324065, 2.71111312281, 10},
    {"F sheetmetal_1/side:{14}", 47.8776745724, 2.53087316731, 10},
    {"F sheetmetal_1/side:{15}", 47.7692881967, 2.3686614929, 10},
    {"F sheetmetal_1/side:{16}", 47.6313385071, 2.23071180326, 10},
    {"F sheetmetal_1/side:{17}", 47.4691268327, 2.12232542759, 10},
    {"F sheetmetal_1/side:{18}", 47.2888868772, 2.04766759354, 10},
    {"F sheetmetal_1/side:{19}", 47.097545161, 2.0096073598, 10},
    {"F sheetmetal_1/side:{1}", 47.292635483, 0.0288220793952, 10},
    {"F sheetmetal_1/side:{20}", 23.5, 2, 10},
    {"F sheetmetal_1/side:{21}", 0, 1, 10},
    {"F sheetmetal_1/side:{2}", 47.8666606316, 0.143002780628, 10},
    {"F sheetmetal_1/side:{3}", 48.4073804981, 0.366976282779, 10},
    {"F sheetmetal_1/side:{4}", 48.8940155213, 0.692135409766, 10},
    {"F sheetmetal_1/side:{5}", 49.3078645902, 1.10598447869, 10},
    {"F sheetmetal_1/side:{6}", 49.6330237172, 1.59261950192, 10},
    {"F sheetmetal_1/side:{7}", 49.8569972194, 2.13333936843, 10},
    {"F sheetmetal_1/side:{8}", 49.9711779206, 2.70736451698, 10},
    {"F sheetmetal_1/side:{9}", 50, 16.5, 10},
};
const Place kSheetLFlipped[] = {
    {"E sheetmetal_1/edge:cap_bottom|side:{0}", 24.5, -2, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{1}", 50.0606601718, -1.56066017178, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{2}", 51.5606601718, -0.0606601717798, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{3}", 52, 15.5, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{4}", 51, 30, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{5}", 50, 15.5, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{6}", 49.8535533906, 0.646446609407, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{7}", 49.3535533906, 0.146446609407, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{8}", 24.5, 0, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{9}", 0, -1, 0},
    {"E sheetmetal_1/edge:cap_top|side:{0}", 24.5, -2, 20},
    {"E sheetmetal_1/edge:cap_top|side:{1}", 50.0606601718, -1.56066017178, 20},
    {"E sheetmetal_1/edge:cap_top|side:{2}", 51.5606601718, -0.0606601717798, 20},
    {"E sheetmetal_1/edge:cap_top|side:{3}", 52, 15.5, 20},
    {"E sheetmetal_1/edge:cap_top|side:{4}", 51, 30, 20},
    {"E sheetmetal_1/edge:cap_top|side:{5}", 50, 15.5, 20},
    {"E sheetmetal_1/edge:cap_top|side:{6}", 49.8535533906, 0.646446609407, 20},
    {"E sheetmetal_1/edge:cap_top|side:{7}", 49.3535533906, 0.146446609407, 20},
    {"E sheetmetal_1/edge:cap_top|side:{8}", 24.5, 0, 20},
    {"E sheetmetal_1/edge:cap_top|side:{9}", 0, -1, 20},
    {"E sheetmetal_1/edge:side:{0}|side:{1}", 49, -2, 10},
    {"E sheetmetal_1/edge:side:{0}|side:{9}", 0, -2, 10},
    {"E sheetmetal_1/edge:side:{1}|side:{2}", 51.1213203436, -1.12132034356, 10},
    {"E sheetmetal_1/edge:side:{2}|side:{3}", 52, 1, 10},
    {"E sheetmetal_1/edge:side:{3}|side:{4}", 52, 30, 10},
    {"E sheetmetal_1/edge:side:{4}|side:{5}", 50, 30, 10},
    {"E sheetmetal_1/edge:side:{5}|side:{6}", 50, 1, 10},
    {"E sheetmetal_1/edge:side:{6}|side:{7}", 49.7071067812, 0.292893218813, 10},
    {"E sheetmetal_1/edge:side:{7}|side:{8}", 49, 0, 10},
    {"E sheetmetal_1/edge:side:{8}|side:{9}", 0, 0, 10},
    {"F sheetmetal_1/cap_bottom", 33.4810772993, 9.51139591535, 0},
    {"F sheetmetal_1/cap_top", 33.4816572351, 8.92091857304, 20},
    {"F sheetmetal_1/side:{0}", 24.5, -2, 10},
    {"F sheetmetal_1/side:{1}", 50.0606601718, -1.56066017178, 10},
    {"F sheetmetal_1/side:{2}", 51.5606601718, -0.0606601717798, 10},
    {"F sheetmetal_1/side:{3}", 52, 15.5, 10},
    {"F sheetmetal_1/side:{4}", 51, 30, 10},
    {"F sheetmetal_1/side:{5}", 50, 15.5, 10},
    {"F sheetmetal_1/side:{6}", 49.8535533906, 0.646446609407, 10},
    {"F sheetmetal_1/side:{7}", 49.3535533906, 0.146446609407, 10},
    {"F sheetmetal_1/side:{8}", 24.5, 0, 10},
    {"F sheetmetal_1/side:{9}", 0, -1, 10},
};
const Place kSheetZ[] = {
    {"E sheetmetal_1/edge:cap_bottom|side:{0}", 18.5, 0, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{10}", 38.4393398282, 30.0606601718, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{11}", 38, 16, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{12}", 37.8535533906, 2.64644660941, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{13}", 37.3535533906, 2.14644660941, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{14}", 18.5, 2, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{15}", 0, 1, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{1}", 38.0606601718, 0.43933982822, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{2}", 39.5606601718, 1.93933982822, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{3}", 40, 16, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{4}", 40.1464466094, 29.3535533906, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{5}", 40.6464466094, 29.8535533906, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{6}", 60.5, 30, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{7}", 80, 31, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{8}", 60.5, 32, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{9}", 39.9393398282, 31.5606601718, 0},
    {"E sheetmetal_1/edge:cap_top|side:{0}", 18.5, 0, 20},
    {"E sheetmetal_1/edge:cap_top|side:{10}", 38.4393398282, 30.0606601718, 20},
    {"E sheetmetal_1/edge:cap_top|side:{11}", 38, 16, 20},
    {"E sheetmetal_1/edge:cap_top|side:{12}", 37.8535533906, 2.64644660941, 20},
    {"E sheetmetal_1/edge:cap_top|side:{13}", 37.3535533906, 2.14644660941, 20},
    {"E sheetmetal_1/edge:cap_top|side:{14}", 18.5, 2, 20},
    {"E sheetmetal_1/edge:cap_top|side:{15}", 0, 1, 20},
    {"E sheetmetal_1/edge:cap_top|side:{1}", 38.0606601718, 0.43933982822, 20},
    {"E sheetmetal_1/edge:cap_top|side:{2}", 39.5606601718, 1.93933982822, 20},
    {"E sheetmetal_1/edge:cap_top|side:{3}", 40, 16, 20},
    {"E sheetmetal_1/edge:cap_top|side:{4}", 40.1464466094, 29.3535533906, 20},
    {"E sheetmetal_1/edge:cap_top|side:{5}", 40.6464466094, 29.8535533906, 20},
    {"E sheetmetal_1/edge:cap_top|side:{6}", 60.5, 30, 20},
    {"E sheetmetal_1/edge:cap_top|side:{7}", 80, 31, 20},
    {"E sheetmetal_1/edge:cap_top|side:{8}", 60.5, 32, 20},
    {"E sheetmetal_1/edge:cap_top|side:{9}", 39.9393398282, 31.5606601718, 20},
    {"E sheetmetal_1/edge:side:{0}|side:{15}", 0, 0, 10},
    {"E sheetmetal_1/edge:side:{0}|side:{1}", 37, 0, 10},
    {"E sheetmetal_1/edge:side:{10}|side:{11}", 38, 29, 10},
    {"E sheetmetal_1/edge:side:{11}|side:{12}", 38, 3, 10},
    {"E sheetmetal_1/edge:side:{12}|side:{13}", 37.7071067812, 2.29289321881, 10},
    {"E sheetmetal_1/edge:side:{13}|side:{14}", 37, 2, 10},
    {"E sheetmetal_1/edge:side:{14}|side:{15}", 0, 2, 10},
    {"E sheetmetal_1/edge:side:{1}|side:{2}", 39.1213203436, 0.87867965644, 10},
    {"E sheetmetal_1/edge:side:{2}|side:{3}", 40, 3, 10},
    {"E sheetmetal_1/edge:side:{3}|side:{4}", 40, 29, 10},
    {"E sheetmetal_1/edge:side:{4}|side:{5}", 40.2928932188, 29.7071067812, 10},
    {"E sheetmetal_1/edge:side:{5}|side:{6}", 41, 30, 10},
    {"E sheetmetal_1/edge:side:{6}|side:{7}", 80, 30, 10},
    {"E sheetmetal_1/edge:side:{7}|side:{8}", 80, 32, 10},
    {"E sheetmetal_1/edge:side:{8}|side:{9}", 41, 32, 10},
    {"E sheetmetal_1/edge:side:{9}|side:{10}", 38.8786796564, 31.1213203436, 10},
    {"F sheetmetal_1/cap_bottom", 33.4695342531, 16.1407390163, 0},
    {"F sheetmetal_1/cap_top", 33.6947966636, 15.6854272648, 20},
    {"F sheetmetal_1/side:{0}", 18.5, 0, 10},
    {"F sheetmetal_1/side:{10}", 38.4393398282, 30.0606601718, 10},
    {"F sheetmetal_1/side:{11}", 38, 16, 10},
    {"F sheetmetal_1/side:{12}", 37.8535533906, 2.64644660941, 10},
    {"F sheetmetal_1/side:{13}", 37.3535533906, 2.14644660941, 10},
    {"F sheetmetal_1/side:{14}", 18.5, 2, 10},
    {"F sheetmetal_1/side:{15}", 0, 1, 10},
    {"F sheetmetal_1/side:{1}", 38.0606601718, 0.43933982822, 10},
    {"F sheetmetal_1/side:{2}", 39.5606601718, 1.93933982822, 10},
    {"F sheetmetal_1/side:{3}", 40, 16, 10},
    {"F sheetmetal_1/side:{4}", 40.1464466094, 29.3535533906, 10},
    {"F sheetmetal_1/side:{5}", 40.6464466094, 29.8535533906, 10},
    {"F sheetmetal_1/side:{6}", 60.5, 30, 10},
    {"F sheetmetal_1/side:{7}", 80, 31, 10},
    {"F sheetmetal_1/side:{8}", 60.5, 32, 10},
    {"F sheetmetal_1/side:{9}", 39.9393398282, 31.5606601718, 10},
};
const Place kSheet60[] = {
    {"E sheetmetal_1/edge:cap_bottom|side:{0}", 19.1339745962, 0, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{10}", 54.5669872981, 26.2307621135, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{11}", 47.0669872981, 14.2403810568, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{12}", 39.9273279365, 1.89123857099, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{13}", 39.7684093139, 1.6841317898, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{14}", 39.5838174026, 1.49953987852, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{15}", 39.3767106214, 1.34062125592, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{16}", 39.1506326248, 1.2100950637, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{17}", 38.9094516699, 1.1101946412, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{18}", 38.6572944298, 1.04262931234, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{19}", 38.3984753847, 1.00855513863, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{1}", 38.4637384808, 0.0128327079393, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{20}", 19.1339745962, 1, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{21}", 0, 0.5, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{2}", 38.8519670484, 0.0639439685057, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{3}", 39.2302029086, 0.165291961799, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{4}", 39.591974341, 0.315142595556, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{5}", 39.9310913359, 0.510931883886, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{6}", 40.2417515077, 0.749309817783, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{7}", 40.5186393746, 1.02619768471, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{8}", 40.7570173085, 1.33685785649, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{9}", 47.9330127019, 13.7403810568, 0},
    {"E sheetmetal_1/edge:cap_top|side:{0}", 19.1339745962, 0, 10},
    {"E sheetmetal_1/edge:cap_top|side:{10}", 54.5669872981, 26.2307621135, 10},
    {"E sheetmetal_1/edge:cap_top|side:{11}", 47.0669872981, 14.2403810568, 10},
    {"E sheetmetal_1/edge:cap_top|side:{12}", 39.9273279365, 1.89123857099, 10},
    {"E sheetmetal_1/edge:cap_top|side:{13}", 39.7684093139, 1.6841317898, 10},
    {"E sheetmetal_1/edge:cap_top|side:{14}", 39.5838174026, 1.49953987852, 10},
    {"E sheetmetal_1/edge:cap_top|side:{15}", 39.3767106214, 1.34062125592, 10},
    {"E sheetmetal_1/edge:cap_top|side:{16}", 39.1506326248, 1.2100950637, 10},
    {"E sheetmetal_1/edge:cap_top|side:{17}", 38.9094516699, 1.1101946412, 10},
    {"E sheetmetal_1/edge:cap_top|side:{18}", 38.6572944298, 1.04262931234, 10},
    {"E sheetmetal_1/edge:cap_top|side:{19}", 38.3984753847, 1.00855513863, 10},
    {"E sheetmetal_1/edge:cap_top|side:{1}", 38.4637384808, 0.0128327079393, 10},
    {"E sheetmetal_1/edge:cap_top|side:{20}", 19.1339745962, 1, 10},
    {"E sheetmetal_1/edge:cap_top|side:{21}", 0, 0.5, 10},
    {"E sheetmetal_1/edge:cap_top|side:{2}", 38.8519670484, 0.0639439685057, 10},
    {"E sheetmetal_1/edge:cap_top|side:{3}", 39.2302029086, 0.165291961799, 10},
    {"E sheetmetal_1/edge:cap_top|side:{4}", 39.591974341, 0.315142595556, 10},
    {"E sheetmetal_1/edge:cap_top|side:{5}", 39.9310913359, 0.510931883886, 10},
    {"E sheetmetal_1/edge:cap_top|side:{6}", 40.2417515077, 0.749309817783, 10},
    {"E sheetmetal_1/edge:cap_top|side:{7}", 40.5186393746, 1.02619768471, 10},
    {"E sheetmetal_1/edge:cap_top|side:{8}", 40.7570173085, 1.33685785649, 10},
    {"E sheetmetal_1/edge:cap_top|side:{9}", 47.9330127019, 13.7403810568, 10},
    {"E sheetmetal_1/edge:side:{0}|side:{1}", 38.2679491924, 0, 5},
    {"E sheetmetal_1/edge:side:{0}|side:{21}", 0, 0, 5},
    {"E sheetmetal_1/edge:side:{10}|side:{11}", 54.1339745962, 26.4807621135, 5},
    {"E sheetmetal_1/edge:side:{11}|side:{12}", 40, 2, 5},
    {"E sheetmetal_1/edge:side:{12}|side:{13}", 39.854655873, 1.78247714198, 5},
    {"E sheetmetal_1/edge:side:{13}|side:{14}", 39.6821627548, 1.58578643763, 5},
    {"E sheetmetal_1/edge:side:{14}|side:{15}", 39.4854720504, 1.41329331942, 5},
    {"E sheetmetal_1/edge:side:{15}|side:{16}", 39.2679491924, 1.26794919243, 5},
    {"E sheetmetal_1/edge:side:{16}|side:{17}", 39.0333160572, 1.15224093498, 5},
    {"E sheetmetal_1/edge:side:{17}|side:{18}", 38.7855872826, 1.06814834742, 5},
    {"E sheetmetal_1/edge:side:{18}|side:{19}", 38.5290015769, 1.01711027725, 5},
    {"E sheetmetal_1/edge:side:{19}|side:{20}", 38.2679491924, 1, 5},
    {"E sheetmetal_1/edge:side:{1}|side:{2}", 38.6595277691, 0.0256654158786, 5},
    {"E sheetmetal_1/edge:side:{20}|side:{21}", 0, 1, 5},
    {"E sheetmetal_1/edge:side:{2}|side:{3}", 39.0444063277, 0.102222521133, 5},
    {"E sheetmetal_1/edge:side:{3}|side:{4}", 39.4159994895, 0.228361402466, 5},
    {"E sheetmetal_1/edge:side:{4}|side:{5}", 39.7679491924, 0.401923788647, 5},
    {"E sheetmetal_1/edge:side:{5}|side:{6}", 40.0942334795, 0.619939979126, 5},
    {"E sheetmetal_1/edge:side:{6}|side:{7}", 40.389269536, 0.87867965644, 5},
    {"E sheetmetal_1/edge:side:{7}|side:{8}", 40.6480092133, 1.17371571297, 5},
    {"E sheetmetal_1/edge:side:{8}|side:{9}", 40.8660254038, 1.5, 5},
    {"E sheetmetal_1/edge:side:{9}|side:{10}", 55, 25.9807621135, 5},
    {"F sheetmetal_1/cap_bottom", 31.2023538124, 9.27387123166, 0},
    {"F sheetmetal_1/cap_top", 31.2083816516, 8.96817567606, 10},
    {"F sheetmetal_1/side:{0}", 19.1339745962, 0, 5},
    {"F sheetmetal_1/side:{10}", 54.5669872981, 26.2307621135, 5},
    {"F sheetmetal_1/side:{11}", 47.0669872981, 14.2403810568, 5},
    {"F sheetmetal_1/side:{12}", 39.9273279365, 1.89123857099, 5},
    {"F sheetmetal_1/side:{13}", 39.7684093139, 1.6841317898, 5},
    {"F sheetmetal_1/side:{14}", 39.5838174026, 1.49953987852, 5},
    {"F sheetmetal_1/side:{15}", 39.3767106214, 1.34062125592, 5},
    {"F sheetmetal_1/side:{16}", 39.1506326248, 1.2100950637, 5},
    {"F sheetmetal_1/side:{17}", 38.9094516699, 1.1101946412, 5},
    {"F sheetmetal_1/side:{18}", 38.6572944298, 1.04262931234, 5},
    {"F sheetmetal_1/side:{19}", 38.3984753847, 1.00855513863, 5},
    {"F sheetmetal_1/side:{1}", 38.4637384808, 0.0128327079393, 5},
    {"F sheetmetal_1/side:{20}", 19.1339745962, 1, 5},
    {"F sheetmetal_1/side:{21}", 0, 0.5, 5},
    {"F sheetmetal_1/side:{2}", 38.8519670484, 0.0639439685057, 5},
    {"F sheetmetal_1/side:{3}", 39.2302029086, 0.165291961799, 5},
    {"F sheetmetal_1/side:{4}", 39.591974341, 0.315142595556, 5},
    {"F sheetmetal_1/side:{5}", 39.9310913359, 0.510931883886, 5},
    {"F sheetmetal_1/side:{6}", 40.2417515077, 0.749309817783, 5},
    {"F sheetmetal_1/side:{7}", 40.5186393746, 1.02619768471, 5},
    {"F sheetmetal_1/side:{8}", 40.7570173085, 1.33685785649, 5},
    {"F sheetmetal_1/side:{9}", 47.9330127019, 13.7403810568, 5},
};
const Place kSheetOnYZ[] = {
    {"E sheetmetal_1/edge:cap_bottom|side:{0}", 100, 18.25, 0},
    {"E sheetmetal_1/edge:cap_bottom|side:{1}", 100, 37.7374368671, 0.512563132924},
    {"E sheetmetal_1/edge:cap_bottom|side:{2}", 100, 39.4874368671, 2.26256313292},
    {"E sheetmetal_1/edge:cap_bottom|side:{3}", 100, 40, 14.25},
    {"E sheetmetal_1/edge:cap_bottom|side:{4}", 100, 39.25, 25},
    {"E sheetmetal_1/edge:cap_bottom|side:{5}", 100, 38.5, 14.25},
    {"E sheetmetal_1/edge:cap_bottom|side:{6}", 100, 38.2071067812, 2.79289321881},
    {"E sheetmetal_1/edge:cap_bottom|side:{7}", 100, 37.2071067812, 1.79289321881},
    {"E sheetmetal_1/edge:cap_bottom|side:{8}", 100, 18.25, 1.5},
    {"E sheetmetal_1/edge:cap_bottom|side:{9}", 100, 0, 0.75},
    {"E sheetmetal_1/edge:cap_top|side:{0}", 130, 18.25, 0},
    {"E sheetmetal_1/edge:cap_top|side:{1}", 130, 37.7374368671, 0.512563132924},
    {"E sheetmetal_1/edge:cap_top|side:{2}", 130, 39.4874368671, 2.26256313292},
    {"E sheetmetal_1/edge:cap_top|side:{3}", 130, 40, 14.25},
    {"E sheetmetal_1/edge:cap_top|side:{4}", 130, 39.25, 25},
    {"E sheetmetal_1/edge:cap_top|side:{5}", 130, 38.5, 14.25},
    {"E sheetmetal_1/edge:cap_top|side:{6}", 130, 38.2071067812, 2.79289321881},
    {"E sheetmetal_1/edge:cap_top|side:{7}", 130, 37.2071067812, 1.79289321881},
    {"E sheetmetal_1/edge:cap_top|side:{8}", 130, 18.25, 1.5},
    {"E sheetmetal_1/edge:cap_top|side:{9}", 130, 0, 0.75},
    {"E sheetmetal_1/edge:side:{0}|side:{1}", 115, 36.5, 0},
    {"E sheetmetal_1/edge:side:{0}|side:{9}", 115, 0, 0},
    {"E sheetmetal_1/edge:side:{1}|side:{2}", 115, 38.9748737342, 1.02512626585},
    {"E sheetmetal_1/edge:side:{2}|side:{3}", 115, 40, 3.5},
    {"E sheetmetal_1/edge:side:{3}|side:{4}", 115, 40, 25},
    {"E sheetmetal_1/edge:side:{4}|side:{5}", 115, 38.5, 25},
    {"E sheetmetal_1/edge:side:{5}|side:{6}", 115, 38.5, 3.5},
    {"E sheetmetal_1/edge:side:{6}|side:{7}", 115, 37.9142135624, 2.08578643763},
    {"E sheetmetal_1/edge:side:{7}|side:{8}", 115, 36.5, 1.5},
    {"E sheetmetal_1/edge:side:{8}|side:{9}", 115, 0, 1.5},
    {"F sheetmetal_1/cap_bottom", 100, 25.7433199315, 8.99350490836},
    {"F sheetmetal_1/cap_top", 130, 25.7455673301, 8.56176029436},
    {"F sheetmetal_1/side:{0}", 115, 18.25, 0},
    {"F sheetmetal_1/side:{1}", 115, 37.7374368671, 0.512563132924},
    {"F sheetmetal_1/side:{2}", 115, 39.4874368671, 2.26256313292},
    {"F sheetmetal_1/side:{3}", 115, 40, 14.25},
    {"F sheetmetal_1/side:{4}", 115, 39.25, 25},
    {"F sheetmetal_1/side:{5}", 115, 38.5, 14.25},
    {"F sheetmetal_1/side:{6}", 115, 38.2071067812, 2.79289321881},
    {"F sheetmetal_1/side:{7}", 115, 37.2071067812, 1.79289321881},
    {"F sheetmetal_1/side:{8}", 115, 18.25, 1.5},
    {"F sheetmetal_1/side:{9}", 115, 0, 0.75},
};


// The same flanges built exactly and named after their sketches (Ruling 28): "{k}" is the k-th
// line of the flange's sketch, `e<id>`. Each place is master's above where the bends are cut into
// master's chords (the test checks it); the 60-degree bend is cut into 6, not 8.
const Place kStableSheetL[] = {
    {"E sheetmetal_1/bend:{0}-{1}/seam:0", 47.585270966, 0.0576441587903, 10},
    {"E sheetmetal_1/bend:{0}-{1}/seam:1", 48.1480502971, 0.228361402466, 10},
    {"E sheetmetal_1/bend:{0}-{1}/seam:2", 48.6667106991, 0.505591163092, 10},
    {"E sheetmetal_1/bend:{0}-{1}/seam:3", 49.1213203436, 0.87867965644, 10},
    {"E sheetmetal_1/bend:{0}-{1}/seam:4", 49.4944088369, 1.33328930094, 10},
    {"E sheetmetal_1/bend:{0}-{1}/seam:5", 49.7716385975, 1.8519497029, 10},
    {"E sheetmetal_1/bend:{0}-{1}/seam:6", 49.9423558412, 2.41472903395, 10},
    {"E sheetmetal_1/bend:{0}-{1}:back/seam:0", 47.195090322, 2.0192147196, 10},
    {"E sheetmetal_1/bend:{0}-{1}:back/seam:1", 47.3826834324, 2.07612046749, 10},
    {"E sheetmetal_1/bend:{0}-{1}:back/seam:2", 47.555570233, 2.1685303877, 10},
    {"E sheetmetal_1/bend:{0}-{1}:back/seam:3", 47.7071067812, 2.29289321881, 10},
    {"E sheetmetal_1/bend:{0}-{1}:back/seam:4", 47.8314696123, 2.44442976698, 10},
    {"E sheetmetal_1/bend:{0}-{1}:back/seam:5", 47.9238795325, 2.61731656763, 10},
    {"E sheetmetal_1/bend:{0}-{1}:back/seam:6", 47.9807852804, 2.80490967798, 10},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_bottom/chord:0", 47.9903926402, 2.90245483899, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_bottom/chord:1", 47.9523324065, 2.71111312281, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_bottom/chord:2", 47.8776745724, 2.53087316731, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_bottom/chord:3", 47.7692881967, 2.3686614929, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_bottom/chord:4", 47.6313385071, 2.23071180326, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_bottom/chord:5", 47.4691268327, 2.12232542759, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_bottom/chord:6", 47.2888868772, 2.04766759354, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_bottom/chord:7", 47.097545161, 2.0096073598, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_top/chord:0", 47.097545161, 2.0096073598, 20},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_top/chord:1", 47.2888868772, 2.04766759354, 20},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_top/chord:2", 47.4691268327, 2.12232542759, 20},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_top/chord:3", 47.6313385071, 2.23071180326, 20},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_top/chord:4", 47.7692881967, 2.3686614929, 20},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_top/chord:5", 47.8776745724, 2.53087316731, 20},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_top/chord:6", 47.9523324065, 2.71111312281, 20},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_top/chord:7", 47.9903926402, 2.90245483899, 20},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|flat:{0}:back", 47, 2, 10},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|flat:{1}:back", 48, 3, 10},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_bottom/chord:0", 47.292635483, 0.0288220793952, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_bottom/chord:1", 47.8666606316, 0.143002780628, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_bottom/chord:2", 48.4073804981, 0.366976282779, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_bottom/chord:3", 48.8940155213, 0.692135409766, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_bottom/chord:4", 49.3078645902, 1.10598447869, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_bottom/chord:5", 49.6330237172, 1.59261950192, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_bottom/chord:6", 49.8569972194, 2.13333936843, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_bottom/chord:7", 49.9711779206, 2.70736451698, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_top/chord:0", 49.9711779206, 2.70736451698, 20},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_top/chord:1", 49.8569972194, 2.13333936843, 20},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_top/chord:2", 49.6330237172, 1.59261950192, 20},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_top/chord:3", 49.3078645902, 1.10598447869, 20},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_top/chord:4", 48.8940155213, 0.692135409766, 20},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_top/chord:5", 48.4073804981, 0.366976282779, 20},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_top/chord:6", 47.8666606316, 0.143002780628, 20},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_top/chord:7", 47.292635483, 0.0288220793952, 20},
    {"E sheetmetal_1/edge:bend:{0}-{1}|flat:{0}", 47, 0, 10},
    {"E sheetmetal_1/edge:bend:{0}-{1}|flat:{1}", 50, 3, 10},
    {"E sheetmetal_1/edge:cap_bottom|end:{1}", 49, 30, 0},
    {"E sheetmetal_1/edge:cap_bottom|flat:{0}", 23.5, 0, 0},
    {"E sheetmetal_1/edge:cap_bottom|flat:{0}:back", 23.5, 2, 0},
    {"E sheetmetal_1/edge:cap_bottom|flat:{1}", 50, 16.5, 0},
    {"E sheetmetal_1/edge:cap_bottom|flat:{1}:back", 48, 16.5, 0},
    {"E sheetmetal_1/edge:cap_bottom|start:{0}", 0, 1, 0},
    {"E sheetmetal_1/edge:cap_top|end:{1}", 49, 30, 20},
    {"E sheetmetal_1/edge:cap_top|flat:{0}", 23.5, 0, 20},
    {"E sheetmetal_1/edge:cap_top|flat:{0}:back", 23.5, 2, 20},
    {"E sheetmetal_1/edge:cap_top|flat:{1}", 50, 16.5, 20},
    {"E sheetmetal_1/edge:cap_top|flat:{1}:back", 48, 16.5, 20},
    {"E sheetmetal_1/edge:cap_top|start:{0}", 0, 1, 20},
    {"E sheetmetal_1/edge:end:{1}|flat:{1}", 50, 30, 10},
    {"E sheetmetal_1/edge:end:{1}|flat:{1}:back", 48, 30, 10},
    {"E sheetmetal_1/edge:flat:{0}:back|start:{0}", 0, 2, 10},
    {"E sheetmetal_1/edge:flat:{0}|start:{0}", 0, 0, 10},
    {"F sheetmetal_1/bend:{0}-{1}/facet:0", 47.292635483, 0.0288220793952, 10},
    {"F sheetmetal_1/bend:{0}-{1}/facet:1", 47.8666606316, 0.143002780628, 10},
    {"F sheetmetal_1/bend:{0}-{1}/facet:2", 48.4073804981, 0.366976282779, 10},
    {"F sheetmetal_1/bend:{0}-{1}/facet:3", 48.8940155213, 0.692135409766, 10},
    {"F sheetmetal_1/bend:{0}-{1}/facet:4", 49.3078645902, 1.10598447869, 10},
    {"F sheetmetal_1/bend:{0}-{1}/facet:5", 49.6330237172, 1.59261950192, 10},
    {"F sheetmetal_1/bend:{0}-{1}/facet:6", 49.8569972194, 2.13333936843, 10},
    {"F sheetmetal_1/bend:{0}-{1}/facet:7", 49.9711779206, 2.70736451698, 10},
    {"F sheetmetal_1/bend:{0}-{1}:back/facet:0", 47.097545161, 2.0096073598, 10},
    {"F sheetmetal_1/bend:{0}-{1}:back/facet:1", 47.2888868772, 2.04766759354, 10},
    {"F sheetmetal_1/bend:{0}-{1}:back/facet:2", 47.4691268327, 2.12232542759, 10},
    {"F sheetmetal_1/bend:{0}-{1}:back/facet:3", 47.6313385071, 2.23071180326, 10},
    {"F sheetmetal_1/bend:{0}-{1}:back/facet:4", 47.7692881967, 2.3686614929, 10},
    {"F sheetmetal_1/bend:{0}-{1}:back/facet:5", 47.8776745724, 2.53087316731, 10},
    {"F sheetmetal_1/bend:{0}-{1}:back/facet:6", 47.9523324065, 2.71111312281, 10},
    {"F sheetmetal_1/bend:{0}-{1}:back/facet:7", 47.9903926402, 2.90245483899, 10},
    {"F sheetmetal_1/cap_bottom", 32.1430747369, 10.8333075408, 0},
    {"F sheetmetal_1/cap_top", 32.1437117297, 10.2470005924, 20},
    {"F sheetmetal_1/end:{1}", 49, 30, 10},
    {"F sheetmetal_1/flat:{0}", 23.5, 0, 10},
    {"F sheetmetal_1/flat:{0}:back", 23.5, 2, 10},
    {"F sheetmetal_1/flat:{1}", 50, 16.5, 10},
    {"F sheetmetal_1/flat:{1}:back", 48, 16.5, 10},
    {"F sheetmetal_1/start:{0}", 0, 1, 10},
};
const Place kStableSheetLFlipped[] = {
    {"E sheetmetal_1/bend:{0}-{1}/seam:0", 49.7071067812, 0.292893218813, 10},
    {"E sheetmetal_1/bend:{0}-{1}:back/seam:0", 51.1213203436, -1.12132034356, 10},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_bottom/chord:0", 50.0606601718, -1.56066017178, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_bottom/chord:1", 51.5606601718, -0.0606601717798, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_top/chord:0", 51.5606601718, -0.0606601717798, 20},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_top/chord:1", 50.0606601718, -1.56066017178, 20},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|flat:{0}:back", 49, -2, 10},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|flat:{1}:back", 52, 1, 10},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_bottom/chord:0", 49.8535533906, 0.646446609407, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_bottom/chord:1", 49.3535533906, 0.146446609407, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_top/chord:0", 49.3535533906, 0.146446609407, 20},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_top/chord:1", 49.8535533906, 0.646446609407, 20},
    {"E sheetmetal_1/edge:bend:{0}-{1}|flat:{0}", 49, 0, 10},
    {"E sheetmetal_1/edge:bend:{0}-{1}|flat:{1}", 50, 1, 10},
    {"E sheetmetal_1/edge:cap_bottom|end:{1}", 51, 30, 0},
    {"E sheetmetal_1/edge:cap_bottom|flat:{0}", 24.5, 0, 0},
    {"E sheetmetal_1/edge:cap_bottom|flat:{0}:back", 24.5, -2, 0},
    {"E sheetmetal_1/edge:cap_bottom|flat:{1}", 50, 15.5, 0},
    {"E sheetmetal_1/edge:cap_bottom|flat:{1}:back", 52, 15.5, 0},
    {"E sheetmetal_1/edge:cap_bottom|start:{0}", 0, -1, 0},
    {"E sheetmetal_1/edge:cap_top|end:{1}", 51, 30, 20},
    {"E sheetmetal_1/edge:cap_top|flat:{0}", 24.5, 0, 20},
    {"E sheetmetal_1/edge:cap_top|flat:{0}:back", 24.5, -2, 20},
    {"E sheetmetal_1/edge:cap_top|flat:{1}", 50, 15.5, 20},
    {"E sheetmetal_1/edge:cap_top|flat:{1}:back", 52, 15.5, 20},
    {"E sheetmetal_1/edge:cap_top|start:{0}", 0, -1, 20},
    {"E sheetmetal_1/edge:end:{1}|flat:{1}", 50, 30, 10},
    {"E sheetmetal_1/edge:end:{1}|flat:{1}:back", 52, 30, 10},
    {"E sheetmetal_1/edge:flat:{0}:back|start:{0}", 0, -2, 10},
    {"E sheetmetal_1/edge:flat:{0}|start:{0}", 0, 0, 10},
    {"F sheetmetal_1/bend:{0}-{1}/facet:0", 49.3535533906, 0.146446609407, 10},
    {"F sheetmetal_1/bend:{0}-{1}/facet:1", 49.8535533906, 0.646446609407, 10},
    {"F sheetmetal_1/bend:{0}-{1}:back/facet:0", 50.0606601718, -1.56066017178, 10},
    {"F sheetmetal_1/bend:{0}-{1}:back/facet:1", 51.5606601718, -0.0606601717798, 10},
    {"F sheetmetal_1/cap_bottom", 33.4810772993, 9.51139591535, 0},
    {"F sheetmetal_1/cap_top", 33.4816572351, 8.92091857304, 20},
    {"F sheetmetal_1/end:{1}", 51, 30, 10},
    {"F sheetmetal_1/flat:{0}", 24.5, 0, 10},
    {"F sheetmetal_1/flat:{0}:back", 24.5, -2, 10},
    {"F sheetmetal_1/flat:{1}", 50, 15.5, 10},
    {"F sheetmetal_1/flat:{1}:back", 52, 15.5, 10},
    {"F sheetmetal_1/start:{0}", 0, -1, 10},
};
const Place kStableSheetZ[] = {
    {"E sheetmetal_1/bend:{0}-{1}/seam:0", 39.1213203436, 0.87867965644, 10},
    {"E sheetmetal_1/bend:{0}-{1}:back/seam:0", 37.7071067812, 2.29289321881, 10},
    {"E sheetmetal_1/bend:{1}-{2}/seam:0", 40.2928932188, 29.7071067812, 10},
    {"E sheetmetal_1/bend:{1}-{2}:back/seam:0", 38.8786796564, 31.1213203436, 10},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_bottom/chord:0", 37.8535533906, 2.64644660941, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_bottom/chord:1", 37.3535533906, 2.14644660941, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_top/chord:0", 37.3535533906, 2.14644660941, 20},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_top/chord:1", 37.8535533906, 2.64644660941, 20},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|flat:{0}:back", 37, 2, 10},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|flat:{1}:back", 38, 3, 10},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_bottom/chord:0", 38.0606601718, 0.43933982822, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_bottom/chord:1", 39.5606601718, 1.93933982822, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_top/chord:0", 39.5606601718, 1.93933982822, 20},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_top/chord:1", 38.0606601718, 0.43933982822, 20},
    {"E sheetmetal_1/edge:bend:{0}-{1}|flat:{0}", 37, 0, 10},
    {"E sheetmetal_1/edge:bend:{0}-{1}|flat:{1}", 40, 3, 10},
    {"E sheetmetal_1/edge:bend:{1}-{2}:back|cap_bottom/chord:0", 39.9393398282, 31.5606601718, 0},
    {"E sheetmetal_1/edge:bend:{1}-{2}:back|cap_bottom/chord:1", 38.4393398282, 30.0606601718, 0},
    {"E sheetmetal_1/edge:bend:{1}-{2}:back|cap_top/chord:0", 38.4393398282, 30.0606601718, 20},
    {"E sheetmetal_1/edge:bend:{1}-{2}:back|cap_top/chord:1", 39.9393398282, 31.5606601718, 20},
    {"E sheetmetal_1/edge:bend:{1}-{2}:back|flat:{1}:back", 38, 29, 10},
    {"E sheetmetal_1/edge:bend:{1}-{2}:back|flat:{2}:back", 41, 32, 10},
    {"E sheetmetal_1/edge:bend:{1}-{2}|cap_bottom/chord:0", 40.1464466094, 29.3535533906, 0},
    {"E sheetmetal_1/edge:bend:{1}-{2}|cap_bottom/chord:1", 40.6464466094, 29.8535533906, 0},
    {"E sheetmetal_1/edge:bend:{1}-{2}|cap_top/chord:0", 40.6464466094, 29.8535533906, 20},
    {"E sheetmetal_1/edge:bend:{1}-{2}|cap_top/chord:1", 40.1464466094, 29.3535533906, 20},
    {"E sheetmetal_1/edge:bend:{1}-{2}|flat:{1}", 40, 29, 10},
    {"E sheetmetal_1/edge:bend:{1}-{2}|flat:{2}", 41, 30, 10},
    {"E sheetmetal_1/edge:cap_bottom|end:{2}", 80, 31, 0},
    {"E sheetmetal_1/edge:cap_bottom|flat:{0}", 18.5, 0, 0},
    {"E sheetmetal_1/edge:cap_bottom|flat:{0}:back", 18.5, 2, 0},
    {"E sheetmetal_1/edge:cap_bottom|flat:{1}", 40, 16, 0},
    {"E sheetmetal_1/edge:cap_bottom|flat:{1}:back", 38, 16, 0},
    {"E sheetmetal_1/edge:cap_bottom|flat:{2}", 60.5, 30, 0},
    {"E sheetmetal_1/edge:cap_bottom|flat:{2}:back", 60.5, 32, 0},
    {"E sheetmetal_1/edge:cap_bottom|start:{0}", 0, 1, 0},
    {"E sheetmetal_1/edge:cap_top|end:{2}", 80, 31, 20},
    {"E sheetmetal_1/edge:cap_top|flat:{0}", 18.5, 0, 20},
    {"E sheetmetal_1/edge:cap_top|flat:{0}:back", 18.5, 2, 20},
    {"E sheetmetal_1/edge:cap_top|flat:{1}", 40, 16, 20},
    {"E sheetmetal_1/edge:cap_top|flat:{1}:back", 38, 16, 20},
    {"E sheetmetal_1/edge:cap_top|flat:{2}", 60.5, 30, 20},
    {"E sheetmetal_1/edge:cap_top|flat:{2}:back", 60.5, 32, 20},
    {"E sheetmetal_1/edge:cap_top|start:{0}", 0, 1, 20},
    {"E sheetmetal_1/edge:end:{2}|flat:{2}", 80, 30, 10},
    {"E sheetmetal_1/edge:end:{2}|flat:{2}:back", 80, 32, 10},
    {"E sheetmetal_1/edge:flat:{0}:back|start:{0}", 0, 2, 10},
    {"E sheetmetal_1/edge:flat:{0}|start:{0}", 0, 0, 10},
    {"F sheetmetal_1/bend:{0}-{1}/facet:0", 38.0606601718, 0.43933982822, 10},
    {"F sheetmetal_1/bend:{0}-{1}/facet:1", 39.5606601718, 1.93933982822, 10},
    {"F sheetmetal_1/bend:{0}-{1}:back/facet:0", 37.3535533906, 2.14644660941, 10},
    {"F sheetmetal_1/bend:{0}-{1}:back/facet:1", 37.8535533906, 2.64644660941, 10},
    {"F sheetmetal_1/bend:{1}-{2}/facet:0", 40.6464466094, 29.8535533906, 10},
    {"F sheetmetal_1/bend:{1}-{2}/facet:1", 40.1464466094, 29.3535533906, 10},
    {"F sheetmetal_1/bend:{1}-{2}:back/facet:0", 39.9393398282, 31.5606601718, 10},
    {"F sheetmetal_1/bend:{1}-{2}:back/facet:1", 38.4393398282, 30.0606601718, 10},
    {"F sheetmetal_1/cap_bottom", 33.4695342531, 16.1407390163, 0},
    {"F sheetmetal_1/cap_top", 33.6947966636, 15.6854272648, 20},
    {"F sheetmetal_1/end:{2}", 80, 31, 10},
    {"F sheetmetal_1/flat:{0}", 18.5, 0, 10},
    {"F sheetmetal_1/flat:{0}:back", 18.5, 2, 10},
    {"F sheetmetal_1/flat:{1}", 40, 16, 10},
    {"F sheetmetal_1/flat:{1}:back", 38, 16, 10},
    {"F sheetmetal_1/flat:{2}", 60.5, 30, 10},
    {"F sheetmetal_1/flat:{2}:back", 60.5, 32, 10},
    {"F sheetmetal_1/start:{0}", 0, 1, 10},
};
const Place kStableSheet60[] = {
    {"E sheetmetal_1/bend:{0}-{1}/seam:0", 38.6595277691, 0.0256654158786, 5},
    {"E sheetmetal_1/bend:{0}-{1}/seam:1", 39.0444063277, 0.102222521133, 5},
    {"E sheetmetal_1/bend:{0}-{1}/seam:2", 39.4159994895, 0.228361402466, 5},
    {"E sheetmetal_1/bend:{0}-{1}/seam:3", 39.7679491924, 0.401923788647, 5},
    {"E sheetmetal_1/bend:{0}-{1}/seam:4", 40.0942334795, 0.619939979126, 5},
    {"E sheetmetal_1/bend:{0}-{1}/seam:5", 40.389269536, 0.87867965644, 5},
    {"E sheetmetal_1/bend:{0}-{1}/seam:6", 40.6480092133, 1.17371571297, 5},
    {"E sheetmetal_1/bend:{0}-{1}:back/seam:0", 38.5290015769, 1.01711027725, 5},
    {"E sheetmetal_1/bend:{0}-{1}:back/seam:1", 38.7855872826, 1.06814834742, 5},
    {"E sheetmetal_1/bend:{0}-{1}:back/seam:2", 39.0333160572, 1.15224093498, 5},
    {"E sheetmetal_1/bend:{0}-{1}:back/seam:3", 39.2679491924, 1.26794919243, 5},
    {"E sheetmetal_1/bend:{0}-{1}:back/seam:4", 39.4854720504, 1.41329331942, 5},
    {"E sheetmetal_1/bend:{0}-{1}:back/seam:5", 39.6821627548, 1.58578643763, 5},
    {"E sheetmetal_1/bend:{0}-{1}:back/seam:6", 39.854655873, 1.78247714198, 5},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_bottom/chord:0", 39.9273279365, 1.89123857099, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_bottom/chord:1", 39.7684093139, 1.6841317898, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_bottom/chord:2", 39.5838174026, 1.49953987852, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_bottom/chord:3", 39.3767106214, 1.34062125592, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_bottom/chord:4", 39.1506326248, 1.2100950637, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_bottom/chord:5", 38.9094516699, 1.1101946412, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_bottom/chord:6", 38.6572944298, 1.04262931234, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_bottom/chord:7", 38.3984753847, 1.00855513863, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_top/chord:0", 38.3984753847, 1.00855513863, 10},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_top/chord:1", 38.6572944298, 1.04262931234, 10},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_top/chord:2", 38.9094516699, 1.1101946412, 10},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_top/chord:3", 39.1506326248, 1.2100950637, 10},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_top/chord:4", 39.3767106214, 1.34062125592, 10},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_top/chord:5", 39.5838174026, 1.49953987852, 10},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_top/chord:6", 39.7684093139, 1.6841317898, 10},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_top/chord:7", 39.9273279365, 1.89123857099, 10},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|flat:{0}:back", 38.2679491924, 1, 5},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|flat:{1}:back", 40, 2, 5},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_bottom/chord:0", 38.4637384808, 0.0128327079393, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_bottom/chord:1", 38.8519670484, 0.0639439685057, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_bottom/chord:2", 39.2302029086, 0.165291961799, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_bottom/chord:3", 39.591974341, 0.315142595556, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_bottom/chord:4", 39.9310913359, 0.510931883886, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_bottom/chord:5", 40.2417515077, 0.749309817783, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_bottom/chord:6", 40.5186393746, 1.02619768471, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_bottom/chord:7", 40.7570173085, 1.33685785649, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_top/chord:0", 40.7570173085, 1.33685785649, 10},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_top/chord:1", 40.5186393746, 1.02619768471, 10},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_top/chord:2", 40.2417515077, 0.749309817783, 10},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_top/chord:3", 39.9310913359, 0.510931883886, 10},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_top/chord:4", 39.591974341, 0.315142595556, 10},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_top/chord:5", 39.2302029086, 0.165291961799, 10},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_top/chord:6", 38.8519670484, 0.0639439685057, 10},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_top/chord:7", 38.4637384808, 0.0128327079393, 10},
    {"E sheetmetal_1/edge:bend:{0}-{1}|flat:{0}", 38.2679491924, 0, 5},
    {"E sheetmetal_1/edge:bend:{0}-{1}|flat:{1}", 40.8660254038, 1.5, 5},
    {"E sheetmetal_1/edge:cap_bottom|end:{1}", 54.5669872981, 26.2307621135, 0},
    {"E sheetmetal_1/edge:cap_bottom|flat:{0}", 19.1339745962, 0, 0},
    {"E sheetmetal_1/edge:cap_bottom|flat:{0}:back", 19.1339745962, 1, 0},
    {"E sheetmetal_1/edge:cap_bottom|flat:{1}", 47.9330127019, 13.7403810568, 0},
    {"E sheetmetal_1/edge:cap_bottom|flat:{1}:back", 47.0669872981, 14.2403810568, 0},
    {"E sheetmetal_1/edge:cap_bottom|start:{0}", 0, 0.5, 0},
    {"E sheetmetal_1/edge:cap_top|end:{1}", 54.5669872981, 26.2307621135, 10},
    {"E sheetmetal_1/edge:cap_top|flat:{0}", 19.1339745962, 0, 10},
    {"E sheetmetal_1/edge:cap_top|flat:{0}:back", 19.1339745962, 1, 10},
    {"E sheetmetal_1/edge:cap_top|flat:{1}", 47.9330127019, 13.7403810568, 10},
    {"E sheetmetal_1/edge:cap_top|flat:{1}:back", 47.0669872981, 14.2403810568, 10},
    {"E sheetmetal_1/edge:cap_top|start:{0}", 0, 0.5, 10},
    {"E sheetmetal_1/edge:end:{1}|flat:{1}", 55, 25.9807621135, 5},
    {"E sheetmetal_1/edge:end:{1}|flat:{1}:back", 54.1339745962, 26.4807621135, 5},
    {"E sheetmetal_1/edge:flat:{0}:back|start:{0}", 0, 1, 5},
    {"E sheetmetal_1/edge:flat:{0}|start:{0}", 0, 0, 5},
    {"F sheetmetal_1/bend:{0}-{1}/facet:0", 38.4637384808, 0.0128327079393, 5},
    {"F sheetmetal_1/bend:{0}-{1}/facet:1", 38.8519670484, 0.0639439685057, 5},
    {"F sheetmetal_1/bend:{0}-{1}/facet:2", 39.2302029086, 0.165291961799, 5},
    {"F sheetmetal_1/bend:{0}-{1}/facet:3", 39.591974341, 0.315142595556, 5},
    {"F sheetmetal_1/bend:{0}-{1}/facet:4", 39.9310913359, 0.510931883886, 5},
    {"F sheetmetal_1/bend:{0}-{1}/facet:5", 40.2417515077, 0.749309817783, 5},
    {"F sheetmetal_1/bend:{0}-{1}/facet:6", 40.5186393746, 1.02619768471, 5},
    {"F sheetmetal_1/bend:{0}-{1}/facet:7", 40.7570173085, 1.33685785649, 5},
    {"F sheetmetal_1/bend:{0}-{1}:back/facet:0", 38.3984753847, 1.00855513863, 5},
    {"F sheetmetal_1/bend:{0}-{1}:back/facet:1", 38.6572944298, 1.04262931234, 5},
    {"F sheetmetal_1/bend:{0}-{1}:back/facet:2", 38.9094516699, 1.1101946412, 5},
    {"F sheetmetal_1/bend:{0}-{1}:back/facet:3", 39.1506326248, 1.2100950637, 5},
    {"F sheetmetal_1/bend:{0}-{1}:back/facet:4", 39.3767106214, 1.34062125592, 5},
    {"F sheetmetal_1/bend:{0}-{1}:back/facet:5", 39.5838174026, 1.49953987852, 5},
    {"F sheetmetal_1/bend:{0}-{1}:back/facet:6", 39.7684093139, 1.6841317898, 5},
    {"F sheetmetal_1/bend:{0}-{1}:back/facet:7", 39.9273279365, 1.89123857099, 5},
    {"F sheetmetal_1/cap_bottom", 31.2023538124, 9.27387123166, 0},
    {"F sheetmetal_1/cap_top", 31.2083816516, 8.96817567606, 10},
    {"F sheetmetal_1/end:{1}", 54.5669872981, 26.2307621135, 5},
    {"F sheetmetal_1/flat:{0}", 19.1339745962, 0, 5},
    {"F sheetmetal_1/flat:{0}:back", 19.1339745962, 1, 5},
    {"F sheetmetal_1/flat:{1}", 47.9330127019, 13.7403810568, 5},
    {"F sheetmetal_1/flat:{1}:back", 47.0669872981, 14.2403810568, 5},
    {"F sheetmetal_1/start:{0}", 0, 0.5, 5},
};
const Place kStableSheetOnYZ[] = {
    {"E sheetmetal_1/bend:{0}-{1}/seam:0", 115, 38.9748737342, 1.02512626585},
    {"E sheetmetal_1/bend:{0}-{1}:back/seam:0", 115, 37.9142135624, 2.08578643763},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_bottom/chord:0", 100, 38.2071067812, 2.79289321881},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_bottom/chord:1", 100, 37.2071067812, 1.79289321881},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_top/chord:0", 130, 37.2071067812, 1.79289321881},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|cap_top/chord:1", 130, 38.2071067812, 2.79289321881},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|flat:{0}:back", 115, 36.5, 1.5},
    {"E sheetmetal_1/edge:bend:{0}-{1}:back|flat:{1}:back", 115, 38.5, 3.5},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_bottom/chord:0", 100, 37.7374368671, 0.512563132924},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_bottom/chord:1", 100, 39.4874368671, 2.26256313292},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_top/chord:0", 130, 39.4874368671, 2.26256313292},
    {"E sheetmetal_1/edge:bend:{0}-{1}|cap_top/chord:1", 130, 37.7374368671, 0.512563132924},
    {"E sheetmetal_1/edge:bend:{0}-{1}|flat:{0}", 115, 36.5, 0},
    {"E sheetmetal_1/edge:bend:{0}-{1}|flat:{1}", 115, 40, 3.5},
    {"E sheetmetal_1/edge:cap_bottom|end:{1}", 100, 39.25, 25},
    {"E sheetmetal_1/edge:cap_bottom|flat:{0}", 100, 18.25, 0},
    {"E sheetmetal_1/edge:cap_bottom|flat:{0}:back", 100, 18.25, 1.5},
    {"E sheetmetal_1/edge:cap_bottom|flat:{1}", 100, 40, 14.25},
    {"E sheetmetal_1/edge:cap_bottom|flat:{1}:back", 100, 38.5, 14.25},
    {"E sheetmetal_1/edge:cap_bottom|start:{0}", 100, 0, 0.75},
    {"E sheetmetal_1/edge:cap_top|end:{1}", 130, 39.25, 25},
    {"E sheetmetal_1/edge:cap_top|flat:{0}", 130, 18.25, 0},
    {"E sheetmetal_1/edge:cap_top|flat:{0}:back", 130, 18.25, 1.5},
    {"E sheetmetal_1/edge:cap_top|flat:{1}", 130, 40, 14.25},
    {"E sheetmetal_1/edge:cap_top|flat:{1}:back", 130, 38.5, 14.25},
    {"E sheetmetal_1/edge:cap_top|start:{0}", 130, 0, 0.75},
    {"E sheetmetal_1/edge:end:{1}|flat:{1}", 115, 40, 25},
    {"E sheetmetal_1/edge:end:{1}|flat:{1}:back", 115, 38.5, 25},
    {"E sheetmetal_1/edge:flat:{0}:back|start:{0}", 115, 0, 1.5},
    {"E sheetmetal_1/edge:flat:{0}|start:{0}", 115, 0, 0},
    {"F sheetmetal_1/bend:{0}-{1}/facet:0", 115, 37.7374368671, 0.512563132924},
    {"F sheetmetal_1/bend:{0}-{1}/facet:1", 115, 39.4874368671, 2.26256313292},
    {"F sheetmetal_1/bend:{0}-{1}:back/facet:0", 115, 37.2071067812, 1.79289321881},
    {"F sheetmetal_1/bend:{0}-{1}:back/facet:1", 115, 38.2071067812, 2.79289321881},
    {"F sheetmetal_1/cap_bottom", 100, 25.7433199315, 8.99350490836},
    {"F sheetmetal_1/cap_top", 130, 25.7455673301, 8.56176029436},
    {"F sheetmetal_1/end:{1}", 115, 39.25, 25},
    {"F sheetmetal_1/flat:{0}", 115, 18.25, 0},
    {"F sheetmetal_1/flat:{0}:back", 115, 18.25, 1.5},
    {"F sheetmetal_1/flat:{1}", 115, 40, 14.25},
    {"F sheetmetal_1/flat:{1}:back", 115, 38.5, 14.25},
    {"F sheetmetal_1/start:{0}", 115, 0, 0.75},
};

// clang-format on

/// The centroid of @p face's outer loop, by area: what a face is, whatever corners stand in its
/// sides (a Boolean's T-junctions).
Vec3 centroidOf(const hz::topo::Face& face) {
    std::vector<Vec3> points;
    const hz::topo::HalfEdge* he = face.outerLoop->halfEdge;
    do {
        points.push_back(he->origin->point);
        he = he->next;
    } while (he != face.outerLoop->halfEdge);
    Vec3 sum;
    double total = 0.0;
    for (std::size_t i = 1; i + 1 < points.size(); ++i) {
        const double area = (points[i] - points[0]).cross(points[i + 1] - points[0]).length();
        sum = sum + (points[0] + points[i] + points[i + 1]) * (area / 3.0);
        total += area;
    }
    return total > 0.0 ? sum / total : points.front();
}

/// @p tag with the two faces an edge `<source>/edge:<a>|<b>` is named after in sorted order:
/// nameEdgesLogically sorts them as they are named, and "{k}" stands for entities whose ids sort
/// otherwise in another run ("e9" after "e10").
std::string canonical(const std::string& tag) {
    const std::size_t edge = tag.find("/edge:");
    if (edge == std::string::npos) return tag;
    const std::size_t a = edge + 6;
    const std::size_t bar = tag.find('|', a);
    if (bar == std::string::npos || tag.find('/', a) < bar) return tag;
    const std::size_t end = std::min(tag.find('/', bar), tag.size());
    std::string first = tag.substr(a, bar - a);
    std::string second = tag.substr(bar + 1, end - bar - 1);
    if (second < first) std::swap(first, second);
    return tag.substr(0, a) + first + "|" + second + tag.substr(end);
}

/// @p solid's places by name: "F <face>" and "E <edge>" (canonical()).
std::map<std::string, Vec3> placesOf(const hz::topo::Solid& solid) {
    std::map<std::string, Vec3> places;
    for (const auto& face : solid.faces()) {
        if (face.alive) places["F " + face.topoId.tag()] = centroidOf(face);
    }
    for (const auto& edge : solid.edges()) {
        if (!edge.alive) continue;
        places["E " + canonical(edge.topoId.tag())] =
            (edge.halfEdge->origin->point + edge.halfEdge->twin->origin->point) * 0.5;
    }
    return places;
}

/// @p recorded with each "{k}" the k-th entity of @p profile's name, "e<id>".
std::string named(std::string recorded, const Profile* profile) {
    if (profile == nullptr) return recorded;
    for (std::size_t k = 0; k < profile->size(); ++k) {
        const std::string mark = "{" + std::to_string(k) + "}";
        const std::string id = "e" + std::to_string((*profile)[k]->id());
        for (std::size_t at = recorded.find(mark); at != std::string::npos;
             at = recorded.find(mark)) {
            recorded.replace(at, mark.size(), id);
        }
    }
    return recorded;
}

/// The size of @p solid: its vertices' box's diagonal.
double sizeOf(const hz::topo::Solid& solid) {
    Vec3 lo(1e300, 1e300, 1e300);
    Vec3 hi(-1e300, -1e300, -1e300);
    for (const auto& v : solid.vertices()) {
        lo = Vec3(std::min(lo.x, v.point.x), std::min(lo.y, v.point.y), std::min(lo.z, v.point.z));
        hi = Vec3(std::max(hi.x, v.point.x), std::max(hi.y, v.point.y), std::max(hi.z, v.point.z));
    }
    return (hi - lo).length();
}

/// Each name of @p masters that @p bridge has names the same place, within 1e-9 of the size, but
/// those @p incomparable says to pass over; the names @p bridge has not are @p gone.
void expectNumberedAsMasters(const hz::topo::Solid& bridge, const Place* masters, std::size_t count,
                             const Profile* profile, const std::set<std::string>& gone,
                             const std::function<bool(const std::string&)>& incomparable = {}) {
    const auto places = placesOf(bridge);
    const double within = 1e-9 * sizeOf(bridge);
    std::set<std::string> missing;
    for (std::size_t i = 0; i < count; ++i) {
        const Place& place = masters[i];
        const std::string tag = canonical(named(place.tag, profile));
        const auto found = places.find(tag);
        if (found == places.end()) {
            missing.insert(tag);
            continue;
        }
        if (incomparable && incomparable(tag)) continue;
        EXPECT_LT((found->second - Vec3(place.x, place.y, place.z)).length(), within) << tag;
    }
    std::set<std::string> expected;
    for (const std::string& tag : gone) expected.insert(canonical(named(tag, profile)));
    EXPECT_EQ(missing, expected);
}

template <std::size_t N>
void expectNumberedAsMasters(const hz::topo::Solid& bridge, const Place (&masters)[N],
                             const Profile* profile, const std::set<std::string>& gone,
                             const std::function<bool(const std::string&)>& incomparable = {}) {
    expectNumberedAsMasters(bridge, masters, N, profile, gone, incomparable);
}

/// Every edge of @p bridge named for an edge of @p exact (its name, or `<name>/chord:<k>`) lies on
/// that edge's curve: no line of a grid has an exact edge's name (Ruling 18).
void expectChordsOnTheirEdges(const hz::topo::Solid& bridge, const hz::topo::Solid& exact) {
    std::map<std::string, const hz::topo::Edge*> byName;
    for (const auto& e : exact.edges()) byName[e.topoId.tag()] = &e;
    const double within = 1e-9 * sizeOf(bridge);
    for (const auto& e : bridge.edges()) {
        auto found = byName.find(e.topoId.tag());
        if (found == byName.end()) found = byName.find(hz::model::logicalEdge(e.topoId.tag()));
        if (found == byName.end()) continue;
        const hz::geo::Curve3& curve = *found->second->exactCurve;
        for (const hz::topo::Vertex* v : {e.halfEdge->origin, e.halfEdge->twin->origin}) {
            const Vec3 on = curve.evaluate(curve.closestParameter(v->point));
            EXPECT_LT((on - v->point).length(), within) << e.topoId.tag();
        }
    }
}

std::shared_ptr<hz::draft::DraftEntity> line(Vec2 a, Vec2 b) {
    return std::make_shared<hz::draft::DraftLine>(a, b);
}

std::shared_ptr<hz::draft::DraftEntity> arc(Vec2 c, double r, double a0, double a1) {
    return std::make_shared<hz::draft::DraftArc>(c, r, a0, a1);
}

std::shared_ptr<hz::draft::DraftEntity> circle(Vec2 c, double r) {
    return std::make_shared<hz::draft::DraftCircle>(c, r);
}

/// A primitive named "primitive_1" at 8 segments a turn, built: its bridge copy and its exact
/// body.
hz::doc::FeatureOutput built(std::unique_ptr<PrimitiveFeature> primitive) {
    primitive->restoreFeatureID("primitive_1");
    if (primitive->isFaceted()) {
        EXPECT_TRUE(primitive->setParameter("segments", 8));
    }
    std::string why;
    auto out = primitive->executeWithExact({}, nullptr, &why);
    EXPECT_NE(out.faceted, nullptr) << why;
    EXPECT_NE(out.exact, nullptr) << why;
    return out;
}

/// @p profile extruded by @p distance along @p direction at 8 segments a turn, "x": its exact
/// form and its bridge copy.
hz::model::Extrude::ExactAndBridge extruded(const Profile& profile, const Vec3& direction,
                                            double distance) {
    std::string why;
    auto out = hz::model::Extrude::exactAndBridge(profile, hz::draft::SketchPlane(), direction,
                                                  distance, "x", 8, 0.0, &why);
    EXPECT_NE(out.faceted, nullptr) << why;
    // Extrude::execute gives the same bridge, named alike.
    const auto executed =
        hz::model::Extrude::execute(profile, hz::draft::SketchPlane(), direction, distance, "x", 8,
                                    0.0, &why, hz::model::NamingScheme::Stable);
    EXPECT_NE(executed, nullptr) << why;
    if (executed && out.faceted) {
        std::set<std::string> a;
        std::set<std::string> b;
        for (const auto& [tag, place] : placesOf(*executed)) a.insert(tag);
        for (const auto& [tag, place] : placesOf(*out.faceted)) b.insert(tag);
        EXPECT_EQ(a, b);
    }
    return out;
}

/// @p profile turned by @p angle about the sketch's y axis at @p segments a turn (8 unless said),
/// "x": its exact form and its bridge copy.
hz::model::Revolve::ExactAndBridge revolved(const Profile& profile, double angle,
                                            int segments = 8) {
    std::string why;
    auto out = hz::model::Revolve::exactAndBridge(profile, hz::draft::SketchPlane(), Vec3(),
                                                  Vec3(0, 1, 0), angle, "x", segments, 0.0, &why);
    EXPECT_NE(out.faceted, nullptr) << why;
    // Revolve::execute gives the same bridge, named alike.
    const auto executed =
        hz::model::Revolve::execute(profile, hz::draft::SketchPlane(), Vec3(), Vec3(0, 1, 0), angle,
                                    "x", segments, 0.0, &why, hz::model::NamingScheme::Stable);
    EXPECT_NE(executed, nullptr) << why;
    if (executed && out.faceted) {
        std::set<std::string> a;
        std::set<std::string> b;
        for (const auto& [tag, place] : placesOf(*executed)) a.insert(tag);
        for (const auto& [tag, place] : placesOf(*out.faceted)) b.insert(tag);
        EXPECT_EQ(a, b);
    }
    return out;
}

Profile slot() {
    return {line({0, -5}, {20, -5}), arc({20, 0}, 5, -kPi / 2, kPi / 2), line({20, 5}, {0, 5}),
            arc({0, 0}, 5, kPi / 2, 3 * kPi / 2)};
}

// The revolves' profiles, as the tables were recorded from.

Profile rectangle() {
    return {line({0, 0}, {3, 0}), line({3, 0}, {3, 5}), line({3, 5}, {0, 5}), line({0, 5}, {0, 0})};
}

Profile triangle() {
    return {line({0, 0}, {3, 0}), line({3, 0}, {0, 4}), line({0, 4}, {0, 0})};
}

Profile semicircle() {
    return {arc({0, 0}, 2, -kPi / 2, kPi / 2), line({0, 2}, {0, -2})};
}

Profile lemon() {
    auto bulge = std::make_shared<hz::draft::DraftArc>(Vec2(-1, 0), 2, -kPi / 3, kPi / 3);
    const Vec2 from = bulge->startPoint();
    const Vec2 to = bulge->endPoint();
    return {bulge, line(to, from)};
}

Profile apple() {
    auto round = std::make_shared<hz::draft::DraftArc>(Vec2(1, 0), 2, -2 * kPi / 3, 2 * kPi / 3);
    const Vec2 from = round->startPoint();
    const Vec2 to = round->endPoint();
    return {round, line(to, from)};
}

/// A tangent ogive, 4 high on a base of radius 2: an arc of radius 5 about (-3, 0), across the
/// axis, from the base's rim to the tip on the axis, then down the axis and out along the base.
Profile ogive() {
    auto nose = std::make_shared<hz::draft::DraftArc>(Vec2(-3, 0), 5, 0.0, std::atan2(4.0, 3.0));
    const Vec2 tip = nose->endPoint();
    return {nose, line(tip, {0, 0}), line({0, 0}, {2, 0})};
}

Profile poleAndApex() {
    return {arc({0, 0}, 3, -kPi / 2, 0), line({3, 0}, {0, 4}), line({0, 4}, {0, -3})};
}

Profile washer() {
    return {line({2, 0}, {4, 0}), line({4, 0}, {4, 3}), line({4, 3}, {2, 3}), line({2, 3}, {2, 0})};
}

Profile holed() {
    return {line({1, 0}, {5, 0}), line({5, 0}, {5, 4}), line({5, 4}, {1, 4}), line({1, 4}, {1, 0}),
            circle({3, 2}, 1)};
}

/// The slot chained from its top line drawn left to right: clockwise.
Profile clockwiseSlot() {
    return {line({0, 5}, {20, 5}), arc({20, 0}, 5, -kPi / 2, kPi / 2), line({20, -5}, {0, -5}),
            arc({0, 0}, 5, kPi / 2, 3 * kPi / 2)};
}

}  // namespace

// The curved primitives, placed or not, have master's facets, chords and seams. Where an exact
// seam has several chords (a sphere's meridian at u = 0, a torus's outer equator and its tube at
// u = 0) the seam is named after master's edge at its first chord, and that chord keeps master's
// name at master's place (Ruling 51); the chords after it are `<seam>/chord:<k>`: master's names
// of those, each a seam of its own, are gone (re-baselined: the first chord's name was gone too).
TEST(BridgeNumbering, PrimitivesAreNumberedAsMastersWere) {
    struct Case {
        const char* what;
        std::unique_ptr<PrimitiveFeature> primitive;
        const Place* table;
        std::size_t size;
        std::set<std::string> gone;
        bool placed = false;
    };
    std::vector<Case> cases;
    cases.push_back({"a cylinder",
                     PrimitiveFeature::makeCylinder(2.0, 5.0),
                     kCylinder,
                     std::size(kCylinder),
                     {}});
    cases.push_back({"a cylinder stood at (1, -2, 3) along (0.3, 1, 0.6)",
                     PrimitiveFeature::makeCylinder(2.0, 5.0),
                     kPlacedCylinder,
                     std::size(kPlacedCylinder),
                     {},
                     true});
    // The meridian at u = 0, from pole to pole: named after master's chord at the south pole. At
    // this fineness that is `band/seam:49`, and it kept the name. But master counted the lines
    // before it, so the seam had another name at each fineness, and what was placed on it was lost
    // when the count was changed. Since stage 5 it goes by its name at the default fineness, 32
    // facets a turn, whatever its own (model::nameSeamsAs): `band/seam:961`. A file of before finds
    // it by the old one (formerSeams, below).
    cases.push_back({"a sphere",
                     PrimitiveFeature::makeSphere(3.0),
                     kSphere,
                     std::size(kSphere),
                     {"E primitive_1/band/seam:2", "E primitive_1/band/seam:18",
                      "E primitive_1/band/seam:34", "E primitive_1/band/seam:49"}});
    cases.push_back({"a frustum",
                     PrimitiveFeature::makeCone(3.0, 1.0, 4.0),
                     kFrustum,
                     std::size(kFrustum),
                     {}});
    cases.push_back({"a cone to its top",
                     PrimitiveFeature::makeCone(2.0, 0.0, 3.0),
                     kConeToItsTop,
                     std::size(kConeToItsTop),
                     {}});
    cases.push_back({"a cone from its bottom",
                     PrimitiveFeature::makeCone(0.0, 2.0, 3.0),
                     kConeFromItsBottom,
                     std::size(kConeFromItsBottom),
                     {}});
    // The outer equator (8 chords, its first `patch/seam:0`) and the tube's circle at u = 0 (4,
    // its first `patch/seam:3`).
    cases.push_back({"a torus",
                     PrimitiveFeature::makeTorus(5.0, 1.5),
                     kTorus,
                     std::size(kTorus),
                     {"E primitive_1/patch/seam:6", "E primitive_1/patch/seam:9",
                      "E primitive_1/patch/seam:11", "E primitive_1/patch/seam:12",
                      "E primitive_1/patch/seam:20", "E primitive_1/patch/seam:28",
                      "E primitive_1/patch/seam:36", "E primitive_1/patch/seam:44",
                      "E primitive_1/patch/seam:52", "E primitive_1/patch/seam:60"}});
    cases.push_back({"a box", PrimitiveFeature::makeBox(2.0, 3.0, 4.0), kBox, std::size(kBox), {}});
    for (Case& c : cases) {
        SCOPED_TRACE(c.what);
        if (c.placed) {
            ASSERT_TRUE(c.primitive->setVector("basePoint", Vec3(1.0, -2.0, 3.0)));
            ASSERT_TRUE(c.primitive->setVector("axisDirection", Vec3(0.3, 1.0, 0.6)));
        }
        const auto out = built(std::move(c.primitive));
        ASSERT_NE(out.faceted, nullptr);
        ASSERT_NE(out.exact, nullptr);
        expectNumberedAsMasters(*out.faceted, c.table, c.size, nullptr, c.gone);
        expectChordsOnTheirEdges(*out.faceted, *out.exact);
    }
    auto ball = PrimitiveFeature::makeSphere(3.0);
    ball->restoreFeatureID("primitive_1");
    ASSERT_TRUE(ball->setParameter("segments", 8));
    const auto former = ball->formerSeams();
    ASSERT_EQ(former.count("primitive_1/band/seam:49"), 1u);
    EXPECT_EQ(former.at("primitive_1/band/seam:49"), "primitive_1/band/seam:961");
}

TEST(BridgeNumbering, ExtrusionsAreNumberedAsMastersWere) {
    const Vec3 up(0, 0, 1);
    {
        SCOPED_TRACE("a slot, up");
        const Profile p = slot();
        const auto out = extruded(p, up, 3.0);
        ASSERT_NE(out.faceted, nullptr);
        expectNumberedAsMasters(*out.faceted, kSlotUp, &p, {});
        expectChordsOnTheirEdges(*out.faceted, *out.exact);
    }
    {
        SCOPED_TRACE("a slot, down");
        const Profile p = slot();
        const auto out = extruded(p, up, -3.0);
        ASSERT_NE(out.faceted, nullptr);
        expectNumberedAsMasters(*out.faceted, kSlotDown, &p, {});
        expectChordsOnTheirEdges(*out.faceted, *out.exact);
    }
    {
        SCOPED_TRACE("a clockwise slot, up");
        const Profile p = clockwiseSlot();
        const auto out = extruded(p, up, 3.0);
        ASSERT_NE(out.faceted, nullptr);
        expectNumberedAsMasters(*out.faceted, kClockwiseSlotUp, &p, {});
        expectChordsOnTheirEdges(*out.faceted, *out.exact);
    }
    {
        SCOPED_TRACE("a clockwise slot, down");
        const Profile p = clockwiseSlot();
        const auto out = extruded(p, up, -3.0);
        ASSERT_NE(out.faceted, nullptr);
        expectNumberedAsMasters(*out.faceted, kClockwiseSlotDown, &p, {});
        expectChordsOnTheirEdges(*out.faceted, *out.exact);
    }
    {
        SCOPED_TRACE("a disc");
        const Profile p = {circle({3, 4}, 6)};
        const auto out = extruded(p, up, 3.0);
        ASSERT_NE(out.faceted, nullptr);
        expectNumberedAsMasters(*out.faceted, kDisc, &p, {});
        expectChordsOnTheirEdges(*out.faceted, *out.exact);
    }
    {
        // Its two lines along the offset part the same two faces: `.../chord:0` and `/chord:1`,
        // in master's order, the exact edges renamed with them.
        SCOPED_TRACE("a half disc");
        const Profile p = {line({-5, 0}, {5, 0}), arc({0, 0}, 5, 0, kPi)};
        const auto out = extruded(p, up, 2.0);
        ASSERT_NE(out.faceted, nullptr);
        expectNumberedAsMasters(*out.faceted, kHalfDisc, &p, {});
        expectChordsOnTheirEdges(*out.faceted, *out.exact);
    }
    {
        SCOPED_TRACE("a slot at a slant");
        const Profile p = slot();
        const auto out = extruded(p, Vec3(0.3, -0.2, 1.0).normalized(), 3.0);
        ASSERT_NE(out.faceted, nullptr);
        expectNumberedAsMasters(*out.faceted, kObliqueSlot, &p, {});
        expectChordsOnTheirEdges(*out.faceted, *out.exact);
    }
}

// A profile of several loops was master's Booleans: what they made is not the bridge's, on
// purpose (Task 5). A plate with two holes: master's Boolean split each cap in two, so every name
// of a cap's piece, and of the edges between a piece and a hole's wall or the other piece, is gone
// (the bridge's caps are one face each, with the holes); everything else is master's, the hole
// walls' facets and seams included.
TEST(BridgeNumbering, APlateWithHolesIsNumberedAsMastersWasWhereItCanBe) {
    const Profile p = {line({0, 0}, {100, 0}), line({100, 0}, {100, 60}), line({100, 60}, {0, 60}),
                       line({0, 60}, {0, 0}),  circle({20, 30}, 5),       circle({70, 30}, 8)};
    const auto out = extruded(p, Vec3(0, 0, 1), 10.0);
    ASSERT_NE(out.faceted, nullptr);
    std::set<std::string> gone;
    for (const Place& place : kPlate) {
        if (std::string(place.tag).find("/piece:") != std::string::npos) gone.insert(place.tag);
    }
    EXPECT_EQ(gone.size(), 54u);
    expectNumberedAsMasters(*out.faceted, kPlate, &p, gone);
    expectChordsOnTheirEdges(*out.faceted, *out.exact);
}

// A square with a square hole and a disc inside it: master joined the disc to the square with a
// Boolean union, which merged and sewed its facets again, and numbered the disc's chords and
// seams (`x~region1/...`) in the order that merge left them: not comparable, and not compared
// (the chords and seams of `x~region1` are those names, at other places; Task 11 rewrites a saved
// chord's name to its curve's). The square's caps were split in two (`/piece:`), gone. Every face,
// and every other edge, is master's.
TEST(BridgeNumbering, AnIslandIsNumberedAsMastersWasWhereItCanBe) {
    const Profile p = {line({0, 0}, {40, 0}),    line({40, 0}, {40, 40}),  line({40, 40}, {0, 40}),
                       line({0, 40}, {0, 0}),    line({10, 10}, {30, 10}), line({30, 10}, {30, 30}),
                       line({30, 30}, {10, 30}), line({10, 30}, {10, 10}), circle({20, 20}, 5)};
    const auto out = extruded(p, Vec3(0, 0, 1), 4.0);
    ASSERT_NE(out.faceted, nullptr);
    std::set<std::string> gone;
    for (const Place& place : kIsland) {
        if (std::string(place.tag).find("/piece:") != std::string::npos) gone.insert(place.tag);
    }
    const auto merged = [](const std::string& tag) { return tag.rfind("E x~region1/", 0) == 0; };
    expectNumberedAsMasters(*out.faceted, kIsland, &p, gone, merged);
    expectChordsOnTheirEdges(*out.faceted, *out.exact);
}

// Revolves (Ruling 21): each face, chord and seam master's Stable revolve named, the bridge names
// alike, at the same place. Through a whole turn: a cylinder with discs, an apex cone, a ball, a
// torus, a lemon, a washer's rings and a hemisphere under a cone (a pole and an apex); through
// part of one, a ball's lune, a torus's sector and the hemisphere and cone a quarter turn and 359.9
// degrees. A curved face's exact seam of several chords (the profile's arc at u = 0, and a torus's
// rim at its corner, which its face meets on both sides) is named after master's edge at its first
// chord, which keeps master's name (Ruling 51), its chords after it `<seam>/chord:<k>`, as a
// primitive's are: master's names of those chords, each a seam of its own between two of master's
// facets, are gone (re-baselined: the first chord's name was gone too).
TEST(BridgeNumbering, RevolvesAreNumberedAsMastersWere) {
    struct Case {
        const char* what;
        Profile profile;
        double angle;
        const Place* table;
        std::size_t size;
        std::set<std::string> gone;
    };
    std::vector<Case> cases;
    cases.push_back(
        {"a rectangle", rectangle(), 2 * kPi, kTurnedRectangle, std::size(kTurnedRectangle), {}});
    cases.push_back(
        {"a triangle", triangle(), 2 * kPi, kTurnedTriangle, std::size(kTurnedTriangle), {}});
    // The meridian, its four chords, the first `seam:1`.
    cases.push_back(
        {"a half disc",
         semicircle(),
         2 * kPi,
         kTurnedSemicircle,
         std::size(kTurnedSemicircle),
         {"E x/revolved:{0}/seam:5", "E x/revolved:{0}/seam:8", "E x/revolved:{0}/seam:10"}});
    cases.push_back({"a half disc, a quarter turn",
                     semicircle(),
                     kPi / 2,
                     kTurnedSemicircleQuarter,
                     std::size(kTurnedSemicircleQuarter),
                     {}});
    // The rim its corner turns (eight chords, the first `seam:2`) and the circle at u = 0 (eight,
    // the first `seam:3`).
    cases.push_back(
        {"a torus",
         {circle({5, 0}, 1)},
         2 * kPi,
         kTurnedTorus,
         std::size(kTurnedTorus),
         {"E x/revolved:{0}/seam:6", "E x/revolved:{0}/seam:9", "E x/revolved:{0}/seam:12",
          "E x/revolved:{0}/seam:15", "E x/revolved:{0}/seam:18", "E x/revolved:{0}/seam:21",
          "E x/revolved:{0}/seam:23", "E x/revolved:{0}/seam:26", "E x/revolved:{0}/seam:42",
          "E x/revolved:{0}/seam:58", "E x/revolved:{0}/seam:74", "E x/revolved:{0}/seam:90",
          "E x/revolved:{0}/seam:106", "E x/revolved:{0}/seam:121"}});
    // The rim its corner turns, two chords, the first `seam:2`.
    cases.push_back({"a torus, a quarter turn",
                     {circle({5, 0}, 1)},
                     kPi / 2,
                     kTurnedTorusQuarter,
                     std::size(kTurnedTorusQuarter),
                     {"E x/revolved:{0}/seam:17"}});
    // Its arc, three chords, the first `seam:1`.
    cases.push_back({"a lemon",
                     lemon(),
                     2 * kPi,
                     kTurnedLemon,
                     std::size(kTurnedLemon),
                     {"E x/revolved:{0}/seam:5", "E x/revolved:{0}/seam:7"}});
    // The hemisphere's arc, two chords, the first `seam:1`; the cone's line is one.
    cases.push_back({"a pole and an apex",
                     poleAndApex(),
                     2 * kPi,
                     kTurnedPoleApex,
                     std::size(kTurnedPoleApex),
                     {"E x/revolved:{0}/seam:4"}});
    cases.push_back({"a pole and an apex, a quarter turn",
                     poleAndApex(),
                     kPi / 2,
                     kTurnedPoleApexQuarter,
                     std::size(kTurnedPoleApexQuarter),
                     {}});
    cases.push_back({"a pole and an apex, 359.9 degrees",
                     poleAndApex(),
                     359.9 * kPi / 180.0,
                     kTurnedPoleApexAlmost,
                     std::size(kTurnedPoleApexAlmost),
                     {}});
    cases.push_back({"a washer", washer(), 2 * kPi, kTurnedWasher, std::size(kTurnedWasher), {}});
    for (Case& c : cases) {
        SCOPED_TRACE(c.what);
        const auto out = revolved(c.profile, c.angle);
        ASSERT_NE(out.faceted, nullptr);
        ASSERT_NE(out.exact, nullptr);
        expectNumberedAsMasters(*out.faceted, c.table, c.size, &c.profile, c.gone);
        expectChordsOnTheirEdges(*out.faceted, *out.exact);
    }
}

// NURBS surfaces of revolution from pole to pole, a lemon and an apple, at 12 segments, where a
// NURBS surface's u is no angle between its rational arcs' knots (Ruling 24: their points inside
// are their first meridian turned to master's angles): every place is master's. The seam (the
// arc at u = 0) is named after master's edge at its first chord, which keeps that name, as above:
// master's names of its other chords (the lemon's three of four, the apple's seven of eight) are
// gone (re-baselined from four and eight); a quarter turn has no seam.
TEST(BridgeNumbering, ALemonAndAnAppleAreNumberedAsMastersWere) {
    struct Case {
        const char* what;
        Profile profile;
        double angle;
        const Place* table;
        std::size_t size;
        std::size_t gone;
    };
    std::vector<Case> cases;
    cases.push_back({"a lemon", lemon(), 2 * kPi, kTurnedLemon12, std::size(kTurnedLemon12), 3});
    cases.push_back({"a lemon, a quarter turn", lemon(), kPi / 2, kTurnedLemonQuarter12,
                     std::size(kTurnedLemonQuarter12), 0});
    cases.push_back({"an apple", apple(), 2 * kPi, kTurnedApple12, std::size(kTurnedApple12), 7});
    for (Case& c : cases) {
        SCOPED_TRACE(c.what);
        const auto out = revolved(c.profile, c.angle, 12);
        ASSERT_NE(out.faceted, nullptr);
        ASSERT_NE(out.exact, nullptr);
        // The chords of the exact seam: master's seams of the face along u = 0.
        const auto places = placesOf(*out.faceted);
        std::set<std::string> gone;
        for (std::size_t i = 0; i < c.size; ++i) {
            const std::string tag = c.table[i].tag;
            if (tag.rfind("E ", 0) == 0 && tag.find("/seam:") != std::string::npos &&
                places.count(canonical(named(tag, &c.profile))) == 0) {
                gone.insert(tag);
            }
        }
        EXPECT_EQ(gone.size(), c.gone);
        for (const std::string& tag : gone) {
            const Place* place = std::find_if(c.table, c.table + c.size,
                                              [&tag](const Place& p) { return p.tag == tag; });
            ASSERT_NE(place, c.table + c.size);
            EXPECT_LT(std::abs(place->z), 1e-9) << tag << ": on the profile's plane, at u = 0";
        }
        expectNumberedAsMasters(*out.faceted, c.table, c.size, &c.profile, gone);
        expectChordsOnTheirEdges(*out.faceted, *out.exact);
    }
}

// A profile touching the axis at one point, a diamond: its two cones meet at their apex, where
// master's revolve keeps a vertex of each (Ruling 45's review). Each exact seam is named after
// master's edge where its first chord lies, and every exact edge's name names an edge of the
// faceted copy lying on it (its own, or one of its chords): a seam whose chords are not found from
// the apex keeps its own name, and master's chord there is renumbered past it, silently, which
// this catches. A whole turn and a quarter.
TEST(BridgeNumbering, ConesMeetingAtAnAxisPointAreNamedAsMastersWere) {
    const Profile diamond = {line({0, 0}, {1, -1}), line({1, -1}, {2, 0}), line({2, 0}, {1, 1}),
                             line({1, 1}, {0, 0})};
    // Tilted and off the origin, the apex is turned to points a rounding apart: master's sewer
    // welds each cone's, and the two cones' vertices there need not be bitwise one.
    const Vec3 normal = Vec3(1, 2, 3).normalized();
    const Vec3 across = Vec3(3, 0, -1).normalized();
    const hz::draft::SketchPlane tilted(Vec3(0.3, 0.7, 1.1), normal, across);
    struct Case {
        const char* what;
        double angle;
        hz::draft::SketchPlane plane;
        std::set<std::string> seams;  ///< the exact solid's seams, named as master named them
    };
    const std::set<std::string> wholeTurn = {"x/revolved:{0}/seam:0", "x/revolved:{1}/seam:1",
                                             "x/revolved:{2}/seam:1", "x/revolved:{3}/seam:1"};
    const std::vector<Case> cases = {
        {"a whole turn", 2 * kPi, hz::draft::SketchPlane(), wholeTurn},
        {"a quarter turn", kPi / 2, hz::draft::SketchPlane(), {}},
        {"a whole turn, tilted", 2 * kPi, tilted, wholeTurn},
    };
    for (const Case& c : cases) {
        SCOPED_TRACE(c.what);
        // The axis is the sketch's y axis through its origin, as `revolved` turns it.
        std::string why;
        const auto out = hz::model::Revolve::exactAndBridge(
            diamond, c.plane, c.plane.origin(), c.plane.yAxis(), c.angle, "x", 8, 0.0, &why);
        ASSERT_NE(out.faceted, nullptr) << why;
        ASSERT_NE(out.exact, nullptr) << why;
        std::set<std::string> seams;
        for (const auto& e : out.exact->edges()) {
            const hz::topo::HalfEdge* he = e.halfEdge;
            if (e.alive && hz::model::logicalFace(he->face->topoId.tag()) ==
                               hz::model::logicalFace(he->twin->face->topoId.tag())) {
                seams.insert(e.topoId.tag());
            }
        }
        std::set<std::string> expected;
        for (const std::string& seam : c.seams) expected.insert(named(seam, &diamond));
        EXPECT_EQ(seams, expected);
        std::map<std::string, int> onTheCopy;
        for (const auto& e : out.faceted->edges()) {
            ++onTheCopy[e.topoId.tag()];
            ++onTheCopy[hz::model::logicalEdge(e.topoId.tag())];
        }
        for (const auto& e : out.exact->edges()) {
            if (!e.alive) continue;
            EXPECT_GT(onTheCopy[e.topoId.tag()], 0)
                << e.topoId.tag() << " names no edge of the copy";
        }
        expectChordsOnTheirEdges(*out.faceted, *out.exact);
    }
}

// The same diamond, its cones' two vertices at the apex moved a rounding apart (2e-12, within the
// 1e-9 of its size that names are matched within): they are still one place, so naming the copy
// again (model::nameAsMastersNamed) finds each seam's chord from the apex and changes no name.
// Vertices merged only where they are bitwise one would leave a seam's chord unfound, and master's
// edge there renumbered.
TEST(BridgeNumbering, VerticesARoundingApartAreOnePlace) {
    const Profile diamond = {line({0, 0}, {1, -1}), line({1, -1}, {2, 0}), line({2, 0}, {1, 1}),
                             line({1, 1}, {0, 0})};
    auto out = revolved(diamond, 2 * kPi);
    ASSERT_NE(out.faceted, nullptr);
    ASSERT_NE(out.exact, nullptr);
    std::vector<hz::topo::Vertex*> apex;
    for (auto& v : out.faceted->vertices()) {
        if (v.alive && v.point.length() < 1e-12) apex.push_back(&v);
    }
    ASSERT_EQ(apex.size(), 2u) << "a vertex of each cone at the apex";
    apex[0]->point = Vec3(1e-12, 0, 0);
    apex[1]->point = Vec3(-1e-12, 0, 0);
    std::multiset<std::string> before;
    for (const auto& e : out.faceted->edges()) before.insert(e.topoId.tag());
    hz::model::nameAsMastersNamed(*out.faceted, *out.exact);
    std::multiset<std::string> after;
    for (const auto& e : out.faceted->edges()) after.insert(e.topoId.tag());
    EXPECT_EQ(after, before);
    std::set<std::string> onTheCopy;  // each edge's name, and its curve's
    for (const std::string& tag : after) {
        onTheCopy.insert(tag);
        onTheCopy.insert(hz::model::logicalEdge(tag));
    }
    for (const auto& e : out.exact->edges()) {
        if (e.alive) {
            EXPECT_EQ(onTheCopy.count(e.topoId.tag()), 1u) << e.topoId.tag() << " names no edge";
        }
    }
    expectChordsOnTheirEdges(*out.faceted, *out.exact);
}

// A NURBS surface of revolution from a rim to a pole, an ogive's nose, at 12 segments (Ruling 24:
// its points inside its first meridian turned to master's angles), and its flat base, one disc as
// master's whole turn made it: every place is master's. Its seam (the arc at u = 0, two chords)
// is named after master's edge at its first chord, which keeps that name (Ruling 51): master's
// name of its second chord is gone (re-baselined: both were).
TEST(BridgeNumbering, AnOgiveIsNumberedAsMastersWas) {
    const Profile p = ogive();
    const auto out = revolved(p, 2 * kPi, 12);
    ASSERT_NE(out.faceted, nullptr);
    ASSERT_NE(out.exact, nullptr);
    const auto places = placesOf(*out.faceted);
    std::set<std::string> gone;
    for (const Place& place : kTurnedOgive12) {
        const std::string tag = place.tag;
        if (tag.rfind("E ", 0) == 0 && tag.find("/seam:") != std::string::npos &&
            places.count(canonical(named(tag, &p))) == 0) {
            gone.insert(tag);
            EXPECT_LT(std::abs(place.z), 1e-9) << tag << ": on the profile's plane, at u = 0";
        }
    }
    EXPECT_EQ(gone.size(), 1u);
    expectNumberedAsMasters(*out.faceted, kTurnedOgive12, &p, gone);
    expectChordsOnTheirEdges(*out.faceted, *out.exact);
}

// Through part of a turn a flat face of a revolve is a sector of a disc or a ring, and its faceted
// copy is master's own revolve (Ruling 44): master's facets of it (`revolved:<entity>/facet:<k>`, a
// quad for each step) and the seams between them are there again, every name master gave at its
// place (re-baselined: Ruling 25 made the sector one face, and its facets and seams were gone).
TEST(BridgeNumbering, APartialTurnsFlatFacesAreMastersFacets) {
    for (const bool isWasher : {false, true}) {
        SCOPED_TRACE(isWasher ? "a washer" : "a rectangle");
        const Profile p = isWasher ? washer() : rectangle();
        const auto out = revolved(p, kPi / 2);
        ASSERT_NE(out.faceted, nullptr);
        const Place* table = isWasher ? kTurnedWasherQuarter : kTurnedRectangleQuarter;
        const std::size_t size =
            isWasher ? std::size(kTurnedWasherQuarter) : std::size(kTurnedRectangleQuarter);
        expectNumberedAsMasters(*out.faceted, table, size, &p, {});
        EXPECT_EQ(placesOf(*out.faceted).size(), size) << "no name master did not give";
    }
}

// A profile with a hole was master's Boolean of its square less the hole's cutter (Ruling 23).
// The bridge is named for the loops master turned, its square and its hole's cutter, as each was
// numbered before the Boolean. What the Boolean made is not the bridge's:
// - Through a whole turn the cutter was the hole's own torus, merged into the result as a cavity:
//   its facets are master's, but its chords and seams (`x~hole0/...`) were numbered by the merge,
//   not comparable and not compared (Task 11 rewrites a saved chord's name to its curve's); of
//   them, the 16 chords of its two exact seams (its rim, eight, and its circle at u = 0, eight)
//   are each seam's: its first keeps the name master's cutter gave it (Ruling 51), the 14 after
//   them are `<seam>/chord:<k>`, and 14 of master's names are gone (re-baselined from 16). Each
//   flat end was two pieces (`/piece:<k>`), gone; it is one ring.
// - Through a quarter turn each cap was cut in two (`/piece:<k>`), gone, and the cutter was turned
//   a twentieth further at each end, so none of its faces or edges lie where the hole's do: every
//   `x~hole0/` name of master's is gone, the hole's own numbered as the bridge numbers them. The
//   flat ends are one face each, as for any partial turn (their facets and seams gone).
// Every other face and edge is master's.
TEST(BridgeNumbering, AHoledRevolveIsNumberedAsMastersWasWhereItCanBe) {
    for (const double angle : {2 * kPi, kPi / 2}) {
        SCOPED_TRACE(angle);
        const bool whole = angle > kPi;
        const Profile p = holed();
        const auto out = revolved(p, angle);
        ASSERT_NE(out.faceted, nullptr);
        const Place* table = whole ? kTurnedHoled : kTurnedHoledQuarter;
        const std::size_t size = whole ? std::size(kTurnedHoled) : std::size(kTurnedHoledQuarter);
        const auto places = placesOf(*out.faceted);
        std::set<std::string> gone;
        int goneOfTheHole = 0;
        for (std::size_t i = 0; i < size; ++i) {
            const std::string tag = table[i].tag;
            const bool piece = tag.find("/piece:") != std::string::npos;
            const bool flat = !whole && (tag.find("x/revolved:{0}/") != std::string::npos ||
                                         tag.find("x/revolved:{2}/") != std::string::npos);
            const bool ofTheHole = tag.find("x~hole0/") != std::string::npos;
            if (piece || flat) {
                gone.insert(tag);
            } else if (ofTheHole && places.count(canonical(named(tag, &p))) == 0) {
                gone.insert(tag);
                ++goneOfTheHole;
            }
        }
        if (whole) {
            EXPECT_EQ(goneOfTheHole, 14)
                << "the chords of the hole's two exact seams, but each's first";
        } else {
            EXPECT_GT(goneOfTheHole, 0);
        }
        const auto merged = [](const std::string& tag) {
            return tag.find("x~hole0/") != std::string::npos && tag.rfind("E ", 0) == 0;
        };
        expectNumberedAsMasters(*out.faceted, table, size, &p, gone, merged);
        expectChordsOnTheirEdges(*out.faceted, *out.exact);
    }
}

// Hole tools (Ruling 21): each type's tool, a revolve of its half-section renamed for what each
// surface is, is numbered as master's was, its facets, its rims' chords and its seams, every one.
TEST(BridgeNumbering, HoleToolsAreNumberedAsMastersWere) {
    struct Case {
        const char* what;
        const Place* table;
        std::size_t size;
    };
    const std::vector<Case> cases = {
        {"simple", kSimpleHoleTool, std::size(kSimpleHoleTool)},
        {"counterbore", kCounterboreHoleTool, std::size(kCounterboreHoleTool)},
        {"countersink", kCountersinkHoleTool, std::size(kCountersinkHoleTool)}};
    for (std::size_t type = 0; type < cases.size(); ++type) {
        const Case& c = cases[type];
        SCOPED_TRACE(c.what);
        auto box = PrimitiveFeature::makeBox(20, 20, 10);
        box->restoreFeatureID("primitive_1");
        std::string why;
        const auto part = box->execute(nullptr, &why);
        ASSERT_NE(part, nullptr) << why;
        auto hole = hz::doc::HoleFeature::make("primitive_1/top", Vec3(10, 10, 10), 5.0, 6.0);
        hole->restoreFeatureID("hole_1");
        ASSERT_TRUE(hole->setParameter("segments", 8));
        if (type == 1) {
            ASSERT_TRUE(hole->setParameter("type", 1));
            ASSERT_TRUE(hole->setParameter("boreDiameter", 9.0));
            ASSERT_TRUE(hole->setParameter("boreDepth", 3.0));
        } else if (type == 2) {
            ASSERT_TRUE(hole->setParameter("type", 2));
            ASSERT_TRUE(hole->setParameter("sinkDiameter", 10.0));
            ASSERT_TRUE(hole->setParameter("sinkAngle", kPi / 2));
        }
        hz::doc::BuildContext context;
        context.part = part.get();
        const hz::doc::FeatureOutput tool = hole->executeWithExact(context, nullptr, &why);
        ASSERT_NE(tool.faceted, nullptr) << why;
        ASSERT_NE(tool.exact, nullptr) << why;
        expectNumberedAsMasters(*tool.faceted, c.table, c.size, nullptr, {});
        expectChordsOnTheirEdges(*tool.faceted, *tool.exact);
    }
}

// Sheet metal (Ruling 28, which supersedes Ruling 26's naming). Master's base flange was its
// cross-section's polygon extruded, each bend cut into bendSegments chords, each line of the
// polygon a line the build made anew, its face `<feature>/side:e<id>`: names no two builds shared,
// so nothing stored by one lasted to the next. The exact flange is named after its sketch: each
// flat `flat:<S>` and `flat:<S>:back`, each bend `bend:<S>-<S'>` and `bend:<S>-<S'>:back`, the
// ends `start:<S>` and `end:<S>`, S a segment of the sketch. Its bridge copy names every face and
// edge at the place its table pins (flats and bends, facets, chords and seams); its faceted copy
// is master's own flange (Ruling 44), every bend cut into master's bendSegments chords whatever
// its angle, so every face and edge is at a place master's was, renamed (re-baselined: the
// 60-degree bend's copy was cut from the exact flange into 6 chords a bend, its caps' outlines
// moved, and its stable table was that copy's). Of master's names only the caps' are still a
// flange's, at master's place. References saved to master's other names (format 31 and before) are
// reported by Task 11's migration (Ruling 28).
TEST(BridgeNumbering, ASheetIsNamedAfterItsSketchAtMastersPlaces) {
    struct Case {
        const char* what;
        std::vector<Vec2> points;
        hz::draft::SketchPlane plane;
        double thickness;
        double radius;
        double width;
        bool flipped;
        int perBend;
        const Place* masters;
        std::size_t mastersSize;
        const Place* stable;
        std::size_t stableSize;
    };
    const double c60 = std::cos(kPi / 3.0);
    const double s60 = std::sin(kPi / 3.0);
    const hz::draft::SketchPlane yz(Vec3(100, 0, 0), Vec3(1, 0, 0), Vec3(0, 1, 0));
    // clang-format off
    const std::vector<Case> cases = {
        {"an L", {{0, 0}, {50, 0}, {50, 30}}, {}, 2.0, 1.0, 20.0, false, 8,
         kSheetL, std::size(kSheetL), kStableSheetL, std::size(kStableSheetL)},
        {"an L flipped", {{0, 0}, {50, 0}, {50, 30}}, {}, 2.0, 1.0, 20.0, true, 2,
         kSheetLFlipped, std::size(kSheetLFlipped), kStableSheetLFlipped,
         std::size(kStableSheetLFlipped)},
        {"a Z", {{0, 0}, {40, 0}, {40, 30}, {80, 30}}, {}, 2.0, 1.0, 20.0, false, 2,
         kSheetZ, std::size(kSheetZ), kStableSheetZ, std::size(kStableSheetZ)},
        {"a 60-degree bend", {{0, 0}, {40, 0}, {40 + 30 * c60, 30 * s60}}, {}, 1.0, 2.0, 10.0,
         false, 8, kSheet60, std::size(kSheet60), kStableSheet60, std::size(kStableSheet60)},
        {"an L on the YZ plane", {{0, 0}, {40, 0}, {40, 25}}, yz, 1.5, 2.0, 30.0, false, 2,
         kSheetOnYZ, std::size(kSheetOnYZ), kStableSheetOnYZ, std::size(kStableSheetOnYZ)},
    };
    // clang-format on
    for (const Case& c : cases) {
        SCOPED_TRACE(c.what);
        auto sketch = std::make_shared<hz::doc::Sketch>(c.plane);
        Profile lines;
        for (std::size_t i = 0; i + 1 < c.points.size(); ++i) {
            lines.push_back(line(c.points[i], c.points[i + 1]));
            sketch->addEntity(lines.back());
        }
        SheetMetalFeature flange(sketch, c.thickness, c.radius, c.width);
        flange.restoreFeatureID("sheetmetal_1");
        ASSERT_TRUE(flange.setParameter("bendSegments", c.perBend));
        ASSERT_TRUE(flange.setParameter("flip", c.flipped ? 1.0 : 0.0));
        std::string why;
        const auto out = flange.executeWithExact({}, nullptr, &why);
        ASSERT_NE(out.faceted, nullptr) << why;
        ASSERT_NE(out.exact, nullptr) << why;
        const auto places = placesOf(*out.faceted);

        // Every name the sketch gives, at its place; and no other.
        expectNumberedAsMasters(*out.faceted, c.stable, c.stableSize, &lines, {});
        std::set<std::string> pinned;
        for (std::size_t i = 0; i < c.stableSize; ++i) {
            pinned.insert(canonical(named(c.stable[i].tag, &lines)));
        }
        std::set<std::string> built;
        for (const auto& entry : places) built.insert(entry.first);
        EXPECT_EQ(built, pinned);
        expectChordsOnTheirEdges(*out.faceted, *out.exact);

        // Of master's names, the caps' (at master's place).
        std::set<std::string> gone;
        for (std::size_t i = 0; i < c.mastersSize; ++i) {
            if (std::string(c.masters[i].tag).rfind("F sheetmetal_1/cap_", 0) != 0) {
                gone.insert(c.masters[i].tag);
            }
        }
        EXPECT_EQ(gone.size(), c.mastersSize - 2);
        expectNumberedAsMasters(*out.faceted, c.masters, c.mastersSize, nullptr, gone);

        // Master's own flange: every face and edge is at a place one of master's was.
        const double within = 1e-9 * sizeOf(*out.faceted);
        std::vector<Vec3> faces;
        std::vector<Vec3> edges;
        for (std::size_t i = 0; i < c.mastersSize; ++i) {
            const Vec3 at(c.masters[i].x, c.masters[i].y, c.masters[i].z);
            (c.masters[i].tag[0] == 'F' ? faces : edges).push_back(at);
        }
        ASSERT_EQ(faces.size(), out.faceted->faceCount());
        ASSERT_EQ(edges.size(), out.faceted->edges().size());
        for (const auto& entry : places) {
            const auto& masters = entry.first[0] == 'F' ? faces : edges;
            const bool found = std::any_of(masters.begin(), masters.end(), [&](const Vec3& at) {
                return (at - entry.second).length() < within;
            });
            EXPECT_TRUE(found) << entry.first << " is at no place of master's";
        }
    }
}

// The final review's K M8: facetExact names each chord after the exact edge it lies on, found by
// its two ends. A part of two cylinder bodies, one stood on the other, has two exact edges at the
// rim where they touch, with the same chords (a sheet's copy of it is cut so): which edge named
// them was whichever an unordered map of edges met last, which changed with where the edges were
// allocated. It is the edge first in the solid's order, every time.
TEST(BridgeNumbering, AChordTwoBodiesShareIsNamedAfterTheFirstEdge) {
    for (int run = 0; run < 16; ++run) {
        SCOPED_TRACE(run);
        hz::doc::Document part;
        part.setType(hz::doc::DocumentType::Part);
        part.featureTree().addFeature(PrimitiveFeature::makeCylinder(5.0, 10.0));
        auto top = PrimitiveFeature::makeCylinder(5.0, 10.0);
        ASSERT_TRUE(top->setVector("basePoint", Vec3(0, 0, 10)));
        part.featureTree().addFeature(std::move(top));
        ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
        const hz::topo::Solid* exact = part.exactSolid();
        ASSERT_NE(exact, nullptr) << part.exactNote();
        ASSERT_EQ(exact->shells().size(), 2u);
        const auto atTheJoin = [](const hz::topo::HalfEdge* he) {
            return std::abs(he->origin->point.z - 10.0) < 1e-9 &&
                   std::abs(he->twin->origin->point.z - 10.0) < 1e-9;
        };
        std::vector<std::string> rims;  // in the solid's order
        for (const auto& e : exact->edges()) {
            if (e.alive && e.exactCurve && atTheJoin(e.halfEdge)) rims.push_back(e.topoId.tag());
        }
        ASSERT_EQ(rims.size(), 2u) << "the lower body's top rim and the upper's bottom";
        const auto cut = hz::model::facetExact(*exact, hz::model::FacetResolution{32, 0.0});
        ASSERT_NE(cut.solid, nullptr) << cut.error;
        int chords = 0;
        for (const auto& e : cut.solid->edges()) {
            if (!e.alive || !atTheJoin(e.halfEdge)) continue;
            ++chords;
            EXPECT_EQ(hz::model::logicalEdge(e.topoId.tag()), rims.front()) << e.topoId.tag();
        }
        EXPECT_GE(chords, 32);
    }
}

// After an exact Boolean the part's facets are cut from its exact body, not made by its features:
// each still has the number its feature's own copy gave the facet at its place, whatever face of
// the part the Boolean cut, so what a file saved for one of an untouched face finds it (stage 5).
// A small block is bitten out of each face of each body in turn. No name is at another place than
// in the feature's own copy, on the bitten face neither, but for that face's seam: the Boolean lays
// it anew and names it for its way (`seam:0` round, `seam:1` along). What the copy names and the
// part has not is the quads master's revolve cut a flat face into through part of a turn, which is
// one face now, and the lines between them.
TEST(FacetExact, UntouchedFacesAreCutAsBefore) {
    struct Case {
        std::string what;
        std::unique_ptr<hz::topo::Solid> own, exact;
        hz::model::FacetResolution resolution;
    };
    std::vector<Case> cases;
    const auto add = [&cases](const std::string& what, auto&& made,
                              const hz::model::FacetResolution& resolution) {
        ASSERT_NE(made.faceted, nullptr) << what;
        ASSERT_NE(made.exact, nullptr) << what;
        cases.push_back({what, std::move(made.faceted), std::move(made.exact), resolution});
    };
    const auto primitive = [&add](const std::string& what, std::unique_ptr<PrimitiveFeature> made,
                                  bool placed = false) {
        if (placed) {
            ASSERT_TRUE(made->setVector("basePoint", Vec3(1.0, -2.0, 3.0)));
            ASSERT_TRUE(made->setVector("axisDirection", Vec3(0.3, 1.0, 0.6)));
        }
        if (made->isFaceted()) {
            ASSERT_TRUE(made->setParameter("segments", 8));
        }
        const auto resolution = made->facetResolution();
        add(what, built(std::move(made)), resolution);
    };
    primitive("a box", PrimitiveFeature::makeBox(2, 3, 4));
    primitive("a cylinder", PrimitiveFeature::makeCylinder(2, 5));
    primitive("a placed cylinder", PrimitiveFeature::makeCylinder(2, 5), true);
    primitive("a sphere", PrimitiveFeature::makeSphere(3));
    primitive("a placed sphere", PrimitiveFeature::makeSphere(3), true);
    primitive("a frustum", PrimitiveFeature::makeCone(3, 1, 4));
    primitive("a cone to its top", PrimitiveFeature::makeCone(2, 0, 3));
    primitive("a cone from its bottom", PrimitiveFeature::makeCone(0, 2, 3));
    primitive("a torus", PrimitiveFeature::makeTorus(5, 1.5));

    hz::model::FacetResolution eight;
    eight.segmentsPerTurn = 8;
    const Vec3 up(0, 0, 1);
    add("a slot, up", extruded(slot(), up, 3.0), eight);
    add("a slot, down", extruded(slot(), up, -3.0), eight);
    add("a clockwise slot, up", extruded(clockwiseSlot(), up, 3.0), eight);
    add("a clockwise slot, down", extruded(clockwiseSlot(), up, -3.0), eight);
    add("a disc", extruded({circle({3, 4}, 6)}, up, 3.0), eight);
    add("a half disc", extruded({line({-5, 0}, {5, 0}), arc({0, 0}, 5, 0, kPi)}, up, 2.0), eight);
    add("a slot at a slant", extruded(slot(), Vec3(0.3, -0.2, 1.0).normalized(), 3.0), eight);
    add("a plate with two holes",
        extruded({line({0, 0}, {100, 0}), line({100, 0}, {100, 60}), line({100, 60}, {0, 60}),
                  line({0, 60}, {0, 0}), circle({20, 30}, 5), circle({70, 30}, 8)},
                 up, 10.0),
        eight);
    for (const double angle : {2 * kPi, kPi / 2}) {
        const std::string turn = angle > kPi ? ", turned" : ", a quarter turn";
        const auto revolve = [&](const std::string& what, const Profile& profile, int segments) {
            hz::model::FacetResolution resolution;
            resolution.segmentsPerTurn = segments;
            resolution.aroundAxis = segments;
            resolution.axisDirection = Vec3(0, 1, 0);
            add(what + turn, revolved(profile, angle, segments), resolution);
        };
        revolve("a rectangle", rectangle(), 8);
        revolve("a triangle", triangle(), 8);
        revolve("a half disc", semicircle(), 8);
        revolve("a circle", {circle({5, 0}, 1)}, 8);
        revolve("a lemon", lemon(), 12);
        revolve("an apple", apple(), 12);
        revolve("an ogive", ogive(), 12);
        revolve("a pole and an apex", poleAndApex(), 8);
        revolve("a washer", washer(), 8);
        revolve("a washer with a hole", holed(), 8);
    }
    for (const int type : {0, 1, 2}) {
        auto box = PrimitiveFeature::makeBox(20, 20, 10);
        box->restoreFeatureID("primitive_1");
        std::string why;
        const auto part = box->execute(nullptr, &why);
        ASSERT_NE(part, nullptr) << why;
        auto hole = hz::doc::HoleFeature::make("primitive_1/top", Vec3(10, 10, 10), 5.0, 6.0);
        hole->restoreFeatureID("hole_1");
        ASSERT_TRUE(hole->setParameter("segments", 8));
        ASSERT_TRUE(hole->setParameter("type", type));
        hz::doc::BuildContext context;
        context.part = part.get();
        add("a hole's tool of type " + std::to_string(type),
            hole->executeWithExact(context, nullptr, &why), hole->facetResolution());
    }

    std::size_t bites = 0;
    for (const Case& c : cases) {
        SCOPED_TRACE(c.what);
        const auto own = placesOf(*c.own);
        const double size = sizeOf(*c.own);
        std::map<std::string, int> facetsOf;
        for (const auto& facet : c.own->faces()) {
            ++facetsOf[hz::model::logicalFace(facet.topoId.tag())];
        }
        std::set<std::string> merged;  // the flat faces master's copy has in several facets
        for (const auto& face : c.exact->faces()) {
            if (face.exactSurface->kind() == hz::geo::SurfaceKind::Plane &&
                facetsOf[face.topoId.tag()] > 1) {
                merged.insert(face.topoId.tag());
            }
        }
        EXPECT_EQ(merged.empty(), c.what.find("quarter") == std::string::npos ||
                                      c.what.find("a half disc") != std::string::npos ||
                                      c.what.find("a circle") != std::string::npos ||
                                      c.what.find("a lemon") != std::string::npos ||
                                      c.what.find("an apple") != std::string::npos ||
                                      c.what.find("a pole and an apex") != std::string::npos ||
                                      c.what.find("a washer with a hole") != std::string::npos);
        for (const auto& bitten : c.exact->faces()) {
            const std::string face = bitten.topoId.tag();
            SCOPED_TRACE(face);
            // At the middle of its first facet, brought on to the surface.
            const auto facet = std::find_if(
                c.own->faces().begin(), c.own->faces().end(), [&](const hz::topo::Face& f) {
                    return hz::model::logicalFace(f.topoId.tag()) == face;
                });
            ASSERT_NE(facet, c.own->faces().end());
            const Vec2 uv = bitten.exactSurface->invert(centroidOf(*facet));
            const Vec3 at = bitten.exactSurface->evaluate(uv.x, uv.y);
            const double h = 0.004 * size;
            const auto tooth = hz::model::exact::makeBlock(at - Vec3(h, 1.1 * h, 0.9 * h),
                                                           at + Vec3(1.05 * h, h, h));
            hz::model::scopeToFeature(*tooth, "tooth");
            hz::model::nameEdgesLogically(*tooth);
            const auto cut =
                hz::model::exact::combine(*c.exact, *tooth, hz::model::BooleanType::Subtract);
            ASSERT_EQ(cut.bodies.size(), 1U) << cut.reason;
            hz::model::FacetPlan plan;
            plan.standard = c.resolution;
            plan.byFeature["tooth"] = eight;
            const auto facets = hz::model::facetExact(*cut.bodies[0], plan);
            ASSERT_NE(facets.solid, nullptr) << facets.error;
            EXPECT_TRUE(facets.solid->isValid()) << facets.solid->validationReport();
            hz::model::nameBridgeEdges(*facets.solid, *cut.bodies[0]);
            hz::model::nameAsTheirFeatures(*facets.solid, *cut.bodies[0], {c.own.get()});
            expectChordsOnTheirEdges(*facets.solid, *cut.bodies[0]);
            std::set<std::string> edges;
            for (const auto& edge : cut.bodies[0]->edges()) edges.insert(edge.topoId.tag());
            const auto now = placesOf(*facets.solid);
            EXPECT_EQ(now.size(), facets.solid->faces().size() + facets.solid->edges().size())
                << "a name twice";
            ++bites;
            for (const auto& [name, place] : own) {
                const std::string of = hz::model::logicalFace(name.substr(2));
                const std::string line = name.substr(2, name.find("/seam:") - 2);
                const auto found = now.find(name);
                if (line == face && edges.count(hz::model::logicalEdge(name.substr(2))) != 0) {
                    continue;  // the bitten face's seam, laid anew
                }
                if (found == now.end()) {
                    EXPECT_TRUE(of == face || line == face || merged.count(of) != 0 ||
                                merged.count(line) != 0)
                        << name << " is gone";
                } else if (name != "F " + face) {  // whose outline is what it was, bitten or not
                    EXPECT_LT((found->second - place).length(), 1e-9 * size) << name << " moved";
                }
            }
        }
    }
    EXPECT_GT(bites, 130U);
}
