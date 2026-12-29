#pragma once

// How builds of format 35 and older read the sections of a loft and the path of a sweep, which they
// made of facets: what those were called, and where a path was not what is drawn. Private to the
// document module.

#include <memory>
#include <string>
#include <vector>

#include "horizon/document/FeatureTree.h"
#include "horizon/document/Sketch.h"
#include "horizon/math/Vec2.h"

namespace hz::doc {

/// A sweep's path as such a build read it: its lines, arcs and polylines one after another in the
/// order they were drawn in, from the start of the first, an arc in chords. It passed over whatever
/// else was drawn, and went straight across from the end of one to the far end of the next.
struct FormerPath {
    std::vector<math::Vec2> points;  ///< in the sketch
    std::vector<FormerLeg> legs;     ///< the curve each stretch between two points is of
    /// What it so read otherwise than it is drawn, in words: "its path was taken straight across a
    /// gap of 2 before"; empty where nothing is.
    std::string otherwise;
};

/// The path @p sketch draws, its arcs in @p segmentsPerTurn chords, or, where @p chordTolerance is
/// above 0, in what their own radius needs for it.
FormerPath formerPath(const Sketch& sketch, int segmentsPerTurn, double chordTolerance);

/// What such a build did otherwise than a sweep of @p profile along @p path does now, in the words
/// of FormerPath::otherwise: with its path, or where it went along it. It always set out from the
/// profile's plane, for the end of the first curve that was drawn. Empty where nothing is, or where
/// there is no telling, as the path is refused now.
std::string formerRunOtherwise(const Sketch& profile, const Sketch& path, int segmentsPerTurn,
                               double chordTolerance);

/// Whether the side that the curve @p source of @p profile sweeps along any path on the plane of
/// @p path stays in one plane all along it.
bool isFlatAlong(const Sketch& profile, const std::string& source, const Sketch& path);

/// Which stretch between its sections, from 0, the facet @p facet of a loft's side is of, which
/// starts from the curve @p source of the first of them, @p section: "2" and, of an arc's chord 5,
/// "5.2" are both of the third, and so is each piece of one that is not flat, "2.<k>" and
/// "5.2.<k>". -1 where it is none.
int formerStretch(const Sketch& section, const std::string& source, const std::string& facet);

}  // namespace hz::doc
