#pragma once

#include <memory>
#include <string>
#include <vector>

#include "horizon/drafting/DraftEntity.h"

namespace hz::model {

/// Result of validating a 2D profile for extrusion or revolution.
struct ProfileValidationResult {
    bool isClosed = false;
    std::vector<std::shared_ptr<draft::DraftEntity>> orderedEdges;
    /// Where each ordered edge came from, for naming what it builds:
    /// "e<id>" for a sketch entity, "e<id>.<k>" for side k of a rectangle or
    /// polyline and for part k of a spline with corners. Entity ids are saved with the document, so
    /// these survive reopening it, and an edit elsewhere in the sketch leaves them alone.
    std::vector<std::string> edgeSources;
    /// The widest gap its curves are joined over: the tolerance asked for, or what a model as large
    /// as the profile tells apart, where some of its ends are further apart than that.
    double joinedWithin = 1e-6;
    std::string errorMessage;
};

/// A region of a profile: its outer loop and the loops of the holes in it,
/// each a closed loop as ProfileValidator::validate() gives one.
struct ProfileRegion {
    ProfileValidationResult outer;
    std::vector<ProfileValidationResult> holes;
};

/// The regions a sketch's curves bound, or why they bound none.
struct ProfileRegions {
    std::vector<ProfileRegion> regions;
    double joinedWithin = 1e-6;  ///< as for ProfileValidationResult
    std::string errorMessage;

    bool ok() const { return errorMessage.empty() && !regions.empty(); }
    /// One region with no holes: a profile as validate() accepts it.
    bool isSingleLoop() const { return regions.size() == 1 && regions.front().holes.empty(); }
};

/// Validates that a set of 2D draft entities forms a single closed loop
/// suitable for extrusion or revolution operations.
class ProfileValidator {
public:
    /// Validate that the given entities form a closed loop.
    ///
    /// Supported entity types:
    ///   - DraftLine: uses start() / end()
    ///   - DraftArc: uses startPoint() / endPoint()
    ///   - DraftRectangle, DraftPolyline: taken as their line segments (a
    ///     closed polyline includes its closing segment), so a shape drawn
    ///     with the Rectangle or Polyline tool is a profile like any other;
    ///     `orderedEdges` then holds those segments as DraftLines
    ///   - DraftCircle: always forms a closed loop by itself
    ///   - DraftEllipse: its part, from startPoint() to endPoint(), or a whole
    ///     one, which forms a closed loop by itself
    ///   - DraftSpline: from its start to its end, in parts between its
    ///     corners, so that each sweeps a smooth face; `orderedEdges` then
    ///     holds each as a DraftSpline on knots of its own, clamped, or as a
    ///     DraftLine where it goes straight. One that ends where it starts
    ///     forms a closed loop by itself
    /// Text, dimensions, leaders and hatches are notes on the sketch, not its
    /// shape, and are passed over, as is construction geometry. Anything else
    /// (a block reference) is reported by name.
    ///
    /// @param entities  The profile entities to validate.
    /// @param tolerance Maximum gap between consecutive endpoints. Where there is a wider one, but
    ///                  none wider than a model of the profile's size tells apart (a ten-millionth
    ///                  of it: math::ModelTolerance), it is closed too: what is drawn of a large
    ///                  part's edges, or read from another program's file, ends no nearer.
    /// @return Validation result with ordered edges if closed.
    static ProfileValidationResult validate(
        const std::vector<std::shared_ptr<draft::DraftEntity>>& entities, double tolerance = 1e-6);

    /// The regions @p entities bound: every closed loop they make, loops
    /// nested in one another read by the even-odd rule (a loop inside one
    /// region's outer loop is a hole in it; a loop inside that hole starts a
    /// region of its own). Text, dimensions, leaders and hatches are notes on
    /// the sketch, not its shape, and are passed over. Everything else must
    /// close into loops that neither cross themselves nor each other.
    static ProfileRegions regions(const std::vector<std::shared_ptr<draft::DraftEntity>>& entities,
                                  double tolerance = 1e-6);
};

}  // namespace hz::model
