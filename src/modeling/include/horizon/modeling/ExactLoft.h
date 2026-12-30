#pragma once

// Lofts with exact faces (exact kernel, stage 7): from one section to the next, with no facets.

#include <memory>
#include <string>
#include <vector>

#include "horizon/drafting/DraftEntity.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/topology/Solid.h"

namespace hz::model {

/// One cross-section of a loft: a closed 2D profile on a sketch plane.
struct LoftSection {
    std::vector<std::shared_ptr<draft::DraftEntity>> profile;
    draft::SketchPlane plane;
};

namespace exact {

/// How a loft goes from each of its sections to the next, where it has more than two.
enum class Between {
    Straight,  ///< along straight lines, with a crease at each section between
    Smooth     ///< along curves that go through them all, with none
};

/// The solid that goes through @p sections in their order. Null, with why in @p reason, where there
/// is none. Never throws.
///
/// Each section is one closed outline of any curves that a profile is made of. They need not be
/// drawn the same way round, nor start at the same corner.
///
/// **What goes with what.** Two sections of as many corners are joined corner to corner, turned the
/// way that brings the corners nearest to one another as seen along the loft, with the middles of
/// the two sections one over the other; of two ways that do, counter-clockwise as seen from where
/// the loft goes. Where one has more, a corner goes with the other section's that is plainly the
/// nearest to it; one that several of the other's are all nearest to goes with the middle of these,
/// as a corner does with what rounds it; and any other with the place as far along between the two
/// that do, which divides the side there. A circle has no corners, nor has an ellipse or a closed
/// spline that is smooth where it ends, and is divided at each of the other's. A place where a
/// section is divided counts as a corner of it for the next one, and one that is smooth is divided
/// along all of its length wherever any section is.
///
/// **Its faces** are flat, or of a cylinder or a cone, wherever that is what they are, and else a
/// B-spline that holds the sections and, where it is straight, the lines between them exactly. They
/// are named `<feature>/cap_bottom`, `<feature>/cap_top` and, each side after the first section's
/// curve that it starts from, `<feature>/lofted:<curve>`. One that is straight through three
/// sections or more has a face for each stretch, `/level:<k>` after that. The sides that divide one
/// curve between them have `/to:<curve>` last, after what each goes to on the first section where
/// no two go to the same, and `/part:<n>` where there is none, counted round from where the first
/// section starts.
///
/// Refused where a section is not one closed outline; two next to one another lie in one
/// plane or meet; the loft goes along the plane of one instead of through it; the last one is
/// centred where the first is; a side would be no wider than the tolerance at a section, or has
/// curves that change too much to go through smoothly; or it runs into itself.
std::unique_ptr<topo::Solid> loft(const std::vector<LoftSection>& sections, Between between,
                                  const std::string& feature, std::string* reason = nullptr);

}  // namespace exact
}  // namespace hz::model
