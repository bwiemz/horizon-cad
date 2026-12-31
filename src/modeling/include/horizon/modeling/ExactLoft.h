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

/// Curves on a sketch plane that a loft is to follow from its first section to its last: a chain of
/// lines, arcs, polylines and splines, or several beside one another.
struct LoftGuide {
    std::vector<std::shared_ptr<draft::DraftEntity>> path;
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

/// The same along @p guides, each of whose chains lies on the solid's sides.
///
/// **What a guide holds.** Each touches the outline of every section, to within the tolerance or
/// a millionth of a unit, and goes on smoothly from the first of them to the last; where the loft
/// is straight between more than two, it may turn a corner at a section. It may be drawn either way
/// and go on past the ends. The places where it touches the sections go with one another, whatever
/// else would. Between two guides, the corners are joined one by one where there are as many of
/// either, and else as above.
///
/// **What becomes of the rest.** Between two sections the outline is as it is without guides, on a
/// plane that turns with theirs, and moved there to where the guides go through that. One guide
/// takes it along; two also turn it and make it larger or smaller; three or more stretch it, each
/// way as suits them. Where they do not agree on that, or are so near to one another that they
/// would move what is far from them by much more than themselves, what is left is shared out from
/// each guide to the next. So a circle between two guides stays a circle, and a rectangle with one
/// at each corner stays straight between them. Guides that run where the loft goes without them
/// change nothing.
///
/// **Its faces** hold the guides, and what is between the sections, to within the tolerance, and
/// the sections as above. They are divided along a guide where that is a corner of a section, or
/// goes along the sections' curves unevenly.
///
/// Refused as well where a guide misses a section, has a corner, is closed, or turns back or runs
/// along the sections between two of them; where two meet at a section, or cross; and where they
/// turn it so far from one section to the next that it would come to nothing between them.
std::unique_ptr<topo::Solid> loft(const std::vector<LoftSection>& sections,
                                  const std::vector<LoftGuide>& guides, Between between,
                                  const std::string& feature, std::string* reason = nullptr);

}  // namespace exact
}  // namespace hz::model
