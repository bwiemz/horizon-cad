#pragma once

// Facets as exact flat faces, for what has no exact form of its own: an import with a face that
// could not be read, or a solid that was made in facets.

#include <cstddef>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace hz::topo {
class Solid;
}  // namespace hz::topo

namespace hz::model::exact {

/// Whether every face of @p solid has an exact surface, and every edge an exact curve.
bool hasExactForm(const topo::Solid& solid);

/// A copy of @p facets whose every face is an exact plane and every edge an exact line between its
/// corners, whatever exact form it had, named as it is, facing out.
///
/// A facet whose corners are farther than the model's resolution from one plane is divided into
/// triangles, with what holes it has: `<facet>/piece:<k>` where it is itself a facet of a face,
/// else `<face>/facet:<k>`, and each line between two of them `<face>/seam:<n>`. A facet keeps what
/// it says of the round face it stands for (topo::Face::analyticSurface), and so do its parts.
/// Null, with the face and why in @p problem, where a facet that is not flat crosses itself as it
/// is seen square on, or one has no corners. Never throws.
std::unique_ptr<topo::Solid> flatFaced(const topo::Solid& facets, std::string* problem = nullptr);

/// Whether a shell of @p solid whose exact faces are flat and edges straight encloses nothing
/// thicker than @p least: its faces are folded onto one another. Each may be sound by itself, and
/// no two go through each other, so that nothing else tells. Other shells are not measured.
bool enclosesNothing(const topo::Solid& solid, double least);

/// What is said of one that does.
inline constexpr const char* kEnclosesNothing = "its flat faces enclose nothing";

/// Tells each flat face of @p made what round face it stands for (topo::Face::analyticSurface), and
/// each of its edges what curve (topo::Edge::analyticCurve), as the one of its name in @p from
/// does, which it is one of or a piece of: an operation makes its faces and edges anew. Most have
/// none that stands for another, and then there is nothing to do.
void keepRounds(topo::Solid& made, const std::vector<const topo::Solid*>& from);

/// What flatForm() gives.
struct FlatForm {
    std::unique_ptr<topo::Solid> solid;  ///< null where there is none, and problem says why
    std::string problem;
    /// How many of its round faces could not be cut where they are, and are flat across their
    /// outline: these may be far from what was read.
    std::size_t outlined = 0;
    /// Whether what was read faces into itself, by the way its loops go round, and was turned.
    bool turned = false;
    /// Where the problem is that shells of it face the wrong way, a face as read of each.
    std::vector<std::string> insideOut;
};

/// @p read in flat faces: a solid as a file described it, on B-spline carriers
/// (topo::Face::surface, topo::Edge::curve), for which no exact form could be made. Each of its
/// round faces is cut at 32 steps a turn (model::facetCurved), `<face>/facet:<k>`, @p nameEdges
/// names the edges, and the facets are made exact as flatFaced() does it. An edge that is off its
/// face's surface, or whose curve ends off its corner, by up to a hundredth of the solid's size
/// bounds the flats as it is; there is no form of one farther off.
///
/// What comes of it holds together, faces out (model::checkExact) and does not go through itself,
/// or there is none. Where two of its faces do, as those either side of a wall thinner than the
/// flats stand off it, it is cut at 64 steps a turn, or at 128.
///
/// It stops, with the problem "cancelled", once what the thread runs for has been
/// (model::BooleanCancellation). Never throws.
FlatForm flatForm(const topo::Solid& read, const std::function<void(topo::Solid&)>& nameEdges);

}  // namespace hz::model::exact
