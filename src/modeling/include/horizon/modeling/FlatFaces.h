#pragma once

// Facets as exact flat faces, for what has no exact form of its own: an import with a face that
// could not be read, or a solid that was made in facets.

#include <memory>
#include <string>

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
/// triangles: `<facet>/piece:<k>` where it is itself a facet of a face, else `<face>/facet:<k>`,
/// and each line between two of them `<face>/seam:<n>`. Null, with the face and why in @p problem,
/// where one with a hole in it is not flat, or a facet has no corners. Never throws.
std::unique_ptr<topo::Solid> flatFaced(const topo::Solid& facets, std::string* problem = nullptr);

}  // namespace hz::model::exact
