#pragma once

// Whether an exact solid is sound: what topo::validateExact finds, and what it takes a measure of
// the solid to find.

#include <atomic>
#include <cstddef>
#include <vector>

#include "horizon/math/ModelTolerance.h"
#include "horizon/topology/ExactValidator.h"
#include "horizon/topology/Solid.h"

namespace hz::model {

/// Every way @p solid's exact geometry disagrees with its topology (topo::validateExact); where
/// there is none, each of its shells that is inside out (topo::ExactIssueKind::InsideOut, its first
/// face named). Every face of such a shell faces the wrong way, so that they agree with one
/// another and only the volume they enclose tells.
///
/// What a shell should be is told by where it lies: one inside no other, or inside an even number
/// of them, bounds a body and faces out; one inside an odd number bounds a void and faces into it.
/// A shell is not judged where that cannot be told (it touches another all over, or a solid is
/// round it that the exact Boolean cannot read), nor where the volumes cannot be measured.
/// @p solid must be combinatorially valid. Where @p cancelled is set it stops, and what it has not
/// looked at is not reported. Nothing throws from the measure.
std::vector<topo::ExactIssue> checkExact(const topo::Solid& solid,
                                         const math::ModelTolerance& tolerance,
                                         const std::atomic<bool>* cancelled = nullptr);

/// The shells of @p solid, by their index in its shell order, that face the wrong way for what
/// they are: an outer shell whose faces face into what it encloses, or a void's whose faces face
/// out of the void. @p voids says which of them are voids.
///
/// The signed volume each encloses, integrated on its exact faces, tells. A coarse integral
/// settles each shell whose volume leaves no doubt that it is right, and a line through it most of
/// those that are too thin for that; only where neither does (a shell facing the wrong way) is
/// that shell integrated as mass properties integrate it, and only that integral finds it wrong,
/// beyond its error: one that encloses next to nothing is not. None where the volumes cannot be
/// measured; the mass properties of such a solid say why when asked. Nothing throws.
std::vector<std::size_t> shellsInsideOut(const topo::Solid& solid, const std::vector<bool>& voids,
                                         const std::atomic<bool>* cancelled = nullptr);

}  // namespace hz::model
