#pragma once

// The solid that a loft's or a sweep's body is, once it is known to be clear of itself.

#include <memory>
#include <set>
#include <string>

#include "../exactblend/Body.h"
#include "../exactboolean/Places.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/topology/Solid.h"

namespace hz::model::exact {

/// Why there is no body where that is because it runs into itself: what does, as the end of a
/// sentence, and the name of the face where it is of one alone.
struct RunsIntoItself : Refusal {
    std::string face;
};

/// The solid of @p body, its edges named after its faces. Refuses one that is not sound, and
/// (RunsIntoItself) one of whose faces folds over, crosses itself, or crosses another. The surfaces
/// of the faces called one of @p clear are known not to do the first two.
std::unique_ptr<topo::Solid> clearOfItself(const Body& body, const math::ModelTolerance& tolerance,
                                           const std::set<std::string>& clear = {});

}  // namespace hz::model::exact
