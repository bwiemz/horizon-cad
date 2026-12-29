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

/// What is known of a body, and need not be looked at.
struct KnownClear {
    /// The names of faces whose surfaces do not fold over or cross themselves.
    std::set<std::string> alone;
    bool all = false;  ///< the whole body is clear of itself
};

/// The solid of @p body, its edges named after its faces. Refuses one that is not sound, and
/// (RunsIntoItself) one of whose faces folds over, crosses itself, or crosses another, as far as
/// @p known does not tell that they do not.
std::unique_ptr<topo::Solid> clearOfItself(const Body& body, const math::ModelTolerance& tolerance,
                                           const KnownClear& known = {});

}  // namespace hz::model::exact
