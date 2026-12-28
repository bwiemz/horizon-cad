#pragma once

// Whether a body runs into itself: faces far apart round it that cross or touch, which looking at
// each face and edge alone does not tell.

#include <string>

#include "../exactboolean/Operand.h"
#include "horizon/math/ModelTolerance.h"

namespace hz::model::exact {

/// The names of two faces of @p body, one that is sound face by face, that come to within the
/// tolerance of one another elsewhere than at an edge or a corner they share, as "<one> and
/// <other>"; empty where there are none.
///
/// Where two faces cross, an edge of one of them comes through the other, or they cross all round
/// a curve inside both: so each edge is met with each face near it that it is no edge of, and each
/// two faces near one another are asked for such curves.
std::string crossingIn(const Operand& body, const math::ModelTolerance& tolerance);

}  // namespace hz::model::exact
