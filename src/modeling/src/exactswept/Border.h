#pragma once

// Whether the border of a strip of a plane crosses itself.

#include <vector>

#include "../exactblend/Body.h"

namespace hz::model::exact {

/// Whether no line of @p loops comes within @p margin of itself, or of another of them. Each is
/// closed, of stretches one after the other, the last ending where the first starts. False may
/// only mean that it could not be told.
bool isBorderClear(const std::vector<std::vector<Stretch>>& loops, double margin);

}  // namespace hz::model::exact
