#pragma once

namespace hz::doc {

/// When a name that a part, an assembly or a sheet keeps for a face or an edge was given: what it
/// means now goes by what the features of the part were built from then (FormerNames).
enum class NameAge {
    Now,             ///< as the features name what they build now
    BeforeBooleans,  ///< by a build that did a part's Booleans on facets: format 32 or older
    /// By one whose Booleans were exact, but whose fillets and chamfers were cut from facets, with
    /// every feature after them: format 33.
    BeforeBlends,
};

}  // namespace hz::doc
