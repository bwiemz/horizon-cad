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
    /// By one whose fillets and chamfers were exact too, but which hollowed and drafted a part in
    /// facets, with every feature after that done on them: format 34.
    BeforeShells,
    /// By one whose shells and drafts were exact too, but which made a loft and a sweep of facets,
    /// with every feature after one done on them: format 35.
    BeforeLofts,
};

/// Whether a name of @p age was given by an older build than one of @p other.
constexpr bool isOlder(NameAge age, NameAge other) {
    // In the order of the builds, but for this one's.
    return age != NameAge::Now && (other == NameAge::Now || age < other);
}

}  // namespace hz::doc
