#pragma once

#include "horizon/document/NameAge.h"
#include "horizon/fileio/ImportReport.h"

namespace hz::doc {
class Document;
}

namespace hz::io {

/// The newest native format whose parts were built from facets. Format 32 records that a part is
/// built exactly, but for its Booleans.
inline constexpr int kLastFacetedFormat = 31;

/// The newest native format whose parts had their Booleans done on facets, which cut faces and
/// edges in two that are in one piece now, and numbered the pieces and lines of the part anew. A
/// part, an assembly or a sheet of it or older keeps names from then, which are read as the parts
/// have them now (doc::FormerNames). Format 33 records that its names are the exact Booleans'.
inline constexpr int kLastFormatCutInFacets = 32;

/// The newest native format whose fillets and chamfers were cut from facets, and every feature
/// after one done on them: a Boolean after one named the pieces it left as one of before format 33
/// did. Format 34 records that its names are those of exact blends.
inline constexpr int kLastFormatBlendedInFacets = 33;

/// The newest native format whose shells and drafts were made on facets, and every feature after
/// one done on them. Format 35 records that its names are those of exact ones.
inline constexpr int kLastFormatShelledInFacets = 34;

/// The newest native format whose lofts and sweeps were made of facets, and every feature after one
/// done on them. Its lofts are straight between their sections, whatever it says; format 36 says
/// how each goes, and records that its names are those of exact ones.
inline constexpr int kLastFormatLoftedInFacets = 35;

/// The format this build writes.
inline constexpr int kPartFormat = kLastFormatLoftedInFacets + 1;

/// When a name that a file of part format @p version keeps was given.
constexpr doc::NameAge nameAgeOf(int version) {
    if (version <= kLastFormatCutInFacets) return doc::NameAge::BeforeBooleans;
    if (version <= kLastFormatBlendedInFacets) return doc::NameAge::BeforeBlends;
    if (version <= kLastFormatShelledInFacets) return doc::NameAge::BeforeShells;
    if (version <= kLastFormatLoftedInFacets) return doc::NameAge::BeforeLofts;
    return doc::NameAge::Now;
}

/// Migrate @p doc, a part just read from a file of format @p fileVersion, to format 36's exact
/// build (stages 3, 5, 6 and 7 of the exact kernel; spec: Migration), and say what changed. A file
/// of format 36 or newer is as this build wrote it, and a part of format 33 to 35 with nothing in
/// it that was done on facets is built as it was: nothing is done, and nothing said. Read the
/// part's features first.
///
/// Of a part of format 35 with a loft or a sweep, of one of format 34 with one or with a shell or a
/// draft, of one of format 33 with any of these or with a fillet or a chamfer, and of any of format
/// 32 or older:
/// - @p doc is marked migrated (Document::migrated): its first build, the first that does all of it
///   exactly, says what it fails on in what it left out, "after the exact rebuild: <why>".
/// - Each face or edge kept by name (Feature::storedReferences(), the face a sketch is on, an edge
///   projected into one) is marked as a name of before (Feature::namesGiven), of whichever format
///   it is the older. The build reads each when it gets to it, since only it can say what a
///   Boolean made of the face: one whose meaning it can tell is kept, by the name it has now; any
///   other is dropped and reported (doc::FormerNames says which).
/// - Where the part was in facets when the file was written, and is not now (nothing in it leaves
///   it in facets still, as an import with no exact form does), what they made look otherwise is
///   reported in `approximated`, which reads the part whole. A curved primitive, an extrusion with
///   arcs, a revolve, a sweep, a hole or a sheet drawn with fewer than 12 chords a turn: "<owner>:
///   drawn as a 6-sided prism before; round now", in words for what it is (a revolve "turned in <n>
///   steps a turn", a sheet's bends "drawn with <n> chords each"). A fillet cut with fewer than 4
///   flats across a quarter turn: "<owner>: its arcs were cut in <n> flats before; round now".
/// - A sweep whose path was not read as it is drawn is reported there too, whatever it is of:
///   "<owner>: its path has a spline, left out of it before; it is followed as it is drawn now", or
///   "its path was taken straight across a gap of 2 before", and so where it closes, goes through
///   its profile, was followed from its other end, or starts some way off the profile with an arc.
///   How the path was followed is kept with the sweep (SweepFeature::formerLegs), for the names of
///   its facets that are read later, whatever becomes of its path and its fineness until then.
/// - What the part was made of is kept with it (FeatureTree::formerFeatures), for the names given
///   then that are read later.
///
/// Of a part of format 31 or older, as well:
/// - Each feature named the old ways (Positional, FromGeometry) is named Stable, as every
///   feature since Phase 139 is.
/// - Each name kept that can no longer mean what it meant, whatever the build makes, is dropped
///   here, never guessed, and reported in `skipped`, so that the part is read in part
///   (Document::leftOut): "<owner>: its reference to <name>, <what>, is not carried over (<why>)".
///   The owner is the feature that keeps it (for a sketch's, the first feature made from the
///   sketch), "feature <k> (<its name>)", or "sketch '<name>'" for a sketch no feature is made
///   from. Why:
///   - "a sheet's faces are named anew": a face or an edge of a sheet, which master named after
///     lines it made anew in each build (Ruling 28);
///   - "named the old way": one whose name a feature named the old ways made, which the name
///     carries (its id, or an old primitive's shared source: `box/top`);
///   - "built from pieces before": a piece, a region, a chord or a seam of an extrusion or a
///     revolve of a profile with holes or of several regions, which master built by Booleans
///     whose names the exact build has not (Ruling 23).
///   Every other reference is left for the build to read: a feature whose master construction was
///   one construction has that construction as its faceted copy, named as master named it (Rulings
///   21 and 44: a partial turn's flat face is master's facets again), so a facet's or a chord's
///   name means the facet or the chord it meant, and is not widened to its face or edge (Ruling
///   40).
ImportReport migrateToExact(doc::Document& doc, int fileVersion);

}  // namespace hz::io
