#include "horizon/fileio/Migration.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "horizon/document/Document.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/document/FormerNames.h"
#include "horizon/document/Sketch.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftEntity.h"
#include "horizon/math/Constants.h"
#include "horizon/modeling/FacetResolution.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/ProfileValidator.h"
#include "horizon/topology/Solid.h"

namespace hz::io {

namespace {

using doc::Feature;
using doc::StoredReference;

// Why a reference is not carried over: the class the migration finds it in.
constexpr const char* kSheetNamedAnew = "a sheet's faces are named anew";  // Ruling 28
constexpr const char* kNamedTheOldWay = "named the old way";
constexpr const char* kBuiltFromPieces = "built from pieces before";  // Ruling 23

/// Chords a turn from which a curve drawn with them looked round; a count under it looked like
/// intent (spec: Migration).
constexpr int kRoundFrom = 12;
/// Flats across a fillet's quarter turn from which it looked round.
constexpr int kFilletRoundFrom = 4;
/// Chords a turn that a feature is made with, where nothing is said of them.
constexpr int kUsualTurn = 32;

/// The parts a name is made of, between its separators: its source (`extrude_3` in
/// `extrude_3/cap_top` and in `extrude_3~hole0/side:e5`), the sources of the faces an edge parts
/// (`edge:<a>|<b>`), the edge a blend is named after, the mirror an image is named for, and its
/// roles and numbers.
std::vector<std::string> partsOf(const std::string& name) {
    std::vector<std::string> parts;
    std::string part;
    for (const char c : name) {
        if (c == '/' || c == '|' || c == ':' || c == '~' || c == '#' || c == '.') {
            if (!part.empty()) parts.push_back(part);
            part.clear();
        } else {
            part += c;
        }
    }
    if (!part.empty()) parts.push_back(part);
    return parts;
}

bool holds(const std::string& name, const char* part) {
    return name.find(part) != std::string::npos;
}

/// The source master's faceted primitive of @p kind named its faces after under the old schemes,
/// every primitive of the kind alike (`box/top`; Stable names are the feature's own).
const char* oldSourceOf(doc::PrimitiveFeature::Kind kind) {
    switch (kind) {
        case doc::PrimitiveFeature::Kind::Box:
            return "box";
        case doc::PrimitiveFeature::Kind::Cylinder:
            return "cylinder";
        case doc::PrimitiveFeature::Kind::Sphere:
            return "sphere";
        case doc::PrimitiveFeature::Kind::Cone:
            return "cone";
        case doc::PrimitiveFeature::Kind::Torus:
            return "torus";
    }
    return "";
}

/// What the migration knows of a feature as a maker of names, found before it is named Stable.
struct Maker {
    bool old = false;     ///< named Positional or FromGeometry
    bool sheet = false;   ///< a sheet (Ruling 28)
    bool pieces = false;  ///< an extrusion or revolve of several loops: master's Booleans
};

/// Judges each name kept against the features that made the names it holds.
class Judge {
public:
    explicit Judge(const doc::FeatureTree& tree);

    /// Why @p name is not carried over; null when it is.
    const char* lost(const std::string& name);

private:
    std::vector<Maker> m_makers;
    /// The features each part of a name may be the source of: a feature's id, and an old
    /// primitive's (or prism shell's) shared source.
    std::map<std::string, std::vector<std::size_t>> m_byPart;
};

Judge::Judge(const doc::FeatureTree& tree) {
    const std::size_t count = tree.featureCount();
    m_makers.resize(count);
    for (std::size_t i = 0; i < count; ++i) {
        const Feature& feature = *tree.feature(i);
        Maker& maker = m_makers[i];
        maker.old = feature.naming() != model::NamingScheme::Stable;
        maker.sheet = dynamic_cast<const doc::SheetMetalFeature*>(&feature) != nullptr;
        m_byPart[feature.featureID()].push_back(i);
        if (maker.old) {
            if (const auto* primitive = dynamic_cast<const doc::PrimitiveFeature*>(&feature)) {
                m_byPart[oldSourceOf(primitive->kind())].push_back(i);
            }
            if (const auto* shell = dynamic_cast<const doc::ShellFeature*>(&feature);
                shell != nullptr && shell->method() == doc::ShellFeature::Method::Prism) {
                m_byPart["shell"].push_back(i);
            }
        }
        std::shared_ptr<doc::Sketch> profile;
        if (const auto* extrude = dynamic_cast<const doc::ExtrudeFeature*>(&feature)) {
            profile = extrude->sketch();
        }
        if (const auto* revolve = dynamic_cast<const doc::RevolveFeature*>(&feature)) {
            profile = revolve->sketch();
        }
        if (profile) {
            const model::ProfileRegions found =
                model::ProfileValidator::regions(profile->entities());
            maker.pieces = found.ok() && !found.isSingleLoop();
        }
    }
}

const char* Judge::lost(const std::string& name) {
    std::vector<std::size_t> makers;
    for (const std::string& part : partsOf(name)) {
        const auto found = m_byPart.find(part);
        if (found != m_byPart.end()) {
            makers.insert(makers.end(), found->second.begin(), found->second.end());
        }
    }
    // A name no feature of the part made is not the migration's to judge: it resolves as it did,
    // or does not, and the build says so.
    if (makers.empty()) return nullptr;
    bool sheet = false;
    bool old = false;
    bool pieces = false;
    for (const std::size_t i : makers) {
        const Maker& maker = m_makers[i];
        sheet = sheet || maker.sheet;
        old = old || maker.old;
        pieces = pieces || maker.pieces;
    }
    if (sheet) return kSheetNamedAnew;
    // A name an operation named the old ways made or rewrote carries its feature's id (a fillet's
    // `<fillet>/edge<N>`, an old primitive's `box/top`). One that carries a Stable feature's alone
    // was made by it, and a change named the old ways after it (a Positional Join) leaves it: it
    // means what it meant (the review of Task 11, finding 1).
    if (old) return kNamedTheOldWay;
    if (pieces && (holds(name, "/piece:") || holds(name, "~region") || holds(name, "/chord:") ||
                   holds(name, "/seam:"))) {
        return kBuiltFromPieces;
    }
    return nullptr;
}

/// What a fillet cut in fewer flats than kFilletRoundFrom was, as format 33 cut them still; nullopt
/// for one cut finer, or no fillet.
std::optional<std::string> filletRoundedOff(const Feature& feature) {
    const auto* fillet = dynamic_cast<const doc::FilletFeature*>(&feature);
    if (fillet == nullptr) return std::nullopt;
    const int n = fillet->arcSegments();
    if (n >= kFilletRoundFrom) return std::nullopt;
    return "its arcs were cut in " + std::to_string(n) + (n == 1 ? " flat" : " flats") +
           " before; round now";
}

/// What converted @p feature, drawn with fewer than kRoundFrom chords a turn before, was, in
/// words for what it is; nullopt for one drawn finer, or with nothing round.
std::optional<std::string> roundedOff(const Feature& feature) {
    const std::string roundNow = " before; round now";
    if (const auto* primitive = dynamic_cast<const doc::PrimitiveFeature*>(&feature)) {
        const int n = primitive->segments();
        if (!primitive->isRound() || n >= kRoundFrom) return std::nullopt;
        const std::string sides = std::to_string(n);
        switch (primitive->kind()) {
            case doc::PrimitiveFeature::Kind::Cylinder:
                return "drawn as a " + sides + "-sided prism" + roundNow;
            case doc::PrimitiveFeature::Kind::Cone:
                return "drawn as a " + sides + "-sided pyramid" + roundNow;
            default:
                return "drawn with " + sides + " sides a turn" + roundNow;
        }
    }
    if (const auto* extrude = dynamic_cast<const doc::ExtrudeFeature*>(&feature)) {
        if (!extrude->sketch() || !extrude->hasCurvedProfile()) return std::nullopt;
        // Each arc as master cut it: the count, or under a chord tolerance its own radius's.
        const model::FacetResolution resolution{extrude->segments(), extrude->chordTolerance()};
        int fewest = kRoundFrom;
        std::size_t inProfile = 0;
        bool circle = false;
        for (const auto& entity : extrude->sketch()->entities()) {
            if (entity->construction()) continue;
            ++inProfile;
            double radius = 0.0;
            if (const auto* arc = dynamic_cast<const draft::DraftArc*>(entity.get())) {
                radius = arc->radius();
            } else if (const auto* whole = dynamic_cast<const draft::DraftCircle*>(entity.get())) {
                radius = whole->radius();
                circle = true;
            } else {
                continue;
            }
            fewest = std::min(fewest, resolution.stepsFor(radius, math::kTwoPi));
        }
        if (fewest >= kRoundFrom) return std::nullopt;
        const std::string chords = std::to_string(fewest);
        if (inProfile == 1 && circle) return "drawn as a " + chords + "-sided prism" + roundNow;
        return "its arcs were drawn with " + chords + " chords a turn" + roundNow;
    }
    if (const auto* revolve = dynamic_cast<const doc::RevolveFeature*>(&feature)) {
        const int n = revolve->segments();
        if (n >= kRoundFrom) return std::nullopt;
        return "turned in " + std::to_string(n) + " steps a turn" + roundNow;
    }
    if (const auto* sweep = dynamic_cast<const doc::SweepFeature*>(&feature)) {
        const model::FacetResolution resolution{sweep->segments(), sweep->chordTolerance()};
        std::optional<int> fewest;
        for (const auto& sketch : {sweep->profile(), sweep->path()}) {
            if (!sketch) continue;
            for (const auto& entity : sketch->entities()) {
                if (entity->construction()) continue;
                double radius = 0.0;
                if (const auto* arc = dynamic_cast<const draft::DraftArc*>(entity.get())) {
                    radius = arc->radius();
                } else if (const auto* whole =
                               dynamic_cast<const draft::DraftCircle*>(entity.get())) {
                    radius = whole->radius();
                } else {
                    continue;
                }
                const int n = resolution.stepsFor(radius, math::kTwoPi);
                fewest = std::min(fewest.value_or(n), n);
            }
        }
        if (!fewest || *fewest >= kRoundFrom) return std::nullopt;
        return "its arcs were drawn with " + std::to_string(*fewest) + " chords a turn" + roundNow;
    }
    if (const auto* hole = dynamic_cast<const doc::HoleFeature*>(&feature)) {
        const int n = hole->segments();
        if (n >= kRoundFrom) return std::nullopt;
        return "drawn as a " + std::to_string(n) + "-sided hole" + roundNow;
    }
    if (const auto* sheet = dynamic_cast<const doc::SheetMetalFeature*>(&feature)) {
        // Master cut every bend into segmentsPerBend() chords: a quarter turn's, four a turn.
        const int chords = sheet->segmentsPerBend();
        if (4 * chords >= kRoundFrom) return std::nullopt;
        const auto strip = sheet->strip();
        if (!strip || strip->bendAngles.empty()) return std::nullopt;  // no bend, nothing round
        return "its bends were drawn with " + std::to_string(chords) +
               (chords == 1 ? " chord each" : " chords each") + roundNow;
    }
    return filletRoundedOff(feature);
}

/// Whether @p feature leaves the part it is in in facets, in this build as before.
bool leavesFacets(const Feature& feature) {
    const auto* imported = dynamic_cast<const doc::ImportedBodyFeature*>(&feature);
    return imported != nullptr && !imported->isReadExactly() && !imported->isInFlatFaces();
}

/// Whether @p feature is an import in flat faces, which left the part it is in in facets.
bool isInFlatFaces(const Feature& feature) {
    const auto* imported = dynamic_cast<const doc::ImportedBodyFeature*>(&feature);
    return imported != nullptr && imported->isInFlatFaces();
}

/// Whether @p feature is a loft or a sweep.
bool isLofted(const Feature& feature) {
    return dynamic_cast<const doc::LoftFeature*>(&feature) != nullptr ||
           dynamic_cast<const doc::SweepFeature*>(&feature) != nullptr;
}

/// Whether @p feature shells or drafts the part.
bool reworksFaces(const Feature& feature) {
    return dynamic_cast<const doc::DraftFeature*>(&feature) != nullptr ||
           dynamic_cast<const doc::ShellFeature*>(&feature) != nullptr;
}

/// Whether @p feature was done on facets when a file of format @p fileVersion was written, whatever
/// it was done to, and is exact now.
bool wasDoneOnFacets(const Feature& feature, int fileVersion) {
    return (fileVersion <= kLastFormatBlendedInFacets && feature.blends()) ||
           (fileVersion <= kLastFormatShelledInFacets && reworksFaces(feature)) ||
           (fileVersion <= kLastFormatLoftedInFacets &&
            (isLofted(feature) || isInFlatFaces(feature)));
}

/// Whether the part of @p tree, in facets when its file of format @p fileVersion was written, is
/// round now: a part of format 32 was in facets from its first Boolean on, or anything else done to
/// it, one of 33 from its first blend, shell or draft, and one of 34 from its first shell or draft,
/// and any of them, as one of 35, from its first loft or sweep, or import that is not exact.
bool isRoundNow(const doc::FeatureTree& tree, int fileVersion) {
    bool inFacets = fileVersion <= kLastFacetedFormat;
    bool first = true;
    for (std::size_t i = 0; i < tree.featureCount(); ++i) {
        const Feature& feature = *tree.feature(i);
        if (feature.isSuppressed() || feature.isConstruction()) continue;
        if (leavesFacets(feature)) return false;
        const bool apart = feature.createsNewBody() &&
                           (first || feature.operation() == doc::BodyOperation::NewBody);
        inFacets = inFacets || wasDoneOnFacets(feature, fileVersion) ||
                   (fileVersion <= kLastFormatCutInFacets && !apart);
        first = false;
    }
    return inFacets;
}

/// What each feature of @p tree, drawn in few flats before and round now, was, a line each.
void sayRoundNow(const doc::FeatureTree& tree, int fileVersion, ImportReport& report) {
    if (!isRoundNow(tree, fileVersion)) return;
    for (std::size_t i = 0; i < tree.featureCount(); ++i) {
        if (auto rounded = roundedOff(*tree.feature(i))) {
            report.approximated.push_back(doc::ownerName(tree, i) + ": " + *rounded);
        }
    }
}

/// Has what each feature of @p tree was cut into, where that was fewer chords than a part is drawn
/// with, not be asked of its drawing: every round face has been drawn round since it was exact,
/// however few its feature said, which is how finely it is drawn now (doc::DrawnFineness).
void drawRound(doc::FeatureTree& tree) {
    for (std::size_t i = 0; i < tree.featureCount(); ++i) {
        Feature& feature = *tree.feature(i);
        const doc::DrawnFineness drawn = feature.drawnFineness();
        if (drawn.isAsAnyOther() || drawn.chordTolerance > 0.0 ||
            drawn.segmentsPerTurn >= kUsualTurn) {
            continue;
        }
        for (const auto& [name, perTurn] : {std::pair("segments", 1), std::pair("arcSegments", 4),
                                            std::pair("bendSegments", 4)}) {
            if (feature.parameters().count(name) != 0) {
                feature.setParameter(name, static_cast<double>(kUsualTurn) / perTurn);
            }
        }
    }
}

/// What each sweep of @p tree read otherwise in its path than it is drawn, a line each.
void sayPathsNow(const doc::FeatureTree& tree, ImportReport& report) {
    for (std::size_t i = 0; i < tree.featureCount(); ++i) {
        const auto* sweep = dynamic_cast<const doc::SweepFeature*>(tree.feature(i));
        const std::string before = sweep != nullptr ? sweep->formerPathReadOtherwise() : "";
        if (before.empty()) continue;
        report.approximated.push_back(doc::ownerName(tree, i) + ": " + before +
                                      "; it is followed as it is drawn now");
    }
}

/// Whether @p sketch keeps any name of the part's.
bool keepsNames(const doc::Sketch& sketch) {
    return !sketch.face().empty() ||
           std::any_of(sketch.entities().begin(), sketch.entities().end(),
                       [](const auto& entity) { return !entity->sourceEdge().empty(); });
}

/// Each reference @p doc's features and sketches keep judged, and each feature named Stable, as a
/// part of format 31 or older needs (see migrateToExact).
void nameStable(doc::Document& doc, ImportReport& report) {
    doc::FeatureTree& tree = doc.featureTree();
    const std::size_t count = tree.featureCount();
    Judge judge(tree);  // of the names as they were made, before any feature is named Stable
    const doc::NameReader read = [&judge](const StoredReference& kept) {
        const char* why = judge.lost(kept.name);
        return doc::FormerNames::Read{why == nullptr ? kept.name : std::string(), why};
    };

    // Each sketch's face and projected edges are found before the first feature made from it.
    std::set<const doc::Sketch*> judged;
    const std::size_t before = report.skipped.size();
    for (std::size_t i = 0; i < count; ++i) {
        Feature& feature = *tree.feature(i);
        const std::string owner = doc::ownerName(tree, i);
        for (const auto& sketch : feature.sketches()) {
            if (!sketch || !judged.insert(sketch.get()).second) continue;
            doc::readNames(*sketch, owner, /*used=*/true, read, report.skipped).applyTo(*sketch);
        }
        doc::readNames(feature, owner, read, report.skipped).applyTo(feature);
    }
    // A sketch no feature is made from is placed by no build: judged against the whole part.
    for (const auto& sketch : doc.sketches()) {
        if (!sketch || !judged.insert(sketch.get()).second) continue;
        doc::readNames(*sketch, doc::ownerName(*sketch), /*used=*/false, read, report.skipped)
            .applyTo(*sketch);
    }

    bool changed = report.skipped.size() > before;
    for (std::size_t i = 0; i < count; ++i) {
        Feature& feature = *tree.feature(i);
        if (feature.naming() == model::NamingScheme::Stable) continue;
        feature.setNaming(model::NamingScheme::Stable);
        changed = true;
    }
    if (changed) tree.markChanged();
}

/// What the part has been made of since the oldest of the names given so far was, here or in an
/// assembly or a sheet that has it, in the order it had first: of what it is made of now, and of
/// what it was when an older build read it (doc::FeatureTree::formerFeatures).
std::vector<doc::FormerFeature> madeOf(const doc::FeatureTree& tree) {
    std::vector<doc::FormerFeature> former = tree.formerFeatures();
    std::size_t next = 0;  // where one it did not have then goes, after the one before it
    for (std::size_t i = 0; i < tree.featureCount(); ++i) {
        const Feature& feature = *tree.feature(i);
        const auto was = std::find_if(
            former.begin(), former.end(),
            [&feature](const doc::FormerFeature& each) { return each.id == feature.featureID(); });
        if (was == former.end()) {
            former.insert(former.begin() + static_cast<std::ptrdiff_t>(next),
                          {feature.featureID(), !feature.isSuppressed()});
        } else {
            was->stood = was->stood || !feature.isSuppressed();
            next = static_cast<std::size_t>(was - former.begin());
        }
        ++next;
    }
    return former;
}

}  // namespace

ImportReport migrateToExact(doc::Document& doc, int fileVersion) {
    ImportReport report;
    const doc::NameAge age = nameAgeOf(fileVersion);
    if (age == doc::NameAge::Now) return report;
    doc::FeatureTree& tree = doc.featureTree();
    bool onFacets = age == doc::NameAge::BeforeBooleans;
    for (std::size_t i = 0; i < tree.featureCount(); ++i) {
        onFacets = onFacets || wasDoneOnFacets(*tree.feature(i), fileVersion);
    }
    if (!onFacets) {
        drawRound(tree);
        return report;
    }
    if (fileVersion <= kLastFacetedFormat) nameStable(doc, report);
    sayRoundNow(tree, fileVersion, report);
    drawRound(tree);
    sayPathsNow(tree, report);
    tree.setFormerFeatures(madeOf(tree));
    for (std::size_t i = 0; i < tree.featureCount(); ++i) {
        if (auto* sweep = dynamic_cast<doc::SweepFeature*>(tree.feature(i))) {
            sweep->keepFormerLegs();
        }
    }
    // Its first build is its first exact one: what that fails on is said too (Document::migrated),
    // and the names kept are read by the build as it gets to them (doc::FormerNames). One of
    // format 33, 34 or 35 may have some from before that itself.
    doc.setMigrated(true);
    const auto mark = [age](auto& keeper, bool keeps) {
        if (!keeps && keeper.namesGiven() != doc::NameAge::BeforeBooleans) {
            keeper.setNamesGiven(doc::NameAge::Now);
        } else if (doc::isOlder(age, keeper.namesGiven())) {
            keeper.setNamesGiven(age);
        }
    };
    for (std::size_t i = 0; i < tree.featureCount(); ++i) {
        Feature& feature = *tree.feature(i);
        const std::vector<StoredReference> references = feature.storedReferences();
        const auto* combine = dynamic_cast<const doc::BooleanFeature*>(&feature);
        mark(feature,
             std::any_of(references.begin(), references.end(),
                         [](const StoredReference& kept) { return !kept.name.empty(); }) ||
                 // It keeps no name, but took each piece of a body for a body.
                 (combine != nullptr && combine->booleanType() == model::BooleanType::Subtract));
        for (const auto& sketch : feature.sketches()) {
            if (sketch) mark(*sketch, keepsNames(*sketch));
        }
    }
    for (const auto& sketch : doc.sketches()) {
        if (sketch) mark(*sketch, keepsNames(*sketch));
    }
    return report;
}

}  // namespace hz::io
