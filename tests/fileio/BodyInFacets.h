#pragma once

// Bodies that are not all that their files say, as a part file keeps them as they were read: some
// that cannot be read exactly, and are in flat faces, and some that leave a part in facets.

#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <utility>

#include "StepTestText.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/fileio/StepFormat.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/BooleanOp.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/modeling/PrimitiveFactory.h"
#include "horizon/topology/Solid.h"

namespace hz::in_facets {

/// The STEP file of a box 7 by 11 by 13, the first @p from in it written as @p to; empty, with a
/// failed test, where there is none.
inline std::string boxFileWith(const std::string& from, const std::string& to) {
    const auto box = model::PrimitiveFactory::makeBox(7.0, 11.0, 13.0);
    std::string text = io::StepFormat::toString({box.get()});
    const std::size_t found = text.find(from);
    EXPECT_NE(found, std::string::npos) << from;
    if (found == std::string::npos) return {};
    return text.replace(found, from.size(), to);
}

/// The body in the file @p text, as it was read; null, with a failed test, where it could not be.
inline std::unique_ptr<topo::Solid> bodyIn(const std::string& text) {
    io::StepReadOptions keep;
    keep.keepWhenNotExact = true;
    auto solids = io::StepFormat::fromString(text, nullptr, nullptr, keep);
    EXPECT_EQ(solids.size(), 1u) << io::StepFormat::lastError();
    return solids.size() == 1 ? std::move(solids.front()) : nullptr;
}

/// @p body imported, its first corner at @p at.
inline std::unique_ptr<doc::ImportedBodyFeature> importedAt(std::unique_ptr<topo::Solid> body,
                                                            const math::Vec3& at) {
    if (!body) return nullptr;
    return std::make_unique<doc::ImportedBodyFeature>(
        std::shared_ptr<const topo::Solid>(
            model::Pattern::transformed(*body, math::Mat4::translation(at))),
        "old.step");
}

/// One whose corner is 0.2 above its top, which is not flat, then, and two triangles in flat faces.
inline std::unique_ptr<topo::Solid> flatBody() {
    return bodyIn(boxFileWith("(7.,11.,13.)", "(7.,11.,13.2)"));
}

/// What it encloses: the box, and what is under the two triangles its top is, over it.
inline constexpr double kFlatBodysVolume = 7.0 * 11.0 * 13.0 + 7.0 * 11.0 * 0.2 / 6.0;

inline std::unique_ptr<doc::ImportedBodyFeature> importedFlat(const math::Vec3& at = {}) {
    return importedAt(flatBody(), at);
}

/// The STEP file of a box 7 by 11 by 13 one of whose sides is on a cylinder of radius 500 round a
/// corner of it, far off its edges, where it cannot be cut: it is flat between them, for want of
/// better.
inline std::string boxFileWithAStraySide() {
    std::string text = boxFileWith("PLANE(", "CYLINDRICAL_SURFACE(");
    const std::size_t at = text.find("CYLINDRICAL_SURFACE(");
    const std::size_t end = at == std::string::npos ? at : text.find(')', at);
    EXPECT_NE(end, std::string::npos);
    return end == std::string::npos ? std::string() : text.insert(end, ",500.");
}

/// A box 7 by 11 by 13 with a cavity, half by 2 by 2, that is not in it but a quarter beside it.
/// Its faces are read exactly, but no solid has a cavity there, so a part that it is in is shown
/// from facets.
inline std::unique_ptr<topo::Solid> body() {
    const auto block = [](const math::Vec3& from, const math::Vec3& to, const char* name) {
        auto solid = model::exact::makeBlock(from, to);
        model::scopeToFeature(*solid, name);
        model::nameEdgesLogically(*solid);
        return solid;
    };
    const auto hollow = model::exact::combine(*block({0, 0, 0}, {7, 11, 13}, "box"),
                                              *block({3.25, 2, 2}, {3.75, 4, 4}, "cavity"),
                                              model::BooleanType::Subtract);
    EXPECT_EQ(hollow.bodies.size(), 1u) << hollow.reason;
    if (hollow.bodies.size() != 1) return nullptr;
    std::string text = io::StepFormat::toString({hollow.bodies.front().get()});
    const auto write = [&text](const std::string& from, const std::string& to) {
        std::size_t at = text.find(from);
        EXPECT_NE(at, std::string::npos) << from;
        for (; at != std::string::npos; at = text.find(from, at + to.size())) {
            text.replace(at, from.size(), to);
        }
    };
    write("(3.25,", "(7.25,");
    write("(3.75,", "(7.75,");
    return bodyIn(text);
}

/// An import with no exact form, not of flat faces either, which leaves its part and what is made
/// of it after in facets. No file is known to give one: what a build takes can be made flat.
class InFacetsAlone final : public doc::ImportedBodyFeature {
public:
    using ImportedBodyFeature::ImportedBodyFeature;
    doc::FeatureOutput executeWithExact(const doc::BuildContext& context,
                                        std::unique_ptr<topo::Solid> inputSolid,
                                        std::string* reason) const override {
        doc::FeatureOutput out;
        out.faceted = executeIn(context, std::move(inputSolid), reason);
        return out;
    }
};

/// A box 7 by 11 by 13, its first corner at @p at, as such an import.
inline std::unique_ptr<doc::ImportedBodyFeature> importedInFacetsAlone(const math::Vec3& at = {}) {
    return std::make_unique<InFacetsAlone>(
        std::shared_ptr<const topo::Solid>(model::Pattern::transformed(
            *model::PrimitiveFactory::makeBox(7.0, 11.0, 13.0), math::Mat4::translation(at))),
        "old.step");
}

/// The STEP file of a cylinder of radius 1 and height 2 whose side is on a surface of radius 1.01,
/// a hundredth off its rims, where the file gives its lengths to a millionth of a millimetre: its
/// side cannot be read exactly, and it is in flat faces between its rims.
inline std::string cylinderOffItsRims() {
    std::string text = step_text::externalStyleCylinder();
    const auto put = [&text](const std::string& from, const std::string& to) {
        const std::size_t at = text.find(from);
        EXPECT_NE(at, std::string::npos) << from;
        if (at != std::string::npos) text.replace(at, from.size(), to);
    };
    put("CYLINDRICAL_SURFACE('',#19,1.);", "CYLINDRICAL_SURFACE('',#19,1.01);");
    put("ENDSEC;\nEND-ISO-10303-21;",
        "#900 = (LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));\n"
        "#901 = UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-6),#900,"
        "'distance_accuracy_value','');\n"
        "#902 = (GEOMETRIC_REPRESENTATION_CONTEXT(3) "
        "GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#901)) "
        "GLOBAL_UNIT_ASSIGNED_CONTEXT((#900)) REPRESENTATION_CONTEXT('',''));\n"
        "ENDSEC;\nEND-ISO-10303-21;");
    return text;
}

/// That cylinder as it is imported, `off.step`; null, with a failed test, where it cannot be.
inline std::unique_ptr<doc::ImportedBodyFeature> importedCylinder() {
    auto solids = io::StepFormat::fromString(cylinderOffItsRims());
    EXPECT_EQ(solids.size(), 1u) << io::StepFormat::lastError();
    if (solids.size() != 1) return nullptr;
    return std::make_unique<doc::ImportedBodyFeature>(
        std::shared_ptr<const topo::Solid>(std::move(solids.front())), "off.step");
}

}  // namespace hz::in_facets
