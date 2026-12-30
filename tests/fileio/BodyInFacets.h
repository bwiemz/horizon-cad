#pragma once

// Bodies that are not all that their files say, as a part file keeps them as they were read: some
// that cannot be read exactly, and are in flat faces, and some that leave a part in facets.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "StepTestText.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/fileio/StepFormat.h"
#include "horizon/geometry/Frame.h"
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

/// The entities of the STEP file @p text, each as it is written after its number.
inline std::map<int, std::string> entitiesOf(const std::string& text) {
    std::map<int, std::string> found;
    std::istringstream lines(text);
    for (std::string line; std::getline(lines, line);) {
        const std::size_t is = line.find(" = ");
        if (line.rfind('#', 0) == 0 && is != std::string::npos) {
            found[std::atoi(line.c_str() + 1)] = line.substr(is + 3);
        }
    }
    return found;
}

/// The numbers of the entities that @p entity names, in order.
inline std::vector<int> namedIn(const std::string& entity) {
    std::vector<int> ids;
    for (std::size_t at = entity.find('#'); at != std::string::npos;
         at = entity.find('#', at + 1)) {
        ids.push_back(std::atoi(entity.c_str() + at + 1));
    }
    return ids;
}

/// The STEP file @p text with the plane of a flat face that faces along @p way, one way or the
/// other, moved @p by along it, and every edge left where it is.
inline std::string withPlaneMoved(std::string text, const math::Vec3& way, double by) {
    const auto entities = entitiesOf(text);
    const auto tripleIn = [&](int id) {
        std::string numbers = entities.at(id);
        numbers = numbers.substr(numbers.rfind('(') + 1);
        std::replace(numbers.begin(), numbers.end(), ',', ' ');
        std::istringstream in(numbers);
        in.imbue(std::locale::classic());
        math::Vec3 read;
        in >> read.x >> read.y >> read.z;
        return read;
    };
    for (const auto& [id, entity] : entities) {
        if (entity.rfind("PLANE(", 0) != 0) continue;
        const std::vector<int> placed = namedIn(entities.at(namedIn(entity).at(0)));
        if (std::abs(std::abs(tripleIn(placed.at(1)).dot(way)) - 1.0) > 1e-9) continue;
        const math::Vec3 to = tripleIn(placed.at(0)) + way * by;
        const int next = entities.rbegin()->first + 1;
        std::ostringstream added;
        added.imbue(std::locale::classic());
        added.precision(17);
        added << std::showpoint << '#' << next << " = CARTESIAN_POINT('',(" << to.x << ',' << to.y
              << ',' << to.z << "));\n#" << next + 1 << " = AXIS2_PLACEMENT_3D('',#" << next << ",#"
              << placed.at(1) << ",#" << placed.at(2) << ");\n";
        const std::string was = "#" + std::to_string(id) + " = " + entity;
        text.replace(text.find(was), was.size(),
                     added.str() + "#" + std::to_string(id) + " = PLANE('',#" +
                         std::to_string(next + 1) + ");");
        return text;
    }
    ADD_FAILURE() << "no flat face of it faces that way";
    return text;
}

/// The STEP file @p text with the faces of its @p nth shell turned round, the first being 0.
inline std::string withShellTurned(std::string text, std::size_t nth) {
    const auto entities = entitiesOf(text);
    std::vector<int> shells;
    for (const auto& [id, entity] : entities) {
        if (entity.rfind("MANIFOLD_SOLID_BREP(", 0) == 0) shells.push_back(namedIn(entity).at(0));
    }
    const auto turn = [&](int id) {
        const std::string was = "\n#" + std::to_string(id) + " = " + entities.at(id);
        std::string now = was;
        const std::size_t flag = now.rfind('.') - 1;
        now[flag] = now[flag] == 'T' ? 'F' : 'T';
        text.replace(text.find(was), was.size(), now);
    };
    for (const int face : namedIn(entities.at(shells.at(nth)))) {
        std::vector<int> bounds = namedIn(entities.at(face));
        bounds.pop_back();  // its surface
        for (const int bound : bounds) turn(bound);
        turn(face);
    }
    return text;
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

/// One whose corner is 0.15 above its top, which is not flat, then, and two triangles in flat
/// faces.
inline std::unique_ptr<topo::Solid> flatBody() {
    return bodyIn(boxFileWith("(7.,11.,13.)", "(7.,11.,13.15)"));
}

/// What it encloses: the box, and what is under the two triangles its top is, over it.
inline constexpr double kFlatBodysVolume = 7.0 * 11.0 * 13.0 + 7.0 * 11.0 * 0.15 / 6.0;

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

/// The STEP file of a plate of 40 by 30 by 10, one side of it 0.1 off its edges, with a hole of
/// radius 5 through its middle: in flat faces it has a facet's fold down the hole at each seam.
inline std::string platesFile() {
    auto hole = model::exact::makeCylinder(
        geo::Frame::fromAxis({20, 15, -1}, {0, 0, 1}, {std::cos(0.3), std::sin(0.3), 0}), 5, 12);
    model::scopeToFeature(*hole, "hole");
    model::nameEdgesLogically(*hole);
    auto plate = model::exact::makeBlock({0, 0, 0}, {40, 30, 10});
    model::scopeToFeature(*plate, "plate");
    model::nameEdgesLogically(*plate);
    const auto made = model::exact::combine(*plate, *hole, model::BooleanType::Subtract);
    EXPECT_EQ(made.bodies.size(), 1u) << made.reason;
    if (made.bodies.size() != 1) return {};
    return withPlaneMoved(io::StepFormat::toString({made.bodies.front().get()}), {1, 0, 0}, 0.1);
}

/// That plate as it is imported, `plate.step`; null, with a failed test, where it cannot be.
inline std::unique_ptr<doc::ImportedBodyFeature> importedPlate() {
    auto solids = io::StepFormat::fromString(platesFile());
    EXPECT_EQ(solids.size(), 1u) << io::StepFormat::lastError();
    if (solids.size() != 1) return nullptr;
    return std::make_unique<doc::ImportedBodyFeature>(
        std::shared_ptr<const topo::Solid>(std::move(solids.front())), "plate.step");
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
