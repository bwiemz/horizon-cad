// Drafts of all of the catalogue's lofts and sweeps: each leans as it should, face by face and
// place by place, or says why it does not.

#include <gtest/gtest.h>

#include <cstddef>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "ExactBooleanResults.h"
#include "ExactDraftOracle.h"
#include "ExactSweptParts.h"
#include "horizon/modeling/ExactReface.h"
#include "horizon/topology/Solid.h"

namespace {

using hz::blend_cases::AskedDraft;
using hz::blend_cases::Leans;
using hz::model::exact::BooleanOutcome;
using hz::model::exact::BooleanResult;
using hz::model::exact::RefaceResult;
using hz::swept_cases::allParts;
using hz::swept_cases::SweptPart;

/// A side that stays is a fit, and ends where the face next to it moves away.
const std::string kEnds = "cannot be carried on past its end";
/// A side goes over smoothly into one that leans about another line, or is none.
const std::string kSmooth = "goes over smoothly into";
/// The sides turn away from one another at a corner where they are all but one.
const std::string kParts = "no place left";
const std::string kApart = "do not meet at one point any more";
/// A curved side that comes to a sharp point, and is no cone about the way it is pulled.
const std::string kPoint = "cannot lean so: it comes to a point";

/// Those with sides that do not lean, and what is said of them.
const std::map<std::string, std::string> kRefused = {
    {"a slot to a rectangle", kParts},
    {"a triangle to a square", kParts},
    {"a rectangle to one with rounded corners", kParts},
    {"a rounded rectangle to a circle", kParts},
    {"a duct through four rounded rectangles", kSmooth},
    {"half a ring through seven rounded rectangles", kSmooth},
    {"a rounded bar cut at a slant", kSmooth},
    {"a hollow ring along a spline", kApart},
    {"a rod along a spline", kEnds},
    {"a pipe along a spline, beside it", kEnds},
    {"a rod into a spline at an angle", kEnds},
    {"a rounded bar from a spline to an arc", kEnds},
    {"a rod cut at a slant", kEnds},
    {"a rod cut at a slant, a bend further on", kEnds},
    {"a rod cut at a slant on a bend", kEnds},
    {"a rounded bar along a spline", kEnds},
    {"a rod from an arc into a spline", kEnds},
    {"a rod out of a spline at an angle", kEnds},
    {"a rod from a spline to a spline", kEnds},
    {"a rod cut at a slant on a spline", kEnds},
    {"a pipe round a bend along one", kEnds},
    {"a pipe round a bend between two", kEnds},
    {"a vase through three, straight", kParts},
    {"a cone that leans", kPoint},
    {"a smooth nose", kPoint},
    {"a tip over a rounded plate", kSmooth},
    {"a cone cut off that goes on round", kSmooth},
    {"a pin with a round end", kSmooth},
    {"a pin with a round end, smooth", kSmooth},
};

class ExactSweptDraft : public ::testing::TestWithParam<std::size_t> {};

TEST_P(ExactSweptDraft, LeansAllRoundOrSaysWhyNot) {
    const std::vector<SweptPart> parts = allParts(1.0);
    const SweptPart& one = parts.at(GetParam());
    SCOPED_TRACE(one.name);
    std::string why;
    const auto part = one.made(why);
    ASSERT_NE(part, nullptr) << why;
    AskedDraft asked;
    asked.rate = 0.03;
    const Leans leans(*part, asked);
    RefaceResult result = asked.of(*part);
    EXPECT_EQ(result.isWithoutSides, !leans.hasSides());
    const auto refused = kRefused.find(one.name);
    if (refused != kRefused.end() || !leans.hasSides()) {
        EXPECT_EQ(result.outcome, BooleanOutcome::Refused);
        EXPECT_TRUE(result.bodies.empty());
        if (leans.hasSides()) {
            EXPECT_NE(result.reason.find(refused->second), std::string::npos) << result.reason;
        }
        return;
    }
    ASSERT_EQ(result.outcome, BooleanOutcome::Made) << result.reason;
    EXPECT_EQ(leans.wrongWith(result), "");
    BooleanResult as;
    as.outcome = result.outcome;
    as.bodies = std::move(result.bodies);
    const std::size_t count = as.bodies.size();
    hz::boolean_cases::expectSound(as, count);
}

INSTANTIATE_TEST_SUITE_P(Catalogue, ExactSweptDraft,
                         ::testing::Range(std::size_t{0}, allParts(1.0).size()));

}  // namespace
