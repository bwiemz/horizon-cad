// Exact drafts: parts with their sides made to lean (ExactDraftCases.h), what the faces are called,
// and what is refused.

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <limits>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "ExactBooleanCases.h"
#include "ExactBooleanResults.h"
#include "ExactDraftCases.h"
#include "ExactDraftOracle.h"
#include "horizon/math/Constants.h"
#include "horizon/math/Mat4.h"
#include "horizon/modeling/BooleanWork.h"
#include "horizon/modeling/ExactBlend.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactReface.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/Pattern.h"

using namespace hz::blend_cases;
using hz::boolean_cases::block;
using hz::boolean_cases::measure;
using hz::boolean_cases::namesOf;
using hz::model::exact::BooleanOutcome;
using hz::model::exact::BooleanResult;
using hz::model::exact::RefaceResult;
namespace topo = hz::topo;

namespace {

/// Expects @p result, a draft of @p part, to be @p count sound bodies, each face where it leans to,
/// with the names the part's had. Their volume.
double expectDraft(RefaceResult result, const topo::Solid& part, const AskedDraft& asked,
                   std::size_t count) {
    if (result.outcome == BooleanOutcome::Made) {
        EXPECT_EQ(Leans(part, asked).wrongWith(result), "");
    }
    BooleanResult as;
    as.outcome = result.outcome;
    as.reason = std::move(result.reason);
    as.bodies = std::move(result.bodies);
    hz::boolean_cases::expectSound(as, count);
    EXPECT_EQ(namesOf(as).faces, namesOf(part).faces);
    return measure(as).volume;
}

std::string refusalOf(const topo::Solid& part, const AskedDraft& asked) {
    const RefaceResult result = asked.of(part);
    EXPECT_EQ(result.outcome, BooleanOutcome::Refused);
    EXPECT_TRUE(result.bodies.empty());
    EXPECT_NE(result.reason, "");
    return result.reason;
}

/// A rod of 5 about z, 10 high, the edge round its top rounded by 2, all @p size times as large.
SolidPtr roundedRodOf(double size) {
    const SolidPtr rod = hz::boolean_cases::rod({0, 0, 0}, {0, 0, 10 * size}, 5 * size, {1, 0, 0});
    hz::model::nameEdgesByFaces(*rod);
    return shells::rounded(rod, {shells::around(5, 10) * size}, 2 * size);
}

}  // namespace

class ExactDraftCatalogue : public ::testing::TestWithParam<DraftCase> {};

TEST_P(ExactDraftCatalogue, HoldsWhatItsFormulaSays) {
    const DraftCase& each = GetParam();
    const SolidPtr part = each.part();
    EXPECT_NEAR(measure(*part).volume, each.before, 1e-9 * each.before);
    EXPECT_NEAR(
        expectDraft(each.made(*part), *part, {each.pull, each.neutral, each.rate}, each.bodies),
        each.after, 1e-9 * each.after);
}

INSTANTIATE_TEST_SUITE_P(Cases, ExactDraftCatalogue, ::testing::ValuesIn(draftCatalogue()),
                         [](const auto& info) { return info.param.name; });

TEST(ExactDraftTest, APullThatNoFaceIsSquareTo) {
    // The box's sides lean about lines that slope; the rod's is a cone no longer.
    const double angle = 0.2;
    const Vec3 pull(std::sin(angle), 0, std::cos(angle));
    for (const double rate : {0.05, -0.05}) {
        for (const auto& make : {shells::box, shells::rod, shells::rodRounded}) {
            const SolidPtr part = make();
            const AskedDraft asked{pull, {1, 2, 3}, rate};
            expectDraft(asked.of(*part), *part, asked, 1);
        }
    }
}

TEST(ExactDraftTest, TheOtherWayUpIsTheOtherWay) {
    const SolidPtr part = shells::rodRounded();
    const AskedDraft up{Vec3::UnitZ, {0, 0, 4}, 0.1};
    const AskedDraft down{Vec3::UnitZ * -3.0, {7, 7, 4}, -0.1};
    const double volume = expectDraft(up.of(*part), *part, up, 1);
    const RefaceResult turned = down.of(*part);
    ASSERT_EQ(turned.bodies.size(), 1U) << turned.reason;
    EXPECT_NEAR(measure(*turned.bodies[0]).volume, volume, 1e-9 * volume);
}

TEST(ExactDraftTest, FarFromTheOrigin) {
    const SolidPtr near = drafts::boxRimRounded();
    const Vec3 far(30000, -50000, 80000);
    std::string why;
    const SolidPtr part =
        hz::model::Pattern::transformed(*near, hz::math::Mat4::translation(far), &why);
    ASSERT_NE(part, nullptr) << why;
    const auto volumeAt = [](const SolidPtr& of, const Vec3& neutral) {
        const RefaceResult result = AskedDraft{Vec3::UnitZ, neutral, 0.1}.of(*of);
        EXPECT_EQ(result.bodies.size(), 1U) << result.reason;
        return result.bodies.empty() ? 0.0 : measure(*result.bodies[0]).volume;
    };
    EXPECT_NEAR(volumeAt(part, far + Vec3(5, 5, 5)), volumeAt(near, {5, 5, 5}), 1e-4);
}

TEST(ExactDraftTest, WhereTwoFacesOnlyTouch) {
    // A rod of 2 less a ring, whose top circle is in the plane of the rod's top: two pieces, each
    // with a corner where its top and its hollow face touch. Where they do so is told by both.
    const double height = 3.0;
    const double tube = 2.0;
    const double ring = 4.0;
    const double off = 3.0;
    const SolidPtr rod = hz::boolean_cases::pin({0, 0, 0}, 2, height);
    const SolidPtr round = hz::boolean_cases::renamed(
        hz::model::exact::makeTorus(hz::boolean_cases::frameAt({0, off, 1}), ring, tube), "ring");
    const BooleanResult pieces =
        hz::model::exact::combine(*rod, *round, hz::model::BooleanType::Subtract);
    ASSERT_EQ(pieces.bodies.size(), 2U) << pieces.reason;
    // What two circles, @p d from one another, have in common.
    const auto common = [](double a, double b, double d) {
        if (d >= a + b) return 0.0;
        if (d <= std::abs(a - b)) return kPi * std::min(a, b) * std::min(a, b);
        const double x = (d * d + a * a - b * b) / (2 * d);
        const auto part = [](double radius, double to) {
            return radius * radius * std::acos(to / radius) -
                   to * std::sqrt(radius * radius - to * to);
        };
        return part(a, x) + part(b, d - x);
    };
    for (const double rate : {0.01, -0.01, 0.05, 0.1}) {
        for (const auto& piece : pieces.bodies) {
            const bool isOuter = measure(*piece).volume < 1;
            SCOPED_TRACE(std::to_string(rate) + (isOuter ? ", beyond the ring" : ", within it"));
            const auto level = [&](double z) {
                const double wide = std::sqrt(std::max(0.0, tube * tube - (z - 1) * (z - 1)));
                const double radius = 2 + rate * (z - 1);
                return isOuter ? kPi * radius * radius - common(radius, ring + wide, off)
                               : common(radius, ring - wide, off);
            };
            // Even at the top, where the ring's circle is as steep as a root.
            double volume = 0.0;
            constexpr int kSlices = 200000;
            for (int i = 0; i < kSlices; ++i) {
                const double u = (i + 0.5) / kSlices;
                volume += level(height * (1 - u * u)) * 2 * u * height / kSlices;
            }
            const AskedDraft asked{{0, 0, 1}, {0, 0, 1}, rate};
            EXPECT_NEAR(expectDraft(asked.of(*piece), *piece, asked, 1), volume, 1e-6);
        }
    }
}

TEST(ExactDraftTest, OfAnySize) {
    const auto volumeOf = [](double size) {
        const SolidPtr part = roundedRodOf(size);
        const AskedDraft asked{Vec3::UnitZ, Vec3(), 0.1};
        return expectDraft(asked.of(*part), *part, asked, 1) / (size * size * size);
    };
    const double volume = volumeOf(1);
    for (const double size : {1e-3, 1e-1, 37.0, 1e4}) {
        SCOPED_TRACE(size);
        EXPECT_NEAR(volumeOf(size), volume, 1e-9 * volume);
    }
}

TEST(ExactDraftTest, EdgesKeepTheirNamesToo) {
    const SolidPtr part = drafts::boxRimRounded();
    const RefaceResult result = AskedDraft{Vec3::UnitZ, Vec3(), 0.1}.of(*part);
    ASSERT_EQ(result.bodies.size(), 1U) << result.reason;
    EXPECT_EQ(namesOf(*result.bodies[0]).edges, namesOf(*part).edges);
}

TEST(ExactDraftTest, ARoundRimIsStillOneEdge) {
    // The rim of the lower rod's foot, and of the end of the one that stands in its side, come
    // round on themselves; where they start is where the seam of the side comes to them, which it
    // does elsewhere once the sides lean.
    const SolidPtr both = one(
        hz::boolean_cases::rod({0, 0, 0}, {0, 0, 12}, 8.935, Vec3::UnitX),
        hz::boolean_cases::renamed(
            hz::boolean_cases::rod({7.281, 2.909, 4.2}, {7.281, 2.909, 16.88}, 2.961, Vec3::UnitX),
            "upper"),
        BooleanType::Union);
    for (const Vec3& pull : {Vec3::UnitZ, Vec3::UnitZ * -1.0}) {
        const AskedDraft asked{pull, {0, 0, 5}, 0.056};
        expectDraft(asked.of(*both), *both, asked, 1);
        const RefaceResult result = asked.of(*both);
        ASSERT_EQ(result.bodies.size(), 1U) << result.reason;
        EXPECT_EQ(namesOf(*result.bodies[0]).edges, namesOf(*both).edges);
    }
}

TEST(ExactDraftTest, EachOfSeveralEdgesBetweenTwoFacesKeepsItsOwnName) {
    // A groove across a hole: each of its walls meets the hole's in two lines, and cuts the rim,
    // the top and the sides beside it in two. The hole's wall has a seam too.
    const SolidPtr hole =
        one(shells::boxDrilled(-1), upright("groove", rectangle({-1, 9}, {21, 11}), 5, 6),
            BooleanType::Subtract);
    const auto middle = [](const topo::Edge& edge) {
        return edge.exactCurve->evaluate(0.5 * (edge.curveStart + edge.curveEnd));
    };
    const auto pieces = [](const std::multiset<std::string>& names) {
        return std::count_if(names.begin(), names.end(), [](const std::string& name) {
            return name.find("/piece:") != std::string::npos;
        });
    };
    EXPECT_GE(pieces(namesOf(*hole).edges), 8);
    const RefaceResult result = AskedDraft{Vec3::UnitZ, Vec3(), 0.05}.of(*hole);
    ASSERT_EQ(result.bodies.size(), 1U) << result.reason;
    EXPECT_EQ(namesOf(*result.bodies[0]).edges, namesOf(*hole).edges);
    std::map<std::string, Vec3> was;
    for (const topo::Edge& edge : hole->edges()) was.emplace(edge.topoId.tag(), middle(edge));
    for (const topo::Edge& edge : result.bodies[0]->edges()) {
        // By no more than a twentieth of its height each way.
        EXPECT_LT(middle(edge).distanceTo(was.at(edge.topoId.tag())), 0.8) << edge.topoId.tag();
    }
}

TEST(ExactDraftTest, AFaceIsStillWhatItTookIn) {
    // Two blocks side by side are one, and its top goes by both their names.
    const SolidPtr both =
        one(upright("left", rectangle({0, 0}, {10, 10}), 0, 10),
            upright("right", rectangle({10, 0}, {20, 10}), 0, 10), BooleanType::Union);
    const RefaceResult result = AskedDraft{Vec3::UnitZ, Vec3(), 0.1}.of(*both);
    ASSERT_EQ(result.bodies.size(), 1U) << result.reason;
    std::map<std::string, std::vector<topo::TopologyID>> was;
    std::size_t took = 0;
    for (const topo::Face& face : both->faces()) {
        was.emplace(face.topoId.tag(), face.alsoNamed);
        took += face.alsoNamed.size();
    }
    EXPECT_EQ(took, 4U);
    for (const topo::Face& face : result.bodies[0]->faces()) {
        EXPECT_EQ(face.alsoNamed, was.at(face.topoId.tag())) << face.topoId.tag();
    }
}

TEST(ExactDraftTest, EachOfSeveralBodiesLeans) {
    const auto two = hz::model::exact::combine(
        *block({0, 0, 0}, {10, 10, 10}),
        *hz::boolean_cases::renamed(block({20, 0, 0}, {30, 10, 10}), "far"), BooleanType::Union);
    const SolidPtr part = hz::model::exact::gather(two.bodies);
    ASSERT_NE(part, nullptr);
    AskedDraft asked{Vec3::UnitZ, Vec3(), 0.1};
    const double one =
        drafts::grown([](double out) { return (10 + 2 * out) * (10 + 2 * out); }, 0.1, 0, 10);
    EXPECT_NEAR(expectDraft(asked.of(*part), *part, asked, 2), 2 * one, 1e-6);
    // They are 10 apart, and grow by 5 each on each side by the top.
    asked.rate = 0.6;
    EXPECT_NE(refusalOf(*part, asked).find("run into one another"), std::string::npos);
}

/// A void leans as a hole does, whatever leans in it: narrower the higher.
TEST(ExactDraftTest, AVoidLeansAsAHoleDoes) {
    const AskedDraft asked{Vec3::UnitZ, Vec3(), 0.1};
    const auto side = [](double all) {
        return [all](double out) { return (all + 2 * out) * (all + 2 * out); };
    };
    for (const double top : {7.0, 12.0}) {  // from 2 up: closed all round, and open at the top
        SCOPED_TRACE(top);
        const auto cut = hz::model::exact::combine(
            *block({0, 0, 0}, {10, 10, 10}),
            *hz::boolean_cases::renamed(block({3, 3, 2}, {7, 7, top}), "void"),
            BooleanType::Subtract);
        ASSERT_EQ(cut.bodies.size(), 1u) << cut.reason;
        const topo::Solid& part = *cut.bodies.front();
        ASSERT_EQ(part.shellCount(), top < 10 ? 2u : 1u);
        // The sides of the void turn in as the block's turn out.
        const double left = drafts::grown(side(10), 0.1, 0, 10) -
                            drafts::grown(side(4), -0.1, 2, std::min(top, 10.0));
        EXPECT_NEAR(expectDraft(asked.of(part), part, asked, 1), left, 1e-8);
    }
}

TEST(ExactDraftTest, WhatCannotBeAskedIsRefused) {
    const SolidPtr part = shells::box();
    const auto why = [&](const Vec3& pull, const Vec3& neutral, double angle) {
        const RefaceResult result = hz::model::exact::draft(*part, pull, neutral, angle);
        EXPECT_EQ(result.outcome, BooleanOutcome::Refused);
        EXPECT_TRUE(result.bodies.empty());
        return result.reason;
    };
    constexpr double kNone = std::numeric_limits<double>::quiet_NaN();
    constexpr double kEndless = std::numeric_limits<double>::infinity();
    EXPECT_EQ(why({}, {}, 0.1), "the pull needs a direction");
    EXPECT_EQ(why({kNone, 0, 1}, {}, 0.1), "the pull needs a direction");
    EXPECT_EQ(why({0, 0, kEndless}, {}, 0.1), "the pull needs a direction");
    EXPECT_EQ(why(Vec3::UnitZ, {0, kNone, 0}, 0.1), "the neutral plane needs a place");
    for (const double angle : {0.5 * hz::math::kPi, -2.0, kNone, kEndless}) {
        EXPECT_EQ(why(Vec3::UnitZ, {}, angle), "a draft's angle must be less than 90 degrees");
    }
}

TEST(ExactDraftTest, WhatHasNoSideIsRefused) {
    const std::string none = "no face of it stands along the pull";
    const SolidPtr round = ball({0, 0, 0}, 5);
    EXPECT_EQ(refusalOf(*round, {Vec3::UnitZ, Vec3(), 0.1}), none);
    const SolidPtr flat = turned("flat", {{0, 0}, {10, 0}, {0, 3}});
    EXPECT_EQ(refusalOf(*flat, {Vec3::UnitZ, Vec3(), 0.1}), none);
    EXPECT_TRUE((AskedDraft{Vec3::UnitZ, Vec3(), 0.1}.of(*flat).isWithoutSides));
}

TEST(ExactDraftTest, WhatIsLeftNoPlaceIsRefused) {
    const auto why = [](const SolidPtr& part, double rate) {
        return refusalOf(*part, {Vec3::UnitZ, Vec3(), rate});
    };
    // A hole that would close, and a rod that would, on the way up.
    for (const std::string& each : {why(shells::boxDrilled(-1), 0.4), why(shells::rod(), -0.6)}) {
        EXPECT_NE(each.find(" cannot lean so: it would come to a point"), std::string::npos)
            << each;
    }
    // The box's top would be gone.
    EXPECT_NE(why(shells::box(), -1.2), "");
    // By then the rod is too thin at its top for the round of its rim.
    const std::string round = why(shells::rodRounded(), -0.45);
    EXPECT_EQ(round.rfind("its rounds have no place along the leaning sides: ", 0), 0U) << round;
}

TEST(ExactDraftTest, EachOfSeveralEdgesBetweenTwoFacesKeepsItsOwnNameWhereverItGoes) {
    // Between the nine notches in its edge the box's top and side meet in eight pieces of one edge,
    // each with a round of its own radius. A pull that is slanted along the edge slides them all.
    SolidPtr comb = block({0, 0, 0}, {20, 40, 10});
    std::vector<hz::model::exact::BlendEdge> edges;
    for (int i = 0; i < 9; ++i) {
        const double y = 2.0 + 4 * i;
        comb = one(comb,
                   hz::boolean_cases::renamed(block({16, y, 6}, {21, y + 2, 11}),
                                              "notch" + std::to_string(i)),
                   BooleanType::Subtract);
    }
    hz::model::nameEdgesByFaces(*comb);
    for (int i = 0; i < 8; ++i) {
        edges.push_back({edgeAt(*comb, {20, 5.0 + 4 * i, 10}).topoId, 0.2 + 0.1 * i});
    }
    const auto rounded = hz::model::exact::fillet(*comb, edges, "f");
    ASSERT_EQ(rounded.bodies.size(), 1U) << rounded.reason;
    const topo::Solid& part = *rounded.bodies[0];
    // Of a round by its name: its radius, and the middle of where it is along the edge.
    const auto roundsOf = [](const topo::Solid& of) {
        std::map<std::string, std::pair<double, double>> all;
        const auto tolerance = topo::exactTolerance(of);
        const auto laid = hz::model::exact::prepare(of, tolerance);
        for (const auto& face : laid.faces) {
            if (face.face->topoId.tag().rfind("f/", 0) != 0) continue;
            double from = 1e300;
            double to = -1e300;
            for (const auto& ring : face.rings) {
                for (const topo::HalfEdge* h : ring) {
                    from = std::min(from, h->origin->point.y);
                    to = std::max(to, h->origin->point.y);
                }
            }
            const double radius = hz::model::exact::rolledRadius(face, tolerance).value_or(0.0);
            all.emplace(face.face->topoId.tag(), std::pair(std::abs(radius), 0.5 * (from + to)));
        }
        return all;
    };
    const auto was = roundsOf(part);
    ASSERT_EQ(was.size(), 8U);
    for (const Vec3& way : {Vec3::UnitZ, Vec3(0.45, 0.6, 0.66), Vec3(0.3, 0.55, 0.8)}) {
        const Vec3 pull = way / way.length();
        for (const double height : {0.0, -40.0}) {
            if (way.x == 0.0 && height < 0) continue;  // no place is left for the notches
            SCOPED_TRACE(testing::Message() << pull.y << " " << height);
            const AskedDraft asked{pull, {0, 0, height}, 0.05};
            expectDraft(asked.of(part), part, asked, 1);
            const RefaceResult result = asked.of(part);
            ASSERT_EQ(result.bodies.size(), 1U) << result.reason;
            EXPECT_EQ(namesOf(*result.bodies[0]).edges, namesOf(part).edges);
            const auto rounds = roundsOf(*result.bodies[0]);
            // All slide by as much, but for what the leaning notches do.
            const double slid = rounds.begin()->second.second - was.begin()->second.second;
            for (const auto& [name, round] : was) {
                ASSERT_EQ(rounds.count(name), 1U) << name;
                EXPECT_NEAR(rounds.at(name).first, round.first, 1e-6) << name;
                EXPECT_NEAR(rounds.at(name).second - round.second, slid, 1.5) << name;
            }
        }
    }
}

TEST(ExactDraftTest, RoundsOfSeveralFeaturesFollowInWhicheverOrder) {
    // The second goes round the corner along the end of the first and down the upright edge, or
    // the other way about; and an upright round leans as a side does, or is made again with the
    // others where a ball of its radius has no place under it as a cone.
    const SolidPtr box = shells::box();
    const Vec3 front(10, 0, 10);
    const Vec3 corner(20, 0, 5);
    const auto twice = [&](const Vec3& first, const Vec3& second, double radius) {
        const auto round = [](const SolidPtr& part, const Vec3& at, double by, const char* name) {
            auto made = hz::model::exact::fillet(*part, {{edgeAt(*part, at).topoId, by}}, name);
            EXPECT_EQ(made.bodies.size(), 1U) << made.reason;
            return made.bodies.empty() ? nullptr : std::move(made.bodies[0]);
        };
        return round(round(box, first, 1, "one"), second, radius, "two");
    };
    for (const double radius : {0.5, 1.0}) {
        for (const bool isCornerFirst : {false, true}) {
            const SolidPtr part =
                isCornerFirst ? twice(corner, front, radius) : twice(front, corner, radius);
            ASSERT_NE(part, nullptr);
            for (const double rate : {0.05, 1e-4, -0.05}) {
                SCOPED_TRACE(testing::Message() << radius << " " << isCornerFirst << " " << rate);
                const AskedDraft asked{Vec3::UnitZ, Vec3(), rate};
                expectDraft(asked.of(*part), *part, asked, 1);
            }
        }
    }
    for (const double rate : {0.05, -0.05}) {
        for (const Vec3& pull : {Vec3::UnitX, Vec3::UnitZ}) {
            for (const SolidPtr& part : {drafts::boxRimRounded(), drafts::boxAllRounded(2)}) {
                const AskedDraft asked{pull, Vec3(), rate};
                expectDraft(asked.of(*part), *part, asked, 1);
            }
        }
    }
}

TEST(ExactDraftTest, ACancelledDraftSaysSo) {
    const SolidPtr part = drafts::boxRimRounded();
    const std::atomic<bool> cancelled{true};
    const hz::model::BooleanCancellation scope(&cancelled);
    const RefaceResult result = AskedDraft{Vec3::UnitZ, Vec3(), 0.1}.of(*part);
    EXPECT_EQ(result.outcome, BooleanOutcome::Cancelled);
    EXPECT_TRUE(result.bodies.empty());
}
