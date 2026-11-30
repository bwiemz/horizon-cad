// The drawing sheet tools: a model's requests read and checked, and handed
// to the host as SheetChanges (the window's side: tests/ui/test_AiAssistant.cpp).

#include <gtest/gtest.h>

#include <nlohmann/json.hpp>
#include <string>
#include <vector>

#include "horizon/ai/CadTools.h"
#include "horizon/ai/SystemPrompt.h"

using hz::ai::SheetChange;
using hz::ai::SheetChanged;
using hz::ai::SheetToolHooks;
using hz::ai::ToolRegistry;
using hz::ai::ToolResult;
using nlohmann::json;

namespace {

struct SheetToolsTest : ::testing::Test {
    ToolRegistry tools;
    std::vector<SheetChange> asked;
    SheetChanged answer;
    std::vector<int> edgesAskedFor;

    void SetUp() override {
        answer.step = true;
        SheetToolHooks hooks;
        hooks.info = [] { return json{{"paper", "a3"}, {"views", json::array()}}; };
        hooks.edges = [this](int view, std::string* error) -> json {
            edgesAskedFor.push_back(view);
            if (view > 3) {
                *error = "the sheet has no view " + std::to_string(view);
                return nullptr;
            }
            return {{"view", view}, {"edges", json::array({{{"edge", "e1"}}})}};
        };
        hooks.change = [this](const SheetChange& change) {
            asked.push_back(change);
            return answer;
        };
        hz::ai::registerSheetTools(tools, std::move(hooks));
    }

    json made(const std::string& tool, const json& input) {
        const ToolResult result = tools.run(tool, input);
        EXPECT_FALSE(result.isError) << tool << ": " << result.content;
        return json::parse(result.content, nullptr, false);
    }

    std::string refused(const std::string& tool, const json& input) {
        const ToolResult result = tools.run(tool, input);
        EXPECT_TRUE(result.isError) << tool << ": " << result.content;
        return result.content;
    }
};

}  // namespace

TEST(SheetToolsRegistration, OnlyWithEveryHook) {
    ToolRegistry tools;
    SheetToolHooks hooks;
    hooks.info = [] { return json::object(); };
    hz::ai::registerSheetTools(tools, hooks);
    EXPECT_FALSE(tools.has("get_sheet_info"));
}

TEST_F(SheetToolsTest, ReadingIsFreeAndChangingIsOneStep) {
    EXPECT_EQ(tools.access("get_sheet_info"), hz::ai::ToolAccess::Read);
    EXPECT_EQ(tools.access("list_view_edges"), hz::ai::ToolAccess::Read);
    for (const char* tool : {"set_title_block", "set_sheet_scale", "move_view", "remove_view",
                             "set_view_options", "add_dimension", "remove_dimension"}) {
        EXPECT_EQ(tools.access(tool), hz::ai::ToolAccess::Modify) << tool;
    }
    EXPECT_EQ(made("get_sheet_info", json::object())["paper"], "a3");
    EXPECT_EQ(made("list_view_edges", {{"view", 2}})["edges"][0]["edge"], "e1");
    EXPECT_NE(refused("list_view_edges", {{"view", 9}}).find("no view 9"), std::string::npos);

    const ToolResult changed = tools.run("set_sheet_scale", {{"scale", "1:2"}});
    EXPECT_TRUE(changed.changedModel);
    EXPECT_EQ(changed.undoSteps, 1);
    // A change to nothing (the host took no step) is said to be so, and
    // counts no step: an undo of the response must not take one too many.
    answer.step = false;
    const ToolResult same = tools.run("set_sheet_scale", {{"scale", "1:2"}});
    EXPECT_FALSE(same.isError);
    EXPECT_EQ(same.undoSteps, 0);
    EXPECT_NE(same.content.find("nothing changed"), std::string::npos);
}

TEST_F(SheetToolsTest, TheTitleBlockAndPaper) {
    made("set_title_block", {{"title", "Bracket"},
                             {"material", "6061-T6"},
                             {"paper", "Letter"},
                             {"orientation", "portrait"}});
    ASSERT_EQ(asked.size(), 1u);
    const SheetChange& c = asked[0];
    EXPECT_EQ(c.kind, SheetChange::Kind::TitleBlock);
    EXPECT_EQ(c.paper, "ansi_a");
    EXPECT_EQ(c.orientation, "portrait");
    ASSERT_EQ(c.fields.size(), 2u);  // only those given
    EXPECT_EQ(c.fields[0], (std::pair<std::string, std::string>{"title", "Bracket"}));
    EXPECT_EQ(c.fields[1], (std::pair<std::string, std::string>{"material", "6061-T6"}));

    EXPECT_NE(refused("set_title_block", json::object()).find("give a title block field"),
              std::string::npos);
    EXPECT_NE(refused("set_title_block", {{"paper", "b5"}}).find("\"paper\" must be one of"),
              std::string::npos);
    EXPECT_NE(refused("set_title_block", {{"title", std::string(400, 'x')}}).find("longer"),
              std::string::npos);
    EXPECT_EQ(asked.size(), 1u);
}

TEST_F(SheetToolsTest, ScalesAndViews) {
    made("set_sheet_scale", {{"scale", "fit"}});
    made("set_sheet_scale", {{"scale", "2:1"}});
    ASSERT_EQ(asked.size(), 2u);
    EXPECT_EQ(asked[0].scale, 0.0);
    EXPECT_DOUBLE_EQ(asked[1].scale, 2.0);
    EXPECT_NE(refused("set_sheet_scale", {{"scale", "huge"}}).find("\"scale\""), std::string::npos);

    made("move_view", {{"view", 1}, {"by", {10, -5}}});
    made("move_view", {{"view", 2}, {"to", {150, 80}}});
    ASSERT_EQ(asked.size(), 4u);
    EXPECT_EQ(asked[2].kind, SheetChange::Kind::MoveView);
    EXPECT_EQ(asked[2].view, 1);
    EXPECT_FALSE(asked[2].to);
    EXPECT_DOUBLE_EQ(asked[2].x, 10.0);
    EXPECT_DOUBLE_EQ(asked[2].y, -5.0);
    EXPECT_TRUE(asked[3].to);
    EXPECT_DOUBLE_EQ(asked[3].x, 150.0);
    EXPECT_NE(refused("move_view", {{"view", 1}}).find("\"by\""), std::string::npos);
    EXPECT_NE(refused("move_view", {{"view", 1}, {"by", {1, 2}}, {"to", {3, 4}}}).find("\"to\""),
              std::string::npos);
    EXPECT_NE(refused("move_view", {{"view", 1}, {"by", {1e9, 0}}}).find("off any sheet"),
              std::string::npos);
    EXPECT_NE(refused("move_view", {{"view", -1}, {"by", {1, 0}}}).find("\"view\""),
              std::string::npos);

    made("set_view_options", {{"view", 0}, {"hidden_edges", false}});
    EXPECT_EQ(asked.back().hidden, 0);
    EXPECT_EQ(asked.back().tangent, -1);  // as it is
    EXPECT_EQ(asked.back().centreLines, -1);
    EXPECT_NE(refused("set_view_options", {{"view", 0}}).find("hidden_edges"), std::string::npos);

    made("remove_view", {{"view", 3}});
    EXPECT_EQ(asked.back().kind, SheetChange::Kind::RemoveView);
    EXPECT_EQ(asked.back().view, 3);
}

TEST_F(SheetToolsTest, DimensionsAndWhatTheHostSays) {
    made("add_dimension", {{"view", 0}, {"edge", "Extrude1:Edge4"}});
    made("remove_dimension", {{"view", 0}, {"edge", "Extrude1:Edge4"}});
    ASSERT_EQ(asked.size(), 2u);
    EXPECT_EQ(asked[0].kind, SheetChange::Kind::AddDimension);
    EXPECT_EQ(asked[0].edge, "Extrude1:Edge4");
    EXPECT_EQ(asked[1].kind, SheetChange::Kind::RemoveDimension);
    EXPECT_NE(refused("add_dimension", {{"view", 0}, {"edge", ""}}).find("\"edge\""),
              std::string::npos);

    answer = {};
    answer.error = "that edge is dimensioned already";
    EXPECT_NE(refused("add_dimension", {{"view", 0}, {"edge", "e"}}).find("dimensioned already"),
              std::string::npos);
    answer = {};
    answer.step = true;
    answer.note = "not every view has room on the sheet";
    EXPECT_EQ(made("set_sheet_scale", {{"scale", "5:1"}})["warning"],
              "not every view has room on the sheet");
}

TEST_F(SheetToolsTest, AHoleIsCalledOutByAnEdgeOfIt) {
    EXPECT_EQ(tools.access("add_hole_callout"), hz::ai::ToolAccess::Modify);
    made("add_hole_callout", {{"view", 1}, {"edge", "edge:hole_1/bore|primitive_1/top"}});
    ASSERT_EQ(asked.size(), 1u);
    EXPECT_EQ(asked[0].kind, SheetChange::Kind::HoleCallout);
    EXPECT_EQ(asked[0].view, 1);
    EXPECT_EQ(asked[0].edge, "edge:hole_1/bore|primitive_1/top");
    EXPECT_NE(refused("add_hole_callout", {{"view", 1}, {"edge", ""}}).find("an edge of the hole"),
              std::string::npos);
}

TEST_F(SheetToolsTest, AFrameIsAskedForAsTheStandardNamesIt) {
    EXPECT_EQ(tools.access("add_geometric_tolerance"), hz::ai::ToolAccess::Modify);
    made("add_geometric_tolerance", {{"view", 2},
                                     {"edge", "edge:hole_1/wall|primitive_1/top"},
                                     {"characteristic", "position"},
                                     {"tolerance", 0.2},
                                     {"diameter_zone", true},
                                     {"material_condition", "mmc"},
                                     {"datums", {"A", "B", "C"}}});
    ASSERT_EQ(asked.size(), 1u);
    const SheetChange& frame = asked[0];
    EXPECT_EQ(frame.kind, SheetChange::Kind::Tolerance);
    EXPECT_EQ(frame.view, 2);
    EXPECT_EQ(frame.characteristic, "position");
    EXPECT_DOUBLE_EQ(frame.tolerance, 0.2);
    EXPECT_TRUE(frame.diameterZone);
    EXPECT_EQ(frame.condition, "mmc");
    EXPECT_EQ(frame.datums, (std::vector<std::string>{"A", "B", "C"}));

    // A form tolerance with no datums, and its condition left out.
    made("add_geometric_tolerance", {{"view", 0},
                                     {"edge", "e1"},
                                     {"characteristic", "flatness"},
                                     {"tolerance", 0.05},
                                     {"datums", json::array()}});
    ASSERT_EQ(asked.size(), 2u);
    EXPECT_TRUE(asked[1].datums.empty());
    EXPECT_EQ(asked[1].condition, "none");
    EXPECT_FALSE(asked[1].diameterZone);

    // What is not a characteristic, or not a condition, is refused before
    // the sheet hears of it.
    refused("add_geometric_tolerance",
            {{"view", 0}, {"edge", "e1"}, {"characteristic", "wobble"}, {"tolerance", 0.05}});
    refused("add_geometric_tolerance", {{"view", 0},
                                        {"edge", "e1"},
                                        {"characteristic", "position"},
                                        {"tolerance", 0.05},
                                        {"material_condition", "rfs"},
                                        {"datums", {"A"}}});
    refused("add_geometric_tolerance",
            {{"view", 0}, {"edge", "e1"}, {"characteristic", "flatness"}});
    EXPECT_EQ(asked.size(), 2u);
}

TEST_F(SheetToolsTest, ADatumIsGivenTheLetterTheSheetChose) {
    EXPECT_EQ(tools.access("add_datum"), hz::ai::ToolAccess::Modify);
    answer.label = "B";
    const json done = made("add_datum", {{"view", 0}, {"edge", "e1"}});
    ASSERT_EQ(asked.size(), 1u);
    EXPECT_EQ(asked[0].kind, SheetChange::Kind::Datum);
    EXPECT_EQ(asked[0].label, "");
    EXPECT_EQ(done.value("label", ""), "B");
    made("add_datum", {{"view", 0}, {"edge", "e1"}, {"label", "C"}});
    EXPECT_EQ(asked[1].label, "C");

    answer.error = "the sheet has datum C already";
    EXPECT_NE(refused("add_datum", {{"view", 0}, {"edge", "e1"}, {"label", "C"}}).find("already"),
              std::string::npos);
}

TEST_F(SheetToolsTest, ASectionIsAskedForByItsCut) {
    EXPECT_EQ(tools.access("add_section_view"), hz::ai::ToolAccess::Modify);
    answer.label = "A";
    answer.view = 4;
    const json done = made("add_section_view", {{"view", 0}});
    ASSERT_EQ(asked.size(), 1u);
    EXPECT_EQ(asked[0].kind, SheetChange::Kind::SectionView);
    EXPECT_EQ(asked[0].view, 0);
    EXPECT_TRUE(asked[0].vertical) << "a vertical cut unless asked";
    EXPECT_DOUBLE_EQ(asked[0].offset, 0.0) << "through the view's centre";
    EXPECT_FALSE(asked[0].towardPositive) << "looking left, as the Drawing menu's form";
    EXPECT_EQ(asked[0].label, "");
    EXPECT_EQ(done.value("view", -1), 4) << "the view it became";
    EXPECT_EQ(done.value("label", ""), "A");

    made(
        "add_section_view",
        {{"view", 1}, {"cut", "horizontal"}, {"offset", -12.5}, {"looking", "up"}, {"label", "C"}});
    EXPECT_FALSE(asked[1].vertical);
    EXPECT_DOUBLE_EQ(asked[1].offset, -12.5);
    EXPECT_TRUE(asked[1].towardPositive);
    EXPECT_EQ(asked[1].label, "C");
    made("add_section_view", {{"view", 1}, {"cut", "horizontal"}});
    EXPECT_FALSE(asked[2].towardPositive) << "a horizontal cut looks down unless asked";
    made("add_section_view", {{"view", 1}, {"cut", "Vertical"}, {"looking", "Right"}});
    EXPECT_TRUE(asked[3].vertical);
    EXPECT_TRUE(asked[3].towardPositive) << "read as \"cut\" is, in either case";

    // A vertical cut is seen from the left or right, a horizontal one from
    // above or below: the other two are a model's mistake, said as one.
    EXPECT_NE(refused("add_section_view", {{"view", 0}, {"looking", "up"}}).find("left"),
              std::string::npos);
    EXPECT_NE(refused("add_section_view", {{"view", 0}, {"cut", "horizontal"}, {"looking", "left"}})
                  .find("up"),
              std::string::npos);
    refused("add_section_view", {{"view", 0}, {"cut", "diagonal"}});
    refused("add_section_view", {{"view", 0}, {"offset", "a lot"}});
    refused("add_section_view", json::object());
    EXPECT_EQ(asked.size(), 4u) << "nothing refused reaches the sheet";

    answer.error = "the cut misses the part";
    EXPECT_NE(refused("add_section_view", {{"view", 0}, {"offset", 900}}).find("misses"),
              std::string::npos);
}

TEST_F(SheetToolsTest, ADetailIsAskedForByItsCircle) {
    EXPECT_EQ(tools.access("add_detail_view"), hz::ai::ToolAccess::Modify);
    answer.label = "B";
    answer.view = 5;
    const json done =
        made("add_detail_view", {{"view", 0}, {"centre", {120.0, 80.5}}, {"radius", 6}});
    ASSERT_EQ(asked.size(), 1u);
    EXPECT_EQ(asked[0].kind, SheetChange::Kind::DetailView);
    EXPECT_EQ(asked[0].view, 0);
    EXPECT_DOUBLE_EQ(asked[0].x, 120.0);
    EXPECT_DOUBLE_EQ(asked[0].y, 80.5);
    EXPECT_DOUBLE_EQ(asked[0].radius, 6.0);
    EXPECT_DOUBLE_EQ(asked[0].scale, 0.0) << "the sheet chooses: twice the view's";
    EXPECT_EQ(done.value("view", -1), 5);
    EXPECT_EQ(done.value("label", ""), "B");

    made("add_detail_view",
         {{"view", 2}, {"centre", {10, 20}}, {"radius", 3}, {"scale", "5:1"}, {"label", "D"}});
    EXPECT_DOUBLE_EQ(asked[1].scale, 5.0);
    EXPECT_EQ(asked[1].label, "D");

    refused("add_detail_view", {{"view", 0}, {"radius", 6}});  // no centre
    refused("add_detail_view", {{"view", 0}, {"centre", {1, 2, 3}}, {"radius", 6}});
    refused("add_detail_view", {{"view", 0}, {"centre", {1, 2}}});  // no radius
    refused("add_detail_view", {{"view", 0}, {"centre", {1, 2}}, {"radius", 0}});
    refused("add_detail_view", {{"view", 0}, {"centre", {1, 2}}, {"radius", -4}});
    EXPECT_NE(
        refused("add_detail_view", {{"view", 0}, {"centre", {1, 2}}, {"radius", 4}, {"scale", "x"}})
            .find("larger than the view"),
        std::string::npos);
    EXPECT_EQ(asked.size(), 2u) << "nothing refused reaches the sheet";
}

TEST_F(SheetToolsTest, AnAuxiliaryViewIsAskedForByItsEdge) {
    EXPECT_EQ(tools.access("add_auxiliary_view"), hz::ai::ToolAccess::Modify);
    answer.label = "A";
    answer.view = 4;
    const json done = made("add_auxiliary_view", {{"view", 2}, {"edge", "chamfer_1/edge:3"}});
    ASSERT_EQ(asked.size(), 1u);
    EXPECT_EQ(asked[0].kind, SheetChange::Kind::AuxiliaryView);
    EXPECT_EQ(asked[0].view, 2);
    EXPECT_EQ(asked[0].edge, "chamfer_1/edge:3");
    EXPECT_FALSE(asked[0].flip) << "from beyond the edge unless asked";
    EXPECT_EQ(asked[0].label, "");
    EXPECT_EQ(done.value("view", -1), 4) << "the view it became";
    EXPECT_EQ(done.value("label", ""), "A");
    EXPECT_NE(done.value("changed", "").find("auxiliary view A"), std::string::npos) << done.dump();

    made("add_auxiliary_view", {{"view", 0}, {"edge", "e1"}, {"flip", true}, {"label", "C"}});
    EXPECT_TRUE(asked[1].flip);
    EXPECT_EQ(asked[1].label, "C");

    EXPECT_NE(refused("add_auxiliary_view", {{"view", 0}}).find("edge"), std::string::npos);
    refused("add_auxiliary_view", {{"view", 0}, {"edge", ""}});
    refused("add_auxiliary_view", {{"edge", "e1"}});  // no view
    refused("add_auxiliary_view", {{"view", 0}, {"edge", "e1"}, {"flip", "yes"}});
    EXPECT_EQ(asked.size(), 2u) << "nothing refused reaches the sheet";

    answer.error = "that edge is not drawn as a straight line there";
    EXPECT_NE(refused("add_auxiliary_view", {{"view", 0}, {"edge", "e1"}}).find("straight"),
              std::string::npos);
}

// The model is told of every sheet tool it has: one left out of the prompt
// is one it is never told to reach for.
TEST_F(SheetToolsTest, ThePromptNamesEverySheetTool) {
    const std::string prompt = hz::ai::defaultSystemPrompt();
    const auto specs = tools.specs();
    ASSERT_FALSE(specs.empty());
    for (const auto& spec : specs) {
        EXPECT_NE(prompt.find(spec.name), std::string::npos) << spec.name;
    }
}

TEST_F(SheetToolsTest, ANoteIsWrittenAndRemovedByItsNumber) {
    EXPECT_EQ(tools.access("add_note"), hz::ai::ToolAccess::Modify);
    EXPECT_EQ(tools.access("remove_note"), hz::ai::ToolAccess::Modify);
    answer.noteId = 42;
    const json done =
        made("add_note", {{"text", "NOTES:\n1. BREAK SHARP EDGES."}, {"at", {20.0, 60.5}}});
    ASSERT_EQ(asked.size(), 1u);
    EXPECT_EQ(asked[0].kind, SheetChange::Kind::Note);
    EXPECT_EQ(asked[0].text, "NOTES:\n1. BREAK SHARP EDGES.");
    EXPECT_DOUBLE_EQ(asked[0].x, 20.0);
    EXPECT_DOUBLE_EQ(asked[0].y, 60.5);
    EXPECT_DOUBLE_EQ(asked[0].height, 3.5) << "the usual height of general notes";
    EXPECT_EQ(asked[0].alignment, "left");
    EXPECT_EQ(done.value("note", 0u), 42u) << "its number, for remove_note";

    made("add_note",
         {{"text", "SEE DETAIL B"}, {"at", {1, 2}}, {"height", 5}, {"alignment", "Center"}});
    EXPECT_DOUBLE_EQ(asked[1].height, 5.0);
    EXPECT_EQ(asked[1].alignment, "center");

    refused("add_note", {{"at", {1, 2}}});                                    // no text
    refused("add_note", {{"text", " \n "}, {"at", {1, 2}}});                  // no words
    refused("add_note", {{"text", std::string(2001, 'x')}, {"at", {1, 2}}});  // a book
    refused("add_note", {{"text", "A"}});                                     // nowhere
    refused("add_note", {{"text", "A"}, {"at", {1, 2, 3}}});                  // not [x, y]
    refused("add_note", {{"text", "A"}, {"at", {1, 2}}, {"height", 0.5}});    // too small
    refused("add_note", {{"text", "A"}, {"at", {1, 2}}, {"height", 60}});     // too large
    refused("add_note", {{"text", "A"}, {"at", {1, 2}}, {"alignment", "justified"}});
    EXPECT_EQ(asked.size(), 2u) << "nothing refused reaches the sheet";

    made("remove_note", {{"note", 42}});
    ASSERT_EQ(asked.size(), 3u);
    EXPECT_EQ(asked[2].kind, SheetChange::Kind::RemoveNote);
    EXPECT_EQ(asked[2].noteId, 42u);
    refused("remove_note", json::object());
    refused("remove_note", {{"note", "the first"}});
    refused("remove_note", {{"note", -3}});
    refused("remove_note", {{"note", 4.5}});
    EXPECT_EQ(asked.size(), 3u);
}

// A note's lines and number read as models write them: \r\n is a line break,
// its length is counted in characters, not bytes, and its number may come
// as digits in a string.
TEST_F(SheetToolsTest, ANotesLinesLengthAndNumberAreReadAsModelsWriteThem) {
    made("add_note", {{"text", "NOTES:\r\n1. DEBURR."}, {"at", {1, 2}}});
    ASSERT_FALSE(asked.empty());
    EXPECT_EQ(asked.back().text, "NOTES:\n1. DEBURR.");
    std::string accented;
    for (int i = 0; i < 2000; ++i) accented += "\xC3\xA9";  // é, two bytes
    made("add_note", {{"text", accented}, {"at", {1, 2}}});
    refused("add_note", {{"text", accented + "\xC3\xA9"}, {"at", {1, 2}}});
    made("remove_note", {{"note", "42"}});
    EXPECT_EQ(asked.back().kind, SheetChange::Kind::RemoveNote);
    EXPECT_EQ(asked.back().noteId, 42u);
}
