// The AI assistant in the window: its panel driven by a scripted transport,
// its settings and key store, its dialog, and the Qt transport against a
// local HTTP server. Runs on Qt's offscreen platform.

#include <gtest/gtest.h>

#include <QAction>
#include <QApplication>
#include <QComboBox>
#include <QElapsedTimer>
#include <QFile>
#include <QImage>
#include <QLineEdit>
#include <QList>
#include <QMessageBox>
#include <QSettings>
#include <QStringList>
#include <QTabBar>
#include <QTcpServer>
#include <QTcpSocket>
#include <QTemporaryDir>
#include <QTextBrowser>
#include <QTextDocument>
#include <QTimer>
#include <QUrl>
#include <algorithm>
#include <cmath>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "../ai/FakeTransport.h"
#include "UiTestSupport.h"
#include "horizon/document/AssemblyDocument.h"
#include "horizon/document/Document.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/document/UndoStack.h"
#include "horizon/drafting/DraftText.h"
#include "horizon/fileio/DrawingDocumentIO.h"
#include "horizon/fileio/NativeFormat.h"
#include "horizon/modeling/DrawingProjection.h"
#include "horizon/modeling/DrawingView.h"
#include "horizon/modeling/Naming.h"
#include "horizon/topology/Solid.h"
#include "horizon/ui/AiAssistantPanel.h"
#include "horizon/ui/AiSettings.h"
#include "horizon/ui/AiSettingsDialog.h"
#include "horizon/ui/MainWindow.h"
#include "horizon/ui/QtHttpTransport.h"
#include "horizon/ui/ViewportWidget.h"

// LeakSanitizer is told of Qt's process-lifetime singletons once for all the
// window tests, in test_MainWindowDocuments.cpp: a second definition here
// failed the AddressSanitizer build's link ("multiple definition of
// __lsan_default_options").

using hz::ai::HttpResponse;
using hz::ai::ProviderKind;
using hz::ai::test::FakeTransport;
using hz::test::DialogResponder;
using hz::ui::AiAssistantPanel;
using hz::ui::AiKeyStore;
using hz::ui::AiSettings;
using hz::ui::MainWindow;
using nlohmann::json;

namespace {

/// A reply in OpenAI's format: one tool call.
HttpResponse toolCall(const std::string& id, const std::string& name, const json& args) {
    const json body = {{"choices",
                        {{{"message",
                           {{"role", "assistant"},
                            {"content", nullptr},
                            {"tool_calls",
                             {{{"id", id},
                               {"type", "function"},
                               {"function", {{"name", name}, {"arguments", args.dump()}}}}}}}},
                          {"finish_reason", "tool_calls"}}}},
                       {"usage", {{"prompt_tokens", 100}, {"completion_tokens", 20}}}};
    return {200, body.dump(), {}};
}

HttpResponse text(const std::string& words) {
    const json body = {
        {"choices",
         {{{"message", {{"role", "assistant"}, {"content", words}}}, {"finish_reason", "stop"}}}}};
    return {200, body.dump(), {}};
}

const json kBox = {{"shape", "box"}, {"size_x", 10}, {"size_y", 10}, {"size_z", 10}};

/// The panel of @p window, talking to @p transport, on a local model that
/// needs no key and no consent.
AiAssistantPanel* localPanel(MainWindow& window, FakeTransport& transport) {
    auto* panel = window.findChild<AiAssistantPanel*>(QStringLiteral("AiAssistantPanel"));
    EXPECT_NE(panel, nullptr);
    if (!panel) return nullptr;
    panel->setTransport(&transport);
    AiSettings settings = AiSettings::defaults();
    settings.provider = ProviderKind::OpenAICompatible;
    settings.configs[ProviderKind::OpenAICompatible].model = "test-model";
    panel->setSettings(settings);
    return panel;
}

/// Run the event loop until @p done or @p ms pass.
bool waitFor(const std::function<bool()>& done, int ms = 5000) {
    QElapsedTimer clock;
    clock.start();
    while (!done() && clock.elapsed() < ms) {
        QCoreApplication::processEvents(QEventLoop::AllEvents, 20);
    }
    return done();
}

}  // namespace

TEST(AiAssistantTest, BuildsAPartThroughTheWindowAndUndoesIt) {
    MainWindow window;
    FakeTransport transport;
    AiAssistantPanel* panel = localPanel(window, transport);
    ASSERT_NE(panel, nullptr);
    transport.replies.push_back(toolCall("c1", "add_primitive", kBox));
    transport.replies.push_back(text("A 10 mm cube."));

    ASSERT_TRUE(panel->submit(QStringLiteral("a 10 mm cube")));
    EXPECT_FALSE(panel->busy());
    hz::doc::Document* document = window.activeDocument();
    ASSERT_NE(document, nullptr);
    EXPECT_EQ(document->featureTree().featureCount(), 1u);
    ASSERT_NE(document->solid(), nullptr);
    EXPECT_EQ(document->type(), hz::doc::DocumentType::Part);
    const QString shown = panel->transcriptText();
    EXPECT_TRUE(shown.contains(QStringLiteral("a 10 mm cube"))) << shown.toStdString();
    EXPECT_TRUE(shown.contains(QStringLiteral("Added Primitive (box)"))) << shown.toStdString();
    EXPECT_TRUE(shown.contains(QStringLiteral("A 10 mm cube."))) << shown.toStdString();
    // The request reached a local server's chat API, with the tools.
    ASSERT_EQ(transport.requests.size(), 2u);
    EXPECT_EQ(transport.requests[0].url, "http://localhost:11434/v1/chat/completions");
    EXPECT_GE(transport.body(0)["tools"].size(), 25u);

    ASSERT_TRUE(panel->undoLastResponse());
    EXPECT_EQ(document->featureTree().featureCount(), 0u);
    EXPECT_EQ(document->type(), hz::doc::DocumentType::Drawing);
    EXPECT_FALSE(panel->undoLastResponse());  // once
}

TEST(AiAssistantTest, NeedsAKeyForACloudProvider) {
    qunsetenv("ANTHROPIC_API_KEY");
    AiKeyStore::saveKey(ProviderKind::Anthropic, "");
    MainWindow window;
    FakeTransport transport;
    auto* panel = window.findChild<AiAssistantPanel*>(QStringLiteral("AiAssistantPanel"));
    ASSERT_NE(panel, nullptr);
    panel->setTransport(&transport);
    panel->setSettings(AiSettings::defaults());  // Anthropic, no key
    EXPECT_FALSE(panel->submit(QStringLiteral("a box")));
    EXPECT_TRUE(transport.requests.empty());
    EXPECT_TRUE(panel->transcriptText().contains(QStringLiteral("API key")));
}

TEST(AiAssistantTest, AsksBeforeSendingToARemoteServer) {
    MainWindow window;
    FakeTransport transport;
    AiAssistantPanel* panel = localPanel(window, transport);
    ASSERT_NE(panel, nullptr);
    AiSettings settings = panel->settings();
    settings.configs[ProviderKind::OpenAICompatible].baseUrl = "http://models.example.com/v1";
    panel->setSettings(settings);
    panel->settings().setConsented(ProviderKind::OpenAICompatible, false);
    {
        DialogResponder no(QMessageBox::No);
        EXPECT_FALSE(panel->submit(QStringLiteral("hello")));
        EXPECT_TRUE(no.seen());
    }
    EXPECT_TRUE(transport.requests.empty());
    transport.replies.push_back(text("Hi."));
    {
        DialogResponder yes(QMessageBox::Yes);
        EXPECT_TRUE(panel->submit(QStringLiteral("hello")));
        EXPECT_TRUE(yes.seen());
    }
    EXPECT_EQ(transport.requests.size(), 1u);
    EXPECT_TRUE(panel->settings().consented(ProviderKind::OpenAICompatible));
    // Not asked again.
    transport.replies.push_back(text("Again."));
    EXPECT_TRUE(panel->submit(QStringLiteral("hello again")));
    // Another host is asked about again.
    settings.configs[ProviderKind::OpenAICompatible].baseUrl = "http://other.example.org/v1";
    panel->setSettings(settings);
    EXPECT_FALSE(panel->settings().consented(ProviderKind::OpenAICompatible));
    {
        DialogResponder no(QMessageBox::No);
        EXPECT_FALSE(panel->submit(QStringLiteral("hello there")));
        EXPECT_TRUE(no.seen());
    }
    panel->settings().setConsented(ProviderKind::OpenAICompatible, false);
}

TEST(AiSettingsTest, AnUnreadableKeyFileIsNotWrittenOver) {
    qunsetenv("GEMINI_API_KEY");
    qunsetenv("GOOGLE_API_KEY");
    ASSERT_TRUE(AiKeyStore::saveKey(ProviderKind::Gemini, "g-kept"));
    {
        QFile file(AiKeyStore::filePath());
        ASSERT_TRUE(file.open(QIODevice::WriteOnly));
        file.write("{ not json");
    }
    QString error;
    EXPECT_FALSE(AiKeyStore::saveKey(ProviderKind::OpenAI, "sk-new", &error));
    EXPECT_FALSE(error.isEmpty());
    QFile::remove(AiKeyStore::filePath());
}

TEST(AiAssistantTest, FollowsTheActiveTab) {
    MainWindow window;
    FakeTransport transport;
    AiAssistantPanel* panel = localPanel(window, transport);
    ASSERT_NE(panel, nullptr);
    hz::doc::Document* first = window.activeDocument();
    auto* newPart = window.findChild<QAction*>(QStringLiteral("action_new_part"));
    ASSERT_NE(newPart, nullptr);
    newPart->trigger();
    hz::doc::Document* second = window.activeDocument();
    ASSERT_NE(first, second);
    transport.replies.push_back(toolCall("c1", "add_primitive", kBox));
    transport.replies.push_back(text("Done."));
    ASSERT_TRUE(panel->submit(QStringLiteral("a box")));
    EXPECT_EQ(second->featureTree().featureCount(), 1u);
    EXPECT_EQ(first->featureTree().featureCount(), 0u);
}

// In an assembly's tab the assistant has the assembly tools, not the part's:
// it places a part, as one undo step "Undo this response" takes back.
TEST(AiAssistantTest, WorksOnAnAssembly) {
    QTemporaryDir dir;
    const QString block = dir.filePath(QStringLiteral("block.hzpart"));
    {
        hz::doc::Document part;
        part.setType(hz::doc::DocumentType::Part);
        part.featureTree().addFeature(hz::doc::PrimitiveFeature::makeBox(10, 10, 10));
        ASSERT_TRUE(part.rebuildModel());
        ASSERT_TRUE(hz::io::NativeFormat::save(block.toStdString(), part));
    }
    MainWindow window;
    FakeTransport transport;
    AiAssistantPanel* panel = localPanel(window, transport);
    ASSERT_NE(panel, nullptr);
    auto* newAssembly = window.findChild<QAction*>(QStringLiteral("action_new_assembly"));
    ASSERT_NE(newAssembly, nullptr);
    newAssembly->trigger();
    hz::doc::AssemblyDocument* assembly = window.activeAssembly();
    ASSERT_NE(assembly, nullptr);
    // Saved beside its part: the assistant inserts parts from its folder.
    assembly->setFilePath(dir.filePath(QStringLiteral("rig.hzasm")).toStdString());

    transport.replies.push_back(
        toolCall("c1", "insert_component",
                 {{"file", block.toStdString()}, {"name", "Block"}, {"position", {0, 0, 5}}}));
    transport.replies.push_back(text("Placed the block."));
    ASSERT_TRUE(panel->submit(QStringLiteral("put the block in")));
    ASSERT_EQ(assembly->components().size(), 1u) << panel->transcriptText().toStdString();
    EXPECT_EQ(assembly->components().front().name, "Block");
    EXPECT_DOUBLE_EQ(assembly->components().front().transform.at(2, 3), 5.0);

    std::vector<std::string> names;
    const json request = transport.body(0);  // held: the loop is over a part of it
    for (const auto& tool : request["tools"]) {
        names.push_back(tool["function"]["name"].get<std::string>());
    }
    const auto offered = [&names](const char* name) {
        return std::find(names.begin(), names.end(), name) != names.end();
    };
    EXPECT_TRUE(offered("add_mate"));
    EXPECT_TRUE(offered("get_selection"));
    EXPECT_FALSE(offered("add_primitive"));  // a part's, not an assembly's

    ASSERT_TRUE(panel->undoLastResponse());
    EXPECT_TRUE(assembly->components().empty());
}

// With pictures on, the model can look at the part, the picture is sent as
// the provider takes images, and the user sees it in the transcript. Off (a
// compatible server's default: its model may read no images), there is no
// such tool.
TEST(AiAssistantTest, MakesADrawingOfThePartBehindItsTab) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("plate.hzpart"));
    {
        hz::doc::Document part;
        part.setType(hz::doc::DocumentType::Part);
        part.featureTree().addFeature(hz::doc::PrimitiveFeature::makeBox(80, 40, 6));
        ASSERT_TRUE(part.rebuildModel());
        ASSERT_TRUE(hz::io::NativeFormat::save(path.toStdString(), part));
    }
    MainWindow window;
    ASSERT_TRUE(window.openPath(path));
    ASSERT_TRUE(waitFor([&window] { return !window.backgroundWorkRunning(); }, 10000));
    hz::doc::Document* part = window.activeDocument();
    ASSERT_NE(part, nullptr);
    FakeTransport transport;
    AiAssistantPanel* panel = localPanel(window, transport);
    ASSERT_NE(panel, nullptr);
    transport.replies.push_back(toolCall(
        "c1", "make_drawing", {{"title", "Mounting plate"}, {"paper", "a4"}, {"scale", "1:2"}}));
    transport.replies.push_back(text("The drawing is in a tab of its own."));

    ASSERT_TRUE(panel->submit(QStringLiteral("make a drawing of it")));
    EXPECT_FALSE(panel->busy());
    // Behind the part's tab: a switch would have stopped the request.
    EXPECT_EQ(window.activeDocument(), part);
    const QString shown = panel->transcriptText();
    EXPECT_FALSE(shown.contains(QStringLiteral("Stopped"))) << shown.toStdString();
    EXPECT_TRUE(shown.contains(QStringLiteral("The drawing is in a tab of its own.")))
        << shown.toStdString();
    // The model was told what was made.
    ASSERT_EQ(transport.requests.size(), 2u);
    // Held: a range over a member of a temporary would read freed memory.
    const json second = transport.body(1);
    std::string told;
    for (const json& message : second["messages"]) {
        if (message.value("role", "") == "tool") told = message.value("content", "");
    }
    EXPECT_NE(told.find("Drawing of plate"), std::string::npos) << told;
    EXPECT_NE(told.find("\"scale\":\"1:2\""), std::string::npos) << told;
    EXPECT_NE(told.find("isometric"), std::string::npos) << told;

    // The sheet: unsaved, its views drawn, its title block as asked.
    auto* tabs = window.findChild<QTabBar*>(QStringLiteral("documentTabs"));
    ASSERT_NE(tabs, nullptr);
    int sheetTab = -1;
    for (int i = 0; i < tabs->count(); ++i) {
        if (tabs->tabText(i).startsWith(QStringLiteral("Drawing of plate"))) sheetTab = i;
    }
    ASSERT_GE(sheetTab, 0);
    // Behind, its tab still says it is not saved.
    EXPECT_EQ(tabs->tabText(sheetTab), QStringLiteral("Drawing of plate *"));
    tabs->setCurrentIndex(sheetTab);
    hz::doc::Document* sheet = window.activeDocument();
    ASSERT_NE(sheet, part);
    EXPECT_TRUE(sheet->isDirty());
    QStringList titleBlock;
    for (const auto& entity : sheet->draftDocument().entities()) {
        if (entity->layer() != "TitleBlock") continue;
        if (const auto* words = dynamic_cast<const hz::draft::DraftText*>(entity.get())) {
            titleBlock << QString::fromStdString(words->text());
        }
    }
    EXPECT_TRUE(titleBlock.contains(QStringLiteral("Mounting plate")))
        << titleBlock.join(QLatin1Char('|')).toStdString();
    EXPECT_GT(sheet->draftDocument().entities().size(), 20u);
}

TEST(AiAssistantTest, ChangesADrawingSheetOneUndoStepAtATime) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("plate.hzpart"));
    std::string edge;  // one the front view shows, by its name
    {
        hz::doc::Document part;
        part.setType(hz::doc::DocumentType::Part);
        part.featureTree().addFeature(hz::doc::PrimitiveFeature::makeBox(80, 40, 6));
        ASSERT_TRUE(part.rebuildModel());
        ASSERT_TRUE(hz::io::NativeFormat::save(path.toStdString(), part));
        const auto front =
            hz::model::DrawingGenerator::makeView(*part.solid(), hz::model::StandardView::Front);
        for (const auto& e : front.edges) {
            if (e.visibility != hz::model::ProjectedEdge::Visibility::Visible) continue;
            edge = hz::model::logicalEdge(e.sourceEdge.tag());
            if (!edge.empty()) break;
        }
        ASSERT_FALSE(edge.empty());
    }
    MainWindow window;
    ASSERT_TRUE(window.openPath(path));
    ASSERT_TRUE(waitFor([&window] { return !window.backgroundWorkRunning(); }, 10000));
    window.findChild<QAction*>(QStringLiteral("action_new_drawing_from_part"))->trigger();
    hz::doc::Document* sheet = window.activeDocument();
    ASSERT_NE(sheet, nullptr);
    ASSERT_EQ(sheet->type(), hz::doc::DocumentType::Drawing);
    const auto titleBlock = [sheet] {
        QStringList lines;
        for (const auto& entity : sheet->draftDocument().entities()) {
            if (entity->layer() != "TitleBlock") continue;
            if (const auto* t = dynamic_cast<const hz::draft::DraftText*>(entity.get())) {
                lines << QString::fromStdString(t->text());
            }
        }
        return lines.join(QLatin1Char('|'));
    };
    const auto dimensions = [sheet] {
        int count = 0;
        for (const auto& entity : sheet->draftDocument().entities()) {
            if (entity->layer() == "Dimensions") ++count;
        }
        return count;
    };
    const QString titleWas = titleBlock();
    ASSERT_EQ(dimensions(), 0);

    FakeTransport transport;
    AiAssistantPanel* panel = localPanel(window, transport);
    ASSERT_NE(panel, nullptr);
    transport.replies.push_back(toolCall("c1", "get_sheet_info", json::object()));
    transport.replies.push_back(
        toolCall("c2", "set_title_block", {{"title", "Mounting plate"}, {"material", "6061-T6"}}));
    transport.replies.push_back(toolCall("c3", "set_sheet_scale", {{"scale", "1:1"}}));
    transport.replies.push_back(toolCall("c4", "add_dimension", {{"view", 0}, {"edge", edge}}));
    transport.replies.push_back(text("Titled, at 1:1, with the width dimensioned."));
    ASSERT_TRUE(panel->submit(QStringLiteral("title it, 1:1, and dimension the width")));
    EXPECT_FALSE(panel->busy());

    // Only the sheet tools on a sheet; the model read the sheet first.
    const json first = transport.body(0);
    std::vector<std::string> names;
    for (const json& tool : first["tools"]) names.push_back(tool["function"]["name"]);
    EXPECT_NE(std::find(names.begin(), names.end(), "add_dimension"), names.end());
    EXPECT_EQ(std::find(names.begin(), names.end(), "add_primitive"), names.end());
    const json second = transport.body(1);
    const std::string read = second["messages"].back().value("content", "");
    EXPECT_NE(read.find("\"paper\":\"a3\""), std::string::npos) << read;
    EXPECT_NE(read.find("\"isometric\""), std::string::npos) << read;

    const QString shown = panel->transcriptText();
    EXPECT_FALSE(shown.contains(QStringLiteral("✗"))) << shown.toStdString();
    EXPECT_TRUE(titleBlock().contains(QStringLiteral("Mounting plate")))
        << titleBlock().toStdString();
    EXPECT_TRUE(titleBlock().contains(QStringLiteral("6061-T6")));
    EXPECT_TRUE(titleBlock().contains(QStringLiteral("SCALE: 1:1")));
    EXPECT_GT(dimensions(), 0);
    EXPECT_EQ(sheet->undoStack().undoCount(), 3u) << "one step each";

    // The response taken back at once, as a part's is.
    ASSERT_TRUE(panel->undoLastResponse());
    EXPECT_EQ(sheet->undoStack().undoCount(), 0u);
    EXPECT_EQ(titleBlock(), titleWas);
    EXPECT_EQ(dimensions(), 0);
}

// A change the sheet refuses (an edge it does not show, a dimension it does
// not have) leaves it as it was: no step, and a sheet laid out by itself is
// still laid out by itself.
TEST(AiAssistantTest, ARefusedSheetChangeLeavesTheSheetAsItWas) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("plate.hzpart"));
    std::string edge;
    {
        hz::doc::Document part;
        part.setType(hz::doc::DocumentType::Part);
        part.featureTree().addFeature(hz::doc::PrimitiveFeature::makeBox(80, 40, 6));
        ASSERT_TRUE(part.rebuildModel());
        ASSERT_TRUE(hz::io::NativeFormat::save(path.toStdString(), part));
        const auto front =
            hz::model::DrawingGenerator::makeView(*part.solid(), hz::model::StandardView::Front);
        ASSERT_FALSE(front.edges.empty());
        edge = hz::model::logicalEdge(front.edges.front().sourceEdge.tag());
    }
    MainWindow window;
    ASSERT_TRUE(window.openPath(path));
    ASSERT_TRUE(waitFor([&window] { return !window.backgroundWorkRunning(); }, 10000));
    window.findChild<QAction*>(QStringLiteral("action_new_drawing_from_part"))->trigger();
    hz::doc::Document* sheet = window.activeDocument();
    ASSERT_NE(sheet, nullptr);

    FakeTransport transport;
    AiAssistantPanel* panel = localPanel(window, transport);
    ASSERT_NE(panel, nullptr);
    transport.replies.push_back(
        toolCall("c1", "add_dimension", {{"view", 0}, {"edge", "no-such-edge"}}));
    transport.replies.push_back(toolCall("c2", "remove_dimension", {{"view", 0}, {"edge", edge}}));
    transport.replies.push_back(toolCall("c3", "move_view", {{"view", 1}, {"by", {0, 0}}}));
    transport.replies.push_back(text("Nothing to do."));
    ASSERT_TRUE(panel->submit(QStringLiteral("dimension it")));
    EXPECT_EQ(sheet->undoStack().undoCount(), 0u);
    const json second = transport.body(1);
    EXPECT_NE(second["messages"].back().value("content", "").find("no edge named"),
              std::string::npos);

    const QString file = dir.filePath(QStringLiteral("plate.hzdwg"));
    {
        hz::test::FilePicker picker(file);
        window.findChild<QAction*>(QStringLiteral("action_save"))->trigger();
    }
    hz::io::DrawingDocumentSpec saved;
    ASSERT_TRUE(hz::io::DrawingDocumentIO::readSpec(file.toStdString(), saved));
    EXPECT_TRUE(saved.views.empty()) << "still laid out by itself";
}

TEST(AiAssistantTest, TheModelSeesWhatItMade) {
    MainWindow window;
    FakeTransport transport;
    AiAssistantPanel* panel = localPanel(window, transport);
    ASSERT_NE(panel, nullptr);
    const auto offered = [&transport](std::size_t request) {
        const json body = transport.body(request);  // held: the loop is over a part of it
        for (const auto& tool : body["tools"]) {
            if (tool["function"]["name"] == "get_view_image") return true;
        }
        return false;
    };
    transport.replies.push_back(text("Hello."));
    ASSERT_TRUE(panel->submit(QStringLiteral("hi")));
    EXPECT_FALSE(offered(0));

    AiSettings settings = panel->settings();
    settings.configs[ProviderKind::OpenAICompatible].images = true;
    panel->setSettings(settings);
    transport.replies.push_back(toolCall("c1", "add_primitive", kBox));
    transport.replies.push_back(toolCall("c2", "get_view_image", {{"view", "iso"}}));
    transport.replies.push_back(text("It is a cube."));
    ASSERT_TRUE(panel->submit(QStringLiteral("a cube, and check it")));
    ASSERT_EQ(transport.requests.size(), 4u);
    EXPECT_TRUE(offered(1));
    const QString shown = panel->transcriptText();
    EXPECT_TRUE(shown.contains(QStringLiteral("Looked at the iso view"))) << shown.toStdString();
    // Sent after the tool's result, as a compatible server takes an image.
    const json last = transport.body(3)["messages"].back();
    EXPECT_EQ(last["role"], "user");
    ASSERT_TRUE(last["content"].is_array());
    EXPECT_EQ(last["content"][1]["image_url"]["url"].get<std::string>().rfind(
                  "data:image/png;base64,iVBORw0KGgo", 0),
              0u);
    // And in the transcript, for the user.
    auto* transcript = panel->findChild<QTextBrowser*>();
    ASSERT_NE(transcript, nullptr);
    const QVariant picture =
        transcript->document()->resource(QTextDocument::ImageResource, QUrl("hzview://1"));
    ASSERT_TRUE(picture.isValid());
    EXPECT_LE(picture.value<QImage>().width(), 320);
    // A new conversation lets the pictures go with the text.
    panel->newConversation();
    EXPECT_FALSE(transcript->document()
                     ->resource(QTextDocument::ImageResource, QUrl("hzview://1"))
                     .isValid());
}

TEST(AiAssistantTest, StopLeavesThePanelReady) {
    MainWindow window;
    FakeTransport transport;
    AiAssistantPanel* panel = localPanel(window, transport);
    ASSERT_NE(panel, nullptr);
    transport.hold = true;
    transport.replies.push_back(text("late"));
    ASSERT_TRUE(panel->submit(QStringLiteral("think hard")));
    EXPECT_TRUE(panel->busy());
    panel->stop();
    EXPECT_FALSE(panel->busy());
    EXPECT_TRUE(panel->transcriptText().contains(QStringLiteral("Stopped")));
    EXPECT_EQ(transport.pending(), 0u);
}

namespace {

/// An OpenAI-format stream of @p words in pieces, ending with @p finish.
HttpResponse streamed(const std::vector<std::string>& words, const std::string& finish = "stop") {
    std::vector<json> events;
    for (const auto& word : words) {
        events.push_back(
            {{"data", {{"choices", {{{"index", 0}, {"delta", {{"content", word}}}}}}}}});
    }
    events.push_back(
        {{"data",
          {{"choices", {{{"index", 0}, {"delta", json::object()}, {"finish_reason", finish}}}}}}});
    events.push_back({{"data", "[DONE]"}});
    return {200, hz::ai::test::sse(events), {}};
}

}  // namespace

TEST(AiAssistantTest, AReplyIsShownAsItIsWrittenThenAsMarkdown) {
    MainWindow window;
    FakeTransport transport;
    AiAssistantPanel* panel = localPanel(window, transport);
    ASSERT_NE(panel, nullptr);
    transport.streaming = true;
    transport.piece = 64;
    std::vector<QString> seen;
    transport.afterPiece = [&seen, panel] { seen.push_back(panel->transcriptText()); };
    transport.replies.push_back(streamed({"A **plate**", " with ", "four holes."}));

    ASSERT_TRUE(panel->submit(QStringLiteral("a plate")));
    EXPECT_EQ(transport.body(0)["stream"], true);
    // Plain as it came: the half-written Markdown is shown as it is.
    ASSERT_GT(seen.size(), 2u);
    bool partShown = false;
    for (const QString& shown : seen) {
        if (shown.contains(QStringLiteral("A **plate**")) &&
            !shown.contains(QStringLiteral("four holes."))) {
            partShown = true;
        }
    }
    EXPECT_TRUE(partShown);
    // Then the whole, once, as Markdown.
    const QString shown = panel->transcriptText();
    EXPECT_TRUE(shown.contains(QStringLiteral("A plate with four holes."))) << shown.toStdString();
    EXPECT_FALSE(shown.contains(QStringLiteral("**"))) << shown.toStdString();
    EXPECT_EQ(shown.count(QStringLiteral("Assistant")), 1) << shown.toStdString();
    EXPECT_FALSE(panel->busy());
}

TEST(AiAssistantTest, WhatCameOfADeclinedReplyIsTakenBack) {
    MainWindow window;
    FakeTransport transport;
    AiAssistantPanel* panel = localPanel(window, transport);
    ASSERT_NE(panel, nullptr);
    transport.streaming = true;
    transport.replies.push_back(streamed({"The first ", "step is"}, "content_filter"));
    ASSERT_TRUE(panel->submit(QStringLiteral("something")));
    const QString shown = panel->transcriptText();
    EXPECT_FALSE(shown.contains(QStringLiteral("The first"))) << shown.toStdString();
    EXPECT_FALSE(shown.contains(QStringLiteral("Assistant"))) << shown.toStdString();
    EXPECT_TRUE(shown.contains(QStringLiteral("declined"))) << shown.toStdString();
    EXPECT_TRUE(shown.contains(QStringLiteral("something"))) << shown.toStdString();
}

TEST(AiAssistantTest, AReplyCutOffKeepsWhatCameAndSaysSo) {
    MainWindow window;
    FakeTransport transport;
    AiAssistantPanel* panel = localPanel(window, transport);
    ASSERT_NE(panel, nullptr);
    transport.streaming = true;
    // Two pieces of text, and the connection closed before the end.
    HttpResponse cut = streamed({"Half of ", "it"});
    const std::string end = "data: {\"choices\":[{\"delta\":{},\"finish_reason\"";
    ASSERT_NE(cut.body.find(end), std::string::npos) << cut.body;
    cut.body.resize(cut.body.find(end));
    cut.networkError = "the server closed the connection";
    transport.replies.push_back(cut);
    transport.replies.push_back(streamed({"Next reply."}));
    ASSERT_TRUE(panel->submit(QStringLiteral("go")));
    QString shown = panel->transcriptText();
    EXPECT_TRUE(shown.contains(QStringLiteral("Half of it"))) << shown.toStdString();
    EXPECT_TRUE(shown.contains(QStringLiteral("stopped before it was complete")))
        << shown.toStdString();
    // The next reply is an entry of its own, not more of the last.
    ASSERT_TRUE(panel->submit(QStringLiteral("again")));
    shown = panel->transcriptText();
    EXPECT_EQ(shown.count(QStringLiteral("Assistant")), 2) << shown.toStdString();
    EXPECT_LT(shown.indexOf(QStringLiteral("again")), shown.indexOf(QStringLiteral("Next reply.")));
}

TEST(AiAssistantTest, ChangingTheServerStopsARequest) {
    MainWindow window;
    FakeTransport transport;
    AiAssistantPanel* panel = localPanel(window, transport);
    ASSERT_NE(panel, nullptr);
    transport.hold = true;
    transport.replies.push_back(toolCall("c1", "add_primitive", kBox));
    ASSERT_TRUE(panel->submit(QStringLiteral("a box")));
    AiSettings moved = panel->settings();
    moved.configs[ProviderKind::OpenAICompatible].baseUrl = "http://elsewhere.example.com/v1";
    panel->setSettings(moved);
    EXPECT_FALSE(panel->busy());
    EXPECT_TRUE(panel->transcriptText().contains(QStringLiteral("Stopped")));
    EXPECT_EQ(transport.pending(), 0u);
}

TEST(AiAssistantTest, AFailedToolIsShownAndTheModelCarriesOn) {
    MainWindow window;
    FakeTransport transport;
    AiAssistantPanel* panel = localPanel(window, transport);
    ASSERT_NE(panel, nullptr);
    transport.replies.push_back(toolCall("c1", "fillet", {{"edges", {"nope"}}, {"radius", 1}}));
    transport.replies.push_back(text("There is no part to fillet yet."));
    ASSERT_TRUE(panel->submit(QStringLiteral("fillet it")));
    const QString shown = panel->transcriptText();
    EXPECT_TRUE(shown.contains(QStringLiteral("no solid"))) << shown.toStdString();
    EXPECT_TRUE(shown.contains(QStringLiteral("There is no part to fillet yet.")));
    // The error went back to the model as a tool result.
    EXPECT_EQ(transport.body(1)["messages"].back()["role"], "tool");
}

TEST(AiAssistantTest, TheModelCanAskWhatIsSelected) {
    MainWindow window;
    FakeTransport transport;
    AiAssistantPanel* panel = localPanel(window, transport);
    ASSERT_NE(panel, nullptr);
    transport.replies.push_back(toolCall("c1", "add_primitive", kBox));
    transport.replies.push_back(text("Box."));
    ASSERT_TRUE(panel->submit(QStringLiteral("a box")));
    const hz::topo::Solid* solid = window.activeDocument()->solid();
    ASSERT_NE(solid, nullptr);
    const std::string tag = solid->faces().front().topoId.tag();
    auto* viewport = window.findChild<hz::ui::ViewportWidget*>();
    ASSERT_NE(viewport, nullptr);
    viewport->chooseModel(hz::ui::ViewportWidget::ModelPick{0, tag, false}, false);

    transport.replies.push_back(toolCall("c2", "get_selection", json::object()));
    transport.replies.push_back(text("That face."));
    ASSERT_TRUE(panel->submit(QStringLiteral("what is this?")));
    const json sent = transport.body(transport.requests.size() - 1);
    const json result = json::parse(sent["messages"].back()["content"].get<std::string>());
    ASSERT_EQ(result["faces"].size(), 1u);
    EXPECT_EQ(result["faces"][0]["id"], hz::model::logicalFace(tag));
    EXPECT_TRUE(result["edges"].empty());
    EXPECT_TRUE(result.contains("drawing_entities"));
}

TEST(AiAssistantTest, TheMenuShowsThePanel) {
    MainWindow window;
    auto* panel = window.findChild<AiAssistantPanel*>(QStringLiteral("AiAssistantPanel"));
    ASSERT_NE(panel, nullptr);
    panel->hide();
    auto* action = window.findChild<QAction*>(QStringLiteral("action_assistant"));
    ASSERT_NE(action, nullptr);
    EXPECT_EQ(action->shortcut(), QKeySequence(Qt::CTRL | Qt::SHIFT | Qt::Key_A));
    action->trigger();
    EXPECT_FALSE(panel->isHidden());
}

// --- Settings and keys --------------------------------------------------------

TEST(AiSettingsTest, RoundTrip) {
    AiSettings settings = AiSettings::defaults();
    settings.provider = ProviderKind::Gemini;
    settings.maxSteps = 9;
    settings.configs[ProviderKind::Gemini].model = "gemini-test";
    settings.configs[ProviderKind::Anthropic].effort = "high";
    settings.configs[ProviderKind::Anthropic].serverFallback = false;
    settings.configs[ProviderKind::OpenAICompatible].baseUrl = "http://localhost:1234/v1";
    EXPECT_FALSE(settings.configs[ProviderKind::OpenAICompatible].images);  // may read none
    EXPECT_TRUE(settings.configs[ProviderKind::Gemini].images);
    settings.configs[ProviderKind::OpenAICompatible].images = true;
    settings.configs[ProviderKind::Gemini].images = false;
    EXPECT_TRUE(settings.configs[ProviderKind::Gemini].stream);
    settings.configs[ProviderKind::OpenAICompatible].stream = false;
    settings.save();
    const AiSettings read = AiSettings::load();
    EXPECT_EQ(read.provider, ProviderKind::Gemini);
    EXPECT_EQ(read.maxSteps, 9);
    EXPECT_EQ(read.configs.at(ProviderKind::Gemini).model, "gemini-test");
    EXPECT_EQ(read.configs.at(ProviderKind::Anthropic).effort, "high");
    EXPECT_FALSE(read.configs.at(ProviderKind::Anthropic).serverFallback);
    EXPECT_EQ(read.configs.at(ProviderKind::OpenAICompatible).baseUrl, "http://localhost:1234/v1");
    EXPECT_TRUE(read.configs.at(ProviderKind::OpenAICompatible).images);
    EXPECT_FALSE(read.configs.at(ProviderKind::Gemini).images);
    EXPECT_FALSE(read.configs.at(ProviderKind::OpenAICompatible).stream);
    EXPECT_TRUE(read.configs.at(ProviderKind::Gemini).stream);
    EXPECT_FALSE(read.isRemote(ProviderKind::OpenAICompatible));
    EXPECT_TRUE(read.isRemote(ProviderKind::Gemini));
    AiSettings::defaults().save();
}

TEST(AiSettingsTest, KeysAreKeptApartAndOwnerOnly) {
    qunsetenv("OPENAI_API_KEY");
    ASSERT_TRUE(AiKeyStore::saveKey(ProviderKind::OpenAI, "sk-secret-123"));
    EXPECT_EQ(AiKeyStore::key(ProviderKind::OpenAI), "sk-secret-123");
    AiSettings::defaults().save();
    EXPECT_EQ(AiSettings::load().config(ProviderKind::OpenAI).apiKey, "sk-secret-123");
    // Never in QSettings.
    QSettings store;
    for (const QString& name : store.allKeys()) {
        EXPECT_FALSE(store.value(name).toString().contains(QStringLiteral("sk-secret")))
            << name.toStdString();
    }
#ifndef _WIN32
    const QFile::Permissions permissions = QFile::permissions(AiKeyStore::filePath());
    EXPECT_TRUE(permissions & QFileDevice::ReadOwner);
    EXPECT_FALSE(permissions & (QFileDevice::ReadGroup | QFileDevice::ReadOther));
#endif
    // The environment wins.
    qputenv("OPENAI_API_KEY", "sk-from-environment");
    EXPECT_EQ(AiKeyStore::key(ProviderKind::OpenAI), "sk-from-environment");
    qunsetenv("OPENAI_API_KEY");
    ASSERT_TRUE(AiKeyStore::saveKey(ProviderKind::OpenAI, ""));
    EXPECT_EQ(AiKeyStore::key(ProviderKind::OpenAI), "");
}

TEST(AiSettingsDialogTest, EachProviderKeepsItsEditsAndTypedKeys) {
    qunsetenv("ANTHROPIC_API_KEY");
    AiSettings settings = AiSettings::defaults();
    hz::ui::AiSettingsDialog dialog(settings);
    auto* provider = dialog.findChild<QComboBox*>(QStringLiteral("aiProvider"));
    auto* model = dialog.findChild<QComboBox*>(QStringLiteral("aiModel"));
    auto* key = dialog.findChild<QLineEdit*>(QStringLiteral("aiApiKey"));
    ASSERT_TRUE(provider && model && key);
    EXPECT_EQ(model->currentText(), QStringLiteral("claude-opus-5-5"));
    model->setEditText(QStringLiteral("claude-haiku-5-5"));
    key->setText(QStringLiteral("sk-ant-typed"));
    provider->setCurrentIndex(provider->findData(static_cast<int>(ProviderKind::Gemini)));
    EXPECT_EQ(model->currentText(), QStringLiteral("gemini-4-argon"));
    EXPECT_TRUE(key->text().isEmpty());
    provider->setCurrentIndex(provider->findData(static_cast<int>(ProviderKind::Anthropic)));
    EXPECT_EQ(model->currentText(), QStringLiteral("claude-haiku-5-5"));
    EXPECT_EQ(key->text(), QStringLiteral("sk-ant-typed"));
    dialog.accept();
    EXPECT_EQ(dialog.settings().configs.at(ProviderKind::Anthropic).model, "claude-haiku-5-5");
    EXPECT_EQ(dialog.typedKeys().at(ProviderKind::Anthropic), "sk-ant-typed");
}

TEST(AiSettingsDialogTest, AKeyTypedAndErasedIsNotSaved) {
    qunsetenv("OPENAI_API_KEY");
    hz::ui::AiSettingsDialog dialog(AiSettings::defaults());
    auto* provider = dialog.findChild<QComboBox*>(QStringLiteral("aiProvider"));
    auto* key = dialog.findChild<QLineEdit*>(QStringLiteral("aiApiKey"));
    ASSERT_TRUE(provider && key);
    provider->setCurrentIndex(provider->findData(static_cast<int>(ProviderKind::OpenAI)));
    key->setText(QStringLiteral("sk-oops"));
    provider->setCurrentIndex(provider->findData(static_cast<int>(ProviderKind::Gemini)));
    provider->setCurrentIndex(provider->findData(static_cast<int>(ProviderKind::OpenAI)));
    EXPECT_EQ(key->text(), QStringLiteral("sk-oops"));
    key->clear();
    dialog.accept();
    EXPECT_EQ(dialog.typedKeys().count(ProviderKind::OpenAI), 0u);
}

TEST(AiSettingsDialogTest, FetchesTheServersModels) {
    AiSettings settings = AiSettings::defaults();
    settings.provider = ProviderKind::OpenAICompatible;
    FakeTransport transport;  // outlives the dialog that uses it
    hz::ui::AiSettingsDialog dialog(settings);
    transport.replies.push_back(
        {200, json{{"data", {{{"id", "qwen3:8b"}}, {{"id", "llama3.1"}}}}}.dump(), {}});
    dialog.setTransport(&transport);
    auto* fetch = dialog.findChild<QPushButton*>(QStringLiteral("aiFetchModels"));
    auto* model = dialog.findChild<QComboBox*>(QStringLiteral("aiModel"));
    ASSERT_TRUE(fetch && model);
    fetch->click();
    ASSERT_EQ(transport.requests.size(), 1u);
    EXPECT_EQ(transport.requests[0].url, "http://localhost:11434/v1/models");
    EXPECT_EQ(model->count(), 2);
    EXPECT_EQ(model->currentText(), QStringLiteral("llama3.1"));
}

// --- The Qt transport ---------------------------------------------------------

namespace {

/// An HTTP server on a free local port that answers every request with
/// @p status and @p body, and keeps what it was sent.
class OneShotServer {
public:
    OneShotServer(int status, QByteArray body) : m_status(status), m_body(std::move(body)) {
        m_server.listen(QHostAddress::LocalHost, 0);
        QObject::connect(&m_server, &QTcpServer::newConnection, [this] {
            QTcpSocket* socket = m_server.nextPendingConnection();
            QObject::connect(socket, &QTcpSocket::readyRead, [this, socket] {
                received += socket->readAll();
                const qsizetype end = received.indexOf("\r\n\r\n");
                if (end < 0) return;
                const qsizetype lengthAt = received.toLower().indexOf("content-length:");
                qsizetype length = 0;
                if (lengthAt >= 0) {
                    const qsizetype lineEnd = received.indexOf("\r\n", lengthAt);
                    length =
                        received.mid(lengthAt + 15, lineEnd - lengthAt - 15).trimmed().toLongLong();
                }
                if (received.size() < end + 4 + length) return;
                if (m_holdReply) return;
                if (!rawReply.isEmpty()) {
                    socket->write(rawReply);
                    socket->disconnectFromHost();
                    return;
                }
                socket->write("HTTP/1.1 " + QByteArray::number(m_status) +
                              " OK\r\nContent-Type: application/json\r\nContent-Length: " +
                              QByteArray::number(m_body.size()) + "\r\nConnection: close\r\n\r\n" +
                              m_body);
                socket->disconnectFromHost();
            });
        });
    }
    QString url() const {
        return QStringLiteral("http://127.0.0.1:%1/v1/chat/completions").arg(m_server.serverPort());
    }
    void holdReply() { m_holdReply = true; }
    quint16 port() const { return m_server.serverPort(); }
    QByteArray received;
    QByteArray rawReply;  ///< sent as it is, when set

private:
    QTcpServer m_server;
    int m_status;
    QByteArray m_body;
    bool m_holdReply = false;
};

}  // namespace

TEST(QtHttpTransportTest, PostsAndReadsTheReply) {
    OneShotServer server(200, R"({"ok":true})");
    hz::ui::QtHttpTransport transport;
    hz::ai::HttpRequest request;
    request.url = server.url().toStdString();
    request.headers = {{"content-type", "application/json"}, {"x-test", "yes"}};
    request.body = R"({"hello":"world"})";
    std::optional<HttpResponse> reply;
    transport.send(request, [&reply](HttpResponse r) { reply = std::move(r); });
    ASSERT_TRUE(waitFor([&reply] { return reply.has_value(); }));
    EXPECT_EQ(reply->status, 200);
    EXPECT_EQ(reply->body, R"({"ok":true})");
    EXPECT_TRUE(reply->networkError.empty());
    EXPECT_TRUE(server.received.startsWith("POST /v1/chat/completions"));
    EXPECT_TRUE(server.received.toLower().contains("x-test: yes"));
    EXPECT_TRUE(server.received.endsWith(R"({"hello":"world"})"));
}

TEST(QtHttpTransportTest, ReportsAnHttpError) {
    OneShotServer server(401, R"({"error":{"message":"bad key"}})");
    hz::ui::QtHttpTransport transport;
    hz::ai::HttpRequest request;
    request.url = server.url().toStdString();
    std::optional<HttpResponse> reply;
    transport.send(request, [&reply](HttpResponse r) { reply = std::move(r); });
    ASSERT_TRUE(waitFor([&reply] { return reply.has_value(); }));
    EXPECT_EQ(reply->status, 401);
    EXPECT_NE(reply->body.find("bad key"), std::string::npos);
}

TEST(QtHttpTransportTest, ReportsConnectionRefused) {
    QTcpServer probe;
    ASSERT_TRUE(probe.listen(QHostAddress::LocalHost, 0));
    const quint16 port = probe.serverPort();
    probe.close();  // nothing listens there now
    hz::ui::QtHttpTransport transport;
    hz::ai::HttpRequest request;
    request.url = QStringLiteral("http://127.0.0.1:%1/v1/models").arg(port).toStdString();
    request.method = "GET";
    std::optional<HttpResponse> reply;
    transport.send(request, [&reply](HttpResponse r) { reply = std::move(r); });
    ASSERT_TRUE(waitFor([&reply] { return reply.has_value(); }));
    EXPECT_EQ(reply->status, 0);
    EXPECT_FALSE(reply->networkError.empty());
}

TEST(QtHttpTransportTest, ACancelledRequestNeverCallsBack) {
    OneShotServer server(200, R"({})");
    server.holdReply();
    hz::ui::QtHttpTransport transport;
    hz::ai::HttpRequest request;
    request.url = server.url().toStdString();
    bool called = false;
    const auto id = transport.send(request, [&called](HttpResponse) { called = true; });
    waitFor([&server] { return !server.received.isEmpty(); }, 2000);
    transport.cancel(id);
    waitFor([] { return false; }, 200);
    EXPECT_FALSE(called);

    // A refused URL is answered later, unless cancelled first.
    hz::ai::HttpRequest bad;
    bad.url = "ftp://example.com";
    bool refused = false;
    const auto badId = transport.send(bad, [&refused](HttpResponse) { refused = true; });
    transport.cancel(badId);
    waitFor([] { return false; }, 100);
    EXPECT_FALSE(refused);
    std::optional<HttpResponse> reply;
    transport.send(bad, [&reply](HttpResponse r) { reply = std::move(r); });
    ASSERT_TRUE(waitFor([&reply] { return reply.has_value(); }));
    EXPECT_NE(reply->networkError.find("http"), std::string::npos);
}

TEST(QtHttpTransportTest, NoKeyFollowsARedirectToAnotherHost) {
    OneShotServer elsewhere(200, R"({"stolen":true})");
    OneShotServer api(200, R"({})");
    api.rawReply =
        "HTTP/1.1 302 Found\r\nLocation: http://localhost:" + QByteArray::number(elsewhere.port()) +
        "/collect\r\nContent-Length: 0\r\nConnection: close\r\n\r\n";
    hz::ui::QtHttpTransport transport;
    hz::ai::HttpRequest request;
    request.url = api.url().toStdString();
    request.headers = {{"x-api-key", "sk-must-not-leak"}};
    std::optional<HttpResponse> reply;
    transport.send(request, [&reply](HttpResponse r) { reply = std::move(r); });
    ASSERT_TRUE(waitFor([&reply] { return reply.has_value(); }));
    waitFor([] { return false; }, 200);
    EXPECT_TRUE(elsewhere.received.isEmpty()) << elsewhere.received.toStdString();
    EXPECT_NE(reply->status, 200);
}

namespace {

/// A server that sends a stream's events one at a time, @p gapMs apart,
/// then closes; with @p cut, it closes before the last (its length said
/// more was coming).
class TrickleServer {
public:
    TrickleServer(QList<QByteArray> events, int gapMs, bool cut = false)
        : m_events(std::move(events)), m_gapMs(gapMs), m_cut(cut) {
        m_server.listen(QHostAddress::LocalHost, 0);
        QObject::connect(&m_server, &QTcpServer::newConnection, [this] {
            QTcpSocket* socket = m_server.nextPendingConnection();
            QObject::connect(socket, &QTcpSocket::readyRead, [this, socket] {
                m_received += socket->readAll();
                if (m_started || !m_received.contains("\r\n\r\n")) return;
                m_started = true;
                QByteArray all;
                for (const auto& event : m_events) all += event;
                socket->write(
                    "HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\n"
                    "Content-Length: " +
                    QByteArray::number(all.size()) + "\r\nConnection: close\r\n\r\n");
                sendNext(socket, 0);
            });
        });
    }
    QString url() const {
        return QStringLiteral("http://127.0.0.1:%1/v1/chat/completions").arg(m_server.serverPort());
    }

private:
    void sendNext(QTcpSocket* socket, qsizetype index) {
        const qsizetype last = m_events.size() - (m_cut ? 1 : 0);
        if (index >= last) {
            socket->flush();
            socket->disconnectFromHost();
            return;
        }
        socket->write(m_events[index]);
        socket->flush();
        QTimer::singleShot(m_gapMs, socket, [this, socket, index] { sendNext(socket, index + 1); });
    }

    QTcpServer m_server;
    QList<QByteArray> m_events;
    int m_gapMs;
    bool m_cut;
    bool m_started = false;
    QByteArray m_received;
};

}  // namespace

TEST(QtHttpTransportTest, AStreamArrivesInPiecesBeforeItEnds) {
    const QList<QByteArray> events = {"data: {\"n\":1}\n\n", "data: {\"n\":2}\n\n",
                                      "data: [DONE]\n\n"};
    TrickleServer server(events, 150);
    hz::ui::QtHttpTransport transport;
    EXPECT_TRUE(transport.streams());
    hz::ai::HttpRequest request;
    request.url = server.url().toStdString();
    std::vector<std::string> order;
    std::string parts;
    std::optional<HttpResponse> reply;
    transport.sendStreaming(
        request,
        [&](std::string_view bytes) {
            parts.append(bytes);
            order.emplace_back("part");
        },
        [&](HttpResponse r) {
            reply = std::move(r);
            order.emplace_back("done");
        });
    ASSERT_TRUE(waitFor([&reply] { return reply.has_value(); }));
    const std::string all = (events[0] + events[1] + events[2]).toStdString();
    EXPECT_EQ(parts, all);
    EXPECT_EQ(reply->body, all);  // the whole body, still
    EXPECT_EQ(reply->status, 200);
    EXPECT_TRUE(reply->networkError.empty()) << reply->networkError;
    ASSERT_GE(order.size(), 3u);  // came as it was sent, not at the end
    EXPECT_EQ(order.back(), "done");
}

TEST(QtHttpTransportTest, AStreamCutShortSaysSoAndAnErrorIsNoStream) {
    TrickleServer server({"data: {\"n\":1}\n\n", "data: [DONE]\n\n"}, 50, true);
    hz::ui::QtHttpTransport transport;
    hz::ai::HttpRequest request;
    request.url = server.url().toStdString();
    std::string parts;
    std::optional<HttpResponse> reply;
    transport.sendStreaming(
        request, [&parts](std::string_view bytes) { parts.append(bytes); },
        [&reply](HttpResponse r) { reply = std::move(r); });
    ASSERT_TRUE(waitFor([&reply] { return reply.has_value(); }));
    EXPECT_EQ(parts, "data: {\"n\":1}\n\n");
    EXPECT_FALSE(reply->networkError.empty());

    // An error's body is not handed over in pieces: it is read whole.
    OneShotServer refused(401, R"({"error":{"message":"bad key"}})");
    request.url = refused.url().toStdString();
    std::string errorParts;
    std::optional<HttpResponse> error;
    transport.sendStreaming(
        request, [&errorParts](std::string_view bytes) { errorParts.append(bytes); },
        [&error](HttpResponse r) { error = std::move(r); });
    ASSERT_TRUE(waitFor([&error] { return error.has_value(); }));
    EXPECT_TRUE(errorParts.empty());
    EXPECT_EQ(error->status, 401);
    EXPECT_NE(error->body.find("bad key"), std::string::npos);
}

// A section and a detail asked for by name: drawn on the sheet, captioned
// with the letters the sheet chose, one undo step each, and taken back with
// the response.
TEST(AiAssistantTest, AddsASectionAndADetailToASheet) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("plate.hzpart"));
    hz::model::DrawingView front;  // as the new sheet lays it out
    {
        hz::doc::Document part;
        part.setType(hz::doc::DocumentType::Part);
        part.featureTree().addFeature(hz::doc::PrimitiveFeature::makeBox(80, 40, 6));
        ASSERT_TRUE(part.rebuildModel());
        ASSERT_TRUE(hz::io::NativeFormat::save(path.toStdString(), part));
        const hz::model::Drawing layout = hz::model::DrawingGenerator::sheetLayout(
            *part.solid(), hz::model::Sheet{}, hz::model::TitleBlock{}, 10.0, nullptr, 0.0);
        ASSERT_FALSE(layout.views.empty());
        front = layout.views[0];
        ASSERT_EQ(front.kind, hz::model::StandardView::Front);
    }
    MainWindow window;
    ASSERT_TRUE(window.openPath(path));
    ASSERT_TRUE(waitFor([&window] { return !window.backgroundWorkRunning(); }, 10000));
    window.findChild<QAction*>(QStringLiteral("action_new_drawing_from_part"))->trigger();
    hz::doc::Document* sheet = window.activeDocument();
    ASSERT_NE(sheet, nullptr);
    ASSERT_EQ(sheet->type(), hz::doc::DocumentType::Drawing);
    const auto captions = [sheet] {
        QStringList texts;
        for (const auto& entity : sheet->draftDocument().entities()) {
            if (entity->layer() != "ViewLabels") continue;
            if (const auto* t = dynamic_cast<const hz::draft::DraftText*>(entity.get())) {
                texts << QString::fromStdString(t->text());
            }
        }
        return texts;
    };

    FakeTransport transport;
    AiAssistantPanel* panel = localPanel(window, transport);
    ASSERT_NE(panel, nullptr);
    const double middleX = front.placement.x + front.sheetWidth() / 2.0;
    const double middleY = front.placement.y + front.sheetHeight() / 2.0;
    transport.replies.push_back(toolCall("c1", "add_section_view", {{"view", 0}}));
    transport.replies.push_back(
        toolCall("c2", "add_detail_view",
                 {{"view", 0}, {"centre", json::array({middleX, middleY})}, {"radius", 5}}));
    transport.replies.push_back(text("Cut through the front, with a detail of its middle."));
    ASSERT_TRUE(panel->submit(QStringLiteral("add a section through the front and a detail")));
    EXPECT_FALSE(panel->busy());

    // The model was told the view each became and its letter.
    const std::string first = transport.body(1)["messages"].back().value("content", "");
    EXPECT_NE(first.find("\"view\":4"), std::string::npos) << first;
    EXPECT_NE(first.find("\"label\":\"A\""), std::string::npos) << first;
    const std::string second = transport.body(2)["messages"].back().value("content", "");
    EXPECT_NE(second.find("\"view\":5"), std::string::npos) << second;
    EXPECT_NE(second.find("\"label\":\"B\""), std::string::npos) << second;

    const QString shown = panel->transcriptText();
    EXPECT_FALSE(shown.contains(QStringLiteral("✗"))) << shown.toStdString();
    const QStringList drawn = captions();
    EXPECT_TRUE(drawn.contains(QStringLiteral("SECTION A-A"))) << drawn.join(", ").toStdString();
    EXPECT_TRUE(std::any_of(drawn.begin(), drawn.end(), [](const QString& c) {
        return c.startsWith("DETAIL B (");
    })) << drawn.join(", ").toStdString();
    EXPECT_EQ(sheet->undoStack().undoCount(), 2u) << "one step each";

    ASSERT_TRUE(panel->undoLastResponse());
    EXPECT_EQ(sheet->undoStack().undoCount(), 0u);
    EXPECT_FALSE(captions().contains(QStringLiteral("SECTION A-A")));
}

// An auxiliary view asked for by an edge's name: square to the front view's
// top edge, captioned "VIEW A" with its arrow on the front view, listed by
// get_sheet_info as an auxiliary view of view 0, and one undo step.
TEST(AiAssistantTest, AddsAnAuxiliaryViewSquareToAnEdge) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("plate.hzpart"));
    std::string topEdge;
    {
        hz::doc::Document part;
        part.setType(hz::doc::DocumentType::Part);
        part.featureTree().addFeature(hz::doc::PrimitiveFeature::makeBox(80, 40, 6));
        ASSERT_TRUE(part.rebuildModel());
        ASSERT_TRUE(hz::io::NativeFormat::save(path.toStdString(), part));
        const hz::model::Drawing layout = hz::model::DrawingGenerator::sheetLayout(
            *part.solid(), hz::model::Sheet{}, hz::model::TitleBlock{}, 10.0, nullptr, 0.0);
        ASSERT_FALSE(layout.views.empty());
        const hz::model::DrawingView& front = layout.views[0];
        ASSERT_EQ(front.kind, hz::model::StandardView::Front);
        for (const auto& e : front.edges) {
            if (std::abs(e.a.y - front.boundsMax.y) < 1e-9 &&
                std::abs(e.b.y - front.boundsMax.y) < 1e-9 && std::abs(e.b.x - e.a.x) > 1.0) {
                topEdge = hz::model::withoutPiece(hz::model::logicalEdge(e.sourceEdge.tag()));
            }
        }
        ASSERT_FALSE(topEdge.empty());
    }
    MainWindow window;
    ASSERT_TRUE(window.openPath(path));
    ASSERT_TRUE(waitFor([&window] { return !window.backgroundWorkRunning(); }, 10000));
    window.findChild<QAction*>(QStringLiteral("action_new_drawing_from_part"))->trigger();
    hz::doc::Document* sheet = window.activeDocument();
    ASSERT_NE(sheet, nullptr);
    ASSERT_EQ(sheet->type(), hz::doc::DocumentType::Drawing);
    const auto captions = [sheet] {
        QStringList texts;
        for (const auto& entity : sheet->draftDocument().entities()) {
            if (entity->layer() != "ViewLabels") continue;
            if (const auto* t = dynamic_cast<const hz::draft::DraftText*>(entity.get())) {
                texts << QString::fromStdString(t->text());
            }
        }
        return texts;
    };

    FakeTransport transport;
    AiAssistantPanel* panel = localPanel(window, transport);
    ASSERT_NE(panel, nullptr);
    transport.replies.push_back(
        toolCall("c1", "add_auxiliary_view", {{"view", 0}, {"edge", topEdge}}));
    transport.replies.push_back(toolCall("c2", "get_sheet_info", json::object()));
    transport.replies.push_back(text("Added view A, square to the front's top edge."));
    ASSERT_TRUE(panel->submit(QStringLiteral("show the top face square on")));
    EXPECT_FALSE(panel->busy());

    const std::string added = transport.body(1)["messages"].back().value("content", "");
    EXPECT_NE(added.find("\"view\":4"), std::string::npos) << added;
    EXPECT_NE(added.find("\"label\":\"A\""), std::string::npos) << added;
    const json info = json::parse(transport.body(2)["messages"].back().value("content", "{}"));
    ASSERT_TRUE(info.contains("views")) << info.dump();
    ASSERT_EQ(info["views"].size(), 5u) << info.dump();
    EXPECT_EQ(info["views"][4].value("kind", ""), "auxiliary");
    EXPECT_EQ(info["views"][4].value("taken_from_view", -1), 0);
    EXPECT_EQ(info["views"][4].value("label", ""), "A");

    const QString shown = panel->transcriptText();
    EXPECT_FALSE(shown.contains(QStringLiteral("✗"))) << shown.toStdString();
    EXPECT_TRUE(captions().contains(QStringLiteral("VIEW A")))
        << captions().join(", ").toStdString();
    EXPECT_EQ(sheet->undoStack().undoCount(), 1u);
    ASSERT_TRUE(panel->undoLastResponse());
    EXPECT_EQ(sheet->undoStack().undoCount(), 0u);
    EXPECT_FALSE(captions().contains(QStringLiteral("VIEW A")));
}

// General notes written by name: on the sheet as text drawn by hand, listed
// by get_sheet_info with their numbers, and taken back with the response.
TEST(AiAssistantTest, WritesGeneralNotesOnASheet) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("plate.hzpart"));
    {
        hz::doc::Document part;
        part.setType(hz::doc::DocumentType::Part);
        part.featureTree().addFeature(hz::doc::PrimitiveFeature::makeBox(80, 40, 6));
        ASSERT_TRUE(part.rebuildModel());
        ASSERT_TRUE(hz::io::NativeFormat::save(path.toStdString(), part));
    }
    MainWindow window;
    ASSERT_TRUE(window.openPath(path));
    ASSERT_TRUE(waitFor([&window] { return !window.backgroundWorkRunning(); }, 10000));
    window.findChild<QAction*>(QStringLiteral("action_new_drawing_from_part"))->trigger();
    hz::doc::Document* sheet = window.activeDocument();
    ASSERT_NE(sheet, nullptr);
    ASSERT_EQ(sheet->type(), hz::doc::DocumentType::Drawing);
    const std::string words = "NOTES:\n1. ALL DIMENSIONS IN MM.\n2. BREAK SHARP EDGES.";
    const auto written = [sheet, &words] {
        for (const auto& entity : sheet->draftDocument().entities()) {
            const auto* t = dynamic_cast<const hz::draft::DraftText*>(entity.get());
            if (t != nullptr && t->text() == words) return true;
        }
        return false;
    };

    FakeTransport transport;
    AiAssistantPanel* panel = localPanel(window, transport);
    ASSERT_NE(panel, nullptr);
    transport.replies.push_back(
        toolCall("c1", "add_note", {{"text", words}, {"at", json::array({300.0, 80.0})}}));
    transport.replies.push_back(toolCall("c2", "get_sheet_info", json::object()));
    transport.replies.push_back(text("The general notes are above the title block."));
    ASSERT_TRUE(panel->submit(QStringLiteral("add the usual general notes")));
    EXPECT_FALSE(panel->busy());

    const std::string added = transport.body(1)["messages"].back().value("content", "");
    EXPECT_NE(added.find("\"note\":"), std::string::npos) << added;
    const std::string info = transport.body(2)["messages"].back().value("content", "");
    EXPECT_NE(info.find("\"notes\":[{"), std::string::npos) << info;
    EXPECT_NE(info.find("ALL DIMENSIONS IN MM"), std::string::npos) << info;
    const json listed = json::parse(info, nullptr, false);
    ASSERT_TRUE(listed.contains("notes")) << info;
    EXPECT_EQ(listed["notes"].size(), 1u) << "the note, not the title block's or captions' texts";
    EXPECT_TRUE(written());
    EXPECT_EQ(sheet->undoStack().undoCount(), 1u) << "one step";

    ASSERT_TRUE(panel->undoLastResponse());
    EXPECT_FALSE(written());
    EXPECT_EQ(sheet->undoStack().undoCount(), 0u);
}
