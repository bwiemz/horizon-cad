// The GUI thread stays free (Phase 137): a feature added is built once, on a
// worker when builds are slow, and one that fails itself is withdrawn; a part
// opened is built on a worker; the model is tessellated once for each build.

#include <gtest/gtest.h>

#include <QAction>
#include <QCoreApplication>
#include <QElapsedTimer>
#include <QStatusBar>
#include <QTemporaryDir>
#include <memory>
#include <string>

#include "UiTestSupport.h"
#include "horizon/document/Document.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/document/Sketch.h"
#include "horizon/document/UndoStack.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/DraftRectangle.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/fileio/DxfFormat.h"
#include "horizon/fileio/NativeFormat.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/ui/MainWindow.h"
#include "horizon/ui/PendingAdds.h"

using hz::math::Vec3;
using hz::test::FormAnswers;
using hz::test::FormFiller;
using hz::test::PartWindow;
using hz::ui::MainWindow;

namespace {

void trigger(MainWindow& w, const char* name) {
    auto* action = w.findChild<QAction*>(QString::fromLatin1(name));
    ASSERT_NE(action, nullptr) << name;
    action->trigger();
}

/// A 10 mm box at @p x along X, combined with the part as @p result says
/// (the form's own choice when empty).
void box(MainWindow& w, double x = 0.0, const QString& result = QString()) {
    FormAnswers answers = FormAnswers()
                              .number(QStringLiteral("size0"), 10.0)
                              .number(QStringLiteral("size1"), 10.0)
                              .number(QStringLiteral("size2"), 10.0)
                              .number(QStringLiteral("atX"), x);
    if (!result.isEmpty()) answers.choose(QStringLiteral("bodyOperation"), result);
    FormFiller filler(QStringLiteral("Box"), std::move(answers));
    trigger(w, "action_box");
    EXPECT_TRUE(filler.seen());
}

double volume(const hz::doc::Document& doc) {
    return doc.solid() ? hz::model::MassPropertiesCalculator::compute(*doc.solid()).volume : 0.0;
}

/// Process events until @p done, for at most @p ms.
template <typename Done>
bool waitFor(Done done, int ms = 20000) {
    QElapsedTimer clock;
    clock.start();
    while (!done() && clock.elapsed() < ms) {
        QCoreApplication::processEvents(QEventLoop::AllEvents, 20);
    }
    return done();
}

}  // namespace

// A feature added is built once. It was built twice: first to try it, always
// on the GUI thread, then again to show it.
TEST(GuiThreadFreeTest, AFeatureAddedIsBuiltOnce) {
    PartWindow w;
    box(w);
    auto& doc = *w.activeDocument();
    const auto builds = doc.builds();
    box(w, 5.0);  // joins the first
    EXPECT_EQ(doc.builds(), builds + 1);
    EXPECT_EQ(doc.featureTree().featureCount(), 2u);
    EXPECT_NEAR(volume(doc), 1500.0, 1e-6);
}

// A feature that fails itself is withdrawn: the part and the undo history are
// as they were, with nothing to redo, and the reason is given.
TEST(GuiThreadFreeTest, AFeatureThatFailsItselfIsWithdrawn) {
    PartWindow w;
    box(w);
    auto& doc = *w.activeDocument();
    box(w, 100.0, QStringLiteral("Keep the intersection"));  // touches nothing
    EXPECT_EQ(doc.featureTree().featureCount(), 1u);
    EXPECT_NEAR(volume(doc), 1000.0, 1e-6) << "the part as it was";
    EXPECT_FALSE(doc.undoStack().canRedo()) << "withdrawn, not waiting to be redone";
    EXPECT_TRUE(w.statusBar()->currentMessage().contains(QStringLiteral("not added")))
        << w.statusBar()->currentMessage().toStdString();
    trigger(w, "action_undo");
    EXPECT_EQ(doc.featureTree().featureCount(), 0u) << "the first box was the step before";
}

// On a worker too: the build comes back, and the feature that fails itself
// is withdrawn then.
TEST(GuiThreadFreeTest, OnAWorkerAFeatureThatFailsItselfIsWithdrawnToo) {
    MainWindow w;
    w.setRebuildMode(MainWindow::RebuildMode::Always);
    box(w);
    ASSERT_TRUE(waitFor([&] { return !w.rebuildRunning(); }));
    auto& doc = *w.activeDocument();
    const auto builds = doc.builds();
    box(w, 100.0, QStringLiteral("Keep the intersection"));
    EXPECT_TRUE(w.rebuildRunning());
    EXPECT_EQ(doc.builds(), builds) << "nothing built here, to try it";
    EXPECT_EQ(doc.featureTree().featureCount(), 2u) << "in, while its build runs";
    ASSERT_TRUE(waitFor([&] { return !w.rebuildRunning(); }));
    EXPECT_EQ(doc.featureTree().featureCount(), 1u);
    EXPECT_NEAR(volume(doc), 1000.0, 1e-6);
    EXPECT_FALSE(doc.undoStack().canRedo());
}

// A part opened is built on a worker: how long its model takes to build is
// not known, and a large one froze the window as it opened. Asked never to,
// it is built at once.
TEST(GuiThreadFreeTest, APartOpenedIsBuiltOnAWorker) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("part.hcad"));
    {
        MainWindow w;
        box(w);
        ASSERT_TRUE(hz::io::NativeFormat::save(path.toStdString(), *w.activeDocument()));
    }

    MainWindow w;
    ASSERT_TRUE(w.openPath(path));
    EXPECT_TRUE(w.rebuildRunning());
    EXPECT_EQ(w.activeDocument()->builds(), 0u) << "not built here";
    ASSERT_TRUE(waitFor([&] { return !w.rebuildRunning(); }));
    EXPECT_NEAR(volume(*w.activeDocument()), 1000.0, 1e-6);

    MainWindow here;
    here.setRebuildMode(MainWindow::RebuildMode::Never);
    ASSERT_TRUE(here.openPath(path));
    EXPECT_FALSE(here.rebuildRunning());
    EXPECT_NEAR(volume(*here.activeDocument()), 1000.0, 1e-6);
}

// The model is tessellated once for each build: the scene is rebuilt for
// more than a new model (a sketch opened and closed), and tessellated it
// every time. (A loft, which is still made of facets: an exact part is
// drawn with its build's own mesh, and never tessellated here.)
TEST(GuiThreadFreeTest, TheModelIsTessellatedOnceForEachBuild) {
    PartWindow w;
    box(w);
    box(w, 5.0);
    EXPECT_EQ(w.tessellations(), 0u) << "an exact part";
    for (const double up : {0.0, 10.0}) {
        auto square = std::make_shared<hz::doc::Sketch>(
            hz::draft::SketchPlane(Vec3(50, 0, up), Vec3(0, 0, 1), Vec3(1, 0, 0)));
        square->addEntity(std::make_shared<hz::draft::DraftRectangle>(
            hz::math::Vec2(0, 0), hz::math::Vec2(6 - up / 5, 6 - up / 5)));
        square->setName("Section");
        w.activeDocument()->addSketch(std::move(square));
    }
    {
        FormFiller filler(QStringLiteral("Loft"),
                          FormAnswers()
                              .check(QStringLiteral("sections"), {QStringLiteral("Section")})
                              .combine(hz::doc::BodyOperation::NewBody));
        trigger(w, "action_loft");
        EXPECT_TRUE(filler.seen());
    }
    EXPECT_EQ(w.activeDocument()->exactSolid(), nullptr);
    EXPECT_EQ(w.tessellations(), 1u);
    trigger(w, "action_sketch_xy");
    trigger(w, "action_sketch_finish");
    EXPECT_EQ(w.tessellations(), 1u) << "the same model";
    box(w, 30.0);
    EXPECT_EQ(w.tessellations(), 2u) << "a new one";
}

// A large file is read on a worker (here, any: Always), and its tab comes
// when it has been read; a part's model is then built on a worker too.
TEST(GuiThreadFreeTest, ALargeFileIsReadOnAWorker) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QString part = dir.filePath(QStringLiteral("part.hcad"));
    const QString drawing = dir.filePath(QStringLiteral("plan.dxf"));
    {
        MainWindow w;
        box(w);
        ASSERT_TRUE(hz::io::NativeFormat::save(part.toStdString(), *w.activeDocument()));
        hz::doc::Document plan;
        plan.draftDocument().addEntity(
            std::make_shared<hz::draft::DraftLine>(hz::math::Vec2(0, 0), hz::math::Vec2(10, 0)));
        ASSERT_TRUE(hz::io::DxfFormat::save(drawing.toStdString(), plan));
    }

    MainWindow w;
    w.setRebuildMode(MainWindow::RebuildMode::Always);
    const auto* first = w.activeDocument();
    ASSERT_TRUE(w.openPath(part));
    EXPECT_TRUE(w.backgroundWorkRunning()) << "being read";
    EXPECT_EQ(w.activeDocument(), first) << "no tab until it is read";
    EXPECT_FALSE(w.openPath(drawing)) << "one file at a time";
    ASSERT_TRUE(waitFor([&] { return !w.backgroundWorkRunning(); }));
    ASSERT_NE(w.activeDocument(), first);
    EXPECT_NEAR(volume(*w.activeDocument()), 1000.0, 1e-6) << "read, then built";

    ASSERT_TRUE(w.openPath(drawing));
    ASSERT_TRUE(waitFor([&] { return !w.backgroundWorkRunning(); }));
    EXPECT_EQ(w.activeDocument()->draftDocument().entities().size(), 1u);
    EXPECT_EQ(QString::fromStdString(w.activeDocument()->filePath()), drawing);

    // Open again: the tab it is in is shown, not another.
    const auto* shown = w.activeDocument();
    ASSERT_TRUE(w.openPath(part));
    ASSERT_TRUE(waitFor([&] { return !w.backgroundWorkRunning(); }));
    EXPECT_NE(w.activeDocument(), shown);
    ASSERT_TRUE(w.openPath(drawing));
    EXPECT_EQ(w.activeDocument(), shown) << "already open: its tab";
}

// The pending adds are one for each document: an add in one tab while
// another's build still runs does not take the other's place. One for the
// window let it, and the other's feature, failing itself, stayed.
TEST(GuiThreadFreeTest, EachDocumentHasItsOwnPendingAdd) {
    auto a = std::make_shared<hz::doc::Document>();
    auto b = std::make_shared<hz::doc::Document>();
    hz::ui::PendingAdds pending;
    pending.put({a, nullptr, nullptr, 1, QStringLiteral("Cut")});
    pending.put({b, nullptr, nullptr, 7, QStringLiteral("Box")});
    EXPECT_EQ(pending.size(), 2u) << "b's does not take a's place";
    const auto forA = pending.take(*a);
    ASSERT_TRUE(forA.has_value());
    EXPECT_EQ(forA->verb, QStringLiteral("Cut"));
    EXPECT_FALSE(pending.take(*a).has_value()) << "taken";

    // A document's next add replaces its last, which the push settled; a
    // closed document's goes.
    pending.put({b, nullptr, nullptr, 8, QStringLiteral("Fillet")});
    EXPECT_EQ(pending.size(), 1u);
    EXPECT_EQ(pending.take(*b)->verb, QStringLiteral("Fillet"));
    pending.put({a, nullptr, nullptr, 2, QStringLiteral("Shell")});
    a.reset();
    pending.put({b, nullptr, nullptr, 9, QStringLiteral("Draft")});
    EXPECT_EQ(pending.size(), 1u) << "the closed document's went";
}

// Two tabs' adds, one failing itself on the worker: each is settled for its
// own document. (Whether the first's build returns before or after the
// second add depends on timing; the per-document bookkeeping is tested
// above.)
TEST(GuiThreadFreeTest, AddsInTwoTabsAreEachSettled) {
    MainWindow w;
    w.setRebuildMode(MainWindow::RebuildMode::Always);
    box(w);
    ASSERT_TRUE(waitFor([&] { return !w.rebuildRunning(); }));
    auto* first = w.activeDocument();
    box(w, 100.0, QStringLiteral("Keep the intersection"));  // fails itself, on the worker
    ASSERT_TRUE(w.rebuildRunning());

    for (QAction* a : w.findChildren<QAction*>()) {
        if (a->text().remove(QLatin1Char('&')) == QStringLiteral("New Part")) {
            a->trigger();
            break;
        }
    }
    ASSERT_NE(w.activeDocument(), first);
    box(w);  // the new tab's, while the first's build still runs
    ASSERT_TRUE(waitFor([&] { return !w.rebuildRunning(); }));

    EXPECT_EQ(first->featureTree().featureCount(), 1u) << "the failing one withdrawn";
    EXPECT_FALSE(first->undoStack().canRedo());
    EXPECT_EQ(w.activeDocument()->featureTree().featureCount(), 1u) << "the new tab's box kept";
}
