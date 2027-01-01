// The modelling commands that had none (Phase 133): Loft, Sweep and datums
// from the Model menu; a feature's definition edited with its angles in
// degrees and its directions chosen; rolling the part back from the tree.

#include <gtest/gtest.h>

#include <QAction>
#include <QComboBox>
#include <QCoreApplication>
#include <QFile>
#include <QListWidget>
#include <QStatusBar>
#include <QTemporaryDir>
#include <QTranslator>
#include <QTreeWidget>
#include <cmath>
#include <memory>
#include <numbers>
#include <string>
#include <utility>

#include "UiTestSupport.h"
#include "horizon/document/Document.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/document/Sketch.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftRectangle.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/fileio/DxfFormat.h"
#include "horizon/math/Constants.h"
#include "horizon/modeling/ExactBounds.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/topology/Solid.h"
#include "horizon/ui/FeatureTreePanel.h"
#include "horizon/ui/MainWindow.h"

using hz::math::Vec2;
using hz::math::Vec3;
using hz::test::FormAnswers;
using hz::test::FormFiller;
using hz::test::PartWindow;
using hz::test::ToolDriver;
using hz::ui::MainWindow;

namespace {

void trigger(QObject& owner, const char* name) {
    auto* action = owner.findChild<QAction*>(QString::fromLatin1(name));
    ASSERT_NE(action, nullptr) << name;
    action->trigger();
}

void run(MainWindow& w, const char* command, const QString& title, FormAnswers answers) {
    FormFiller filler(title, std::move(answers));
    trigger(w, command);
    EXPECT_TRUE(filler.seen()) << "no \"" << title.toStdString() << "\" form";
}

double partVolume(const hz::doc::Document& doc) {
    return doc.solid() ? hz::model::MassPropertiesCalculator::compute(*doc.solid()).volume : 0.0;
}

void rectangle(ToolDriver& drive, MainWindow& w, const Vec2& a, const Vec2& b) {
    trigger(w, "tool_rectangle");
    drive.click(a);
    drive.click(b);
}

/// Select feature row @p row in the feature tree.
void selectFeature(MainWindow& w, int row) {
    auto* tree = w.findChild<hz::ui::FeatureTreePanel*>()->findChild<QTreeWidget*>();
    tree->setCurrentItem(tree->topLevelItem(row));
}

}  // namespace

// A revolve's angle is edited in degrees; it used to be shown and typed in
// radians (a full turn was 6.2832).
TEST(PartCommandsTest, AnAngleIsEditedInDegrees) {
    PartWindow w;
    ToolDriver drive(w);
    auto& doc = *w.activeDocument();
    trigger(w, "action_sketch_xy");
    rectangle(drive, w, Vec2(10, 0), Vec2(20, 10));
    run(w, "action_revolve", QStringLiteral("Revolve"),
        FormAnswers().number(QStringLiteral("size"), 360.0));
    ASSERT_EQ(doc.featureTree().featureCount(), 1u)
        << w.statusBar()->currentMessage().toStdString();

    selectFeature(w, 0);
    FormFiller filler(QStringLiteral("Edit Revolve"),
                      FormAnswers().number(QStringLiteral("angle"), 90.0));
    trigger(*w.findChild<hz::ui::FeatureTreePanel*>(), "editFeature");
    ASSERT_TRUE(filler.seen());
    EXPECT_NEAR(filler.shown(QStringLiteral("angle")), 360.0, 1e-9) << "shown in degrees";
    EXPECT_NEAR(doc.featureTree().feature(0)->parameters().at("angle"), hz::math::kPi / 2, 1e-12);
}

// An extrusion's direction is chosen in its edit form: here, reversed.
TEST(PartCommandsTest, AnExtrusionsDirectionIsChosen) {
    PartWindow w;
    ToolDriver drive(w);
    auto& doc = *w.activeDocument();
    trigger(w, "action_sketch_xy");
    rectangle(drive, w, Vec2(0, 0), Vec2(4, 5));
    run(w, "action_extrude", QStringLiteral("Extrude"),
        FormAnswers().number(QStringLiteral("size"), 2.0));
    selectFeature(w, 0);
    FormFiller filler(QStringLiteral("Edit Extrude"),
                      FormAnswers().choose(QStringLiteral("direction"), QStringLiteral("-Z")));
    trigger(*w.findChild<hz::ui::FeatureTreePanel*>(), "editFeature");
    ASSERT_TRUE(filler.seen());
    ASSERT_NE(doc.solid(), nullptr);
    double lowest = 0.0;
    for (const auto& v : doc.solid()->vertices()) lowest = std::min(lowest, v.point.z);
    EXPECT_NEAR(lowest, -2.0, 1e-9);
    EXPECT_NEAR(partVolume(doc), 40.0, 1e-9);
}

// A datum plane 10 above XY, a sketch on it, and a loft from a square on XY
// to the smaller square on the datum: a frustum.
TEST(PartCommandsTest, ALoftJoinsSketchesOnADatumPlane) {
    PartWindow w;
    ToolDriver drive(w);
    auto& doc = *w.activeDocument();
    run(w, "action_datum_plane", QStringLiteral("Datum Plane"),
        FormAnswers().number(QStringLiteral("offset"), 10.0));
    ASSERT_EQ(doc.featureTree().featureCount(), 1u)
        << w.statusBar()->currentMessage().toStdString();

    trigger(w, "action_sketch_xy");
    rectangle(drive, w, Vec2(-2, -2), Vec2(2, 2));
    trigger(w, "action_sketch_finish");
    run(w, "action_sketch_datum", QStringLiteral("Sketch on a Datum Plane"), FormAnswers());
    ASSERT_NE(doc.editedSketch(), nullptr);
    EXPECT_NEAR(doc.editedSketch()->plane().origin().z, 10.0, 1e-9);
    rectangle(drive, w, Vec2(-1, -1), Vec2(1, 1));
    trigger(w, "action_sketch_finish");

    run(w, "action_loft", QStringLiteral("Loft"),
        FormAnswers().check(QStringLiteral("sections"), {QStringLiteral("Sketch")}));
    ASSERT_EQ(doc.featureTree().featureCount(), 2u)
        << w.statusBar()->currentMessage().toStdString();
    // A frustum of square sections 4 and 2 wide, 10 high: h/3 (A1 + A2 + sqrt(A1 A2)).
    EXPECT_NEAR(partVolume(doc), 10.0 / 3.0 * (16.0 + 4.0 + 8.0), 1e-6);
}

// Through three sketches a loft goes smoothly, or straight from each to the next as its form is
// told; it is asked that through no fewer, and its edit form changes it.
TEST(PartCommandsTest, ALoftThroughThreeSketchesIsSmoothOrStraight) {
    PartWindow w;
    auto& doc = *w.activeDocument();
    for (const double up : {0.0, 15.0, 30.0}) {
        const double half = up == 15.0 ? 10.0 : 5.0;
        auto square = std::make_shared<hz::doc::Sketch>(
            hz::draft::SketchPlane(Vec3(0, 0, up), Vec3(0, 0, 1), Vec3(1, 0, 0)));
        square->addEntity(
            std::make_shared<hz::draft::DraftRectangle>(Vec2(-half, -half), Vec2(half, half)));
        square->setName("Section");
        doc.addSketch(std::move(square));
    }
    const QStringList all{QStringLiteral("Section")};
    const double frusta = 7000.0;  // 2 * 15 / 3 * (400 + 100 + 200)

    run(w, "action_loft", QStringLiteral("Loft"),
        FormAnswers()
            .check(QStringLiteral("sections"), all)
            .choose(QStringLiteral("between"), QStringLiteral("Straight between sections")));
    ASSERT_EQ(doc.featureTree().featureCount(), 1u)
        << w.statusBar()->currentMessage().toStdString();
    EXPECT_NEAR(partVolume(doc), frusta, 1e-6);
    trigger(w, "action_undo");

    run(w, "action_loft", QStringLiteral("Loft"),
        FormAnswers().check(QStringLiteral("sections"), all));
    ASSERT_EQ(doc.featureTree().featureCount(), 1u);
    const double smooth = partVolume(doc);
    EXPECT_GT(smooth, 1.05 * frusta) << "smooth, where nothing is chosen";
    ASSERT_NE(doc.solid(), nullptr) << doc.partNote();
    EXPECT_EQ(doc.solid()->faceCount(), 6u);

    selectFeature(w, 0);
    FormFiller filler(QStringLiteral("Edit Loft"),
                      FormAnswers().choose(QStringLiteral("between"),
                                           QStringLiteral("Straight between sections")));
    trigger(*w.findChild<hz::ui::FeatureTreePanel*>(), "editFeature");
    ASSERT_TRUE(filler.seen());
    EXPECT_NEAR(partVolume(doc), frusta, 1e-6);
    EXPECT_EQ(doc.solid()->faceCount(), 10u);
    trigger(w, "action_undo");
    EXPECT_NEAR(partVolume(doc), smooth, 1e-9 * smooth);
}

// A loft may end at a point, and through one sketch must: its form asks where that is, and how the
// loft goes between, where it matters, and its edit form does too.
TEST(PartCommandsTest, ALoftEndsAtAPoint) {
    PartWindow w;
    auto& doc = *w.activeDocument();
    auto disc = std::make_shared<hz::doc::Sketch>();
    disc->addEntity(std::make_shared<hz::draft::DraftCircle>(Vec2(0, 0), 6.0));
    disc->setName("Section");
    doc.addSketch(std::move(disc));
    const QStringList section{QStringLiteral("Section")};
    const auto shown = [](const QDialog& form, const char* name) {
        const auto* field = form.findChild<QWidget*>(QString::fromLatin1(name));
        EXPECT_NE(field, nullptr) << name;
        return field != nullptr && field->isVisible();
    };

    run(w, "action_loft", QStringLiteral("Loft"),
        FormAnswers().check(QStringLiteral("sections"), section).then([&](QDialog& form) {
            EXPECT_FALSE(shown(form, "startHeight"));
            EXPECT_FALSE(shown(form, "stopHeight"));
            EXPECT_FALSE(shown(form, "between"));
        }));
    EXPECT_EQ(doc.featureTree().featureCount(), 0u);
    EXPECT_TRUE(w.statusBar()->currentMessage().contains(QStringLiteral("one and a point")))
        << w.statusBar()->currentMessage().toStdString();

    run(w, "action_loft", QStringLiteral("Loft"),
        FormAnswers()
            .check(QStringLiteral("sections"), section)
            .choose(QStringLiteral("stop"), QStringLiteral("At a sharp point"))
            .number(QStringLiteral("stopHeight"), 9.0)
            .number(QStringLiteral("stopX"), 2.0)
            .then([&](QDialog& form) {
                EXPECT_FALSE(shown(form, "startHeight"));
                EXPECT_TRUE(shown(form, "stopHeight"));
                EXPECT_TRUE(shown(form, "stopY"));
                EXPECT_FALSE(shown(form, "between")) << "through one section there is one way";
            }));
    ASSERT_EQ(doc.featureTree().featureCount(), 1u)
        << w.statusBar()->currentMessage().toStdString();
    const double pi = std::acos(-1.0);
    EXPECT_NEAR(partVolume(doc), 36.0 * pi * 3.0, 1e-6);

    selectFeature(w, 0);
    FormFiller filler(QStringLiteral("Edit Loft"),
                      FormAnswers()
                          .choose(QStringLiteral("start"), QStringLiteral("At a rounded point"))
                          .choose(QStringLiteral("stop"), QStringLiteral("At a rounded point"))
                          .number(QStringLiteral("startHeight"), 6.0)
                          .number(QStringLiteral("stopHeight"), 6.0)
                          .number(QStringLiteral("stopX"), 0.0)
                          .then([&](QDialog& form) {
                              EXPECT_TRUE(shown(form, "startHeight"));
                              EXPECT_TRUE(shown(form, "between"));
                          }));
    trigger(*w.findChild<hz::ui::FeatureTreePanel*>(), "editFeature");
    ASSERT_TRUE(filler.seen());
    EXPECT_NEAR(filler.shown(QStringLiteral("stopHeight")), 9.0, 1e-12);
    EXPECT_NEAR(partVolume(doc), 4.0 / 3.0 * pi * 216.0, 1e-6) << "a ball";
    trigger(w, "action_undo");
    EXPECT_NEAR(partVolume(doc), 36.0 * pi * 3.0, 1e-6);
}

namespace {

/// Translates all that the part's commands say into itself in guillemets, and nothing else.
class CommandsCatalog : public QTranslator {
public:
    bool isEmpty() const override { return false; }
    QString translate(const char* context, const char* sourceText, const char* /*disambiguation*/,
                      int /*n*/) const override {
        if (std::string_view(context) != "hz::ui::PartCommands") return {};
        return QStringLiteral("\u00AB%1\u00BB").arg(QString::fromLatin1(sourceText));
    }
};

}  // namespace

// The Edit form lists a feature's choices in the user's language, as the form that made it does:
// they were looked for among the window's own words, where they are not, and shown in English.
TEST(PartCommandsTest, TheEditFormsChoicesAreTranslated) {
    PartWindow w;
    auto& doc = *w.activeDocument();
    auto square = std::make_shared<hz::doc::Sketch>();
    square->addEntity(std::make_shared<hz::draft::DraftRectangle>(Vec2(0, 0), Vec2(4, 4)));
    doc.addSketch(square);
    auto loft = std::make_unique<hz::doc::LoftFeature>(
        std::vector<std::shared_ptr<hz::doc::Sketch>>{square});
    loft->setEnds({{}, hz::model::LoftPoint{3.0, {}, false}});
    doc.featureTree().addFeature(std::move(loft));
    w.findChild<hz::ui::FeatureTreePanel*>()->refresh(doc.featureTree());

    CommandsCatalog catalog;
    ASSERT_TRUE(QCoreApplication::installTranslator(&catalog));
    QStringList listed;
    selectFeature(w, 0);
    FormFiller filler(QStringLiteral("Edit Loft"), FormAnswers().then([&](QDialog& form) {
        const auto* stop = form.findChild<QComboBox*>(QStringLiteral("stop"));
        for (int i = 0; stop != nullptr && i < stop->count(); ++i) listed << stop->itemText(i);
    }));
    trigger(*w.findChild<hz::ui::FeatureTreePanel*>(), "editFeature");
    QCoreApplication::removeTranslator(&catalog);
    ASSERT_TRUE(filler.seen());
    EXPECT_EQ(listed, (QStringList{QStringLiteral("\u00ABAt the last section\u00BB"),
                                   QStringLiteral("\u00ABAt a sharp point\u00BB"),
                                   QStringLiteral("\u00ABAt a rounded point\u00BB")}));
}

// A loft is asked for the curves it goes along where a sketch is no closed outline.
TEST(PartCommandsTest, ALoftGoesAlongGuideCurves) {
    PartWindow w;
    auto& doc = *w.activeDocument();
    for (const double up : {0.0, 40.0}) {
        auto disc = std::make_shared<hz::doc::Sketch>(
            hz::draft::SketchPlane(Vec3(0, 0, up), Vec3(0, 0, 1), Vec3(1, 0, 0)));
        disc->addEntity(std::make_shared<hz::draft::DraftCircle>(Vec2(0, 0), 10.0));
        disc->setName("Section");
        doc.addSketch(std::move(disc));
    }
    const double tube = std::acos(-1.0) * 4000.0;
    const auto loft = [&](FormAnswers answers) {
        run(w, "action_loft", QStringLiteral("Loft"),
            answers.check(QStringLiteral("sections"), {QStringLiteral("Section")}));
    };
    loft(FormAnswers().then([](QDialog& form) {
        EXPECT_EQ(form.findChild<QListWidget*>(QStringLiteral("guides")), nullptr);
    }));
    ASSERT_EQ(doc.featureTree().featureCount(), 1u);
    EXPECT_NEAR(partVolume(doc), tube, 1e-6);
    trigger(w, "action_undo");

    // Two on one sketch, each out by 5 halfway.
    auto sides = std::make_shared<hz::doc::Sketch>(
        hz::draft::SketchPlane(Vec3(0, 0, 0), Vec3(0, -1, 0), Vec3(1, 0, 0)));
    const double half = std::asin(20.0 / 42.5);
    for (const double at : {0.0, std::acos(-1.0)}) {
        sides->addEntity(std::make_shared<hz::draft::DraftArc>(Vec2(at == 0.0 ? -27.5 : 27.5, 20.0),
                                                               42.5, at - half, at + half));
    }
    sides->setName("Sides");
    doc.addSketch(sides);
    loft(FormAnswers()
             .check(QStringLiteral("guides"), {QStringLiteral("Sides")})
             .then([](QDialog& form) {
                 const auto* guides = form.findChild<QListWidget*>(QStringLiteral("guides"));
                 ASSERT_NE(guides, nullptr);
                 EXPECT_EQ(guides->count(), 1) << "of what is no closed outline alone";
             }));
    ASSERT_EQ(doc.featureTree().featureCount(), 1u)
        << w.statusBar()->currentMessage().toStdString();
    const auto* made = dynamic_cast<const hz::doc::LoftFeature*>(doc.featureTree().feature(0));
    ASSERT_NE(made, nullptr);
    EXPECT_EQ(made->guides(), std::vector<std::shared_ptr<hz::doc::Sketch>>{sides});
    EXPECT_GT(partVolume(doc), 1.5 * tube);
    trigger(w, "action_undo");

    // No sketch is both.
    run(w, "action_loft", QStringLiteral("Loft"),
        FormAnswers()
            .check(QStringLiteral("sections"), {QStringLiteral("Section"), QStringLiteral("Sides")})
            .check(QStringLiteral("guides"), {QStringLiteral("Sides")}));
    EXPECT_EQ(doc.featureTree().featureCount(), 0u);
    EXPECT_TRUE(w.statusBar()->currentMessage().contains(QStringLiteral("Sides")))
        << w.statusBar()->currentMessage().toStdString();
}

// A square on XZ swept along a line on XY: a bar.
TEST(PartCommandsTest, ASweepCarriesAProfileAlongAPath) {
    PartWindow w;
    ToolDriver drive(w);
    auto& doc = *w.activeDocument();
    trigger(w, "action_sketch_xz");
    rectangle(drive, w, Vec2(-1, 0), Vec2(1, 2));
    trigger(w, "action_sketch_finish");
    trigger(w, "action_sketch_xy");
    trigger(w, "tool_line");
    drive.click(Vec2(0, 0));
    drive.click(Vec2(0, 10));
    drive.key(Qt::Key_Return);
    trigger(w, "action_sketch_finish");

    run(w, "action_sweep", QStringLiteral("Sweep"),
        FormAnswers()
            .choose(QStringLiteral("profile"), QStringLiteral("Sketch 1"))
            .choose(QStringLiteral("path"), QStringLiteral("Sketch 2")));
    ASSERT_EQ(doc.featureTree().featureCount(), 1u)
        << w.statusBar()->currentMessage().toStdString();
    EXPECT_NEAR(partVolume(doc), 2.0 * 2.0 * 10.0, 1e-6);
}

// Rolled back from the tree's menu, the later feature is left out, and undo
// brings it back.
TEST(PartCommandsTest, ThePartIsRolledBackFromTheTree) {
    PartWindow w;
    auto& doc = *w.activeDocument();
    run(w, "action_box", QStringLiteral("Box"),
        FormAnswers()
            .number(QStringLiteral("size0"), 10.0)
            .number(QStringLiteral("size1"), 10.0)
            .number(QStringLiteral("size2"), 10.0));
    run(w, "action_shell", QStringLiteral("Shell"),
        FormAnswers()
            .number(QStringLiteral("thickness"), 1.0)
            .check(QStringLiteral("faces"), {QStringLiteral("facing (0, 0, 1)")}));
    ASSERT_EQ(doc.featureTree().featureCount(), 2u);
    ASSERT_NEAR(partVolume(doc), 1000.0 - 8.0 * 8.0 * 9.0, 1e-6);

    selectFeature(w, 0);
    trigger(*w.findChild<hz::ui::FeatureTreePanel*>(), "rollbackHere");
    EXPECT_EQ(doc.featureTree().rollbackIndex(), 0);
    EXPECT_NEAR(partVolume(doc), 1000.0, 1e-6) << "the shell left out";

    trigger(w, "action_undo");
    EXPECT_EQ(doc.featureTree().rollbackIndex(), -1);
    EXPECT_NEAR(partVolume(doc), 1000.0 - 8.0 * 8.0 * 9.0, 1e-6);
}

// -- Extrude and pattern options (Phase 134) ----------------------------------

// A hole cut through all, reversed down into a box from a sketch on its top,
// then repeated by a pattern of that cut alone.
TEST(PartCommandsTest, AHoleThroughAllIsRepeatedByAPattern) {
    PartWindow w;
    ToolDriver drive(w);
    auto& doc = *w.activeDocument();
    run(w, "action_box", QStringLiteral("Box"),
        FormAnswers()
            .number(QStringLiteral("size0"), 10.0)
            .number(QStringLiteral("size1"), 10.0)
            .number(QStringLiteral("size2"), 10.0));
    run(w, "action_sketch_face", QStringLiteral("Sketch on a Face"),
        FormAnswers().chooseContaining(QStringLiteral("face"), QStringLiteral("facing (0, 0, 1)")));
    // The face's middle is the sketch's origin: a 2 x 2 square near a corner.
    rectangle(drive, w, Vec2(-4, -4), Vec2(-2, -2));
    run(w, "action_extrude", QStringLiteral("Extrude"),
        FormAnswers()
            .number(QStringLiteral("size"), 1.0)
            .choose(QStringLiteral("extent"), QStringLiteral("Through all"))
            .choose(QStringLiteral("way"), QStringLiteral("Reversed"))
            .combine(hz::doc::BodyOperation::Cut));
    ASSERT_EQ(doc.featureTree().featureCount(), 2u)
        << w.statusBar()->currentMessage().toStdString();
    EXPECT_NEAR(partVolume(doc), 1000.0 - 40.0, 1e-6) << "through the whole box, not 1 deep";

    run(w, "action_pattern-linear", QStringLiteral("Linear Pattern"),
        FormAnswers()
            .choose(QStringLiteral("direction"), QStringLiteral("+X"))
            .number(QStringLiteral("spacing"), 3.0)
            .number(QStringLiteral("count"), 3)
            .check(QStringLiteral("features"), {QStringLiteral("Extrude")}));
    ASSERT_EQ(doc.featureTree().featureCount(), 3u)
        << w.statusBar()->currentMessage().toStdString();
    EXPECT_NEAR(partVolume(doc), 1000.0 - 3 * 40.0, 1e-6) << "three holes, one box";
}

// A cylinder stood on its side at a point, from the Cylinder form.
TEST(PartCommandsTest, APrimitiveIsPlacedFromItsForm) {
    PartWindow w;
    auto& doc = *w.activeDocument();
    run(w, "action_cylinder", QStringLiteral("Cylinder"),
        FormAnswers()
            .number(QStringLiteral("size0"), 1.0)
            .number(QStringLiteral("size1"), 6.0)
            .number(QStringLiteral("atX"), 5.0)
            .choose(QStringLiteral("axis"), QStringLiteral("+Y")));
    ASSERT_NE(doc.solid(), nullptr) << w.statusBar()->currentMessage().toStdString();
    const auto box = hz::model::exact::smallestBoxOf(*doc.solid());
    EXPECT_NEAR(box.max().y, 6.0, 1e-9) << "its length along y";
    EXPECT_NEAR(box.min().x, 4.0, 1e-9) << "its axis through x = 5";
}

// Phase 162: Model ▸ Mirror, in the box's face facing +X, makes one solid
// twice its size, hole and all, as one undo step. (A feature mirrored alone
// is checked in the document's tests.)
TEST(PartCommandsTest, AMirrorInAFaceDoublesThePart) {
    PartWindow w;
    ToolDriver drive(w);
    auto& doc = *w.activeDocument();
    run(w, "action_box", QStringLiteral("Box"),
        FormAnswers()
            .number(QStringLiteral("size0"), 10.0)
            .number(QStringLiteral("size1"), 10.0)
            .number(QStringLiteral("size2"), 10.0));
    run(w, "action_sketch_face", QStringLiteral("Sketch on a Face"),
        FormAnswers().chooseContaining(QStringLiteral("face"), QStringLiteral("facing (0, 0, 1)")));
    rectangle(drive, w, Vec2(-4, -4), Vec2(-2, -2));
    run(w, "action_extrude", QStringLiteral("Extrude"),
        FormAnswers()
            .number(QStringLiteral("size"), 1.0)
            .choose(QStringLiteral("extent"), QStringLiteral("Through all"))
            .choose(QStringLiteral("way"), QStringLiteral("Reversed"))
            .combine(hz::doc::BodyOperation::Cut));
    ASSERT_NEAR(partVolume(doc), 1000.0 - 40.0, 1e-6);

    // The box's side at x = 10, not the hole's wall at x = 1, which faces +X
    // too.
    run(w, "action_mirror-3d", QStringLiteral("Mirror"),
        FormAnswers().chooseContaining(QStringLiteral("plane"),
                                       QStringLiteral("facing (1, 0, 0) at (10,")));
    ASSERT_EQ(doc.featureTree().featureCount(), 3u)
        << w.statusBar()->currentMessage().toStdString();
    EXPECT_NEAR(partVolume(doc), 2 * (1000.0 - 40.0), 1e-6) << "the part and its image";
    ASSERT_NE(doc.solid(), nullptr);
    EXPECT_EQ(doc.solid()->shellCount(), 1u) << "joined at the face";

    trigger(w, "action_undo");
    EXPECT_EQ(doc.featureTree().featureCount(), 2u);
    EXPECT_NEAR(partVolume(doc), 1000.0 - 40.0, 1e-6);
}

// Phase 162: Model ▸ Hole drills into the face chosen, at its middle unless
// moved: a counterbored hole through the box, as one undo step.
TEST(PartCommandsTest, AHoleIsDrilledFromItsForm) {
    PartWindow w;
    auto& doc = *w.activeDocument();
    run(w, "action_box", QStringLiteral("Box"),
        FormAnswers()
            .number(QStringLiteral("size0"), 10.0)
            .number(QStringLiteral("size1"), 10.0)
            .number(QStringLiteral("size2"), 10.0));
    ASSERT_NEAR(partVolume(doc), 1000.0, 1e-6);

    run(w, "action_hole", QStringLiteral("Hole"),
        FormAnswers()
            .chooseContaining(QStringLiteral("face"), QStringLiteral("facing (0, 0, 1)"))
            .choose(QStringLiteral("type"), QStringLiteral("Counterbore"))
            .choose(QStringLiteral("extent"), QStringLiteral("Through all"))
            .number(QStringLiteral("diameter"), 4.0)
            .number(QStringLiteral("boreDiameter"), 8.0)
            .number(QStringLiteral("boreDepth"), 2.0));
    ASSERT_EQ(doc.featureTree().featureCount(), 2u)
        << w.statusBar()->currentMessage().toStdString();
    const auto section = [](double r) { return std::numbers::pi * r * r; };
    EXPECT_NEAR(partVolume(doc), 1000.0 - section(4) * 2.0 - section(2) * 8.0, 1e-6)
        << "a counterbore 2 deep, then the hole the rest of the way";
    const auto* hole = dynamic_cast<const hz::doc::HoleFeature*>(doc.featureTree().feature(1));
    ASSERT_NE(hole, nullptr);
    EXPECT_NEAR(hole->position().x, 5.0, 1e-9) << "at the face's middle";
    EXPECT_NEAR(hole->position().y, 5.0, 1e-9);

    trigger(w, "action_undo");
    EXPECT_EQ(doc.featureTree().featureCount(), 1u);
}

// Phase 163: Shell opens more than one face, on a part with a hole: a box
// with a hole drilled through it, opened at the top and the front, keeps a
// wall one thick round the hole too.
TEST(PartCommandsTest, AShellOpensTwoFacesOfAPartWithAHole) {
    PartWindow w;
    auto& doc = *w.activeDocument();
    run(w, "action_box", QStringLiteral("Box"),
        FormAnswers()
            .number(QStringLiteral("size0"), 20.0)
            .number(QStringLiteral("size1"), 20.0)
            .number(QStringLiteral("size2"), 10.0));
    run(w, "action_hole", QStringLiteral("Hole"),
        FormAnswers()
            .chooseContaining(QStringLiteral("face"), QStringLiteral("facing (0, 0, 1)"))
            .choose(QStringLiteral("extent"), QStringLiteral("Through all"))
            .number(QStringLiteral("diameter"), 4.0));
    ASSERT_EQ(doc.featureTree().featureCount(), 2u)
        << w.statusBar()->currentMessage().toStdString();
    run(w, "action_shell", QStringLiteral("Shell"),
        FormAnswers()
            .number(QStringLiteral("thickness"), 1.0)
            .check(QStringLiteral("faces"),
                   {QStringLiteral("facing (0, 0, 1)"), QStringLiteral("facing (0, -1, 0)")}));
    ASSERT_EQ(doc.featureTree().featureCount(), 3u)
        << w.statusBar()->currentMessage().toStdString();
    // The part less the cavity: 18 x 19 x 9 of the box, less the hole's
    // wall grown by one.
    const auto section = [](double r) { return std::numbers::pi * r * r; };
    const double part = 20.0 * 20.0 * 10.0 - section(2.0) * 10.0;
    const double cavity = 18.0 * 19.0 * 9.0 - section(3.0) * 9.0;
    EXPECT_NEAR(partVolume(doc), part - cavity, 1e-6);
}

// Sheet metal: an L of two lines folded into a base flange from its form, a
// feature edited like any other, and its flat pattern exported for cutting.
TEST(PartCommandsTest, ABaseFlangeIsFoldedAndItsFlatPatternExported) {
    PartWindow w;
    ToolDriver drive(w);
    auto& doc = *w.activeDocument();
    trigger(w, "action_sketch_xy");
    trigger(w, "tool_line");
    drive.click(Vec2(0, 0));
    drive.click(Vec2(50, 0));
    drive.click(Vec2(50, 30));
    drive.key(Qt::Key_Return);

    run(w, "action_base-flange", QStringLiteral("Base Flange"),
        FormAnswers()
            .number(QStringLiteral("thickness"), 2.0)
            .number(QStringLiteral("bendRadius"), 1.0)
            .number(QStringLiteral("width"), 20.0));
    ASSERT_EQ(doc.featureTree().featureCount(), 1u)
        << w.statusBar()->currentMessage().toStdString();
    const auto* flange =
        dynamic_cast<const hz::doc::SheetMetalFeature*>(doc.featureTree().feature(0));
    ASSERT_NE(flange, nullptr);
    // Flats 47 and 27 (each line less a setback of 3), 2 thick, 20 wide,
    // and the bend's quarter ring.
    const double ring = 0.25 * std::numbers::pi * (9.0 - 1.0);
    EXPECT_NEAR(partVolume(doc), 20.0 * ((47.0 + 27.0) * 2.0 + ring), 1e-6);

    // Edited from the tree: its K-factor is a plain number.
    selectFeature(w, 0);
    {
        FormFiller filler(QStringLiteral("Edit Base Flange"),
                          FormAnswers().number(QStringLiteral("kFactor"), 0.3));
        trigger(*w.findChild<hz::ui::FeatureTreePanel*>(), "editFeature");
        ASSERT_TRUE(filler.seen());
    }
    EXPECT_NEAR(flange->params().kFactor, 0.3, 1e-9);

    QTemporaryDir dir;
    const QString file = dir.filePath(QStringLiteral("bracket-flat.dxf"));
    {
        hz::test::FilePicker picker(file);
        trigger(w, "action_flat-pattern");
    }
    ASSERT_TRUE(QFile::exists(file)) << w.statusBar()->currentMessage().toStdString();
    hz::doc::Document read;
    ASSERT_TRUE(hz::io::DxfFormat::load(file.toStdString(), read));
    int outline = 0;
    for (const auto& entity : read.draftDocument().entities()) {
        if (entity->layer() == "Flat Pattern") ++outline;
    }
    EXPECT_EQ(outline, 4);
}
