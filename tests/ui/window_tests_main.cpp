// Entry point for the tests that need a full QApplication (hz_ui_window_tests).

#include <gtest/gtest.h>

#include <QDir>
#include <QSettings>
#include <QStandardPaths>
#include <QTemporaryDir>
#include <QUuid>

#include "horizon/ui/Application.h"
#include "horizon/ui/Preferences.h"

namespace {

/// Each test starts as a new installation does: no settings, default
/// preferences. A test earlier in the same process (the smoke test switches
/// every drafting aid) left them changed, and three tests failed after it
/// when the binary was run whole; under CTest each test has its own process.
class FreshSettings : public ::testing::EmptyTestEventListener {
    void OnTestStart(const ::testing::TestInfo& /*test*/) override {
        QSettings().clear();
        hz::ui::Preferences::load().save();
    }
};

}  // namespace

int main(int argc, char** argv) {
    // Headless by default; an explicit QT_QPA_PLATFORM still wins.
    if (qEnvironmentVariableIsEmpty("QT_QPA_PLATFORM")) {
        qputenv("QT_QPA_PLATFORM", "offscreen");
    }
    // The application the product runs under, so exception containment is
    // exercised too.
    hz::ui::Application app(argc, argv);

    // Never touch the user's real data (autosave snapshots, settings), and
    // give each test process its own directory: CTest runs them in parallel,
    // and one test's "crashed session" must not be recovered by another. The
    // organization's directory, which holds it, is its own too: shared, one
    // that ended could remove it while another made its directory inside. And
    // it is named at random: a process's number is soon used again, and on
    // Windows a removed directory can hold its name for a while.
    QStandardPaths::setTestModeEnabled(true);
    // Settings (recent files, the window layout) go to a directory of this
    // run's own, removed when it ends.
    QTemporaryDir settingsDir;
    QSettings::setPath(QSettings::NativeFormat, QSettings::UserScope, settingsDir.path());
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, settingsDir.path());
    QCoreApplication::setOrganizationName(
        QStringLiteral("HorizonCadTests-%1")
            .arg(QUuid::createUuid().toString(QUuid::Id128).left(12)));
    QCoreApplication::setApplicationName(QStringLiteral("hz_ui_window_tests"));

    ::testing::InitGoogleTest(&argc, argv);
    ::testing::UnitTest::GetInstance()->listeners().Append(new FreshSettings);
    const int status = RUN_ALL_TESTS();
    QDir data(QStandardPaths::writableLocation(QStandardPaths::AppLocalDataLocation));
    data.removeRecursively();
    data.cdUp();
    data.rmdir(data.absolutePath());  // the organization's directory
    return status;
}
