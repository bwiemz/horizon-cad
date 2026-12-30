#pragma once

// Helpers for tests that drive real widgets under hz_ui_window_tests.

#include <gtest/gtest.h>

#include <QAbstractButton>
#include <QAccessible>
#include <QAccessibleInterface>
#include <QApplication>
#include <QComboBox>
#include <QDialog>
#include <QDoubleSpinBox>
#include <QElapsedTimer>
#include <QEventLoop>
#include <QFileDialog>
#include <QKeyEvent>
#include <QLineEdit>
#include <QListWidget>
#include <QMessageBox>
#include <QMouseEvent>
#include <QPointer>
#include <QPushButton>
#include <QSpinBox>
#include <QString>
#include <QStringList>
#include <QTimer>
#include <QWidget>
#include <functional>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "horizon/document/FeatureTree.h"
#include "horizon/math/Vec2.h"
#include "horizon/ui/MainWindow.h"
#include "horizon/ui/ViewportWidget.h"

namespace hz::test {

/// A window whose part is built before a command returns, for tests of what a command makes. A
/// MainWindow builds a part on a worker when its last build took 300 ms or more, and the part is
/// the one before until then: on a slow machine (a sanitizer's build, a Debug one) such a test
/// read it too soon. Building on a worker has tests of its own, which ask for it
/// (RebuildMode::Always) and wait.
class PartWindow : public ui::MainWindow {
public:
    PartWindow() { setRebuildMode(RebuildMode::Never); }
};

/// What a screen reader would call @p widget; empty when nothing names it.
inline QString accessibleName(QWidget* widget) {
    QAccessibleInterface* face = QAccessible::queryAccessibleInterface(widget);
    return face != nullptr ? face->text(QAccessible::Name) : QString();
}

/// The controls under @p root that take focus or are clicked, with no name,
/// shown or not (a dock tabbed behind another is still reached): "Class
/// (objectName) in Parent (objectName) under the nearest named ancestor".
inline std::vector<std::string> unnamedControls(QWidget& root) {
    std::vector<std::string> out;
    for (QWidget* widget : root.findChildren<QWidget*>()) {
        // Qt's own parts of a control (a spin box's line edit, a toolbar's
        // overflow button, a combo box's popup list, a line edit's clear
        // button, a table's select-all corner) are reached through it. Qt 6.9
        // leaves the last unnamed, 6.11 does not.
        if (widget->objectName().startsWith(QLatin1String("qt_")) ||
            widget->inherits("QComboBoxListView") || widget->inherits("QLineEditIconButton") ||
            widget->inherits("QTableCornerButton")) {
            continue;
        }
        const bool control = widget->focusPolicy() != Qt::NoFocus ||
                             qobject_cast<QAbstractButton*>(widget) != nullptr;
        if (!control || !accessibleName(widget).trimmed().isEmpty()) continue;
        std::string where = widget->metaObject()->className();
        where += " (" + widget->objectName().toStdString() + ")";
        if (QWidget* parent = widget->parentWidget()) {
            where += std::string(" in ") + parent->metaObject()->className() + " (" +
                     parent->objectName().toStdString() + ")";
        }
        for (QWidget* up = widget->parentWidget(); up != nullptr; up = up->parentWidget()) {
            if (!up->objectName().isEmpty() && up != widget->parentWidget()) {
                where += " under " + up->objectName().toStdString();
                break;
            }
        }

        out.push_back(where);
    }
    return out;
}

/// Answers the next modal message box with `button`, and records whether one
/// appeared and what it said. With a `title`, only a box with that window
/// title is answered. Stops polling when destroyed or after `timeoutMs`, so a
/// dialog that never comes cannot leak into the next test.
class DialogResponder {
public:
    explicit DialogResponder(QMessageBox::StandardButton button, QString title = {},
                             int timeoutMs = 10'000)
        : m_button(button), m_title(std::move(title)), m_timeoutMs(timeoutMs) {
        m_clock.start();
        QObject::connect(&m_timer, &QTimer::timeout, [this] { poll(); });
        m_timer.start(5);
    }
    /// Answers with the button labelled `buttonText`: one the box added
    /// itself, not a standard one.
    DialogResponder(QString buttonText, QString title, int timeoutMs = 10'000)
        : DialogResponder(QMessageBox::NoButton, std::move(title), timeoutMs) {
        m_buttonText = std::move(buttonText);
    }

    bool seen() const { return m_seen; }
    const QString& text() const { return m_text; }
    const QString& informativeText() const { return m_informativeText; }
    const QString& detailedText() const { return m_detailedText; }
    /// The button Enter would have pressed.
    QMessageBox::StandardButton defaultButton() const { return m_default; }

    /// Run the event loop until a dialog has been answered or `ms` elapse.
    void waitForDialog(int ms) {
        QElapsedTimer waited;
        waited.start();
        while (!m_seen && waited.elapsed() < ms) {
            QCoreApplication::processEvents(QEventLoop::AllEvents, 20);
        }
    }

private:
    void poll() {
        auto* box = qobject_cast<QMessageBox*>(QApplication::activeModalWidget());
        QAbstractButton* button = box ? box->button(m_button) : nullptr;
        if (box && !m_buttonText.isEmpty()) {
            for (QAbstractButton* each : box->buttons()) {
                if (each->text() == m_buttonText) button = each;
            }
        }
        if (button && titleMatches(*box)) {
            m_timer.stop();
            m_seen = true;
            m_text = box->text();
            m_informativeText = box->informativeText();
            m_detailedText = box->detailedText();
            m_default = box->standardButton(box->defaultButton());
            button->click();
            return;
        }
        if (m_clock.elapsed() > m_timeoutMs) m_timer.stop();
    }

    /// A box has the title asked for. On macOS a message box has none (Qt
    /// drops it, as the platform's guidelines ask), so there it matches any.
    bool titleMatches(const QMessageBox& box) const {
        if (m_title.isEmpty() || box.windowTitle() == m_title) return true;
#if defined(Q_OS_MACOS)
        return box.windowTitle().isEmpty();
#else
        return false;
#endif
    }

    QMessageBox::StandardButton m_button;
    QString m_buttonText;
    QString m_title;
    int m_timeoutMs;
    QTimer m_timer;
    QElapsedTimer m_clock;
    bool m_seen = false;
    QString m_text;
    QString m_informativeText;
    QString m_detailedText;
    QMessageBox::StandardButton m_default = QMessageBox::NoButton;
};

/// What to put in a feature form before accepting it, built up by chaining:
/// `FormAnswers().number("size", 2).check("edges", {"(0, 0, 0)"})`.
struct FormAnswers {
    /// A number field (QDoubleSpinBox or QSpinBox) by object name; the empty
    /// name is the first number field, whatever it is called.
    FormAnswers& number(const QString& name, double value) {
        numbers[name] = value;
        return *this;
    }
    /// @p text typed into number field @p name, as a user types it ("2 in"),
    /// and read as the field reads it (Phase 154).
    FormAnswers& typed(const QString& name, const QString& text) {
        typedNumbers[name] = text;
        return *this;
    }
    /// A text field (QLineEdit) by object name.
    FormAnswers& text(const QString& name, const QString& value) {
        texts[name] = value;
        return *this;
    }
    /// A choice (QComboBox) by object name: the item text to pick. Choices
    /// are made in the order given, as a user makes them: one may change
    /// what the form shows in others (the view whose switches it shows).
    FormAnswers& choose(const QString& name, const QString& text) {
        choices.emplace_back(name, text);
        return *this;
    }
    /// A choice (QComboBox) by object name: the first item whose text
    /// contains `part`.
    FormAnswers& chooseContaining(const QString& name, const QString& part) {
        choicesContaining[name] = part;
        return *this;
    }
    /// A checklist (QListWidget) by object name: check every item whose text
    /// contains one of `parts`.
    FormAnswers& check(const QString& name, const QStringList& parts) {
        checks[name] = parts;
        return *this;
    }
    /// How the body combines, in the "bodyOperation" choice.
    FormAnswers& combine(std::optional<doc::BodyOperation> how) {
        operation = how;
        return *this;
    }
    /// What else is done in the form, once it is filled.
    FormAnswers& then(std::function<void(QDialog&)> what) {
        last = std::move(what);
        return *this;
    }
    /// Reject the form instead.
    FormAnswers& reject() {
        cancel = true;
        return *this;
    }

    std::map<QString, double> numbers;
    std::map<QString, QString> typedNumbers;
    std::map<QString, QString> texts;
    std::vector<std::pair<QString, QString>> choices;
    std::map<QString, QString> choicesContaining;
    std::map<QString, QStringList> checks;
    std::optional<doc::BodyOperation> operation;
    std::function<void(QDialog&)> last;
    bool cancel = false;
};

/// Answers the next modal dialog titled `title` with `answers`. Records
/// whether one came, what its "bodyOperation" choice proposed and what each
/// checklist offered. A field it was told to fill but cannot find is a test
/// failure, and the dialog is rejected.
class FormFiller {
public:
    FormFiller(QString title, FormAnswers answers)
        : m_title(std::move(title)), m_answers(std::move(answers)) {
        QObject::connect(&m_timer, &QTimer::timeout, [this] { poll(); });
        m_timer.start(5);
        m_clock.start();
    }
    bool seen() const { return m_seen; }
    std::optional<doc::BodyOperation> proposed() const { return m_proposed; }
    QStringList offered(const QString& list) const {
        const auto it = m_offered.find(list);
        return it == m_offered.end() ? QStringList{} : it->second;
    }
    /// What a number field showed when the form opened (NaN if none).
    double shown(const QString& field) const {
        const auto it = m_shown.find(field);
        return it == m_shown.end() ? std::numeric_limits<double>::quiet_NaN() : it->second;
    }

private:
    void poll() {
        auto* dialog = qobject_cast<QDialog*>(QApplication::activeModalWidget());
        if (dialog == nullptr || dialog->windowTitle() != m_title) {
            if (m_clock.elapsed() > 5000) m_timer.stop();
            return;
        }
        m_timer.stop();
        m_seen = true;
        if (auto* combo = dialog->findChild<QComboBox*>(QStringLiteral("bodyOperation"))) {
            m_proposed = static_cast<doc::BodyOperation>(combo->currentData().toInt());
        }
        for (auto* spin : dialog->findChildren<QDoubleSpinBox*>()) {
            m_shown[spin->objectName()] = spin->value();
        }
        for (auto* list : dialog->findChildren<QListWidget*>()) {
            QStringList items;
            for (int i = 0; i < list->count(); ++i) items << list->item(i)->text();
            m_offered[list->objectName()] = items;
        }
        if (m_answers.cancel) {
            dialog->reject();
            return;
        }
        if (!fill(*dialog)) {
            dialog->reject();
            return;
        }
        if (m_answers.last) m_answers.last(*dialog);
        dialog->accept();
    }

    bool fill(QDialog& dialog) {
        for (const auto& [name, value] : m_answers.numbers) {
            if (auto* spin = dialog.findChild<QDoubleSpinBox*>(name)) {
                spin->setValue(value);
            } else if (auto* count = dialog.findChild<QSpinBox*>(name)) {
                count->setValue(static_cast<int>(value));
            } else {
                ADD_FAILURE() << "no number field " << name.toStdString();
                return false;
            }
        }
        for (const auto& [name, text] : m_answers.typedNumbers) {
            auto* spin = dialog.findChild<QDoubleSpinBox*>(name);
            auto* edit = spin ? spin->findChild<QLineEdit*>() : nullptr;
            if (edit == nullptr) {
                ADD_FAILURE() << "no number field " << name.toStdString();
                return false;
            }
            edit->setText(text);
            spin->interpretText();
        }
        for (const auto& [name, value] : m_answers.texts) {
            auto* edit = dialog.findChild<QLineEdit*>(name);
            if (edit == nullptr) {
                ADD_FAILURE() << "no text field " << name.toStdString();
                return false;
            }
            edit->setText(value);
        }
        for (const auto& [name, text] : m_answers.choices) {
            auto* combo = dialog.findChild<QComboBox*>(name);
            const int index = combo ? combo->findText(text) : -1;
            if (index < 0) {
                ADD_FAILURE() << "no choice " << text.toStdString() << " in " << name.toStdString();
                return false;
            }
            combo->setCurrentIndex(index);
        }
        for (const auto& [name, part] : m_answers.choicesContaining) {
            auto* combo = dialog.findChild<QComboBox*>(name);
            int index = -1;
            for (int i = 0; combo && i < combo->count() && index < 0; ++i) {
                if (combo->itemText(i).contains(part)) index = i;
            }
            if (index < 0) {
                ADD_FAILURE() << "no choice containing " << part.toStdString() << " in "
                              << name.toStdString();
                return false;
            }
            combo->setCurrentIndex(index);
        }
        for (const auto& [name, wanted] : m_answers.checks) {
            auto* list = dialog.findChild<QListWidget*>(name);
            if (list == nullptr) {
                ADD_FAILURE() << "no list " << name.toStdString();
                return false;
            }
            for (int i = 0; i < list->count(); ++i) {
                for (const QString& part : wanted) {
                    if (list->item(i)->text().contains(part)) {
                        list->item(i)->setCheckState(Qt::Checked);
                    }
                }
            }
        }
        if (m_answers.operation) {
            auto* combo = dialog.findChild<QComboBox*>(QStringLiteral("bodyOperation"));
            if (combo == nullptr) {
                ADD_FAILURE() << "no body operation choice";
                return false;
            }
            combo->setCurrentIndex(combo->findData(static_cast<int>(*m_answers.operation)));
        }
        return true;
    }

    QString m_title;
    FormAnswers m_answers;
    bool m_seen = false;
    std::optional<doc::BodyOperation> m_proposed;
    std::map<QString, QStringList> m_offered;
    std::map<QString, double> m_shown;
    QTimer m_timer;
    QElapsedTimer m_clock;
};

/// Picks `path` in the next file dialog by typing it into the file name box.
/// (QFileDialog::selectFile() leaves that box alone while it has focus, which
/// a shown dialog gives it — the accept then finds no file and does nothing.)
/// Given several, picks each in the next dialog in turn. Gives up —
/// rejecting the dialog — rather than hang the test.
class FilePicker {
public:
    explicit FilePicker(QString path) : FilePicker(QStringList{std::move(path)}) {}
    explicit FilePicker(QStringList paths) : m_paths(std::move(paths)) {
        QObject::connect(&m_timer, &QTimer::timeout, [this] { poll(); });
        m_timer.start(20);
        m_clock.start();
    }

private:
    void poll() {
        auto* dialog = qobject_cast<QFileDialog*>(QApplication::activeModalWidget());
        if (dialog == nullptr) return;
        // One answered and still closing is not the next: it is told by
        // being the same object, alive (the next may be built where it was).
        // One that does not close is given up like any other.
        const bool late = m_clock.elapsed() > 10'000;
        if (dialog == m_answered && !late) return;
        if (late || m_next >= m_paths.size()) {
            ADD_FAILURE() << "a file dialog was left with nothing to pick, or would not take "
                          << m_paths.value(std::min(m_next, m_paths.size() - 1)).toStdString();
            dialog->reject();
            return;
        }
        auto* name = dialog->findChild<QLineEdit*>(QStringLiteral("fileNameEdit"));
        if (name == nullptr) {
            ADD_FAILURE() << "the file dialog has no file name box";
            dialog->reject();
            m_timer.stop();
            return;
        }
        name->setText(m_paths[m_next++]);
        m_answered = dialog;
        static_cast<QDialog*>(dialog)->accept();  // QFileDialog's own accept() is protected
    }

    QStringList m_paths;
    qsizetype m_next = 0;
    QPointer<QFileDialog> m_answered;
    QTimer m_timer;
    QElapsedTimer m_clock;
};

/// Dismisses every modal dialog that opens while it lives: message boxes,
/// file dialogs, forms. For tests that run commands only to see they do not
/// crash, whatever they ask. Records the titles it dismissed.
class ModalCloser {
public:
    ModalCloser() {
        QObject::connect(&m_timer, &QTimer::timeout, [this] { poll(); });
        m_timer.start(5);
    }

    const QStringList& dismissed() const { return m_dismissed; }

private:
    void poll() {
        QWidget* modal = QApplication::activeModalWidget();
        if (modal == nullptr) return;
        m_dismissed << modal->windowTitle();
        if (auto* dialog = qobject_cast<QDialog*>(modal)) {
            dialog->reject();
        } else {
            modal->close();  // a modal that is not a dialog must not hang the test
        }
    }

    QTimer m_timer;
    QStringList m_dismissed;
};

/// Drives a window's viewport the way a user does: presses, moves and
/// releases at world points, through the viewport's own mouse handling, so the
/// active tool sees what it would see from a real click.
class ToolDriver {
public:
    explicit ToolDriver(hz::ui::MainWindow& window)
        : m_viewport(window.findChild<hz::ui::ViewportWidget*>()) {
        EXPECT_NE(m_viewport, nullptr);
        // A size to project with; the window is never shown, so no layout
        // gives it one.
        if (m_viewport != nullptr) m_viewport->resize(1000, 700);
    }

    hz::ui::ViewportWidget& viewport() { return *m_viewport; }

    void click(const hz::math::Vec2& world) {
        send(QEvent::MouseButtonPress, world, Qt::LeftButton, Qt::LeftButton);
        send(QEvent::MouseButtonRelease, world, Qt::LeftButton, Qt::NoButton);
    }

    void move(const hz::math::Vec2& world) {
        send(QEvent::MouseMove, world, Qt::NoButton, Qt::NoButton);
    }

    /// The button pressed at @p world, and held.
    void press(const hz::math::Vec2& world) {
        send(QEvent::MouseButtonPress, world, Qt::LeftButton, Qt::LeftButton);
    }

    /// The cursor moved to @p world with the button held.
    void dragTo(const hz::math::Vec2& world) {
        send(QEvent::MouseMove, world, Qt::NoButton, Qt::LeftButton);
    }

    /// Press at @p from, move to @p to with the button held, release there:
    /// a box selection with the select tool.
    void drag(const hz::math::Vec2& from, const hz::math::Vec2& to) {
        send(QEvent::MouseButtonPress, from, Qt::LeftButton, Qt::LeftButton);
        const hz::math::Vec2 mid{(from.x + to.x) / 2.0, (from.y + to.y) / 2.0};
        send(QEvent::MouseMove, mid, Qt::NoButton, Qt::LeftButton);
        send(QEvent::MouseMove, to, Qt::NoButton, Qt::LeftButton);
        send(QEvent::MouseButtonRelease, to, Qt::LeftButton, Qt::NoButton);
    }

    /// A click at a point on screen, in the viewport's coordinates: where a
    /// 3D point lands (ViewportWidget::projectToScreen), say.
    void clickAt(const QPointF& at, Qt::KeyboardModifiers modifiers = Qt::NoModifier) {
        sendAt(QEvent::MouseButtonPress, at, Qt::LeftButton, Qt::LeftButton, modifiers);
        sendAt(QEvent::MouseButtonRelease, at, Qt::LeftButton, Qt::NoButton, modifiers);
    }

    /// The cursor moved to a point on screen, no button held.
    void moveAt(const QPointF& at) {
        sendAt(QEvent::MouseMove, at, Qt::NoButton, Qt::NoButton, Qt::NoModifier);
    }

    /// The button pressed at a point on screen, and held (Phase 158).
    void pressAt(const QPointF& at) {
        sendAt(QEvent::MouseButtonPress, at, Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
    }
    /// The cursor moved to a point on screen with the button held.
    void dragAt(const QPointF& at) {
        sendAt(QEvent::MouseMove, at, Qt::NoButton, Qt::LeftButton, Qt::NoModifier);
    }
    /// The button released at a point on screen.
    void releaseAt(const QPointF& at) {
        sendAt(QEvent::MouseButtonRelease, at, Qt::LeftButton, Qt::NoButton, Qt::NoModifier);
    }
    /// @p button pressed at a point on screen while the left one is held.
    void pressAlsoAt(const QPointF& at, Qt::MouseButton button) {
        sendAt(QEvent::MouseButtonPress, at, button, Qt::LeftButton | button, Qt::NoModifier);
    }
    /// @p button released at a point on screen, the left one still held.
    void releaseAlsoAt(const QPointF& at, Qt::MouseButton button) {
        sendAt(QEvent::MouseButtonRelease, at, button, Qt::LeftButton, Qt::NoModifier);
    }

    void key(Qt::Key key) {
        QKeyEvent press(QEvent::KeyPress, key, Qt::NoModifier);
        QCoreApplication::sendEvent(m_viewport, &press);
    }

private:
    void sendAt(QEvent::Type type, const QPointF& at, Qt::MouseButton button,
                Qt::MouseButtons buttons, Qt::KeyboardModifiers modifiers) {
        QMouseEvent event(type, at, m_viewport->mapToGlobal(at), button, buttons, modifiers);
        QCoreApplication::sendEvent(m_viewport, &event);
    }

    void send(QEvent::Type type, const hz::math::Vec2& world, Qt::MouseButton button,
              Qt::MouseButtons buttons) {
        const QPointF at = m_viewport->worldToScreen(world);
        QMouseEvent event(type, at, m_viewport->mapToGlobal(at), button, buttons, Qt::NoModifier);
        QCoreApplication::sendEvent(m_viewport, &event);
    }

    hz::ui::ViewportWidget* m_viewport;
};

}  // namespace hz::test
