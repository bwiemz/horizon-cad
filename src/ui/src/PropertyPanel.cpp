#include "horizon/ui/PropertyPanel.h"

#include <QColorDialog>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QEvent>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QStackedWidget>
#include <QStringList>
#include <QVBoxLayout>
#include <QWidget>
#include <cmath>
#include <utility>

#include "horizon/constraint/ConstraintSystem.h"
#include "horizon/document/Commands.h"
#include "horizon/document/ConstraintCommands.h"
#include "horizon/document/Document.h"
#include "horizon/document/UndoStack.h"
#include "horizon/drafting/DraftAngularDimension.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftBlockRef.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftDimension.h"
#include "horizon/drafting/DraftEllipse.h"
#include "horizon/drafting/DraftHatch.h"
#include "horizon/drafting/DraftLeader.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/DraftLinearDimension.h"
#include "horizon/drafting/DraftPolyline.h"
#include "horizon/drafting/DraftRadialDimension.h"
#include "horizon/drafting/DraftRectangle.h"
#include "horizon/drafting/DraftSpline.h"
#include "horizon/drafting/DraftText.h"
#include "horizon/drafting/LineType.h"
#include "horizon/math/Constants.h"
#include "horizon/math/MathUtils.h"
#include "horizon/ui/MainWindow.h"
#include "horizon/ui/QuantitySpinBox.h"
#include "horizon/ui/ViewportWidget.h"

namespace hz::ui {

PropertyPanel::PropertyPanel(MainWindow* mainWindow, QWidget* parent)
    : QDockWidget(tr("Properties"), parent), m_mainWindow(mainWindow) {
    setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea);
    createWidgets();
}

void PropertyPanel::createWidgets() {
    // A length, shown in the document's unit, and an angle, in degrees; each
    // takes a value typed in any unit, when it is entered (Phase 154).
    const auto lengthField = [this](QWidget* parent, int decimals) {
        auto* field = new QuantitySpinBox(QuantitySpinBox::Kind::Length,
                                          math::LengthUnit::Millimetre, decimals, parent);
        m_lengthFields.push_back(field);
        return field;
    };
    const auto angleField = [](QWidget* parent, int decimals) {
        return new QuantitySpinBox(QuantitySpinBox::Kind::Angle, math::LengthUnit::Millimetre,
                                   decimals, parent);
    };

    auto* container = new QWidget(this);
    auto* layout = new QVBoxLayout(container);
    auto* form = new QFormLayout();

    m_typeLabel = new QLabel(tr("No selection"), this);
    form->addRow(tr("Type:"), m_typeLabel);

    m_layerCombo = new QComboBox(this);
    m_layerCombo->setEnabled(false);
    connect(m_layerCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
            &PropertyPanel::onLayerChanged);
    form->addRow(tr("Layer:"), m_layerCombo);

    auto* colorLayout = new QHBoxLayout();
    m_colorButton = new QPushButton(this);
    m_colorButton->setAccessibleName(tr("Color"));  // a swatch, with no text of its own
    m_colorButton->setFixedSize(40, 24);
    m_colorButton->setEnabled(false);
    connect(m_colorButton, &QPushButton::clicked, this, &PropertyPanel::onColorClicked);
    colorLayout->addWidget(m_colorButton);

    m_byLayerButton = new QPushButton(tr("ByLayer"), this);
    m_byLayerButton->setFixedHeight(24);
    m_byLayerButton->setEnabled(false);
    connect(m_byLayerButton, &QPushButton::clicked, this, &PropertyPanel::onByLayerColorClicked);
    colorLayout->addWidget(m_byLayerButton);
    form->addRow(tr("Color:"), colorLayout);

    m_lineWidthSpin = new QDoubleSpinBox(this);
    m_lineWidthSpin->setRange(0.0, 10.0);
    m_lineWidthSpin->setSingleStep(0.5);
    m_lineWidthSpin->setDecimals(1);
    m_lineWidthSpin->setSpecialValueText(tr("ByLayer"));
    m_lineWidthSpin->setEnabled(false);
    connect(m_lineWidthSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
            &PropertyPanel::onLineWidthChanged);
    form->addRow(tr("Width:"), m_lineWidthSpin);

    m_lineTypeCombo = new QComboBox(this);
    m_lineTypeCombo->addItem(tr("ByLayer"));                // index 0
    m_lineTypeCombo->addItem(tr("Continuous"));             // index 1
    m_lineTypeCombo->addItem(tr("Dashed"));                 // index 2
    m_lineTypeCombo->addItem(tr("Dotted"));                 // index 3
    m_lineTypeCombo->addItem(tr("DashDot"));                // index 4
    m_lineTypeCombo->addItem(tr("Center", "a line type"));  // index 5
    m_lineTypeCombo->addItem(tr("Hidden"));                 // index 6
    m_lineTypeCombo->addItem(tr("Phantom"));                // index 7
    m_lineTypeCombo->setEnabled(false);
    connect(m_lineTypeCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
            &PropertyPanel::onLineTypeChanged);
    form->addRow(tr("Line Type:"), m_lineTypeCombo);

    // Dimension-specific properties (hidden by default).
    m_dimPropsWidget = new QWidget(this);
    auto* dimForm = new QFormLayout(m_dimPropsWidget);
    dimForm->setContentsMargins(0, 0, 0, 0);

    m_textOverrideEdit = new QLineEdit(m_dimPropsWidget);
    m_textOverrideEdit->setPlaceholderText(tr("Auto"));
    connect(m_textOverrideEdit, &QLineEdit::editingFinished, this,
            &PropertyPanel::onTextOverrideChanged);
    dimForm->addRow(tr("Text:"), m_textOverrideEdit);
    m_dimPropsWidget->hide();

    // Block-ref specific properties (hidden by default).
    m_blockPropsWidget = new QWidget(this);
    auto* blockForm = new QFormLayout(m_blockPropsWidget);
    blockForm->setContentsMargins(0, 0, 0, 0);

    m_blockNameLabel = new QLabel(m_blockPropsWidget);
    blockForm->addRow(tr("Block:"), m_blockNameLabel);

    m_blockRotationSpin = angleField(m_blockPropsWidget, 2);
    m_blockRotationSpin->setRange(-360.0, 360.0);
    connect(m_blockRotationSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
            &PropertyPanel::onBlockRotationChanged);
    blockForm->addRow(tr("Rotation:"), m_blockRotationSpin);

    m_blockScaleSpin = new QDoubleSpinBox(m_blockPropsWidget);
    m_blockScaleSpin->setRange(-1000.0, 1000.0);
    m_blockScaleSpin->setDecimals(3);
    connect(m_blockScaleSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
            &PropertyPanel::onBlockScaleChanged);
    blockForm->addRow(tr("Scale:"), m_blockScaleSpin);

    m_blockPropsWidget->hide();

    // Text entity specific properties (hidden by default).
    m_textPropsWidget = new QWidget(this);
    auto* textForm = new QFormLayout(m_textPropsWidget);
    textForm->setContentsMargins(0, 0, 0, 0);

    m_textContentEdit = new QPlainTextEdit(m_textPropsWidget);
    m_textContentEdit->setObjectName(QStringLiteral("textContent"));
    m_textContentEdit->setTabChangesFocus(true);
    m_textContentEdit->setMaximumHeight(4 * m_textContentEdit->fontMetrics().lineSpacing() + 12);
    m_textContentEdit->installEventFilter(this);
    textForm->addRow(tr("Content:"), m_textContentEdit);

    m_textHeightSpin = lengthField(m_textPropsWidget, 2);
    m_textHeightSpin->setRange(0.1, 1000.0);
    connect(m_textHeightSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
            &PropertyPanel::onTextHeightChanged);
    textForm->addRow(tr("Height:"), m_textHeightSpin);

    m_textRotationSpin = angleField(m_textPropsWidget, 2);
    m_textRotationSpin->setRange(-360.0, 360.0);
    connect(m_textRotationSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
            &PropertyPanel::onTextRotationChanged);
    textForm->addRow(tr("Rotation:"), m_textRotationSpin);

    m_textAlignCombo = new QComboBox(m_textPropsWidget);
    m_textAlignCombo->addItem(tr("Left"));
    m_textAlignCombo->addItem(tr("Center", "text alignment"));
    m_textAlignCombo->addItem(tr("Right"));
    connect(m_textAlignCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
            &PropertyPanel::onTextAlignmentChanged);
    textForm->addRow(tr("Align:"), m_textAlignCombo);

    m_textPropsWidget->hide();

    // Spline-specific properties (hidden by default).
    m_splinePropsWidget = new QWidget(this);
    auto* splineForm = new QFormLayout(m_splinePropsWidget);
    splineForm->setContentsMargins(0, 0, 0, 0);

    m_splinePointCountLabel = new QLabel(m_splinePropsWidget);
    splineForm->addRow(tr("Points:"), m_splinePointCountLabel);

    m_splineClosedCombo = new QComboBox(m_splinePropsWidget);
    m_splineClosedCombo->addItem(tr("Open"));
    m_splineClosedCombo->addItem(tr("Closed"));
    connect(m_splineClosedCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
            &PropertyPanel::onSplineClosedChanged);
    splineForm->addRow(tr("Type:"), m_splineClosedCombo);

    m_splinePropsWidget->hide();

    // Hatch-specific properties (hidden by default).
    m_hatchPropsWidget = new QWidget(this);
    auto* hatchForm = new QFormLayout(m_hatchPropsWidget);
    hatchForm->setContentsMargins(0, 0, 0, 0);

    m_hatchPatternCombo = new QComboBox(m_hatchPropsWidget);
    m_hatchPatternCombo->addItem(tr("Solid"));
    m_hatchPatternCombo->addItem(tr("Lines"));
    m_hatchPatternCombo->addItem(tr("CrossHatch"));
    connect(m_hatchPatternCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
            &PropertyPanel::onHatchPatternChanged);
    hatchForm->addRow(tr("Pattern:"), m_hatchPatternCombo);

    m_hatchAngleSpin = angleField(m_hatchPropsWidget, 2);
    m_hatchAngleSpin->setRange(-360.0, 360.0);
    connect(m_hatchAngleSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
            &PropertyPanel::onHatchAngleChanged);
    hatchForm->addRow(tr("Angle:"), m_hatchAngleSpin);

    m_hatchSpacingSpin = lengthField(m_hatchPropsWidget, 3);
    m_hatchSpacingSpin->setRange(0.01, 100.0);
    connect(m_hatchSpacingSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
            &PropertyPanel::onHatchSpacingChanged);
    hatchForm->addRow(tr("Spacing:"), m_hatchSpacingSpin);

    m_hatchPropsWidget->hide();

    // Ellipse-specific properties.
    m_ellipsePropsWidget = new QWidget(this);
    auto* ellipseForm = new QFormLayout(m_ellipsePropsWidget);
    ellipseForm->setContentsMargins(0, 0, 0, 0);

    m_ellipseSemiMajorSpin = lengthField(m_ellipsePropsWidget, 4);
    m_ellipseSemiMajorSpin->setRange(0.001, 1e6);
    connect(m_ellipseSemiMajorSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
            &PropertyPanel::onEllipseSemiMajorChanged);
    ellipseForm->addRow(tr("Semi-Major:"), m_ellipseSemiMajorSpin);

    m_ellipseSemiMinorSpin = lengthField(m_ellipsePropsWidget, 4);
    m_ellipseSemiMinorSpin->setRange(0.001, 1e6);
    connect(m_ellipseSemiMinorSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
            &PropertyPanel::onEllipseSemiMinorChanged);
    ellipseForm->addRow(tr("Semi-Minor:"), m_ellipseSemiMinorSpin);

    m_ellipseRotationSpin = angleField(m_ellipsePropsWidget, 2);
    m_ellipseRotationSpin->setRange(-360.0, 360.0);
    connect(m_ellipseRotationSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
            &PropertyPanel::onEllipseRotationChanged);
    ellipseForm->addRow(tr("Rotation:"), m_ellipseRotationSpin);

    m_ellipsePropsWidget->hide();

    // Geometry: lines, circles and arcs. Keyboard tracking is off, so a
    // value is taken when it is entered (Enter, or leaving the field), not at
    // each keystroke: typing 12.5 is one edit, not four.
    const auto number = [&](QFormLayout* form, const QString& label, double low, double high,
                            bool angle = false) {
        QuantitySpinBox* spin =
            angle ? angleField(form->parentWidget(), 4) : lengthField(form->parentWidget(), 4);
        spin->setRange(low, high);
        connect(spin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
                &PropertyPanel::onGeometryEdited);
        form->addRow(label, spin);
        return spin;
    };
    constexpr double kFar = 1e9;

    m_lineGeomWidget = new QWidget(this);
    auto* lineForm = new QFormLayout(m_lineGeomWidget);
    lineForm->setContentsMargins(0, 0, 0, 0);
    m_lineStartX = number(lineForm, tr("Start X:"), -kFar, kFar);
    m_lineStartY = number(lineForm, tr("Start Y:"), -kFar, kFar);
    m_lineEndX = number(lineForm, tr("End X:"), -kFar, kFar);
    m_lineEndY = number(lineForm, tr("End Y:"), -kFar, kFar);
    m_lineLength = number(lineForm, tr("Length:"), 0.0001, kFar);
    m_lineAngle = number(lineForm, tr("Angle:"), -360.0, 360.0, true);
    m_lineGeomWidget->hide();

    m_circleGeomWidget = new QWidget(this);
    auto* circleForm = new QFormLayout(m_circleGeomWidget);
    circleForm->setContentsMargins(0, 0, 0, 0);
    m_circleCenterX = number(circleForm, tr("Center X:"), -kFar, kFar);
    m_circleCenterY = number(circleForm, tr("Center Y:"), -kFar, kFar);
    m_circleRadius = number(circleForm, tr("Radius:"), 0.0001, kFar);
    m_circleGeomWidget->hide();

    m_arcGeomWidget = new QWidget(this);
    auto* arcForm = new QFormLayout(m_arcGeomWidget);
    arcForm->setContentsMargins(0, 0, 0, 0);
    m_arcCenterX = number(arcForm, tr("Center X:"), -kFar, kFar);
    m_arcCenterY = number(arcForm, tr("Center Y:"), -kFar, kFar);
    m_arcRadius = number(arcForm, tr("Radius:"), 0.0001, kFar);
    m_arcStartAngle = number(arcForm, tr("Start Angle:"), -360.0, 360.0, true);
    m_arcEndAngle = number(arcForm, tr("End Angle:"), -360.0, 360.0, true);
    m_arcGeomWidget->hide();
    const std::pair<QDoubleSpinBox*, const char*> names[] = {
        {m_lineStartX, "lineStartX"},       {m_lineStartY, "lineStartY"},
        {m_lineEndX, "lineEndX"},           {m_lineEndY, "lineEndY"},
        {m_lineLength, "lineLength"},       {m_lineAngle, "lineAngle"},
        {m_circleCenterX, "circleCenterX"}, {m_circleCenterY, "circleCenterY"},
        {m_circleRadius, "circleRadius"},   {m_arcCenterX, "arcCenterX"},
        {m_arcCenterY, "arcCenterY"},       {m_arcRadius, "arcRadius"},
        {m_arcStartAngle, "arcStartAngle"}, {m_arcEndAngle, "arcEndAngle"},
    };
    for (const auto& [spin, name] : names) {
        spin->setObjectName(QString::fromLatin1(name));  // for tests and automation
    }

    // Constraint info (hidden by default).
    m_constraintWidget = new QWidget(this);
    auto* cstrLayout = new QVBoxLayout(m_constraintWidget);
    cstrLayout->setContentsMargins(0, 0, 0, 0);
    cstrLayout->addWidget(new QLabel(tr("Constraints:"), m_constraintWidget));
    m_constraintList = new QListWidget(m_constraintWidget);
    m_constraintList->setAccessibleName(tr("Constraints"));
    m_constraintList->setMaximumHeight(120);
    cstrLayout->addWidget(m_constraintList);
    m_deleteConstraintBtn = new QPushButton(tr("Delete Constraint"), m_constraintWidget);
    m_deleteConstraintBtn->setEnabled(false);
    connect(m_deleteConstraintBtn, &QPushButton::clicked, this, &PropertyPanel::onDeleteConstraint);
    connect(m_constraintList, &QListWidget::currentRowChanged, this,
            [this](int row) { m_deleteConstraintBtn->setEnabled(row >= 0); });
    cstrLayout->addWidget(m_deleteConstraintBtn);
    m_constraintWidget->hide();

    layout->addLayout(form);
    layout->addWidget(m_dimPropsWidget);
    layout->addWidget(m_blockPropsWidget);
    layout->addWidget(m_textPropsWidget);
    layout->addWidget(m_splinePropsWidget);
    layout->addWidget(m_hatchPropsWidget);
    layout->addWidget(m_ellipsePropsWidget);
    layout->addWidget(m_lineGeomWidget);
    layout->addWidget(m_circleGeomWidget);
    layout->addWidget(m_arcGeomWidget);
    layout->addWidget(m_constraintWidget);
    layout->addStretch();

    // Empty-state page shown when nothing is selected.
    auto* emptyPage = new QWidget(this);
    auto* emptyLayout = new QVBoxLayout(emptyPage);
    emptyLayout->setContentsMargins(20, 28, 20, 20);
    emptyLayout->setSpacing(8);
    emptyLayout->addStretch(1);
    auto* emptyTitle = new QLabel(tr("Nothing selected"), emptyPage);
    emptyTitle->setObjectName("emptyStateTitle");
    emptyTitle->setAlignment(Qt::AlignHCenter);
    emptyLayout->addWidget(emptyTitle);
    auto* emptyHint = new QLabel(
        tr("Select an object in the viewport to\nview and edit its properties."), emptyPage);
    emptyHint->setObjectName("emptyStateHint");
    emptyHint->setAlignment(Qt::AlignHCenter);
    emptyHint->setWordWrap(true);
    emptyLayout->addWidget(emptyHint);
    emptyLayout->addSpacing(14);
    m_emptyDocInfo = new QLabel(emptyPage);
    m_emptyDocInfo->setObjectName("emptyStateHint");
    m_emptyDocInfo->setAlignment(Qt::AlignHCenter);
    emptyLayout->addWidget(m_emptyDocInfo);
    emptyLayout->addStretch(2);

    // Stack the form and the placeholder; start on the placeholder.
    m_stack = new QStackedWidget(this);
    m_stack->addWidget(container);  // page 0: property form
    m_stack->addWidget(emptyPage);  // page 1: empty state
    m_stack->setCurrentIndex(1);
    setWidget(m_stack);
}

void PropertyPanel::showEmptyState() {
    // Surface the document's current defaults so the panel isn't just blank.
    QString info;
    if (m_mainWindow) {
        if (auto* viewport = m_mainWindow->findChild<ViewportWidget*>()) {
            if (viewport->document()) {
                const auto& lm = viewport->document()->layerManager();
                info = tr("Active layer:  %1").arg(QString::fromStdString(lm.currentLayer()));
            }
        }
    }
    if (m_emptyDocInfo) m_emptyDocInfo->setText(info);
    if (m_stack) m_stack->setCurrentIndex(1);
}

void PropertyPanel::refreshLayerList() {
    if (!m_mainWindow) return;
    auto* viewport = m_mainWindow->findChild<ViewportWidget*>();
    if (!viewport || !viewport->document()) return;

    // As it was: updateForSelection() calls this halfway through, and
    // clearing the flag there let every field it set after this push an
    // edit of its own.
    const bool wasUpdating = std::exchange(m_updatingUI, true);
    QString currentText = m_layerCombo->currentText();
    // Added at once, and only when the layers are not those listed: this
    // runs at every change of selection, and with ten thousand layers,
    // added one at a time, each selection took that long.
    QStringList names;
    for (const auto& name : viewport->document()->layerManager().layerNames()) {
        names.append(QString::fromStdString(name));
    }
    QStringList listed;
    listed.reserve(m_layerCombo->count());
    for (int i = 0; i < m_layerCombo->count(); ++i) listed.append(m_layerCombo->itemText(i));
    if (listed != names) {
        m_layerCombo->clear();
        m_layerCombo->addItems(names);
    }
    int idx = m_layerCombo->findText(currentText);
    if (idx >= 0) m_layerCombo->setCurrentIndex(idx);
    m_updatingUI = wasUpdating;
}

void PropertyPanel::updateForSelection(const std::vector<uint64_t>& selectedIds) {
    m_currentIds = selectedIds;

    if (selectedIds.empty()) {
        showEmptyState();
        return;
    }

    auto* viewport = m_mainWindow->findChild<ViewportWidget*>();
    if (!viewport || !viewport->document()) return;

    // Lengths in the document's unit (Phase 154).
    for (QuantitySpinBox* field : m_lengthFields)
        field->setUnit(viewport->document()->lengthUnit());

    auto& doc = viewport->document()->activeDrawing();

    // Find first selected entity.
    const draft::DraftEntity* first = nullptr;
    if (selectedIds.empty()) return;  // Defensive guard.
    if (const auto e = doc.sharedEntity(selectedIds.front())) {
        first = e.get();
    }
    if (!first) {
        m_currentIds.clear();
        showEmptyState();
        return;
    }

    // A real entity is selected — show the property form.
    m_stack->setCurrentIndex(0);
    m_layerCombo->setEnabled(true);
    m_colorButton->setEnabled(true);
    m_byLayerButton->setEnabled(true);
    m_lineWidthSpin->setEnabled(true);
    m_lineTypeCombo->setEnabled(true);

    m_updatingUI = true;

    // Type label.
    const draft::DraftDimension* dimEntity = nullptr;
    if (selectedIds.size() == 1) {
        QString typeName = "Entity";
        if (dynamic_cast<const draft::DraftLine*>(first))
            typeName = "Line";
        else if (dynamic_cast<const draft::DraftCircle*>(first))
            typeName = "Circle";
        else if (dynamic_cast<const draft::DraftArc*>(first))
            typeName = "Arc";
        else if (dynamic_cast<const draft::DraftRectangle*>(first))
            typeName = "Rectangle";
        else if (dynamic_cast<const draft::DraftPolyline*>(first))
            typeName = "Polyline";
        else if (dynamic_cast<const draft::DraftLinearDimension*>(first))
            typeName = "Linear Dim";
        else if (dynamic_cast<const draft::DraftRadialDimension*>(first))
            typeName = "Radial Dim";
        else if (dynamic_cast<const draft::DraftAngularDimension*>(first))
            typeName = "Angular Dim";
        else if (dynamic_cast<const draft::DraftLeader*>(first))
            typeName = "Leader";
        else if (dynamic_cast<const draft::DraftBlockRef*>(first))
            typeName = "Block Ref";
        else if (dynamic_cast<const draft::DraftText*>(first))
            typeName = "Text";
        else if (dynamic_cast<const draft::DraftSpline*>(first))
            typeName = "Spline";
        else if (dynamic_cast<const draft::DraftHatch*>(first))
            typeName = "Hatch";
        else if (dynamic_cast<const draft::DraftEllipse*>(first))
            typeName = "Ellipse";
        m_typeLabel->setText(typeName);
        dimEntity = dynamic_cast<const draft::DraftDimension*>(first);
    } else {
        m_typeLabel->setText(tr("%1 entities").arg(selectedIds.size()));
    }

    // Layer combo.
    refreshLayerList();
    int layerIdx = m_layerCombo->findText(QString::fromStdString(first->layer()));
    if (layerIdx >= 0) m_layerCombo->setCurrentIndex(layerIdx);
    m_layerCombo->setEnabled(true);

    // Color button.
    uint32_t c = first->color();
    if (c == 0x00000000) {
        m_colorButton->setStyleSheet("background-color: #808080; border: 1px solid #555;");
    } else {
        int r = (c >> 16) & 0xFF;
        int g = (c >> 8) & 0xFF;
        int b = c & 0xFF;
        m_colorButton->setStyleSheet(
            QString("background-color: rgb(%1,%2,%3); border: 1px solid #555;")
                .arg(r)
                .arg(g)
                .arg(b));
    }
    m_colorButton->setEnabled(true);
    m_byLayerButton->setEnabled(true);

    // Line width.
    m_lineWidthSpin->setValue(first->lineWidth());
    m_lineWidthSpin->setEnabled(true);

    // Line type.
    int lt = first->lineType();
    if (lt >= 0 && lt <= 7) {
        m_lineTypeCombo->setCurrentIndex(lt);
    } else {
        m_lineTypeCombo->setCurrentIndex(0);
    }
    m_lineTypeCombo->setEnabled(true);

    // Dimension text override (single dimension selection only).
    if (dimEntity) {
        m_textOverrideEdit->setText(QString::fromStdString(dimEntity->textOverride()));
        m_dimPropsWidget->show();
    } else {
        m_dimPropsWidget->hide();
    }

    // Block ref properties (single block ref selection only).
    if (selectedIds.size() == 1) {
        auto* bref = dynamic_cast<const draft::DraftBlockRef*>(first);
        if (bref) {
            m_blockNameLabel->setText(QString::fromStdString(bref->blockName()));
            m_blockRotationSpin->setValue(bref->rotation() * math::kRadToDeg);
            m_blockScaleSpin->setValue(bref->uniformScale());
            m_blockPropsWidget->show();
        } else {
            m_blockPropsWidget->hide();
        }
    } else {
        m_blockPropsWidget->hide();
    }

    // Text entity properties (single text selection only).
    if (selectedIds.size() == 1) {
        auto* textEnt = dynamic_cast<const draft::DraftText*>(first);
        if (textEnt) {
            m_textContentEdit->setPlainText(QString::fromStdString(textEnt->text()));
            m_textHeightSpin->setValue(textEnt->textHeight());
            m_textRotationSpin->setValue(textEnt->rotation() * math::kRadToDeg);
            m_textAlignCombo->setCurrentIndex(static_cast<int>(textEnt->alignment()));
            m_textPropsWidget->show();
        } else {
            m_textPropsWidget->hide();
        }
    } else {
        m_textPropsWidget->hide();
    }

    // Spline entity properties (single spline selection only).
    if (selectedIds.size() == 1) {
        auto* splineEnt = dynamic_cast<const draft::DraftSpline*>(first);
        if (splineEnt) {
            m_splinePointCountLabel->setText(QString::number(splineEnt->controlPointCount()));
            m_splineClosedCombo->setCurrentIndex(splineEnt->closed() ? 1 : 0);
            m_splineClosedCombo->setEnabled(!splineEnt->hasKnots());
            m_splinePropsWidget->show();
        } else {
            m_splinePropsWidget->hide();
        }
    } else {
        m_splinePropsWidget->hide();
    }

    // Hatch entity properties (single hatch selection only).
    if (selectedIds.size() == 1) {
        auto* hatchEnt = dynamic_cast<const draft::DraftHatch*>(first);
        if (hatchEnt) {
            m_hatchPatternCombo->setCurrentIndex(static_cast<int>(hatchEnt->pattern()));
            m_hatchAngleSpin->setValue(hatchEnt->angle() * math::kRadToDeg);
            m_hatchSpacingSpin->setValue(hatchEnt->spacing());
            m_hatchPropsWidget->show();
        } else {
            m_hatchPropsWidget->hide();
        }
    } else {
        m_hatchPropsWidget->hide();
    }

    // Ellipse entity properties (single ellipse selection only).
    if (selectedIds.size() == 1) {
        auto* ellipseEnt = dynamic_cast<const draft::DraftEllipse*>(first);
        if (ellipseEnt) {
            m_ellipseSemiMajorSpin->setValue(ellipseEnt->semiMajor());
            m_ellipseSemiMinorSpin->setValue(ellipseEnt->semiMinor());
            m_ellipseRotationSpin->setValue(ellipseEnt->rotation() * math::kRadToDeg);
            m_ellipsePropsWidget->show();
        } else {
            m_ellipsePropsWidget->hide();
        }
    } else {
        m_ellipsePropsWidget->hide();
    }

    // Geometry (single line, circle or arc).
    const bool one = selectedIds.size() == 1;
    const auto* lineEnt = one ? dynamic_cast<const draft::DraftLine*>(first) : nullptr;
    const auto* circleEnt = one ? dynamic_cast<const draft::DraftCircle*>(first) : nullptr;
    const auto* arcEnt = one ? dynamic_cast<const draft::DraftArc*>(first) : nullptr;
    if (lineEnt) {
        const math::Vec2 d = lineEnt->end() - lineEnt->start();
        m_lineStartX->setValue(lineEnt->start().x);
        m_lineStartY->setValue(lineEnt->start().y);
        m_lineEndX->setValue(lineEnt->end().x);
        m_lineEndY->setValue(lineEnt->end().y);
        m_lineLength->setValue(d.length());
        m_lineAngle->setValue(std::atan2(d.y, d.x) * math::kRadToDeg);
    }
    if (circleEnt) {
        m_circleCenterX->setValue(circleEnt->center().x);
        m_circleCenterY->setValue(circleEnt->center().y);
        m_circleRadius->setValue(circleEnt->radius());
    }
    if (arcEnt) {
        m_arcCenterX->setValue(arcEnt->center().x);
        m_arcCenterY->setValue(arcEnt->center().y);
        m_arcRadius->setValue(arcEnt->radius());
        m_arcStartAngle->setValue(arcEnt->startAngle() * math::kRadToDeg);
        m_arcEndAngle->setValue(arcEnt->endAngle() * math::kRadToDeg);
    }
    m_lineGeomWidget->setVisible(lineEnt != nullptr);
    m_circleGeomWidget->setVisible(circleEnt != nullptr);
    m_arcGeomWidget->setVisible(arcEnt != nullptr);

    // Constraint info.
    updateConstraintList();

    m_updatingUI = false;
}

void PropertyPanel::onGeometryEdited() {
    if (m_updatingUI || m_currentIds.size() != 1) return;
    auto* viewport = m_mainWindow->findChild<ViewportWidget*>();
    if (!viewport || !viewport->document()) return;
    doc::Document& document = *viewport->document();
    draft::DraftDocument& drawing = document.activeDrawing();
    const auto current = drawing.sharedEntity(m_currentIds.front());
    if (!current) return;

    // The entity with the one field that was entered changed. The others are
    // taken from the entity, not from their fields, which show only four
    // decimals: an untouched value is never rounded by an edit of another.
    std::shared_ptr<draft::DraftEntity> after = current->clone();
    after->setId(current->id());
    const QObject* changed = sender();
    const auto entered = [changed](const QDoubleSpinBox* spin, double actual) {
        return changed == spin ? spin->value() : actual;
    };
    if (auto* line = dynamic_cast<draft::DraftLine*>(after.get())) {
        const math::Vec2 start(entered(m_lineStartX, line->start().x),
                               entered(m_lineStartY, line->start().y));
        math::Vec2 end(entered(m_lineEndX, line->end().x), entered(m_lineEndY, line->end().y));
        // Length and angle move the end; the start stays. A line with no
        // length (a grip dragged onto the other end) takes its direction, or
        // its length, from the other field.
        const math::Vec2 d = line->end() - line->start();
        const bool hasLength = d.length() > 1e-12;
        if (changed == m_lineLength) {
            const double a = m_lineAngle->value() * math::kDegToRad;
            const math::Vec2 along =
                hasLength ? d * (1.0 / d.length()) : math::Vec2(std::cos(a), std::sin(a));
            end = start + along * m_lineLength->value();
        } else if (changed == m_lineAngle) {
            const double a = m_lineAngle->value() * math::kDegToRad;
            const double length = hasLength ? d.length() : m_lineLength->value();
            end = start + math::Vec2(std::cos(a), std::sin(a)) * length;
        }
        if (end.distanceTo(start) < 1e-9) return;  // a line has length
        line->setStart(start);
        line->setEnd(end);
    } else if (auto* circle = dynamic_cast<draft::DraftCircle*>(after.get())) {
        circle->setCenter(math::Vec2(entered(m_circleCenterX, circle->center().x),
                                     entered(m_circleCenterY, circle->center().y)));
        circle->setRadius(entered(m_circleRadius, circle->radius()));
    } else if (auto* arc = dynamic_cast<draft::DraftArc*>(after.get())) {
        arc->setCenter(math::Vec2(entered(m_arcCenterX, arc->center().x),
                                  entered(m_arcCenterY, arc->center().y)));
        arc->setRadius(entered(m_arcRadius, arc->radius()));
        // An arc keeps its angles in [0, 2π): what it contains, its picking
        // and its bounds depend on it.
        if (changed == m_arcStartAngle) {
            arc->setStartAngle(math::normalizeAngle(m_arcStartAngle->value() * math::kDegToRad));
        }
        if (changed == m_arcEndAngle) {
            arc->setEndAngle(math::normalizeAngle(m_arcEndAngle->value() * math::kDegToRad));
        }
    } else {
        return;
    }

    // As a grip drag does it: the change is made, then the command records
    // before and after, and solves the constraints on what moved.
    std::shared_ptr<draft::DraftEntity> before = current->clone();
    before->setId(current->id());
    std::shared_ptr<draft::DraftEntity> placed = after->clone();
    placed->setId(current->id());
    drawing.replaceEntity(current->id(), placed);
    document.undoStack().push(std::make_unique<doc::GripMoveCommand>(
        drawing, current->id(), before, after, document.activeConstraints(),
        document.variableResolver()));
    viewport->update();
    // The constraints may have moved it on: show where it is.
    updateForSelection(m_currentIds);
}

void PropertyPanel::onLayerChanged(int index) {
    if (m_updatingUI || m_currentIds.empty() || index < 0) return;

    auto* viewport = m_mainWindow->findChild<ViewportWidget*>();
    if (!viewport || !viewport->document()) return;

    std::string newLayer = m_layerCombo->itemText(index).toStdString();
    auto cmd = std::make_unique<doc::ChangeEntityLayerCommand>(
        viewport->document()->activeDrawing(), m_currentIds, newLayer);
    viewport->document()->undoStack().push(std::move(cmd));
    viewport->update();
}

void PropertyPanel::onColorClicked() {
    if (m_currentIds.empty()) return;

    auto* viewport = m_mainWindow->findChild<ViewportWidget*>();
    if (!viewport || !viewport->document()) return;

    QColor initial(Qt::white);
    // Find current color of first entity.
    if (const auto e = viewport->document()->activeDrawing().sharedEntity(m_currentIds.front())) {
        uint32_t c = e->color();
        if (c != 0x00000000) {
            initial = QColor((c >> 16) & 0xFF, (c >> 8) & 0xFF, c & 0xFF);
        }
    }

    QColor color = QColorDialog::getColor(initial, this, tr("Entity Color"));
    if (!color.isValid()) return;

    uint32_t argb = 0xFF000000u | (static_cast<uint32_t>(color.red()) << 16) |
                    (static_cast<uint32_t>(color.green()) << 8) |
                    static_cast<uint32_t>(color.blue());

    auto cmd = std::make_unique<doc::ChangeEntityColorCommand>(
        viewport->document()->activeDrawing(), m_currentIds, argb);
    viewport->document()->undoStack().push(std::move(cmd));

    m_colorButton->setStyleSheet(QString("background-color: rgb(%1,%2,%3); border: 1px solid #555;")
                                     .arg(color.red())
                                     .arg(color.green())
                                     .arg(color.blue()));
    viewport->update();
}

void PropertyPanel::onByLayerColorClicked() {
    if (m_currentIds.empty()) return;

    auto* viewport = m_mainWindow->findChild<ViewportWidget*>();
    if (!viewport || !viewport->document()) return;

    auto cmd = std::make_unique<doc::ChangeEntityColorCommand>(
        viewport->document()->activeDrawing(), m_currentIds, 0x00000000u);
    viewport->document()->undoStack().push(std::move(cmd));

    m_colorButton->setStyleSheet("background-color: #808080; border: 1px solid #555;");
    viewport->update();
}

void PropertyPanel::onLineWidthChanged(double value) {
    if (m_updatingUI || m_currentIds.empty()) return;

    auto* viewport = m_mainWindow->findChild<ViewportWidget*>();
    if (!viewport || !viewport->document()) return;

    auto cmd = std::make_unique<doc::ChangeEntityLineWidthCommand>(
        viewport->document()->activeDrawing(), m_currentIds, value);
    viewport->document()->undoStack().push(std::move(cmd));
    viewport->update();
}

void PropertyPanel::onLineTypeChanged(int index) {
    if (m_updatingUI || m_currentIds.empty()) return;
    if (index < 0 || index > 7) return;

    auto* viewport = m_mainWindow->findChild<ViewportWidget*>();
    if (!viewport || !viewport->document()) return;

    auto cmd = std::make_unique<doc::ChangeEntityLineTypeCommand>(
        viewport->document()->activeDrawing(), m_currentIds, index);
    viewport->document()->undoStack().push(std::move(cmd));
    viewport->update();
}

void PropertyPanel::onTextOverrideChanged() {
    if (m_updatingUI || m_currentIds.size() != 1) return;

    auto* viewport = m_mainWindow->findChild<ViewportWidget*>();
    if (!viewport || !viewport->document()) return;

    std::string newText = m_textOverrideEdit->text().toStdString();
    auto cmd = std::make_unique<doc::ChangeTextOverrideCommand>(
        viewport->document()->activeDrawing(), m_currentIds.front(), newText);
    viewport->document()->undoStack().push(std::move(cmd));
    viewport->update();
}

void PropertyPanel::updateConstraintList() {
    m_constraintList->clear();
    m_deleteConstraintBtn->setEnabled(false);

    auto* viewport = m_mainWindow->findChild<ViewportWidget*>();
    if (!viewport || !viewport->document() || m_currentIds.empty()) {
        m_constraintWidget->hide();
        return;
    }

    auto& cstrSys = viewport->document()->activeConstraints();
    bool hasConstraints = false;

    for (uint64_t entityId : m_currentIds) {
        auto constrs = cstrSys.constraintsForEntity(entityId);
        for (const auto* c : constrs) {
            QString text =
                QString("[%1] %2").arg(c->id()).arg(QString::fromStdString(c->typeName()));
            if (c->hasDimensionalValue()) {
                text += QString(" = %1").arg(c->dimensionalValue(), 0, 'f', 4);
            }
            // Avoid duplicates if constraint references multiple selected entities.
            bool found = false;
            for (int i = 0; i < m_constraintList->count(); ++i) {
                if (m_constraintList->item(i)->data(Qt::UserRole).toULongLong() == c->id()) {
                    found = true;
                    break;
                }
            }
            if (!found) {
                auto* item = new QListWidgetItem(text);
                item->setData(Qt::UserRole, QVariant::fromValue<quint64>(c->id()));
                m_constraintList->addItem(item);
                hasConstraints = true;
            }
        }
    }

    if (hasConstraints) {
        m_constraintWidget->show();
    } else {
        m_constraintWidget->hide();
    }
}

void PropertyPanel::onDeleteConstraint() {
    auto* viewport = m_mainWindow->findChild<ViewportWidget*>();
    if (!viewport || !viewport->document()) return;

    auto* item = m_constraintList->currentItem();
    if (!item) return;

    uint64_t constraintId = item->data(Qt::UserRole).toULongLong();
    auto cmd = std::make_unique<doc::RemoveConstraintCommand>(
        viewport->document()->activeConstraints(), constraintId);
    viewport->document()->undoStack().push(std::move(cmd));
    viewport->update();

    // Refresh the list.
    updateConstraintList();
}

void PropertyPanel::onBlockRotationChanged(double value) {
    if (m_updatingUI || m_currentIds.size() != 1) return;

    auto* viewport = m_mainWindow->findChild<ViewportWidget*>();
    if (!viewport || !viewport->document()) return;

    double radians = value * math::kDegToRad;
    auto cmd = std::make_unique<doc::ChangeBlockRefRotationCommand>(
        viewport->document()->activeDrawing(), m_currentIds.front(), radians);
    viewport->document()->undoStack().push(std::move(cmd));
    viewport->update();
}

void PropertyPanel::onBlockScaleChanged(double value) {
    if (m_updatingUI || m_currentIds.size() != 1) return;
    if (std::abs(value) < 1e-6) return;  // Prevent zero scale.

    auto* viewport = m_mainWindow->findChild<ViewportWidget*>();
    if (!viewport || !viewport->document()) return;

    auto cmd = std::make_unique<doc::ChangeBlockRefScaleCommand>(
        viewport->document()->activeDrawing(), m_currentIds.front(), value);
    viewport->document()->undoStack().push(std::move(cmd));
    viewport->update();
}

bool PropertyPanel::eventFilter(QObject* watched, QEvent* event) {
    if (watched == m_textContentEdit && event->type() == QEvent::FocusOut) {
        onTextContentChanged();
    }
    return QDockWidget::eventFilter(watched, event);
}

void PropertyPanel::onTextContentChanged() {
    if (m_updatingUI || m_currentIds.size() != 1) return;

    auto* viewport = m_mainWindow->findChild<ViewportWidget*>();
    if (!viewport || !viewport->document()) return;

    std::string newText = m_textContentEdit->toPlainText().toStdString();
    // Leaving the field is not an edit: only a changed text is.
    const auto* current = dynamic_cast<const draft::DraftText*>(
        viewport->document()->activeDrawing().findEntity(m_currentIds.front()));
    if (current == nullptr || current->text() == newText) return;
    auto cmd = std::make_unique<doc::ChangeTextContentCommand>(
        viewport->document()->activeDrawing(), m_currentIds.front(), newText);
    viewport->document()->undoStack().push(std::move(cmd));
    viewport->update();
}

void PropertyPanel::onTextHeightChanged(double value) {
    if (m_updatingUI || m_currentIds.size() != 1) return;

    auto* viewport = m_mainWindow->findChild<ViewportWidget*>();
    if (!viewport || !viewport->document()) return;

    auto cmd = std::make_unique<doc::ChangeTextHeightCommand>(viewport->document()->activeDrawing(),
                                                              m_currentIds.front(), value);
    viewport->document()->undoStack().push(std::move(cmd));
    viewport->update();
}

void PropertyPanel::onTextRotationChanged(double value) {
    if (m_updatingUI || m_currentIds.size() != 1) return;

    auto* viewport = m_mainWindow->findChild<ViewportWidget*>();
    if (!viewport || !viewport->document()) return;

    double radians = value * math::kDegToRad;
    auto cmd = std::make_unique<doc::ChangeTextRotationCommand>(
        viewport->document()->activeDrawing(), m_currentIds.front(), radians);
    viewport->document()->undoStack().push(std::move(cmd));
    viewport->update();
}

void PropertyPanel::onTextAlignmentChanged(int index) {
    if (m_updatingUI || m_currentIds.size() != 1) return;
    if (index < 0 || index > 2) return;

    auto* viewport = m_mainWindow->findChild<ViewportWidget*>();
    if (!viewport || !viewport->document()) return;

    auto cmd = std::make_unique<doc::ChangeTextAlignmentCommand>(
        viewport->document()->activeDrawing(), m_currentIds.front(), index);
    viewport->document()->undoStack().push(std::move(cmd));
    viewport->update();
}

void PropertyPanel::onSplineClosedChanged(int index) {
    if (m_updatingUI || m_currentIds.size() != 1) return;
    if (index < 0 || index > 1) return;

    auto* viewport = m_mainWindow->findChild<ViewportWidget*>();
    if (!viewport || !viewport->document()) return;

    bool closed = (index == 1);
    auto cmd = std::make_unique<doc::ChangeSplineClosedCommand>(
        viewport->document()->activeDrawing(), m_currentIds.front(), closed);
    viewport->document()->undoStack().push(std::move(cmd));
    viewport->update();
}

void PropertyPanel::onHatchPatternChanged(int index) {
    if (m_updatingUI || m_currentIds.size() != 1) return;
    if (index < 0 || index > 2) return;

    auto* viewport = m_mainWindow->findChild<ViewportWidget*>();
    if (!viewport || !viewport->document()) return;

    auto cmd = std::make_unique<doc::ChangeHatchPatternCommand>(
        viewport->document()->activeDrawing(), m_currentIds.front(), index);
    viewport->document()->undoStack().push(std::move(cmd));
    viewport->update();
}

void PropertyPanel::onHatchAngleChanged(double value) {
    if (m_updatingUI || m_currentIds.size() != 1) return;

    auto* viewport = m_mainWindow->findChild<ViewportWidget*>();
    if (!viewport || !viewport->document()) return;

    double radians = value * math::kDegToRad;
    auto cmd = std::make_unique<doc::ChangeHatchAngleCommand>(viewport->document()->activeDrawing(),
                                                              m_currentIds.front(), radians);
    viewport->document()->undoStack().push(std::move(cmd));
    viewport->update();
}

void PropertyPanel::onHatchSpacingChanged(double value) {
    if (m_updatingUI || m_currentIds.size() != 1) return;
    if (value < 0.01) return;

    auto* viewport = m_mainWindow->findChild<ViewportWidget*>();
    if (!viewport || !viewport->document()) return;

    auto cmd = std::make_unique<doc::ChangeHatchSpacingCommand>(
        viewport->document()->activeDrawing(), m_currentIds.front(), value);
    viewport->document()->undoStack().push(std::move(cmd));
    viewport->update();
}

void PropertyPanel::onEllipseSemiMajorChanged(double value) {
    if (m_updatingUI || m_currentIds.size() != 1) return;
    if (value < 0.001) return;

    auto* viewport = m_mainWindow->findChild<ViewportWidget*>();
    if (!viewport || !viewport->document()) return;

    auto cmd = std::make_unique<doc::ChangeEllipseSemiMajorCommand>(
        viewport->document()->activeDrawing(), m_currentIds.front(), value);
    viewport->document()->undoStack().push(std::move(cmd));
    viewport->update();
}

void PropertyPanel::onEllipseSemiMinorChanged(double value) {
    if (m_updatingUI || m_currentIds.size() != 1) return;
    if (value < 0.001) return;

    auto* viewport = m_mainWindow->findChild<ViewportWidget*>();
    if (!viewport || !viewport->document()) return;

    auto cmd = std::make_unique<doc::ChangeEllipseSemiMinorCommand>(
        viewport->document()->activeDrawing(), m_currentIds.front(), value);
    viewport->document()->undoStack().push(std::move(cmd));
    viewport->update();
}

void PropertyPanel::onEllipseRotationChanged(double value) {
    if (m_updatingUI || m_currentIds.size() != 1) return;

    auto* viewport = m_mainWindow->findChild<ViewportWidget*>();
    if (!viewport || !viewport->document()) return;

    double radians = value * math::kDegToRad;
    auto cmd = std::make_unique<doc::ChangeEllipseRotationCommand>(
        viewport->document()->activeDrawing(), m_currentIds.front(), radians);
    viewport->document()->undoStack().push(std::move(cmd));
    viewport->update();
}

}  // namespace hz::ui
