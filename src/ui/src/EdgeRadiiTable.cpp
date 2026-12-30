#include "horizon/ui/EdgeRadiiTable.h"

#include <QDoubleSpinBox>
#include <QHeaderView>
#include <QLabel>
#include <QRegularExpression>
#include <QSignalBlocker>
#include <QTableWidget>
#include <QToolButton>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <utility>

#include "horizon/modeling/PartPicks.h"
#include "horizon/topology/Solid.h"
#include "horizon/ui/FeatureForm.h"
#include "horizon/ui/ModelPicks.h"
#include "horizon/ui/QuantitySpinBox.h"

namespace hz::ui {

namespace {

enum Column { kWhere = 0, kPlace = 1, kRadius = 2, kButton = 3, kColumns = 4 };

constexpr double kLeast = 0.001;  ///< a radius, and how far a place is from an end
constexpr double kMost = 1e6;
constexpr int kPlaceDecimals = 3;          ///< a place's, as shown
constexpr double kPlacesPerEdge = 1000.0;  ///< as many as they tell apart

}  // namespace

EdgeRadiiTable::EdgeRadiiTable(const topo::Solid& solid, math::LengthUnit unit, QWidget* parent)
    : QWidget(parent), m_unit(unit), m_table(new QTableWidget(0, kColumns, this)) {
    const PickList listed = edgesOf(solid);
    const std::vector<model::EdgePick> picks = model::edgePicks(solid);
    for (std::size_t i = 0; i < picks.size(); ++i) {
        const model::EdgePick& pick = picks[i];
        Edge& edge = m_edges.emplace_back();
        edge.id = listed.ids[i];
        edge.way = model::edgeWayOf(*pick.edges.front());
        edge.text = listed.items[i].first;
        edge.from = pick.from;
        edge.to = pick.to;
        edge.isInPieces = pick.edges.size() > 1;
        edge.isClosed = !edge.isInPieces && pick.from.distanceTo(pick.to) < 1e-9;
    }

    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);
    auto* note =
        new QLabel(tr("Between two places the radius changes evenly. A place on the way is "
                      "the part of the edge's length before it: 0 is its start, 1 its "
                      "end."),
                   this);
    note->setWordWrap(true);
    layout->addWidget(note);
    layout->addWidget(m_table);

    m_table->setObjectName(QStringLiteral("radii"));
    m_table->setAccessibleName(tr("Radii along the edges"));
    m_table->setHorizontalHeaderLabels({tr("Where"), tr("Place"), tr("Radius"), QString()});
    m_table->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    m_table->horizontalHeader()->setSectionResizeMode(kWhere, QHeaderView::Stretch);
    m_table->verticalHeader()->hide();
    m_table->verticalHeader()->setDefaultSectionSize(
        QuantitySpinBox(QuantitySpinBox::Kind::Length, unit, 3).sizeHint().height() + 2);
    m_table->setSelectionMode(QAbstractItemView::NoSelection);
    m_table->setEditTriggers(QAbstractItemView::NoEditTriggers);
    m_table->setTabKeyNavigation(false);  // Tab goes from field to field
    m_table->setMinimumSize(420, 180);
}

void EdgeRadiiTable::setRadius(double mm) {
    m_radius = mm;
    for (QuantitySpinBox* spin : m_following) {
        const QSignalBlocker quiet(spin);
        spin->setValue(mm);
    }
}

void EdgeRadiiTable::showEdges(std::vector<int> rows) {
    if (rows == m_shown) return;
    m_shown = std::move(rows);
    fill();
}

double EdgeRadiiTable::radiusAt(const Edge& edge, double at) const {
    Stop before{0.0, edge.start.value_or(m_radius)};
    Stop after{1.0, edge.isClosed ? before.radius : edge.stop.value_or(m_radius)};
    for (const Stop& stop : edge.between) {
        if (stop.at <= at && stop.at >= before.at) before = stop;
        if (stop.at >= at && stop.at <= after.at) after = stop;
    }
    if (!(after.at > before.at)) return before.radius;
    const double part = (at - before.at) / (after.at - before.at);
    return before.radius + (after.radius - before.radius) * part;
}

void EdgeRadiiTable::addBetween(Edge& edge) {
    std::vector<double> places = {0.0, 1.0};
    for (const Stop& stop : edge.between) places.push_back(stop.at);
    std::sort(places.begin(), places.end());
    double at = 0.5, longest = 0.0;
    for (std::size_t i = 0; i + 1 < places.size(); ++i) {
        // The first of those as long as each other, whatever the rounding of the places says.
        if (places[i + 1] - places[i] > longest + 1e-9) {
            longest = places[i + 1] - places[i];
            at = (places[i] + places[i + 1]) / 2;
        }
    }
    // To the places its field shows, and the radius there: what is made is what is shown.
    at = std::round(at * kPlacesPerEdge) / kPlacesPerEdge;
    edge.between.push_back({at, radiusAt(edge, at)});
}

void EdgeRadiiTable::addTitle(const Edge& edge) {
    const int row = m_table->rowCount();
    m_table->insertRow(row);
    auto* title = new QTableWidgetItem(edge.text);
    QFont bold = title->font();
    bold.setBold(true);
    title->setFont(bold);
    title->setToolTip(QString::fromStdString(edge.id.tag()));
    m_table->setItem(row, kWhere, title);
    m_table->setSpan(row, 0, 1, kColumns);
}

QuantitySpinBox* EdgeRadiiTable::addRadius(const Edge& edge, const QString& where,
                                           const QString& name, const QString& spoken,
                                           std::optional<double> typed) {
    const int row = m_table->rowCount();
    m_table->insertRow(row);
    m_table->setItem(row, kWhere, new QTableWidgetItem(where));
    auto* spin = new QuantitySpinBox(QuantitySpinBox::Kind::Length, m_unit, 3, m_table);
    spin->setObjectName(name);
    spin->setAccessibleName(spoken);
    spin->setAccessibleDescription(edge.text);
    spin->setRange(kLeast, kMost);
    spin->setValue(typed.value_or(m_radius));
    m_table->setCellWidget(row, kRadius, spin);
    if (!typed) {
        m_following.push_back(spin);
        // Typed now, it is its own.
        connect(spin, &QDoubleSpinBox::valueChanged, this, [this, spin] {
            m_following.erase(std::remove(m_following.begin(), m_following.end(), spin),
                              m_following.end());
        });
    }
    return spin;
}

void EdgeRadiiTable::addStep(int index, std::size_t step) {
    const Edge& edge = m_edges[static_cast<std::size_t>(index)];
    const auto number =
        std::distance(m_shown.begin(), std::find(m_shown.begin(), m_shown.end(), index)) + 1;
    const QString name = QStringLiteral("radius%1Step%2").arg(number).arg(step + 1);
    const auto stopOf = [this, index, step]() -> Stop& {
        return m_edges[static_cast<std::size_t>(index)].between[step];
    };
    QuantitySpinBox* radius =
        addRadius(edge, tr("on the way"), name, tr("Radius on the way"), stopOf().radius);
    connect(radius, &QDoubleSpinBox::valueChanged, this,
            [stopOf](double value) { stopOf().radius = value; });

    const int row = m_table->rowCount() - 1;
    auto* place = new QDoubleSpinBox(m_table);
    place->setObjectName(name + QStringLiteral("Place"));
    place->setAccessibleName(tr("Place on the way, from 0 to 1"));
    place->setAccessibleDescription(edge.text);
    place->setDecimals(kPlaceDecimals);
    place->setSingleStep(0.05);
    place->setRange(kLeast, 1.0 - kLeast);
    place->setValue(stopOf().at);
    connect(place, &QDoubleSpinBox::valueChanged, this,
            [stopOf](double value) { stopOf().at = value; });
    m_table->setCellWidget(row, kPlace, place);

    auto* remove = new QToolButton(m_table);
    remove->setObjectName(name + QStringLiteral("Remove"));
    remove->setText(QStringLiteral("−"));
    remove->setToolTip(tr("Remove this place"));
    remove->setAccessibleName(remove->toolTip());
    remove->setAccessibleDescription(edge.text);
    connect(remove, &QToolButton::clicked, this, [this, index, step, number] {
        std::vector<Stop>& between = m_edges[static_cast<std::size_t>(index)].between;
        between.erase(between.begin() + static_cast<std::ptrdiff_t>(step));
        fill();
        if (auto* add = findChild<QToolButton*>(QStringLiteral("radius%1Add").arg(number))) {
            add->setFocus();
        }
    });
    m_table->setCellWidget(row, kButton, remove);
}

void EdgeRadiiTable::fill() {
    // The fields are deleted once what they are doing is done, and are not to be found until then.
    for (QWidget* field :
         m_table->findChildren<QWidget*>(QRegularExpression(QStringLiteral("^radius[0-9]")))) {
        field->setObjectName(QString());
    }
    m_following.clear();
    m_table->clearSpans();
    m_table->setRowCount(0);
    int number = 0;
    for (const int index : m_shown) {
        const Edge& edge = m_edges[static_cast<std::size_t>(index)];
        const auto own = [this, index]() -> Edge& {
            return m_edges[static_cast<std::size_t>(index)];
        };
        const QString name = QStringLiteral("radius%1").arg(++number);
        const QString from = formatPoint(edge.from), to = formatPoint(edge.to);
        addTitle(edge);
        if (edge.isInPieces) {
            addRadius(edge, tr("all along: it is in pieces"), name + QStringLiteral("Start"),
                      tr("Radius"), std::nullopt)
                ->setEnabled(false);
            continue;
        }
        QuantitySpinBox* start = addRadius(
            edge, (edge.isClosed ? tr("start and end, %1") : tr("start, %1")).arg(from),
            name + QStringLiteral("Start"), tr("Radius at the start, %1").arg(from), edge.start);
        connect(start, &QDoubleSpinBox::valueChanged, this,
                [own](double value) { own().start = value; });
        const int row = m_table->rowCount() - 1;
        m_table->setItem(row, kPlace, new QTableWidgetItem(QStringLiteral("0")));
        auto* add = new QToolButton(m_table);
        add->setObjectName(name + QStringLiteral("Add"));
        add->setText(QStringLiteral("+"));
        add->setToolTip(tr("Add a place on the way"));
        add->setAccessibleName(add->toolTip());
        add->setAccessibleDescription(edge.text);
        connect(add, &QToolButton::clicked, this, [this, own, name] {
            addBetween(own());
            const std::size_t count = own().between.size();
            fill();
            if (auto* place =
                    findChild<QDoubleSpinBox*>(name + QStringLiteral("Step%1Place").arg(count))) {
                place->setFocus();
            }
        });
        m_table->setCellWidget(row, kButton, add);
        for (std::size_t step = 0; step < edge.between.size(); ++step) addStep(index, step);
        if (edge.isClosed) continue;
        QuantitySpinBox* stop =
            addRadius(edge, tr("end, %1").arg(to), name + QStringLiteral("Stop"),
                      tr("Radius at the end, %1").arg(to), edge.stop);
        connect(stop, &QDoubleSpinBox::valueChanged, this,
                [own](double value) { own().stop = value; });
        m_table->setItem(m_table->rowCount() - 1, kPlace,
                         new QTableWidgetItem(QStringLiteral("1")));
    }
}

std::vector<doc::EdgeRadii> EdgeRadiiTable::radii() const {
    std::vector<doc::EdgeRadii> all;
    for (const int index : m_shown) {
        const Edge& edge = m_edges[static_cast<std::size_t>(index)];
        if (edge.isInPieces) continue;
        const double start = edge.start.value_or(m_radius);
        std::vector<model::exact::RadiusAt> along = {{0.0, start}};
        for (const Stop& stop : edge.between) along.push_back({stop.at, stop.radius});
        along.push_back({1.0, edge.isClosed ? start : edge.stop.value_or(m_radius)});
        const bool isPlain = std::all_of(along.begin(), along.end(),
                                         [this](const auto& at) { return at.radius == m_radius; });
        if (!isPlain) all.push_back({edge.id, edge.way, std::move(along)});
    }
    return all;
}

}  // namespace hz::ui
