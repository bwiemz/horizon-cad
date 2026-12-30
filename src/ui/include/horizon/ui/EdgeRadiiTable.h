#pragma once

#include <QString>
#include <QWidget>
#include <optional>
#include <vector>

#include "horizon/document/FeatureTree.h"
#include "horizon/math/Units.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/EdgeWay.h"
#include "horizon/topology/TopologyID.h"

class QTableWidget;

namespace hz::topo {
class Solid;
}  // namespace hz::topo

namespace hz::ui {

class QuantitySpinBox;

/// The radii along the edges of a fillet: for each edge one where it starts and one where it ends,
/// each saying where that is on the part, and any number on the way. A radius nobody has typed is
/// the fillet's own. What is typed for an edge is kept while the edge is not shown.
///
/// Each field has an object name, by the edge's place among those shown, from 1: "radius1Start",
/// "radius1Stop", "radius1Step1" and "radius1Step1Place" on the way; "radius1Add" adds one there,
/// and "radius1Step1Remove" takes it away.
class EdgeRadiiTable : public QWidget {
    Q_OBJECT

public:
    /// @p solid's edges, in the order of edgesOf(); it is not used later on.
    EdgeRadiiTable(const topo::Solid& solid, math::LengthUnit unit, QWidget* parent = nullptr);

    /// The fillet's own radius, in millimetres.
    void setRadius(double mm);
    /// Show those of the edges in @p rows, in edgesOf().
    void showEdges(std::vector<int> rows);

    /// The radii of those of the edges shown that are not to have the fillet's own all along.
    std::vector<doc::EdgeRadii> radii() const;

private:
    struct Stop {
        double at = 0.0;
        double radius = 0.0;
    };
    struct Edge {
        topo::TopologyID id;
        model::EdgeWay way;
        QString text;
        math::Vec3 from, to;
        bool isClosed = false;    ///< it ends where it starts, with the radius it starts with
        bool isInPieces = false;  ///< and so has one radius
        // What is typed.
        std::optional<double> start, stop;
        std::vector<Stop> between;
    };

    void fill();
    void addTitle(const Edge& edge);
    /// A row that says @p where along @p edge it is, and its number field for the radius there.
    /// It shows @p typed, or else follows the fillet's own.
    QuantitySpinBox* addRadius(const Edge& edge, const QString& where, const QString& name,
                               const QString& spoken, std::optional<double> typed);
    void addStep(int row, std::size_t step);
    /// The radius of @p edge at @p at, between those beside it.
    double radiusAt(const Edge& edge, double at) const;
    /// Give @p edge one more radius, half-way along the longest stretch without.
    void addBetween(Edge& edge);

    std::vector<Edge> m_edges;
    std::vector<int> m_shown;
    std::vector<QuantitySpinBox*> m_following;  ///< the fields that show the fillet's own radius
    math::LengthUnit m_unit;
    double m_radius = 1.0;
    QTableWidget* m_table;
};

}  // namespace hz::ui
