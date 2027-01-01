#include "horizon/ui/ModelPicks.h"

#include <QComboBox>
#include <QCoreApplication>
#include <QListWidget>
#include <algorithm>
#include <cmath>
#include <map>
#include <regex>
#include <set>
#include <string>

#include "horizon/document/FeatureTree.h"
#include "horizon/modeling/FacePlane.h"
#include "horizon/modeling/MateGeometry.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/PartPicks.h"
#include "horizon/topology/Solid.h"
#include "horizon/ui/FeatureForm.h"

namespace hz::ui {

namespace {

/// A message of the window's (hz::ui::MainWindow), where these were first.
QString said(const char* text) {
    return QCoreApplication::translate("hz::ui::MainWindow", text);
}

/// The names of a fillet's radii along an edge, and of their places, by the edge's number and
/// theirs (FilletFeature::parameters).
const std::regex& radiusAlong() {
    static const std::regex names("radius([0-9]{1,9})(Start|Stop|Step([0-9]+)(Place)?)");
    return names;
}

/// What an edge is, and where.
QString edgeText(const model::EdgePick& edge) {
    const QString from = formatPoint(edge.from), to = formatPoint(edge.to);
    const auto pieces = static_cast<int>(edge.edges.size());
    if (!edge.isExact()) {
        if (pieces > 1) {
            return said(QT_TRANSLATE_NOOP("hz::ui::MainWindow", "a curve of %1 pieces, from %2"))
                .arg(pieces)
                .arg(from);
        }
        return from + QStringLiteral(" – ") + to;
    }
    if (edge.frame && edge.frame->kind == model::MateFrameKind::Circle) {
        const bool isClosed = pieces == 1 && (edge.to - edge.from).length() < 1e-9;
        const QString radius = QString::number(edge.frame->radius, 'g', 6);
        if (isClosed) {
            return said(QT_TRANSLATE_NOOP("hz::ui::MainWindow", "a circle of radius %1 around %2"))
                .arg(radius, formatPoint(edge.frame->origin));
        }
        if (pieces == 1) {
            return said(QT_TRANSLATE_NOOP("hz::ui::MainWindow", "an arc of radius %1, %2 – %3"))
                .arg(radius, from, to);
        }
    }
    if (pieces > 1) {
        return said(QT_TRANSLATE_NOOP("hz::ui::MainWindow", "%1 edges of two faces, from %2"))
            .arg(pieces)
            .arg(from);
    }
    if (edge.isStraight) return from + QStringLiteral(" – ") + to;
    return said(QT_TRANSLATE_NOOP("hz::ui::MainWindow", "a curve, %1 – %2")).arg(from, to);
}

/// What a face is, and where.
QString faceText(const model::FacePick& face) {
    const QString middle = formatPoint(face.middle);
    if (const model::MateFrame* plane = face.plane()) {
        return said(QT_TRANSLATE_NOOP("hz::ui::MainWindow", "facing %1 at %2"))
            .arg(formatPoint(plane->direction), middle);
    }
    if (face.isExact() && face.frame) {
        const QString radius = QString::number(face.frame->radius, 'g', 6);
        switch (face.frame->kind) {
            case model::MateFrameKind::Cylindrical:
                return said(QT_TRANSLATE_NOOP("hz::ui::MainWindow",
                                              "a cylinder of radius %1, at %2"))
                    .arg(radius, middle);
            case model::MateFrameKind::Spherical:
                return said(QT_TRANSLATE_NOOP("hz::ui::MainWindow", "a sphere of radius %1, at %2"))
                    .arg(radius, middle);
            case model::MateFrameKind::Conical:
                return said(QT_TRANSLATE_NOOP("hz::ui::MainWindow", "a cone, at %1")).arg(middle);
            default:
                break;
        }
    }
    if (face.faces.size() > 1) {
        return said(
                   QT_TRANSLATE_NOOP("hz::ui::MainWindow", "a curved face of %1 facets, around %2"))
            .arg(static_cast<int>(face.faces.size()))
            .arg(middle);
    }
    return said(QT_TRANSLATE_NOOP("hz::ui::MainWindow", "a curved face, at %1")).arg(middle);
}

}  // namespace

PickList edgesOf(const topo::Solid& solid) {
    PickList list;
    for (const model::EdgePick& edge : model::edgePicks(solid)) {
        list.ids.push_back(topo::TopologyID::fromTag(edge.name));
        list.items.emplace_back(edgeText(edge), QString::fromStdString(edge.name));
    }
    return list;
}

PickList facesOf(const topo::Solid& solid) {
    PickList list;
    for (const model::FacePick& face : model::facePicks(solid)) {
        list.ids.push_back(topo::TopologyID::fromTag(face.name));
        list.items.emplace_back(faceText(face), QString::fromStdString(face.name));
    }
    return list;
}

void checkClicked(QListWidget* list, const PickList& picks,
                  const std::vector<ViewportWidget::ModelPick>& clicked, bool edges) {
    for (size_t row = 0; row < picks.ids.size(); ++row) {
        const std::string& tag = picks.ids[row].tag();
        const bool wasClicked =
            std::any_of(clicked.begin(), clicked.end(), [&](const ViewportWidget::ModelPick& p) {
                return p.owner == 0 && p.edge == edges && p.tag == tag;
            });
        if (!wasClicked) continue;
        if (QListWidgetItem* item = list->item(static_cast<int>(row))) {
            item->setCheckState(Qt::Checked);
        }
    }
}

QString parameterLabel(const std::string& name) {
    static const std::map<std::string, const char*> labels = {
        {"distance", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Distance")},
        {"angle", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Angle")},
        {"segments", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Chords drawn per turn")},
        {"arcSegments", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Chords drawn across the round")},
        {"chordTolerance", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Chord tolerance, as drawn")},
        {"radius", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Radius")},
        {"thickness", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Thickness")},
        {"operation", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Operation")},
        {"extent", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Goes")},
        {"upToFace", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Up to face")},
        {"between", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Between sections")},
        {"start", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Starts")},
        {"startHeight", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Starting point's height")},
        {"startX", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Starting point aside, x")},
        {"startY", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Starting point aside, y")},
        {"stop", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Ends")},
        {"stopHeight", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "End point's height")},
        {"stopX", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "End point aside, x")},
        {"stopY", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "End point aside, y")},
        {"count", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Count")},
        {"spacing", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Spacing")},
        {"count2", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Count, second direction")},
        {"spacing2", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Spacing, second direction")},
        {"direction2", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Second direction")},
        {"width", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Width")},
        {"bendRadius", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Bend radius (inside)")},
        {"kFactor", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "K-factor")},
        {"bendSegments", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Chords drawn per bend")},
        {"flip", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Material side")},
        {"height", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Height")},
        {"depth", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Depth")},
        {"bottomRadius", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Bottom radius")},
        {"topRadius", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Top radius")},
        {"majorRadius", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Ring radius")},
        {"minorRadius", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Tube radius")},
        {"direction", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Direction")},
        {"axisPoint", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Axis through")},
        {"axisDirection", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Axis direction")},
        {"pullDirection", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Pull direction")},
        {"neutralPoint", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Neutral plane through")},
        {"planePoint", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Mirror plane through")},
        {"planeNormal", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Mirror plane facing")},
        {"planeFace", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Mirror in the face")},
        {"type", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Type")},
        {"diameter", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Diameter")},
        {"boreDiameter", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Counterbore diameter")},
        {"boreDepth", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Counterbore depth")},
        {"sinkDiameter", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Countersink diameter")},
        {"sinkAngle", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Countersink angle")},
        {"pointAngle", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Point angle (0: flat)")},
        {"positionPoint", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "At")},
        {"face", QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Into the face")},
    };
    const auto it = labels.find(name);
    if (it != labels.end()) return QCoreApplication::translate("hz::ui::MainWindow", it->second);
    std::smatch found;
    if (!std::regex_match(name, found, radiusAlong())) return QString::fromStdString(name);
    const QString edge = QString::fromStdString(found[1]);
    if (found[2] == "Start") {
        return said(QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Radius where edge %1 starts"))
            .arg(edge);
    }
    if (found[2] == "Stop") {
        return said(QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Radius where edge %1 ends")).arg(edge);
    }
    const QString step = QString::fromStdString(found[3]);
    if (found[4].matched) {
        return said(QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Place %2 on edge %1, from 0 to 1"))
            .arg(edge, step);
    }
    return said(QT_TRANSLATE_NOOP("hz::ui::MainWindow", "Radius at place %2 on edge %1"))
        .arg(edge, step);
}

QString choiceLabel(const std::string& choice) {
    // The others are there by PartCommands' own forms, which list them too.
    [[maybe_unused]] static constexpr const char* kSides[] = {
        QT_TRANSLATE_NOOP("hz::ui::PartCommands", "Left"),
        QT_TRANSLATE_NOOP("hz::ui::PartCommands", "Right")};
    return QCoreApplication::translate("hz::ui::PartCommands", choice.c_str());
}

QString parameterTip(const doc::Feature& feature, const std::string& name) {
    if (dynamic_cast<const doc::LoftFeature*>(&feature) != nullptr) return loftPointTip(name);
    const auto* fillet = dynamic_cast<const doc::FilletFeature*>(&feature);
    std::smatch found;
    if (fillet == nullptr || !std::regex_match(name, found, radiusAlong())) return {};
    const std::size_t number = std::stoul(found[1]);
    if (number < 1 || number > fillet->changing().size()) return {};
    return QString::fromStdString(fillet->changing()[number - 1].edge.tag());
}

QString loftPointTip(const std::string& name) {
    if (name == "startHeight" || name == "stopHeight") {
        return said(QT_TRANSLATE_NOOP(
            "hz::ui::MainWindow",
            "How far past the section the point is, the way the loft goes. Below 0 it is back "
            "the other way, which makes a hollow"));
    }
    if (name == "startX" || name == "stopX") {
        return said(QT_TRANSLATE_NOOP("hz::ui::MainWindow",
                                      "How far along the sketch's x axis the point is from over "
                                      "the middle of the section's outline"));
    }
    if (name == "startY" || name == "stopY") {
        return said(QT_TRANSLATE_NOOP("hz::ui::MainWindow",
                                      "How far along the sketch's y axis the point is from over "
                                      "the middle of the section's outline"));
    }
    return {};
}

std::vector<PlaneChoice> planarFacesOf(const topo::Solid& solid) {
    std::vector<PlaneChoice> out;
    for (const auto& face : solid.faces()) {
        // As a build finds it again (Phase 157), so a sketch on it is placed
        // where it was drawn.
        const auto plane = model::planeOf(face);
        if (!plane) continue;
        const math::Vec3& normal = plane->normal;
        const math::Vec3 across =
            std::abs(normal.dot(math::Vec3::UnitX)) < 0.9 ? math::Vec3::UnitX : math::Vec3::UnitY;
        out.push_back({QCoreApplication::translate("hz::ui::MainWindow", "facing %1 at %2")
                           .arg(formatPoint(normal), formatPoint(plane->origin)),
                       draft::SketchPlane(plane->origin, normal, across), face.topoId.tag()});
    }
    return out;
}

std::vector<FlatFace> flatFacesOf(const topo::Solid& solid) {
    std::vector<FlatFace> out;
    std::set<std::string> listed;
    for (const auto& choice : planarFacesOf(solid)) {
        std::string whole = model::wholeFaceName(choice.tag);
        if (!listed.insert(whole).second) continue;
        out.push_back(
            {choice.text, choice.plane.origin(), choice.plane.normal(), std::move(whole)});
    }
    return out;
}

int clickedFlatFace(const std::vector<FlatFace>& faces,
                    const std::vector<ViewportWidget::ModelPick>& picks, int otherwise) {
    for (const auto& pick : picks) {
        if (pick.edge || pick.tag.empty()) continue;
        const std::string whole = model::wholeFaceName(pick.tag);
        for (size_t i = 0; i < faces.size(); ++i) {
            if (faces[i].name == whole) return static_cast<int>(i);
        }
    }
    return otherwise;
}

std::optional<model::MateFrame> clickedAxis(const topo::Solid& solid,
                                            const std::vector<ViewportWidget::ModelPick>& picks) {
    for (const auto& pick : picks) {
        if (pick.owner != 0 || pick.tag.empty()) continue;
        std::optional<model::MateFrame> frame;
        if (pick.edge) {
            std::vector<const topo::Edge*> edges;
            for (const auto& edge : solid.edges()) {
                if (edge.alive && model::logicalEdge(edge.topoId.tag()) == pick.tag) {
                    edges.push_back(&edge);
                }
            }
            frame = model::MateGeometry::frameForEdges(edges);
            if (frame && frame->kind == model::MateFrameKind::Line) {
                // From its first end to its second.
                const topo::HalfEdge* he = edges.front()->halfEdge;
                const math::Vec3 along = he->next->origin->point - he->origin->point;
                if (along.dot(frame->direction) < 0.0) frame->direction = frame->direction * -1.0;
            }
        } else if (const topo::Face* face = model::findFace(solid, pick.tag)) {
            frame = model::MateGeometry::frameForFace(*face);
        }
        // A ball has no direction, nor has what is neither flat nor round.
        if (frame && frame->kind != model::MateFrameKind::Spherical) return frame;
    }
    return std::nullopt;
}

std::optional<math::Vec3> clickedDirection(const topo::Solid& solid,
                                           const std::vector<ViewportWidget::ModelPick>& picks) {
    const auto axis = clickedAxis(solid, picks);
    return axis ? std::optional(axis->direction) : std::nullopt;
}

namespace {

/// Directions offered for a pull or a pattern: the six axis directions.
const std::vector<std::pair<QString, math::Vec3>>& axisDirections() {
    static const std::vector<std::pair<QString, math::Vec3>> directions = {
        {QStringLiteral("+X"), math::Vec3(1, 0, 0)}, {QStringLiteral("−X"), math::Vec3(-1, 0, 0)},
        {QStringLiteral("+Y"), math::Vec3(0, 1, 0)}, {QStringLiteral("−Y"), math::Vec3(0, -1, 0)},
        {QStringLiteral("+Z"), math::Vec3(0, 0, 1)}, {QStringLiteral("−Z"), math::Vec3(0, 0, -1)},
    };
    return directions;
}

}  // namespace

QComboBox* directionChoice(FeatureForm& form, const QString& name, const QString& label,
                           const QString& initial) {
    QStringList names;
    for (const auto& [text, direction] : axisDirections()) names << text;
    auto* combo = form.choice(name, label, names);
    combo->setCurrentText(initial);
    return combo;
}

math::Vec3 chosenDirection(const QComboBox* combo) {
    return axisDirections().at(static_cast<size_t>(combo->currentIndex())).second;
}

}  // namespace hz::ui
