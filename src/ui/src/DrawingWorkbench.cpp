#include "horizon/ui/DrawingWorkbench.h"

#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QLineEdit>
#include <QPointer>
#include <QTimer>
#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <utility>

#include "horizon/document/AssemblyDocument.h"
#include "horizon/document/BillOfMaterials.h"
#include "horizon/document/Commands.h"
#include "horizon/document/Document.h"
#include "horizon/document/DocumentManager.h"
#include "horizon/document/FormerNames.h"
#include "horizon/document/UndoStack.h"
#include "horizon/drafting/DraftDocument.h"
#include "horizon/drafting/DraftEntity.h"
#include "horizon/drafting/DraftText.h"
#include "horizon/drafting/Layer.h"
#include "horizon/fileio/DrawingExport.h"
#include "horizon/fileio/NativeFormat.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/Mat4.h"
#include "horizon/modeling/DrawingDimension.h"
#include "horizon/modeling/DrawingProjection.h"
#include "horizon/modeling/DrawingView.h"
#include "horizon/modeling/GeometricTolerance.h"
#include "horizon/modeling/HoleCallout.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/modeling/SectionView.h"
#include "horizon/render/Camera.h"
#include "horizon/topology/Solid.h"
#include "horizon/ui/FeatureForm.h"
#include "horizon/ui/PickTool.h"
#include "horizon/ui/QuantitySpinBox.h"
#include "horizon/ui/ViewportWidget.h"
#include "horizon/ui/WorkbenchHost.h"

namespace hz::ui {

namespace {

const std::vector<model::PaperSize>& paperSizes() {
    static const std::vector<model::PaperSize> sizes{
        model::PaperSize::A0,    model::PaperSize::A1,    model::PaperSize::A2,
        model::PaperSize::A3,    model::PaperSize::A4,    model::PaperSize::AnsiA,
        model::PaperSize::AnsiB, model::PaperSize::AnsiC, model::PaperSize::AnsiD};
    return sizes;
}

bool ownLayer(const std::string& layer) {
    const auto& own = io::DrawingExport::layers();
    return std::find(own.begin(), own.end(), layer) != own.end();
}

/// A view as the forms list it: "2: Top", "5: Section A-A", "6: Detail B",
/// "7: View C".
QString viewName(const model::DrawingView& view, std::size_t index) {
    QString name;
    switch (view.role) {
        case model::ViewRole::Section:
            name = QObject::tr("Section %1-%1").arg(QString::fromStdString(view.label));
            break;
        case model::ViewRole::Detail:
            name = QObject::tr("Detail %1").arg(QString::fromStdString(view.label));
            break;
        case model::ViewRole::Auxiliary:
            name = QObject::tr("View %1").arg(QString::fromStdString(view.label));
            break;
        case model::ViewRole::Projection:
            switch (view.kind) {
                case model::StandardView::Front:
                    name = QObject::tr("Front");
                    break;
                case model::StandardView::Top:
                    name = QObject::tr("Top");
                    break;
                case model::StandardView::Right:
                    name = QObject::tr("Right");
                    break;
                case model::StandardView::Isometric:
                    name = QObject::tr("Isometric");
                    break;
            }
            break;
    }
    return QStringLiteral("%1: %2").arg(index + 1).arg(name);
}

/// Whether @p path names an assembly: its sheet is drawn from its parts.
bool isAssemblyPath(const std::string& path) {
    return QString::fromStdString(path).endsWith(QStringLiteral(".hzasm"), Qt::CaseInsensitive);
}

/// A label as typed, as a caption shows it: trimmed, a few characters,
/// counted as its file counts them when it is read.
std::string labelFrom(const QString& typed) {
    return io::DrawingDocumentIO::usableLabel(typed.trimmed().toStdString());
}

double distance(const math::Vec2& a, const math::Vec2& b) {
    return std::hypot(b.x - a.x, b.y - a.y);
}

/// What was drawn on @p sheet by hand, as a document of its own: its
/// entities, the layers and blocks they use, and the dimension style. Null
/// when nothing was.
std::shared_ptr<doc::Document> annotationsOf(const doc::Document& sheet) {
    auto notes = std::make_shared<doc::Document>();
    notes->draftDocument().setDimensionStyle(sheet.draftDocument().dimensionStyle());
    for (const std::string& name : sheet.layerManager().layerNames()) {
        if (ownLayer(name)) continue;
        if (const auto* layer = sheet.layerManager().getLayer(name)) {
            notes->layerManager().addLayer(*layer);
        }
    }
    for (const std::string& name : sheet.draftDocument().blockTable().blockNames()) {
        notes->draftDocument().blockTable().addBlock(
            sheet.draftDocument().blockTable().findBlock(name));
    }
    bool any = false;
    for (const auto& entity : sheet.draftDocument().entities()) {
        if (ownLayer(entity->layer())) continue;
        notes->draftDocument().addEntity(entity->clone());
        any = true;
    }
    return any ? notes : nullptr;
}

/// @p notes drawn on @p sheet again: its layers and blocks where the sheet
/// has none of those names, its dimension style, and its entities.
void placeAnnotations(doc::Document& sheet, const doc::Document& notes) {
    // Each layer as it was saved, "0" too: a document starts with a "0" of
    // its own, and keeping that one lost how the user had set theirs.
    for (const std::string& name : notes.layerManager().layerNames()) {
        if (ownLayer(name)) continue;
        if (const auto* layer = notes.layerManager().getLayer(name)) {
            sheet.layerManager().addLayer(*layer);
        }
    }
    auto& blocks = sheet.draftDocument().blockTable();
    for (const std::string& name : notes.draftDocument().blockTable().blockNames()) {
        if (!blocks.findBlock(name))
            blocks.addBlock(notes.draftDocument().blockTable().findBlock(name));
    }
    sheet.draftDocument().setDimensionStyle(notes.draftDocument().dimensionStyle());
    for (const auto& entity : notes.draftDocument().entities()) {
        if (ownLayer(entity->layer())) continue;  // the sheet draws those itself
        sheet.draftDocument().addEntity(entity->clone());
    }
}

/// The room @p source's parts list takes above the title block.
double listedHeight(const model::PartsList& list) {
    return list.rows.empty() ? 0.0 : list.height();
}

/// Where @p drawing's views are on the sheet, as saved with its annotations.
std::vector<io::DrawingViewFrame> framesOf(const model::Drawing& drawing) {
    std::vector<io::DrawingViewFrame> frames;
    frames.reserve(drawing.views.size());
    for (const model::DrawingView& v : drawing.views) {
        frames.push_back({v.role,
                          v.kind,
                          v.label,
                          v.placement,
                          {v.placement.x + v.sheetWidth(), v.placement.y + v.sheetHeight()}});
    }
    return frames;
}

/// The views where @p frames say they were: enough of each to carry what
/// was drawn in it (carryAnnotations).
model::Drawing drawingOf(const std::vector<io::DrawingViewFrame>& frames) {
    model::Drawing drawing;
    drawing.views.reserve(frames.size());
    for (const io::DrawingViewFrame& f : frames) {
        model::DrawingView v;
        v.role = f.role;
        v.kind = f.kind;
        v.label = f.label;
        v.placement = f.low;
        v.boundsMax = f.high - f.low;
        drawing.views.push_back(std::move(v));
    }
    return drawing;
}

/// What was drawn by hand inside a view moves with the view: each view of
/// @p before found in @p after (by what it is), and what lay in its
/// footprint carried by as far as it moved.
std::vector<std::pair<uint64_t, math::Vec2>> carryAnnotations(doc::Document& sheet,
                                                              const model::Drawing& before,
                                                              const model::Drawing& after) {
    std::vector<std::pair<uint64_t, math::Vec2>> moved;
    std::vector<bool> taken(after.views.size(), false);
    std::vector<bool> carried(sheet.draftDocument().entities().size(), false);
    for (const model::DrawingView& was : before.views) {
        std::size_t match = after.views.size();
        for (std::size_t j = 0; j < after.views.size(); ++j) {
            const model::DrawingView& now = after.views[j];
            if (!taken[j] && now.role == was.role && now.kind == was.kind &&
                now.label == was.label) {
                match = j;
                break;
            }
        }
        if (match == after.views.size()) continue;  // gone: what was on it stays
        taken[match] = true;
        const model::DrawingView& now = after.views[match];
        const math::Vec2 delta{
            now.placement.x + now.sheetWidth() / 2.0 - (was.placement.x + was.sheetWidth() / 2.0),
            now.placement.y + now.sheetHeight() / 2.0 -
                (was.placement.y + was.sheetHeight() / 2.0)};
        if (std::abs(delta.x) < 1e-12 && std::abs(delta.y) < 1e-12) continue;
        const auto [low, high] = was.sheetFootprint();
        auto& entities = sheet.draftDocument().entities();
        for (std::size_t k = 0; k < entities.size(); ++k) {
            const auto& entity = entities[k];
            if (carried[k] || ownLayer(entity->layer())) continue;
            const math::BoundingBox box = entity->boundingBox();
            if (!box.isValid()) continue;
            const math::Vec3 centre = box.center();
            if (centre.x < low.x || centre.x > high.x || centre.y < low.y || centre.y > high.y) {
                continue;
            }
            entity->translate(delta);
            sheet.draftDocument().updateEntityBounds(entity->id());
            carried[k] = true;
            moved.emplace_back(entity->id(), delta);
        }
    }
    return moved;
}

}  // namespace

DrawingWorkbench::DrawingWorkbench(WorkbenchHost& host, QObject* parent)
    : QObject(parent), m_host(host) {}

const DrawingWorkbench::Sheet* DrawingWorkbench::sheetOf(const doc::Document* document) const {
    if (document == nullptr) return nullptr;
    for (const auto& sheet : m_sheets) {
        if (sheet->document.lock().get() == document) return sheet.get();
    }
    return nullptr;
}

DrawingWorkbench::Sheet* DrawingWorkbench::sheetOf(const doc::Document* document) {
    return const_cast<Sheet*>(std::as_const(*this).sheetOf(document));
}

bool DrawingWorkbench::isSheet(const doc::Document* document) const {
    return sheetOf(document) != nullptr;
}

const model::Sheet* DrawingWorkbench::paperOf(const doc::Document* document) const {
    const Sheet* sheet = sheetOf(document);
    return sheet != nullptr ? &sheet->spec.sheet : nullptr;
}

DrawingWorkbench::Sheet* DrawingWorkbench::activeSheet(const QString& verb) {
    Sheet* sheet = m_host.currentAssembly() ? nullptr : sheetOf(m_host.currentDocument());
    if (sheet == nullptr) {
        m_host.showStatus(
            tr("%1 works on a drawing sheet: open one, or make one from a part").arg(verb));
    }
    return sheet;
}

const doc::Document* DrawingWorkbench::partDocument(const std::string& path, doc::Document& holder,
                                                    std::string* error) {
    // The part as it is now: its tab's document when it is open and built,
    // else its file.
    if (const auto open = m_host.documents().findByPath(path);
        open != nullptr && open->solid() != nullptr) {
        return open.get();
    }
    std::string reason;
    if (!io::NativeFormat::load(path, holder, &reason)) {
        if (error != nullptr) *error = "its part could not be read: " + reason;
        return nullptr;
    }
    if (!holder.rebuildModel() || holder.solid() == nullptr) {
        // Why, where the build says (the final review's A M4).
        if (error != nullptr) {
            const std::string& why = holder.lastBuildMessage();
            *error = "its part did not rebuild" + (why.empty() ? std::string() : ": " + why);
        }
        return nullptr;
    }
    return &holder;
}

namespace {

/// Every file @p assembly places, at every depth, added to @p files: what a
/// drawing of it follows (Phase 159).
void filesOf(const doc::AssemblyDocument& assembly, std::vector<std::string>& files) {
    const std::filesystem::path folder = std::filesystem::path(assembly.filePath()).parent_path();
    for (const auto& c : assembly.components()) {
        const std::filesystem::path part(c.partPath);
        files.push_back((part.is_relative() ? folder / part : part).lexically_normal().string());
        if (c.resolvedAssembly) filesOf(*c.resolvedAssembly, files);
    }
}

}  // namespace

double DrawingWorkbench::scaleOf(const io::DrawingDocumentSpec& spec, const Source& source) {
    const bool laidOutAnew =
        spec.version >= 2 && spec.views.empty() && !(std::isfinite(spec.scale) && spec.scale > 0.0);
    if (!laidOutAnew) {
        return io::DrawingDocumentIO::sheetScale(spec, *source.faceted, spec.titleBlock);
    }
    // The faceted part's layout chooses it, as before, clear of an assembly's parts list: once for
    // each paper, title block and gap.
    model::TitleBlock room = spec.titleBlock;
    if (!source.partsList.rows.empty()) room.height += source.partsList.height();
    const std::array<double, 5> key{spec.sheet.widthMm(), spec.sheet.heightMm(), spec.sheet.margin,
                                    room.height, spec.gap};
    const auto& laidOut = source.laidOut;
    if (laidOut && laidOut->first == key) return laidOut->second;
    const double scale = io::DrawingDocumentIO::sheetScale(spec, *source.faceted, room);
    source.laidOut = std::make_pair(key, scale);
    return scale;
}

std::shared_ptr<const DrawingWorkbench::Source> DrawingWorkbench::cutFor(const Source& from,
                                                                         double scale,
                                                                         std::string* error) {
    auto source = std::make_shared<Source>();
    if (from.assembly) {
        source->solid = from.assembly->cutFor(scale, &source->coarse);
    } else {
        std::string why;
        source->solid = io::DrawingDocumentIO::cutForSheet(*from.exact, scale, &why);
        if (!source->solid) {
            if (error != nullptr) *error = "its part could not be drawn: " + why;
            return nullptr;
        }
    }
    source->exact = from.exact;
    source->assembly = from.assembly;
    source->faceted = from.faceted;
    source->scale = scale;
    source->laidOut = from.laidOut;
    source->partsList = from.partsList;
    source->balloons = from.balloons;
    source->files = from.files;
    source->missing = from.missing;
    source->holes = from.holes;
    return source;
}

std::shared_ptr<const DrawingWorkbench::Source> DrawingWorkbench::sourceOf(
    io::DrawingDocumentSpec& spec, std::string* error) {
    const std::string& path = spec.partPath;
    constexpr auto kEdge = doc::StoredReference::Kind::Edge;
    auto source = std::make_shared<Source>();
    source->files = {path};
    if (!isAssemblyPath(path)) {
        doc::Document holder;
        const doc::Document* part = partDocument(path, holder, error);
        if (part == nullptr) return nullptr;
        // Its holes as the document drawn from has them: its tab's, or its file's.
        source->holes = io::DrawingDocumentIO::holesOf(*part);
        io::DrawingDocumentIO::readFormerNames(spec, [part](const std::string& edge) {
            return doc::readFormerName(*part, {kEdge, edge, {}});
        });
        // Its own copies: its tab may rebuild meanwhile.
        auto faceted = model::Pattern::transformed(*part->solid(), math::Mat4::identity());
        const topo::Solid* exact = part->exactSolid();
        if (exact == nullptr) {
            source->solid = std::move(faceted);
            return source;
        }
        // An exact part is drawn from its exact faces, cut for the sheet's largest scale.
        source->exact = model::Pattern::transformed(*exact, math::Mat4::identity());
        source->faceted = std::move(faceted);
        return cutFor(*source, scaleOf(spec, *source), error);
    }

    // The assembly as it is now: its tab's when it is open, else its file's.
    std::shared_ptr<doc::AssemblyDocument> assembly;
    for (const auto& open : m_host.openAssemblies()) {
        if (open && doc::DocumentManager::samePath(open->filePath(), path)) assembly = open;
    }
    if (!assembly) {
        assembly = std::make_shared<doc::AssemblyDocument>();
        std::string why;
        if (!io::NativeFormat::loadAssembly(path, *assembly, &why)) {
            if (error != nullptr) *error = "its assembly could not be read: " + why;
            return nullptr;
        }
        if (assembly->filePath().empty()) assembly->setFilePath(path);
    }

    // Each part read once, from its tab or its file, however many times the
    // assembly places it; the sheet's parts are copies, so what was read
    // goes when this is done.
    const std::filesystem::path folder = std::filesystem::path(path).parent_path();
    const auto resolved = [&folder](const std::string& partPath) {
        const std::filesystem::path part(partPath);
        return (part.is_relative() ? folder / part : part).lexically_normal().string();
    };
    std::vector<std::unique_ptr<doc::Document>> read;
    struct Placed {
        const doc::Document* part = nullptr;
        doc::ComponentInstance subassembly;  // resolved, where it is one
    };
    std::map<std::string, Placed> parts;
    // Of what each file's names are, for those the sheet has from before.
    std::map<std::string, std::function<std::optional<doc::FormerNames::Read>(const std::string&)>>
        names;
    const auto partOf = [&](const doc::ComponentInstance& c) -> const Placed& {
        const std::string file = resolved(c.partPath);
        const auto [known, first] = parts.try_emplace(file);
        Placed& placed = known->second;
        if (!first) return placed;
        source->files.push_back(file);
        if (c.isAssembly()) {
            // A subassembly (Phase 159): its components gathered, drawn as
            // one; its files, at every depth, the drawing's too.
            doc::ComponentInstance sub = c;
            sub.partPath = file;
            if (m_host.documents().resolveComponent(sub, doc::ComponentState::Resolved, {}, nullptr,
                                                    {doc::DocumentManager::canonicalPath(path)}) &&
                sub.assemblySolid) {
                filesOf(*sub.resolvedAssembly, source->files);
                names[file] = [within = sub.resolvedAssembly](const std::string& edge) {
                    return doc::readFormerName(*within, {kEdge, edge, {}});
                };
                placed.subassembly = std::move(sub);
            }
            return placed;
        }
        read.push_back(std::make_unique<doc::Document>());
        const doc::Document* part = partDocument(file, *read.back(), nullptr);
        if (part != nullptr && part->solid() != nullptr) {
            names[file] = [part](const std::string& edge) {
                return doc::readFormerName(*part, {kEdge, edge, {}});
            };
            placed.part = part;
        }
        return placed;
    };
    auto sheet = std::make_shared<io::AssemblySheet>();
    for (const doc::ComponentInstance& c : assembly->components()) {
        if (c.suppressed) continue;
        const Placed& placed = partOf(c);
        if (placed.part != nullptr) {
            sheet->place(c, *placed.part);
            continue;
        }
        // Each use of a subassembly's file: the one read, where this component has it.
        doc::ComponentInstance sub = placed.subassembly;
        sub.id = c.id;
        sub.transform = c.transform;
        sub.mirrored = c.mirrored;
        if (!sheet->placeSubassembly(sub)) source->missing.push_back(c.id);
    }
    if (sheet->empty()) {
        if (error != nullptr) *error = "none of its components could be drawn";
        return nullptr;
    }
    io::DrawingDocumentIO::readFormerNames(
        spec, [&](const std::string& edge) -> std::optional<doc::FormerNames::Read> {
            for (const doc::ComponentInstance& c : assembly->components()) {
                const std::string prefix = doc::AssemblyDocument::namePrefix(c.id);
                if (edge.compare(0, prefix.size(), prefix) != 0) continue;
                const auto of = names.find(resolved(c.partPath));
                if (of == names.end()) return std::nullopt;
                auto read = of->second(edge.substr(prefix.size()));
                if (read && read->lost == nullptr) read->name = prefix + read->name;
                return read;
            }
            return doc::FormerNames::Read{edge, nullptr};  // of a component no longer placed
        });

    // Its bill of materials: the parts list, and a balloon on the first of
    // each part drawn.
    for (const doc::BomLine& line : doc::BomGenerator::generate(*assembly).lines) {
        source->partsList.rows.push_back({line.item, line.partName, line.quantity});
        for (const doc::ComponentInstance& c : assembly->components()) {
            if (c.suppressed ||
                std::find(source->missing.begin(), source->missing.end(), c.id) !=
                    source->missing.end() ||
                !doc::DocumentManager::samePath(resolved(c.partPath), resolved(line.partPath))) {
                continue;
            }
            source->balloons.emplace_back(doc::AssemblyDocument::namePrefix(c.id), line.item);
            break;
        }
    }
    // Its parts with an exact part are drawn from its faces, cut for the sheet's largest scale.
    if (!sheet->exact()) {
        source->solid = sheet->faceted();
        return source;
    }
    source->faceted = sheet->faceted();
    source->assembly = std::move(sheet);
    return cutFor(*source, scaleOf(spec, *source), error);
}

std::shared_ptr<const DrawingWorkbench::Source> DrawingWorkbench::sourceFor(Sheet& sheet,
                                                                            std::string* error) {
    if (!sheet.source) {
        sheet.source = sourceOf(sheet.spec, error);
    } else if (sheet.source->cut()) {
        // Cut again where the sheet's largest scale has changed: no chord sags more than
        // 0.01 mm on paper at the scale it is drawn at.
        const double scale = scaleOf(sheet.spec, *sheet.source);
        if (scale != sheet.source->scale) {
            auto cut = cutFor(*sheet.source, scale, error);
            if (!cut) return nullptr;
            sheet.source = std::move(cut);
        }
    }
    return sheet.source;
}

model::TitleBlock DrawingWorkbench::roomFor(const Sheet& sheet) {
    model::TitleBlock room = sheet.spec.titleBlock;
    room.height += sheet.partsListHeight;
    return room;
}

void DrawingWorkbench::draw(doc::Document& document, io::DrawingDocumentSpec& spec,
                            const Source& source, model::Drawing* drawn,
                            std::vector<std::string>* notDrawn) {
    const topo::Solid* solid = source.solid.get();
    const model::PartsList& partsList = source.partsList;
    // The views keep clear of the parts list, above the title block.
    model::TitleBlock room = spec.titleBlock;
    if (!partsList.rows.empty()) room.height += partsList.height();

    // The layout, and the scale it chose for the title block to state.
    model::TitleBlock titleBlock = spec.titleBlock;
    model::Drawing drawing;
    if (spec.version < 2) {
        // Laid out as version 1 did, and kept so: as its views, which a save
        // writes. Saved without them, it would open again laid out anew.
        drawing = model::DrawingGenerator::standardViews(*solid, spec.gap);
        spec.views = io::DrawingDocumentIO::viewsOf(drawing);
        spec.version = 2;
    } else if (spec.views.empty()) {
        // An exact part's cut copy at the scale its faceted part's layout chose (scaleOf).
        double chosen = 1.0;
        drawing = model::DrawingGenerator::sheetLayout(*solid, spec.sheet, room, spec.gap, &chosen,
                                                       source.cut() ? source.scale : spec.scale);
        titleBlock.scale = model::DrawingGenerator::scaleName(chosen);
    } else {
        std::vector<std::string> lost;
        std::vector<std::string> reasons;
        drawing = io::DrawingDocumentIO::build(*solid, spec, &lost, &source.holes, &reasons);
        // Kept, and drawn again should the part have the edges again. A sheet read says them in
        // its report (stage 3); its file keeps them, so it is not read in part (Ruling 41). Each
        // with why: an edge the part no longer has, or an outline now drawn elsewhere (A-I2).
        const std::vector<std::string> said = io::DrawingDocumentIO::notDrawnOf(lost, reasons);
        if (notDrawn != nullptr) {
            *notDrawn = said;
        } else if (!said.empty()) {
            QStringList which;
            for (const std::string& l : said) which << QString::fromStdString(l);
            m_host.showStatus(tr("Not drawn: %1").arg(which.join(QStringLiteral("; "))), 15000);
        }
        // The sheet's scale is its projections'.
        for (const model::DrawingView& view : drawing.views) {
            if (view.role != model::ViewRole::Projection) continue;
            titleBlock.scale = model::DrawingGenerator::scaleName(view.scale);
            break;
        }
    }

    // What the sheet drew before goes; what was drawn on it by hand stays.
    std::vector<uint64_t> before;
    for (const auto& entity : document.draftDocument().entities()) {
        if (ownLayer(entity->layer())) before.push_back(entity->id());
    }
    // Its mark alone: inside an undo or a redo, setDirty() would move the
    // undo stack's saved state.
    const bool wasDirty = document.changedOutsideUndo();
    // The sheet's layers as they were set (shown or not, their colours):
    // populate() makes them anew.
    std::vector<draft::LayerProperties> set;
    for (const std::string& name : io::DrawingExport::layers()) {
        if (const auto* layer = document.layerManager().getLayer(name)) set.push_back(*layer);
    }
    // An assembly's balloons, on its isometric view if it has one.
    if (!source.balloons.empty()) {
        model::DrawingView* on = nullptr;
        for (model::DrawingView& view : drawing.views) {
            if (view.role != model::ViewRole::Projection) continue;
            if (on == nullptr || view.kind == model::StandardView::Isometric) on = &view;
            if (view.kind == model::StandardView::Isometric) break;
        }
        for (const auto& [prefix, item] : source.balloons) {
            if (on == nullptr) break;
            if (auto balloon = model::DrawingGenerator::balloonFor(*on, prefix, item)) {
                on->balloons.push_back(*balloon);
            }
        }
    }
    if (!source.missing.empty()) {
        m_host.showStatus(tr("%n component(s) could not be drawn: their parts could not be read",
                             nullptr, static_cast<int>(source.missing.size())),
                          15000);
    }
    if (!source.coarse.empty()) {
        QStringList which;
        for (const std::string& part : source.coarse) which << QString::fromStdString(part);
        m_host.showStatus(tr("Drawn from facets: %1").arg(which.join(QStringLiteral("; "))), 15000);
    }

    document.draftDocument().removeEntities(before);
    io::DrawingExport::populate(document, drawing, &spec.sheet, &titleBlock,
                                partsList.rows.empty() ? nullptr : &partsList);
    for (const draft::LayerProperties& layer : set) document.layerManager().addLayer(layer);
    for (const std::string& name : io::DrawingExport::layers()) {
        if (auto* layer = document.layerManager().getLayer(name)) layer->locked = true;
    }
    // Drawn from the part: the sheet's file is no more out of date than it was.
    document.restoreChangedOutsideUndo(wasDirty);
    if (drawn != nullptr) *drawn = std::move(drawing);
}

void DrawingWorkbench::onNewDrawingFromPart() {
    // The active part or assembly, if it has a file to name; else one chosen.
    std::string partPath;
    const doc::Document* active = m_host.currentDocument();
    if (const auto assembly = m_host.currentAssembly()) {
        partPath = assembly->filePath();
    } else if (active != nullptr && active->type() == doc::DocumentType::Part) {
        partPath = active->filePath();
    }
    if (partPath.empty()) {
        const QString file = QFileDialog::getOpenFileName(
            m_host.dialogParent(), tr("New Drawing from Part or Assembly"), QString(),
            tr("Horizon Parts and Assemblies (*.hzpart *.hzasm);;All Files (*)"));
        if (file.isEmpty()) return;
        partPath = file.toStdString();
    }

    io::DrawingDocumentSpec spec;
    spec.partPath = partPath;
    std::string error;
    if (!newDrawing(std::move(spec), false, nullptr, nullptr, &error)) {
        m_host.reportFileError(tr("Could not make a drawing of"), partPath, error);
        return;
    }
    m_host.setPrompt(tr("Drawing made."));
}

bool DrawingWorkbench::newDrawing(io::DrawingDocumentSpec spec, bool behind, QString* tab,
                                  model::Drawing* drawn, std::string* error) {
    const QString stem = QFileInfo(QString::fromStdString(spec.partPath)).completeBaseName();
    if (spec.titleBlock.title.empty()) spec.titleBlock.title = stem.toStdString();
    const auto source = sourceOf(spec, error);
    if (!source) return false;
    auto document = m_host.documents().newDocument(doc::DocumentType::Drawing);
    model::Drawing drawing;
    draw(*document, spec, *source, &drawing);
    document->setDirty(true);  // new, and not saved
    for (const std::string& file : source->files) m_host.documents().watch(file);
    if (drawn != nullptr) *drawn = drawing;
    m_sheets.push_back(
        std::make_unique<Sheet>(Sheet{document, spec, spec, std::move(drawing), source->files,
                                      listedHeight(source->partsList), source}));
    const QString title = tr("Drawing of %1").arg(stem);
    if (behind) {
        m_host.addTabBehind(document, title);
    } else {
        m_host.addTab(document, title);
    }
    if (tab != nullptr) *tab = title;
    return true;
}

bool DrawingWorkbench::open(const QString& fileName) {
    io::DrawingDocumentSpec spec;
    std::string error;
    const std::string path = fileName.toStdString();
    if (!io::DrawingDocumentIO::readSpec(path, spec, &error)) {
        m_host.reportFileError(tr("Could not open"), path, error);
        return false;
    }
    const auto source = sourceOf(spec, &error);
    if (!source) {
        m_host.reportFileError(tr("Could not open"), path, error);
        return false;
    }
    auto document = m_host.documents().newDocument(doc::DocumentType::Drawing);
    model::Drawing drawing;
    std::vector<std::string> notDrawn;
    draw(*document, spec, *source, &drawing, &notDrawn);
    // What was drawn on it by hand, back where it was: the document holds it
    // from here on, and a save writes it from there.
    if (spec.annotations) {
        placeAnnotations(*document, *spec.annotations);
        // The part may have changed since: from where the views were then
        // to where they are drawn now.
        carryAnnotations(*document, drawingOf(spec.frames), drawing);
    }
    spec.annotations.reset();
    spec.frames.clear();
    document->setLengthUnit(spec.lengthUnit);
    document->setFilePath(path);
    // Read in part: not saved over its file, which has what it lacks.
    document->setLeftOut(spec.leftOut);
    document->setDirty(false);
    for (const std::string& file : source->files) m_host.documents().watch(file);
    const std::vector<std::string> leftOut = std::move(spec.leftOut);
    spec.leftOut.clear();
    m_sheets.push_back(
        std::make_unique<Sheet>(Sheet{document, spec, spec, std::move(drawing), source->files,
                                      listedHeight(source->partsList), source}));
    m_host.documents().noteSaved(document);  // found by its path, and watched
    m_host.addTab(document, QFileInfo(fileName).fileName());
    reportRead(QFileInfo(fileName).fileName(), leftOut, std::move(notDrawn));
    return true;
}

void DrawingWorkbench::reportRead(const QString& fileName, const std::vector<std::string>& leftOut,
                                  std::vector<std::string> notDrawn) {
    if (notDrawn.empty()) {
        if (!leftOut.empty()) m_host.reportLeftOut(fileName, leftOut);
        return;
    }
    io::ImportReport said;
    said.skipped = leftOut;
    said.notDrawn = std::move(notDrawn);
    // Read in part for what its file has that it lacks alone: what is not drawn, both keep.
    m_host.showImportReport(fileName, said, !said.skipped.empty());
}

bool DrawingWorkbench::save(doc::Document& document, const std::string& path, std::string* error) {
    Sheet* sheet = sheetOf(&document);
    if (sheet == nullptr) {
        if (error != nullptr) *error = "it is not a drawing sheet";
        return false;
    }
    // Its spec, and what was drawn on it by hand.
    io::DrawingDocumentSpec written = sheet->spec;
    written.lengthUnit = document.lengthUnit();
    written.annotations = annotationsOf(document);
    if (written.annotations) written.frames = framesOf(sheet->drawing);
    if (!io::DrawingDocumentIO::save(path, written)) {
        if (error != nullptr) *error = "the file could not be written";
        return false;
    }
    return true;
}

void DrawingWorkbench::readAgain(doc::Document& document) {
    Sheet* sheet = sheetOf(&document);
    if (sheet == nullptr) return;
    const std::string path = document.filePath();
    io::DrawingDocumentSpec spec;
    std::string error;
    model::Drawing drawing;
    std::shared_ptr<const Source> source;
    if (io::DrawingDocumentIO::readSpec(path, spec, &error)) source = sourceOf(spec, &error);
    if (!source) {
        m_host.reportFileError(tr("Could not read again"), path, error);
        return;
    }
    std::vector<std::string> notDrawn;
    draw(document, spec, *source, &drawing, &notDrawn);
    // The file's hand-drawn entities in place of these, and no undoing back
    // into what was given up: read again is the file as it is.
    std::vector<uint64_t> byHand;
    for (const auto& entity : document.draftDocument().entities()) {
        if (!ownLayer(entity->layer())) byHand.push_back(entity->id());
    }
    document.draftDocument().removeEntities(byHand);
    document.undoStack().clear();
    if (spec.annotations) {
        placeAnnotations(document, *spec.annotations);
        carryAnnotations(document, drawingOf(spec.frames), drawing);
    }
    spec.annotations.reset();
    spec.frames.clear();
    document.setLengthUnit(spec.lengthUnit);
    document.setLeftOut(spec.leftOut);
    const std::vector<std::string> leftOut = std::move(spec.leftOut);
    spec.leftOut.clear();
    sheet->spec = std::move(spec);
    sheet->drawn = sheet->spec;
    sheet->drawing = std::move(drawing);
    // The views are drawn again, from the file: the notes follow them again.
    // Left set by an undo made while the part could not be read, the next
    // view moved left its notes behind.
    sheet->viewsBehind = false;
    for (const std::string& file : source->files) m_host.documents().watch(file);
    sheet->files = source->files;
    sheet->partsListHeight = listedHeight(source->partsList);
    sheet->source = source;
    document.setDirty(false);
    m_host.refreshModifiedIndicators();
    // Its paper may be another size now.
    if (m_host.currentDocument() == &document) shown(document);
    reportRead(QFileInfo(QString::fromStdString(path)).fileName(), leftOut, std::move(notDrawn));
}

void DrawingWorkbench::shown(doc::Document& document) {
    const Sheet* sheet = sheetOf(&document);
    if (sheet == nullptr) return;
    // A sheet is paper: seen from above, all of it in view.
    auto& camera = m_host.viewport().camera();
    camera.setTopView();
    math::BoundingBox paper;
    paper.expand(math::Vec3(0.0, 0.0, 0.0));
    paper.expand(math::Vec3(sheet->spec.sheet.widthMm(), sheet->spec.sheet.heightMm(), 0.0));
    camera.fitAll(paper);
    m_host.viewport().update();
}

void DrawingWorkbench::refreshDrawingsOf(const std::string& path) {
    int redrawn = 0;
    for (const auto& sheet : m_sheets) {
        const auto document = sheet->document.lock();
        const bool from =
            doc::DocumentManager::samePath(sheet->spec.partPath, path) ||
            std::any_of(sheet->files.begin(), sheet->files.end(), [&](const std::string& file) {
                return doc::DocumentManager::samePath(file, path);
            });
        if (!document || !from) continue;
        sheet->source.reset();  // one of its files changed: read them again
        std::string error;
        if (drawAgain(*sheet, &error)) {
            ++redrawn;
        } else {
            m_host.showStatus(tr("A drawing of \"%1\" could not be drawn again: %2")
                                  .arg(QFileInfo(QString::fromStdString(path)).fileName(),
                                       QString::fromStdString(error)),
                              15000);
        }
    }
    // Sheets whose tabs have closed are forgotten.
    std::erase_if(m_sheets, [](const auto& sheet) { return sheet->document.expired(); });
    if (redrawn > 0) m_host.viewport().update();
}

bool DrawingWorkbench::drawAgain(Sheet& sheet, std::string* error, Carried* carried) {
    const auto document = sheet.document.lock();
    if (!document) return false;
    const auto source = sourceFor(sheet, error);
    if (!source) return false;
    model::Drawing drawing;
    draw(*document, sheet.spec, *source, &drawing);
    Carried moved =
        sheet.viewsBehind ? Carried{} : carryAnnotations(*document, sheet.drawing, drawing);
    if (carried != nullptr) *carried = std::move(moved);
    sheet.drawing = std::move(drawing);
    sheet.drawn = sheet.spec;
    sheet.viewsBehind = false;
    // An assembly's parts may be others now: each is watched.
    for (const std::string& file : source->files) m_host.documents().watch(file);
    sheet.files = source->files;
    sheet.partsListHeight = listedHeight(source->partsList);
    return true;
}

/// One change to a sheet (its title block, paper, scale, views or
/// dimensions), as one undo step: the sheet's spec before and after it, and
/// what was drawn by hand that it carried with the views. Undone or redone,
/// the sheet is drawn again from its part as the spec has it.
class SheetEditCommand final : public doc::Command {
public:
    SheetEditCommand(DrawingWorkbench& workbench, std::weak_ptr<doc::Document> document,
                     io::DrawingDocumentSpec before, io::DrawingDocumentSpec after,
                     DrawingWorkbench::Carried carried, std::string description)
        : m_workbench(&workbench),
          m_document(std::move(document)),
          m_before(std::move(before)),
          m_after(std::move(after)),
          m_carried(std::move(carried)),
          m_description(std::move(description)) {}

    void execute() override {
        // Pushed with the change already drawn: the first execute is a redo
        // only after an undo.
        if (m_drawn) {
            m_drawn = false;
            return;
        }
        apply(m_after, 1.0);
    }
    void undo() override { apply(m_before, -1.0); }
    std::string description() const override { return m_description; }

private:
    void apply(const io::DrawingDocumentSpec& spec, double sign) {
        const auto document = m_document.lock();
        // The window may have let the workbench go first, closing.
        if (m_workbench && document) m_workbench->replay(*document, spec, m_carried, sign);
    }

    QPointer<DrawingWorkbench> m_workbench;
    std::weak_ptr<doc::Document> m_document;
    io::DrawingDocumentSpec m_before;
    io::DrawingDocumentSpec m_after;
    DrawingWorkbench::Carried m_carried;
    std::string m_description;
    bool m_drawn = true;
};

bool DrawingWorkbench::redraw(Sheet& sheet, const QString& verb, std::string* error) {
    const auto document = sheet.document.lock();
    if (!document) {
        if (error != nullptr) *error = "the sheet is closed";
        return false;
    }
    io::DrawingDocumentSpec before = sheet.drawn;
    Carried carried;
    std::string why;
    if (!drawAgain(sheet, &why, &carried)) {
        // Not drawn, not made: the sheet stays as it is shown.
        sheet.spec = std::move(before);
        const QString message = tr("%1: the drawing could not be drawn again: %2")
                                    .arg(verb, QString::fromStdString(why));
        m_host.showStatus(message);
        if (error != nullptr) *error = message.toStdString();
        return false;
    }
    // A form accepted as it was changes nothing: no step, nothing to save.
    const bool same =
        carried.empty() && io::DrawingDocumentIO::serialise(sheet.spec.partPath, before) ==
                               io::DrawingDocumentIO::serialise(sheet.spec.partPath, sheet.spec);
    if (!same) {
        document->undoStack().push(
            std::make_unique<SheetEditCommand>(*this, sheet.document, std::move(before), sheet.spec,
                                               std::move(carried), verb.toStdString()));
    }
    m_host.refreshModifiedIndicators();
    m_host.viewport().update();
    return true;
}

void DrawingWorkbench::listViews(Sheet& sheet) {
    if (sheet.spec.views.empty()) sheet.spec.views = io::DrawingDocumentIO::viewsOf(sheet.drawing);
}

namespace {

/// Refused, with @p message said in the status bar and in @p error.
bool refused(WorkbenchHost& host, const QString& message, std::string* error) {
    host.showStatus(message);
    if (error != nullptr) *error = message.toStdString();
    return false;
}

/// Refused, with @p message in @p error alone: what only a caller naming
/// things (the AI assistant) can get wrong, never a click.
bool refused(const std::string& message, std::string* error) {
    if (error != nullptr) *error = message;
    return false;
}

constexpr const char* kNotASheet = "it is not a drawing sheet";

/// Puts a sheet's spec back as it was when it goes, unless the change it
/// guards reached the drawing (redraw, which keeps or puts back the spec
/// itself): a change refused part-way leaves the sheet as it was, its
/// automatic layout too.
class SpecKept {
public:
    explicit SpecKept(io::DrawingDocumentSpec& spec) : m_spec(spec), m_saved(spec) {}
    ~SpecKept() {
        if (!m_drawing) m_spec = std::move(m_saved);
    }
    SpecKept(const SpecKept&) = delete;
    SpecKept& operator=(const SpecKept&) = delete;
    /// The change goes on to be drawn.
    void drawing() { m_drawing = true; }

private:
    io::DrawingDocumentSpec& m_spec;
    io::DrawingDocumentSpec m_saved;
    bool m_drawing = false;
};

/// A view number a caller gave that the sheet does not have.
std::string noView(std::size_t view) {
    return "the sheet has no view " + std::to_string(view) + " (get_sheet_info lists them)";
}

/// Whether @p held has as many as a view's entry is read with: one more and
/// the sheet would be saved but never open again.
template <typename T>
bool full(const std::vector<T>& held) {
    return held.size() >= io::DrawingDocumentIO::kMaxPerView;
}

/// The datum letters @p spec's views have, in order.
std::vector<std::string> datumLabels(const io::DrawingDocumentSpec& spec) {
    std::vector<std::string> labels;
    for (const io::DrawingViewSpec& v : spec.views) {
        for (const io::DrawingDatumSpec& d : v.datums) labels.push_back(d.label);
    }
    return labels;
}

/// Whether view @p view of @p drawing shows an edge whose name, without its
/// piece, is @p named.
bool showsEdge(const model::Drawing& drawing, std::size_t view, const std::string& named) {
    return view < drawing.views.size() &&
           std::any_of(drawing.views[view].edges.begin(), drawing.views[view].edges.end(),
                       [&](const model::ProjectedEdge& e) {
                           return model::withoutPiece(model::logicalEdge(e.sourceEdge.tag())) ==
                                  named;
                       });
}

/// Why an edge gives an auxiliary view no line to look square to.
enum class NoLine { None, NotShown, EndOn, NotStraight };

/// The line the edge @p named is drawn as in @p view (view space): the two
/// points of it farthest apart, when all it shows of it lies on the line
/// between them. A circle seen edge-on is such a line too: what matters is
/// how it is drawn. None, with why in @p why, when the view does not show it,
/// shows it end-on (a point) or not straight.
std::optional<std::pair<math::Vec2, math::Vec2>> lineOfEdge(const model::DrawingView& view,
                                                            const std::string& named, NoLine& why) {
    std::vector<math::Vec2> points;
    for (const model::ProjectedEdge& e : view.edges) {
        if (model::withoutPiece(model::logicalEdge(e.sourceEdge.tag())) != named) continue;
        points.push_back(e.a);
        points.push_back(e.b);
    }
    if (points.empty()) {
        why = NoLine::NotShown;
        return std::nullopt;
    }
    const auto farthestFrom = [&points](const math::Vec2& from) {
        math::Vec2 far = from;
        double best = -1.0;
        for (const math::Vec2& p : points) {
            const double d = distance(from, p);
            if (d > best) {
                best = d;
                far = p;
            }
        }
        return far;
    };
    const math::Vec2 a = farthestFrom(points.front());
    const math::Vec2 b = farthestFrom(a);
    const double length = distance(a, b);
    const double size = std::max({1.0, view.width(), view.height()});
    if (!std::isfinite(length) || length < 1e-6 * size) {
        why = NoLine::EndOn;
        return std::nullopt;
    }
    const math::Vec2 along{(b.x - a.x) / length, (b.y - a.y) / length};
    for (const math::Vec2& p : points) {
        if (std::abs((p.x - a.x) * along.y - (p.y - a.y) * along.x) > 1e-6 * size) {
            why = NoLine::NotStraight;
            return std::nullopt;
        }
    }
    why = NoLine::None;
    return std::make_pair(a, b);
}

/// The same frame: the same characteristic, zone, tolerance, condition and
/// datums.
bool sameFrame(const model::FeatureControlFrame& a, const model::FeatureControlFrame& b) {
    return a.characteristic == b.characteristic && a.tolerance == b.tolerance &&
           a.diameterZone == b.diameterZone && a.modifier == b.modifier &&
           a.datumRefs == b.datumRefs;
}

/// The standard scales a detail of a view drawn at @p viewScale can be drawn
/// at: those larger, smallest first.
std::vector<double> detailScales(double viewScale) {
    std::vector<double> larger;
    for (const double s : model::DrawingGenerator::standardScales()) {
        if (s > viewScale * (1.0 + 1e-9)) larger.push_back(s);
    }
    std::sort(larger.begin(), larger.end());
    return larger;
}

/// A detail's scale when none is chosen: twice its view's, or the next of
/// @p larger above that, or the largest.
double defaultDetailScale(const std::vector<double>& larger, double viewScale) {
    for (const double s : larger) {
        if (s >= 2.0 * viewScale - 1e-9) return s;
    }
    return larger.back();
}

/// Whether @p a and @p b are one label as a caption reads it: "a" and "A"
/// are one.
bool sameLabel(const std::string& a, const std::string& b) {
    const auto fold = [](char c) { return c >= 'a' && c <= 'z' ? static_cast<char>(c - 32) : c; };
    return a.size() == b.size() &&
           std::equal(a.begin(), a.end(), b.begin(),
                      [&fold](char x, char y) { return fold(x) == fold(y); });
}

/// Whether a view of @p spec, or of @p drawn, is labelled @p label.
bool labelUsed(const std::vector<io::DrawingViewSpec>& spec,
               const std::vector<model::DrawingView>& drawn, const std::string& label) {
    const auto same = [&label](const auto& v) { return sameLabel(v.label, label); };
    return std::any_of(spec.begin(), spec.end(), same) ||
           std::any_of(drawn.begin(), drawn.end(), same);
}

}  // namespace

const io::DrawingDocumentSpec* DrawingWorkbench::specOf(const doc::Document* document) const {
    const Sheet* sheet = sheetOf(document);
    return sheet != nullptr ? &sheet->spec : nullptr;
}

const model::Drawing* DrawingWorkbench::drawnViews(const doc::Document* document) const {
    const Sheet* sheet = sheetOf(document);
    return sheet != nullptr ? &sheet->drawing : nullptr;
}

const topo::Solid* DrawingWorkbench::solidOf(doc::Document& document, std::string* error) {
    Sheet* sheet = sheetOf(&document);
    if (sheet == nullptr) {
        refused(kNotASheet, error);
        return nullptr;
    }
    const auto source = sourceFor(*sheet, error);
    return source ? source->solid.get() : nullptr;
}

const std::vector<io::HoleNote>* DrawingWorkbench::holesOf(doc::Document& document,
                                                           std::string* error) {
    Sheet* sheet = sheetOf(&document);
    if (sheet == nullptr) {
        refused(kNotASheet, error);
        return nullptr;
    }
    const auto source = sourceFor(*sheet, error);
    return source ? &source->holes : nullptr;
}

bool DrawingWorkbench::setTitleBlock(doc::Document& document, const model::TitleBlock& block,
                                     const model::Sheet& paper, bool* fits, std::string* error) {
    const QString verb = tr("Title Block");
    if (fits != nullptr) *fits = true;
    Sheet* sheet = sheetOf(&document);
    if (sheet == nullptr) return refused(kNotASheet, error);
    const model::Sheet paperWas = sheet->spec.sheet;
    sheet->spec.titleBlock = block;
    sheet->spec.sheet.size = paper.size;
    sheet->spec.sheet.orientation = paper.orientation;
    // A new paper: the views are laid out on it again.
    if (paper.size != paperWas.size || paper.orientation != paperWas.orientation) {
        std::string why;
        if (!layOutAgain(*sheet, sheet->spec.scale, fits, &why)) {
            sheet->spec = sheet->drawn;
            return refused(m_host, tr("%1: %2").arg(verb, QString::fromStdString(why)), error);
        }
    }
    if (!redraw(*sheet, verb, error)) return false;
    // New paper, in view; the same paper is left as the user has it.
    const bool newPaper = paper.size != paperWas.size || paper.orientation != paperWas.orientation;
    if (newPaper && m_host.currentDocument() == &document) shown(document);
    return true;
}

bool DrawingWorkbench::setScale(doc::Document& document, double scale, bool* fits,
                                std::string* error) {
    const QString verb = tr("Drawing Scale");
    Sheet* sheet = sheetOf(&document);
    if (sheet == nullptr) return refused(kNotASheet, error);
    std::string why;
    if (!layOutAgain(*sheet, scale, fits, &why)) {
        sheet->spec = sheet->drawn;
        return refused(m_host, tr("%1: %2").arg(verb, QString::fromStdString(why)), error);
    }
    return redraw(*sheet, verb, error);
}

bool DrawingWorkbench::moveView(doc::Document& document, std::size_t view, const math::Vec2& by,
                                std::string* error) {
    Sheet* sheet = sheetOf(&document);
    if (sheet == nullptr) return refused(kNotASheet, error);
    if (view >= sheet->drawing.views.size()) return refused(noView(view), error);
    if (std::abs(by.x) < 1e-9 && std::abs(by.y) < 1e-9) return true;  // nowhere: no change
    SpecKept kept(sheet->spec);
    listViews(*sheet);
    if (view >= sheet->spec.views.size()) return refused(noView(view), error);
    math::Vec2& at = sheet->spec.views[view].placement;
    at = {at.x + by.x, at.y + by.y};
    sheet->spec.version = 3;
    kept.drawing();
    return redraw(*sheet, tr("Move View"), error);
}

bool DrawingWorkbench::removeView(doc::Document& document, std::size_t view, int* taken,
                                  std::string* error) {
    const QString verb = tr("Remove View");
    Sheet* sheet = sheetOf(&document);
    if (sheet == nullptr) return refused(kNotASheet, error);
    SpecKept kept(sheet->spec);
    listViews(*sheet);
    auto& views = sheet->spec.views;
    if (view >= views.size()) return refused(noView(view), error);

    // It goes, and the views taken from it with it; the rest keep their
    // sources, counted again.
    std::vector<bool> gone(views.size(), false);
    gone[view] = true;
    for (std::size_t i = 0; i < views.size(); ++i) {
        if (views[i].source == static_cast<int>(view)) gone[i] = true;
    }
    if (std::all_of(gone.begin(), gone.end(), [](bool g) { return g; })) {
        return refused(m_host, tr("%1: a sheet keeps at least one view").arg(verb), error);
    }
    std::vector<int> renumbered(views.size(), -1);
    std::vector<io::DrawingViewSpec> remaining;
    for (std::size_t i = 0; i < views.size(); ++i) {
        if (gone[i]) continue;
        renumbered[i] = static_cast<int>(remaining.size());
        remaining.push_back(views[i]);
    }
    for (io::DrawingViewSpec& v : remaining) {
        if (v.source >= 0) v.source = renumbered[static_cast<std::size_t>(v.source)];
    }
    const auto with = std::count(gone.begin(), gone.end(), true) - 1;
    views = std::move(remaining);
    sheet->spec.version = 3;
    kept.drawing();
    if (!redraw(*sheet, verb, error)) return false;
    if (taken != nullptr) *taken = static_cast<int>(with);
    if (with > 0) {
        m_host.showStatus(tr("%1: the views taken from it went with it (%2)").arg(verb).arg(with),
                          15000);
    }
    return true;
}

bool DrawingWorkbench::setViewSwitches(doc::Document& document, std::size_t view, bool hidden,
                                       bool tangent, bool centreLines, std::string* error) {
    Sheet* sheet = sheetOf(&document);
    if (sheet == nullptr) return refused(kNotASheet, error);
    if (view >= sheet->drawing.views.size()) return refused(noView(view), error);
    const model::DrawingView& now = sheet->drawing.views[view];
    if (now.showHidden == hidden && now.showTangentEdges == tangent &&
        now.showCentreLines == centreLines) {
        return true;  // as it is: no change
    }
    SpecKept kept(sheet->spec);
    listViews(*sheet);
    if (view >= sheet->spec.views.size()) return refused(noView(view), error);
    io::DrawingViewSpec& chosen = sheet->spec.views[view];
    chosen.showHidden = hidden;
    chosen.showTangentEdges = tangent;
    chosen.showCentreLines = centreLines;
    sheet->spec.version = 3;
    kept.drawing();
    return redraw(*sheet, tr("View Properties"), error);
}

bool DrawingWorkbench::addEdgeDimension(doc::Document& document, std::size_t view,
                                        const std::string& edge, std::string* error) {
    const QString verb = tr("Add Dimension");
    Sheet* sheet = sheetOf(&document);
    if (sheet == nullptr) return refused(kNotASheet, error);
    SpecKept kept(sheet->spec);
    listViews(*sheet);
    if (view >= sheet->spec.views.size()) return refused(noView(view), error);
    // A curve is dimensioned whole, by its own name, not one chord's.
    const std::string tag = model::logicalEdge(edge);
    if (view >= sheet->drawing.views.size() ||
        std::none_of(sheet->drawing.views[view].edges.begin(),
                     sheet->drawing.views[view].edges.end(), [&](const model::ProjectedEdge& e) {
                         return model::logicalEdge(e.sourceEdge.tag()) == tag;
                     })) {
        return refused("view " + std::to_string(view) + " shows no edge named \"" + edge +
                           "\" (list_view_edges names those it shows)",
                       error);
    }
    auto& dimensions = sheet->spec.views[view].dimensions;
    if (full(dimensions)) {
        return refused(m_host,
                       tr("%1: that view holds %2 of them, as many as a view keeps")
                           .arg(verb)
                           .arg(io::DrawingDocumentIO::kMaxPerView),
                       error);
    }
    // A circle or arc is dimensioned by its diameter or radius, anything else
    // by its length: measured from the part as it is.
    std::string why;
    const auto source = sourceFor(*sheet, &why);
    if (!source) return refused(m_host, tr("%1: %2").arg(verb, QString::fromStdString(why)), error);
    const topo::Solid* solid = source->solid.get();
    if (std::any_of(dimensions.begin(), dimensions.end(), [&](const auto& d) {
            return io::DrawingDocumentIO::sameEdge(*solid, d.edge, tag);
        })) {
        return refused(
            m_host,
            tr("%1: that edge is dimensioned already; Remove Dimension removes it").arg(verb),
            error);
    }

    const topo::Edge* named = nullptr;
    for (const topo::Edge& e : solid->edges()) {
        if (model::logicalEdge(e.topoId.tag()) == tag) {
            named = &e;
            break;
        }
    }
    if (named == nullptr) return refused("the part has no edge named \"" + edge + "\"", error);
    io::DrawingDimensionSpec dimension{tag, io::DrawingDimensionSpec::Kind::Length};
    double measured = 0.0;
    if (model::DrawingDimensioner::measureRadius(*solid, named->topoId, measured)) {
        // A whole circle, or an arc: a curve is one edge of many chords by
        // one name. It is whole when its chords close, every end shared.
        std::map<const topo::Vertex*, int> ends;
        for (const topo::Edge& e : solid->edges()) {
            if (model::logicalEdge(e.topoId.tag()) != tag || e.halfEdge == nullptr ||
                e.halfEdge->twin == nullptr) {
                continue;
            }
            ++ends[e.halfEdge->origin];
            ++ends[e.halfEdge->twin->origin];
        }
        const bool closed =
            !ends.empty() && std::all_of(ends.begin(), ends.end(),
                                         [](const auto& end) { return end.second % 2 == 0; });
        dimension.kind = closed ? io::DrawingDimensionSpec::Kind::Diameter
                                : io::DrawingDimensionSpec::Kind::Radius;
    } else if (!model::DrawingDimensioner::isStraight(*solid, tag)) {
        // Neither a circle nor straight (an ellipse, a lofted edge): no one
        // number says how large it is.
        return refused(
            m_host,
            tr("%1: that edge is curved, but not a circle or arc; its size is not stated")
                .arg(verb),
            error);
    } else if (!model::DrawingDimensioner::measureEdge(*solid, named->topoId, measured) ||
               measured < 1e-9) {
        return refused(m_host, tr("%1: that edge has no length to state").arg(verb), error);
    }
    dimensions.push_back(std::move(dimension));
    sheet->spec.version = 3;
    kept.drawing();
    return redraw(*sheet, verb, error);
}

bool DrawingWorkbench::removeEdgeDimensions(doc::Document& document, std::size_t view,
                                            const std::string& edge, std::string* error,
                                            std::string* note) {
    const QString verb = tr("Remove Dimension");
    Sheet* sheet = sheetOf(&document);
    if (sheet == nullptr) return refused(kNotASheet, error);
    SpecKept kept(sheet->spec);
    listViews(*sheet);
    if (view >= sheet->spec.views.size()) {
        return refused(m_host, tr("%1: that edge has no dimension").arg(verb), error);
    }
    auto& dimensions = sheet->spec.views[view].dimensions;
    const std::string tag = model::logicalEdge(edge);
    // The callout of that edge's hole too, from whichever edge of it: by the
    // hole when the part's holes are known, else by the edge.
    const std::string named = model::withoutPiece(tag);
    std::string unread;
    const auto source = sourceFor(*sheet, &unread);
    const io::HoleNote* hole =
        source ? io::DrawingDocumentIO::holeOfEdge(source->holes, named) : nullptr;
    // One kept by another name of the same edge too.
    const auto sameEdge = [&](const std::string& given) {
        return source && io::DrawingDocumentIO::sameEdge(*source->solid, given, tag);
    };
    const auto ofThatEdge = [&](const std::string& given) {
        const std::string other = model::withoutPiece(model::logicalEdge(given));
        return other == named || sameEdge(given) ||
               (hole != nullptr && io::DrawingDocumentIO::holeOfEdge(source->holes, other) == hole);
    };
    auto removed = std::erase_if(dimensions, [&](const io::DrawingDimensionSpec& d) {
        return d.edge == tag || sameEdge(d.edge);
    });
    io::DrawingViewSpec& shown = sheet->spec.views[view];
    removed += std::erase_if(shown.holeCallouts, ofThatEdge);
    removed += std::erase_if(shown.tolerances,
                             [&](const io::DrawingToleranceSpec& t) { return ofThatEdge(t.edge); });
    std::vector<std::string> gone;
    removed += std::erase_if(shown.datums, [&](const io::DrawingDatumSpec& d) {
        if (!ofThatEdge(d.edge)) return false;
        gone.push_back(d.label);
        return true;
    });
    if (removed == 0) return refused(m_host, tr("%1: that edge has no dimension").arg(verb), error);
    // A frame still referring to a datum removed: said, not removed with it.
    std::vector<std::string> cited;
    for (const std::string& label : gone) {
        for (const io::DrawingViewSpec& v : sheet->spec.views) {
            for (const io::DrawingToleranceSpec& t : v.tolerances) {
                const auto& refs = t.frame.datumRefs;
                if (std::find(refs.begin(), refs.end(), label) != refs.end() &&
                    std::find(cited.begin(), cited.end(), label) == cited.end()) {
                    cited.push_back(label);
                }
            }
        }
    }
    kept.drawing();
    if (!redraw(*sheet, verb, error)) return false;
    if (!cited.empty()) {
        QStringList letters;
        for (const std::string& label : cited) letters << QString::fromStdString(label);
        const QString said = tr("%1: frames still refer to datum %2, which the sheet no longer has")
                                 .arg(verb, letters.join(QStringLiteral(", ")));
        m_host.showStatus(said);
        if (note != nullptr) *note = said.toStdString();
    }
    return true;
}

bool DrawingWorkbench::addTolerance(doc::Document& document, std::size_t view,
                                    const std::string& edge,
                                    const model::FeatureControlFrame& frame, std::string* error) {
    const QString verb = tr("Add Geometric Tolerance");
    Sheet* sheet = sheetOf(&document);
    if (sheet == nullptr) return refused(kNotASheet, error);
    SpecKept kept(sheet->spec);
    listViews(*sheet);
    if (view >= sheet->spec.views.size()) return refused(noView(view), error);
    const std::string named = model::withoutPiece(model::logicalEdge(edge));
    if (!showsEdge(sheet->drawing, view, named)) {
        return refused("view " + std::to_string(view) + " shows no edge named \"" + edge +
                           "\" (list_view_edges names those it shows)",
                       error);
    }
    const std::string wrong = model::Gdt::check(frame);
    if (!wrong.empty()) {
        return refused(m_host, tr("%1: %2").arg(verb, QString::fromStdString(wrong)), error);
    }
    // Its datums are ones the sheet has, on another feature than this one.
    const std::vector<std::string> labels = datumLabels(sheet->spec);
    io::DrawingViewSpec& shown = sheet->spec.views[view];
    for (const std::string& label : frame.datumRefs) {
        if (std::find(labels.begin(), labels.end(), label) == labels.end()) {
            return refused(m_host,
                           tr("%1: the sheet has no datum %2; Add Datum Feature puts one on an "
                              "edge first")
                               .arg(verb, QString::fromStdString(label)),
                           error);
        }
        if (std::any_of(shown.datums.begin(), shown.datums.end(), [&](const auto& d) {
                return d.label == label && model::withoutPiece(model::logicalEdge(d.edge)) == named;
            })) {
            return refused(m_host,
                           tr("%1: that edge is datum %2 itself; a frame on it refers to "
                              "other datums")
                               .arg(verb, QString::fromStdString(label)),
                           error);
        }
    }
    if (full(shown.tolerances)) {
        return refused(m_host,
                       tr("%1: that view holds %2 of them, as many as a view keeps")
                           .arg(verb)
                           .arg(io::DrawingDocumentIO::kMaxPerView),
                       error);
    }
    if (std::any_of(shown.tolerances.begin(), shown.tolerances.end(),
                    [&](const auto& t) { return t.edge == named && sameFrame(t.frame, frame); })) {
        return refused(m_host, tr("%1: that edge has that frame already").arg(verb), error);
    }
    io::DrawingToleranceSpec tolerance{named, frame};
    tolerance.frame.feature = {};
    shown.tolerances.push_back(std::move(tolerance));
    sheet->spec.version = 3;
    kept.drawing();
    return redraw(*sheet, verb, error);
}

bool DrawingWorkbench::addDatum(doc::Document& document, std::size_t view, const std::string& edge,
                                const std::string& label, std::string* error, std::string* given) {
    const QString verb = tr("Add Datum Feature");
    Sheet* sheet = sheetOf(&document);
    if (sheet == nullptr) return refused(kNotASheet, error);
    SpecKept kept(sheet->spec);
    listViews(*sheet);
    if (view >= sheet->spec.views.size()) return refused(noView(view), error);
    const std::string named = model::withoutPiece(model::logicalEdge(edge));
    if (!showsEdge(sheet->drawing, view, named)) {
        return refused("view " + std::to_string(view) + " shows no edge named \"" + edge +
                           "\" (list_view_edges names those it shows)",
                       error);
    }
    const std::vector<std::string> labels = datumLabels(sheet->spec);
    std::string letter = label;
    for (char& c : letter) {
        if (c >= 'a' && c <= 'z') c = static_cast<char>(c - 'a' + 'A');
    }
    if (letter.empty()) letter = model::Gdt::nextDatumLabel(labels);
    if (!model::Gdt::usableDatumLabel(letter)) {
        return refused(m_host,
                       tr("%1: \"%2\" is not a datum letter: one or two capitals, not I, O or Q")
                           .arg(verb, QString::fromStdString(label)),
                       error);
    }
    if (std::find(labels.begin(), labels.end(), letter) != labels.end()) {
        return refused(
            m_host,
            tr("%1: the sheet has datum %2 already").arg(verb, QString::fromStdString(letter)),
            error);
    }
    io::DrawingViewSpec& shown = sheet->spec.views[view];
    if (full(shown.datums)) {
        return refused(m_host,
                       tr("%1: that view holds %2 of them, as many as a view keeps")
                           .arg(verb)
                           .arg(io::DrawingDocumentIO::kMaxPerView),
                       error);
    }
    const auto same = std::find_if(shown.datums.begin(), shown.datums.end(), [&](const auto& d) {
        return model::withoutPiece(model::logicalEdge(d.edge)) == named;
    });
    if (same != shown.datums.end()) {
        return refused(
            m_host,
            tr("%1: that edge is datum %2 already").arg(verb, QString::fromStdString(same->label)),
            error);
    }
    shown.datums.push_back({named, letter});
    sheet->spec.version = 3;
    kept.drawing();
    if (!redraw(*sheet, verb, error)) return false;
    if (given != nullptr) *given = letter;
    return true;
}

bool DrawingWorkbench::addHoleCallout(doc::Document& document, std::size_t view,
                                      const std::string& edge, std::string* error) {
    const QString verb = tr("Hole Callout");
    Sheet* sheet = sheetOf(&document);
    if (sheet == nullptr) return refused(kNotASheet, error);
    SpecKept kept(sheet->spec);
    listViews(*sheet);
    if (view >= sheet->spec.views.size()) return refused(noView(view), error);
    const std::string named = model::withoutPiece(model::logicalEdge(edge));
    if (view >= sheet->drawing.views.size() ||
        std::none_of(sheet->drawing.views[view].edges.begin(),
                     sheet->drawing.views[view].edges.end(), [&](const model::ProjectedEdge& e) {
                         return model::withoutPiece(model::logicalEdge(e.sourceEdge.tag())) ==
                                named;
                     })) {
        return refused("view " + std::to_string(view) + " shows no edge named \"" + edge +
                           "\" (list_view_edges names those it shows)",
                       error);
    }
    std::string why;
    const auto source = sourceFor(*sheet, &why);
    if (!source) return refused(m_host, tr("%1: %2").arg(verb, QString::fromStdString(why)), error);
    const io::HoleNote* hole = io::DrawingDocumentIO::holeOfEdge(source->holes, named);
    if (hole == nullptr) {
        return refused(m_host, tr("%1: that edge is not a hole's (a Hole feature's)").arg(verb),
                       error);
    }
    // One callout a hole in a view: each states all of its copies, from
    // whichever edge of whichever copy.
    auto& callouts = sheet->spec.views[view].holeCallouts;
    if (full(callouts)) {
        return refused(m_host,
                       tr("%1: that view holds %2 of them, as many as a view keeps")
                           .arg(verb)
                           .arg(io::DrawingDocumentIO::kMaxPerView),
                       error);
    }
    if (std::any_of(callouts.begin(), callouts.end(), [&](const std::string& c) {
            return io::DrawingDocumentIO::holeOfEdge(
                       source->holes, model::withoutPiece(model::logicalEdge(c))) == hole;
        })) {
        return refused(
            m_host,
            tr("%1: that hole is called out already; Remove Dimension removes it").arg(verb),
            error);
    }
    callouts.push_back(named);
    sheet->spec.version = 3;
    kept.drawing();
    return redraw(*sheet, verb, error);
}

void DrawingWorkbench::replay(doc::Document& document, const io::DrawingDocumentSpec& spec,
                              const Carried& carried, double sign) {
    Sheet* sheet = sheetOf(&document);
    if (sheet == nullptr) return;
    // The step is taken whether or not the views can be drawn now: the spec,
    // and what the change carried with its views (back, or again: just
    // that), follow the undo stack.
    sheet->spec = spec;
    sheet->drawn = spec;
    auto& draft = document.draftDocument();
    for (const auto& [id, by] : carried) {
        if (draft::DraftEntity* entity = draft.findEntity(id)) {
            entity->translate(by * sign);
            draft.updateEntityBounds(id);
        }
    }
    std::string error;
    const auto source = sourceFor(*sheet, &error);
    if (source) {
        model::Drawing drawing;
        draw(document, sheet->spec, *source, &drawing);
        sheet->drawing = std::move(drawing);
        sheet->drawn = sheet->spec;
        sheet->viewsBehind = false;
    } else {
        // Drawn where they stand when the part can be read again.
        sheet->viewsBehind = true;
        m_host.showStatus(
            tr("The drawing could not be drawn again: %1").arg(QString::fromStdString(error)));
    }
    m_host.refreshModifiedIndicators();
    m_host.viewport().update();
}

void DrawingWorkbench::onTitleBlock() {
    const QString verb = tr("Title Block");
    const Sheet* active = activeSheet(verb);
    if (active == nullptr) return;
    // What the form starts from; the sheet is found again when it closes.
    const std::shared_ptr<doc::Document> document = active->document.lock();
    const model::TitleBlock tb = active->spec.titleBlock;
    const model::Sheet paperWas = active->spec.sheet;
    FeatureForm form(m_host.dialogParent(), verb);
    const auto field = [&form](const char* name, const QString& label, const std::string& value) {
        return form.text(QString::fromLatin1(name), label, QString::fromStdString(value));
    };
    auto* title = field("title", tr("Title:"), tb.title);
    auto* number = field("partNumber", tr("Part number:"), tb.partNumber);
    auto* revision = field("revision", tr("Revision:"), tb.revision);
    auto* drawnBy = field("drawnBy", tr("Drawn by:"), tb.drawnBy);
    auto* date = field("date", tr("Date:"), tb.date);
    auto* material = field("material", tr("Material:"), tb.material);
    auto* company = field("company", tr("Company:"), tb.company);
    auto* sheetNumber = field("sheetNumber", tr("Sheet:"), tb.sheetNumber);
    QStringList papers;
    int current = 0;
    for (const model::PaperSize size : paperSizes()) {
        if (size == paperWas.size) current = static_cast<int>(papers.size());
        papers << QString::fromStdString(model::paperSizeName(size));
    }
    auto* paper = form.choice(QStringLiteral("paper"), tr("Paper:"), papers);
    paper->setCurrentIndex(current);
    auto* orientation = form.choice(QStringLiteral("orientation"), tr("Orientation:"),
                                    {tr("Landscape"), tr("Portrait")});
    orientation->setCurrentIndex(paperWas.orientation == model::Orientation::Landscape ? 0 : 1);
    if (!form.exec()) return;
    // The form ran the events: the sheet is found again, not remembered.
    Sheet* sheet = sheetOf(document.get());
    if (sheet == nullptr) return;

    const auto read = [](QLineEdit* edit) { return edit->text().trimmed().toStdString(); };
    model::TitleBlock fields = sheet->spec.titleBlock;
    fields.title = read(title);
    fields.partNumber = read(number);
    fields.revision = read(revision);
    fields.drawnBy = read(drawnBy);
    fields.date = read(date);
    fields.material = read(material);
    fields.company = read(company);
    fields.sheetNumber = read(sheetNumber);
    model::Sheet chosen = sheet->spec.sheet;
    chosen.size = paperSizes()[static_cast<size_t>(std::max(paper->currentIndex(), 0))];
    chosen.orientation = orientation->currentIndex() == 1 ? model::Orientation::Portrait
                                                          : model::Orientation::Landscape;
    bool fits = true;
    if (!setTitleBlock(*document, fields, chosen, &fits, nullptr)) return;  // said
    if (!fits) {
        m_host.showStatus(tr("Not every view has room on this paper: those without are beside it"),
                          15000);
    }
}

void DrawingWorkbench::onScale() {
    const QString verb = tr("Drawing Scale");
    const Sheet* active = activeSheet(verb);
    if (active == nullptr) return;
    const std::shared_ptr<doc::Document> document = active->document.lock();
    const double scaleWas = active->spec.scale;
    QStringList scales{tr("Largest that fits")};
    int current = 0;
    for (const double s : model::DrawingGenerator::standardScales()) {
        if (std::abs(s - scaleWas) < 1e-12) current = static_cast<int>(scales.size());
        scales << QString::fromStdString(model::DrawingGenerator::scaleName(s));
    }
    FeatureForm form(m_host.dialogParent(), verb);
    auto* choice = form.choice(QStringLiteral("scale"), tr("Scale:"), scales);
    choice->setCurrentIndex(current);
    if (!form.exec()) return;
    // The form ran the events: the sheet is found again, not remembered.
    Sheet* sheet = sheetOf(document.get());
    if (sheet == nullptr) return;
    const int index = choice->currentIndex();
    const double scale =
        index <= 0 ? 0.0
                   : model::DrawingGenerator::standardScales()[static_cast<size_t>(index - 1)];
    bool fits = true;
    if (!setScale(*document, scale, &fits, nullptr)) return;  // said
    if (!fits) {
        m_host.showStatus(tr("At this scale not every view has room on the sheet: those without "
                             "are beside it"),
                          15000);
    }
}

bool DrawingWorkbench::layOutAgain(Sheet& sheet, double scale, bool* fits, std::string* error) {
    if (fits != nullptr) *fits = true;
    io::DrawingDocumentSpec& spec = sheet.spec;
    if (spec.views.empty()) {
        // The automatic layout: laid out at the scale when it is drawn.
        spec.scale = scale;
        spec.version = 3;
        return true;
    }
    const auto source = sourceFor(sheet, error);
    if (!source) return false;
    const topo::Solid* solid = source->solid.get();
    spec.scale = scale;
    spec.version = 3;
    const model::TitleBlock room = roomFor(sheet);

    // Laid out as before, by the faceted part, an exact part's too: the scale chosen and the
    // views' places are master's, and the views are drawn from the exact faces at that scale.
    double chosen = 1.0;
    const model::Drawing layout = model::DrawingGenerator::sheetLayout(
        source->faceted ? *source->faceted : *solid, spec.sheet, room, spec.gap, &chosen, scale);
    // The standard views the sheet still has, laid out anew, each keeping
    // its switches and dimensions; one removed stays removed.
    const std::vector<io::DrawingViewSpec> before = spec.views;
    std::vector<io::DrawingViewSpec> views;
    for (const io::DrawingViewSpec& laid : io::DrawingDocumentIO::viewsOf(layout)) {
        const auto was = std::find_if(before.begin(), before.end(), [&](const auto& v) {
            return v.role == model::ViewRole::Projection && v.kind == laid.kind;
        });
        if (was == before.end()) continue;
        io::DrawingViewSpec kept = laid;
        kept.showHidden = was->showHidden;
        kept.showTangentEdges = was->showTangentEdges;
        kept.showCentreLines = was->showCentreLines;
        kept.dimensions = was->dimensions;
        kept.holeCallouts = was->holeCallouts;
        kept.tolerances = was->tolerances;
        kept.datums = was->datums;
        views.push_back(std::move(kept));
    }
    const std::size_t standard = views.size();
    // Each section and detail, taken from the same view laid out anew: a
    // section at the sheet's scale, a detail as many times its view's.
    for (const io::DrawingViewSpec& v : before) {
        if (v.role == model::ViewRole::Projection) continue;
        io::DrawingViewSpec kept = v;
        kept.source = -1;
        double ratio = 1.0;
        if (v.source >= 0 && static_cast<std::size_t>(v.source) < before.size()) {
            const io::DrawingViewSpec& from = before[static_cast<std::size_t>(v.source)];
            for (std::size_t i = 0; i < standard; ++i) {
                if (views[i].kind == from.kind) kept.source = static_cast<int>(i);
            }
            ratio = v.scale / from.scale;
        }
        if (kept.source < 0) continue;  // its view is gone, and it with it
        kept.scale = chosen;
        if (v.role == model::ViewRole::Detail) {
            // As many times its view's as before, at the standard scale that
            // is at least that.
            const auto& scales = model::DrawingGenerator::standardScales();  // largest first
            kept.scale = scales.front();
            for (const double s : scales) {
                if (s >= ratio * chosen * (1.0 - 1e-9)) kept.scale = s;
            }
        }
        views.push_back(kept);
    }
    spec.views = std::move(views);

    // Placed again, one after another, where there is room.
    const model::Drawing built = io::DrawingDocumentIO::build(*solid, spec);
    model::Drawing placed;
    placed.views.assign(built.views.begin(),
                        built.views.begin() + static_cast<std::ptrdiff_t>(standard));
    for (std::size_t i = standard; i < built.views.size(); ++i) {
        model::DrawingView view = built.views[i];
        bool fit = true;
        view.placement =
            model::DrawingGenerator::freePlacement(placed, view, spec.sheet, room, spec.gap, &fit);
        spec.views[i].placement = view.placement;
        if (!fit && fits != nullptr) *fits = false;
        placed.views.push_back(std::move(view));
    }
    return true;
}

int DrawingWorkbench::viewAt(const Sheet& sheet, const math::Vec2& at, bool projectionOnly) {
    const auto& views = sheet.drawing.views;
    for (std::size_t i = views.size(); i-- > 0;) {  // the last drawn is on top
        const model::DrawingView& v = views[i];
        if (projectionOnly && v.role != model::ViewRole::Projection) continue;
        const math::Vec2 low = v.placement;
        const math::Vec2 high{low.x + v.sheetWidth(), low.y + v.sheetHeight()};
        if (at.x >= low.x && at.x <= high.x && at.y >= low.y && at.y <= high.y) {
            return static_cast<int>(i);
        }
    }
    return -1;
}

QString DrawingWorkbench::nextLabel(const Sheet& sheet) {
    const auto used = [&sheet](const std::string& label) {
        return labelUsed(sheet.spec.views, sheet.drawing.views, label);
    };
    // Letters that are not read as numbers or as each other are left out.
    for (char c = 'A'; c <= 'Z'; ++c) {
        if (c == 'I' || c == 'O' || c == 'Q') continue;
        if (!used(std::string(1, c))) return QString(QLatin1Char(c));
    }
    // Then Z1, Z2...: a sheet has few enough views that one is free.
    for (std::size_t n = 1;; ++n) {
        const std::string label = "Z" + std::to_string(n);
        if (!used(label)) return QString::fromStdString(label);
    }
}

bool DrawingWorkbench::addView(Sheet& sheet, const model::DrawingView& view,
                               io::DrawingViewSpec spec, const QString& verb, bool* fits,
                               std::string* error) {
    // One more and the sheet would be saved but never open again.
    const std::size_t views =
        sheet.spec.views.empty() ? sheet.drawing.views.size() : sheet.spec.views.size();
    if (views >= io::DrawingDocumentIO::kMaxViews) {
        return refused(m_host,
                       tr("%1: a sheet holds at most %2 views")
                           .arg(verb)
                           .arg(io::DrawingDocumentIO::kMaxViews),
                       error);
    }
    // An automatic sheet becomes the views it shows, and this one with them.
    listViews(sheet);
    sheet.spec.version = 3;
    bool room = true;
    spec.placement = model::DrawingGenerator::freePlacement(sheet.drawing, view, sheet.spec.sheet,
                                                            roomFor(sheet), sheet.spec.gap, &room);
    sheet.spec.views.push_back(std::move(spec));
    if (!redraw(sheet, verb, error)) return false;  // the spec is put back
    if (fits != nullptr) *fits = room;
    m_host.showStatus(room ? tr("%1: placed where there was room; Move View moves it").arg(verb)
                           : tr("%1: no room on the sheet, so it is beside it; move it with Move "
                                "View, or choose a smaller scale")
                                 .arg(verb),
                      15000);
    return true;
}

std::optional<std::string> DrawingWorkbench::viewLabel(const Sheet& sheet, const std::string& typed,
                                                       const QString& verb, std::string* error) {
    std::string label = labelFrom(QString::fromStdString(typed));
    if (label.empty()) return nextLabel(sheet).toStdString();
    // Two sections A-A on a sheet would be read as one, and so would A-A and
    // a-a.
    if (labelUsed(sheet.spec.views, sheet.drawing.views, label)) {
        refused(m_host,
                tr("%1: another view is labelled %2 already; %3 is free")
                    .arg(verb, QString::fromStdString(label), nextLabel(sheet)),
                error);
        return std::nullopt;
    }
    return label;
}

bool DrawingWorkbench::addSectionView(doc::Document& document, std::size_t view, bool vertical,
                                      double offset, bool towardPositive, const std::string& label,
                                      bool* fits, std::string* error, std::size_t* added,
                                      std::string* given) {
    const QString verb = tr("Add Section View");
    Sheet* sheet = sheetOf(&document);
    if (sheet == nullptr) return refused(kNotASheet, error);
    if (view >= sheet->drawing.views.size()) return refused(noView(view), error);
    const model::DrawingView from = sheet->drawing.views[view];
    // The form lists only these: only a caller naming views gets here.
    if (from.role != model::ViewRole::Projection || from.kind == model::StandardView::Isometric) {
        return refused("view " + std::to_string(view) +
                           " is not a front, top or side view, which a section is cut through",
                       error);
    }
    if (!std::isfinite(offset)) return refused("the cut's offset is not a number", error);
    const std::optional<std::string> name = viewLabel(*sheet, label, verb, error);
    if (!name) return false;

    // The cut in the model: square to the view, through the point at the
    // offset from the view's centre, up or across it.
    const auto [right, up] = model::DrawingProjection::axes(from.projection);
    const math::Vec3 normal = vertical ? right : up;
    const math::Vec2 centre{(from.boundsMin.x + from.boundsMax.x) / 2.0,
                            (from.boundsMin.y + from.boundsMax.y) / 2.0};
    const math::Vec3 point =
        from.projection.origin + right * centre.x + up * centre.y + normal * offset;
    const math::Vec3 sight = towardPositive ? normal : normal * -1.0;

    std::string why;
    const auto source = sourceFor(*sheet, &why);
    if (!source) {
        return refused(m_host, tr("%1: %2").arg(verb, QString::fromStdString(why)), error);
    }
    model::DrawingView section =
        model::SectionGenerator::sectionView(*source->solid, point, sight * -1.0, 3.0 / from.scale);
    if (section.sectionLoops.empty()) {
        return refused(m_host, tr("%1: the cut misses the part").arg(verb), error);
    }
    io::DrawingViewSpec spec;
    spec.kind = from.kind;
    spec.role = model::ViewRole::Section;
    spec.label = *name;
    spec.source = static_cast<int>(view);
    spec.projection = section.projection;
    spec.scale = from.scale;
    spec.showHidden = false;
    section.role = spec.role;
    section.label = spec.label;
    section.scale = spec.scale;
    if (!addView(*sheet, section, std::move(spec), verb, fits, error)) return false;
    if (added != nullptr) *added = sheet->spec.views.size() - 1;
    if (given != nullptr) *given = *name;
    return true;
}

bool DrawingWorkbench::addDetailView(doc::Document& document, std::size_t view,
                                     const math::Vec2& centre, double radius, double scale,
                                     const std::string& label, bool* fits, std::string* error,
                                     std::size_t* added, std::string* given) {
    const QString verb = tr("Add Detail View");
    Sheet* sheet = sheetOf(&document);
    if (sheet == nullptr) return refused(kNotASheet, error);
    if (view >= sheet->drawing.views.size()) return refused(noView(view), error);
    const model::DrawingView from = sheet->drawing.views[view];
    // A click finds only these: only a caller naming views gets here.
    if (from.role != model::ViewRole::Projection) {
        return refused("view " + std::to_string(view) +
                           " is a section or a detail: a detail is of a front, top, side or "
                           "isometric view",
                       error);
    }
    if (!std::isfinite(radius) || radius < 1e-9) {
        return refused(m_host, tr("%1: a detail needs a radius").arg(verb), error);
    }
    // No click makes one this large: a circle that reached every view.
    if (radius > 1e6) return refused("the detail's radius is larger than any part", error);
    // A click is on the view. A centre given by value need only bring the
    // circle onto it: an edge of its outline lies on its border, and the
    // midpoint list_view_edges gives, rounded, may lie a hair outside.
    const math::Vec2 low = from.placement;
    const math::Vec2 high{low.x + from.sheetWidth(), low.y + from.sheetHeight()};
    const double dx = std::max({low.x - centre.x, 0.0, centre.x - high.x});
    const double dy = std::max({low.y - centre.y, 0.0, centre.y - high.y});
    if (!std::isfinite(centre.x) || !std::isfinite(centre.y) ||
        std::hypot(dx, dy) > radius * from.scale) {
        return refused(
            QStringLiteral("the detail's circle, about (%1, %2) on the sheet with radius "
                           "%3 mm on the part, does not reach view %4, which runs from "
                           "(%5, %6) to (%7, %8) on the sheet")
                .arg(centre.x, 0, 'f', 2)
                .arg(centre.y, 0, 'f', 2)
                .arg(radius)
                .arg(view)
                .arg(low.x, 0, 'f', 2)
                .arg(low.y, 0, 'f', 2)
                .arg(high.x, 0, 'f', 2)
                .arg(high.y, 0, 'f', 2)
                .toStdString(),
            error);
    }
    const std::vector<double> larger = detailScales(from.scale);
    if (larger.empty()) {
        return refused(m_host, tr("%1: the view is drawn at the largest scale already").arg(verb),
                       error);
    }
    // A standard scale, as the form offers: a sheet laid out again would
    // round another to one.
    double drawnAt = scale;
    if (drawnAt == 0.0) {
        drawnAt = defaultDetailScale(larger, from.scale);
    } else {
        const auto standard = std::find_if(larger.begin(), larger.end(), [drawnAt](double s) {
            return std::abs(s - drawnAt) <= 1e-9 * s;
        });
        if (standard == larger.end()) {
            std::string names;
            for (const double s : larger) {
                if (!names.empty()) names += ", ";
                names += model::DrawingGenerator::scaleName(s);
            }
            return refused("a detail is drawn at a standard scale larger than its view's (" +
                               model::DrawingGenerator::scaleName(from.scale) + "): " + names,
                           error);
        }
        drawnAt = *standard;
    }
    const std::optional<std::string> name = viewLabel(*sheet, label, verb, error);
    if (!name) return false;

    // The circle in the view's own space (model millimetres).
    const math::Vec2 at{(centre.x - from.placement.x) / from.scale + from.boundsMin.x,
                        (centre.y - from.placement.y) / from.scale + from.boundsMin.y};
    model::DrawingView detail = model::DrawingGenerator::detailView(from, at, radius, 1.0);
    if (detail.edges.empty()) {
        return refused(m_host, tr("%1: the circle holds nothing of the view").arg(verb), error);
    }
    io::DrawingViewSpec spec;
    spec.kind = from.kind;
    spec.role = model::ViewRole::Detail;
    spec.label = *name;
    spec.source = static_cast<int>(view);
    spec.projection = from.projection;
    spec.detailCenter = at;
    spec.detailRadius = radius;
    spec.scale = drawnAt;
    spec.showHidden = from.showHidden;
    spec.showTangentEdges = from.showTangentEdges;
    detail.role = spec.role;
    detail.label = spec.label;
    detail.scale = spec.scale;
    if (!addView(*sheet, detail, std::move(spec), verb, fits, error)) return false;
    if (added != nullptr) *added = sheet->spec.views.size() - 1;
    if (given != nullptr) *given = *name;
    return true;
}

bool DrawingWorkbench::addAuxiliaryView(doc::Document& document, std::size_t view,
                                        const std::string& edge, bool flip,
                                        const std::string& label, bool* fits, std::string* error,
                                        std::size_t* added, std::string* given) {
    const QString verb = tr("Add Auxiliary View");
    Sheet* sheet = sheetOf(&document);
    if (sheet == nullptr) return refused(kNotASheet, error);
    if (view >= sheet->drawing.views.size()) return refused(noView(view), error);
    const model::DrawingView from = sheet->drawing.views[view];
    // Folded out of a view seen square, as the standard views are. A click
    // finds only such a view's edge drawn as a line (onAddAuxiliaryView), and
    // the form finds it so again: only a caller naming views gets here.
    if (from.role != model::ViewRole::Projection || from.kind == model::StandardView::Isometric) {
        return refused("view " + std::to_string(view) +
                           " is not a front, top or side view, which an auxiliary view is "
                           "taken from",
                       error);
    }
    const std::string named = model::withoutPiece(model::logicalEdge(edge));
    NoLine noLine = NoLine::None;
    const auto line = lineOfEdge(from, named, noLine);
    switch (noLine) {
        case NoLine::NotShown:
            return refused("view " + std::to_string(view) + " shows no edge named \"" + edge +
                               "\" (list_view_edges names those it shows)",
                           error);
        case NoLine::EndOn:
            return refused("view " + std::to_string(view) + " shows the edge \"" + edge +
                               "\" end-on, as a point; an auxiliary view looks square to an "
                               "edge drawn as a line",
                           error);
        case NoLine::NotStraight:
            return refused("view " + std::to_string(view) + " does not draw the edge \"" + edge +
                               "\" as a straight line; an auxiliary view looks square to one "
                               "that it does (a straight edge, or a circle seen edge-on)",
                           error);
        case NoLine::None:
            break;
    }
    if (!line) return refused("the edge has no length in that view", error);
    const math::Vec2 middle{(from.boundsMin.x + from.boundsMax.x) / 2.0,
                            (from.boundsMin.y + from.boundsMax.y) / 2.0};
    const auto camera = model::DrawingGenerator::auxiliaryProjection(from.projection, line->first,
                                                                     line->second, middle, flip);
    if (!camera) return refused("the edge has no length in that view", error);
    const std::optional<std::string> name = viewLabel(*sheet, label, verb, error);
    if (!name) return false;

    std::string why;
    const auto source = sourceFor(*sheet, &why);
    if (!source) {
        return refused(m_host, tr("%1: %2").arg(verb, QString::fromStdString(why)), error);
    }
    model::DrawingView auxiliary = model::DrawingGenerator::makeView(*source->solid, *camera);
    io::DrawingViewSpec spec;
    spec.kind = from.kind;
    spec.role = model::ViewRole::Auxiliary;
    spec.label = *name;
    spec.source = static_cast<int>(view);
    spec.projection = *camera;
    spec.scale = from.scale;
    spec.showHidden = from.showHidden;
    spec.showTangentEdges = from.showTangentEdges;
    spec.showCentreLines = from.showCentreLines;
    auxiliary.role = spec.role;
    auxiliary.label = spec.label;
    auxiliary.scale = spec.scale;
    if (!addView(*sheet, auxiliary, std::move(spec), verb, fits, error)) return false;
    if (added != nullptr) *added = sheet->spec.views.size() - 1;
    if (given != nullptr) *given = *name;
    return true;
}

bool DrawingWorkbench::addNote(doc::Document& document, const math::Vec2& at,
                               const std::string& text, double height, const std::string& alignment,
                               std::string* error, std::uint64_t* id) {
    if (sheetOf(&document) == nullptr) return refused(kNotASheet, error);
    if (text.find_first_not_of(" \t\r\n") == std::string::npos) {
        return refused("a note needs some words", error);
    }
    if (!std::isfinite(at.x) || !std::isfinite(at.y)) return refused("a note needs a place", error);
    if (!(height >= 1.0 && height <= 50.0)) {
        return refused("a note's letters are 1 to 50 mm high on the paper", error);
    }
    draft::TextAlignment aligned = draft::TextAlignment::Left;
    if (alignment == "center") {
        aligned = draft::TextAlignment::Center;
    } else if (alignment == "right") {
        aligned = draft::TextAlignment::Right;
    } else if (alignment != "left") {
        return refused("a note is aligned \"left\", \"center\" or \"right\"", error);
    }
    // Where a note drawn by hand goes: not the sheet's own layers, which are
    // drawn again from the part.
    const draft::LayerProperties* layer = document.layerManager().getLayer("0");
    if (layer == nullptr) return refused("the sheet has no layer 0 to write notes on", error);
    if (layer->locked || !layer->visible) {
        return refused("layer 0, which notes are written on, is locked or hidden", error);
    }
    auto note = std::make_shared<draft::DraftText>(at, text, height);
    note->setAlignment(aligned);
    note->setLayer("0");
    const std::uint64_t written = note->id();
    document.undoStack().push(
        std::make_unique<doc::AddEntityCommand>(document.draftDocument(), std::move(note)));
    if (id != nullptr) *id = written;
    m_host.refreshModifiedIndicators();
    m_host.viewport().update();
    return true;
}

bool DrawingWorkbench::removeNote(doc::Document& document, std::uint64_t id, std::string* error) {
    if (sheetOf(&document) == nullptr) return refused(kNotASheet, error);
    const auto& entities = document.draftDocument().entities();
    const auto found = std::find_if(entities.begin(), entities.end(),
                                    [id](const auto& e) { return e->id() == id; });
    if (found == entities.end()) {
        return refused(
            "the sheet has no note " + std::to_string(id) + " (get_sheet_info lists them)", error);
    }
    if (dynamic_cast<const draft::DraftText*>(found->get()) == nullptr ||
        ownLayer((*found)->layer())) {
        return refused(std::to_string(id) +
                           " is not a note written on the sheet: the sheet's own texts (title "
                           "block, captions, dimensions) come and go with its views",
                       error);
    }
    // As every command that touches what is drawn: not on a layer the user
    // locked or hid.
    const draft::LayerProperties* layer = document.layerManager().getLayer((*found)->layer());
    if (layer != nullptr && (layer->locked || !layer->visible)) {
        return refused("note " + std::to_string(id) + " is on a locked or hidden layer", error);
    }
    document.undoStack().push(
        std::make_unique<doc::RemoveEntityCommand>(document.draftDocument(), id));
    m_host.refreshModifiedIndicators();
    m_host.viewport().update();
    return true;
}

void DrawingWorkbench::onAddSectionView() {
    const QString verb = tr("Add Section View");
    const Sheet* active = activeSheet(verb);
    if (active == nullptr) return;
    const std::shared_ptr<doc::Document> document = active->document.lock();
    // Cut through a view seen square: front, top or side.
    std::vector<std::size_t> through;
    QStringList names;
    for (std::size_t i = 0; i < active->drawing.views.size(); ++i) {
        const model::DrawingView& v = active->drawing.views[i];
        if (v.role != model::ViewRole::Projection || v.kind == model::StandardView::Isometric) {
            continue;
        }
        through.push_back(i);
        names << viewName(v, i);
    }
    if (through.empty() || !document) {
        m_host.showStatus(tr("%1: a section is cut through a front, top or side view").arg(verb));
        return;
    }
    FeatureForm form(m_host.dialogParent(), verb, m_host.currentDocument()->lengthUnit());
    auto* view = form.choice(QStringLiteral("view"), tr("Through view:"), names);
    auto* cut = form.choice(QStringLiteral("cut"), tr("Cut:"), {tr("Vertical"), tr("Horizontal")});
    auto* offset =
        form.length(QStringLiteral("offset"), tr("From the view's centre:"), 0.0, -1e6, 1e6);
    auto* looking = form.choice(QStringLiteral("direction"), tr("Looking:"),
                                {tr("Left or down"), tr("Right or up")});
    auto* label = form.text(QStringLiteral("label"), tr("Label:"), nextLabel(*active));
    if (!form.exec()) return;
    // The form ran the events: the sheet is found again by the change, not
    // remembered.
    const std::size_t chosen = through[static_cast<std::size_t>(std::max(view->currentIndex(), 0))];
    addSectionView(*document, chosen, cut->currentIndex() == 0, offset->value(),
                   looking->currentIndex() == 1, label->text().toStdString(), nullptr, nullptr);
}

void DrawingWorkbench::onAddDetailView() {
    const QString verb = tr("Add Detail View");
    const Sheet* active = activeSheet(verb);
    if (active == nullptr) return;
    const std::weak_ptr<doc::Document> document = active->document;
    const auto source = std::make_shared<int>(-1);
    auto tool = std::make_unique<PickTool>(
        "Detail View",
        std::vector<std::string>{tr("Click the centre of the detail, on a view").toStdString(),
                                 tr("Click its radius").toStdString()},
        [this, document, source](std::size_t step, const math::Vec2& point, std::string& why) {
            const auto shown = document.lock();
            const Sheet* sheet = sheetOf(shown.get());
            if (sheet == nullptr || m_host.currentDocument() != shown.get()) {
                why = tr("Not on the drawing the detail is of").toStdString();
                return false;
            }
            if (step > 0) return true;
            *source = viewAt(*sheet, point, true);
            if (*source < 0) why = tr("Not on a view").toStdString();
            return *source >= 0;
        },
        [this, document, source](const std::vector<math::Vec2>& points) {
            // Out of the tool's own event before it ends.
            QTimer::singleShot(0, this, [this, document, source, points] {
                m_host.endTool();
                if (points.size() == 2) addDetail(document, *source, points[0], points[1]);
            });
        });
    tool->setPreview(nullptr, [](const std::vector<math::Vec2>& picked, const math::Vec2& pointer) {
        return std::vector<std::pair<math::Vec2, double>>{
            {picked.front(), distance(picked.front(), pointer)}};
    });
    m_host.runTool(std::move(tool));
}

void DrawingWorkbench::addDetail(const std::weak_ptr<doc::Document>& document, int source,
                                 const math::Vec2& centre, const math::Vec2& onCircle) {
    const QString verb = tr("Add Detail View");
    const std::shared_ptr<doc::Document> shown = document.lock();
    const Sheet* active = sheetOf(shown.get());
    if (active == nullptr || source < 0 ||
        static_cast<std::size_t>(source) >= active->drawing.views.size()) {
        return;
    }
    const auto index = static_cast<std::size_t>(source);
    const model::DrawingView& clicked = active->drawing.views[index];
    const double viewScale = clicked.scale;
    const model::StandardView kind = clicked.kind;
    // The point clicked, on the part: the detail is of it wherever the view
    // is when the form is accepted.
    const math::Vec2 at{(centre.x - clicked.placement.x) / viewScale + clicked.boundsMin.x,
                        (centre.y - clicked.placement.y) / viewScale + clicked.boundsMin.y};
    const double radius = distance(centre, onCircle) / viewScale;
    if (radius < 1e-9) {
        m_host.showStatus(tr("%1: a detail needs a radius").arg(verb));
        return;
    }
    // Larger than its view: the standard scales above the view's.
    const std::vector<double> larger = detailScales(viewScale);
    if (larger.empty()) {
        m_host.showStatus(tr("%1: the view is drawn at the largest scale already").arg(verb));
        return;
    }
    const double twice = defaultDetailScale(larger, viewScale);
    QStringList scales;
    int initial = 0;
    for (std::size_t i = 0; i < larger.size(); ++i) {
        scales << QString::fromStdString(model::DrawingGenerator::scaleName(larger[i]));
        if (larger[i] == twice) initial = static_cast<int>(i);
    }
    FeatureForm form(m_host.dialogParent(), verb);
    auto* scale = form.choice(QStringLiteral("scale"), tr("Scale:"), scales);
    scale->setCurrentIndex(initial);
    auto* label = form.text(QStringLiteral("label"), tr("Label:"), nextLabel(*active));
    if (!form.exec()) return;
    // The form ran the events: the view is found again, and is the one
    // clicked, at the scale the form's choices are above.
    const Sheet* now = sheetOf(shown.get());
    if (now == nullptr || index >= now->drawing.views.size() ||
        now->drawing.views[index].role != model::ViewRole::Projection ||
        now->drawing.views[index].kind != kind || now->drawing.views[index].scale != viewScale) {
        m_host.showStatus(
            tr("%1: the view changed while the form was open; add the detail again").arg(verb));
        return;
    }
    addDetailView(*shown, index, now->drawing.views[index].toSheet(at), radius,
                  larger[static_cast<std::size_t>(std::max(scale->currentIndex(), 0))],
                  label->text().toStdString(), nullptr, nullptr);
}

void DrawingWorkbench::onAddAuxiliaryView() {
    const QString verb = tr("Add Auxiliary View");
    const Sheet* active = activeSheet(verb);
    if (active == nullptr) return;
    const std::weak_ptr<doc::Document> document = active->document;
    const auto picked = std::make_shared<PickedEdge>();
    auto tool = std::make_unique<PickTool>(
        verb.toStdString(),
        std::vector<std::string>{
            tr("Click a straight edge of a front, top or side view: the view looks square to it")
                .toStdString()},
        [this, document, picked](std::size_t /*step*/, const math::Vec2& point, std::string& why) {
            const auto shown = document.lock();
            const Sheet* sheet = sheetOf(shown.get());
            if (sheet == nullptr || m_host.currentDocument() != shown.get()) {
                why = tr("Not on the drawing the view is added to").toStdString();
                return false;
            }
            const auto edge = edgeAt(*sheet, point);
            if (!edge || edge->view < 0) {
                why = tr("No edge there").toStdString();
                return false;
            }
            // Refused at the click, so another can be clicked.
            const model::DrawingView& view =
                sheet->drawing.views[static_cast<std::size_t>(edge->view)];
            if (view.role != model::ViewRole::Projection ||
                view.kind == model::StandardView::Isometric) {
                why = tr("Not an edge of a front, top or side view").toStdString();
                return false;
            }
            NoLine noLine = NoLine::None;
            if (!lineOfEdge(view, model::withoutPiece(model::logicalEdge(edge->edge.tag())),
                            noLine)) {
                why = noLine == NoLine::EndOn
                          ? tr("That edge is seen end-on there").toStdString()
                          : tr("That edge is not drawn as a straight line there").toStdString();
                return false;
            }
            *picked = *edge;
            return true;
        },
        [this, document, picked](const std::vector<math::Vec2>& /*points*/) {
            // Out of the tool's own event before it ends.
            QTimer::singleShot(0, this, [this, document, edge = *picked] {
                m_host.endTool();
                addAuxiliary(document, edge);
            });
        });
    m_host.runTool(std::move(tool));
}

void DrawingWorkbench::addAuxiliary(const std::weak_ptr<doc::Document>& document,
                                    const PickedEdge& picked) {
    const QString verb = tr("Add Auxiliary View");
    const std::shared_ptr<doc::Document> shown = document.lock();
    const Sheet* active = sheetOf(shown.get());
    if (active == nullptr || picked.view < 0 ||
        static_cast<std::size_t>(picked.view) >= active->drawing.views.size()) {
        return;
    }
    const auto index = static_cast<std::size_t>(picked.view);
    const model::StandardView kind = active->drawing.views[index].kind;
    FeatureForm form(m_host.dialogParent(), verb);
    auto* side = form.choice(QStringLiteral("side"), tr("Seen from:"),
                             {tr("Outside, beyond the edge"), tr("Inside, the view's middle")});
    auto* label = form.text(QStringLiteral("label"), tr("Label:"), nextLabel(*active));
    if (!form.exec()) return;
    // The form ran the events: the view is found again, and is the one
    // clicked, the edge still drawn as a line in it.
    const Sheet* now = sheetOf(shown.get());
    NoLine noLine = NoLine::None;
    if (now == nullptr || index >= now->drawing.views.size() ||
        now->drawing.views[index].role != model::ViewRole::Projection ||
        now->drawing.views[index].kind != kind ||
        !lineOfEdge(now->drawing.views[index],
                    model::withoutPiece(model::logicalEdge(picked.edge.tag())), noLine)) {
        m_host.showStatus(
            tr("%1: the view changed while the form was open; add the view again").arg(verb));
        return;
    }
    addAuxiliaryView(*shown, index, picked.edge.tag(), side->currentIndex() == 1,
                     label->text().toStdString(), nullptr, nullptr);
}

void DrawingWorkbench::onMoveView() {
    const QString verb = tr("Move View");
    const Sheet* active = activeSheet(verb);
    if (active == nullptr) return;
    const std::weak_ptr<doc::Document> document = active->document;
    const auto moving = std::make_shared<int>(-1);
    auto tool = std::make_unique<PickTool>(
        "Move View",
        std::vector<std::string>{tr("Click a view").toStdString(),
                                 tr("Click where that point goes").toStdString()},
        [this, document, moving](std::size_t step, const math::Vec2& point, std::string& why) {
            const auto shown = document.lock();
            const Sheet* sheet = sheetOf(shown.get());
            if (sheet == nullptr || m_host.currentDocument() != shown.get()) {
                why = tr("Not on the drawing the view is on").toStdString();
                return false;
            }
            if (step > 0) return true;
            *moving = viewAt(*sheet, point, false);
            if (*moving < 0) why = tr("Not on a view").toStdString();
            return *moving >= 0;
        },
        [this, document, moving](const std::vector<math::Vec2>& points) {
            QTimer::singleShot(0, this, [this, document, moving, points] {
                m_host.endTool();
                const auto shown = document.lock();
                Sheet* sheet = sheetOf(shown.get());
                if (sheet == nullptr || points.size() != 2 || *moving < 0) return;
                moveView(*shown, static_cast<std::size_t>(*moving),
                         {points[1].x - points[0].x, points[1].y - points[0].y}, nullptr);
            });
        });
    // The view's outline, carried with the pointer.
    tool->setPreview(
        [this, document, moving](const std::vector<math::Vec2>& picked, const math::Vec2& pointer) {
            std::vector<std::pair<math::Vec2, math::Vec2>> lines;
            const Sheet* sheet = sheetOf(document.lock().get());
            if (sheet == nullptr || *moving < 0 ||
                static_cast<std::size_t>(*moving) >= sheet->drawing.views.size()) {
                return lines;
            }
            const model::DrawingView& v = sheet->drawing.views[static_cast<std::size_t>(*moving)];
            const double dx = pointer.x - picked.front().x;
            const double dy = pointer.y - picked.front().y;
            const math::Vec2 a{v.placement.x + dx, v.placement.y + dy};
            const math::Vec2 b{a.x + v.sheetWidth(), a.y + v.sheetHeight()};
            lines.push_back({a, {b.x, a.y}});
            lines.push_back({{b.x, a.y}, b});
            lines.push_back({b, {a.x, b.y}});
            lines.push_back({{a.x, b.y}, a});
            return lines;
        },
        nullptr);
    m_host.runTool(std::move(tool));
}

void DrawingWorkbench::onRemoveView() {
    const QString verb = tr("Remove View");
    const Sheet* active = activeSheet(verb);
    if (active == nullptr) return;
    const std::shared_ptr<doc::Document> document = active->document.lock();
    if (active->drawing.views.size() < 2) {
        m_host.showStatus(tr("%1: a sheet keeps at least one view").arg(verb));
        return;
    }
    QStringList names;
    for (std::size_t i = 0; i < active->drawing.views.size(); ++i) {
        names << viewName(active->drawing.views[i], i);
    }
    FeatureForm form(m_host.dialogParent(), verb);
    auto* view = form.choice(QStringLiteral("view"), tr("View:"), names);
    if (!form.exec()) return;
    if (!sheetOf(document.get())) return;
    removeView(*document, static_cast<std::size_t>(std::max(view->currentIndex(), 0)), nullptr,
               nullptr);  // said
}

std::optional<DrawingWorkbench::PickedEdge> DrawingWorkbench::edgeAt(const Sheet& sheet,
                                                                     const math::Vec2& at) {
    constexpr double kReach = 2.0;  // sheet millimetres
    std::optional<PickedEdge> best;
    double nearest = kReach;
    const auto& views = sheet.drawing.views;
    for (std::size_t i = 0; i < views.size(); ++i) {
        const model::DrawingView& view = views[i];
        for (const model::ProjectedEdge& e : view.edges) {
            // Only what is drawn, and only an edge with a name to keep.
            const bool visible = e.visibility == model::ProjectedEdge::Visibility::Visible;
            if (!visible && !view.showHidden) continue;
            if (e.kind == model::ProjectedEdge::Kind::Tangent && !view.showTangentEdges) continue;
            if (e.sourceEdge.tag().empty()) continue;
            const math::Vec2 a = view.toSheet(e.a);
            const math::Vec2 b = view.toSheet(e.b);
            const math::Vec2 ab = b - a;
            const double length2 = ab.dot(ab);
            const double t =
                length2 > 1e-18 ? std::clamp((at - a).dot(ab) / length2, 0.0, 1.0) : 0.0;
            const double d = distance(at, a + ab * t);
            if (d <= nearest) {
                nearest = d;
                best = PickedEdge{static_cast<int>(i), e.sourceEdge};
            }
        }
    }
    return best;
}

void DrawingWorkbench::pickEdges(const QString& verb, const std::weak_ptr<doc::Document>& document,
                                 void (DrawingWorkbench::*use)(const std::weak_ptr<doc::Document>&,
                                                               const PickedEdge&)) {
    const auto picked = std::make_shared<PickedEdge>();
    auto tool = std::make_unique<PickTool>(
        verb.toStdString(),
        std::vector<std::string>{tr("Click an edge of a view (Esc when done)").toStdString()},
        [this, document, picked](std::size_t /*step*/, const math::Vec2& point, std::string& why) {
            const auto shown = document.lock();
            const Sheet* sheet = sheetOf(shown.get());
            if (sheet == nullptr || m_host.currentDocument() != shown.get()) {
                why = tr("Not on the drawing being dimensioned").toStdString();
                return false;
            }
            const auto edge = edgeAt(*sheet, point);
            if (!edge) {
                why = tr("No edge there").toStdString();
                return false;
            }
            *picked = *edge;
            return true;
        },
        [this, document, picked, use](const std::vector<math::Vec2>& /*points*/) {
            // Out of the tool's own event; the tool stays for the next edge.
            QTimer::singleShot(
                0, this, [this, document, use, edge = *picked] { (this->*use)(document, edge); });
        });
    m_host.runTool(std::move(tool));
}

void DrawingWorkbench::onAddDimension() {
    const QString verb = tr("Add Dimension");
    const Sheet* active = activeSheet(verb);
    if (active == nullptr) return;
    pickEdges(verb, active->document, &DrawingWorkbench::addDimension);
}

void DrawingWorkbench::onAddHoleCallout() {
    const QString verb = tr("Hole Callout");
    const Sheet* active = activeSheet(verb);
    if (active == nullptr) return;
    pickEdges(verb, active->document, &DrawingWorkbench::addHoleCalloutAt);
}

void DrawingWorkbench::addHoleCalloutAt(const std::weak_ptr<doc::Document>& document,
                                        const PickedEdge& picked) {
    const std::shared_ptr<doc::Document> shown = document.lock();
    if (!shown || picked.view < 0) return;
    addHoleCallout(*shown, static_cast<std::size_t>(picked.view), picked.edge.tag(),
                   nullptr);  // said
}

void DrawingWorkbench::onAddTolerance() {
    const QString verb = tr("Add Geometric Tolerance");
    const Sheet* active = activeSheet(verb);
    if (active == nullptr) return;
    const std::shared_ptr<doc::Document> document = active->document.lock();
    if (!document) return;
    using model::GeometricCharacteristic;
    const std::vector<std::pair<GeometricCharacteristic, QString>> kinds = {
        {GeometricCharacteristic::Position, tr("Position")},
        {GeometricCharacteristic::Flatness, tr("Flatness")},
        {GeometricCharacteristic::Straightness, tr("Straightness")},
        {GeometricCharacteristic::Circularity, tr("Circularity")},
        {GeometricCharacteristic::Cylindricity, tr("Cylindricity")},
        {GeometricCharacteristic::Perpendicularity, tr("Perpendicularity")},
        {GeometricCharacteristic::Parallelism, tr("Parallelism")},
        {GeometricCharacteristic::Angularity, tr("Angularity")},
        {GeometricCharacteristic::Profile, tr("Profile of a surface")},
        {GeometricCharacteristic::Runout, tr("Circular runout")},
        {GeometricCharacteristic::Concentricity, tr("Concentricity")},
        {GeometricCharacteristic::Symmetry, tr("Symmetry")},
    };
    QStringList names;
    for (const auto& [kind, name] : kinds) names << name;
    QStringList datums{tr("None")};
    for (const std::string& label : datumLabels(active->spec)) {
        datums << QString::fromStdString(label);
    }
    FeatureForm form(m_host.dialogParent(), verb, document->lengthUnit());
    auto* kind = form.choice(QStringLiteral("characteristic"), tr("Characteristic:"), names);
    auto* tolerance = form.length(QStringLiteral("tolerance"), tr("Tolerance:"), 0.1, 0.0,
                                  model::Gdt::kMaxTolerance, 4);
    auto* zone = form.choice(QStringLiteral("zone"), tr("Zone:"),
                             {tr("Between two lines or planes"), tr("A cylinder (\xE2\x8C\x80)")});
    auto* condition =
        form.choice(QStringLiteral("condition"), tr("Material condition:"),
                    {tr("Regardless of feature size"), tr("Maximum (MMC)"), tr("Least (LMC)")});
    std::array<QComboBox*, 3> refs{
        form.choice(QStringLiteral("primary"), tr("Primary datum:"), datums),
        form.choice(QStringLiteral("secondary"), tr("Secondary datum:"), datums),
        form.choice(QStringLiteral("tertiary"), tr("Tertiary datum:"), datums)};
    if (!form.exec()) return;
    model::FeatureControlFrame frame;
    frame.characteristic = kinds[static_cast<std::size_t>(std::max(kind->currentIndex(), 0))].first;
    frame.tolerance = tolerance->value();
    frame.diameterZone = zone->currentIndex() == 1;
    frame.modifier = condition->currentIndex() == 1   ? model::MaterialCondition::MMC
                     : condition->currentIndex() == 2 ? model::MaterialCondition::LMC
                                                      : model::MaterialCondition::None;
    for (QComboBox* ref : refs) {
        if (ref->currentIndex() > 0) frame.datumRefs.push_back(ref->currentText().toStdString());
    }
    // Said now, not at each edge clicked.
    const std::string wrong = model::Gdt::check(frame);
    if (!wrong.empty()) {
        m_host.showStatus(tr("%1: %2").arg(verb, QString::fromStdString(wrong)));
        return;
    }
    m_frame = std::move(frame);
    pickEdges(verb, document, &DrawingWorkbench::addToleranceAt);
}

void DrawingWorkbench::addToleranceAt(const std::weak_ptr<doc::Document>& document,
                                      const PickedEdge& picked) {
    const std::shared_ptr<doc::Document> shown = document.lock();
    if (!shown || picked.view < 0) return;
    addTolerance(*shown, static_cast<std::size_t>(picked.view), picked.edge.tag(), m_frame,
                 nullptr);  // said
}

void DrawingWorkbench::onAddDatum() {
    const QString verb = tr("Add Datum Feature");
    const Sheet* active = activeSheet(verb);
    if (active == nullptr) return;
    const std::shared_ptr<doc::Document> document = active->document.lock();
    if (!document) return;
    FeatureForm form(m_host.dialogParent(), verb);
    auto* letter =
        form.text(QStringLiteral("label"), tr("Datum letter:"),
                  QString::fromStdString(model::Gdt::nextDatumLabel(datumLabels(active->spec))));
    if (!form.exec()) return;
    const std::string label = letter->text().trimmed().toUpper().toStdString();
    if (!model::Gdt::usableDatumLabel(label)) {
        m_host.showStatus(tr("%1: \"%2\" is not a datum letter: one or two capitals, not I, O or Q")
                              .arg(verb, letter->text()));
        return;
    }
    m_datum = label;
    pickEdges(verb, document, &DrawingWorkbench::addDatumAt);
}

void DrawingWorkbench::addDatumAt(const std::weak_ptr<doc::Document>& document,
                                  const PickedEdge& picked) {
    const std::shared_ptr<doc::Document> shown = document.lock();
    if (!shown || picked.view < 0) return;
    if (!addDatum(*shown, static_cast<std::size_t>(picked.view), picked.edge.tag(), m_datum,
                  nullptr)) {  // said
        return;
    }
    // The next edge clicked, the next letter.
    if (const io::DrawingDocumentSpec* spec = specOf(shown.get())) {
        m_datum = model::Gdt::nextDatumLabel(datumLabels(*spec));
    }
}

void DrawingWorkbench::onRemoveDimension() {
    const QString verb = tr("Remove Dimension");
    const Sheet* active = activeSheet(verb);
    if (active == nullptr) return;
    pickEdges(verb, active->document, &DrawingWorkbench::removeDimensions);
}

void DrawingWorkbench::addDimension(const std::weak_ptr<doc::Document>& document,
                                    const PickedEdge& picked) {
    const std::shared_ptr<doc::Document> shown = document.lock();
    if (!shown || picked.view < 0) return;
    addEdgeDimension(*shown, static_cast<std::size_t>(picked.view), picked.edge.tag(),
                     nullptr);  // said
}

void DrawingWorkbench::removeDimensions(const std::weak_ptr<doc::Document>& document,
                                        const PickedEdge& picked) {
    const std::shared_ptr<doc::Document> shown = document.lock();
    if (!shown) return;
    if (picked.view < 0) {
        m_host.showStatus(tr("%1: that edge has no dimension").arg(tr("Remove Dimension")));
        return;
    }
    removeEdgeDimensions(*shown, static_cast<std::size_t>(picked.view), picked.edge.tag(),
                         nullptr);  // said
}

void DrawingWorkbench::onViewProperties() {
    const QString verb = tr("View Properties");
    const Sheet* active = activeSheet(verb);
    if (active == nullptr) return;
    const std::shared_ptr<doc::Document> document = active->document.lock();
    std::vector<std::array<bool, 3>> shownNow;
    QStringList names;
    for (std::size_t i = 0; i < active->drawing.views.size(); ++i) {
        const model::DrawingView& v = active->drawing.views[i];
        names << viewName(v, i);
        shownNow.push_back({v.showHidden, v.showTangentEdges, v.showCentreLines});
    }
    if (names.isEmpty()) return;
    FeatureForm form(m_host.dialogParent(), verb);
    auto* view = form.choice(QStringLiteral("view"), tr("View:"), names);
    const QStringList either{tr("Shown"), tr("Left out")};
    std::array<QComboBox*, 3> switches{
        form.choice(QStringLiteral("hidden"), tr("Hidden edges:"), either),
        form.choice(QStringLiteral("tangent"), tr("Tangent edges:"), either),
        form.choice(QStringLiteral("centreLines"), tr("Centre lines:"), either)};
    // Each switch shows the view chosen as it is.
    const auto showFor = [switches, shownNow](int index) {
        const auto& now = shownNow[static_cast<std::size_t>(std::max(index, 0))];
        for (std::size_t k = 0; k < switches.size(); ++k) {
            switches[k]->setCurrentIndex(now[k] ? 0 : 1);
        }
    };
    showFor(0);
    QObject::connect(view, &QComboBox::currentIndexChanged, view, showFor);
    if (!form.exec()) return;
    if (!sheetOf(document.get())) return;
    setViewSwitches(*document, static_cast<std::size_t>(std::max(view->currentIndex(), 0)),
                    switches[0]->currentIndex() == 0, switches[1]->currentIndex() == 0,
                    switches[2]->currentIndex() == 0, nullptr);  // said
}

void DrawingWorkbench::onUpdateFromPart() {
    Sheet* sheet = activeSheet(tr("Update from Part"));
    if (sheet == nullptr) return;
    const auto document = sheet->document.lock();
    if (!document) return;
    // The part as it is now, in its tab or its file: read again, not kept.
    sheet->source.reset();
    std::string error;
    if (!drawAgain(*sheet, &error)) {
        m_host.showStatus(
            tr("The drawing could not be drawn again: %1").arg(QString::fromStdString(error)));
        return;
    }
    m_host.viewport().update();
    m_host.showStatus(tr("Drawn again from its part"), 5000);
}

}  // namespace hz::ui
