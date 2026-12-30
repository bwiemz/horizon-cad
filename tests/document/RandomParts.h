#pragma once

// Random parts, as a user models them: a base, features that join it, cut it or keep what they
// share with it, holes, patterns, mirrors and combined bodies, to finish a fillet, a chamfer or a
// shell, and more features after that. Half of them stand on round numbers, so that faces are
// flush, edges meet edges and walls are tangent, as a user's are; half stand anywhere. A part is
// known by its seed, and is the same on every platform.
//
// What a fillet, a chamfer or a shell is of is chosen by where it is, not by a name, so that the
// same part can be built by kernels that name its faces differently.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <functional>
#include <memory>
#include <optional>
#include <random>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "../PortableRandom.h"
#include "horizon/document/Document.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/document/Sketch.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/math/Constants.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/FacePlane.h"
#include "horizon/modeling/Naming.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"
#include "horizon/topology/TopologyID.h"

namespace hz::random_parts {

using doc::BodyOperation;
using doc::Document;
using doc::Feature;
using math::Vec2;
using math::Vec3;

/// One feature of a part.
struct Step {
    std::string words;  ///< what it is, its numbers to six figures
    /// The feature, for the part as it stands; null where it has nothing to work on (the edge to
    /// be filleted has been cut away).
    std::function<std::unique_ptr<Feature>(Document&)> make;
    bool finishes = false;  ///< a fillet, a chamfer, a shell or a draft, of a size that may not fit
};

/// Whether @p where holds all along @p edge: at its ends, and between them.
inline bool holdsAlong(const topo::Edge& edge, const std::function<bool(const Vec3&)>& where) {
    constexpr int kSteps = 4;
    for (int k = 0; k <= kSteps; ++k) {
        const double t = edge.curveStart + (edge.curveEnd - edge.curveStart) * k / kSteps;
        if (!where(edge.exactCurve->evaluate(t))) return false;
    }
    return true;
}
/// The faces of @p part's body that @p where holds all round, by the names a pick of them has.
inline std::vector<topo::TopologyID> facesAt(const Document& part,
                                             const std::function<bool(const Vec3&)>& where) {
    std::vector<topo::TopologyID> out;
    if (part.solid() == nullptr) return out;
    std::set<std::string> seen;
    for (const auto& face : part.solid()->faces()) {
        const topo::HalfEdge* he = face.outerLoop->halfEdge;
        bool all = true;
        do {
            all = all && holdsAlong(*he->edge, where);
            he = he->next;
        } while (he != face.outerLoop->halfEdge);
        const std::string name = model::logicalFace(face.topoId.tag());
        if (all && seen.insert(name).second) out.push_back(topo::TopologyID::fromTag(name));
    }
    return out;
}
/// The flat face at height @p z that looks up, by the first of their names where there are more
/// (the order faces come in is the kernel's business); empty where there is none. The face itself,
/// not the piece of it a kernel cut it into.
inline std::string faceLookingUpAt(const Document& part, double z) {
    std::set<std::string> names;
    if (part.solid() == nullptr) return {};
    for (const auto& face : part.solid()->faces()) {
        const auto* plane = dynamic_cast<const geo::Plane*>(face.exactSurface.get());
        if (plane == nullptr || std::abs(plane->frame().origin.z - z) > 1e-9) continue;
        const double up = face.reversed ? -plane->frame().z.z : plane->frame().z.z;
        if (up < 1.0 - 1e-12) continue;
        std::string name = face.topoId.tag();
        if (const auto piece = name.find("/piece:"); piece != std::string::npos) name.erase(piece);
        names.insert(std::move(name));
    }
    return names.empty() ? std::string() : *names.begin();
}
/// The edges of @p part that @p where holds along, by the names a pick of them has.
inline std::vector<topo::TopologyID> edgesAt(const Document& part,
                                             const std::function<bool(const Vec3&)>& where) {
    std::vector<topo::TopologyID> out;
    if (part.solid() == nullptr) return out;
    std::set<std::string> seen;
    for (const auto& edge : part.solid()->edges()) {
        const topo::HalfEdge* he = edge.halfEdge;
        if (he == nullptr || he->twin == nullptr || he->face == he->twin->face) continue;
        if (!holdsAlong(edge, where)) continue;
        const std::string name = model::logicalEdge(edge.topoId.tag());
        if (model::findEdges(*part.solid(), name).empty()) continue;
        if (seen.insert(name).second) out.push_back(topo::TopologyID::fromTag(name));
    }
    return out;
}

/// Draws a part's features one after another.
class Maker {
public:
    explicit Maker(unsigned seed) : m_rng(seed), m_round(seed % 2 == 1) {}

    std::vector<Step> part() {
        base();
        const int features = whole(1, 9);
        for (int k = 0; k < features; ++k) feature();
        if (chance(0.6)) {
            finish();
            if (chance(0.4)) finish();
            // What a user adds to a part once it is rounded. Drawn last, so that the part of a seed
            // is the same up to here. Not after a shell, which left a part in facets when they
            // were.
            if (!m_shelled && chance(0.7)) {
                const int more = whole(1, 4);
                for (int k = 0; k < more; ++k) feature();
                if (chance(0.4)) finish();
            }
        }
        return std::move(m_steps);
    }

    /// The same part, hollowed and drafted on the way as a cast one is: shells and drafts between
    /// its features, before its fillets and after them.
    std::vector<Step> cast() {
        std::vector<Step> drawn = part();
        bool isHollow = false;
        for (std::size_t k = 0; k < drawn.size(); ++k) {
            const bool isLast = k + 1 == drawn.size();
            m_steps.push_back(std::move(drawn[k]));
            if (!chance(isLast ? 0.7 : 0.25)) continue;
            if (!isHollow && chance(0.5)) {
                hollow();
                isHollow = true;
            } else {
                draft();
            }
        }
        return std::move(m_steps);
    }

private:
    using Entities = std::vector<std::shared_ptr<draft::DraftEntity>>;

    int whole(int lo, int hi) { return static_cast<int>(test::UniformInt(lo, hi)(m_rng)); }
    bool chance(double p) { return test::Uniform(0.0, 1.0)(m_rng) < p; }
    /// Between @p lo and @p hi: a multiple of @p step for a part on round numbers.
    double size(double lo, double hi, double step = 2.5) {
        const double x = test::Uniform(lo, hi)(m_rng);
        if (!m_round) return x;
        return std::clamp(std::round(x / step) * step, std::ceil(lo / step) * step, hi);
    }

    template <typename... Args>
    static std::string say(const char* format, Args... args) {
        std::array<char, 300> text{};
        std::snprintf(text.data(), text.size(), format, args...);
        return text.data();
    }

    void add(std::string words, std::function<std::unique_ptr<Feature>(Document&)> make,
             bool finishes = false) {
        m_steps.push_back({std::move(words), std::move(make), finishes});
    }

    static std::unique_ptr<Feature> extrude(Document& part, const Entities& drawn,
                                            const Vec3& origin, double height,
                                            BodyOperation operation) {
        auto sketch =
            std::make_shared<doc::Sketch>(draft::SketchPlane(origin, Vec3(0, 0, 1), Vec3(1, 0, 0)));
        for (const auto& entity : drawn) sketch->addEntity(entity->clone());
        part.addSketch(sketch);
        auto feature = std::make_unique<doc::ExtrudeFeature>(sketch, Vec3(0, 0, 1), height);
        feature->setOperation(operation);
        return feature;
    }

    static std::unique_ptr<Feature> revolve(Document& part, const Entities& drawn, const Vec3& axis,
                                            double angle, BodyOperation operation) {
        // Drawn in x (out from the axis) and y (up), in the plane through the axis.
        auto sketch =
            std::make_shared<doc::Sketch>(draft::SketchPlane(axis, Vec3(0, -1, 0), Vec3(1, 0, 0)));
        for (const auto& entity : drawn) sketch->addEntity(entity->clone());
        part.addSketch(sketch);
        auto feature = std::make_unique<doc::RevolveFeature>(sketch, axis, Vec3(0, 0, 1), angle);
        feature->setOperation(operation);
        return feature;
    }

    static Entities polygon(const std::vector<Vec2>& corners) {
        Entities out;
        for (std::size_t i = 0; i < corners.size(); ++i) {
            out.push_back(
                std::make_shared<draft::DraftLine>(corners[i], corners[(i + 1) % corners.size()]));
        }
        return out;
    }
    /// A slot from @p a, @p length along x, @p r in radius.
    static Entities slot(const Vec2& a, double length, double r) {
        const Vec2 b(a.x + length, a.y);
        const double quarter = math::kPi / 2.0;
        return {std::make_shared<draft::DraftLine>(Vec2(a.x, a.y - r), Vec2(b.x, b.y - r)),
                std::make_shared<draft::DraftArc>(b, r, -quarter, quarter),
                std::make_shared<draft::DraftLine>(Vec2(b.x, b.y + r), Vec2(a.x, a.y + r)),
                std::make_shared<draft::DraftArc>(a, r, quarter, 3.0 * quarter)};
    }

    void base() {
        m_width = size(30, 100, 5);
        m_depth = size(30, 80, 5);
        m_height = size(6, 40, 2);
        const double w = m_width;
        const double d = m_depth;
        const double h = m_height;
        switch (whole(0, 5)) {
            case 0:
                add(say("box %g x %g x %g", w, d, h),
                    [=](Document&) { return doc::PrimitiveFeature::makeBox(w, d, h); });
                break;
            case 1: {
                const double r = 0.5 * d;
                const Entities drawn = slot({r, r}, w, r);
                m_width = w + d;
                add(say("slot plate %g long, r %g, %g high", w, r, h), [=](Document& part) {
                    return extrude(part, drawn, {0, 0, 0}, h, BodyOperation::NewBody);
                });
                break;
            }
            case 2: {
                const double x = size(0.3 * w, 0.7 * w, 5);
                const double y = size(0.3 * d, 0.7 * d, 5);
                const Entities drawn = polygon({{0, 0}, {w, 0}, {w, y}, {x, y}, {x, d}, {0, d}});
                add(say("L plate %g x %g, notched at (%g, %g), %g high", w, d, x, y, h),
                    [=](Document& part) {
                        return extrude(part, drawn, {0, 0, 0}, h, BodyOperation::NewBody);
                    });
                break;
            }
            case 3: {
                Entities drawn = polygon({{0, 0}, {w, 0}, {w, d}, {0, d}});
                const int holes = whole(1, 3);
                const double r = size(1.5, 0.09 * w, 0.5);
                for (int k = 0; k < holes; ++k) {
                    const double x = w * (0.5 + static_cast<double>(k)) / holes;
                    drawn.push_back(std::make_shared<draft::DraftCircle>(Vec2(x, 0.5 * d), r));
                }
                add(say("plate %g x %g with %d holes r %g, %g high", w, d, holes, r, h),
                    [=](Document& part) {
                        return extrude(part, drawn, {0, 0, 0}, h, BodyOperation::NewBody);
                    });
                break;
            }
            case 4: {
                const double r = 0.5 * d;
                m_width = d;
                add(say("cylinder r %g, %g high", r, h), [=](Document&) {
                    auto feature = doc::PrimitiveFeature::makeCylinder(r, h);
                    feature->setVector("basePoint", Vec3(r, r, 0));
                    return feature;
                });
                break;
            }
            default: {
                // A stepped shaft, bored or not.
                const double r = 0.5 * d;
                const double inner = chance(0.5) ? 0.0 : size(0.2 * r, 0.4 * r, 1);
                const double neck = size(0.5 * r, 0.9 * r, 1);
                const double step = size(0.3 * h, 0.7 * h, 1);
                m_width = d;
                const Entities drawn =
                    polygon({{inner, 0}, {r, 0}, {r, step}, {neck, step}, {neck, h}, {inner, h}});
                add(say("shaft r %g to %g, r %g to %g, bored r %g", r, step, neck, h, inner),
                    [=](Document& part) {
                        return revolve(part, drawn, {r, r, 0}, 2.0 * math::kPi,
                                       BodyOperation::NewBody);
                    });
                break;
            }
        }
    }

    BodyOperation operation() {
        const double p = test::Uniform(0.0, 1.0)(m_rng);
        return p < 0.55   ? BodyOperation::Cut
               : p < 0.95 ? BodyOperation::Join
                          : BodyOperation::Intersect;
    }
    static const char* wordOf(BodyOperation operation) {
        switch (operation) {
            case BodyOperation::Join:
                return "join";
            case BodyOperation::Cut:
                return "cut";
            case BodyOperation::Intersect:
                return "keep shared with";
            case BodyOperation::NewBody:
                break;
        }
        return "new body";
    }

    /// Somewhere over the base, sometimes over its edge.
    Vec3 place(double z) {
        const double x = size(-0.05 * m_width, 1.05 * m_width);
        const double y = size(-0.05 * m_depth, 1.05 * m_depth);
        return {x, y, z};
    }
    /// How high something that joins, or cuts, starts.
    double start(BodyOperation operation) {
        if (operation == BodyOperation::Intersect) return size(-2, 0.3 * m_height, 1);
        if (operation == BodyOperation::Cut) {
            return chance(0.5) ? -1.0 : size(0.1 * m_height, 0.8 * m_height, 1);
        }
        // Standing on the top, sunk into it, or beside it on the floor.
        const double p = test::Uniform(0.0, 1.0)(m_rng);
        return p < 0.5 ? m_height : p < 0.8 ? size(0.2 * m_height, 0.9 * m_height, 1) : 0.0;
    }

    void primitive(BodyOperation operation) {
        const bool shared = operation == BodyOperation::Intersect;
        const double z = start(operation);
        const double grown = shared ? 4.0 : 1.0;
        const Vec3 at = shared ? Vec3(0.5 * m_width, 0.5 * m_depth, z) : place(z);
        const double high = shared ? 2.0 * m_height : size(0.3 * m_height, 1.6 * m_height, 1);
        const double r = grown * size(2, 0.18 * m_depth + 2, 0.5);
        const char* does = wordOf(operation);
        const int kind = whole(0, 7);
        const auto placed = [operation](std::unique_ptr<doc::PrimitiveFeature> feature,
                                        const Vec3& base, const Vec3& axis) {
            feature->setVector("basePoint", base);
            feature->setVector("axisDirection", axis);
            feature->setOperation(operation);
            return feature;
        };
        if (kind <= 2) {
            m_rim = Rim{at, r};
            add(say("%s rod r %g, %g high, at (%g, %g, %g)", does, r, high, at.x, at.y, at.z),
                [=](Document&) {
                    return placed(doc::PrimitiveFeature::makeCylinder(r, high), at, {0, 0, 1});
                });
        } else if (kind == 3) {
            // Across it, along x or y.
            const bool alongX = chance(0.5);
            const double level = size(0.1 * m_height, m_height, 1);
            const Vec3 base = alongX ? Vec3(-5, at.y, level) : Vec3(at.x, -5, level);
            const Vec3 axis = alongX ? Vec3(1, 0, 0) : Vec3(0, 1, 0);
            const double length = (alongX ? m_width : m_depth) * (chance(0.5) ? 0.6 : 1.0) + 10.0;
            const double across = shared ? r : std::min(r, 0.45 * m_height);
            add(say("%s rod r %g, %g long along %s, from (%g, %g, %g)", does, across, length,
                    alongX ? "x" : "y", base.x, base.y, base.z),
                [=](Document&) {
                    return placed(doc::PrimitiveFeature::makeCylinder(across, length), base, axis);
                });
        } else if (kind == 4) {
            const double a = grown * size(4, 0.4 * m_width + 4);
            const double b = grown * size(4, 0.4 * m_depth + 4);
            const Vec3 corner = shared ? Vec3(-1, -1, z) : at;
            add(say("%s box %g x %g x %g at (%g, %g, %g)", does, a, b, high, corner.x, corner.y,
                    corner.z),
                [=](Document&) {
                    return placed(doc::PrimitiveFeature::makeBox(a, b, high), corner, {0, 0, 1});
                });
        } else if (kind == 5) {
            const Vec3 centre(at.x, at.y, shared ? 0.5 * m_height : m_height);
            add(say("%s ball r %g at (%g, %g, %g)", does, r, centre.x, centre.y, centre.z),
                [=](Document&) {
                    return placed(doc::PrimitiveFeature::makeSphere(r), centre, {0, 0, 1});
                });
        } else if (kind == 6) {
            const double top = chance(0.3) ? 0.0 : size(0.3 * r, 0.8 * r, 0.5);
            add(say("%s cone r %g to %g, %g high, at (%g, %g, %g)", does, r, top, high, at.x, at.y,
                    at.z),
                [=](Document&) {
                    return placed(doc::PrimitiveFeature::makeCone(r, top, high), at, {0, 0, 1});
                });
        } else {
            const double tube = size(0.1 * r + 0.5, 0.4 * r + 0.5, 0.5);
            const Vec3 centre(at.x, at.y, m_height);
            add(say("%s ring r %g, its tube r %g, at (%g, %g, %g)", does, 1.5 * r + tube, tube,
                    centre.x, centre.y, centre.z),
                [=](Document&) {
                    return placed(doc::PrimitiveFeature::makeTorus(1.5 * r + tube, tube), centre,
                                  {0, 0, 1});
                });
        }
    }

    void sketched(BodyOperation operation) {
        const Vec3 at = place(start(operation));
        const double high = size(0.3 * m_height, 1.6 * m_height, 1);
        const char* does = wordOf(operation);
        if (chance(0.7)) {
            const double r = size(1.5, 0.1 * m_depth + 1.5, 0.5);
            const double length = size(3, 0.4 * m_width);
            const Entities drawn = slot({at.x, at.y}, length, r);
            add(say("%s slot %g long, r %g, %g high, at (%g, %g, %g)", does, length, r, high, at.x,
                    at.y, at.z),
                [=](Document& part) {
                    return extrude(part, drawn, {0, 0, at.z}, high, operation);
                });
            return;
        }
        const double in = size(2, 8, 1);
        const double out = in + size(2, 10, 1);
        const double angle = chance(0.5) ? 2.0 * math::kPi : size(60, 300, 30) * math::kPi / 180.0;
        const Entities drawn = polygon({{in, 0}, {out, 0}, {0.5 * (in + out), high}});
        add(say("%s ridge r %g to %g, %g high, turned %g rad at (%g, %g, %g)", does, in, out, high,
                angle, at.x, at.y, at.z),
            [=](Document& part) { return revolve(part, drawn, at, angle, operation); });
    }

    void hole() {
        const Vec3 at = place(m_height);
        const double d = size(2, 0.2 * m_depth + 2, 0.5);
        const double depth = size(0.3 * m_height, 1.2 * m_height, 1);
        const int type = whole(0, 2);
        const bool through = chance(0.5);
        m_rim = Rim{at, (type == 0 ? 0.5 : type == 1 ? 0.9 : 1.0) * d};
        const double top = m_height;
        add(say("hole d %g, type %d, %s %g, at (%g, %g)", d, type, through ? "through" : "deep",
                depth, at.x, at.y),
            [=](Document& part) -> std::unique_ptr<Feature> {
                const std::string face = faceLookingUpAt(part, top);
                if (face.empty()) return nullptr;
                auto feature = doc::HoleFeature::make(face, at, d, depth);
                if (!feature) return nullptr;
                feature->setParameter("type", type);
                feature->setParameter("extent", through ? 1.0 : 0.0);
                feature->setParameter("boreDiameter", 1.8 * d);
                feature->setParameter("boreDepth", 0.4 * d);
                feature->setParameter("sinkDiameter", 2.0 * d);
                feature->setOperation(BodyOperation::Cut);
                return feature;
            });
    }

    /// A pattern, or a mirror, of the feature before it.
    void copies() {
        const auto lastID = [](Document& part) {
            const auto& tree = part.featureTree();
            return tree.feature(tree.featureCount() - 1)->featureID();
        };
        const int kind = whole(0, 3);
        const double w = m_width;
        const double d = m_depth;
        if (kind == 0) {
            const int count = whole(2, 5);
            // One draw a statement: which of two in an expression comes first is the compiler's.
            const double apart = size(4, 0.3 * w + 4);
            const double spacing = chance(0.5) ? apart : -apart;
            add(say("%d of it along x, %g apart", count, spacing), [=](Document& part) {
                auto feature = doc::PatternFeature::makeLinear({1, 0, 0}, spacing, count);
                feature->setTargets({lastID(part)});
                return feature;
            });
        } else if (kind == 1) {
            const int count = whole(3, 8);
            add(say("%d of it round the middle", count), [=](Document& part) {
                auto feature = doc::PatternFeature::makeCircular({0.5 * w, 0.5 * d, 0}, {0, 0, 1},
                                                                 2.0 * math::kPi / count, count);
                feature->setTargets({lastID(part)});
                return feature;
            });
        } else if (kind == 2) {
            const int columns = whole(2, 4);
            const int rows = whole(2, 3);
            const double spacing = size(4, 0.3 * d + 4);
            add(say("%d by %d of it, %g apart", columns, rows, spacing), [=](Document& part) {
                auto feature = doc::PatternFeature::makeLinear({1, 0, 0}, spacing, columns);
                feature->setSecondDirection({0, 1, 0}, spacing, rows);
                feature->setTargets({lastID(part)});
                return feature;
            });
        } else {
            const bool all = chance(0.3);
            add(say("%s mirrored about x = %g", all ? "the part" : "it", 0.5 * w),
                [=](Document& part) {
                    auto feature = doc::MirrorFeature::make({0.5 * w, 0, 0}, {1, 0, 0});
                    if (!all) feature->setTargets({lastID(part)});
                    return feature;
                });
        }
    }

    void combined() {
        const auto type = chance(0.6)   ? model::BooleanType::Union
                          : chance(0.8) ? model::BooleanType::Subtract
                                        : model::BooleanType::Intersect;
        primitive(BodyOperation::NewBody);
        add(say("combine bodies, %s", type == model::BooleanType::Union      ? "joined"
                                      : type == model::BooleanType::Subtract ? "less the second"
                                                                             : "what they share"),
            [type](Document&) { return std::make_unique<doc::BooleanFeature>(type); });
    }

    void feature() {
        const double p = test::Uniform(0.0, 1.0)(m_rng);
        if (p < 0.42) {
            primitive(operation());
        } else if (p < 0.57) {
            sketched(chance(0.6) ? BodyOperation::Cut : BodyOperation::Join);
        } else if (p < 0.77) {
            hole();
        } else if (p < 0.92 && m_steps.size() > 1 && m_copied != m_steps.size()) {
            copies();
            m_copied = m_steps.size();
        } else {
            combined();
        }
    }

    void finish() {
        const int kind = whole(0, 4);
        const double by = size(0.5, 0.12 * std::min({m_width, m_depth, 3.0 * m_height}), 0.5);
        const double w = m_width;
        const double top = m_height;
        const auto rounded = [](std::vector<topo::TopologyID> edges, double by,
                                bool chamfer) -> std::unique_ptr<Feature> {
            if (edges.empty()) return nullptr;
            if (chamfer) return std::make_unique<doc::ChamferFeature>(std::move(edges), by);
            return std::make_unique<doc::FilletFeature>(std::move(edges), by);
        };
        const bool chamfer = chance(0.5);
        const char* does = chamfer ? "chamfer" : "fillet";
        if (kind == 0) {
            const double x = chance(0.5) ? 0.0 : w;
            add(
                say("%s %g of the upright edge at (%g, 0)", does, by, x),
                [=](Document& part) {
                    return rounded(
                        edgesAt(part,
                                [=](const Vec3& p) { return std::hypot(p.x - x, p.y) < 1e-9; }),
                        by, chamfer);
                },
                true);
        } else if (kind == 1) {
            add(
                say("%s %g of the top edge at y = 0", does, by),
                [=](Document& part) {
                    return rounded(
                        edgesAt(part,
                                [=](const Vec3& p) { return std::hypot(p.y, p.z - top) < 1e-9; }),
                        by, chamfer);
                },
                true);
        } else if (kind == 2 && m_rim) {
            const Rim rim = *m_rim;
            add(
                say("%s %g of the rim r %g at (%g, %g)", does, 0.5 * by, rim.radius, rim.at.x,
                    rim.at.y),
                [=](Document& part) {
                    return rounded(
                        edgesAt(part,
                                [=](const Vec3& p) {
                                    return std::abs(p.z - top) < 1e-9 &&
                                           std::abs(std::hypot(p.x - rim.at.x, p.y - rim.at.y) -
                                                    rim.radius) < 1e-9;
                                }),
                        0.5 * by, chamfer);
                },
                true);
        } else if (kind == 3) {
            // Both ends of the base's bottom edge, and that edge: two upright edges and one across.
            add(
                say("%s %g of three edges that meet at the origin", does, by),
                [=](Document& part) {
                    std::vector<topo::TopologyID> edges;
                    for (const auto& on : std::vector<std::function<bool(const Vec3&)>>{
                             [](const Vec3& p) { return std::hypot(p.x, p.y) < 1e-9; },
                             [](const Vec3& p) { return std::hypot(p.y, p.z) < 1e-9; },
                             [](const Vec3& p) { return std::hypot(p.x, p.z) < 1e-9; }}) {
                        for (auto& id : edgesAt(part, on)) edges.push_back(std::move(id));
                    }
                    return rounded(std::move(edges), by, chamfer);
                },
                true);
        } else {
            const bool open = chance(0.7);
            m_shelled = true;
            add(
                say("shell %g, %s", 0.5 * by, open ? "open on top" : "closed"),
                [=](Document& part) -> std::unique_ptr<Feature> {
                    std::vector<topo::TopologyID> faces;
                    if (open) {
                        faces = facesAt(part,
                                        [=](const Vec3& p) { return std::abs(p.z - top) < 1e-9; });
                        if (faces.empty()) return nullptr;
                    }
                    return std::make_unique<doc::ShellFeature>(0.5 * by, std::move(faces));
                },
                true);
        }
    }

    void hollow() {
        const double wall = size(0.5, 0.15 * std::min({m_width, m_depth, m_height}), 0.5);
        const double open = chance(0.6) ? m_height : 0.0;
        add(
            say("shell %g, open at z = %g", wall, open),
            [=](Document& part) -> std::unique_ptr<Feature> {
                auto faces =
                    facesAt(part, [=](const Vec3& p) { return std::abs(p.z - open) < 1e-9; });
                if (faces.empty()) return nullptr;
                return std::make_unique<doc::ShellFeature>(wall, std::move(faces));
            },
            true);
    }

    void draft() {
        const double degrees = size(0.5, 8.0, 1.0);
        const double neutral = 0.5 * whole(0, 2) * m_height;
        const double pull = chance(0.7) ? 1.0 : -1.0;
        add(
            say("draft %g degrees, pulled %s, from z = %g", degrees, pull > 0.0 ? "up" : "down",
                neutral),
            [=](Document&) {
                return std::make_unique<doc::DraftFeature>(Vec3(0, 0, pull), Vec3(0, 0, neutral),
                                                           degrees * math::kPi / 180.0);
            },
            true);
    }

    struct Rim {
        Vec3 at;
        double radius = 0.0;
    };

    std::mt19937 m_rng;
    bool m_round;
    double m_width = 0.0, m_depth = 0.0, m_height = 0.0;  ///< the box round the base
    std::optional<Rim> m_rim;  ///< the last round thing that may have one on the top
    std::size_t m_copied = 0;  ///< the steps there were when the last copies were made
    bool m_shelled = false;
    std::vector<Step> m_steps;
};

/// The features of the part of @p seed.
inline std::vector<Step> partOf(unsigned seed) {
    return Maker(seed).part();
}
/// The same with shells and drafts between them.
inline std::vector<Step> castPartOf(unsigned seed) {
    return Maker(seed).cast();
}

}  // namespace hz::random_parts
