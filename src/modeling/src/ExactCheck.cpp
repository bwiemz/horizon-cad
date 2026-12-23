#include "horizon/modeling/ExactCheck.h"

#include <algorithm>
#include <exception>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>

#include "exactboolean/Operand.h"
#include "exactboolean/Probe.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/MassProperties.h"

namespace hz::model {

namespace {

/// How many times its estimated error a shell's coarse volume must be, the way its role wants it
/// (an outer shell's positive, a void's negative), for the coarse pass to settle it.
constexpr double kSignMargin = 4.0;

/// Each shell of @p whole's solid alone, in the solid's order, as pointInSolid reads one: its
/// faces and the box round them, no edges.
std::vector<exact::Operand> shellsOf(exact::Operand whole) {
    std::unordered_map<const topo::Shell*, std::size_t> placeOf;
    for (const topo::Shell& shell : whole.solid->shells()) placeOf.emplace(&shell, placeOf.size());
    std::vector<exact::Operand> shells(placeOf.size());
    for (exact::FaceDomain& face : whole.faces) {
        const auto place = placeOf.find(face.face->shell);
        if (place == placeOf.end()) continue;
        exact::Operand& shell = shells[place->second];
        shell.bounds.expand(face.bounds);
        shell.faces.push_back(std::move(face));
    }
    for (exact::Operand& shell : shells) {
        shell.solid = whole.solid;
        std::vector<std::pair<std::size_t, math::BoundingBox>> entries;
        entries.reserve(shell.faces.size());
        for (const exact::FaceDomain& face : shell.faces) {
            entries.emplace_back(entries.size(), face.bounds);
        }
        shell.index.load(std::move(entries));
    }
    return shells;
}

/// Whether @p shell is inside @p other, by the first place on it that says; nothing where none
/// does.
std::optional<bool> isInside(const exact::Operand& shell, const exact::Operand& other,
                             const math::ModelTolerance& tolerance) {
    if (!shell.bounds.intersects(other.bounds)) return false;
    for (const exact::FaceDomain& face : shell.faces) {
        for (const math::Vec3& p : exact::placesIn(face, tolerance)) {
            const exact::Probed probed = exact::pointInSolid(other, p, tolerance);
            // Which way the other faces is not known yet either.
            if (probed.facesIn) return true;
            if (!probed.problem.empty() || probed.where == exact::Where::On) continue;
            return probed.where == exact::Where::Inside;
        }
    }
    return std::nullopt;
}

/// Whether each shell of @p solid bounds a void, by how many of the others it is inside; nothing
/// for one of which that cannot be told.
std::vector<std::optional<bool>> voidsOf(const topo::Solid& solid,
                                         const math::ModelTolerance& tolerance,
                                         const std::atomic<bool>* cancelled) {
    const std::size_t count = solid.shells().size();
    if (count < 2) return std::vector<std::optional<bool>>(count, false);
    std::vector<std::optional<bool>> voids(count);
    exact::Operand whole = exact::prepare(solid, tolerance);
    if (!whole.problem.empty()) return voids;
    const std::vector<exact::Operand> shells = shellsOf(std::move(whole));
    for (std::size_t i = 0; i < count; ++i) {
        bool known = true;
        bool isVoid = false;
        for (std::size_t j = 0; j < count && known; ++j) {
            if (cancelled != nullptr && cancelled->load(std::memory_order_relaxed)) return voids;
            if (i == j) continue;
            const std::optional<bool> inside = isInside(shells[i], shells[j], tolerance);
            known = inside.has_value();
            if (inside.value_or(false)) isVoid = !isVoid;
        }
        if (known) voids[i] = isVoid;
    }
    return voids;
}

}  // namespace

std::vector<std::size_t> shellsInsideOut(const topo::Solid& solid, const std::vector<bool>& voids,
                                         const std::atomic<bool>* cancelled) {
    const auto coarse = MassPropertiesCalculator::shellVolumes(solid, true, nullptr, cancelled);
    // The shells the coarse pass leaves in doubt (all, where it could not be made), alone.
    std::vector<bool> doubtful(voids.size(), coarse.size() != voids.size());
    for (std::size_t i = 0; i < coarse.size() && i < voids.size(); ++i) {
        const double way = voids[i] ? -coarse[i].volume : coarse[i].volume;
        doubtful[i] = !(way > kSignMargin * coarse[i].error);
    }
    if (std::none_of(doubtful.begin(), doubtful.end(), [](bool d) { return d; })) return {};
    const auto fine =
        MassPropertiesCalculator::shellVolumes(solid, false, nullptr, cancelled, doubtful);
    if (fine.size() != voids.size()) return {};
    std::vector<std::size_t> wrong;
    for (std::size_t i = 0; i < fine.size(); ++i) {
        const double way = voids[i] ? -fine[i].volume : fine[i].volume;
        if (doubtful[i] && way < 0.0 && -way > fine[i].error) wrong.push_back(i);
    }
    return wrong;
}

std::vector<topo::ExactIssue> checkExact(const topo::Solid& solid,
                                         const math::ModelTolerance& tolerance,
                                         const std::atomic<bool>* cancelled) {
    std::vector<topo::ExactIssue> issues = topo::validateExact(solid, tolerance, cancelled);
    if (!issues.empty()) return issues;
    const std::vector<std::optional<bool>> roles = voidsOf(solid, tolerance, cancelled);
    std::vector<bool> voids;
    voids.reserve(roles.size());
    for (const std::optional<bool>& role : roles) voids.push_back(role.value_or(false));
    for (const std::size_t i : shellsInsideOut(solid, voids, cancelled)) {
        if (!roles[i]) continue;
        topo::ExactIssue issue;
        issue.kind = topo::ExactIssueKind::InsideOut;
        const topo::Shell& shell = solid.shells()[i];
        if (!shell.faces.empty()) issue.face = shell.faces.front();
        issue.detail = voids[i] ? "the shell round a void faces out of the void"
                                : "the shell faces into the body it bounds";
        issues.push_back(std::move(issue));
    }
    return issues;
}

}  // namespace hz::model
