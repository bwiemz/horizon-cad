#include "horizon/modeling/ExactSweep.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <exception>
#include <utility>

#include "ExactProfile.h"
#include "exactboolean/Places.h"
#include "exactswept/Path.h"
#include "exactswept/Route.h"
#include "exactswept/Strands.h"
#include "exactswept/Swept.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/modeling/ProfileValidator.h"

namespace hz::model::exact {

namespace {

using math::Vec2;
using math::Vec3;

std::vector<Region> regionsOf(const std::vector<std::shared_ptr<draft::DraftEntity>>& profile) {
    const ProfileRegions found = ProfileValidator::regions(profile);
    if (!found.ok()) throw Refusal{found.errorMessage};
    std::vector<Region> regions;
    for (const ProfileRegion& each : found.regions) {
        std::string why;
        auto region = regionOf(each, &why);
        if (!region) throw Refusal{std::move(why)};
        regions.push_back(std::move(*region));
    }
    return regions;
}

/// The middle of the box round @p regions, in their sketch.
Vec2 middleOf(const std::vector<Region>& regions) {
    Vec2 least = regions.front().outer.curves.front().start, most = least;
    const auto reach = [&](const Vec2& p) {
        least = {std::min(least.x, p.x), std::min(least.y, p.y)};
        most = {std::max(most.x, p.x), std::max(most.y, p.y)};
    };
    for (const Region& region : regions) {
        for (const LoopCurve& curve : region.outer.curves) {
            reach(curve.start);
            if (!curve.curved()) continue;
            if (!curve.isRound()) {
                for (const Vec2& way : {Vec2(1.0, 0.0), Vec2(0.0, 1.0)}) {
                    for (const double own : curve.turnsAlong(way)) reach(curve.ownPoint(own));
                }
                continue;
            }
            constexpr int kPlaces = 16;
            for (int i = 1; i < kPlaces; ++i) {
                reach(curve.ownPoint(curve.ownStart + curve.sweep * i / kPlaces));
            }
        }
    }
    return (least + most) * 0.5;
}

/// How far a profile reaches from the path: the least and the most to the left and up.
struct Extents {
    Vec2 least, most;

    explicit Extents(const Strands& strands)
        : least(strands.leastAlong({1.0, 0.0}), strands.leastAlong({0.0, 1.0})),
          most(strands.mostAlong({1.0, 0.0}), strands.mostAlong({0.0, 1.0})) {}

    double farthest() const {
        return std::hypot(std::max(-least.x, most.x), std::max(-least.y, most.y));
    }
};

/// How large what is swept is, corner to corner of the box round it.
double extentOf(const Route& route, const Extents& profile) {
    math::BoundingBox box;
    for (std::size_t k = 0; k < route.legs.size(); ++k) {
        constexpr int kPlaces = 16;
        for (int i = 0; i <= kPlaces; ++i) {
            const Station station = route.stationOn(k, static_cast<double>(i) / kPlaces);
            for (const double b : {profile.least.x, profile.most.x}) {
                for (const double h : {profile.least.y, profile.most.y}) {
                    box.expand(station.at + station.left * b + station.up * h);
                }
            }
        }
    }
    return box.min().distanceTo(box.max());
}

Route routeFor(const std::vector<Region>& regions, const draft::SketchPlane& plane,
               const SweepPath& path) {
    return routeOf(readPath(path.curves), path.plane, plane, plane.localToWorld(middleOf(regions)));
}

std::unique_ptr<topo::Solid> swept(const std::vector<std::shared_ptr<draft::DraftEntity>>& profile,
                                   const draft::SketchPlane& plane, const SweepPath& path,
                                   const std::string& feature) {
    std::vector<Region> regions = regionsOf(profile);
    Route route = routeFor(regions, plane, path);
    const Strands strands = strandsOf(std::move(regions), plane, route.start);
    const Extents reaches(strands);
    const auto tolerance = math::ModelTolerance::forExtent(extentOf(route, reaches));
    joinLegs(route, reaches.farthest(), 1e-2 * tolerance.linear);
    SweptEnds ends;
    ends.first = ends.last = strands.lean;
    return sweptAlong(route, strands, ends, feature, tolerance);
}

/// What @p make makes; or nothing, with why in @p reason.
template <class Made, class Make>
Made orWhy(const Make& make, std::string* reason) {
    std::string why;
    try {
        return make();
    } catch (const Refusal& refusal) {
        why = refusal.why;
    } catch (const std::exception& e) {
        why = std::string("the sweep could not be built: ") + e.what();
    }
    if (reason) *reason = std::move(why);
    return {};
}

}  // namespace

std::unique_ptr<topo::Solid> sweep(const std::vector<std::shared_ptr<draft::DraftEntity>>& profile,
                                   const draft::SketchPlane& plane, const SweepPath& path,
                                   const std::string& feature, std::string* reason) {
    return orWhy<std::unique_ptr<topo::Solid>>([&] { return swept(profile, plane, path, feature); },
                                               reason);
}

std::optional<SweepRun> sweepRun(const std::vector<std::shared_ptr<draft::DraftEntity>>& profile,
                                 const draft::SketchPlane& plane, const SweepPath& path,
                                 std::string* reason) {
    return orWhy<std::optional<SweepRun>>(
        [&]() -> std::optional<SweepRun> {
            const Route route = routeFor(regionsOf(profile), plane, path);
            return SweepRun{route.legs.front().from, route.legs.back().to,
                            path.plane.worldToLocal(route.start.at), route.isClosed};
        },
        reason);
}

}  // namespace hz::model::exact
