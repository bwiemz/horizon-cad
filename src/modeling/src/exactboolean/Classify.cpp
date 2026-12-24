#include "Classify.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <map>
#include <numeric>
#include <optional>
#include <set>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

#include "Places.h"
#include "Work.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/math/Constants.h"
#include "horizon/math/Vec2.h"
#include "horizon/topology/HalfEdge.h"

namespace hz::model::exact {

using math::Vec2;
using math::Vec3;

namespace {

/// Faces that stand closer than this round an edge (radians) are not taken to say which of them
/// comes first: some way along the edge they may stand farther apart.
constexpr double kStandApart = 1e-3;

/// How many of a group's regions are asked for before it is given up, the widest first.
constexpr std::size_t kRegionsAsked = 4;

/// How many points round the one inside a region are asked for where that one says nothing.
constexpr int kPointsRound = 8;

std::size_t at(int i) {
    return static_cast<std::size_t>(i);
}

class Classifier {
public:
    Classifier(const Operand& a, const Operand& b, const Imprint& imprint, const Sections& sections,
               const math::ModelTolerance& tolerance, Classified& out)
        : operand_{&a, &b},
          imprint_(imprint),
          sections_(sections),
          tolerance_(tolerance),
          out_(out) {}

    void run(const Split& one, const Split& two) {
        findSame(one, two);
        checkSlits(one, two);
        gather(kFirst, one);
        gather(kSecond, two);
        tieSame();
        std::vector<int> group(out_.regions.size());
        std::iota(group.begin(), group.end(), 0);
        const auto rootOf = [&](int r) {
            while (group[at(r)] != r) r = group[at(r)] = group[at(group[at(r)])];
            return r;
        };
        for (std::size_t p = 0; p < out_.alongPieces.size(); ++p) {
            const auto& uses = out_.alongPieces[p];
            if (uses.empty() || touches(imprint_.pieces[p])) continue;
            for (const EdgeUse& use : uses) {
                const int r = rootOf(use.region);
                const int s = rootOf(uses.front().region);
                group[at(std::max(r, s))] = std::min(r, s);
            }
        }
        std::vector<std::vector<int>> members(out_.regions.size());
        for (std::size_t r = 0; r < out_.regions.size(); ++r) {
            members[at(rootOf(static_cast<int>(r)))].push_back(static_cast<int>(r));
        }
        for (std::vector<int>& regions : members) {
            if (regions.empty() || out_.regions[at(regions.front())].where == Where::On) continue;
            const Where where = ask(regions);
            for (const int r : regions) out_.regions[at(r)].where = where;
        }
        for (std::size_t p = 0; p < out_.alongPieces.size(); ++p) {
            const EdgePiece& piece = imprint_.pieces[p];
            compare(out_.alongPieces[p], *piece.curve, piece.t0, piece.t1);
        }
        for (std::size_t s = 0; s < out_.alongSections.size(); ++s) {
            const Section& section = sections_.all[s];
            compare(out_.alongSections[s], *section.curve, section.t0, section.t1);
        }
    }

private:
    // --- Faces that lie on one another ----------------------------------------------------

    /// The edges round a region, each with the way it runs, for one that lies in the same place on
    /// the other solid to be known by.
    using Round = std::vector<std::tuple<bool, int, bool>>;

    /// @p region's, as seen from the side its surface's normal du x dv points to, or from the
    /// other side where @p behind.
    static Round roundOf(const FaceRegion& region, bool behind) {
        Round round;
        for (const RegionLoop& loop : region.loops) {
            for (const LoopSide& side : loop.sides) {
                round.emplace_back(side.section, side.place, side.forward != behind);
            }
        }
        std::sort(round.begin(), round.end());
        // One the region has on both its sides, a seam, bounds nothing.
        Round once;
        for (std::size_t i = 0; i < round.size(); ++i) {
            const std::size_t next = i + 1;
            if (next < round.size() && std::get<0>(round[next]) == std::get<0>(round[i]) &&
                std::get<1>(round[next]) == std::get<1>(round[i])) {
                i = next;
            } else {
                once.push_back(round[i]);
            }
        }
        return once;
    }

    /// Finds the regions of the two solids that are one place: those of two faces that lie on one
    /// another, with the same edges round them.
    void findSame(const Split& one, const Split& two) {
        std::set<std::pair<std::size_t, std::size_t>> done;
        // Each face's rounds once: a plate's face lies on an end of every tool that drills it.
        std::map<std::size_t, std::map<Round, const FaceRegion*>> roundsOfOne;
        std::map<std::pair<const FaceRegion*, bool>, Round> roundsOfTwo;
        for (const SharedOverlap& overlap : sections_.overlaps) {
            if (!done.emplace(overlap.faceA, overlap.faceB).second) continue;
            const FaceSplit& mine = one.faces[overlap.faceA];
            const FaceSplit& others = two.faces[overlap.faceB];
            const auto [rounds, unseen] = roundsOfOne.try_emplace(overlap.faceA);
            std::map<Round, const FaceRegion*>& first = rounds->second;
            for (const auto* regions : {&mine.regions, &mine.thin}) {
                if (!unseen) break;
                for (const FaceRegion& region : *regions) {
                    first.emplace(roundOf(region, false), &region);
                }
            }
            const bool sameNormal = overlap.region.sameSense;
            for (const auto* regions : {&others.regions, &others.thin}) {
                for (const FaceRegion& region : *regions) {
                    const auto [round, asked] =
                        roundsOfTwo.try_emplace(std::pair(&region, !sameNormal));
                    if (asked) round->second = roundOf(region, !sameNormal);
                    const auto found = first.find(round->second);
                    if (found == first.end()) continue;
                    const FaceRegion& same = *found->second;
                    const bool sameWay =
                        sameNormal == (region.source->reversed == same.source->reversed);
                    if (!same_.emplace(&same, Same{&region, sameWay}).second) continue;
                    same_[&region] = {&same, sameWay};
                }
            }
        }
    }

    /// Refuses two faces said to cross at either edge of a part too thin to exist on both of them:
    /// left out, it would join what is beside it of one solid to what is beside it of the other,
    /// and whether they are joined there, or only touch, is what cannot be told.
    void checkSlits(const Split& one, const Split& two) const {
        std::map<Round, const FaceRegion*> slits;
        for (const FaceSplit& face : one.faces) {
            for (const FaceRegion& region : face.thin) {
                if (same_.count(&region) == 0) slits.emplace(roundOf(region, false), &region);
            }
        }
        if (slits.empty()) return;
        for (const FaceSplit& face : two.faces) {
            for (const FaceRegion& region : face.thin) {
                if (same_.count(&region) != 0) continue;
                for (const bool behind : {false, true}) {
                    const auto found = slits.find(roundOf(region, behind));
                    if (found == slits.end()) continue;
                    const LoopSide& side = region.loops.front().sides.front();
                    const Vec2 uv = side.course->evaluate(0.5 * (side.from + side.to)) + side.shift;
                    throw Refusal{"faces " + nameOf(*found->second->source) + " and " +
                                  nameOf(*region.source) +
                                  " run too close together to be told apart, near " +
                                  placeOf(region.source->exactSurface->evaluate(uv.x, uv.y))};
                }
            }
        }
    }

    /// Marks those regions, once all have their numbers.
    void tieSame() {
        std::unordered_map<const FaceRegion*, int> numbers;
        for (std::size_t r = 0; r < out_.regions.size(); ++r) {
            numbers[out_.regions[r].region] = static_cast<int>(r);
        }
        for (RegionAt& region : out_.regions) {
            const auto found = same_.find(region.region);
            if (found == same_.end()) continue;
            region.where = Where::On;
            region.same = numbers.at(found->second.region);
            region.sameWay = found->second.sameWay;
        }
    }

    // --- The regions and their edges ------------------------------------------------------

    void gather(int solid, const Split& split) {
        out_.alongPieces.resize(imprint_.pieces.size());
        out_.alongSections.resize(sections_.all.size());
        for (std::size_t f = 0; f < split.faces.size(); ++f) {
            for (const FaceRegion& region : split.faces[f].regions) add(solid, f, region, false);
            for (const FaceRegion& region : split.faces[f].thin) {
                if (same_.count(&region) != 0) add(solid, f, region, true);
            }
        }
    }

    void add(int solid, std::size_t f, const FaceRegion& region, bool thin) {
        const int r = static_cast<int>(out_.regions.size());
        RegionAt here;
        here.solid = solid;
        here.face = f;
        here.region = &region;
        here.thin = thin;
        out_.regions.push_back(here);
        for (std::size_t l = 0; l < region.loops.size(); ++l) {
            const auto& sides = region.loops[l].sides;
            for (std::size_t k = 0; k < sides.size(); ++k) {
                auto& along = sides[k].section ? out_.alongSections : out_.alongPieces;
                along[at(sides[k].place)].push_back({r, l, k});
            }
        }
    }

    /// Whether the other solid is there too, all along @p piece: the regions on its two sides may
    /// then lie on different sides of it.
    static bool touches(const EdgePiece& piece) {
        return !piece.lyingOn.empty() || (!piece.of[kFirst].empty() && !piece.of[kSecond].empty());
    }

    const topo::Face& faceOf(const RegionAt& region) const {
        return *operand_[at(region.solid)]->faces[region.face].face;
    }

    // --- By a line from inside ------------------------------------------------------------

    /// Points inside @p region: the one it has, and then others round it halfway to its edges,
    /// for where the solids touch at just the first.
    std::vector<Vec3> pointsIn(const FaceRegion& region) const {
        std::vector<Vec3> points{region.inside};
        const geo::Surface& surface = *region.source->exactSurface;
        const auto d = surface.derivatives(region.uv.x, region.uv.y);
        const double e = d.du.dot(d.du);
        const double f = d.du.dot(d.dv);
        const double g = d.dv.dot(d.dv);
        const double det = e * g - f * f;
        if (!(det > 1e-12 * e * g)) return points;
        const Vec3 x = d.du * (1.0 / std::sqrt(e));
        const Vec3 y = d.du.cross(d.dv).cross(x) * (1.0 / std::sqrt(det));
        for (int i = 0; i < kPointsRound; ++i) {
            const double turn = math::kTwoPi * i / kPointsRound;
            const Vec3 way = (x * std::cos(turn) + y * std::sin(turn)) * (0.5 * region.clear);
            const Vec2 uv(region.uv.x + (g * way.dot(d.du) - f * way.dot(d.dv)) / det,
                          region.uv.y + (e * way.dot(d.dv) - f * way.dot(d.du)) / det);
            if (holds(region, surface, uv)) points.push_back(surface.evaluate(uv.x, uv.y));
        }
        return points;
    }

    /// Where the regions @p group, which lie on one side of the other solid, lie.
    Where ask(std::vector<int> group) const {
        stopIfCancelled();
        std::stable_sort(group.begin(), group.end(), [&](int r, int s) {
            return out_.regions[at(r)].region->clear > out_.regions[at(s)].region->clear;
        });
        std::string why;
        for (std::size_t i = 0; i < std::min(group.size(), kRegionsAsked); ++i) {
            const RegionAt& asked = out_.regions[at(group[i])];
            const Operand& other = *operand_[at(1 - asked.solid)];
            const std::string name = "face " + nameOf(faceOf(asked));
            for (const Vec3& p : pointsIn(*asked.region)) {
                const Probed probed = pointInSolid(other, p, tolerance_);
                if (probed.problem.empty() && probed.where != Where::On) return probed.where;
                if (!why.empty()) continue;
                why = probed.problem.empty()
                          ? name + " lies on face " + nameOf(*probed.on) + ", near " + placeOf(p)
                          : name + ": " + probed.problem;
            }
        }
        throw Refusal{why};
    }

    // --- By how they stand round an edge --------------------------------------------------

    /// A region's face where it leaves an edge.
    struct Leaf {
        const RegionAt* region = nullptr;
        Sheet sheet;
    };

    /// What the faces @p round of the other solid say of one that leaves their edge by @p way:
    /// nothing where one of them runs along it, or they do not bound it.
    static std::optional<Where> between(const Vec3& way, const std::vector<Leaf>& round,
                                        const Vec3& along) {
        const Leaf* next = nullptr;
        const Leaf* last = nullptr;
        double least = 0.0;
        double most = 0.0;
        for (const Leaf& leaf : round) {
            const double turn = turnFrom(way, leaf.sheet.way, along);
            if (next == nullptr || turn < least) {
                next = &leaf;
                least = turn;
            }
            if (last == nullptr || turn > most) {
                last = &leaf;
                most = turn;
            }
        }
        if (next == nullptr || next == last) return std::nullopt;
        if (!(least > kStandApart) || !(math::kTwoPi - most > kStandApart)) return std::nullopt;
        // The solid is behind each: on this side of the next one round, and of the last.
        const auto aheadIsOut = [&](const Leaf& leaf) {
            return leaf.sheet.out.dot(along.cross(leaf.sheet.way)) > 0.0;
        };
        if (aheadIsOut(*next) == aheadIsOut(*last)) return std::nullopt;
        // Nor is it told by two that leave the edge together, the solid between them or not: where
        // it touches itself along the edge, which of them is the next is a rounding.
        for (const Leaf& leaf : round) {
            const double turn = turnFrom(way, leaf.sheet.way, along);
            if ((turn - least <= kStandApart && aheadIsOut(leaf) != aheadIsOut(*next)) ||
                (most - turn <= kStandApart && aheadIsOut(leaf) != aheadIsOut(*last))) {
                return std::nullopt;
            }
        }
        return aheadIsOut(*next) ? Where::Inside : Where::Outside;
    }

    /// Compares where the regions along an edge are said to lie with how they stand round it.
    void compare(const std::vector<EdgeUse>& uses, const geo::Curve3& curve, double t0,
                 double t1) const {
        std::array<int, 2> count{};
        for (const EdgeUse& use : uses) ++count[at(out_.regions[at(use.region)].solid)];
        if (count[kFirst] == 0 || count[kSecond] == 0) return;
        for (const double part : {0.5, 0.25, 0.75}) {
            const auto d = curve.derivatives(t0 + (t1 - t0) * part);
            const double speed = d.d1.length();
            if (!(speed > 0.0)) continue;
            const Vec3 along = d.d1 * (1.0 / speed);
            std::array<std::vector<Leaf>, 2> round;
            for (const EdgeUse& use : uses) {
                const RegionAt& region = out_.regions[at(use.region)];
                const LoopSide& side = region.region->loops[use.loop].sides[use.side];
                const topo::Face& face = faceOf(region);
                round[at(region.solid)].push_back(
                    {&region, sheetAt(*face.exactSurface, face.reversed, d.point,
                                      along * (side.forward ? 1.0 : -1.0))});
            }
            for (const int s : {kFirst, kSecond}) {
                for (const Leaf& leaf : round[at(s)]) {
                    // One that lies on the other solid is on neither side of it.
                    if (leaf.region->where == Where::On) continue;
                    const auto said = between(leaf.sheet.way, round[at(1 - s)], along);
                    if (!said || *said == leaf.region->where) continue;
                    throw Refusal{"face " + nameOf(faceOf(*leaf.region)) + " is " +
                                  (*said == Where::Inside ? "inside" : "outside") +
                                  " the other solid where it meets face " +
                                  nameOf(faceOf(*round[at(1 - s)].front().region)) + " near " +
                                  placeOf(d.point) + ", and not farther off"};
                }
            }
        }
    }

    std::array<const Operand*, 2> operand_;
    const Imprint& imprint_;
    const Sections& sections_;
    math::ModelTolerance tolerance_;
    Classified& out_;
    /// The region of the other solid that is one place with this one, and whether the two solids
    /// are on the same side of it.
    struct Same {
        const FaceRegion* region = nullptr;
        bool sameWay = false;
    };
    std::unordered_map<const FaceRegion*, Same> same_;
};

}  // namespace

Classified classify(const Operand& a, const Operand& b, const Imprint& imprint,
                    const Sections& sections, const Split& one, const Split& two,
                    const math::ModelTolerance& tolerance) {
    Classified out;
    for (const std::string* problem :
         {&imprint.problem, &sections.problem, &one.problem, &two.problem}) {
        if (problem->empty()) continue;
        out.problem = *problem;
        return out;
    }
    try {
        Classifier(a, b, imprint, sections, tolerance, out).run(one, two);
    } catch (const Refusal& refusal) {
        out.problem = refusal.why;
    } catch (const std::exception& e) {
        out.problem = std::string("where the faces lie could not be told: ") + e.what();
    }
    return out;
}

Sheet sheetAt(const geo::Surface& surface, bool reversed, const Vec3& p, const Vec3& along) {
    const Vec2 uv = surface.invert(p);
    const Vec3 normal = surface.normal(uv.x, uv.y);
    const Vec3 way = normal.cross(along);
    const double length = way.length();
    return {length > 0.0 ? way * (1.0 / length) : way, normal * (reversed ? -1.0 : 1.0)};
}

double turnFrom(const Vec3& from, const Vec3& to, const Vec3& axis) {
    const double turn = std::atan2(from.cross(to).dot(axis), from.dot(to));
    return turn < 0.0 ? turn + math::kTwoPi : turn;
}

}  // namespace hz::model::exact
