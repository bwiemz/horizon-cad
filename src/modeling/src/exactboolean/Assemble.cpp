#include "Assemble.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <exception>
#include <map>
#include <numeric>
#include <optional>
#include <tuple>
#include <unordered_map>
#include <utility>

#include "../ExactMass.h"
#include "Places.h"
#include "Probe.h"
#include "horizon/geometry/Pcurve.h"
#include "horizon/geometry/curves/Curve2D.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/curves/IntersectionCurve.h"
#include "horizon/math/Constants.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/SeamInsertion.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/ExactValidator.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/LoopUnwrap.h"

namespace hz::model::exact {

using math::Vec2;
using math::Vec3;

namespace {

/// Faces that stand closer than this round an edge (radians) are looked at farther out from it.
constexpr double kStandApart = 1e-3;

/// How far out faces round an edge are first looked at, in tolerances, and the farthest, as a
/// part of the edge's length.
constexpr double kFirstOut = 8.0;
constexpr double kFarthestOut = 0.25;

/// How many times its own tolerance, or the model's, an edge or a vertex may be found to stand
/// off, and have that tolerance grow to it.
constexpr double kMayStandOff = 4.0;

/// How often a body's tolerances are grown before it is given up: once for its edges, and again
/// for what the first shows.
constexpr int kGrowings = 3;

/// Two stretches of a curve that runs on past its end follow each other where their ends are
/// whole periods apart, to this part of a period.
constexpr double kSamePlace = 1e-9;

/// Marks the names edges have while their body is put together, by the number of what they are
/// a stretch of; no name of a user's starts so.
constexpr char kMark = '\x01';

std::size_t at(int i) {
    return static_cast<std::size_t>(i);
}

/// Sets of things joined two by two, each known by its first.
class Joined {
public:
    explicit Joined(std::size_t count) : of_(count) { std::iota(of_.begin(), of_.end(), 0); }
    int firstOf(int i) {
        while (of_[at(i)] != i) i = of_[at(i)] = of_[at(of_[at(i)])];
        return i;
    }
    void join(int i, int j) {
        i = firstOf(i);
        j = firstOf(j);
        of_[at(std::max(i, j))] = std::min(i, j);
    }

private:
    std::vector<int> of_;
};

/// Whether an operation keeps a region that lies where one of solid @p s does, and turns it over.
enum class Fate { Drop, Keep, TurnOver };

Fate fateOf(BooleanType type, int s, Where where) {
    const bool inside = where == Where::Inside;
    switch (type) {
        case BooleanType::Union:
            return inside ? Fate::Drop : Fate::Keep;
        case BooleanType::Intersect:
            return inside ? Fate::Keep : Fate::Drop;
        case BooleanType::Subtract:
            break;
    }
    if (s == kFirst) return inside ? Fate::Drop : Fate::Keep;
    return inside ? Fate::TurnOver : Fate::Drop;
}

class Assembler {
public:
    Assembler(const Operand& a, const Operand& b, const Imprint& imprint, const Sections& sections,
              const Split& one, const Split& two, const Classified& classified, BooleanType type,
              const math::ModelTolerance& tolerance)
        : operand_{&a, &b},
          split_{&one, &two},
          imprint_(imprint),
          sections_(sections),
          regions_(classified.regions),
          type_(type),
          tolerance_(tolerance),
          pieces_(imprint.pieces.size()) {}

    std::vector<std::unique_ptr<topo::Solid>> run() {
        choose();
        pairUp();
        dissolve();
        makeFaces();
        for (const std::vector<int>& faces : shells()) {
            if (BooleanCancellation::requested()) return {};
            parts_.push_back(build(faces));
        }
        nameEdges();
        return bodies();
    }

private:
    /// A side of a face to be, along a piece or a section.
    struct Half {
        int edge = -1;        ///< of Imprint::pieces, or past them of Sections::all
        bool forward = true;  ///< whether it runs that from its start to its end
        int region = -1;      ///< of regions_
        const LoopSide* side = nullptr;
        double from = 0.0, to = 0.0;  ///< of the side's course, as this runs it
        int next = -1, prev = -1, twin = -1;
        bool gone = false;
    };

    /// A face to be.
    struct Made {
        int solid = kFirst;
        std::size_t face = 0;
        bool reversed = false;
        std::vector<std::vector<int>> loops;
        bool ordered = true;  ///< its outer loop is known to be the first, or it has none
        bool bounded = true;  ///< it has one
        std::string name;
    };

    /// One connected set of faces, a solid by itself.
    struct Part {
        std::unique_ptr<topo::Solid> solid;
        /// What each edge is a stretch of: pieces, or sections past them. A seam laid here is none.
        std::unordered_map<const topo::Edge*, std::vector<int>> of;
        std::unordered_map<const topo::Face*, int> made;  ///< which of faces_ each is
        std::vector<Vec3> inside;  ///< a point well inside each of its regions
        double volume = 0.0;       ///< negative for a cavity
    };

    // --- What is an edge ------------------------------------------------------------------

    bool isSection(int edge) const { return at(edge) >= pieces_; }
    const EdgePiece& piece(int edge) const { return imprint_.pieces[at(edge)]; }
    const Section& section(int edge) const { return sections_.all[at(edge) - pieces_]; }

    const std::shared_ptr<const geo::Curve3>& curveOf(int edge) const {
        return isSection(edge) ? section(edge).curve : piece(edge).curve;
    }
    std::pair<double, double> rangeOf(int edge) const {
        return isSection(edge) ? std::make_pair(section(edge).t0, section(edge).t1)
                               : std::make_pair(piece(edge).t0, piece(edge).t1);
    }
    std::pair<int, int> endsOf(int edge) const {
        return isSection(edge) ? std::make_pair(section(edge).start, section(edge).end)
                               : std::make_pair(piece(edge).start, piece(edge).end);
    }
    double toleranceOf(int edge) const {
        return isSection(edge) ? section(edge).tolerance : piece(edge).tolerance;
    }
    Vec3 middleOf(int edge) const {
        const auto [t0, t1] = rangeOf(edge);
        return curveOf(edge)->evaluate(0.5 * (t0 + t1));
    }

    const topo::Face& faceOf(int region) const { return *regions_[at(region)].region->source; }
    std::string nameAt(const Half& half) const { return nameOf(faceOf(half.region)); }
    int originOf(const Half& half) const {
        const auto [start, end] = endsOf(half.edge);
        return half.forward ? start : end;
    }

    // --- Choosing -------------------------------------------------------------------------

    void choose() {
        reversed_.resize(regions_.size(), false);
        for (std::size_t r = 0; r < regions_.size(); ++r) {
            const RegionAt& at_ = regions_[r];
            const Fate fate = fateOf(type_, at_.solid, at_.where);
            firstHalf_.emplace_back();
            kept_.push_back(fate != Fate::Drop);
            if (fate == Fate::Drop) continue;
            const bool reversed = at_.region->source->reversed != (fate == Fate::TurnOver);
            reversed_[r] = reversed;
            for (const RegionLoop& loop : at_.region->loops) {
                const int first = static_cast<int>(halves_.size());
                const int n = static_cast<int>(loop.sides.size());
                firstHalf_[r].push_back(first);
                // A loop has the region on its left as seen against du x dv; a face's half-edges
                // have it on their left as seen from outside.
                for (int k = 0; k < n; ++k) {
                    const LoopSide& side = loop.sides[at(reversed ? n - 1 - k : k)];
                    Half half;
                    half.edge = side.place + (side.section ? static_cast<int>(pieces_) : 0);
                    half.forward = side.forward != reversed;
                    half.region = static_cast<int>(r);
                    half.side = &side;
                    half.from = reversed ? side.to : side.from;
                    half.to = reversed ? side.from : side.to;
                    half.next = first + (k + 1) % n;
                    half.prev = first + (k + n - 1) % n;
                    halves_.push_back(half);
                }
            }
        }
    }

    // --- Joining at the edges -------------------------------------------------------------

    void pairUp() {
        std::vector<std::vector<int>> along(pieces_ + sections_.all.size());
        for (std::size_t h = 0; h < halves_.size(); ++h) {
            along[at(halves_[h].edge)].push_back(static_cast<int>(h));
        }
        const auto join = [&](int h, int t) {
            halves_[at(h)].twin = t;
            halves_[at(t)].twin = h;
        };
        for (std::size_t e = 0; e < along.size(); ++e) {
            std::vector<int>& here = along[e];
            if (here.empty()) continue;
            const auto forward = std::count_if(here.begin(), here.end(),
                                               [&](int h) { return halves_[at(h)].forward; });
            if (2 * static_cast<std::size_t>(forward) != here.size()) {
                doesNotClose(static_cast<int>(e), here);
            }
            if (here.size() == 2) {
                join(here[0], here[1]);
                continue;
            }
            orderRound(static_cast<int>(e), here);
            // One run forward has its material behind it as the edge is gone round, one run
            // backward before it: each of these goes with the next.
            for (std::size_t i = 0; i < here.size(); ++i) {
                if (halves_[at(here[i])].forward) continue;
                const int next = here[(i + 1) % here.size()];
                if (!halves_[at(next)].forward) doesNotClose(static_cast<int>(e), here);
                join(here[i], next);
            }
        }
    }

    [[noreturn]] void doesNotClose(int e, const std::vector<int>& here) const {
        for (const int s : {kFirst, kSecond}) {
            for (const FaceSplit& face : split_[at(s)]->faces) {
                for (const FaceRegion& thin : face.thin) {
                    if (!runsAlong(thin, e)) continue;
                    throw Refusal{"a part of face " + nameOf(*thin.source) +
                                  " is thinner than can be told, near " + placeOf(middleOf(e))};
                }
            }
        }
        std::string names;
        for (const int h : here) names += (names.empty() ? "" : ", ") + nameAt(halves_[at(h)]);
        throw Refusal{"the faces that meet at an edge near " + placeOf(middleOf(e)) +
                      " do not close there: " + names};
    }

    bool runsAlong(const FaceRegion& region, int e) const {
        const int place = isSection(e) ? e - static_cast<int>(pieces_) : e;
        return std::any_of(region.loops.begin(), region.loops.end(), [&](const RegionLoop& loop) {
            return std::any_of(loop.sides.begin(), loop.sides.end(), [&](const LoopSide& side) {
                return side.section == isSection(e) && side.place == place;
            });
        });
    }

    /// Puts @p here, all the halves along edge @p e, in the order their faces stand round it,
    /// counter-clockwise about the way its curve runs.
    void orderRound(int e, std::vector<int>& here) const {
        const auto [t0, t1] = rangeOf(e);
        const auto d = curveOf(e)->derivatives(0.5 * (t0 + t1));
        const double speed = d.d1.length();
        const Vec3 along = speed > 0.0 ? d.d1 * (1.0 / speed) : d.d1;
        std::vector<Vec3> ways;
        for (const int h : here) {
            const Half& half = halves_[at(h)];
            const bool reversed = reversed_[at(half.region)];
            const bool withCurve = half.forward != reversed;
            ways.push_back(sheetAt(*faceOf(half.region).exactSurface, reversed, d.point,
                                   along * (withCurve ? 1.0 : -1.0))
                               .way);
        }
        const double reach = reachOf(tolerance_, toleranceOf(e));
        const double farthest = kFarthestOut * speed * (t1 - t0);
        for (double out = 0.0; out <= farthest; out = out > 0.0 ? 2.0 * out : kFirstOut * reach) {
            // By the ways they leave the edge, and where some leave it together, by where they
            // are farther out.
            std::vector<std::pair<double, int>> turns;
            Vec3 first;
            for (std::size_t i = 0; i < here.size(); ++i) {
                Vec3 way = ways[i];
                if (out > 0.0) {
                    const geo::Surface& surface = *faceOf(halves_[at(here[i])].region).exactSurface;
                    const Vec2 uv = surface.invert(d.point + way * out);
                    way = surface.evaluate(uv.x, uv.y) - d.point;
                    way = way - along * way.dot(along);
                }
                if (i == 0) first = way;
                turns.emplace_back(i == 0 ? 0.0 : turnFrom(first, way, along), here[i]);
            }
            std::sort(turns.begin(), turns.end());
            double least = math::kTwoPi - turns.back().first;
            for (std::size_t i = 0; i + 1 < turns.size(); ++i) {
                least = std::min(least, turns[i + 1].first - turns[i].first);
            }
            if (!(out > 0.0 ? least * out > 2.0 * reach : least > kStandApart)) continue;
            for (std::size_t i = 0; i < turns.size(); ++i) here[i] = turns[i].second;
            return;
        }
        throw Refusal{"the faces " + nameAt(halves_[at(here[0])]) + " and " +
                      nameAt(halves_[at(here[1])]) + " leave an edge they share too close to be " +
                      "told apart, near " + placeOf(d.point)};
    }

    /// Takes away each edge with parts of one face on both its sides; what is left of the loops
    /// closes round where it was.
    void dissolve() {
        oneFace_ = Joined(regions_.size());
        for (std::size_t h = 0; h < halves_.size(); ++h) {
            Half& one = halves_[h];
            if (one.gone || one.twin < static_cast<int>(h)) continue;
            Half& two = halves_[at(one.twin)];
            // The seams of a face that nothing divides are its own.
            if (&faceOf(one.region) != &faceOf(two.region) ||
                regions_[at(one.region)].region->undivided) {
                continue;
            }
            const auto link = [&](int from, int to) {
                halves_[at(from)].next = to;
                halves_[at(to)].prev = from;
            };
            const int before = one.prev;
            const int after = one.next;
            const int beforeTwin = two.prev;
            const int afterTwin = two.next;
            link(before, afterTwin);
            link(beforeTwin, after);
            one.gone = two.gone = true;
            if (one.region != two.region) oneFace_.join(one.region, two.region);
            merged_.resize(regions_.size(), false);
            merged_[at(one.region)] = merged_[at(two.region)] = true;
        }
        merged_.resize(regions_.size(), false);
    }

    // --- Faces ----------------------------------------------------------------------------

    void makeFaces() {
        std::vector<int> faceOfFirst(regions_.size(), -1);
        std::vector<char> placed(halves_.size(), 0);
        faceOfRegion_.assign(regions_.size(), -1);
        for (std::size_t r = 0; r < regions_.size(); ++r) {
            if (!kept_[r]) continue;
            const int first = oneFace_.firstOf(static_cast<int>(r));
            if (faceOfFirst[at(first)] < 0) {
                faceOfFirst[at(first)] = static_cast<int>(faces_.size());
                Made made;
                made.solid = regions_[r].solid;
                made.face = regions_[r].face;
                made.reversed = reversed_[r];
                made.ordered = !merged_[r];
                made.bounded = !regions_[r].region->everywhere;
                made.name = faceOf(static_cast<int>(r)).topoId.tag();
                faces_.push_back(std::move(made));
            }
            faceOfRegion_[r] = faceOfFirst[at(first)];
        }
        for (std::size_t r = 0; r < regions_.size(); ++r) {
            if (!kept_[r]) continue;
            Made& made = faces_[at(faceOfRegion_[r])];
            // A loop's halves one after another, and where edges went, whatever loops they made.
            for (std::size_t l = 0; l < firstHalf_[r].size(); ++l) {
                const int from = firstHalf_[r][l];
                const int n = static_cast<int>(regions_[r].region->loops[l].sides.size());
                for (int h = from; h < from + n; ++h) {
                    if (halves_[at(h)].gone || placed[at(h)] != 0) continue;
                    std::vector<int> loop;
                    for (int k = h; placed[at(k)] == 0; k = halves_[at(k)].next) {
                        placed[at(k)] = 1;
                        loop.push_back(k);
                    }
                    made.loops.push_back(std::move(loop));
                }
            }
        }
        std::map<std::string, int> count;
        for (const Made& made : faces_) ++count[made.name];
        std::map<std::string, int> next;
        for (Made& made : faces_) {
            if (made.name.empty() || count[made.name] < 2) continue;
            const int k = next[made.name]++;
            made.name = topo::TopologyID::fromTag(made.name).child("piece", k).tag();
        }
    }

    /// The faces that hang together by their edges, set by set.
    std::vector<std::vector<int>> shells() {
        Joined joined(faces_.size());
        for (const Half& half : halves_) {
            if (half.gone) continue;
            joined.join(faceOfRegion_[at(half.region)],
                        faceOfRegion_[at(halves_[at(half.twin)].region)]);
        }
        std::vector<std::vector<int>> members(faces_.size());
        for (std::size_t f = 0; f < faces_.size(); ++f) {
            members[at(joined.firstOf(static_cast<int>(f)))].push_back(static_cast<int>(f));
        }
        members.erase(std::remove_if(members.begin(), members.end(),
                                     [](const std::vector<int>& set) { return set.empty(); }),
                      members.end());
        return members;
    }

    // --- One shell ------------------------------------------------------------------------

    Part build(const std::vector<int>& faces) {
        Part part;
        part.solid = std::make_unique<topo::Solid>();
        topo::Solid& solid = *part.solid;
        topo::Shell* shell = solid.allocShell();
        shell->solid = &solid;
        std::vector<int> halves;
        for (const int f : faces) {
            for (const auto& loop : faces_[at(f)].loops) {
                halves.insert(halves.end(), loop.begin(), loop.end());
            }
        }
        std::sort(halves.begin(), halves.end());
        std::unordered_map<int, topo::HalfEdge*> madeOf;
        for (const int h : halves) madeOf[h] = solid.allocHalfEdge();
        addVertices(solid, halves, madeOf);
        for (const int h : halves) {
            const Half& half = halves_[at(h)];
            topo::HalfEdge& made = *madeOf[h];
            made.next = madeOf[half.next];
            made.prev = madeOf[half.prev];
            made.twin = madeOf[half.twin];
            made.pcurve = half.side->course;
            made.pcurveStart = half.from;
            made.pcurveEnd = half.to;
            if (!half.forward) continue;
            topo::Edge* edge = solid.allocEdge();
            edge->halfEdge = &made;
            made.edge = made.twin->edge = edge;
            edge->exactCurve = curveOf(half.edge);
            std::tie(edge->curveStart, edge->curveEnd) = rangeOf(half.edge);
            edge->tolerance = toleranceOf(half.edge);
            edge->topoId = topo::TopologyID::fromTag(kMark + std::to_string(half.edge));
        }
        for (const int f : faces) {
            const Made& made = faces_[at(f)];
            topo::Face* face = solid.allocFace();
            part.made[face] = f;
            face->shell = shell;
            shell->faces.push_back(face);
            face->exactSurface = operand_[at(made.solid)]->faces[made.face].face->exactSurface;
            face->reversed = made.reversed;
            face->topoId = topo::TopologyID::fromTag(made.name);
            for (const auto& loop : made.loops) {
                topo::Wire* wire = solid.allocWire();
                wire->halfEdge = madeOf[loop.front()];
                for (const int h : loop) madeOf[h]->face = face;
                if (face->outerLoop == nullptr && made.bounded) {
                    face->outerLoop = wire;
                } else {
                    face->innerLoops.push_back(wire);
                }
            }
            if (!made.ordered) orderLoops(*face);
        }
        for (std::size_t r = 0; r < regions_.size(); ++r) {
            const int f = faceOfRegion_[r];
            if (f >= 0 && std::binary_search(faces.begin(), faces.end(), f)) {
                part.inside.push_back(regions_[r].region->inside);
            }
        }
        laySeams(part);
        mend(part);
        settle(part);
        return part;
    }

    /// A vertex for each set of edges that follow one another round a place, in the order of the
    /// places. Two sets at one place, where faces share it and no edge, have one each.
    void addVertices(topo::Solid& solid, const std::vector<int>& halves,
                     std::unordered_map<int, topo::HalfEdge*>& madeOf) const {
        std::vector<std::pair<int, int>> rounds;  // the place, and the first that leaves it
        std::unordered_map<int, int> seen;
        for (const int h : halves) {
            if (seen.count(h) != 0) continue;
            const int place = originOf(halves_[at(h)]);
            rounds.emplace_back(place, h);
            int k = h;
            do {
                if (originOf(halves_[at(k)]) != place) {
                    throw Refusal{"the edges that meet at a corner of face " +
                                  nameAt(halves_[at(h)]) + " do not follow one another, near " +
                                  placeOf(imprint_.vertices[at(place)].point)};
                }
                seen[k] = h;
                k = halves_[at(halves_[at(k)].twin)].next;
            } while (k != h);
        }
        std::sort(rounds.begin(), rounds.end());
        std::unordered_map<int, topo::Vertex*> vertexOf;
        for (const auto& [place, h] : rounds) {
            topo::Vertex* vertex = solid.allocVertex();
            vertex->point = imprint_.vertices[at(place)].point;
            vertex->tolerance = imprint_.vertices[at(place)].tolerance;
            vertex->halfEdge = madeOf[h];
            vertexOf[h] = vertex;
        }
        for (const int h : halves) madeOf[h]->origin = vertexOf[seen[h]];
    }

    /// Puts the loop that goes round @p face first, where edges that went have changed its loops.
    void orderLoops(topo::Face& face) const {
        const geo::Surface& surface = *face.exactSurface;
        std::vector<topo::Wire*> wires{face.outerLoop};
        wires.insert(wires.end(), face.innerLoops.begin(), face.innerLoops.end());
        const auto roundIt = [&](const topo::Wire* wire) {
            if (wire == nullptr) return false;
            std::vector<const topo::HalfEdge*> ring;
            const topo::HalfEdge* h = wire->halfEdge;
            do {
                ring.push_back(h);
                h = h->next;
            } while (h != wire->halfEdge);
            std::vector<double> allowances;
            allowances.reserve(ring.size());
            for (const topo::HalfEdge* k : ring) {
                allowances.push_back(topo::joinAllowance(*k, tolerance_));
            }
            topo::LoopPolygon chain;
            // One that winds round its surface is an end of it.
            if (!topo::unwrapLoop(ring, topo::kLoopSamples, surface, topo::uPeriod(surface),
                                  topo::vPeriod(surface), allowances, chain)) {
                return true;
            }
            return (topo::signedArea(chain) > 0.0) != face.reversed;
        };
        const auto first = std::find_if(wires.begin(), wires.end(), roundIt);
        face.outerLoop = first == wires.end() ? nullptr : *first;
        if (first != wires.end()) wires.erase(first);
        wires.erase(std::remove(wires.begin(), wires.end(), nullptr), wires.end());
        face.innerLoops = std::move(wires);
    }

    void laySeams(Part& part) const {
        topo::Solid& solid = *part.solid;
        const std::size_t count = solid.faces().size();
        for (std::size_t f = 0; f < count; ++f) {
            topo::Face& face = solid.faces()[f];
            const std::size_t before = solid.faces().size();
            const std::string why = insertSeams(solid, face, tolerance_);
            if (!why.empty()) throw Refusal{"face " + nameOf(face) + ": " + why};
            // One it had to cut across has pieces, at the end.
            for (std::size_t g = before; g < solid.faces().size(); ++g) {
                part.made[&solid.faces()[g]] = part.made[&face];
            }
        }
        // Which edge each part of one cut is of, by the name it was given.
        for (topo::Edge& edge : solid.edges()) {
            const std::string& tag = edge.topoId.tag();
            if (!tag.empty() && tag.front() == kMark) part.of[&edge] = {std::stoi(tag.substr(1))};
            edge.curve = nullptr;
        }
        for (topo::Vertex& vertex : solid.vertices()) vertex.topoId = {};
    }

    // --- Edges made whole -----------------------------------------------------------------

    /// Takes away each vertex between two stretches of one curve with nothing else at it. The last
    /// are looked at first, so that an edge that closes keeps the first of its vertices.
    void mend(Part& part) const {
        auto& vertices = part.solid->vertices();
        for (auto v = vertices.rbegin(); v != vertices.rend(); ++v) {
            topo::HalfEdge* out = v->halfEdge;
            topo::HalfEdge* on = out->twin->next;
            if (on == out || on->twin->next != out || on->edge == out->edge) continue;
            join(part, *out->twin, *on);
        }
    }

    /// Whether @p one and @p two are stretches of one section or of one edge.
    bool ofOneEdge(const std::vector<int>& one, const std::vector<int>& two) const {
        if (isSection(one.front()) || isSection(two.front())) {
            return isSection(one.front()) && isSection(two.front());
        }
        const auto shared = [&](int s) {
            std::vector<int> all;
            bool first = true;
            for (const std::vector<int>* pieces : {&one, &two}) {
                for (const int p : *pieces) {
                    const std::vector<int>& of = piece(p).of[at(s)];
                    if (first) all = of;
                    first = false;
                    all.erase(
                        std::remove_if(
                            all.begin(), all.end(),
                            [&](int e) { return std::find(of.begin(), of.end(), e) == of.end(); }),
                        all.end());
                }
            }
            return !all.empty();
        };
        return shared(kFirst) || shared(kSecond);
    }

    /// Where a half-edge starts and ends on its edge's curve.
    static std::pair<double, double> runOf(const topo::HalfEdge& h) {
        const topo::Edge& edge = *h.edge;
        return edge.halfEdge == &h ? std::make_pair(edge.curveStart, edge.curveEnd)
                                   : std::make_pair(edge.curveEnd, edge.curveStart);
    }

    struct Course {
        std::shared_ptr<const geo::Curve2D> curve;
        double from = 0.0, to = 0.0;
        double deviation = 0.0;
    };

    /// The course on their face of @p in and then @p on, which follows it: @p curve from @p from
    /// to @p to. Nothing where it has none.
    std::optional<Course> courseOf(const topo::HalfEdge& in, const topo::HalfEdge& on,
                                   const geo::Curve3& curve, double from, double to) const {
        if (in.pcurve == on.pcurve && in.pcurveEnd == on.pcurveStart) {
            return Course{in.pcurve, in.pcurveStart, on.pcurveEnd, 0.0};
        }
        if (const auto* fitted = dynamic_cast<const geo::IntersectionCurve*>(&curve)) {
            // It has its own on both its surfaces, by its own parameter.
            if (in.face->exactSurface == fitted->surfaceA()) {
                return Course{fitted->pcurveA(), from, to, 0.0};
            }
            if (in.face->exactSurface == fitted->surfaceB()) {
                return Course{fitted->pcurveB(), from, to, 0.0};
            }
        }
        const double own = std::max(in.edge->tolerance, on.edge->tolerance);
        geo::Pcurve fitted =
            geo::pcurveOn(*in.face->exactSurface, curve, from, to, reachOf(tolerance_, own));
        if (!fitted.problem.empty()) return std::nullopt;
        return Course{std::move(fitted.curve), fitted.start, fitted.end, fitted.deviation};
    }

    /// A stretch of a curve, run from @p from to @p to.
    struct Run {
        std::shared_ptr<const geo::Curve3> curve;
        double from = 0.0, to = 0.0;
    };

    /// The stretch @p in and then @p on make, which leaves the vertex it comes to: of the curve
    /// they are both on, or of one made of the two they are on, where each ends there. Nothing
    /// where it is no one stretch.
    std::optional<Run> runOver(const topo::HalfEdge& in, const topo::HalfEdge& on) const {
        const auto [from, middle] = runOf(in);
        const auto [start, end] = runOf(on);
        const bool up = middle > from;
        if (up != (end > start)) return std::nullopt;
        const std::shared_ptr<const geo::Curve3>& curve = in.edge->exactCurve;
        const geo::Interval range = curve->range();
        const double period = curve->periodic() ? range.max - range.min : 0.0;
        const double gap = start - middle;
        const double turns = period > 0.0 ? std::round(gap / period) * period : 0.0;
        if (curve == on.edge->exactCurve && std::abs(gap - turns) <= kSamePlace * period) {
            return Run{curve, from, middle + (end - start)};
        }
        const auto* one = dynamic_cast<const geo::IntersectionCurve*>(curve.get());
        const auto* two = dynamic_cast<const geo::IntersectionCurve*>(on.edge->exactCurve.get());
        if (one == nullptr || two == nullptr) return std::nullopt;
        const double reach = reachOf(tolerance_, in.edge->tolerance, on.edge->tolerance);
        // The one ends where the other starts: at an end of each. The later one's parameters
        // follow the earlier one's.
        const auto isEnd = [&](const geo::Curve3& of, double t, double end_) {
            return std::abs(t - end_) * of.derivatives(end_).d1.length() <= reach;
        };
        const geo::Interval other = two->range();
        if (!isEnd(*one, middle, up ? range.max : range.min) ||
            !isEnd(*two, start, up ? other.min : other.max)) {
            return std::nullopt;
        }
        const auto both = up ? geo::joined(*one, from, *two, end, reach)
                             : geo::joined(*two, end, *one, from, reach);
        if (both == nullptr) return std::nullopt;
        return up ? Run{both, from, both->range().max} : Run{both, both->range().max, end};
    }

    /// Makes the edges of @p in and of @p on, which leaves the vertex it comes to, one edge, where
    /// they are stretches of one.
    void join(Part& part, topo::HalfEdge& in, topo::HalfEdge& on) const {
        topo::Edge& edge = *in.edge;
        topo::Edge& rest = *on.edge;
        const auto one = part.of.find(&edge);
        const auto two = part.of.find(&rest);
        if (one == part.of.end() || two == part.of.end() || !ofOneEdge(one->second, two->second)) {
            return;
        }
        const auto run = runOver(in, on);
        if (!run) return;
        const double first = run->from;
        const double last = run->to;
        topo::HalfEdge& back = *in.twin;
        topo::HalfEdge& backOn = *on.twin;
        const auto course = courseOf(in, on, *run->curve, first, last);
        const auto courseBack = courseOf(backOn, back, *run->curve, last, first);
        if (!course || !courseBack) return;

        topo::Vertex* gone = on.origin;
        topo::Vertex* far = backOn.origin;
        for (auto [h, by] : {std::make_pair(&on, &in), std::make_pair(&backOn, &back)}) {
            topo::Face& face = *h->face;
            const auto start_ = [&, h = h, by = by](topo::Wire* wire) {
                if (wire != nullptr && wire->halfEdge == h) wire->halfEdge = by;
            };
            start_(face.outerLoop);
            for (topo::Wire* wire : face.innerLoops) start_(wire);
        }
        in.next = on.next;
        in.next->prev = &in;
        back.prev = backOn.prev;
        back.prev->next = &back;
        back.origin = far;
        if (far->halfEdge == &backOn) far->halfEdge = &back;
        in.pcurve = course->curve;
        in.pcurveStart = course->from;
        in.pcurveEnd = course->to;
        back.pcurve = courseBack->curve;
        back.pcurveStart = courseBack->from;
        back.pcurveEnd = courseBack->to;
        const bool forward = edge.halfEdge == &in;
        edge.exactCurve = run->curve;
        edge.curveStart = forward ? first : last;
        edge.curveEnd = forward ? last : first;
        edge.tolerance =
            std::max({edge.tolerance, rest.tolerance, course->deviation, courseBack->deviation});
        one->second.insert(one->second.end(), two->second.begin(), two->second.end());
        part.of.erase(two);
        gone->alive = false;
        rest.alive = false;
        on.alive = false;
        backOn.alive = false;
    }

    // --- Checking -------------------------------------------------------------------------

    /// Grows the tolerances of @p part's edges and vertices to what they are found to stand off by,
    /// and checks it all over.
    void settle(Part& part) const {
        topo::Solid& solid = *part.solid;
        if (!solid.isValid() || !solid.checkEulerFormula()) {
            throw Refusal{"the faces do not close into a body: " + solid.validationReport()};
        }
        const topo::ToleranceGrowth growth(topo::exactExtent(solid));
        const math::ModelTolerance& own = growth.resolution;
        const auto grow = [&](double& tolerance, double gap) {
            if (gap <= own.effective(tolerance)) return true;
            const double most = kMayStandOff * std::max(tolerance_.linear, tolerance);
            return gap <= most && growth.grow(tolerance, gap);
        };
        for (int round = 0;; ++round) {
            const std::vector<topo::ExactIssue> issues = topo::validateExact(solid, own);
            if (issues.empty()) break;
            bool grown = round < kGrowings;
            for (const topo::ExactIssue& issue : issues) {
                if (!grown) break;
                if (issue.kind == topo::ExactIssueKind::VertexOffCurve) {
                    const topo::Edge& edge = *issue.edge;
                    const auto off = [&](double t, const topo::Vertex& v) {
                        return (edge.exactCurve->evaluate(t) - v.point).length();
                    };
                    topo::Vertex& start = *edge.halfEdge->origin;
                    topo::Vertex& end = *edge.halfEdge->twin->origin;
                    grown = grow(start.tolerance, off(edge.curveStart, start)) &&
                            grow(end.tolerance, off(edge.curveEnd, end));
                } else if (issue.halfEdge != nullptr) {
                    const topo::HalfEdge& h = *issue.halfEdge;
                    const topo::PcurveGaps gaps = topo::pcurveGaps(h, own);
                    grown = grow(h.origin->tolerance, gaps.start) &&
                            grow(h.next->origin->tolerance, gaps.end) &&
                            grow(h.edge->tolerance, gaps.strays);
                } else if (round > 0) {
                    grown = false;
                }
            }
            if (!grown) {
                const topo::ExactIssue& issue = issues.front();
                const topo::Face* face =
                    issue.face != nullptr ? issue.face : issue.edge->halfEdge->face;
                throw Refusal{"face " + nameOf(*face) + " did not come out right: " + issue.detail};
            }
        }
        for (topo::Edge& edge : solid.edges()) {
            if (edge.tolerance <= own.linear) edge.tolerance = 0.0;
        }
        for (topo::Vertex& vertex : solid.vertices()) {
            if (vertex.tolerance <= own.linear) vertex.tolerance = 0.0;
        }
        for (const bool coarse : {true, false}) {
            const detail::ShellVolumes found = detail::measureShellVolumes(solid, coarse, nullptr);
            if (!found.problem.empty()) {
                throw Refusal{"a body's volume could not be measured: " + found.problem};
            }
            part.volume = found.volumes.front();
            if (std::abs(part.volume) > found.errors.front()) return;
        }
        throw Refusal{"face " + nameOf(solid.faces().front()) +
                      " and those round it enclose nothing"};
    }

    // --- Names ----------------------------------------------------------------------------

    /// The original edge that all of @p pieces are stretches of, between the two faces @p between,
    /// by its solid and its place in it; none where there is none.
    std::optional<std::pair<int, int>> originalOf(const std::vector<int>& pieces,
                                                  const std::array<const Made*, 2>& between) const {
        if (isSection(pieces.front()) || between[0]->solid != between[1]->solid) {
            return std::nullopt;
        }
        const int s = between[0]->solid;
        const Operand& solid = *operand_[at(s)];
        for (const int e : piece(pieces.front()).of[at(s)]) {
            const topo::HalfEdge& h = *solid.edges[at(e)].edge->halfEdge;
            const topo::Face* one = solid.faces[between[0]->face].face;
            const topo::Face* two = solid.faces[between[1]->face].face;
            const bool same =
                (h.face == one && h.twin->face == two) || (h.face == two && h.twin->face == one);
            if (same && std::all_of(pieces.begin(), pieces.end(), [&](int p) {
                    const std::vector<int>& of = piece(p).of[at(s)];
                    return std::find(of.begin(), of.end(), e) != of.end();
                })) {
                return std::make_pair(s, e);
            }
        }
        return std::nullopt;
    }

    void nameEdges() {
        struct Named {
            topo::Edge* edge = nullptr;
            std::pair<double, double> place;
        };
        std::map<std::string, std::vector<Named>> of;
        for (Part& part : parts_) {
            for (topo::Edge& edge : part.solid->edges()) {
                const auto pieces = part.of.find(&edge);
                if (!edge.alive || pieces == part.of.end()) continue;
                const topo::Face* one = edge.halfEdge->face;
                const topo::Face* two = edge.halfEdge->twin->face;
                if (two->topoId < one->topoId) std::swap(one, two);
                const std::array<const Made*, 2> between{&faces_[at(part.made.at(one))],
                                                         &faces_[at(part.made.at(two))]};
                edge.topoId = {};
                Named named;
                named.edge = &edge;
                std::string name;
                if (const auto original = originalOf(pieces->second, between)) {
                    const auto& [s, e] = *original;
                    const auto& all = imprint_.piecesOf[at(s)][at(e)];
                    std::size_t first = all.size();
                    for (const int p : pieces->second) {
                        const auto found = std::find(all.begin(), all.end(), p);
                        first = std::min(first, static_cast<std::size_t>(found - all.begin()));
                    }
                    named.place = {static_cast<double>(first), 0.0};
                    name = operand_[at(s)]->edges[at(e)].edge->topoId.tag();
                } else {
                    const FaceDomain& face =
                        operand_[at(between[0]->solid)]->faces[between[0]->face];
                    const geo::Surface& surface = *face.face->exactSurface;
                    const Vec2 uv = surface.invert(
                        edge.exactCurve->evaluate(0.5 * (edge.curveStart + edge.curveEnd)));
                    named.place = placeInOrder(
                        face, {intoWindow(uv.x, face.box.u.min, topo::uPeriod(surface)),
                               intoWindow(uv.y, face.box.v.min, topo::vPeriod(surface))});
                }
                if (name.empty() && one->topoId.isValid() && two->topoId.isValid()) {
                    name = edgeNameBetween(one->topoId.tag(), two->topoId.tag());
                }
                if (!name.empty()) of[name].push_back(named);
            }
        }
        for (auto& [name, edges] : of) {
            std::stable_sort(edges.begin(), edges.end(),
                             [](const Named& a, const Named& b) { return a.place < b.place; });
            const topo::TopologyID whole = topo::TopologyID::fromTag(name);
            // A seam is `<face>/seam:<k>`, however few there are.
            const bool seam = name.size() > 5 && name.compare(name.size() - 5, 5, "/seam") == 0;
            for (std::size_t k = 0; k < edges.size(); ++k) {
                if (seam) {
                    edges[k].edge->topoId =
                        topo::TopologyID::fromTag(name + ":" + std::to_string(k));
                } else {
                    edges[k].edge->topoId =
                        edges.size() == 1 ? whole : whole.child("piece", static_cast<int>(k));
                }
            }
        }
    }

    // --- Bodies ---------------------------------------------------------------------------

    /// Each shell that faces out, with the cavities that lie in it.
    std::vector<std::unique_ptr<topo::Solid>> bodies() const {
        std::vector<std::unique_ptr<topo::Solid>> bodies;
        std::vector<const Part*> outer;
        for (const Part& part : parts_) {
            if (part.volume < 0.0) continue;
            outer.push_back(&part);
            bodies.push_back(std::make_unique<topo::Solid>());
            append(*bodies.back(), *part.solid);
        }
        std::vector<std::optional<Operand>> prepared(outer.size());
        for (const Part& cavity : parts_) {
            if (!(cavity.volume < 0.0)) continue;
            std::optional<std::size_t> around;
            for (std::size_t b = 0; b < outer.size(); ++b) {
                if (around && outer[b]->volume >= outer[*around]->volume) continue;
                if (outer[b]->volume < -cavity.volume) continue;
                std::optional<Operand>& body = prepared[b];
                if (!body) body = prepare(*outer[b]->solid, tolerance_);
                if (holdsCavity(*body, cavity)) around = b;
            }
            if (!around) {
                throw Refusal{"the cavity of face " + nameOf(cavity.solid->faces().front()) +
                              " lies in no body"};
            }
            append(*bodies[*around], *cavity.solid);
        }
        return bodies;
    }

    bool holdsCavity(const Operand& body, const Part& cavity) const {
        if (!body.problem.empty()) throw Refusal{body.problem};
        for (const Vec3& p : cavity.inside) {
            const Probed probed = pointInSolid(body, p, tolerance_);
            // One that touches the body there may lie on either side of it.
            if (probed.problem.empty() && probed.where != Where::On) {
                return probed.where == Where::Inside;
            }
        }
        throw Refusal{"it could not be told which body the cavity of face " +
                      nameOf(cavity.solid->faces().front()) + " lies in"};
    }

    std::array<const Operand*, 2> operand_;
    std::array<const Split*, 2> split_;
    const Imprint& imprint_;
    const Sections& sections_;
    const std::vector<RegionAt>& regions_;
    BooleanType type_;
    math::ModelTolerance tolerance_;
    std::size_t pieces_;

    std::vector<bool> kept_, reversed_, merged_;  ///< of each region
    std::vector<std::vector<int>> firstHalf_;     ///< of each loop of each region
    std::vector<Half> halves_;
    Joined oneFace_{0};              ///< the regions that are one face
    std::vector<int> faceOfRegion_;  ///< of each region kept, into faces_
    std::vector<Made> faces_;
    std::vector<Part> parts_;
};

}  // namespace

Assembled assemble(const Operand& a, const Operand& b, const Imprint& imprint,
                   const Sections& sections, const Split& one, const Split& two,
                   const Classified& classified, BooleanType type,
                   const math::ModelTolerance& tolerance) {
    Assembled out;
    if (!classified.problem.empty()) {
        out.problem = classified.problem;
        return out;
    }
    try {
        out.bodies =
            Assembler(a, b, imprint, sections, one, two, classified, type, tolerance).run();
    } catch (const Refusal& refusal) {
        out.problem = refusal.why;
    } catch (const std::exception& e) {
        out.problem = std::string("the faces could not be joined: ") + e.what();
    }
    return out;
}

void append(topo::Solid& to, const topo::Solid& from) {
    std::unordered_map<const topo::Vertex*, topo::Vertex*> vertexOf;
    std::unordered_map<const topo::HalfEdge*, topo::HalfEdge*> halfOf;
    std::unordered_map<const topo::Edge*, topo::Edge*> edgeOf;
    for (const topo::Vertex& v : from.vertices()) {
        if (!v.alive) continue;
        topo::Vertex* copy = to.allocVertex();
        copy->topoId = v.topoId;
        copy->point = v.point;
        copy->tolerance = v.tolerance;
        vertexOf[&v] = copy;
    }
    for (const topo::Edge& e : from.edges()) {
        if (!e.alive) continue;
        topo::Edge* copy = to.allocEdge();
        const uint32_t id = copy->id;
        *copy = e;
        copy->id = id;
        edgeOf[&e] = copy;
        for (const topo::HalfEdge* h : {e.halfEdge, e.halfEdge->twin}) {
            topo::HalfEdge* made = to.allocHalfEdge();
            const uint32_t halfId = made->id;
            *made = *h;
            made->id = halfId;
            halfOf[h] = made;
        }
    }
    for (const auto& [h, copy] : halfOf) {
        copy->origin = vertexOf.at(h->origin);
        copy->twin = halfOf.at(h->twin);
        copy->next = halfOf.at(h->next);
        copy->prev = halfOf.at(h->prev);
        copy->edge = edgeOf.at(h->edge);
    }
    for (const auto& [e, copy] : edgeOf) copy->halfEdge = halfOf.at(e->halfEdge);
    for (const auto& [v, copy] : vertexOf) {
        copy->halfEdge = v->halfEdge != nullptr ? halfOf.at(v->halfEdge) : nullptr;
    }
    for (const topo::Shell& s : from.shells()) {
        topo::Shell* shell = nullptr;
        for (const topo::Face* f : s.faces) {
            if (!f->alive) continue;
            if (shell == nullptr) {
                shell = to.allocShell();
                shell->solid = &to;
            }
            topo::Face* face = to.allocFace();
            const uint32_t id = face->id;
            *face = *f;
            face->id = id;
            face->shell = shell;
            shell->faces.push_back(face);
            const auto copied = [&](const topo::Wire* wire) {
                topo::Wire* made = to.allocWire();
                made->halfEdge = halfOf.at(wire->halfEdge);
                topo::HalfEdge* h = made->halfEdge;
                do {
                    h->face = face;
                    h = h->next;
                } while (h != made->halfEdge);
                return made;
            };
            face->outerLoop = f->outerLoop != nullptr ? copied(f->outerLoop) : nullptr;
            face->innerLoops.clear();
            for (const topo::Wire* wire : f->innerLoops) face->innerLoops.push_back(copied(wire));
        }
    }
}

}  // namespace hz::model::exact
