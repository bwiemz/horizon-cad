// Fuzz target: fillets and chamfers of exact solids, one after another. The bytes decode to a solid
// or two joined, cut or crossed (as fuzz_boolean.cpp's do), or to a loft or a sweep, and to one to
// three blends, each of up to four edges of what the ones before it left. A blend may be refused,
// with its reason, and is then asked for as large as that says it can be; one that is not must be
// named throughout, and its faces, and what it took or added, be where the ball rolls or the flat
// goes. (Each body is validated by fillet() and chamfer() themselves.) A violation aborts.
//
// generate_seeds.cpp writes the seeds in this order of bytes.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <random>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "ExactBlendOracle.h"
#include "ExactGuideRandom.h"
#include "ExactPointRandom.h"
#include "ExactShapes.h"
#include "ExactSweepRandom.h"
#include "ExactSweptRandom.h"
#include "FuzzSolids.h"
#include "exactboolean/Work.h"
#include "horizon/modeling/ExactBlend.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactLoft.h"
#include "horizon/modeling/ExactSweep.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"

namespace {

using namespace hz::fuzz;
using hz::blend_cases::Asked;
using hz::model::BooleanType;
using hz::model::exact::BlendResult;
using hz::model::exact::BooleanOutcome;

/// How many places about each of a blend's edges are looked at.
constexpr int kPlaces = 16;
/// How much work (workSoFar()) may have been done for an input when another blend is begun: some
/// three seconds in a release build. One of a part of fitted surfaces can take as long by itself.
constexpr std::size_t kWork = 18'000'000;

/// What swept() makes.
enum class Kind { Loft, Guided, Pointed, Sweep };

/// A loft, one along guides or to a point, or a sweep as the tests draw them, of the two next
/// bytes; the one after them is how wild it is, or whether it goes along splines too. Null where it
/// cannot be made.
SolidPtr swept(Reader& in, Kind kind) {
    const unsigned high = in.byte();
    const unsigned seed = 256 * high + in.byte();
    const double wild = in.byte() / 255.0;
    std::string why;
    SolidPtr made;
    if (kind == Kind::Guided) {
        std::mt19937 rng(seed);
        const auto drawn = hz::swept_cases::randomGuided(rng, wild);
        made = hz::model::exact::loft(drawn.sections, drawn.guides, drawn.between, "a", &why);
    } else if (kind == Kind::Pointed) {
        std::mt19937 rng(seed);
        const auto drawn = hz::swept_cases::randomPointed(rng, wild);
        made = hz::model::exact::loft(drawn.sections, drawn.ends, {}, drawn.between, "a", &why);
    } else if (kind == Kind::Loft) {
        std::mt19937 rng(seed);
        const auto drawn = hz::swept_cases::randomLoft(rng, wild).drawn;
        made = hz::model::exact::loft(drawn.sections, drawn.between, "a", &why);
    } else {
        const auto drawn = hz::swept_cases::randomSweep(seed, 0.25, wild);
        made = hz::model::exact::sweep(drawn.profile(), drawn.plane, drawn.path(), "a", &why);
    }
    if (made == nullptr && why.empty()) fail("a loft or a sweep refused without a reason");
    return made;
}

/// A solid, what comes of two, or a loft or a sweep.
SolidPtr part(Reader& in) {
    const int first = in.byte();
    const int kind = first % 4;
    if (kind == 3) return swept(in, Kind::Sweep);
    if (kind == 2) {
        if (first < 128) return swept(in, Kind::Loft);
        return swept(in, first % 8 == 2 ? Kind::Guided : Kind::Pointed);
    }
    const bool two = kind == 1;
    const std::optional<Shape> one = shape(in, nullptr);
    if (!one) return nullptr;
    SolidPtr a = named(*one, 0);
    if (a == nullptr || !two) return a;
    const std::optional<Shape> second = shape(in, &*one);
    if (!second) return nullptr;
    const auto type = static_cast<BooleanType>(in.byte() % 3);
    const SolidPtr b = named(*second, 1);
    if (b == nullptr) return nullptr;
    const auto made = hz::model::exact::combine(*a, *b, type);
    if (made.outcome != BooleanOutcome::Made) return nullptr;
    return hz::model::exact::gather(made.bodies);
}

/// A quarter of a unit to three by quarters, or a hundredth of @p extent to all of it.
double size(Reader& in, double extent) {
    const int b = in.byte();
    if (b < 128) return 0.25 * (1 + b % 12);
    return extent * std::pow(10.0, ((b - 128) * 256 + in.byte()) / 16384.0 - 2.0);
}

/// A blend of up to four of @p solid's edges that are not smooth; nothing where it has none.
std::optional<Asked> blend(Reader& in, const hz::topo::Solid& solid) {
    std::vector<const hz::topo::Edge*> edges;
    for (const hz::topo::Edge& edge : solid.edges()) {
        if (edge.alive && edge.exactCurve && !hz::blend_cases::isSmooth(edge)) {
            edges.push_back(&edge);
        }
    }
    if (edges.empty()) return std::nullopt;
    const unsigned how = in.byte();
    const unsigned many = 1 + in.byte() % 4;
    const double extent = hz::topo::exactExtent(solid);
    Asked asked;
    asked.round = how % 3 != 0;
    asked.onLeft = size(in, extent);
    asked.onRight = how / 3 % 2 == 0 ? asked.onLeft : size(in, extent);
    std::set<const hz::topo::Edge*> picked;
    for (unsigned i = 0; i < many; ++i) picked.insert(edges[in.byte() % edges.size()]);
    for (const hz::topo::Edge* edge : edges) {
        if (picked.count(edge) == 0) continue;
        asked.edges.push_back({edge->topoId, asked.onLeft, {}});
        // A radius that changes, along all of them or none.
        if (asked.round && asked.onRight != asked.onLeft) {
            asked.edges.back().radii = {{0.0, asked.onLeft}, {1.0, asked.onRight}};
        }
    }
    return asked;
}

/// What comes of @p asked on @p solid, looked at from every side.
BlendResult made(const hz::topo::Solid& solid, const Asked& asked, std::mt19937& rng) {
    BlendResult result = asked.of(solid);
    if (result.outcome != BooleanOutcome::Made) {
        if (result.outcome != BooleanOutcome::Refused) fail("neither made nor refused");
        if (result.reason.empty()) fail("refused without a reason");
        if (!result.bodies.empty()) fail("a body in what was refused");
        return result;
    }
    if (result.bodies.empty()) fail("no body in what was made");
    checkNames(result.bodies);
    measure(result.bodies);
    const std::string wrong = hz::blend_cases::wrongWith(solid, asked, result, rng, kPlaces);
    if (!wrong.empty()) fail(wrong);
    return result;
}

}  // namespace

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size) {
    if (size > 256) return 0;
    Reader in{data, size};
    std::mt19937 rng(static_cast<unsigned>(size));
    SolidPtr current = part(in);
    const int blends = 1 + in.byte() % 3;
    const std::size_t before = hz::model::exact::workSoFar();
    const auto isCostly = [before] { return hz::model::exact::workSoFar() - before > kWork; };
    for (int k = 0; k < blends && current != nullptr && !isCostly(); ++k) {
        // The faces it has are none of the next blend's, by their names.
        current = hz::boolean_cases::renamed(std::move(current), "p" + std::to_string(k));
        const std::optional<Asked> asked = blend(in, *current);
        if (!asked) return 0;
        BlendResult result = made(*current, *asked, rng);
        const double most = hz::blend_cases::fittingOf(result.reason);
        if (most > 0.0 && !isCostly()) {
            // Of a radius that changes it is the largest that is said, of a chamfer the left one.
            const double largest =
                asked->round ? std::max(asked->onLeft, asked->onRight) : asked->onLeft;
            result = made(*current, hz::blend_cases::scaled(*asked, 0.99 * most / largest), rng);
        }
        if (result.outcome != BooleanOutcome::Made) return 0;
        current = hz::model::exact::gather(result.bodies);
    }
    return 0;
}
