// Random parts of boxes on whole numbers, each held to a count of the unit cubes it fills: what
// each feature does to each body of the part, whichever body of the feature's own it is that does
// it (a sketch of two profiles makes two), copied by a pattern or not, and what Combine Bodies then
// takes for one body.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <map>
#include <memory>
#include <random>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "horizon/document/Document.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/document/Sketch.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/modeling/BooleanOp.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/topology/Solid.h"

using hz::doc::BodyOperation;
using hz::doc::Document;
using hz::math::Vec2;
using hz::math::Vec3;
using hz::model::BooleanType;

namespace {

/// The unit cubes of a block 48 by 48 by 16, each filled or not.
class Cubes {
public:
    static constexpr int kAcross = 48;
    static constexpr int kUp = 16;

    void fill(const std::array<int, 3>& from, const std::array<int, 3>& to) {
        for (int z = from[2]; z < to[2]; ++z) {
            for (int y = from[1]; y < to[1]; ++y) {
                for (int x = from[0]; x < to[0]; ++x) m_filled[at(x, y, z)] = true;
            }
        }
    }
    bool none() const { return count() == 0; }
    int count() const {
        return static_cast<int>(std::count(m_filled.begin(), m_filled.end(), true));
    }
    Cubes& operator|=(const Cubes& o) {
        return with(o, [](bool a, bool b) { return a || b; });
    }
    Cubes& operator&=(const Cubes& o) {
        return with(o, [](bool a, bool b) { return a && b; });
    }
    Cubes& operator-=(const Cubes& o) {
        return with(o, [](bool a, bool b) { return a && !b; });
    }

    /// Itself moved @p by along x.
    Cubes moved(int by) const {
        Cubes out;
        for (std::size_t i = 0; i < m_filled.size(); ++i) {
            if (m_filled[i]) out.m_filled.at(i + static_cast<std::size_t>(by)) = true;
        }
        return out;
    }
    /// Whether it has a cube of @p o's, or one beside one.
    bool touches(const Cubes& o) const {
        for (std::size_t i = 0; i < m_filled.size(); ++i) {
            if (!m_filled[i]) continue;
            if (o.m_filled[i]) return true;
            for (const std::size_t next : beside(i)) {
                if (o.m_filled[next]) return true;
            }
        }
        return false;
    }
    /// Its connected pieces.
    std::vector<Cubes> pieces() const {
        std::vector<Cubes> out;
        std::vector<bool> left = m_filled;
        for (std::size_t i = 0; i < left.size(); ++i) {
            if (!left[i]) continue;
            Cubes& piece = out.emplace_back();
            std::vector<std::size_t> open{i};
            left[i] = false;
            while (!open.empty()) {
                const std::size_t here = open.back();
                open.pop_back();
                piece.m_filled[here] = true;
                for (const std::size_t next : beside(here)) {
                    if (!left[next]) continue;
                    left[next] = false;
                    open.push_back(next);
                }
            }
        }
        return out;
    }

private:
    static std::size_t at(int x, int y, int z) {
        return static_cast<std::size_t>((z * kAcross + y) * kAcross + x);
    }
    /// The cubes that share a face with cube @p i.
    static std::vector<std::size_t> beside(std::size_t i) {
        const int n = static_cast<int>(i);
        const int x = n % kAcross;
        const int y = n / kAcross % kAcross;
        const int z = n / (kAcross * kAcross);
        std::vector<std::size_t> out;
        if (x > 0) out.push_back(at(x - 1, y, z));
        if (x + 1 < kAcross) out.push_back(at(x + 1, y, z));
        if (y > 0) out.push_back(at(x, y - 1, z));
        if (y + 1 < kAcross) out.push_back(at(x, y + 1, z));
        if (z > 0) out.push_back(at(x, y, z - 1));
        if (z + 1 < kUp) out.push_back(at(x, y, z + 1));
        return out;
    }
    template <typename F>
    Cubes& with(const Cubes& o, const F& of) {
        for (std::size_t i = 0; i < m_filled.size(); ++i) {
            m_filled[i] = of(m_filled[i], o.m_filled[i]);
        }
        return *this;
    }

    std::vector<bool> m_filled =
        std::vector<bool>(static_cast<std::size_t>(kAcross) * kAcross * kUp, false);
};

/// A part in unit cubes: its connected bodies, each with the number of the body it began as (what
/// Combine Bodies takes for one).
class Counted {
public:
    /// What a feature does with the body @p tool; false where nothing would be left.
    bool apply(BodyOperation operation, const Cubes& tool) {
        if (m_bodies.empty() || operation == BodyOperation::NewBody) {
            const int body = m_begun++;
            for (Cubes& piece : tool.pieces()) m_bodies.push_back({std::move(piece), body});
            return true;
        }
        if (operation == BodyOperation::Join) {
            join(tool, m_begun++);
            return true;
        }
        return each([&](Cubes& body) {
            if (operation == BodyOperation::Cut) {
                body -= tool;
            } else {
                body &= tool;
            }
        });
    }
    /// Combine Bodies; false where nothing would be left.
    bool combine(BooleanType type) {
        std::map<int, Cubes> bodies;
        for (const Body& body : m_bodies) bodies[body.began] |= body.filled;
        if (bodies.size() < 2) return true;
        if (type == BooleanType::Union) {
            m_bodies.clear();
            for (const auto& [began, filled] : bodies) join(filled, began);
            return true;
        }
        const int first = bodies.begin()->first;
        std::erase_if(m_bodies, [first](const Body& body) { return body.began != first; });
        return each([&](Cubes& body) {
            for (const auto& [began, filled] : bodies) {
                if (began == first) continue;
                if (type == BooleanType::Subtract) {
                    body -= filled;
                } else {
                    body &= filled;
                }
            }
        });
    }
    int volume() const {
        int all = 0;
        for (const Body& body : m_bodies) all += body.filled.count();
        return all;
    }
    std::size_t bodies() const { return m_bodies.size(); }

private:
    struct Body {
        Cubes filled;
        int began = 0;
    };
    /// Each piece of @p tool one with every body it touches.
    void join(const Cubes& tool, int began) {
        for (Cubes& piece : tool.pieces()) {
            Body grown{std::move(piece), began};
            for (std::size_t k = 0; k < m_bodies.size();) {
                if (!grown.filled.touches(m_bodies[k].filled)) {
                    ++k;
                    continue;
                }
                grown.filled |= m_bodies[k].filled;
                grown.began = std::min(grown.began, m_bodies[k].began);
                m_bodies.erase(m_bodies.begin() + static_cast<std::ptrdiff_t>(k));
                k = 0;  // it may touch now what it did not
            }
            m_bodies.push_back(std::move(grown));
        }
    }
    template <typename F>
    bool each(const F& change) {
        std::vector<Body> left;
        for (Body& body : m_bodies) {
            change(body.filled);
            for (Cubes& piece : body.filled.pieces())
                left.push_back({std::move(piece), body.began});
        }
        m_bodies = std::move(left);
        return !m_bodies.empty();
    }

    std::vector<Body> m_bodies;
    int m_begun = 0;
};

/// A sketch of @p rectangles (x0, y0, x1, y1), on the plane at height @p z.
std::shared_ptr<hz::doc::Sketch> sketchOf(const std::vector<std::array<int, 4>>& rectangles,
                                          int z) {
    auto sketch = std::make_shared<hz::doc::Sketch>(
        hz::draft::SketchPlane(Vec3(0, 0, z), Vec3(0, 0, 1), Vec3(1, 0, 0)));
    for (const auto& r : rectangles) {
        const std::array<Vec2, 4> corners = {Vec2(r[0], r[1]), Vec2(r[2], r[1]), Vec2(r[2], r[3]),
                                             Vec2(r[0], r[3])};
        for (std::size_t i = 0; i < 4; ++i) {
            sketch->addEntity(
                std::make_shared<hz::draft::DraftLine>(corners[i], corners[(i + 1) % 4]));
        }
    }
    return sketch;
}

double volumeOf(const hz::topo::Solid& solid) {
    return hz::model::MassPropertiesCalculator::compute(solid).volume;
}

}  // namespace

// Until part 2's second reading a sketch of two profiles was one body to the Boolean: a profile
// clear of the part and one in it joined it with the part twice there, its volume counted twice.
TEST(BoxTrees, FillTheCubesTheyShould) {
    int built = 0;
    int nothingLeft = 0;
    for (unsigned seed = 0; seed < 160; ++seed) {
        std::mt19937 rng(seed);
        const auto from = [&rng](int lo, int hi) {
            return lo + static_cast<int>(rng() % static_cast<unsigned>(hi - lo + 1));
        };
        struct Made {
            std::string id;
            Cubes filled;
            BodyOperation operation;
        };
        Document part;
        part.setType(hz::doc::DocumentType::Part);
        Counted counted;
        std::vector<Made> made;
        std::ostringstream words;
        bool left = true;
        int before = 0;
        const int features = from(3, 7);
        for (int k = 0; k < features && left; ++k) {
            before = counted.volume();
            const int what = made.empty() ? 0 : from(0, 9);
            if (what == 9) {
                const auto type = static_cast<BooleanType>(from(0, 2));
                part.featureTree().addFeature(std::make_unique<hz::doc::BooleanFeature>(type));
                words << "combine " << static_cast<int>(type) << "; ";
                left = counted.combine(type);
                continue;
            }
            if (what >= 7) {
                const Made& of = made[rng() % made.size()];
                const int apart = from(1, 9);
                const int count = from(2, 3);
                auto pattern = hz::doc::PatternFeature::makeLinear(Vec3(1, 0, 0), apart, count);
                pattern->setTargets({of.id});
                part.featureTree().addFeature(std::move(pattern));
                words << count << " of " << of.id << " " << apart << " apart; ";
                for (int copy = 1; copy < count && left; ++copy) {
                    left = counted.apply(of.operation, of.filled.moved(copy * apart));
                }
                continue;
            }
            const int kind = from(0, 9);
            const auto operation = made.empty() || kind < 3 ? BodyOperation::NewBody
                                   : kind < 6               ? BodyOperation::Join
                                   : kind < 9               ? BodyOperation::Cut
                                                            : BodyOperation::Intersect;
            const int z = from(0, 8);
            const int height = from(1, 6);
            Cubes filled;
            std::vector<std::array<int, 4>> profiles;
            const int wanted = from(1, 2);
            words << static_cast<int>(operation) << " z " << z << " + " << height;
            for (int tries = 0; static_cast<int>(profiles.size()) < wanted && tries < 50; ++tries) {
                const int x = from(0, 14);
                const int y = from(0, 14);
                const std::array<int, 4> r = {x, y, x + from(1, 9), y + from(1, 9)};
                if (std::any_of(profiles.begin(), profiles.end(), [&r](const auto& o) {
                        return r[0] <= o[2] && o[0] <= r[2] && r[1] <= o[3] && o[1] <= r[3];
                    })) {
                    continue;
                }
                profiles.push_back(r);
                filled.fill({r[0], r[1], z}, {r[2], r[3], z + height});
                words << " [" << r[0] << "," << r[1] << " " << r[2] << "," << r[3] << "]";
            }
            words << "; ";
            const auto sketch = sketchOf(profiles, z);
            part.addSketch(sketch);
            auto feature = std::make_unique<hz::doc::ExtrudeFeature>(sketch, Vec3(0, 0, 1), height);
            feature->setOperation(operation);
            made.push_back({feature->featureID(), filled, operation});
            part.featureTree().addFeature(std::move(feature));
            left = counted.apply(operation, filled);
        }
        SCOPED_TRACE("seed " + std::to_string(seed) + ": " + words.str());
        EXPECT_EQ(part.rebuildModel(), left) << part.lastBuildMessage();
        // Where nothing is left the feature fails, and the part is as it was before it.
        const int volume = left ? counted.volume() : before;
        ASSERT_NE(part.solid(), nullptr);
        ASSERT_NE(part.exactSolid(), nullptr) << part.exactNote();
        EXPECT_NEAR(volumeOf(*part.exactSolid()), volume, 1e-6);
        EXPECT_NEAR(volumeOf(*part.solid()), volume, 1e-6) << "in facets";
        if (left) {
            EXPECT_EQ(hz::model::Pattern::separate(*part.exactSolid()).size(), counted.bodies());
        }
        ++(left ? built : nothingLeft);
    }
    EXPECT_GT(built, 120);
    EXPECT_GT(nothingLeft, 5);
}
